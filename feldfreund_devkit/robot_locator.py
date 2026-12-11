import logging
from collections import deque
from typing import Any

import numpy as np
import rosys
import rosys.helpers
from nicegui import Event, ui
from rosys.driving import PoseProvider, VelocityProvider
from rosys.geometry import Frame3d, FrameProvider, Pose, Pose3d, Rotation, Velocity
from rosys.hardware import Gnss, GnssMeasurement, GnssSimulation, Imu, ImuMeasurement, Wheels, WheelsSimulation
from rosys.hardware.gnss import GpsQuality

from .config import GnssConfiguration, TracksConfiguration


class RobotLocator(rosys.persistence.Persistable, FrameProvider, PoseProvider, VelocityProvider):
    """Extended Kalman filter for robot pose estimation using odometry, GNSS, and IMU."""

    R_ODOM_ALONG = 6e-4
    """Variance in m² that each metre of track travel adds along the robot's heading."""
    R_ODOM_ACROSS = 2.5e-4
    """Variance in m² that each metre of track travel adds across the robot's heading."""
    R_ODOM_ANGULAR = 0.097
    R_IMU_ANGULAR = 0.01
    IMU_HOLD_DURATION = 0.2
    """Seconds an IMU turn rate is held for the wheel steps in between; after that the wheels take over."""
    IMU_FROZEN_TURN_RATE = 0.05
    """Wheel turn rate in rad/s above which an IMU orientation that stays put for ``IMU_HOLD_DURATION`` counts as frozen."""
    POSE_HISTORY_DURATION = 2.0
    """Seconds of past pose estimates kept for time-based lookups via :meth:`state_at`."""

    def __init__(self,
                 wheels: Wheels, *,
                 track_width: float = TracksConfiguration.width,
                 gnss: Gnss | None = None,
                 imu: Imu | None = None,
                 gnss_config: GnssConfiguration | None = None) -> None:
        """Robot Locator based on an extended Kalman filter."""
        super().__init__()
        self.log = logging.getLogger('feldfreund.robot_locator')

        self._wheels = wheels
        self._track_width = track_width
        self._gnss = gnss
        self._imu = imu
        self._gnss_config = gnss_config

        state_size = 3
        self._x: np.ndarray = np.zeros((state_size, 1))
        self._Sxx: np.ndarray = np.zeros((state_size, state_size))
        self._pose_timestamp = rosys.time()
        # NOTE: the prediction step needs to be run once before the first GNSS update
        self._first_prediction_done = False

        self._pose = Pose(x=0.0, y=0.0, yaw=0.0, time=self._pose_timestamp)
        # ring buffer of (timestamp, state, covariance) for time-based pose lookups
        self._pose_history: deque[tuple[float, np.ndarray, np.ndarray]] = deque()
        self.POSE_UPDATED: Event[Pose] = Event()
        """Emitted when the pose has been updated (argument: current ``Pose``)."""

        self._pose_frame = Pose3d().as_frame('feldfreund.robot_locator')
        self.FRAME_UPDATED: Event[Frame3d] = Event()
        """Emitted when the pose frame has been updated (argument: the new pose frame)."""

        self.VELOCITY_MEASURED: Event[list[Velocity]] = Event()
        """Emitted per processed wheel velocity with the speed the pose moves at (argument: list of ``Velocity``)."""
        self._velocity = Velocity(linear=0.0, angular=0.0, time=self._pose_timestamp)

        self.ignore_gnss = gnss is None
        self.ignore_imu = imu is None
        self.auto_tilt_correction = True
        """Whether GNSS fixes are corrected for the antenna's tilt as the IMU reports it."""
        self.r_odom_along = self.R_ODOM_ALONG
        """Variance in m² that each metre of track travel adds along the robot's heading."""
        self.r_odom_across = self.R_ODOM_ACROSS
        """Variance in m² that each metre of track travel adds across the robot's heading."""
        self.r_odom_angular = self.R_ODOM_ANGULAR
        """Process noise of the wheels' turn rate in rad/s."""
        self.r_imu_angular = self.R_IMU_ANGULAR
        """Process noise of the IMU's turn rate in rad/s."""

        self._previous_imu_measurement: ImuMeasurement | None = None
        self._imu_angular_velocity: float | None = None
        self._imu_angular_velocity_time = 0.0
        self._imu_rotation_change_time = 0.0
        self._imu_frozen = False
        self._moving_since: float | None = None

        self._wheels.VELOCITY_MEASURED.subscribe(self._handle_velocity_measurement)
        if self._gnss is not None:
            self._gnss.NEW_MEASUREMENT.subscribe(self._handle_gnss_measurement)
        rosys.on_startup(self.reset)

    @property
    def frame(self) -> Frame3d:
        return self._pose_frame

    @property
    def pose(self) -> Pose:
        return self._pose

    @property
    def velocity(self) -> Velocity:
        """Last emitted velocity: the wheel speed the pose was just integrated with."""
        return self._velocity

    @property
    def prediction(self) -> Pose:
        return self.pose

    @property
    def uncertainty(self) -> tuple[float, float, float]:
        """Standard deviation of the pose estimate: x and y in meters, yaw in radians."""
        return (float(np.sqrt(self._Sxx[0, 0])),
                float(np.sqrt(self._Sxx[1, 1])),
                float(np.sqrt(self._Sxx[2, 2])))

    def pose_at(self, time: float) -> Pose:
        """Return the estimated pose at the given ``time``, interpolated from the history.

        Convenience wrapper around :meth:`state_at` for callers that only need the pose (e.g. to
        project a time-stamped camera detection into the world at its capture time).
        """
        return self.state_at(time)[0]

    def state_at(self, time: float) -> tuple[Pose, np.ndarray]:
        """Return the estimated pose and covariance at the given ``time``, interpolated from the history.

        Useful to project time-stamped measurements (e.g. camera detections) or to re-apply a latent
        GNSS update with the filter state as it was when the measurement was taken, instead of the live
        state. A single pass over the history yields both pose and covariance. Outside the buffered window
        the result is clamped to the oldest/newest available estimate. The returned ``Pose`` is a fresh
        object stamped with the requested ``time`` and the covariance is a fresh array; neither aliases
        the live internal state.
        """
        if not self._pose_history:
            return Pose(x=self._pose.x, y=self._pose.y, yaw=self._pose.yaw, time=time), self._Sxx.copy()
        if time >= self._pose_history[-1][0]:
            _, state, covariance = self._pose_history[-1]
            return self._pose_from_state(state, time), covariance.copy()
        oldest_time, oldest_state, oldest_covariance = self._pose_history[0]
        if time <= oldest_time:
            return self._pose_from_state(oldest_state, time), oldest_covariance.copy()
        previous_time, previous_state, previous_covariance = oldest_time, oldest_state, oldest_covariance
        for current_time, current_state, current_covariance in self._pose_history:
            if previous_time <= time <= current_time:
                span = current_time - previous_time
                alpha = (time - previous_time) / span if span > 0 else 0.0
                x = previous_state[0, 0] + alpha * (current_state[0, 0] - previous_state[0, 0])
                y = previous_state[1, 0] + alpha * (current_state[1, 0] - previous_state[1, 0])
                yaw = previous_state[2, 0] + alpha * rosys.helpers.angle(previous_state[2, 0], current_state[2, 0])
                # convex combination of two PSD matrices stays PSD
                covariance = previous_covariance + alpha * (current_covariance - previous_covariance)
                return Pose(x=x, y=y, yaw=yaw, time=time), covariance
            previous_time, previous_state, previous_covariance = current_time, current_state, current_covariance
        _, state, covariance = self._pose_history[-1]  # unreachable: time is within the window
        return self._pose_from_state(state, time), covariance.copy()

    @staticmethod
    def _pose_from_state(state: np.ndarray, time: float) -> Pose:
        return Pose(x=state[0, 0], y=state[1, 0], yaw=state[2, 0], time=time)

    def backup_to_dict(self) -> dict[str, Any]:
        return {
            'r_odom_along': self.r_odom_along,
            'r_odom_across': self.r_odom_across,
            'r_odom_angular': self.r_odom_angular,
            'r_imu_angular': self.r_imu_angular,
        }

    def restore_from_dict(self, data: dict[str, Any]) -> None:
        self.r_odom_along = data.get('r_odom_along', self.R_ODOM_ALONG)
        self.r_odom_across = data.get('r_odom_across', self.R_ODOM_ACROSS)
        self.r_odom_angular = data.get('r_odom_angular', self.R_ODOM_ANGULAR)
        self.r_imu_angular = data.get('r_imu_angular', self.R_IMU_ANGULAR)

    async def _handle_velocity_measurement(self, velocities: list[Velocity]) -> None:
        """Implements the 'prediction' step of the Kalman filter."""
        for velocity in velocities:
            dt = velocity.time - self._pose_timestamp
            self._pose_timestamp = velocity.time
            if velocity.linear == 0 and velocity.angular == 0 and self._first_prediction_done:
                # NOTE: The robot is not moving, so we don't need to update the state
                self._previous_imu_measurement = self._imu.last_measurement if self._imu is not None else None
                self._imu_angular_velocity = None
                self._imu_rotation_change_time = rosys.time()
                self._imu_frozen = False
                self._moving_since = None
                self._emit_velocity(Velocity(linear=0.0, angular=0.0, time=velocity.time))
                continue

            if self._moving_since is None:
                self._moving_since = velocity.time
            v = velocity.linear
            omega = velocity.angular
            r_angular = self.r_odom_angular
            if not self.ignore_imu and self._imu is not None:
                imu_omega = self._get_imu_angular_velocity(omega)
                if imu_omega is not None:
                    omega = imu_omega
                    r_angular = self.r_imu_angular

            theta = self._x[2, 0]
            theta_new = theta + omega * dt
            theta_avg = (theta + theta_new) / 2  # Average orientation

            self._x[0, 0] += v * np.cos(theta_avg) * dt
            self._x[1, 0] += v * np.sin(theta_avg) * dt
            self._x[2, 0] = theta_new

            F = np.array([
                [1, 0, -v * np.sin(theta_avg) * dt],
                [0, 1, v * np.cos(theta_avg) * dt],
                [0, 0, 1],
            ])

            R = np.zeros((3, 3))
            R[:2, :2] = self._position_noise(v=v, omega=omega, heading=theta_avg, dt=dt)
            R[2, 2] = (r_angular * dt)**2
            self._Sxx = F @ self._Sxx @ F.T + R
            # velocity first: an odometer anchored on POSE_UPDATED must already hold this step
            self._emit_velocity(Velocity(linear=v, angular=omega, time=velocity.time))
            self._update_frame()
            self._first_prediction_done = True

    def _position_noise(self, *, v: float, omega: float, heading: float, dt: float) -> np.ndarray:
        """Position variance added by one prediction step, growing with the distance the tracks travel.

        Counting the tracks rather than the body lets a turn on the spot, where the tracks scrub most, add noise too.
        """
        track_travel = (abs(v) + self._track_width / 2 * abs(omega)) * dt
        rotation = np.array([[np.cos(heading), -np.sin(heading)],
                             [np.sin(heading), np.cos(heading)]])
        return rotation @ np.diag([self.r_odom_along, self.r_odom_across]) @ rotation.T * track_travel

    def _emit_velocity(self, velocity: Velocity) -> None:
        self._velocity = velocity
        self.VELOCITY_MEASURED.emit([velocity])

    def _get_imu_angular_velocity(self, wheel_omega: float) -> float | None:
        """The IMU's turn rate between its last two measurements, held for the wheel steps until the next one.

        ``None`` leaves the turn rate to the wheels: before the first rate, once the hold has expired, and while
        the wheels turn but the IMU orientation stays put, as with a failed IMU whose last values keep being reported.
        Once such an IMU moves again, its first changed measurement only becomes the new starting point.
        """
        if self._imu is None or self._imu.last_measurement is None:
            return None
        new_imu_measurement = self._imu.last_measurement
        if self._previous_imu_measurement is None:
            self._previous_imu_measurement = new_imu_measurement
            self._imu_rotation_change_time = rosys.time()
            return None
        # the robot stood still until it moved off, so the yaw changed only since then
        turn_start = max(self._previous_imu_measurement.time, self._moving_since or 0.0)
        imu_dt = new_imu_measurement.time - turn_start
        if imu_dt > 0:
            if new_imu_measurement.rotation != self._previous_imu_measurement.rotation:
                self._imu_rotation_change_time = rosys.time()
                if self._imu_frozen:
                    # the wheels already turned the heading while frozen, so the yaw missed meanwhile must not count
                    self._imu_frozen = False
                    self._previous_imu_measurement = new_imu_measurement
                    self._imu_angular_velocity = None
                    return None
            imu_dtheta = rosys.helpers.angle(self._previous_imu_measurement.rotation.yaw,
                                             new_imu_measurement.rotation.yaw)
            self._imu_angular_velocity = imu_dtheta / imu_dt
            self._imu_angular_velocity_time = rosys.time()
            self._previous_imu_measurement = new_imu_measurement
        now = rosys.time()
        if now - self._imu_angular_velocity_time > self.IMU_HOLD_DURATION:
            return None
        if abs(wheel_omega) > self.IMU_FROZEN_TURN_RATE and now - self._imu_rotation_change_time > self.IMU_HOLD_DURATION:
            self._imu_frozen = True
            return None
        return self._imu_angular_velocity

    def _handle_gnss_measurement(self, gnss_measurement: GnssMeasurement) -> None:
        """Triggers the 'update' step of the Kalman filter."""
        if self.ignore_gnss:
            return
        if not np.isfinite(gnss_measurement.heading_std_dev):
            # normally we would only handle the position if no heading is available,
            # but the Feldfreund needs the rtk accuracy to function properly
            return
        pose, r_xy, r_theta = self._get_local_pose_and_uncertainty(gnss_measurement)
        if self.auto_tilt_correction and isinstance(self._imu, Imu) and not self.ignore_imu and self._imu.last_measurement is not None:
            pose = self._correct_gnss_with_imu(pose)
        # The measurement reflects the pose at the moment of the fix, so compare it against the
        # estimate from that time instead of the live pose. Fusing against the live pose would pull
        # the state backwards by ~v*latency along the driving direction (out-of-sequence update).
        # The gain is computed from the current covariance, which barely changes over the latency.
        # On hardware ``measurement.time`` is the arrival time (≈ now), while the true latency lives
        # in ``measurement.age`` (fix epoch - now); ``now + age`` recovers the fix epoch on both
        # hardware and simulation and adapts to each system's (variable) latency without a constant.
        fix_time = rosys.time() + gnss_measurement.age
        reference, _ = self.state_at(fix_time)
        yaw_measurement = reference.yaw + rosys.helpers.angle(reference.yaw, pose.yaw)
        variance = np.array([r_xy, r_xy, r_theta], dtype=np.float64)**2
        if gnss_measurement.gps_quality == GpsQuality.RTK_FIXED:
            z = [[pose.x], [pose.y], [yaw_measurement]]
            h = [[reference.x], [reference.y], [reference.yaw]]
            H = np.eye(3)
            Q = np.diag(variance)
        else:
            # without RTK fixed the position sits offset by decimetres for minutes; only its uncertainty is honest
            z = [[yaw_measurement]]
            h = [[reference.yaw]]
            H = np.array([[0.0, 0.0, 1.0]])
            Q = np.diag(variance[2:])
        self._update(z=np.array(z), h=np.array(h), H=H, Q=Q)
        self._keep_pose_variance_at_least(variance)
        self._update_frame()

    def _get_local_pose_and_uncertainty(self, gnss_measurement: GnssMeasurement) -> tuple[Pose, float, float]:
        pose = gnss_measurement.pose.to_local()
        pose.yaw = self._x[2, 0] + rosys.helpers.angle(self._x[2, 0], pose.yaw)
        r_xy = (gnss_measurement.latitude_std_dev + gnss_measurement.longitude_std_dev) / 2
        r_theta = np.deg2rad(gnss_measurement.heading_std_dev)
        return pose, r_xy, r_theta

    def _correct_gnss_with_imu(self, pose: Pose) -> Pose:
        assert isinstance(self._imu, Imu)
        assert self._imu.last_measurement is not None
        assert self._gnss_config is not None
        roll = self._imu.last_measurement.rotation.roll
        pitch = self._imu.last_measurement.rotation.pitch
        antenna_roll_correction = Pose(x=0, y=self._gnss_config.y * (1 - np.cos(roll)), yaw=0)
        height_correction = Pose(x=self._gnss_config.z * np.sin(-pitch),
                                 y=self._gnss_config.z * np.sin(roll), yaw=0)
        return pose.transform_pose(antenna_roll_correction).transform_pose(height_correction)

    def _update(self, *, z: np.ndarray, h: np.ndarray, H: np.ndarray, Q: np.ndarray) -> None:
        S = H @ self._Sxx @ H.T + Q
        # Use Cholesky decomposition for numerical stability
        try:
            L = np.linalg.cholesky(S)
            K = self._Sxx @ H.T @ np.linalg.solve(L.T, np.linalg.solve(L, np.eye(S.shape[0])))
        except np.linalg.LinAlgError:
            S += np.eye(S.shape[0]) * 1e-6
            L = np.linalg.cholesky(S)
            K = self._Sxx @ H.T @ np.linalg.solve(L.T, np.linalg.solve(L, np.eye(S.shape[0])))
        self._x = self._x + K @ (z - h)
        # Joseph form keeps the covariance symmetric and positive semi-definite, unlike the
        # naive (I - K H) P which drifts into asymmetry and negative eigenvalues (#348, #372)
        A = np.eye(self._Sxx.shape[0]) - K @ H
        self._Sxx = A @ self._Sxx @ A.T + K @ Q @ K.T
        self._Sxx = (self._Sxx + self._Sxx.T) / 2  # remove residual asymmetry from floating-point error

    def _keep_pose_variance_at_least(self, floor: np.ndarray) -> None:
        """Raise the x, y and yaw variances to ``floor`` where they have fallen below it.

        A GNSS error persists for minutes, so a hundred fixes know the pose no better than one does;
        fused as independent measurements they would shrink the variance without bound.
        """
        shortfall = np.maximum(floor - np.diag(self._Sxx), 0.0)
        self._Sxx += np.diag(shortfall)

    def _update_frame(self) -> None:
        self._pose_frame.x = self._x[0, 0]
        self._pose_frame.y = self._x[1, 0]
        self._pose_frame.rotation = Rotation.from_euler(0, 0, self._x[2, 0])
        # replaced, not mutated: whoever holds `pose` or an emitted payload keeps the value of that update
        self._pose = Pose(x=self._x[0, 0], y=self._x[1, 0], yaw=self._x[2, 0], time=self._pose_timestamp)
        self._record_pose_history()
        self.FRAME_UPDATED.emit(self._pose_frame)
        self.POSE_UPDATED.emit(self._pose)

    def _record_pose_history(self) -> None:
        entry = (self._pose_timestamp, self._x.copy(), self._Sxx.copy())
        # predict and the following GNSS update share a timestamp; keep only the corrected state
        # (both come from the same _pose_timestamp value, so exact float equality is intentional)
        if self._pose_history and self._pose_history[-1][0] == self._pose_timestamp:
            self._pose_history[-1] = entry
        else:
            self._pose_history.append(entry)
        cutoff = self._pose_timestamp - self.POSE_HISTORY_DURATION
        while len(self._pose_history) > 1 and self._pose_history[0][0] < cutoff:
            self._pose_history.popleft()

    async def reset(self, *, gnss_timeout: float = 2.0) -> None:
        reset_pose = Pose(x=0.0, y=0.0, yaw=0.0, time=rosys.time())
        r_xy = 0.0
        r_theta = 0.0
        if isinstance(self._wheels, WheelsSimulation):
            self._wheels.pose = reset_pose
        if self._gnss is not None and not self.ignore_gnss:
            try:
                # pylint: disable=protected-access
                if isinstance(self._gnss, GnssSimulation):
                    last_latency = self._gnss._latency
                    self._gnss._latency = 0.0
                await self._gnss.NEW_MEASUREMENT.emitted(gnss_timeout)
                assert self._gnss.last_measurement is not None
                reset_pose, r_xy, r_theta = self._get_local_pose_and_uncertainty(self._gnss.last_measurement)
                if isinstance(self._gnss, GnssSimulation):
                    self._gnss._latency = last_latency
                # pylint: enable=protected-access
            except TimeoutError:
                self.log.error('GNSS timeout while resetting position. Activate ignore_gnss to use zero position.')
                return
            except AssertionError:
                self.log.error('''GNSS measurement is not available while resetting position.
                               Activate ignore_gnss to use zero position.''')
                return
        self._reset(x=reset_pose.x, y=reset_pose.y, yaw=reset_pose.yaw, r_xy=r_xy, r_theta=r_theta)

    def _reset(self, *, x: float = 0.0, y: float = 0.0, yaw: float = 0.0, r_xy: float = 0.0, r_theta: float = 0.0) -> None:
        self._x[:, 0] = [x, y, yaw]
        variance = np.array([r_xy, r_xy, r_theta], dtype=np.float64)**2
        self._Sxx.fill(0)
        np.fill_diagonal(self._Sxx, variance)
        self._pose_timestamp = rosys.time()
        self._pose_history.clear()  # the pose jumps discontinuously, so past estimates are invalid
        self._update_frame()

    def developer_ui(self) -> None:
        with ui.column():
            ui.label('Kalman Filter').classes('text-center text-bold')
            with ui.grid(columns=2).classes('w-full gap-0'):
                ui.label().bind_text_from(self, 'pose', lambda p: f'x: {p.x:.3f}m')
                ui.label().bind_text_from(self, 'uncertainty', lambda u: f'± {u[0]:.3f}m')
                ui.label().bind_text_from(self, 'pose', lambda p: f'y: {p.y:.3f}m')
                ui.label().bind_text_from(self, 'uncertainty', lambda u: f'± {u[1]:.3f}m')
                ui.label().bind_text_from(self, 'pose', lambda p: f'θ: {p.yaw_deg:.2f}°')
                ui.label().bind_text_from(self, 'uncertainty', lambda u: f'± {np.rad2deg(u[2]):.2f}°')
                ui.label().bind_text_from(self, '_velocity', lambda v: f'v: {v.linear:.2f}m/s')
                ui.label().bind_text_from(self, '_velocity', lambda v: f'ω: {np.rad2deg(v.angular):.1f}°/s')

            with ui.grid(columns=2).classes('w-full'):
                ui.checkbox('Ignore GNSS', value=self.ignore_gnss).props('dense color=red').classes('col-span-2') \
                    .bind_value(self, 'ignore_gnss').tooltip('Ignore GNSS measurements. When deactivated, reset the filter for better positioning.')
                ui.checkbox('Ignore IMU', value=self.ignore_imu).props('dense color=red').classes('col-span-2') \
                    .bind_value(self, 'ignore_imu')
                ui.checkbox('Correct GNSS with IMU', value=self.auto_tilt_correction).props('dense').classes('col-span-2') \
                    .bind_value(self, 'auto_tilt_correction')
                with ui.column().classes('w-24 gap-0'):
                    ui.number(label='R along', min=0, step=1e-5, format='%.5f', suffix='m²/m', value=self.r_odom_along, on_change=self.request_backup) \
                        .bind_value(self, 'r_odom_along')
                with ui.column().classes('w-24 gap-0'):
                    ui.number(label='R across', min=0, step=1e-5, format='%.5f', suffix='m²/m', value=self.r_odom_across, on_change=self.request_backup) \
                        .bind_value(self, 'r_odom_across')
                with ui.column().classes('w-24 gap-0'):
                    ui.number(label='R ω odom', min=0, step=0.01, format='%.3f', suffix='°/s', value=np.rad2deg(self.r_odom_angular), on_change=self.request_backup) \
                        .bind_value(self, 'r_odom_angular', forward=np.deg2rad, backward=np.rad2deg)  # type: ignore[arg-type]
                with ui.column().classes('w-24 gap-0'):
                    ui.number(label='R ω imu', min=0, step=0.01, format='%.3f', suffix='°/s', value=np.rad2deg(self.r_imu_angular), on_change=self.request_backup) \
                        .bind_value(self, 'r_imu_angular', forward=np.deg2rad, backward=np.rad2deg)  # type: ignore[arg-type]

            ui.button('Reset', on_click=self.reset) \
                .tooltip('Reset the position to the GNSS measurement or zero position if GNSS is not available or ignored.')
