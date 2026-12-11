import numpy as np
import pytest
import rosys
from rosys.driving import PoseProvider
from rosys.geometry import Pose, Velocity
from rosys.hardware import GnssSimulation, ImuSimulation, WheelsSimulation
from rosys.hardware.gnss import GpsQuality
from rosys.testing import forward

RTK_STD_DEV = 0.008


async def test_covariance_stays_positive_semidefinite(devkit_system):
    """Regression test for #348 (cholesky: matrix not positive definite) and
    #372 (invalid value in matmul).

    Both stem from the naive covariance update ``P = (I - K H) P``: while driving
    forward, ``F`` couples position and heading, so ``P`` gains off-diagonal terms
    and the naive update lets it drift into an asymmetric, non-positive-definite
    matrix (even negative variances). That makes ``cholesky(S)`` fail and, once the
    resulting garbage turns into NaN, propagates into the predict step ``F @ P @ F.T``.

    The covariance must stay symmetric, positive semi-definite and finite throughout.
    """
    s = devkit_system

    async def drive_curve():
        for _ in range(400):
            await s.driver.wheels.drive(0.3, 0.3)  # forward + turn couples position and heading
            await rosys.sleep(0.1)
    s.automator.start(drive_curve())
    await forward(until=lambda: s.automator.is_running)

    for _ in range(200):
        await forward(0.2)
        covariance = s.robot_locator._Sxx
        assert np.all(np.isfinite(covariance)), f'covariance must stay finite:\n{covariance}'
        eigenvalues = np.linalg.eigvalsh((covariance + covariance.T) / 2)
        scale = max(float(eigenvalues.max()), 1e-30)
        assert eigenvalues.min() >= -1e-9 * scale, \
            f'covariance must stay positive semi-definite, got eigenvalues {eigenvalues}:\n{covariance}'
        asymmetry = float(np.max(np.abs(covariance - covariance.T)))
        assert asymmetry <= 1e-9 * scale, f'covariance must stay symmetric (asymmetry {asymmetry:.2e}):\n{covariance}'


async def test_covariance_stays_finite_while_driving(devkit_system):
    """Regression test for #372: the predict step ``F @ P @ F.T`` must never see NaN/Inf."""
    s = devkit_system

    async def drive_curve():
        for _ in range(400):
            await s.driver.wheels.drive(0.3, 0.3)
            await rosys.sleep(0.1)
    s.automator.start(drive_curve())
    await forward(until=lambda: s.automator.is_running)
    for _ in range(200):
        await forward(0.2)
        assert np.all(np.isfinite(s.robot_locator._Sxx)), 'covariance turned non-finite'
        assert np.all(np.isfinite(s.robot_locator._x)), 'state turned non-finite'


async def test_dead_reckoning_integrates_odometry(devkit_system):
    """Without GNSS the prediction step alone must move the pose along the driven odometry."""
    s = devkit_system
    s.robot_locator.ignore_gnss = True
    await s.driver.wheels.drive(0.2, 0.0)
    await forward(5.0)
    await s.driver.wheels.drive(0.0, 0.0)
    await forward(0.5)
    assert s.robot_locator.pose.x == pytest.approx(s.feldfreund.wheels.pose.x, abs=0.02)
    assert s.robot_locator.pose.y == pytest.approx(0.0, abs=0.02)
    assert s.robot_locator.pose.x > 0.5  # actually moved


async def test_heading_follows_the_imu_when_slipping_tracks_overstate_a_turn(devkit_system):
    """Turning on the spot without GNSS while the tracks slip, the heading follows the IMU rather than the
    wheels, also between IMU measurements, which arrive less often than the wheel speeds."""
    s = devkit_system
    s.robot_locator.ignore_gnss = True
    s.feldfreund.wheels.slip_factor_left = 0.3
    s.feldfreund.wheels.slip_factor_right = 0.3
    await s.driver.wheels.drive(0.0, 0.5)
    await forward(5.0)
    await s.driver.wheels.drive(0.0, 0.0)
    await forward(0.5)
    assert s.robot_locator.pose.yaw == pytest.approx(s.feldfreund.wheels.pose.yaw, abs=np.deg2rad(2))


async def test_heading_follows_the_imu_through_stops_between_turns(devkit_system):
    """Turning in short bursts with stops in between, as at every weed, the heading keeps up with the IMU
    after each stop instead of starting from a turn rate spread over the whole standstill."""
    s = devkit_system
    s.robot_locator.ignore_gnss = True
    for _ in range(5):
        await s.driver.wheels.drive(0.0, 0.5)
        await forward(1.0)
        await s.driver.wheels.drive(0.0, 0.0)
        await forward(1.0)
    assert s.robot_locator.pose.yaw == pytest.approx(s.feldfreund.wheels.pose.yaw, abs=np.deg2rad(3))


async def test_heading_follows_the_tracks_when_the_imu_freezes(devkit_system, imu: ImuSimulation):
    """Turning on the spot without GNSS while the IMU keeps reporting the same orientation, as a failed IMU does,
    the tracks take over the heading instead of the locator standing still at the frozen yaw.
    Once the IMU reports again, the locator keeps turning with it without counting the frozen turn a second time."""
    s = devkit_system
    s.robot_locator.ignore_gnss = True
    working_imu_pose = imu.pose_provider
    imu.pose_provider = WheelsSimulation()
    await s.driver.wheels.drive(0.0, 0.5)
    await forward(2.0)
    assert s.robot_locator.pose.yaw == pytest.approx(s.feldfreund.wheels.pose.yaw, abs=np.deg2rad(8))

    imu.pose_provider = working_imu_pose
    await forward(1.0)
    assert s.robot_locator.pose.yaw == pytest.approx(s.feldfreund.wheels.pose.yaw, abs=np.deg2rad(12))


async def test_standstill_freezes_state(devkit_system):
    """At standstill the prediction step is skipped, so pose and covariance must not drift."""
    s = devkit_system
    s.robot_locator.ignore_gnss = True
    await s.driver.wheels.drive(0.2, 0.0)
    await forward(1.0)
    await s.driver.wheels.drive(0.0, 0.0)
    await forward(0.5)
    pose_before = s.robot_locator.pose
    covariance_before = s.robot_locator._Sxx.copy()
    await forward(3.0)
    assert s.robot_locator.pose.x == pytest.approx(pose_before.x, abs=1e-9)
    assert s.robot_locator.pose.y == pytest.approx(pose_before.y, abs=1e-9)
    assert s.robot_locator.pose.yaw == pytest.approx(pose_before.yaw, abs=1e-9)
    np.testing.assert_array_equal(s.robot_locator._Sxx, covariance_before)


async def test_uncertainty_is_reported_as_a_standard_deviation(devkit_system):
    """A reset adopts the measurement noise of the fix it snaps to, so the reported uncertainty must
    come back as that noise itself, in meters and radians, and not as its square."""
    s = devkit_system
    s.robot_locator._reset(r_xy=0.3, r_theta=0.2)
    assert s.robot_locator.uncertainty == pytest.approx((0.3, 0.3, 0.2))


async def test_uncertainty_grows_during_dead_reckoning(devkit_system):
    """Driving without GNSS corrections must increase the pose uncertainty."""
    s = devkit_system
    s.robot_locator.ignore_gnss = True
    await s.driver.wheels.drive(0.2, 0.0)
    await forward(0.5)
    uncertainty_before = sum(s.robot_locator.uncertainty)
    await forward(5.0)
    uncertainty_after = sum(s.robot_locator.uncertainty)
    assert uncertainty_after > uncertainty_before


async def test_dead_reckoning_is_as_unsure_sideways_whichever_way_the_row_points(devkit_system):
    """Without GNSS the pose grows the same cross-track uncertainty along a map axis as on a diagonal,
    so a later fix can correct a sideways drift on any row instead of being blamed on something else."""
    s = devkit_system
    cross_track_variances = []
    for yaw in (0.0, np.pi / 4):
        s.feldfreund.gnss.is_connected = True
        rosys.background_tasks.create(s.robot_locator.reset(), name='reset_locator')
        await forward(1.0)
        s.feldfreund.wheels.pose = Pose(x=0.0, y=0.0, yaw=yaw)
        await forward(1.0)
        s.feldfreund.gnss.is_connected = False
        await s.driver.wheels.drive(0.2, 0.0)
        await forward(5.0)
        await s.driver.wheels.stop()
        pose, covariance = s.robot_locator.state_at(rosys.time())
        sideways = np.array([-np.sin(pose.yaw), np.cos(pose.yaw)])
        cross_track_variances.append(sideways @ covariance[:2, :2] @ sideways)
    along_axis, diagonal = cross_track_variances
    assert along_axis > 0
    assert along_axis == pytest.approx(diagonal, rel=0.1)


async def test_dead_reckoning_grows_uncertainty_with_distance_not_time(devkit_system):
    """One metre without GNSS leaves the same along-track uncertainty whether it is crept or driven briskly,
    so a slow robot does not pause after a few centimetres nor a fast one run far before it does."""
    s = devkit_system
    along_track_variances = []
    for speed in (0.05, 0.2):
        pose, covariance = await _dead_reckon(s, linear=speed, angular=0.0, duration=1.0 / speed)
        heading = np.array([np.cos(pose.yaw), np.sin(pose.yaw)])
        along_track_variances.append(heading @ covariance[:2, :2] @ heading)
    slow, fast = along_track_variances
    assert slow == pytest.approx(fast, rel=0.1)


async def test_turning_on_the_spot_grows_position_uncertainty(devkit_system):
    """Without GNSS a turn on the spot, where the tracks scrub most, makes the position less certain."""
    s = devkit_system
    _, covariance = await _dead_reckon(s, linear=0.0, angular=0.5, duration=3.0)
    assert covariance[0, 0] + covariance[1, 1] > 2.5e-4


async def _dead_reckon(s, *, linear: float, angular: float, duration: float) -> tuple[Pose, np.ndarray]:
    s.feldfreund.gnss.is_connected = True
    rosys.background_tasks.create(s.robot_locator.reset(), name='reset_locator')
    await forward(1.0)
    _, covariance_at_reset = s.robot_locator.state_at(rosys.time())
    s.feldfreund.gnss.is_connected = False
    await s.driver.wheels.drive(linear, angular)
    await forward(duration)
    await s.driver.wheels.stop()
    pose, covariance = s.robot_locator.state_at(rosys.time())
    return pose, covariance - covariance_at_reset


async def test_gnss_corrects_injected_error(devkit_system):
    """A GNSS update must pull an injected pose error back towards the measurement."""
    s = devkit_system
    await forward(2.0)  # let the filter settle at the origin
    s.robot_locator._x[1, 0] = 1.0  # inject a 1 m error in y
    s.robot_locator._update_frame()
    assert s.robot_locator.pose.y == pytest.approx(1.0, abs=1e-6)
    await s.driver.wheels.drive(0.2, 0.0)
    await forward(5.0)
    await s.driver.wheels.drive(0.0, 0.0)
    assert s.robot_locator.pose.y == pytest.approx(0.0, abs=0.05)


async def test_a_standing_robot_is_no_surer_than_a_single_fix(devkit_system, gnss):
    """Standing for a minute under RTK, the robot must not claim to know its position better than the
    receiver's own standard deviation, however many fixes it has fused."""
    s = devkit_system
    await _settle_under_rtk(s, gnss)
    await forward(60.0)
    x, y, _ = s.robot_locator.uncertainty
    assert min(x, y) >= RTK_STD_DEV - 1e-9


async def test_driving_in_dgps_reports_the_receivers_uncertainty(devkit_system, gnss):
    """Driving with DGPS fixes, the reported uncertainty must stay at the receiver's decimetres,
    so whoever checks it sees that the pose is not good enough for field work."""
    s = devkit_system
    _fall_back_to_dgps(s, gnss, offset=0.5, std_dev=0.3)
    await s.driver.wheels.drive(0.05, 0.0)
    for _ in range(60):
        await forward(1.0)
        x, y, _ = s.robot_locator.uncertainty
        assert min(x, y) >= 0.3 - 1e-9


async def test_offset_dgps_fixes_do_not_pull_the_pose_away(devkit_system, gnss):
    """Driving for a minute on DGPS fixes that sit half a metre to the side, the pose must keep following
    the wheels instead of the fixes."""
    s = devkit_system
    await _settle_under_rtk(s, gnss)
    _fall_back_to_dgps(s, gnss, offset=0.5, std_dev=0.3)
    await s.driver.wheels.drive(0.05, 0.0)
    await forward(60.0)
    assert s.robot_locator.pose.distance(s.feldfreund.wheels.pose) < 0.02


async def test_dgps_still_corrects_the_heading(devkit_system, gnss):
    """Without RTK the GNSS heading is still fused, so an injected heading error must shrink while driving."""
    s = devkit_system
    await _settle_under_rtk(s, gnss)
    _fall_back_to_dgps(s, gnss, offset=0.5, std_dev=0.3)
    s.robot_locator._x[2, 0] += np.deg2rad(5.0)
    s.robot_locator._update_frame()
    await s.driver.wheels.drive(0.05, 0.0)
    await forward(10.0)
    assert abs(rosys.helpers.angle(s.feldfreund.wheels.pose.yaw, s.robot_locator.pose.yaw)) < np.deg2rad(0.5)


async def _settle_under_rtk(s, gnss: GnssSimulation) -> None:
    """Give the receiver an RTK fix's noise and drive a little, so the filter starts from a realistic uncertainty."""
    gnss._lat_std_dev = gnss._lon_std_dev = RTK_STD_DEV
    await s.driver.wheels.drive(0.05, 0.0)
    await forward(2.0)
    await s.driver.wheels.stop()


def _fall_back_to_dgps(s, gnss: GnssSimulation, *, offset: float, std_dev: float) -> None:
    """Let the receiver report DGPS fixes that sit ``offset`` metres to the robot's left."""
    gnss.pose_provider = _OffsetPoseProvider(s.feldfreund.wheels, offset)
    gnss._lat_std_dev = gnss._lon_std_dev = std_dev
    gnss._gps_quality = GpsQuality.DGPS


class _OffsetPoseProvider:
    def __init__(self, truth: PoseProvider, offset: float) -> None:
        self._truth = truth
        self._offset = offset
        self.POSE_UPDATED = truth.POSE_UPDATED

    @property
    def pose(self) -> Pose:
        return self._truth.pose.transform_pose(Pose(x=0.0, y=self._offset, yaw=0.0))


async def test_non_finite_heading_disables_update(devkit_system):
    """If the GNSS heading uncertainty is not finite, the update is skipped entirely
    (the Feldfreund relies on RTK heading), so an injected error must NOT be corrected
    even while driving (which otherwise keeps the Kalman gain alive)."""
    s = devkit_system
    await forward(2.0)
    s.feldfreund.gnss._heading_std_dev = np.inf
    await forward(1.0)  # flush a measurement so the guard is exercised
    s.robot_locator._x[1, 0] = 1.0
    s.robot_locator._update_frame()
    await s.driver.wheels.drive(0.2, 0.0)
    await forward(5.0)
    await s.driver.wheels.drive(0.0, 0.0)
    assert s.robot_locator.pose.y == pytest.approx(1.0, abs=1e-6)  # uncorrected (straight drive keeps y in odometry)


async def test_reset_snaps_pose_to_gnss(devkit_system):
    """Resetting must discard the current state and adopt the GNSS measurement.

    ``reset`` awaits a *new* GNSS measurement, which only arrives while simulated time
    advances, so it is run as a background task alongside ``forward``.
    """
    s = devkit_system
    s.robot_locator._x[:, 0] = [5.0, 5.0, 1.0]  # corrupt the state
    s.robot_locator._update_frame()
    rosys.background_tasks.create(s.robot_locator.reset(), name='reset_locator')
    await forward(3.0)
    assert s.robot_locator.pose.x == pytest.approx(s.feldfreund.wheels.pose.x, abs=0.05)
    assert s.robot_locator.pose.y == pytest.approx(s.feldfreund.wheels.pose.y, abs=0.05)


async def test_pose_at_returns_state_at_pose(devkit_system):
    """``pose_at`` is the pose-only convenience wrapper around ``state_at``."""
    s = devkit_system
    s.robot_locator.ignore_gnss = True
    await s.driver.wheels.drive(0.2, 0.0)
    await forward(1.5)
    requested = rosys.time() - 0.5
    pose = s.robot_locator.pose_at(requested)
    expected, _ = s.robot_locator.state_at(requested)
    assert pose.x == pytest.approx(expected.x)
    assert pose.y == pytest.approx(expected.y)
    assert pose.yaw == pytest.approx(expected.yaw)
    assert pose.time == requested


async def test_state_at_interpolates_past_pose(devkit_system):
    """``state_at`` must return the pose estimated at an earlier time, not the live pose."""
    s = devkit_system
    s.robot_locator.ignore_gnss = True
    await s.driver.wheels.drive(0.2, 0.0)
    await forward(1.5)
    now = rosys.time()
    current_x = s.robot_locator.pose.x
    past, _ = s.robot_locator.state_at(now - 1.0)
    assert past.x < current_x  # the earlier estimate is behind the current one
    assert past.x == pytest.approx(current_x - 0.2 * 1.0, abs=0.05)  # ~0.2 m/s over 1 s
    assert past.y == pytest.approx(0.0, abs=0.02)


async def test_state_at_clamps_to_current_for_future(devkit_system):
    """A timestamp at or beyond the newest estimate returns the newest estimate."""
    s = devkit_system
    s.robot_locator.ignore_gnss = True
    await s.driver.wheels.drive(0.2, 0.0)
    await forward(1.0)
    future, _ = s.robot_locator.state_at(rosys.time() + 10.0)
    assert future.x == pytest.approx(s.robot_locator.pose.x)
    assert future.yaw == pytest.approx(s.robot_locator.pose.yaw)


async def test_pose_history_is_time_windowed(devkit_system):
    """The buffer keeps only roughly ``POSE_HISTORY_DURATION`` seconds of estimates."""
    s = devkit_system
    s.robot_locator.ignore_gnss = True
    await s.driver.wheels.drive(0.2, 0.0)
    await forward(5.0)
    history = s.robot_locator._pose_history
    assert len(history) > 1
    span = history[-1][0] - history[0][0]
    assert span <= s.robot_locator.POSE_HISTORY_DURATION + 0.5


async def test_state_at_interpolates_yaw_across_turn(devkit_system):
    """Yaw must be interpolated with wrap-around handling while turning."""
    s = devkit_system
    s.robot_locator.ignore_gnss = True
    await s.driver.wheels.drive(0.0, 0.3)  # turn in place
    await forward(1.5)
    now = rosys.time()
    current_yaw = s.robot_locator.pose.yaw
    past, _ = s.robot_locator.state_at(now - 1.0)
    assert abs(past.yaw) < abs(current_yaw)  # earlier in the turn ⇒ smaller angle


async def test_reset_clears_pose_history(devkit_system):
    """Resetting discards the buffered estimates so interpolation never crosses the jump."""
    s = devkit_system
    s.robot_locator.ignore_gnss = True
    await s.driver.wheels.drive(0.2, 0.0)
    await forward(1.0)
    assert len(s.robot_locator._pose_history) > 1
    s.robot_locator._reset()
    assert len(s.robot_locator._pose_history) == 1  # only the post-reset estimate remains


async def test_state_at_with_empty_history_returns_live_pose(devkit_system):
    """With no buffered estimates ``_state_at`` falls back to the live state, stamped with the requested time."""
    s = devkit_system
    s.robot_locator.ignore_gnss = True
    await s.driver.wheels.drive(0.2, 0.0)
    await forward(1.0)
    s.robot_locator._pose_history.clear()
    requested = rosys.time() - 0.5
    pose, covariance = s.robot_locator.state_at(requested)
    assert pose.x == pytest.approx(s.robot_locator.pose.x)
    assert pose.y == pytest.approx(s.robot_locator.pose.y)
    assert pose.yaw == pytest.approx(s.robot_locator.pose.yaw)
    assert pose.time == requested
    assert covariance == pytest.approx(s.robot_locator._Sxx)


async def test_state_at_does_not_alias_live_state(devkit_system):
    """The returned pose and covariance must be fresh objects; mutating them must not corrupt the filter."""
    s = devkit_system
    s.robot_locator.ignore_gnss = True
    await s.driver.wheels.drive(0.2, 0.0)
    await forward(1.0)
    live_x_before = s.robot_locator.pose.x
    buffered_covariance_before = s.robot_locator._pose_history[-1][2].copy()
    pose, covariance = s.robot_locator.state_at(rosys.time() + 10.0)  # future clamp → newest estimate
    assert pose is not s.robot_locator.pose
    pose.x += 100.0
    covariance += 100.0
    assert s.robot_locator.pose.x == pytest.approx(live_x_before)
    assert s.robot_locator._pose_history[-1][2] == pytest.approx(buffered_covariance_before)


async def test_state_at_matches_exact_history_timestamp(devkit_system):
    """Querying the exact timestamp of a buffered estimate returns that estimate unchanged."""
    s = devkit_system
    s.robot_locator.ignore_gnss = True
    await s.driver.wheels.drive(0.2, 0.0)
    await forward(1.5)
    middle_time, middle_state, middle_covariance = \
        list(s.robot_locator._pose_history)[len(s.robot_locator._pose_history) // 2]
    pose, covariance = s.robot_locator.state_at(middle_time)
    assert pose.x == pytest.approx(middle_state[0, 0])
    assert pose.y == pytest.approx(middle_state[1, 0])
    assert pose.yaw == pytest.approx(middle_state[2, 0])
    assert pose.time == middle_time
    assert covariance == pytest.approx(middle_covariance)


async def test_state_at_returns_growing_covariance(devkit_system):
    """Covariance is returned alongside the pose and accumulates over time without GNSS corrections."""
    s = devkit_system
    s.robot_locator.ignore_gnss = True
    await s.driver.wheels.drive(0.2, 0.0)
    await forward(1.5)
    now = rosys.time()
    _, past_covariance = s.robot_locator.state_at(now - 1.0)
    _, recent_covariance = s.robot_locator.state_at(now)
    assert past_covariance.shape == (3, 3)
    assert recent_covariance[0, 0] >= past_covariance[0, 0]  # uncertainty grows without corrections


async def test_pose_history_dedups_predict_and_update(devkit_system):
    """Predict and the following GNSS update share a timestamp, so the buffer must hold unique timestamps."""
    s = devkit_system  # GNSS active: every prediction is followed by a correction at the same timestamp
    await s.driver.wheels.drive(0.2, 0.0)
    await forward(2.0)
    timestamps = [entry[0] for entry in s.robot_locator._pose_history]
    assert len(timestamps) > 1
    assert len(timestamps) == len(set(timestamps))


async def test_gnss_latency_compensation_removes_along_track_lag(devkit_system):
    """A latent GNSS measurement is fused against the pose from its own timestamp, so the
    estimate stays aligned with ground truth instead of lagging behind by ~v*latency along
    the driving direction (which is what fusing against the live pose would produce)."""
    s = devkit_system
    s.feldfreund.gnss._latency = 0.3
    await forward(2.0)  # let the buffer fill and the filter settle
    await s.driver.wheels.drive(0.3, 0.0)
    await forward(10.0)
    true_x = s.feldfreund.wheels.pose.x
    # without compensation the estimate would trail by ~v*latency = 0.3 * 0.3 = 0.09 m
    assert s.robot_locator.pose.x == pytest.approx(true_x, abs=0.03)
    assert s.robot_locator.pose.y == pytest.approx(0.0, abs=0.03)


async def test_velocity_measured_reports_forward_speed(devkit_system):
    """Driving straight, the emitted velocity must match the driven speed."""
    s = devkit_system
    s.robot_locator.ignore_gnss = True
    measured: list[Velocity] = []
    s.robot_locator.VELOCITY_MEASURED.subscribe(measured.extend)
    await s.driver.wheels.drive(0.2, 0.0)
    await forward(2.0)
    assert measured[-1].linear == pytest.approx(0.2, abs=0.02)
    assert measured[-1].angular == pytest.approx(0.0, abs=0.02)


async def test_velocity_holds_the_driven_speed_through_gnss_noise(devkit_system, gnss):
    """At weeding speed the robot covers less ground between GNSS fixes than the fixes are noisy, so a
    velocity read off the corrected pose is mostly noise. The emitted velocity must still report the
    driven speed, because a tool that times a motion from it commits on a single sample."""
    s = devkit_system
    gnss._lat_std_dev = gnss._lon_std_dev = 0.008
    await s.driver.wheels.drive(0.01, 0.0)
    await forward(5.0)
    measured: list[Velocity] = []
    s.robot_locator.VELOCITY_MEASURED.subscribe(measured.extend)
    await forward(20.0)
    assert measured
    assert all(v.linear == pytest.approx(0.01, abs=0.001) for v in measured)


async def test_velocity_measured_reports_reverse_speed(devkit_system):
    """Driving in reverse, the projected linear velocity must come out negative."""
    s = devkit_system
    s.robot_locator.ignore_gnss = True
    measured: list[Velocity] = []
    s.robot_locator.VELOCITY_MEASURED.subscribe(measured.extend)
    await s.driver.wheels.drive(-0.2, 0.0)
    await forward(2.0)
    assert measured[-1].linear == pytest.approx(-0.2, abs=0.02)
    assert measured[-1].angular == pytest.approx(0.0, abs=0.02)


async def test_velocity_measured_reports_turn_rate(devkit_system):
    """Turning in place, the emitted velocity must report the (signed) angular rate and ~zero linear speed."""
    s = devkit_system
    s.robot_locator.ignore_gnss = True
    measured: list[Velocity] = []
    s.robot_locator.VELOCITY_MEASURED.subscribe(measured.extend)
    await s.driver.wheels.drive(0.0, 0.3)
    await forward(2.0)
    assert measured[-1].angular == pytest.approx(0.3, abs=0.03)
    assert measured[-1].linear == pytest.approx(0.0, abs=0.02)


async def test_velocity_measured_reports_negative_turn_rate(devkit_system):
    """A clockwise turn must yield a negative angular velocity (yaw-wrap sign correctness)."""
    s = devkit_system
    s.robot_locator.ignore_gnss = True
    measured: list[Velocity] = []
    s.robot_locator.VELOCITY_MEASURED.subscribe(measured.extend)
    await s.driver.wheels.drive(0.0, -0.3)
    await forward(2.0)
    assert measured[-1].angular == pytest.approx(-0.3, abs=0.03)
    assert measured[-1].linear == pytest.approx(0.0, abs=0.02)


async def test_velocity_measured_is_zero_at_standstill(devkit_system):
    """At standstill the provider must keep emitting, reporting zero velocity."""
    s = devkit_system
    s.robot_locator.ignore_gnss = True
    await s.driver.wheels.drive(0.2, 0.0)
    await forward(1.0)
    await s.driver.wheels.drive(0.0, 0.0)
    await forward(0.5)  # flush the stop through the filter
    measured: list[Velocity] = []
    s.robot_locator.VELOCITY_MEASURED.subscribe(measured.extend)
    await forward(1.0)
    assert measured  # still emitting while standing still
    assert all(v.linear == 0.0 and v.angular == 0.0 for v in measured)


async def test_velocity_measured_recovers_after_standstill(devkit_system):
    """A stop-and-go tool stops over its target and drives on, so the speed must be right from the first sample."""
    s = devkit_system
    s.robot_locator.ignore_gnss = True
    await s.driver.wheels.drive(0.2, 0.0)
    await forward(1.0)
    await s.driver.wheels.drive(0.0, 0.0)
    await forward(1.0)
    measured: list[Velocity] = []
    s.robot_locator.VELOCITY_MEASURED.subscribe(measured.extend)
    await s.driver.wheels.drive(0.2, 0.0)
    driving_since = rosys.time()
    await forward(1.0)
    moving = [v.linear for v in measured if v.time > driving_since]
    assert moving
    assert all(v == pytest.approx(0.2, abs=0.03) for v in moving)
