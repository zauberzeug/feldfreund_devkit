import math
from dataclasses import dataclass

from rosys.driving import DriveParameters


@dataclass(kw_only=True)
class TracksConfiguration:
    """Base configuration for Feldfreund tracks.

    ``max_wheel_speed`` [m/s] caps the faster track: beyond it linear and angular speed are scaled
    down together, so the robot keeps its curve and only gets slower. When set, the tracks also
    send it to Lizard, whose wheels module then needs the ``max_wheel_speed`` property.

    Defaults:
        name: 'wheels'
        is_left_reversed: False
        is_right_reversed: False
        width: 0.502
        max_wheel_speed: None (no limit)
    """
    name: str = 'wheels'
    is_left_reversed: bool = False
    is_right_reversed: bool = False
    width: float = 0.502
    max_wheel_speed: float | None = None

    def __post_init__(self) -> None:
        if self.max_wheel_speed is not None and not (math.isfinite(self.max_wheel_speed) and self.max_wheel_speed > 0):
            raise ValueError(f'max_wheel_speed must be a positive finite speed or None, not {self.max_wheel_speed}')


@dataclass(kw_only=True)
class ODriveTracksConfiguration(TracksConfiguration):
    """Configuration for ODrive-based tracks with four motors (front/back, left/right).

    Defaults:
        left_back_can_address: 0x000
        right_back_can_address: 0x100
        left_front_can_address: 0x200
        right_front_can_address: 0x300
        odrive_version: 4
        tooth_count: 15
        pitch: 0.033
        motor_gear_ratio: 12.52
        has_temperature_sensor: False
    """
    left_back_can_address: int = 0x000
    right_back_can_address: int = 0x100
    left_front_can_address: int = 0x200
    right_front_can_address: int = 0x300
    odrive_version: int = 4
    tooth_count: int = 15
    pitch: float = 0.033
    motor_gear_ratio: float = 12.52
    has_temperature_sensor: bool = False

    @property
    def m_per_tick(self) -> float:
        return self.tooth_count * self.pitch / self.motor_gear_ratio


def create_drive_parameters(*, linear_speed_limit: float = 0.3,
                            angular_speed_limit: float = 0.3,
                            minimum_turning_radius: float = 0.01,
                            can_drive_backwards: bool = False,
                            hook_offset: float = 0.20,
                            carrot_distance: float = 0.15,
                            carrot_step_fraction: float = 0.01,
                            carrot_offset: float = 0.35,
                            hook_bending_factor: float = 0.25,
                            curvature_feedforward_gain: float = 0.0,
                            minimum_drive_distance: float = 0.005,
                            throttle_at_end_distance: float = 0.2,
                            throttle_at_end_min_speed: float = 0.08,
                            **kwargs) -> DriveParameters:
    return DriveParameters(linear_speed_limit=linear_speed_limit,
                           angular_speed_limit=angular_speed_limit,
                           minimum_turning_radius=minimum_turning_radius,
                           can_drive_backwards=can_drive_backwards,
                           hook_offset=hook_offset,
                           carrot_distance=carrot_distance,
                           carrot_offset=carrot_offset,
                           carrot_step_fraction=carrot_step_fraction,
                           hook_bending_factor=hook_bending_factor,
                           curvature_feedforward_gain=curvature_feedforward_gain,
                           minimum_drive_distance=minimum_drive_distance,
                           throttle_at_end_distance=throttle_at_end_distance,
                           throttle_at_end_min_speed=throttle_at_end_min_speed,
                           **kwargs)
