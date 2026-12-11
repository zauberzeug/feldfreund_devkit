import math

import pytest
from rosys.geometry import Velocity
from rosys.hardware import WheelsSimulation
from rosys.hardware.communication import Communication

from feldfreund_devkit.config import FeldfreundConfiguration, ODriveTracksConfiguration, RobotBrainConfiguration
from feldfreund_devkit.feldfreund import FeldfreundHardware, FeldfreundSimulation
from feldfreund_devkit.hardware import TracksHardware, TracksSimulation

WIDTH = 0.5
MAX_WHEEL_SPEED = 0.3
SETTLING_TIME = 10.0
"""Long enough for the accelerating simulation to reach any target speed in one step."""


@pytest.mark.parametrize('use_acceleration', [False, True])
def test_the_simulated_robot_gets_the_configured_cap(use_acceleration: bool) -> None:
    """With and without acceleration, the simulated tracks carry the cap from the robot's configuration."""
    wheels = FeldfreundSimulation(_config(max_wheel_speed=MAX_WHEEL_SPEED), use_acceleration=use_acceleration).wheels

    assert isinstance(wheels, WheelsSimulation)
    assert wheels.max_wheel_speed == MAX_WHEEL_SPEED


async def test_the_accelerating_simulation_ramps_to_the_capped_command() -> None:
    """A curve beyond the limit is commanded capped and driven along the same curve once the ramp has settled."""
    wheels = TracksSimulation(WIDTH, max_wheel_speed=MAX_WHEEL_SPEED)
    commanded: list[Velocity] = []
    wheels.VELOCITY_COMMANDED.subscribe(commanded.append)

    await wheels.drive(0.4, 0.8)
    await wheels.step(SETTLING_TIME)

    for linear, angular in [(commanded[-1].linear, commanded[-1].angular), (wheels.linear_velocity, wheels.angular_velocity)]:
        left, right = _wheel_speeds(linear, angular, width=WIDTH)
        assert max(abs(left), abs(right)) == pytest.approx(MAX_WHEEL_SPEED)
        assert linear / angular == pytest.approx(0.4 / 0.8)


async def test_the_hardware_commands_the_capped_speed(rosys_integration: None) -> None:
    """The tracks send Lizard the cap as a safety net and command only speeds within it."""
    robot = FeldfreundHardware(_config(max_wheel_speed=MAX_WHEEL_SPEED), communication=_NoCommunication())
    commanded: list[Velocity] = []
    robot.wheels.VELOCITY_COMMANDED.subscribe(commanded.append)

    await robot.wheels.drive(0.4, 0.8)

    assert f'wheels.max_wheel_speed = {MAX_WHEEL_SPEED}' in robot.robot_brain.lizard_code
    assert isinstance(robot.wheels, TracksHardware)
    assert robot.wheels.max_wheel_speed == MAX_WHEEL_SPEED
    left, right = _wheel_speeds(commanded[-1].linear, commanded[-1].angular, width=robot.config.wheels.width)
    assert max(abs(left), abs(right)) == pytest.approx(MAX_WHEEL_SPEED)


def test_without_a_cap_lizard_gets_no_max_wheel_speed(rosys_integration: None) -> None:
    """Robots whose firmware lacks the property keep booting as long as no cap is configured."""
    robot = FeldfreundHardware(_config(max_wheel_speed=None), communication=_NoCommunication())

    assert 'max_wheel_speed' not in robot.robot_brain.lizard_code


@pytest.mark.parametrize('max_wheel_speed', [0.0, -0.3, math.inf, math.nan])
def test_a_cap_must_be_a_positive_finite_speed(max_wheel_speed: float) -> None:
    """Lizard reads 0 as no limit, and rejects negative or infinite values, so none may reach it."""
    with pytest.raises(ValueError, match='max_wheel_speed'):
        ODriveTracksConfiguration(max_wheel_speed=max_wheel_speed)


def _wheel_speeds(linear: float, angular: float, *, width: float) -> tuple[float, float]:
    return linear - angular * width / 2, linear + angular * width / 2


def _config(*, max_wheel_speed: float | None) -> FeldfreundConfiguration:
    return FeldfreundConfiguration(robot_id='test',
                                   robot_brain=RobotBrainConfiguration(name='test'),
                                   wheels=ODriveTracksConfiguration(max_wheel_speed=max_wheel_speed))


class _NoCommunication(Communication):
    """A no-op communication so the hardware robot can be built without any serial port."""

    @classmethod
    def is_possible(cls) -> bool:
        return True

    async def send(self, msg: str) -> None:
        pass

    async def read(self) -> str | None:
        return None
