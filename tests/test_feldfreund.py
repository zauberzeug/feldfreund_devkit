import pytest
from rosys.hardware import Communication, ExpanderHardware, ModuleHardware, RobotBrain

from feldfreund_devkit.config import (
    BumperConfiguration,
    CanConfiguration,
    FeldfreundConfiguration,
    LightConfiguration,
    ODriveTracksConfiguration,
    RobotBrainConfiguration,
)
from feldfreund_devkit.feldfreund import FeldfreundHardware


def test_robot_brain_rejects_unsupported_baud_rate() -> None:
    RobotBrainConfiguration(name='rb', serial_baud_rate=921600)
    RobotBrainConfiguration(name='rb', serial_baud_rate=3000000)
    with pytest.raises(ValueError):
        RobotBrainConfiguration(name='rb', serial_baud_rate=912600)  # type: ignore[arg-type]


class _HardwareWithoutExpander(FeldfreundHardware):
    """A robot that reaches its port expander another way than with an ``ExpanderHardware``."""

    def _setup_expander(self, robot_brain: RobotBrain) -> tuple[ExpanderHardware | None, list[ModuleHardware]]:
        return None, []


def test_a_subclass_can_reach_the_port_expander_another_way(rosys_integration: None) -> None:
    """Without an expander module, nothing of the robot is created behind one."""
    config = FeldfreundConfiguration(robot_id='test', robot_brain=RobotBrainConfiguration(name='test'),
                                     wheels=ODriveTracksConfiguration(),
                                     work_lights=LightConfiguration(name='work_light_front', pin=5, on_expander=False))
    behind_expander = FeldfreundHardware(config, communication=_NoCommunication()).robot_brain.lizard_code
    assert 'serial = Serial(26, 27, 115200, 1)\np0 = Expander(serial, 25, 14)\n' in behind_expander
    assert 'vdp_status = p0.Input(39)\n' in behind_expander

    robot = _HardwareWithoutExpander(config, communication=_NoCommunication())

    assert robot.expander is None
    assert robot.robot_brain.lizard_code == behind_expander \
        .replace('serial = Serial(26, 27, 115200, 1)\np0 = Expander(serial, 25, 14)\n', '').replace('p0.', '')


def test_a_robot_without_a_port_expander_refuses_what_is_configured_behind_one(rosys_integration: None) -> None:
    """CAN, bumper and lamps that are configured ``on_expander`` must not end up on the core's pins of these numbers."""
    config = FeldfreundConfiguration(robot_id='test', robot_brain=RobotBrainConfiguration(name='test'),
                                     wheels=ODriveTracksConfiguration(),
                                     can=CanConfiguration(on_expander=True),
                                     bumper=BumperConfiguration(pin_front_top=18, pin_front_bottom=None, pin_back=None),
                                     work_lights=LightConfiguration(name='work_light_front', pin=5),
                                     headlights=LightConfiguration(name='headlight', pin=4, on_expander=False))

    with pytest.raises(ValueError, match=r'this robot has no port expander that could carry '
                                         r'can, bumper, light work_light_front$'):
        _HardwareWithoutExpander(config, communication=_NoCommunication())


class _NoCommunication(Communication):
    """A no-op communication so the hardware robot can be built without any serial port."""

    @classmethod
    def is_possible(cls) -> bool:
        return True

    async def send(self, msg: str) -> None:
        pass

    async def read(self) -> str | None:
        return None
