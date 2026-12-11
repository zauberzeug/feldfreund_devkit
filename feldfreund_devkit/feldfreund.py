from collections.abc import Callable

import rosys
from rosys.hardware import (
    BatteryControlHardware,
    BluetoothHardware,
    Bms,
    BmsHardware,
    BmsSimulation,
    Bumper,
    CanHardware,
    Communication,
    EStop,
    EStopHardware,
    EStopSimulation,
    ExpanderHardware,
    Gnss,
    GnssHardware,
    GnssSimulation,
    Imu,
    ImuHardware,
    ImuSimulation,
    ModuleHardware,
    Robot,
    RobotBrain,
    RobotHardware,
    RobotSimulation,
    SerialCommunication,
    SerialHardware,
    Wheels,
    WheelsSimulation,
)

from .config import (
    BatteryControlConfiguration,
    BmsConfiguration,
    FeldfreundConfiguration,
    HeadlightConfigurations,
    ODriveTracksConfiguration,
    RobotBrainConfiguration,
    TracksConfiguration,
    WorkLightConfigurations,
)
from .hardware import (
    BumperHardware,
    CanOpenMasterHardware,
    LightHardware,
    Lights,
    ODriveTracksHardware,
    Safety,
    SafetyHardware,
    SafetyMixin,
    SafetySimulation,
    StatusControlHardware,
    TracksHardware,
    TracksSimulation,
    setup_light_hardware,
    setup_light_simulation,
)
from .hardware.light import as_light_configs, light_modules
from .implement import Implement


class Feldfreund(Robot):
    """Base class representing a Feldfreund robot with all its hardware modules."""

    def __init__(self, config: FeldfreundConfiguration, *,
                 bms: Bms,
                 bumper: Bumper | None,
                 estop: EStop,
                 headlights: Lights | None,
                 imu: Imu | None,
                 safety: Safety,
                 wheels: Wheels,
                 gnss: Gnss | None,
                 work_lights: Lights | None,
                 **kwargs) -> None:
        super().__init__(**kwargs)
        self.config = config
        self.bms = bms
        self.bumper = bumper
        self.estop = estop
        self.headlights = headlights
        self.implements: list[Implement] = []
        self.imu = imu
        self.safety = safety
        self.wheels = wheels
        self.gnss = gnss
        self.work_lights = work_lights
        self.estop.ESTOP_TRIGGERED.subscribe(self.stop)
        rosys.on_shutdown(self.stop)

    def add_implement(self, implement: Implement) -> None:
        self.implements.append(implement)
        for module in implement.modules:
            self.add_module(module)

    async def stop(self) -> None:
        await self.wheels.stop()
        for implement in self.implements:
            try:
                await implement.stop()
            except Exception:  # pylint: disable=broad-exception-caught
                self.log.exception('could not stop %s', implement.name)


class FeldfreundHardware(Feldfreund, RobotHardware):
    """Hardware implementation of a Feldfreund robot with real hardware modules."""

    def __init__(self, config: FeldfreundConfiguration, *, communication: Communication | None = None, **kwargs) -> None:
        robot_brain = self._setup_robot_brain(config.robot_brain, communication=communication)
        self.bluetooth = BluetoothHardware(robot_brain, name=config.bluetooth.name, pin_code=config.bluetooth.pin_code)
        self.expander, expander_modules = self._setup_expander(robot_brain)
        if self.expander is None and (parts := self._parts_behind_expander(config)):
            raise ValueError(f'this robot has no port expander that could carry {", ".join(parts)}')
        self.can = CanHardware(robot_brain,
                               expander=self.expander if config.can.on_expander else None,
                               name=config.can.name,
                               rx_pin=config.can.rx_pin,
                               tx_pin=config.can.tx_pin,
                               baud=config.can.baud)
        estop = EStopHardware(robot_brain, name=config.estop.name, pins=config.estop.pins)
        wheels = self._setup_tracks(config.wheels,
                                    robot_brain=robot_brain,
                                    estop=estop,
                                    can=self.can)
        can_open_master = CanOpenMasterHardware(robot_brain, can=self.can, name='master')
        bms = self._setup_bms(config.bms, robot_brain=robot_brain, expander=self.expander)
        self.battery_control = self._setup_battery_control(config.battery_control,
                                                           robot_brain=robot_brain,
                                                           bms=bms,
                                                           expander=self.expander)
        work_lights, headlights = self._setup_lights(config.work_lights, config.headlights,
                                                     robot_brain=robot_brain,
                                                     expander=self.expander)
        bumper = BumperHardware(config.bumper, robot_brain,
                                expander=self.expander, estop=estop) if config.bumper else None
        imu = ImuHardware(robot_brain,
                          name=config.imu.name,
                          offset_rotation=config.imu.offset_rotation,
                          min_gyro_calibration=config.imu.min_gyro_calibration) if config.imu else None
        self.safety: SafetyHardware = SafetyHardware(robot_brain, estop=estop, wheels=wheels, bumper=bumper)
        lights = light_modules(work_lights, headlights)
        for light in lights:
            assert isinstance(light, SafetyMixin)
            if light.safety_managed:
                self.safety.add_module(light)
        self.status_control = self._setup_status_control(robot_brain=robot_brain, expander=self.expander)
        gnss = GnssHardware(antenna_pose=config.gnss.pose) if config.gnss else None
        modules = [self.bluetooth, self.can, wheels, *expander_modules, can_open_master,
                   *lights, bms, estop, self.battery_control, bumper, imu,
                   self.safety, self.status_control]
        active_modules = [module for module in modules if module is not None]
        super().__init__(config,
                         bms=bms,
                         bumper=bumper,
                         estop=estop,
                         headlights=headlights,
                         imu=imu,
                         safety=self.safety,
                         wheels=wheels,
                         gnss=gnss,
                         work_lights=work_lights,
                         modules=active_modules,
                         robot_brain=robot_brain,
                         **kwargs)

    def add_implement(self, implement: Implement) -> None:
        super().add_implement(implement)
        if isinstance(implement, SafetyMixin):
            self.add_safety_module(implement)
        for module in implement.modules:
            if isinstance(module, SafetyMixin):
                self.add_safety_module(module)

    def add_safety_module(self, module: SafetyMixin) -> None:
        self.safety.add_module(module)
        self.robot_brain.lizard_code = self.generate_lizard_code()

    def generate_lizard_code(self) -> str:
        # TODO: This is a hack to move safety and status control to the end of the lizard code.
        self.modules.remove(self.safety)
        self.modules.remove(self.status_control)
        self.modules.append(self.safety)
        self.modules.append(self.status_control)
        return super().generate_lizard_code()

    def _setup_robot_brain(self, config: RobotBrainConfiguration, *,
                           communication: Communication | None,
                           create: Callable[..., RobotBrain] = RobotBrain) -> RobotBrain:
        """
        :param create: the class of the robot brain, for a subclass that brings its own
        """
        if communication is None:
            communication = SerialCommunication(baud_rate=config.serial_baud_rate)
        robot_brain = create(communication,
                             enable_esp_on_startup=config.enable_esp_on_startup,
                             use_espresso=True,
                             heartbeat_interval=config.heartbeat_interval,
                             supported_lizard_versions=config.supported_lizard_versions)
        robot_brain.lizard_firmware.flash_params += config.flash_params
        return robot_brain

    def _setup_expander(self, robot_brain: RobotBrain) -> tuple[ExpanderHardware | None, list[ModuleHardware]]:
        """Create the port expander and the core's link to it.

        :param robot_brain: the robot brain with the core that the expander hangs on
        :return: the port expander, or None for a subclass that reaches it another way,
            and the modules of the link to it in the order of the startup script
        """
        serial = SerialHardware(robot_brain)
        expander = ExpanderHardware(robot_brain, serial=serial)
        return expander, [serial, expander]

    def _parts_behind_expander(self, config: FeldfreundConfiguration) -> list[str]:
        """Name what this class creates behind the port expander, which a robot without one refuses.

        Without an ``ExpanderHardware`` such a part would end up on the core's pin of the same number.
        A subclass that carries one of them another way leaves it out.

        :param config: the configuration of the robot
        """
        lights = as_light_configs(config.work_lights) + as_light_configs(config.headlights)
        return [
            *(['can'] if config.can.on_expander else []),
            *(['bumper'] if config.bumper is not None and config.bumper.on_expander else []),
            *(f'light {light.name}' for light in lights if light.on_expander),
        ]

    def _setup_bms(self, config: BmsConfiguration, *,
                   robot_brain: RobotBrain,
                   expander: ExpanderHardware | None,
                   create: Callable[..., BmsHardware] = BmsHardware) -> BmsHardware:
        """
        :param create: the class of the BMS, for a subclass that brings its own
        """
        return create(robot_brain,
                      expander=expander if config.on_expander else None,
                      name=config.name,
                      rx_pin=config.rx_pin,
                      tx_pin=config.tx_pin,
                      baud=config.baud,
                      num=config.num,
                      battery_low_threshold=config.battery_low_threshold)

    def _setup_battery_control(self, config: BatteryControlConfiguration, *,
                               robot_brain: RobotBrain,
                               bms: Bms,
                               expander: ExpanderHardware | None,
                               create: Callable[..., BatteryControlHardware] = BatteryControlHardware,
                               ) -> BatteryControlHardware:
        """
        :param create: the class of the battery control, for a subclass that brings its own
        """
        battery_control = create(
            robot_brain,
            expander=expander if config.on_expander else None,
            name=config.name,
            reset_pin=config.reset_pin,
            status_pin=config.status_pin,
        )

        async def wait_and_release_battery_relay():
            assert isinstance(battery_control, BatteryControlHardware)
            await rosys.sleep(15)
            # self.log.debug('releasing battery relay on rosys startup')
            await battery_control.release_battery_relay()
        bms.CHARGING_STOPPED.subscribe(battery_control.release_battery_relay)
        rosys.on_startup(wait_and_release_battery_relay)
        return battery_control

    def _setup_lights(self, work_lights: WorkLightConfigurations, headlights: HeadlightConfigurations, *,
                      robot_brain: RobotBrain,
                      expander: ExpanderHardware | None,
                      create: Callable[..., LightHardware] = LightHardware,
                      ) -> tuple[Lights | None, Lights | None]:
        """
        :param create: the class of a PWM lamp, for a subclass that brings its own
        """
        return setup_light_hardware(work_lights, headlights, robot_brain=robot_brain, expander=expander,
                                    create=create)

    def _setup_status_control(self, *,
                              robot_brain: RobotBrain,
                              expander: ExpanderHardware | None) -> StatusControlHardware:
        """Create the status control, which a subclass may replace with its own.

        :param robot_brain: the robot brain with the core that reads the status inputs
        :param expander: the port expander with the VDP input, or None if the robot has none
        """
        return StatusControlHardware(robot_brain, expander=expander, rdyp_pin=39, vdp_pin=39)

    def _setup_tracks(self, config: TracksConfiguration, *,
                      robot_brain: RobotBrain,
                      estop: EStopHardware,
                      can: CanHardware) -> TracksHardware:
        wheels: TracksHardware
        if isinstance(config, ODriveTracksConfiguration):
            wheels = ODriveTracksHardware(config, robot_brain, estop, can=can)
        else:
            raise ValueError(f'Unknown tracks configuration type: {type(config)}')
        return wheels


class FeldfreundSimulation(Feldfreund, RobotSimulation):
    """Simulated Feldfreund robot for testing and development."""

    def __init__(self, config: FeldfreundConfiguration, *, use_acceleration: bool = False, **kwargs) -> None:
        wheels = TracksSimulation(config.wheels.width, max_wheel_speed=config.wheels.max_wheel_speed) if use_acceleration \
            else WheelsSimulation(config.wheels.width, max_wheel_speed=config.wheels.max_wheel_speed)
        work_lights, headlights = setup_light_simulation(config.work_lights, config.headlights)
        estop = EStopSimulation()
        bumper = rosys.hardware.BumperSimulation(estop=estop) if config.bumper else None
        bms = BmsSimulation(battery_low_threshold=config.bms.battery_low_threshold)
        imu = ImuSimulation(pose_provider=wheels) if config.imu else None
        safety = SafetySimulation(wheels=wheels, estop=estop, bumper=bumper)
        gnss = GnssSimulation(pose_provider=wheels,
                              lat_std_dev=0.008,
                              lon_std_dev=0.008,
                              heading_std_dev=0.01,
                              interval=0.1,
                              latency=0.1) if config.gnss else None
        modules = [wheels, *light_modules(work_lights, headlights), bumper, imu, bms, estop, safety]
        active_modules = [module for module in modules if module is not None]
        super().__init__(config,
                         bms=bms,
                         bumper=bumper,
                         estop=estop,
                         headlights=headlights,
                         imu=imu,
                         safety=safety,
                         wheels=wheels,
                         gnss=gnss,
                         work_lights=work_lights,
                         modules=active_modules,
                         **kwargs)
