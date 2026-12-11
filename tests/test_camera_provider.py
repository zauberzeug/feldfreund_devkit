import dataclasses

import pytest
import rosys
from rosys.geometry import Pose3d, Rectangle, Rotation
from rosys.hardware import WheelsSimulation
from rosys.testing import forward
from rosys.vision import Calibration, ImageRotation, ImageSize, Intrinsics, SimulatedCalibratableCamera

from feldfreund_devkit.camera_provider import CameraProvider
from feldfreund_devkit.config import (
    CameraConfiguration,
    MjpegCameraConfig,
    RtspCameraConfig,
    UsbCameraConfig,
)
from feldfreund_devkit.robot_locator import RobotLocator


@pytest.fixture
async def robot_locator(rosys_integration) -> RobotLocator:
    rosys.enter_simulation()
    return RobotLocator(WheelsSimulation())


async def test_none_config(robot_locator):
    provider = CameraProvider(None, frame_provider=robot_locator)
    assert provider.main is None
    assert provider.front is None
    assert provider.cameras == {}


async def test_slots_assigned(robot_locator):
    config = CameraConfiguration(
        main=UsbCameraConfig(camera_id='usb-0', image_size=ImageSize(width=1280, height=720)),
        front=MjpegCameraConfig(camera_id='mac-1', image_size=ImageSize(width=640, height=480), password='test-pw'),
        back=None,
    )
    provider = CameraProvider(config, frame_provider=robot_locator)
    assert provider.main is not None
    assert provider.front is not None
    assert provider.back is None
    assert len(provider.cameras) == 2


async def test_multiple_mains(robot_locator):
    config = CameraConfiguration(
        main=[
            UsbCameraConfig(camera_id='usb-0', image_size=ImageSize(width=1280, height=720)),
            UsbCameraConfig(camera_id='usb-1', image_size=ImageSize(width=1280, height=720)),
        ],
        front=None,
        back=None,
    )
    provider = CameraProvider(config, frame_provider=robot_locator)
    assert len(provider.mains) == 2
    assert provider.main is provider.mains[0]
    assert [cam.id for cam in provider.mains] == ['usb-0', 'usb-1']
    assert len(provider.main_slot_configs) == 2
    assert len(provider.cameras) == 2
    assert provider.slot_config('main') is provider.main_slot_configs[0]


async def test_main_cameras_are_ordered_from_left_to_right(robot_locator):
    """Mains configured right to left fill main[0] with the leftmost camera; an uncalibrated one comes last."""
    config = CameraConfiguration(
        main=[
            UsbCameraConfig(camera_id='right', calibration=_calibration_at(y=-0.3)),
            UsbCameraConfig(camera_id='uncalibrated', image_size=ImageSize(width=1280, height=720)),
            UsbCameraConfig(camera_id='center', calibration=_calibration_at(y=0.0)),
            UsbCameraConfig(camera_id='left', calibration=_calibration_at(y=0.3)),
        ],
        front=None,
        back=None,
    )
    provider = CameraProvider(config, frame_provider=robot_locator)
    assert [camera.id for camera in provider.mains] == ['left', 'center', 'right', 'uncalibrated']
    assert provider.main is provider.cameras['left']
    assert provider.slot_names['left'] == 'main[0]'


def _calibration_at(*, y: float) -> Calibration:
    """A default calibration of a camera mounted beside the robot's center.

    :param y: how far left of the center the camera sits (m)
    :return: default intrinsics at that offset, without rotation
    """
    return Calibration(intrinsics=Intrinsics.create_default(width=1280, height=720, focal_length=800),
                       extrinsics=Pose3d(y=y))


async def test_empty_main_list(robot_locator):
    config = CameraConfiguration(main=[], front=None, back=None)
    provider = CameraProvider(config, frame_provider=robot_locator)
    assert provider.main is None
    assert provider.mains == []
    assert provider.main_slot_configs == []
    assert provider.slot_config('main') is None
    assert provider.cameras == {}


async def test_duplicate_camera_ids_across_slots_raise(robot_locator):
    config = CameraConfiguration(
        main=UsbCameraConfig(camera_id='cam-0', image_size=ImageSize(width=1280, height=720)),
        front=MjpegCameraConfig(camera_id='cam-0', image_size=ImageSize(width=640, height=480), password='test-pw'),
        back=None,
    )
    with pytest.raises(ValueError, match='Duplicate camera id'):
        CameraProvider(config, frame_provider=robot_locator)


async def test_duplicate_camera_ids_among_mains_raise(robot_locator):
    config = CameraConfiguration(
        main=[
            UsbCameraConfig(camera_id='cam-0', image_size=ImageSize(width=1280, height=720)),
            UsbCameraConfig(camera_id='cam-0', image_size=ImageSize(width=1280, height=720)),
        ],
        front=None,
        back=None,
    )
    with pytest.raises(ValueError, match='Duplicate camera id'):
        CameraProvider(config, frame_provider=robot_locator)


async def test_engineering_cameras_are_provided_apart_from_the_mains(robot_locator):
    calibration = Calibration(intrinsics=Intrinsics.create_default(width=1280, height=720, focal_length=800))
    config = CameraConfiguration(
        main=UsbCameraConfig(camera_id='usb-0', image_size=ImageSize(width=1280, height=720)),
        front=None,
        back=None,
        engineering=[UsbCameraConfig(camera_id='usb-1', calibration=calibration),
                     UsbCameraConfig(camera_id='usb-2', image_size=ImageSize(width=1280, height=720))],
    )
    provider = CameraProvider(config, frame_provider=robot_locator)
    assert [camera.id for camera in provider.mains] == ['usb-0']
    assert [camera.id for camera in provider.engineering] == ['usb-1', 'usb-2']
    assert set(provider.cameras) == {'usb-0', 'usb-1', 'usb-2'}
    assert provider.engineering[0].calibration is not None
    assert provider.engineering[0].calibration.extrinsics.frame_id == robot_locator.frame.id


async def test_simulation_creates_simulated_cameras(robot_locator):
    config = CameraConfiguration(
        main=UsbCameraConfig(camera_id='usb-0', image_size=ImageSize(width=1280, height=720)),
        front=RtspCameraConfig(camera_id='rtsp-1', mac='aa:bb:cc:dd:ee:ff', ip='192.168.1.1',
                               image_size=ImageSize(width=640, height=480)),
        back=None,
    )
    provider = CameraProvider(config, frame_provider=robot_locator)
    assert isinstance(provider.main, SimulatedCalibratableCamera)
    assert isinstance(provider.front, SimulatedCalibratableCamera)


async def test_calibration_applied(robot_locator):
    calibration = Calibration(
        intrinsics=Intrinsics.create_default(width=1280, height=720, focal_length=800),
    )
    config = CameraConfiguration(
        main=UsbCameraConfig(camera_id='usb-0', calibration=calibration),
        front=None,
        back=None,
    )
    provider = CameraProvider(config, frame_provider=robot_locator)
    assert provider.main is not None
    assert provider.main.calibration is not None
    assert provider.main.calibration.extrinsics.frame_id == robot_locator.frame.id


async def test_crop_config_accessible(robot_locator):
    crop = Rectangle(x=100, y=50, width=1080, height=620)
    config = CameraConfiguration(
        main=UsbCameraConfig(camera_id='usb-0', image_size=ImageSize(width=1280, height=720), crop=crop),
        front=None,
        back=None,
    )
    provider = CameraProvider(config, frame_provider=robot_locator)
    assert provider.main is not None
    main_config = provider.slot_config('main')
    assert main_config is not None
    assert main_config.crop == crop


async def test_rotation_config_accessible(robot_locator):
    config = CameraConfiguration(
        main=UsbCameraConfig(camera_id='usb-0', image_size=ImageSize(width=1280, height=720),
                             rotation=ImageRotation.RIGHT),
        front=None,
        back=None,
    )
    provider = CameraProvider(config, frame_provider=robot_locator)
    assert provider.main is not None
    main_config = provider.slot_config('main')
    assert main_config is not None
    assert main_config.rotation == ImageRotation.RIGHT


async def test_cameras_connect_on_update(robot_locator):
    config = CameraConfiguration(
        main=UsbCameraConfig(camera_id='usb-0', image_size=ImageSize(width=1280, height=720)),
        front=None,
        back=None,
    )
    provider = CameraProvider(config, frame_provider=robot_locator)
    assert provider.main is not None
    assert not provider.main.is_connected
    await forward(provider.RECONNECT_INTERVAL + 1)
    assert provider.main.is_connected


async def test_camera_without_auto_connect_stays_disconnected(robot_locator):
    """A camera configured with auto_connect=False is created but never connected by the repeat loop."""
    provider = _create_provider(robot_locator, auto_connect=False)
    assert 'usb-0' in provider.cameras
    assert provider.should_be_connected == {'usb-0': False}
    await forward(provider.RECONNECT_INTERVAL + 1)
    assert not provider.cameras['usb-0'].is_connected


async def test_connecting_a_camera_keeps_it_connected(robot_locator):
    """Connecting a camera that does not auto-connect makes the repeat loop keep it connected."""
    provider = _create_provider(robot_locator, auto_connect=False)
    await provider.set_connected('usb-0', True)
    assert provider.should_be_connected['usb-0']
    assert provider.cameras['usb-0'].is_connected
    await forward(provider.RECONNECT_INTERVAL + 1)
    assert provider.cameras['usb-0'].is_connected


async def test_disconnecting_a_camera_keeps_it_disconnected(robot_locator):
    """Disconnecting a camera stops the repeat loop from reconnecting it, even with auto_connect=True."""
    provider = _create_provider(robot_locator, auto_connect=True)
    await forward(provider.RECONNECT_INTERVAL + 1)
    assert provider.cameras['usb-0'].is_connected
    await provider.set_connected('usb-0', False)
    assert not provider.should_be_connected['usb-0']
    assert not provider.cameras['usb-0'].is_connected
    await forward(provider.RECONNECT_INTERVAL + 1)
    assert not provider.cameras['usb-0'].is_connected


def _create_provider(robot_locator: RobotLocator, *, auto_connect: bool) -> CameraProvider:
    """Create a provider with a single main camera.

    :param robot_locator: Frame provider to link the camera extrinsics to.
    :param auto_connect: Whether the camera is configured to connect automatically.
    :return: The camera provider.
    """
    config = CameraConfiguration(
        main=UsbCameraConfig(camera_id='usb-0', image_size=ImageSize(width=1280, height=720),
                             auto_connect=auto_connect),
        front=None,
        back=None,
    )
    return CameraProvider(config, frame_provider=robot_locator)


def test_crop_is_passed_to_the_camera():
    """The configured crop reaches the camera constructor, so captured images are cropped."""
    crop = Rectangle(x=100, y=50, width=1080, height=620)
    config = UsbCameraConfig(camera_id='usb-0', image_size=ImageSize(width=1280, height=720), crop=crop)
    assert config.camera_kwargs['crop'] == crop


def _calibration_1280x960() -> Calibration:
    """A camera calibrated on a 1280x960 full-sensor stream, with distortion and a mounting pose."""
    intrinsics = Intrinsics(matrix=[[720.0, 0.0, 660.0], [0.0, 720.0, 500.0], [0.0, 0.0, 1.0]],
                            distortion=[-0.35, 0.15, 0.001, -0.002, -0.03],
                            size=ImageSize(width=1280, height=960))
    extrinsics = Pose3d(x=0.4, y=-0.1, z=0.6, rotation=Rotation.from_euler(roll=3.0, pitch=0.1, yaw=-1.5))
    return Calibration(intrinsics=intrinsics, extrinsics=extrinsics)


def test_stream_size_and_crop_derive_the_camera_calibration():
    """The camera is asked for the full stream resolution and crops to the configured region;
    the config keeps the fitted calibration and derives the one matching the cropped image."""
    config = MjpegCameraConfig(camera_id='mac-1',
                               password='test-pw',
                               calibration=_calibration_1280x960(),
                               stream_size=ImageSize(width=2560, height=1920),
                               crop=Rectangle(x=600, y=400, width=1280, height=720))
    assert config.camera_kwargs['resolution'] == (2560, 1920)
    assert config.camera_kwargs['crop'] == Rectangle(x=600, y=400, width=1280, height=720)
    assert config.width == 1280
    assert config.height == 720
    assert config.calibration is not None
    assert config.calibration.intrinsics.size == ImageSize(width=1280, height=960)
    derived = config.camera_calibration
    assert derived is not None
    assert derived.intrinsics.size == ImageSize(width=1280, height=720)
    assert derived.intrinsics.matrix[0][2] == pytest.approx(660.0 * 2 - 600)
    assert derived.intrinsics.matrix[1][2] == pytest.approx(500.0 * 2 - 400)
    assert derived.extrinsics == config.calibration.extrinsics


def test_crop_alone_shifts_the_camera_calibration():
    """A crop without a stream size keeps the calibrated capture resolution
    and only shifts the principal point."""
    config = UsbCameraConfig(camera_id='usb-0',
                             calibration=_calibration_1280x960(),
                             crop=Rectangle(x=181, y=2, width=1005, height=718))
    assert config.camera_kwargs['resolution'] == (1280, 960)
    assert config.width == 1005
    assert config.height == 718
    derived = config.camera_calibration
    assert derived is not None
    assert derived.intrinsics.matrix[0][2] == pytest.approx(660.0 - 181)
    assert derived.intrinsics.matrix[1][2] == pytest.approx(500.0 - 2)


async def test_cropped_camera_in_simulation(robot_locator):
    """The simulated camera renders the cropped size and carries the calibration for it."""
    config = CameraConfiguration(
        main=UsbCameraConfig(camera_id='usb-0',
                             calibration=_calibration_1280x960(),
                             stream_size=ImageSize(width=2560, height=1920),
                             crop=Rectangle(x=600, y=400, width=1280, height=720)),
        front=None,
        back=None,
    )
    provider = CameraProvider(config, frame_provider=robot_locator)
    assert isinstance(provider.main, SimulatedCalibratableCamera)
    assert provider.main.parameters['resolution'] == (1280, 720)
    assert provider.main.calibration is not None
    assert provider.main.calibration.intrinsics.size == ImageSize(width=1280, height=720)


@pytest.mark.parametrize('crop', [
    Rectangle(x=1000, y=0, width=1280, height=720),
    Rectangle(x=0, y=0, width=1280.5, height=720),
])
def test_crop_must_fit_the_stream(crop):
    """A crop beyond the stream or with fractional coordinates is rejected at startup,
    also when only an image size is configured."""
    with pytest.raises(ValueError, match='crop'):
        UsbCameraConfig(camera_id='usb-0', image_size=ImageSize(width=1280, height=720), crop=crop)


@pytest.mark.parametrize('tile_overlap', [-1, 1281])
def test_tile_overlap_must_fit_the_image(tile_overlap):
    """Two tiles can share no fewer than none and no more than all columns of the image."""
    with pytest.raises(ValueError, match='tile_overlap'):
        UsbCameraConfig(camera_id='usb-0', image_size=ImageSize(width=1280, height=720), tile_overlap=tile_overlap)


@pytest.mark.parametrize('dead_zone', [-1, 360])
def test_dead_zone_must_leave_part_of_the_image(dead_zone):
    """A dead zone cannot be negative or cover the whole image."""
    with pytest.raises(ValueError, match='dead_zone'):
        UsbCameraConfig(camera_id='usb-0', image_size=ImageSize(width=1280, height=720), dead_zone=dead_zone)


def test_only_neighbouring_main_cameras_can_be_cut_into_tiles():
    """A lone main camera has no neighbour for its tiles to face, and only main cameras locate plants."""
    tiled = UsbCameraConfig(camera_id='usb-0', image_size=ImageSize(width=1280, height=720), tile_overlap=200)
    with pytest.raises(ValueError, match='neighbour'):
        CameraConfiguration(main=tiled, front=None, back=None)
    with pytest.raises(ValueError, match='only main cameras'):
        CameraConfiguration(main=None, front=tiled, back=None)
    with pytest.raises(ValueError, match='only main cameras'):
        CameraConfiguration(main=None, front=None, back=None, engineering=[tiled])


def test_only_main_cameras_take_a_dead_zone():
    """Only plant detection reads a dead zone, and it detects on the main cameras alone."""
    with_dead_zone = UsbCameraConfig(camera_id='usb-0', image_size=ImageSize(width=1280, height=720), dead_zone=40)
    with pytest.raises(ValueError, match='dead_zone'):
        CameraConfiguration(main=None, front=with_dead_zone, back=None)
    with pytest.raises(ValueError, match='dead_zone'):
        CameraConfiguration(main=None, front=None, back=None, engineering=[with_dead_zone])


def test_stream_size_requires_a_calibration():
    """Without a calibration there is nothing to scale, so stream_size is rejected."""
    with pytest.raises(ValueError, match='calibration'):
        UsbCameraConfig(camera_id='usb-0',
                        image_size=ImageSize(width=1280, height=720),
                        stream_size=ImageSize(width=2560, height=1440))


@pytest.mark.parametrize('config', [
    UsbCameraConfig(camera_id='usb-0', image_size=ImageSize(width=1280, height=720)),
    UsbCameraConfig(camera_id='usb-0', calibration=_calibration_1280x960(),
                    stream_size=ImageSize(width=2560, height=1920),
                    crop=Rectangle(x=600, y=400, width=1280, height=720)),
])
def test_config_survives_replace(config):
    """A config filled in by its own defaults passes validation again when copied with ``dataclasses.replace``."""
    copy = dataclasses.replace(config, fps=5)
    assert copy.stream_size == config.stream_size
    assert copy.camera_calibration == config.camera_calibration


def test_rtsp_camera_rejects_stream_size():
    """RTSP cameras cannot control their resolution; the encoder substream determines it."""
    with pytest.raises(ValueError, match='substream'):
        RtspCameraConfig(camera_id='rtsp-0', mac='00:00:00:00:00:00', ip='192.168.42.5',
                         image_size=ImageSize(width=1280, height=720),
                         stream_size=ImageSize(width=2560, height=1440))
