import math
from dataclasses import dataclass, field, fields
from typing import Literal

from rosys.geometry import Pose3d, Rectangle, Rotation
from rosys.vision import Calibration, ImageRotation, ImageSize, Intrinsics


def create_calibration(*, fx: float,
                       fy: float,
                       cx: float,
                       cy: float,
                       distortion: list[float],
                       width: int,
                       height: int,
                       x: float,
                       y: float,
                       z: float,
                       roll: float,
                       pitch: float,
                       yaw: float) -> Calibration:
    """Helper function to create a camera calibration from intrinsic and extrinsic parameters."""
    intrinsics = Intrinsics(matrix=_create_camera_matrix(fx=fx, fy=fy, cx=cx, cy=cy),
                            distortion=distortion,
                            size=ImageSize(width=width, height=height))
    extrinsics = Pose3d(x=x, y=y, z=z, rotation=Rotation.from_euler(roll=roll, pitch=pitch, yaw=yaw))
    return Calibration(intrinsics=intrinsics, extrinsics=extrinsics)


def _create_camera_matrix(*, fx: float, fy: float, cx: float, cy: float) -> list[list[float]]:
    """Helper function to create a camera matrix from focal lengths and principal point."""
    return [
        [fx, 0.0, cx],
        [0.0, fy, cy],
        [0.0, 0.0, 1.0],
    ]


@dataclass(kw_only=True)
class CameraSlotConfig:
    """Base configuration shared by all camera types.

    ``width`` and ``height`` are derived properties describing the images the camera delivers:
    the ``crop`` size when a crop is configured, otherwise the stream size.
    At least one of ``calibration`` and ``image_size`` must be set.

    ``stream_size`` lets the camera stream at a different resolution than the ``calibration``
    was fit at (same field of view), so it requires one. ``crop`` is the region cut out of the
    stream, in stream pixel coordinates, applied to the captured images via ``TransformableCamera``.
    ``calibration`` stays as fitted; ``camera_calibration`` derives the one matching the delivered
    images by scaling to the stream size and shifting the principal point by the crop.
    ``rotation`` is a display orientation, clockwise; ``CameraProvider`` does not pass it to the camera.

    ``tile_overlap`` cuts every delivered image of a main camera into two tiles side by side, which
    plant detection treats as images of their own: the tile towards each sideways neighbour pairs
    with that neighbour's. The two tiles are equally wide and share at least this many pixel columns, one more when
    the width minus the overlap is odd; the full width makes both the whole image. ``None`` keeps the whole image,
    used towards both neighbours.
    ``dead_zone`` is the band along the left, right and top edge of the delivered images, in pixels, in which
    plant detection ignores what a main camera detects: the ground projection is poor there and plants are cut
    off. It does not apply where a tile is cut, inside the image. ``None`` leaves it to plant detection, and
    only main cameras take one, as nothing else reads it.

    ``auto_connect`` set to ``False`` keeps the camera disconnected until the connection is
    requested explicitly, for example with the switch in the camera developer UI.

    Defaults:
        fps: 10
        rotation: ImageRotation.NONE
        stream_size: None (the calibration size or ``image_size``)
        crop: None
        tile_overlap: None
        dead_zone: None
        calibration: None
        image_size: None
        auto_connect: True
    """
    camera_id: str
    fps: int = 10
    rotation: ImageRotation = ImageRotation.NONE
    stream_size: ImageSize | None = None
    crop: Rectangle | None = None
    tile_overlap: int | None = None
    dead_zone: int | None = None
    calibration: Calibration | None = None
    image_size: ImageSize | None = None
    auto_connect: bool = True

    def __post_init__(self) -> None:
        if self.calibration is None and self.image_size is None:
            raise ValueError('either calibration or image_size must be provided')
        if self.stream_size is not None and self.calibration is None and self.stream_size != self.image_size:
            raise ValueError('stream_size requires a calibration to derive the stream calibration from')
        if self.stream_size is None:
            self.stream_size = self.calibration.intrinsics.size if self.calibration is not None else self.image_size
        assert self.stream_size is not None
        if self.crop is not None:
            _validate_crop(self.crop, self.stream_size)
        if self.tile_overlap is not None and not 0 <= self.tile_overlap <= self.width:
            raise ValueError(f'tile_overlap must lie between 0 and the image width {self.width}, '
                             f'got {self.tile_overlap}')
        if self.dead_zone is not None and not 0 <= 2 * self.dead_zone < min(self.width, self.height):
            raise ValueError(f'dead_zone must leave part of the {self.width}x{self.height} image, got {self.dead_zone}')

    @property
    def camera_calibration(self) -> Calibration | None:
        """The calibration matching the delivered images: scaled to ``stream_size``, shifted by ``crop``."""
        if self.calibration is None:
            return None
        assert self.stream_size is not None
        intrinsics = self.calibration.intrinsics.scale(self.stream_size)
        if self.crop is not None:
            intrinsics = intrinsics.crop(self.crop)
        return Calibration(intrinsics=intrinsics, extrinsics=self.calibration.extrinsics)

    @property
    def camera_kwargs(self) -> dict:
        return {'id': self.camera_id, 'fps': self.fps, 'connect_after_init': self.auto_connect,
                'crop': self.crop}

    @property
    def width(self) -> int:
        if self.crop is not None:
            return int(self.crop.width)
        assert self.stream_size is not None
        return self.stream_size.width

    @property
    def height(self) -> int:
        if self.crop is not None:
            return int(self.crop.height)
        assert self.stream_size is not None
        return self.stream_size.height


def _validate_crop(crop: Rectangle, stream_size: ImageSize) -> None:
    """Reject crops the camera cannot cut out of the stream.

    :param crop: the region to cut out, in stream pixel coordinates
    :param stream_size: the size of the stream the crop is cut from
    :raises ValueError: if the crop has fractional coordinates or reaches beyond the stream
    """
    if any(value != int(value) for value in crop.tuple):
        raise ValueError(f'crop must have integer coordinates, got {crop}')
    if crop.x < 0 or crop.y < 0 or crop.x + crop.width > stream_size.width or crop.y + crop.height > stream_size.height:
        raise ValueError(f'crop {crop} must lie inside the stream size {stream_size}')


@dataclass(kw_only=True)
class UsbCameraConfig(CameraSlotConfig):
    """Configuration for a USB camera.

    Defaults:
        auto_exposure: True
    """
    auto_exposure: bool = True

    @property
    def camera_kwargs(self) -> dict:
        assert self.stream_size is not None
        return {**super().camera_kwargs, 'resolution': (self.stream_size.width, self.stream_size.height),
                'auto_exposure': self.auto_exposure}


@dataclass(kw_only=True)
class RtspCameraConfig(CameraSlotConfig):
    """Configuration for an RTSP camera.

    The encoder substream determines the resolution, so ``calibration`` and ``crop`` must match it.

    Defaults:
        codec: 'h265'
        substream: 0
    """
    mac: str
    ip: str
    codec: Literal['h264', 'h265'] = 'h265'
    substream: int = 0

    def __post_init__(self) -> None:
        if self.stream_size is not None:
            raise ValueError('RTSP cameras cannot set a stream resolution; the encoder substream determines it')
        super().__post_init__()

    @property
    def camera_kwargs(self) -> dict:
        return {**super().camera_kwargs, 'mac': self.mac, 'ip': self.ip,
                'substream': self.substream, 'avdec': self.codec}


@dataclass(kw_only=True)
class MjpegCameraConfig(CameraSlotConfig):
    """Configuration for an MJPEG camera.

    The password can be added to the .env file as MJPEG_CAMERA_PASSWORD and then used with secrets.py.

    Defaults:
        ip: '192.168.42.3'
        username: 'root'
    """
    ip: str = '192.168.42.3'
    username: str = 'root'
    password: str

    @property
    def camera_kwargs(self) -> dict:
        assert self.stream_size is not None
        return {**super().camera_kwargs, 'username': self.username, 'password': self.password,
                'ip': self.ip, 'resolution': (self.stream_size.width, self.stream_size.height)}


MIN_TILE_SIZE = 32
"""The smallest detection tile, in pixels, that tiling goals may ask for."""


@dataclass(slots=True, kw_only=True, frozen=True)
class TilingGoals:
    """What the main cameras' detection tiles should achieve, for computing their stream sizes, crops and overlaps.

    The work area is ``work_width`` across the robot, centred on ``work_center`` (its ``y``, left positive).
    Every tile is ``tile_size`` pixels square; neighbouring stereo pairs should share about ``overlap`` pixels and
    must share at least ``min_overlap``. ``front_x`` is where the ground the cameras can see ends ahead of the
    robot, e.g. at a cover; the crops reach it and keep the rows behind it, or stay centred on the sensor without
    it. Stream widths are multiples of ``stream_step``.

    ``work_width`` and ``tile_size`` belong to the robot and its detector, so they have no default. Goals no tiling
    can be computed for raise a ``ValueError``: a value that is not finite, no work width, a tile smaller than
    ``MIN_TILE_SIZE``, an overlap below zero or of a whole tile, or a stream step below one pixel.

    Defaults:
        work_center: 0.0
        front_x: None
        overlap: 200
        min_overlap: 100
        stream_step: 8
    """
    work_width: float
    tile_size: int
    work_center: float = 0.0
    front_x: float | None = None
    overlap: int = 200
    min_overlap: int = 100
    stream_step: int = 8

    def __post_init__(self) -> None:
        problems = [f'{goal.name} has to be a finite number' for goal in fields(self)
                    if (value := getattr(self, goal.name)) is not None and not math.isfinite(value)]
        if not problems:
            if self.work_width <= 0:
                problems.append('work_width has to be more than 0 m')
            if self.tile_size < MIN_TILE_SIZE:
                problems.append(f'tile_size has to be at least {MIN_TILE_SIZE} px')
            else:
                problems.extend(f'{name} has to be at least 0 px and less than tile_size'
                                for name in ('overlap', 'min_overlap') if not 0 <= getattr(self, name) < self.tile_size)
            if self.stream_step < 1:
                problems.append('stream_step has to be at least 1 px')
        if problems:
            raise ValueError('; '.join(problems))


@dataclass(kw_only=True)
class CameraConfiguration:
    """Container of named camera slots for a Feldfreund robot.

    ``main`` may be a single ``CameraSlotConfig`` or a list of them. The list form configures
    multiple main cameras; ``CameraProvider.mains`` exposes all of them from the robot's left to
    its right, and ``CameraProvider.main`` refers to the leftmost. Only main cameras with a sideways
    neighbour, that is two or more of them, can be cut into tiles (``tile_overlap``).

    ``engineering`` lists cameras that are not meant for detection, such as ones watching the robot's own hardware.

    ``tiling`` holds what the main cameras' tiles should achieve when they are computed anew from the calibrations,
    ``None`` where the robot sets no goals yet.

    Defaults:
        left: None
        right: None
        engineering: []
        tiling: None
    """
    main: CameraSlotConfig | list[CameraSlotConfig] | None
    front: CameraSlotConfig | None
    back: CameraSlotConfig | None
    left: CameraSlotConfig | None = None
    right: CameraSlotConfig | None = None
    engineering: list[CameraSlotConfig] = field(default_factory=list)
    tiling: TilingGoals | None = None

    def __post_init__(self) -> None:
        mains = self.main if isinstance(self.main, list) else [self.main] if self.main is not None else []
        tiled = [slot.camera_id for slot in mains if slot.tile_overlap is not None]
        if tiled and len(mains) < 2:
            raise ValueError(f'main camera {tiled[0]} has no sideways neighbour to share tiles with')
        others = [self.front, self.back, self.left, self.right, *self.engineering]
        if untileable := [slot.camera_id for slot in others if slot is not None and slot.tile_overlap is not None]:
            raise ValueError(f'only main cameras can be cut into tiles, not {", ".join(untileable)}')
        if misplaced := [slot.camera_id for slot in others if slot is not None and slot.dead_zone is not None]:
            raise ValueError(f'only main cameras take a dead_zone, not {", ".join(misplaced)}')
