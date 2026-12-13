# Copyright (c) 2026 Duckietown contributors

"""Timed camera and wheel I/O for a Duckiebot on a Realtime Engine."""

from collections.abc import Callable, Iterator
from contextlib import closing, contextmanager
from dataclasses import dataclass
from http import HTTPStatus
from http.client import HTTPConnection
from math import isfinite
from threading import Condition
from time import monotonic, time
from typing import Literal
from urllib.parse import quote
from uuid import uuid4

import numpy as np
from aiohttp import ClientError, ClientResponseError
from dtps.ergo_ui import ContextConfig
from dtps_http import RawData
from duckietown_messages.actuators import DifferentialPWM
from duckietown_messages.geometry_3d import Transformation
from duckietown_messages.sensors import CompressedImage
from numpy.typing import NDArray

from duckietown.sdk.middleware.dtps.base import DTPS, DTPSConnector
from duckietown.sdk.robots.duckiebot.db21j import DB21J
from duckietown.sdk.utils.jpeg import JPEG

_TIMEOUT_S = 8.0
_PUBLISH_TIMEOUT_S = 0.15
_RGB_CHANNELS = 3
_IMAGE_DIMENSIONS = 3
type _Operation = Literal["reset", "observe", "command", "close"]
type _Wheels = tuple[float, float]


def _number(value: object) -> float:
    if type(value) in (int, float) and isinstance(value, (int, float)):
        try:
            if isfinite(value):
                return float(value)
        except OverflowError as error:
            message = "Realtime telemetry contains an out-of-range number."
            raise ValueError(message) from error
    message = "Realtime telemetry requires finite numbers."
    raise ValueError(message)


def _numbers(value: object, size: int) -> list[float]:
    if isinstance(value, list) and len(value) == size:
        return [_number(item) for item in value]
    message = f"Realtime telemetry expected {size} numbers."
    raise ValueError(message)


def _decode_rgb(jpeg: bytes) -> NDArray[np.uint8]:
    frame = JPEG.decode(jpeg)
    if (
        frame.ndim != _IMAGE_DIMENSIONS
        or frame.shape[2] != _RGB_CHANNELS
        or not frame.size
        or frame.dtype != np.uint8
    ):
        message = "Realtime feedback requires a nonempty RGB image."
        raise ValueError(message)
    return frame[:, :, ::-1].copy()


@dataclass(frozen=True, slots=True)
class RealtimeDriveFeedback:
    """RGB frame and measured pose with independent monotonic times."""

    frame: NDArray[np.uint8]
    pose: Transformation
    frame_time_s: float
    pose_time_s: float


class _FeedbackReader:
    def __init__(self, entity: str) -> None:
        self._entity = entity
        self._condition = Condition()
        self._camera: RawData | None = None
        self._pose: RawData | None = None
        self._last_pose: Transformation | None = None
        self._last_times: tuple[float, float] | None = None
        self._clock_offset = time() - monotonic()

    async def receive_camera(self, data: RawData) -> None:
        with self._condition:
            self._camera = data
            self._condition.notify()

    async def receive_pose(self, data: RawData) -> None:
        with self._condition:
            self._pose = data
            self._condition.notify()

    def _has_pair(self) -> bool:
        return self._camera is not None and self._pose is not None

    def _take_pair(self, timeout: float) -> tuple[RawData, RawData]:
        with self._condition:
            self._condition.wait_for(self._has_pair, timeout)
            camera, pose = self._camera, self._pose
            if camera is None or pose is None:
                message = "Timed out waiting for new Realtime camera and pose."
                raise TimeoutError(message)
            self._camera = self._pose = None
            return camera, pose

    def _sample_time(self, timestamp: float | None) -> float:
        if timestamp is None or not isfinite(timestamp):
            message = "Realtime feedback lacks a finite acquisition time."
            raise ValueError(message)
        return timestamp - self._clock_offset

    def read(self, timeout: float) -> RealtimeDriveFeedback:
        deadline = monotonic() + timeout
        while (remaining := deadline - monotonic()) > 0:
            camera_raw, pose_raw = self._take_pair(remaining)
            camera = CompressedImage.model_validate(
                camera_raw.get_as_native_object(),
            )
            pose = Transformation.model_validate(
                pose_raw.get_as_native_object(),
            )
            if camera.format != "jpeg":
                message = "Realtime feedback requires a JPEG camera stream."
                raise ValueError(message)
            if pose.target != self._entity or (
                self._last_pose is not None
                and pose.source != self._last_pose.source
            ):
                message = "Realtime pose does not match the selected frame."
                raise ValueError(message)
            times = (
                self._sample_time(camera.header.timestamp),
                self._sample_time(pose.header.timestamp),
            )
            last_times = self._last_times
            if last_times is not None:
                pairs = tuple(zip(times, last_times, strict=True))
                if any(t < last for t, last in pairs):
                    message = "Realtime sensor timestamps moved backward."
                    raise ValueError(message)
                if any(t == last for t, last in pairs):
                    continue
            frame = _decode_rgb(camera.data)
            self._last_pose = pose
            self._last_times = times
            return RealtimeDriveFeedback(frame, pose, *times)
        message = "Timed out waiting for advancing Realtime feedback."
        raise TimeoutError(message)


class RealtimeDuckiebotTopics:
    """Use simulator topics without leasing or resetting a robot."""

    def __init__(
        self,
        entity: str,
        *,
        host: str = "127.0.0.1",
        port: int = 7501,
    ) -> None:
        """Select a simulated Realtime entity."""
        self._entity = entity
        self._host = host
        self._port = port

    @contextmanager
    def feedback(self) -> Iterator[Callable[[float], RealtimeDriveFeedback]]:
        """Provide a reader for advancing camera and pose samples.

        The reader takes a timeout in seconds. The Engine and SDK clocks
        must agree to compare acquisition times with the local clock.
        """
        connector = DTPS.get_connector(self._host, self._port, shared=False)
        root = connector.context
        reader = _FeedbackReader(self._entity)
        try:
            robot = root.navigate("robot", *self._entity.split("/"))
            camera = robot.navigate("sensor", "camera", "front_center", "jpeg")
            pose = robot.navigate("state", "pose")
            connector.arun(camera.subscribe(reader.receive_camera), block=True)
            connector.arun(
                pose.subscribe(reader.receive_pose, max_frequency=60),
                block=True,
            )
            yield reader.read
        finally:
            connector.arun(root.aclose(), block=True)

    def send_wheels(self, left: float, right: float) -> None:
        """Publish wheel requests without confirming actuation."""
        entity = quote(self._entity)
        topic = f"/robot/{entity}/actuator/wheels/base/pwm_filtered/"
        data = DifferentialPWM(left=left, right=right).to_rawdata()
        with closing(
            HTTPConnection(self._host, self._port, timeout=_PUBLISH_TIMEOUT_S),
        ) as http:
            http.request(
                "POST",
                topic,
                data.content,
                {"Content-Type": data.content_type},
            )
            with http.getresponse() as response:
                if response.status not in (HTTPStatus.OK, HTTPStatus.CREATED):
                    message = (
                        "Realtime wheel publication failed for "
                        f"{self._entity}: HTTP {response.status}."
                    )
                    raise ConnectionError(message)


@dataclass(frozen=True, slots=True)
class RealtimePose:
    """Planar pose in the Engine's frame, with Unix measurement time."""

    x: float
    y: float
    z: float
    yaw: float
    frame: str | None
    measured_at: float


@dataclass(frozen=True, slots=True)
class RealtimeObservation:
    """Latest capture and separately timed odometry."""

    generation: int
    captured_at: float
    received_at: float
    jpeg: bytes
    pose: RealtimePose

    def rgb(self) -> NDArray[np.uint8]:
        """Decode the JPEG as an RGB image."""
        return _decode_rgb(self.jpeg)


@dataclass(frozen=True, slots=True)
class AppliedWheelInterval:
    """Wheel inputs actually used between two Engine boundaries."""

    sequence: int
    pwm: _Wheels
    started_at: float
    seconds: float


@dataclass(frozen=True, slots=True)
class WheelBoundary:
    """Pose at command selection and the preceding applied input."""

    pose: RealtimePose
    applied: AppliedWheelInterval | None


class RealtimeDuckiebot:
    """Lease one simulated Duckiebot and exchange timed feedback.

    Call from one control thread. Only reset waits for a camera frame
    from its own generation. Close the lease after use or a failed
    exchange. Use a new client for another lease after closing.
    The Engine watchdog handles communication loss.
    """

    def __init__(
        self,
        entity: str,
        *,
        host: str = "127.0.0.1",
        port: int = 7501,
    ) -> None:
        """Select a simulated Realtime entity."""
        self._entity = entity
        self._host = host
        self._port = port
        self._connector: DTPSConnector | None = None
        self._owner = uuid4().hex
        self._sequence = 0
        self._should_close = False
        self._closed = False
        self._last_pose: RealtimePose | None = None
        self._generation = 0
        self._capture_time = 0.0
        self._selected: tuple[int, _Wheels, float] | None = None

    def map_layers(self) -> dict[str, dict]:
        """Read the simulated map through the SDK's retained layers."""
        robot = DB21J(
            self._entity,
            host=self._host,
            port=self._port,
            simulated=True,
        )
        layers = {}
        for name, component in (
            ("frames", robot.map_frames),
            ("tiles", robot.map_tiles),
            ("tile_info", robot.map_tile_info),
        ):
            layer = component.get(
                block=True, clean_up=True, timeout=_TIMEOUT_S,
            )
            if layer is None:
                message = f"Timed out waiting for map layer {name!r}."
                raise TimeoutError(message)
            layers[name] = layer
        return layers

    def _request(self, data: dict[str, object]) -> object:
        if self._connector is None:
            self._connector = DTPS.get_connector(
                self._host,
                self._port,
                shared=False,
            )
        connector = self._connector
        topic = connector.context.navigate("control", "drive")
        topic = topic.configure(ContextConfig(patient=False))
        try:
            reply: RawData = connector.arun(
                topic.call(RawData.json_from_native_object(data)),
                block=True,
                timeout=_TIMEOUT_S,
            )
        except ClientResponseError as error:
            if error.status == HTTPStatus.NOT_FOUND and self._generation == 0:
                self._should_close = False
                message = "Start a Realtime Engine with leased drive control."
            else:
                message = (
                    f"Realtime {data['operation']} rejected "
                    f"({error.status}): {error.message}"
                )
            raise ConnectionError(message) from error
        except (ClientError, TimeoutError) as error:
            message = f"Realtime {data['operation']} did not complete: {error}"
            raise ConnectionError(message) from error
        return reply.get_as_native_object()

    def _exchange(
        self,
        operation: _Operation,
        **fields: object,
    ) -> dict[str, object]:
        if self._closed:
            message = "The Realtime drive client is closed."
            raise RuntimeError(message)
        if operation == "observe" and not self._generation:
            message = "Reset Realtime drive control before reading feedback."
            raise RuntimeError(message)
        request = {
            "entity": self._entity,
            "owner": self._owner,
            "sequence": self._sequence,
            "operation": operation,
        }
        if operation == "reset":
            self._should_close = True
        self._sequence += 1
        reply = self._request({**request, **fields})
        if not isinstance(reply, dict) or any(
            reply.get(key) != value for key, value in request.items()
        ):
            message = "Engine returned a mismatched Realtime exchange."
            raise ValueError(message)
        return reply

    def _pose(self, reply: dict[str, object]) -> RealtimePose:
        x, y, z, yaw = _numbers(reply.get("pose"), 4)
        measured_at = _number(reply.get("measured_at"))
        frame = reply.get("frame")
        old = self._last_pose
        if (
            "frame" not in reply
            or (frame is not None and not isinstance(frame, str))
            or measured_at <= 0
            or (
                old is not None
                and (old.frame != frame or old.measured_at > measured_at)
            )
        ):
            message = "Engine returned an invalid Realtime pose frame or time."
            raise ValueError(message)
        pose = RealtimePose(x, y, z, yaw, frame, measured_at)
        self._last_pose = pose
        return pose

    def _observation(
        self,
        reply: dict[str, object],
        *,
        reset: bool = False,
    ) -> RealtimeObservation:
        generation, jpeg = reply.get("camera_session"), reply.get("jpeg")
        captured_at = _number(reply.get("capture_time"))
        received_at = _number(reply.get("received_at"))
        if (
            type(generation) is not int
            or (
                generation <= self._generation
                if reset
                else generation != self._generation
            )
            or captured_at <= 0
            or received_at <= 0
            or (not reset and captured_at < self._capture_time)
            or not isinstance(jpeg, bytes)
            or not jpeg
        ):
            message = (
                "Engine returned a stale or invalid Realtime camera frame."
            )
            raise ValueError(message)
        pose = self._pose(reply)
        self._generation, self._capture_time = generation, captured_at
        return RealtimeObservation(
            generation, captured_at, received_at, jpeg, pose,
        )

    def reset(
        self,
        pose: tuple[float, float, float] | None,
        *,
        forward_only: bool,
    ) -> RealtimeObservation:
        """Stop and reset, discarding any unfinished wheel interval."""
        reply = self._exchange("reset", pose=pose, forward_only=forward_only)
        observation = self._observation(reply, reset=True)
        self._selected = None
        return observation

    def observe(self) -> RealtimeObservation:
        """Read the latest capture without waiting for another frame."""
        return self._observation(self._exchange("observe"))

    def command(
        self,
        pwm: _Wheels,
        observation: RealtimeObservation,
    ) -> WheelBoundary:
        """Select new wheel inputs; confirm the preceding interval."""
        if not self._generation or observation.generation != self._generation:
            message = "Wheel command needs feedback from the current reset."
            raise ValueError(message)
        sequence = self._sequence
        reply = self._exchange(
            "command", pwm=pwm, capture_time=observation.captured_at,
        )
        pose = self._pose(reply)
        applied = self._applied(reply.get("applied"))
        if "applied" not in reply:
            message = "Engine did not report the preceding wheel interval."
            raise ValueError(message)
        self._selected = (sequence, pwm, pose.measured_at)
        return WheelBoundary(pose, applied)

    def _applied(self, value: object) -> AppliedWheelInterval | None:
        selected = self._selected
        if selected is None and value is None:
            return None
        if selected is not None and isinstance(value, dict):
            left, right = _numbers(value.get("pwm"), 2)
            started_at = _number(value.get("started_at"))
            seconds = _number(value.get("seconds"))
            sequence, pwm, started = selected
            applied_sequence = value.get("sequence")
            if (
                type(applied_sequence) is int
                and applied_sequence == sequence
                and (left, right) == pwm
                and started_at == started
                and seconds > 0
            ):
                return AppliedWheelInterval(sequence, pwm, started_at, seconds)
        message = "Engine did not confirm the preceding Realtime wheel input."
        raise ValueError(message)

    def close(self, *, check_health: bool = True) -> None:
        """Confirm zero input and release or report a lost lease.

        Closing twice is safe; a closed client cannot exchange.
        """
        if self._closed:
            return
        try:
            if self._should_close:
                reply = self._exchange("close")
                fault = reply.get("fault")
                if "fault" not in reply or (
                    fault is not None and not isinstance(fault, str)
                ):
                    message = "Engine did not confirm Realtime release."
                    raise ValueError(message)
                if fault is not None and check_health:
                    raise ValueError(fault)
        finally:
            self._closed = True
            self._should_close = False
            connector, self._connector = self._connector, None
            if connector is not None:
                connector.arun(
                    connector.context.aclose(),
                    block=True,
                    timeout=_TIMEOUT_S,
                )
