# Copyright (c) 2026 Duckietown contributors

"""Check the SDK's Realtime drive I/O."""

# ruff: noqa: S101

import asyncio
from contextlib import nullcontext
from types import SimpleNamespace
from unittest.mock import AsyncMock, Mock, call

import numpy as np
import pytest
from dtps_http import RawData
from duckietown_messages.actuators import DifferentialPWM
from duckietown_messages.geometry_3d import Transformation
from duckietown_messages.sensors import CompressedImage
from duckietown_messages.standard import Header

from duckietown.sdk.robots.duckiebot import realtime
from duckietown.sdk.utils.jpeg import JPEG

_ENTITY = "map_0/vehicle_0"


def _drive_reply(request: dict[str, object]) -> dict[str, object]:
    if request["operation"] == "close":
        return {**request, "fault": None}
    return {
        **request,
        "camera_session": 1,
        "jpeg": b"capture",
        "capture_time": 1.0,
        "received_at": 2.0,
        "measured_at": 2.0,
        "frame": "map_0",
        "pose": [0.0, 0.0, 0.0, 0.0],
    }


def test_observe_before_reset_leaves_first_exchange_at_sequence_zero(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """Reject premature feedback without consuming a sequence number."""
    robot = realtime.RealtimeDuckiebot(_ENTITY)
    request = Mock(side_effect=_drive_reply)
    monkeypatch.setattr(robot, "_request", request)

    with pytest.raises(RuntimeError, match="Reset"):
        robot.observe()
    request.assert_not_called()

    try:
        robot.reset(None, forward_only=False)
        robot.observe()
        sent = [invocation.args[0] for invocation in request.call_args_list]
        assert [(item["operation"], item["sequence"]) for item in sent] == [
            ("reset", 0), ("observe", 1),
        ]
    finally:
        robot.close()


def test_closed_drive_client_does_not_reopen_transport(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """Release once and reject exchanges on the closed client."""
    robot = realtime.RealtimeDuckiebot(_ENTITY)
    request = Mock(side_effect=_drive_reply)
    monkeypatch.setattr(robot, "_request", request)
    observation = robot.reset(None, forward_only=False)

    robot.close()
    robot.close()
    with pytest.raises(RuntimeError, match="closed"):
        robot.reset(None, forward_only=False)
    with pytest.raises(RuntimeError, match="closed"):
        robot.observe()
    with pytest.raises(RuntimeError, match="closed"):
        robot.command((0.0, 0.0), observation)

    sent = [
        invocation.args[0]["operation"]
        for invocation in request.call_args_list
    ]
    assert sent == ["reset", "close"]


def test_topic_feedback_uses_separate_and_advancing_sample_times(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """Read measured pose and RGB feedback without leasing the robot."""
    camera = Mock(subscribe=AsyncMock())
    pose = Mock(subscribe=AsyncMock())
    robot = Mock()
    robot.navigate.side_effect = [camera, pose]
    root = Mock(aclose=AsyncMock())
    root.navigate.return_value = robot
    connector = Mock(context=root)
    connector.arun.side_effect = lambda task, **_: asyncio.run(task)
    open_connector = Mock(return_value=connector)
    monkeypatch.setattr(realtime.DTPS, "get_connector", open_connector)
    monkeypatch.setattr(realtime, "time", lambda: 1000.0)
    monkeypatch.setattr(realtime, "monotonic", lambda: 10.0)

    bgr = np.full((8, 8, 3), (32, 80, 160), dtype=np.uint8)
    jpeg = JPEG.encode(bgr)

    def publish(camera_time: float, pose_time: float) -> None:
        image = CompressedImage(
            header=Header(timestamp=camera_time), format="jpeg", data=jpeg,
        )
        transform = Transformation.from_pq(
            np.array([1.0, 2.0, 0.0, 1.0, 0.0, 0.0, 0.0]),
            source="map_0",
            target=_ENTITY,
            header=Header(timestamp=pose_time),
        )
        receive_camera = camera.subscribe.await_args.args[0]
        receive_pose = pose.subscribe.await_args.args[0]
        asyncio.run(receive_camera(image.to_rawdata()))
        asyncio.run(receive_pose(transform.to_rawdata()))

    with realtime.RealtimeDuckiebotTopics(_ENTITY).feedback() as read:
        publish(999.75, 999.875)
        sample = read(0.01)
        np.testing.assert_allclose(sample.frame, bgr[..., ::-1], atol=2)
        assert sample.pose.target == _ENTITY
        assert (sample.pose.position.x, sample.pose.position.y) == (1, 2)
        assert (sample.frame_time_s, sample.pose_time_s) == (9.75, 9.875)

        publish(999.75, 1000.0)
        with pytest.raises(TimeoutError, match="Realtime"):
            read(0.01)
        publish(999.625, 1000.0)
        with pytest.raises(ValueError, match="timestamps moved backward"):
            read(0.01)

    open_connector.assert_called_once_with("127.0.0.1", 7501, shared=False)
    root.navigate.assert_called_once_with("robot", "map_0", "vehicle_0")
    assert robot.navigate.call_args_list == [
        call("sensor", "camera", "front_center", "jpeg"),
        call("state", "pose"),
    ]
    root.aclose.assert_awaited_once()


def test_topic_commands_publish_inputs_and_report_rejections(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """Use the simulator wheel topic, surfacing publication failures."""
    http = Mock()
    http.getresponse.side_effect = [
        nullcontext(SimpleNamespace(status=201)),
        nullcontext(SimpleNamespace(status=503)),
    ]
    monkeypatch.setattr(realtime, "HTTPConnection", Mock(return_value=http))
    robot = realtime.RealtimeDuckiebotTopics(_ENTITY)

    robot.send_wheels(0.2, 0.4)
    method, topic, body, headers = http.request.call_args.args
    raw = RawData(content=body, content_type=headers["Content-Type"])
    message = DifferentialPWM.model_validate(raw.get_as_native_object())
    assert method == "POST"
    assert topic == f"/robot/{_ENTITY}/actuator/wheels/base/pwm_filtered/"
    assert (message.left, message.right) == (0.2, 0.4)

    with pytest.raises(ConnectionError, match="HTTP 503"):
        robot.send_wheels(0.0, 0.0)
    assert http.close.call_args_list == [call(), call()]
