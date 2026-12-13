"""Regression tests for world-side session propagation in the SDK."""

import asyncio
import contextlib
import math
import threading
import unittest
from collections.abc import Coroutine
from types import TracebackType
from typing import Any, cast
from unittest.mock import AsyncMock, Mock, PropertyMock, patch

import numpy as np
import pytest
from dtps_http import RawData
from duckietown_messages.geometry_3d import (
    Position,
    Quaternion,
    Transformation,
)
from duckietown_messages.simulation import (
    CameraExposure,
    EgoLedProfile,
    SunDirection,
)

from duckietown.sdk.middleware.dtps.base import (
    DTPS,
    DTPSConnector,
    GenericDTPSPublisher,
    GenericDTPSSubscriber,
    _attach_dtps_timing_metadata,
    _get_dtps_timing_metadata,
    _strip_dtps_timing_metadata,
)
from duckietown.sdk.middleware.dtps.components import (
    DTPSMotorsDriver,
    DTPSWorldInput,
)
from duckietown.sdk.middleware.timing_profiler import TimingProfiler
from duckietown.sdk.robots.duckiebot import DB21M
from duckietown.sdk.robots.generic_vehicle import GenericVehicle
from duckietown.sdk.types import Component
from duckietown.sdk.utils.lane_position import (
    LanePositionCalculator,
    MapInterpreter,
    NotInLane,
    bezier_point,
    bezier_tangent,
)


class _LegacyLoopBoundQueue:
    def __init__(self, maxsize: int) -> None:
        self._loop = asyncio.get_event_loop()
        self._items: list[object] = []
        self._getters: list[asyncio.Future[object]] = []
        self._maxsize = maxsize

    def _assert_loop(self) -> None:
        if asyncio.get_running_loop() is not self._loop:
            message = "Task got Future attached to a different loop"
            raise RuntimeError(message)

    async def get(self) -> object:
        self._assert_loop()
        if self._items:
            return self._items.pop(0)
        future: asyncio.Future[object] = self._loop.create_future()
        self._getters.append(future)
        return await future

    async def put(self, item: object) -> None:
        self._assert_loop()
        if self._getters:
            getter = self._getters.pop(0)
            if not getter.done():
                getter.set_result(item)
            return
        self._items.append(item)


class _FakePublisher:
    async def publish(self, _raw_data: RawData) -> None:
        return None


class _FakePublisherContext:
    async def __aenter__(self) -> _FakePublisher:
        return _FakePublisher()

    async def __aexit__(
        self,
        exc_type: type[BaseException] | None,
        exc: BaseException | None,
        traceback_: TracebackType | None,
    ) -> None:
        return None


class _FakeTopic:
    def publisher_context(self) -> _FakePublisherContext:
        return _FakePublisherContext()


class _FakeContext:
    def navigate(self, *_args: str) -> _FakeTopic:
        return _FakeTopic()


class _InspectableConnector(DTPSConnector):
    def __init__(self, loop: asyncio.AbstractEventLoop) -> None:
        super().__init__(cast("Any", _FakeContext()), loop)
        self.futures: list[Any] = []

    def arun(
        self,
        coroutine: Coroutine[Any, Any, Any],
        *,
        block: bool = False,
        timeout: float = 1,
    ) -> object:
        coroutine = self._task(coroutine)
        future = asyncio.run_coroutine_threadsafe(coroutine, self._loop)
        self.futures.append(future)
        if block:
            return future.result(timeout=timeout)
        return None


class WorldSessionTests(unittest.TestCase):
    """Verify session IDs, vehicle outputs, and connector loops."""

    @staticmethod
    def _map_lane_curves(
        kind: str,
        coords: tuple[int, int],
        yaw: float,
    ) -> tuple[LanePositionCalculator, np.ndarray]:
        column, row = coords
        name = f"map_0/tile_{column}_{row}"
        map_data = {
            "frames": {
                "data": {
                    name: {
                        "pose": {
                            "x": float(column),
                            "y": float(row),
                            "yaw": yaw,
                        },
                    },
                },
            },
            "tiles": {"data": {name: {"type": kind}}},
            "tile_info": {"data": {"map_0": {"tile_size": {"x": 0.585}}}},
        }
        interpreter = MapInterpreter(map_data)
        tile = interpreter.get_tile(column, row)
        if tile is None:
            pytest.fail("Map tile was not loaded.")
        return LanePositionCalculator(interpreter), tile["curves"]

    def test_lane_grid_uses_tile_corner_coordinates(self) -> None:
        """Map a tile's area, corner at its frame pose, to its cell."""
        calculator = LanePositionCalculator(Mock(road_tile_size=0.585))
        for offset in (0.05, 0.5, 0.95):
            position = np.array([offset * 0.585, 0, 1.5 * 0.585])
            self.assertEqual(calculator.get_grid_coords(position), (0, 1))

    def test_lane_map_uses_complete_runtime_namespace(self) -> None:
        """Keep other replicas and authored maps out of each grid."""
        selected = "environment_2/map_0"
        other = "environment_10/map_0"
        authored = "environment_2/map_1"
        map_data = {
            "frames": {
                "data": {
                    f"{selected}/tile_0_0": {
                        "pose": {"x": 0.0, "y": 0.0, "yaw": 0.0},
                    },
                    f"{other}/tile_0_0": {
                        "pose": {"x": 0.0, "y": 0.0, "yaw": 1.0},
                    },
                    f"{authored}/tile_0_0": {
                        "pose": {"x": 0.0, "y": 0.0, "yaw": 2.0},
                    },
                },
            },
            "tiles": {
                "data": {
                    f"{selected}/tile_0_0": {"type": "straight"},
                    f"{other}/tile_0_0": {"type": "curve"},
                    f"{authored}/tile_0_0": {"type": "3way"},
                },
            },
            "tile_info": {
                "data": {
                    selected: {"tile_size": {"x": 0.585}},
                    other: {"tile_size": {"x": 1.0}},
                    authored: {"tile_size": {"x": 2.0}},
                },
            },
        }
        interpreter = MapInterpreter(map_data, tile_map_key=selected)
        self.assertEqual(interpreter.road_tile_size, 0.585)
        self.assertEqual(len(interpreter.grid), 1)
        tile = interpreter.get_tile(0, 0)
        if tile is None:
            pytest.fail("Selected replica tile was not loaded.")
        self.assertEqual(tile["kind"], "straight")
        self.assertEqual(tile["angle"], 0.0)

    def test_lane_curve_has_correct_radii_and_unit_alignment(self) -> None:
        """Connect circular corner lanes to canonical top/left edges."""
        size = 0.585
        map_data = {
            "frames": {
                "data": {
                    "map_0/tile_0_0": {
                        "pose": {"x": 0.0, "y": 0.0, "yaw": 0.0},
                    },
                },
            },
            "tiles": {"data": {"map_0/tile_0_0": {"type": "curve"}}},
            "tile_info": {"data": {"map_0": {"tile_size": {"x": size}}}},
        }
        interpreter = MapInterpreter(map_data)
        calculator = LanePositionCalculator(interpreter)
        tile = interpreter.get_tile(0, 0)
        if tile is None:
            pytest.fail("Corner tile was not loaded.")
        center = np.array([0.0, 0, 1.0]) * size
        endpoints = (
            ([[0.0, 0, 0.3], [0.7, 0, 1.0]], 0.7),
            ([[0.3, 0, 1.0], [0.0, 0, 0.7]], 0.3),
        )
        for curve, (expected, radius) in zip(
            tile["curves"],
            endpoints,
            strict=True,
        ):
            expected_endpoints = np.array(expected) * size
            np.testing.assert_allclose(curve[[0, -1]], expected_endpoints)
            position = bezier_point(curve, 0.5)
            measured_radius = float(np.linalg.norm(position - center))
            self.assertAlmostEqual(measured_radius, radius * size)
            tangent = bezier_tangent(curve, 0.5)
            angle = math.atan2(-tangent[2], tangent[0])
            lane = calculator.get_lane_pos2(position, angle)
            self.assertAlmostEqual(lane.dist, 0)
            self.assertAlmostEqual(lane.dot_dir, 1)

    def test_lane_curves_match_sandbox_connections(self) -> None:
        """Match rotated corner exits to the shipped sandbox map."""
        cases = (
            ((0, 0), -1.5706806282723, {(1, 0), (0, 1)}),
            ((0, 4), 3.14159265359, {(1, 4), (0, 3)}),
        )
        for coords, yaw, expected in cases:
            with self.subTest(coords=coords):
                calculator, curves = self._map_lane_curves(
                    "curve", coords, yaw,
                )
                center = np.array([coords[0] + 0.5, 0, coords[1] + 0.5])
                exits = curves[:, (0, -1), :] / calculator.road_tile_size
                offsets = exits.reshape(-1, 3) - center
                connected = {
                    (
                        coords[0] + round(2 * offset[0]),
                        coords[1] + round(2 * offset[2]),
                    )
                    for offset in offsets
                }
                self.assertEqual(connected, expected)

    def test_three_way_routes_match_sandbox_connections(self) -> None:
        """Connect every directed route between the three open edges."""
        cases = (
            ((0, 2), -1.5706806282723, {(0, 1), (0, 3), (1, 2)}),
            ((2, 2), 0.0, {(1, 2), (3, 2), (2, 3)}),
            ((2, 4), 3.14159265359, {(1, 4), (3, 4), (2, 3)}),
        )
        for coords, yaw, expected in cases:
            with self.subTest(coords=coords):
                calculator, curves = self._map_lane_curves("3way", coords, yaw)
                self.assertEqual(curves.shape, (6, 4, 3))
                center = np.array([coords[0] + 0.5, 0, coords[1] + 0.5])
                routes = set()
                for curve in curves:
                    endpoints = curve[[0, -1]] / calculator.road_tile_size
                    offsets = endpoints - center
                    route = tuple(
                        (
                            coords[0] + round(2 * offset[0]),
                            coords[1] + round(2 * offset[2]),
                        )
                        for offset in offsets
                    )
                    self.assertNotEqual(route[0], route[1])
                    routes.add(route)
                self.assertEqual(len(routes), 6)
                self.assertEqual(
                    {edge for route in routes for edge in route}, expected,
                )

    def test_three_way_lane_positions_follow_each_turn(self) -> None:
        """Keep lane offsets and headings correct along every route."""
        calculator, curves = self._map_lane_curves("3way", (2, 2), 0.0)
        for index, curve in enumerate(curves):
            for parameter in (0.1, 0.25, 0.5, 0.75, 0.9):
                with self.subTest(route=index, parameter=parameter):
                    position = bezier_point(curve, parameter)
                    tangent = bezier_tangent(curve, parameter)
                    heading = math.atan2(-tangent[2], tangent[0])
                    lane = calculator.get_lane_pos2(position, heading)
                    self.assertAlmostEqual(lane.dist, 0.0, places=4)
                    self.assertAlmostEqual(lane.dot_dir, 1.0, places=4)

    def test_three_way_lane_positions_reject_crossing_routes(self) -> None:
        """Keep offset poses on heading-compatible routes."""
        calculator, curves = self._map_lane_curves("3way", (2, 2), 0.0)
        minimum_alignment = math.cos(math.pi / 4)
        for index, curve in enumerate(curves):
            for parameter in np.linspace(0.1, 0.9, 9):
                center = bezier_point(curve, parameter)
                tangent = bezier_tangent(curve, parameter)
                tangent /= np.linalg.norm(tangent)
                right = np.cross([0, 1, 0], tangent)
                heading = math.atan2(-tangent[2], tangent[0])
                for offset in (-0.05, -0.03, 0.03, 0.05):
                    with self.subTest(
                        route=index, parameter=parameter, offset=offset,
                    ):
                        position = center + offset * right
                        lane = calculator.get_lane_pos2(position, heading)
                        self.assertGreaterEqual(
                            lane.dot_dir, minimum_alignment,
                        )

    def test_lane_position_signs_follow_right_vector(self) -> None:
        """Report rightward displacement and heading as positive."""
        calculator, curves = self._map_lane_curves("straight", (0, 0), 0.0)
        curve = curves[0]
        center = bezier_point(curve, 0.5)
        tangent = bezier_tangent(curve, 0.5)
        tangent /= np.linalg.norm(tangent)
        right = np.cross([0, 1, 0], tangent)
        heading = math.atan2(-tangent[2], tangent[0])
        for sign in (-1, 1):
            with self.subTest(sign=sign):
                lane = calculator.get_lane_pos2(
                    center + sign * 0.02 * right,
                    heading + sign * 0.1,
                )
                self.assertAlmostEqual(lane.dist, sign * 0.02, places=4)
                self.assertAlmostEqual(lane.angle_rad, sign * 0.1, places=4)

    def test_lane_position_matches_the_rendered_loop_map(self) -> None:
        """Place the loop map's spawn pose in its rendered right lane.

        The renderer puts tile ``(i, j)``'s corner at the frame pose and
        draws right-hand traffic. On the shipped ``loop`` map the robot
        spawns at (0.88, 0.185), heading +x, centred in the right lane
        of straight tile (1, 0); the gym environment passes
        ``(x, z, y)`` and the negated yaw.
        """
        size = 0.585
        map_data = {
            "frames": {
                "data": {
                    "map_0/tile_1_0": {
                        "pose": {"x": 1.0, "y": 0.0, "yaw": 4.71238898038469},
                    },
                    "map_0/tile_2_0": {
                        "pose": {"x": 2.0, "y": 0.0, "yaw": 0.0},
                    },
                },
            },
            "tiles": {
                "data": {
                    "map_0/tile_1_0": {"type": "straight"},
                    "map_0/tile_2_0": {"type": "curve"},
                },
            },
            "tile_info": {"data": {"map_0": {"tile_size": {"x": size}}}},
        }
        interpreter = MapInterpreter(map_data)
        calculator = LanePositionCalculator(interpreter)
        x, y = 0.88, 0.185
        lane = calculator.get_lane_pos2(np.array([x, 0, y]), -0.0)
        self.assertLess(abs(lane.dist), 0.015)
        self.assertGreater(lane.dot_dir, 0.99)
        # +y is left of a robot heading +x: towards the centre line
        left = calculator.get_lane_pos2(np.array([x, 0, y + 0.06]), 0.0)
        right = calculator.get_lane_pos2(np.array([x, 0, y - 0.06]), 0.0)
        self.assertLess(left.dist, -0.04)
        self.assertGreater(right.dist, 0.04)
        # a robot turned to its left (counter-clockwise yaw) reports < 0
        turned = calculator.get_lane_pos2(np.array([x, 0, y]), -0.3)
        self.assertAlmostEqual(turned.angle_rad, -0.3, places=2)
        tile = interpreter.get_tile(1, 0)
        if tile is None:
            pytest.fail("Straight tile was not loaded.")
        np.testing.assert_allclose(
            interpreter.tile_center(tile), np.array([1.5, 0, 0.5]) * size,
        )

    def test_curve_exits_lead_into_the_neighbouring_tile(self) -> None:
        """Follow every curve of the loop map into the tile it ends at.

        Curves end on a tile edge; the next tile is the one across that
        edge, whichever way the curve leaves.
        """
        size = 0.585
        quarter = 1.5707963267948966
        layout = {
            (0, 0): ("curve", 3 * quarter),
            (0, 1): ("straight", 0.0),
            (0, 2): ("curve", 2 * quarter),
            (1, 0): ("straight", 3 * quarter),
            (1, 1): ("floor", 0.0),
            (1, 2): ("straight", 3 * quarter),
            (2, 0): ("curve", 0.0),
            (2, 1): ("straight", 0.0),
            (2, 2): ("curve", quarter),
        }
        names = {(i, j): f"map_0/tile_{i}_{j}" for i, j in layout}
        interpreter = MapInterpreter(
            {
                "frames": {
                    "data": {
                        names[(i, j)]: {"pose": {"x": i, "y": j, "yaw": yaw}}
                        for (i, j), (_, yaw) in layout.items()
                    },
                },
                "tiles": {
                    "data": {
                        names[coords]: {"type": kind}
                        for coords, (kind, _) in layout.items()
                    },
                },
                "tile_info": {"data": {"map_0": {"tile_size": {"x": size}}}},
            },
        )
        for (i, j), (kind, _) in layout.items():
            if kind != "curve":
                continue
            tile = interpreter.get_tile(i, j)
            if tile is None:
                pytest.fail("Curve tile was not loaded.")
            for curve in tile["curves"]:
                end = bezier_point(curve, 1.0)
                tangent = bezier_tangent(curve, 1.0)
                heading = math.atan2(-tangent[2], tangent[0])
                x, z = end[0] / size, end[2] / size
                edges = (
                    (x, i + 1, (i + 1, j)),
                    (x, i, (i - 1, j)),
                    (z, j + 1, (i, j + 1)),
                    (z, j, (i, j - 1)),
                )
                across = [
                    coords
                    for value, edge, coords in edges
                    if math.isclose(value, edge, abs_tol=1e-6)
                ]
                with self.subTest(tile=(i, j), end=(x, z)):
                    self.assertEqual(len(across), 1, "not on one tile edge")
                    self.assertEqual(
                        interpreter._get_next_tile_coords_from_point(
                            end, heading,
                        ),
                        across[0],
                    )
                    kind_across = layout.get(across[0], ("none",))[0]
                    self.assertEqual(kind_across, "straight")

    def test_lane_position_keeps_misaligned_poses_on_the_nearest_lane(
        self,
    ) -> None:
        """Keep lane measurements when no route matches the heading."""
        calculator, curves = self._map_lane_curves("straight", (0, 0), 0.0)
        for index, curve in enumerate(curves):
            center = bezier_point(curve, 0.5)
            tangent = bezier_tangent(curve, 0.5)
            tangent /= np.linalg.norm(tangent)
            right = np.cross([0, 1, 0], tangent)
            heading = math.atan2(-tangent[2], tangent[0])
            for offset in (-0.02, 0.0, 0.02):
                for yaw in (-130, -90, -50, 50, 90, 130):
                    with self.subTest(route=index, offset=offset, yaw=yaw):
                        angle = math.radians(yaw)
                        position = center + offset * right
                        lane = calculator.get_lane_pos2(
                            position, heading + angle,
                        )
                        self.assertAlmostEqual(lane.dist, offset, places=4)
                        self.assertAlmostEqual(
                            lane.dot_dir, math.cos(angle), places=4,
                        )
                        self.assertAlmostEqual(
                            lane.angle_deg, yaw, places=4,
                        )

    def test_lane_position_rejects_missing_or_non_drivable_tiles(self) -> None:
        """Keep off-road detection separate from heading errors."""
        for tile in (None, {"drivable": False}):
            with self.subTest(tile=tile):
                interpreter = Mock(road_tile_size=0.585)
                interpreter.get_tile.return_value = tile
                calculator = LanePositionCalculator(interpreter)
                with pytest.raises(NotInLane):
                    calculator.get_lane_pos2(np.zeros(3), 0.0)

    def test_component_finalization_does_not_block_on_stop(self) -> None:
        """Keep blocking shutdown out of component finalizers."""
        with patch.object(Component, "stop") as stop:
            component = Component()
            component.start()
            del component
        stop.assert_not_called()

    def test_network_publish_drops_full_queue(self) -> None:
        """Drop excess commands instead of leaving waiting puts."""
        publisher = GenericDTPSPublisher.__new__(GenericDTPSPublisher)
        first = RawData.cbor_from_native_object({"command": 1})
        second = RawData.cbor_from_native_object({"command": 2})

        async def check() -> None:
            publisher._queue = asyncio.Queue(maxsize=1)
            await publisher._publish_network(first, 1)
            await asyncio.wait_for(
                publisher._publish_network(second, 2),
                timeout=0.1,
            )
            self.assertEqual(publisher._queue.qsize(), 1)
            self.assertEqual(publisher._queue.get_nowait(), (first, 1))
            publisher._queue.task_done()

        asyncio.run(check())

    def test_motors_stop_and_restart_with_nonzero_commands(self) -> None:
        """Clear stop overrides and retire old publisher workers."""
        loop, worker = self._start_loop()
        connector = _InspectableConnector(loop)
        received = threading.Event()
        expected = 0.2

        async def record(raw_data: RawData) -> None:
            payload = raw_data.get_as_native_object()
            if isinstance(payload, dict) and payload.get("left") == expected:
                received.set()

        try:
            with (
                patch.object(DTPS, "get_connector", return_value=connector),
                patch.object(
                    _FakePublisher,
                    "publish",
                    AsyncMock(side_effect=record),
                ),
            ):
                motors = DTPSMotorsDriver("127.0.0.1", 1, "robot", "")
                for pwm in (0.2, 0.3):
                    expected = pwm
                    received.clear()
                    motors.start()
                    try:
                        motors.set(pwm, pwm)
                        if not received.wait(1):
                            pytest.fail("Nonzero motor command was lost.")
                    finally:
                        motors.stop()
                    self.assertIsNone(motors._publisher_task)
        finally:
            self._stop_loop(loop, worker)

    def test_dtps_timing_metadata_round_trips_cleanly(self) -> None:
        """Keep timing metadata separate from callback payloads."""
        payload = {"session_id": 7, "compressed_image": b"\x00\xff"}
        enriched = _attach_dtps_timing_metadata(
            payload,
            engine_send_called_ns=123,
        )
        raw_data = RawData.cbor_from_native_object(enriched)
        received = raw_data.get_as_native_object()
        timing = _get_dtps_timing_metadata(received)
        if timing != {"engine_send_called_ns": 123}:
            pytest.fail("Timing metadata did not survive CBOR serialization.")
        if _strip_dtps_timing_metadata(received) != payload:
            pytest.fail("Timing metadata changed the callback payload.")
        if "__dtps_timing__" in payload:
            pytest.fail("Attaching timing metadata mutated the input.")

    def test_timing_profiler_handles_empty_and_zero_duration(self) -> None:
        """Log empty and zero-duration samples safely."""
        profiler = TimingProfiler("Test profiling")
        logger = Mock()
        profiler.log(logger)
        logger.info.assert_not_called()
        profiler.enable()
        profiler.log(logger)
        logger.info.assert_called_once_with(
            "\n%s:\n(no samples)\n",
            "Test profiling",
        )
        logger.info.reset_mock()
        profiler.observe("zero", 0)
        profiler.log(logger)
        call = logger.info.call_args
        if call is None or "inf" not in call.args[-1]:
            pytest.fail("Zero-duration samples did not log safely.")

    @staticmethod
    def _start_loop() -> tuple[asyncio.AbstractEventLoop, threading.Thread]:
        loop = asyncio.new_event_loop()

        def runner() -> None:
            asyncio.set_event_loop(loop)
            loop.run_forever()

        worker = threading.Thread(target=runner, daemon=True)
        worker.start()
        return loop, worker

    @staticmethod
    def _stop_loop(
        loop: asyncio.AbstractEventLoop,
        worker: threading.Thread,
    ) -> None:
        async def cancel_pending() -> None:
            tasks = [
                task
                for task in asyncio.all_tasks()
                if task is not asyncio.current_task()
            ]
            for task in tasks:
                task.cancel()
            await asyncio.gather(*tasks, return_exceptions=True)

        try:
            asyncio.run_coroutine_threadsafe(cancel_pending(), loop).result(
                timeout=1,
            )
        finally:
            loop.call_soon_threadsafe(loop.stop)
            worker.join(timeout=1)
            loop.close()

    def test_world_input_tracks_current_session_id(self) -> None:
        """Reject stale or invalid sessions before notifying readers."""
        world_input = DTPSWorldInput(
            "127.0.0.1",
            7501,
            "map_0/vehicle_0",
            "",
        )

        callback = Mock()
        world_input.attach(callback)
        payload = {"session_id": 7, "payload": "ok"}
        world_input._callback(payload)
        self.assertIs(world_input.latest, payload)
        self.assertEqual(world_input.current_session_id, 7)

        for session_id in (7, 6, True, None, "8"):
            world_input._callback({"session_id": session_id})
        with self.assertLogs("duckietown-sdk", level="WARNING") as captured:
            world_input._callback({"payload": "missing"})
        self.assertIn("session_id", captured.output[0])
        self.assertIn("Engine/SDK versions", captured.output[0])
        self.assertEqual(world_input.current_session_id, 7)
        self.assertIs(world_input.latest, payload)
        callback.assert_called_once_with(payload)
        world_input._callback({"session_id": 8})
        self.assertEqual(world_input.current_session_id, 8)
        self.assertEqual(callback.call_count, 2)

    def test_world_input_keeps_callback_session_stable(self) -> None:
        """Do not advance the session while an older callback runs."""
        world_input = DTPSWorldInput("127.0.0.1", 7501, "gym", "")
        entered = threading.Event()
        release = threading.Event()
        second_completed = threading.Event()
        observed: list[tuple[int, int | None]] = []

        def callback(message: dict) -> None:
            if message["session_id"] == 1:
                entered.set()
                release.wait(1)
            observed.append(
                (message["session_id"], world_input.current_session_id),
            )

        def deliver_second() -> None:
            world_input._callback({"session_id": 2})
            second_completed.set()

        world_input.attach(callback)
        first = threading.Thread(
            target=world_input._callback,
            args=({"session_id": 1},),
        )
        second = threading.Thread(target=deliver_second)
        first.start()
        try:
            self.assertTrue(entered.wait(1))
            second.start()
            self.assertFalse(second_completed.wait(0.05))
            self.assertEqual(world_input.current_session_id, 1)
        finally:
            release.set()
            first.join(timeout=1)
            if second.ident is not None:
                second.join(timeout=1)
        self.assertEqual(observed, [(1, 1), (2, 2)])

    def test_generic_vehicle_does_not_expose_gym_attach_api(self) -> None:
        """Keep Gym callbacks on the environment."""
        vehicle = GenericVehicle(
            "map_0/vehicle_0",
            simulated=True,
            gym_mode=True,
        )

        self.assertFalse(hasattr(vehicle, "attach"))

    def test_db21m_does_not_expose_per_vehicle_gym_step(self) -> None:
        """Keep world stepping on the environment rather than DB21M."""
        vehicle = DB21M(
            "map_0/vehicle_0",
            simulated=True,
            gym_mode=True,
        )

        self.assertFalse(hasattr(vehicle, "step"))

    def test_publisher_queue_is_created_on_connector_loop(self) -> None:
        """Create the queue on the connector loop without a worker."""
        loop, worker = self._start_loop()
        connector = _InspectableConnector(loop)

        try:
            with (
                patch.object(DTPS, "get_connector", return_value=connector),
                patch(
                    "duckietown.sdk.middleware.dtps.base.Queue",
                    _LegacyLoopBoundQueue,
                ),
            ):
                publisher = GenericDTPSPublisher(
                    "127.0.0.1",
                    7501,
                    "map_0/vehicle_0",
                    ("commands",),
                )

            self.assertIsInstance(publisher._queue, _LegacyLoopBoundQueue)
            if len(connector.futures) != 1:
                pytest.fail("Constructor started an extra publisher task.")
            created_queue = connector.futures[0].result(timeout=1)
            if not isinstance(created_queue, _LegacyLoopBoundQueue):
                pytest.fail("Queue was not created on the connector loop.")
        finally:
            self._stop_loop(loop, worker)

    def test_db21m_builds_world_entity_output(self) -> None:
        """Pack both wheel commands into the vehicle's world output."""
        vehicle = DB21M(
            "map_0/vehicle_0",
            simulated=True,
            gym_mode=True,
        )

        entity_output = vehicle.make_world_entity_output(0.3, 0.4)

        self.assertIsNotNone(entity_output.differential_pwm)
        self.assertEqual(entity_output.differential_pwm.left, 0.3)
        self.assertEqual(entity_output.differential_pwm.right, 0.4)
        self.assertIsNone(entity_output.state_reset_pose)

    def test_db21m_builds_reset_to_pose(self) -> None:
        """Send the reset pose along with the reset flag."""
        vehicle = DB21M(
            "map_0/vehicle_0",
            simulated=True,
            gym_mode=True,
        )
        pose = Transformation(
            position=Position(x=1.3, y=0.42, z=0.0),
            rotation=Quaternion(w=1.0, x=0.0, y=0.0, z=0.0),
        )

        entity_output = vehicle.make_world_entity_output(
            0.0,
            0.0,
            reset_state=True,
            reset_pose=pose,
        )

        self.assertTrue(entity_output.state_reset_flag.data)
        self.assertEqual(entity_output.state_reset_pose, pose)
        with pytest.raises(ValueError, match="reset_state"):
            vehicle.make_world_entity_output(reset_pose=pose)

    def test_db21m_builds_camera_exposure_only_for_resets(self) -> None:
        """Do not allow a camera change in a normal action command."""
        vehicle = DB21M("map_0/vehicle_0", simulated=True, gym_mode=True)
        exposure = CameraExposure(sensor="front_center", offset_ev=-1)
        command = vehicle.make_world_entity_output(
            reset_state=True, reset_camera_exposure=exposure,
        )
        self.assertEqual(command.state_reset_camera_exposure, exposure)
        for flag in (None, False):
            with pytest.raises(ValueError, match="reset_state=True"):
                vehicle.make_world_entity_output(
                    reset_state=flag, reset_camera_exposure=exposure,
                )

    def test_db21m_builds_sun_direction_only_for_resets(self) -> None:
        """Do not allow a lighting change in a normal action command."""
        vehicle = DB21M("map_0/vehicle_0", simulated=True, gym_mode=True)
        sun = SunDirection(azimuth_deg=180, elevation_deg=30)
        command = vehicle.make_world_entity_output(
            reset_state=True, reset_sun_direction=sun,
        )
        self.assertEqual(command.state_reset_sun_direction, sun)
        with pytest.raises(ValueError, match="reset_state=True"):
            vehicle.make_world_entity_output(reset_sun_direction=sun)

    def test_db21m_rejects_mixing_ego_leds_and_live_lamps(self) -> None:
        """A Gym reset profile and direct LED commands are exclusive."""
        vehicle = DB21M("map_0/vehicle_0", simulated=True, gym_mode=True)
        leds = EgoLedProfile(
            front_intensity_scale=0.5, rear_intensity_scale=1, range_scale=1,
        )
        with pytest.raises(ValueError, match="reset_state=True"):
            vehicle.make_world_entity_output(reset_ego_leds=leds)
        with pytest.raises(ValueError, match="direct light commands"):
            vehicle.make_world_entity_output(
                reset_state=True, reset_ego_leds=leds,
                front_left_rgba=(1, 1, 1, 1), front_right_rgba=(1, 1, 1, 1),
                back_left_rgba=(1, 0, 0, 1), back_right_rgba=(1, 0, 0, 1),
            )
        command = vehicle.make_world_entity_output(
            reset_state=True, reset_ego_leds=leds,
        )
        self.assertEqual(command.state_reset_ego_leds, leds)

    def test_dtps_duckiebot_resets_to_pose_in_real_time(self) -> None:
        """Publish reset poses on state/reset_pose in real time."""
        vehicle = DB21M("map_0/vehicle_0", simulated=True)
        component = vehicle.state_reset_pose
        self.assertIs(type(component).publish, GenericDTPSPublisher.publish)
        pose = Transformation(
            position=Position(x=1.3, y=0.42, z=0.0),
            rotation=Quaternion(w=1.0, x=0.0, y=0.0, z=0.0),
        )
        with patch.object(component, "publish") as publish:
            component.set(pose)
        (message,), _ = publish.call_args
        self.assertEqual(
            (message.position.x, message.position.y, message.rotation.w),
            (1.3, 0.42, 1.0),
        )
        self.assertEqual(component._topic, ("state", "reset_pose"))
        self.assertGreater(message.header.timestamp, 0)
        gym_vehicle = DB21M("map_0/vehicle_0", simulated=True, gym_mode=True)
        self.assertIsNot(
            type(gym_vehicle.state_reset_pose).publish,
            GenericDTPSPublisher.publish,
        )

    def test_reset_pose_retains_the_message_when_not_publishing(self) -> None:
        """Keep the prepared pose, as the reset flag keeps its own."""
        vehicle = DB21M("map_0/vehicle_0", simulated=True)
        component = vehicle.state_reset_pose
        pose = Transformation(
            position=Position(x=1.3, y=0.42, z=0.0),
            rotation=Quaternion(w=1.0, x=0.0, y=0.0, z=0.0),
        )
        self.assertIsNone(component.pose)

        with patch.object(component, "publish") as publish:
            component.set(pose, publish=False)

        publish.assert_not_called()
        self.assertIsNotNone(component.pose)
        self.assertEqual(component.pose.position.x, 1.3)
        self.assertGreater(component.pose.header.timestamp, 0)

        # publishing sends the retained message, not a throwaway copy
        with patch.object(component, "publish") as publish:
            component.set(pose)
        (message,), _ = publish.call_args
        self.assertIs(message, component.pose)

    @staticmethod
    def _offline() -> contextlib.ExitStack:
        """Make start()/stop() state flips, with no transport."""
        stack = contextlib.ExitStack()
        for cls in (GenericDTPSSubscriber, GenericDTPSPublisher):
            stack.enter_context(patch.object(cls, "_start"))
            stack.enter_context(patch.object(cls, "_stop"))
        return stack

    def test_stop_releases_a_started_reset_pose_component(self) -> None:
        """Stop the reset-pose publisher the caller started."""
        vehicle = DB21M("map_0/vehicle_0", simulated=True)

        with self._offline():
            reset_pose = vehicle.state_reset_pose
            vehicle.start()
            # start() never starts it, so the caller does
            reset_pose.start()
            vehicle.stop()

            self.assertFalse(reset_pose.has_started)
            # starting it again must not raise "already started"
            reset_pose.start()
            reset_pose.stop()

    def test_stop_leaves_an_unused_reset_pose_component_alone(self) -> None:
        """Do not build a publisher the robot never used."""
        vehicle = DB21M("map_0/vehicle_0", simulated=True)

        with self._offline():
            vehicle.start()
            vehicle.stop()

        self.assertNotIn(("state_reset_pose", ""), vehicle._components)

    def test_dtps_duckiebot_components_use_dtps_publishers(self) -> None:
        """Use DTPS publishers for motors, lights, and state reset."""
        vehicle = DB21M(
            "map_0/vehicle_0",
            simulated=True,
        )

        self.assertIs(
            type(vehicle.motors).publish,
            GenericDTPSPublisher.publish,
        )
        self.assertIs(
            type(vehicle.lights).publish,
            GenericDTPSPublisher.publish,
        )
        self.assertIs(
            type(vehicle.state_reset_flag).publish,
            GenericDTPSPublisher.publish,
        )
        self.assertIsNotNone(vehicle.motors.differential_pwm)
        self.assertIsNotNone(vehicle.lights.car_lights)
        self.assertIsNotNone(vehicle.state_reset_flag.boolean)

    def test_generic_vehicle_start_does_not_touch_delta_time(self) -> None:
        """Start map components without creating a time driver."""
        vehicle = GenericVehicle(
            "map_0/vehicle_0",
            simulated=True,
            gym_mode=True,
        )
        map_frames = Mock()
        map_tile_info = Mock()
        map_tiles = Mock()

        with (
            patch.object(
                GenericVehicle,
                "delta_time",
                new_callable=PropertyMock,
                side_effect=AssertionError,
            ),
            patch.object(
                GenericVehicle,
                "map_frames",
                new_callable=PropertyMock,
                return_value=map_frames,
            ),
            patch.object(
                GenericVehicle,
                "map_tile_info",
                new_callable=PropertyMock,
                return_value=map_tile_info,
            ),
            patch.object(
                GenericVehicle,
                "map_tiles",
                new_callable=PropertyMock,
                return_value=map_tiles,
            ),
        ):
            vehicle.start()
            vehicle.stop()

        map_frames.start.assert_called_once_with()
        map_tile_info.start.assert_called_once_with()
        map_tiles.start.assert_called_once_with()
        map_frames.stop.assert_called_once_with()
        map_tile_info.stop.assert_called_once_with()
        map_tiles.stop.assert_called_once_with()


if __name__ == "__main__":
    unittest.main()
