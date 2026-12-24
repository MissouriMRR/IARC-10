"""
Checks what Interdrone's receive loop does with each message, with no real networking,
flight controller or other drones.

    uv run pytest tests/interdrone_loop_test.py

Each test feeds messages to start_interdrone() through a fake networking layer, then checks
the messages sent back and the state left behind.
"""

# Fakes stand in for the vehicle and the networking thread.
# pyright: reportPrivateUsage=false, reportAttributeAccessIssue=false, reportExplicitAny=false

import asyncio
import queue
import time
from collections import deque
from collections.abc import Callable, Coroutine
from types import SimpleNamespace
from typing import Any, override
from unittest.mock import MagicMock

import pytest

from flight import flight_log
from flight.waypoint import Waypoint
from interdrone_communication import networking_thread
from interdrone_communication.message_types import Message, MessageType
from interdrone_communication.networking_interface import NetworkingInterface
from state_machine import interdrone as interdrone_module
from state_machine.drone import Drone
from state_machine.drone_state import DroneState
from state_machine.flight_settings import FlightSettings
from state_machine.interdrone import CMD_MSG, Interdrone

APP_ID = 0
WAIT_TIMEOUT_S = 10.0

# (message type, drones it was sent to, data)
Sent = tuple[MessageType, tuple[int, ...], dict[str, Any]]


class FakeNetworking:
    """Stands in for NetworkingInterface: hands out queued messages and records sends."""

    def __init__(self) -> None:
        self.inbox: deque[Message] = deque()
        self.sent: list[Message] = []
        # True once the loop has asked for a message and found none left.
        self.idle: bool = False
        # Called with each sent message; returns the messages that come back in response.
        self.reply: Callable[[Message], list[Message]] = lambda _: []

    def try_get_server_message(self, timeout: float = 0.0) -> Message | None:
        del timeout
        if self.inbox:
            return self.inbox.popleft()
        self.idle = True
        return None

    def queue_client_message(self, message: Message, timeout: float | None = None) -> None:
        del timeout
        self.sent.append(message)
        self.inbox.extend(self.reply(message))


class Swarm:
    """One drone's Interdrone, in a four-drone mission whose other drones are faked."""

    def __init__(self, drone_id: int, pinged: bool = True) -> None:
        settings = FlightSettings(
            drone_ID=drone_id,
            drones_in_mission=[1, 2, 3, 4],
            drone_info=[{"id": i, "IP": "127.0.0.1", "port": 5000 + i} for i in (1, 2, 3, 4)],
            app_latitude=37.5,
            app_longitude=-91.5,
        )
        self.vehicle: SimpleNamespace = SimpleNamespace(
            armed=True,
            parameters={},
            location=SimpleNamespace(global_relative_frame=SimpleNamespace(lat=10.0, lon=20.0)),
        )
        drone = Drone()
        drone._vehicle = self.vehicle
        self.interdrone: Interdrone = Interdrone(settings, drone)
        self.networking: FakeNetworking = self.interdrone.networking
        self.start_land: MagicMock = MagicMock()
        self.start_emergency_land: MagicMock = MagicMock()
        self.interdrone.start_land = self.start_land
        self.interdrone.start_emergency_land = self.start_emergency_land
        for state in self.interdrone.drone_states:
            state.ping_response = pinged

    def peer(self, drone_id: int) -> DroneState:
        state = self.interdrone.get_drone_state_from_id(drone_id)
        assert state is not None
        return state

    def receive(self, *messages: Message, until: Callable[[], bool] = lambda: True) -> list[Sent]:
        """
        Run the loop until it has handled `messages` and `until()` is true (for work the loop
        hands to a background task). Returns what was sent during the run.
        """
        already_sent = len(self.networking.sent)
        asyncio.run(self._receive(messages, until))
        return [
            (m.id, m.drones_to_send_data, dict(m.data)) for m in self.networking.sent[already_sent:]
        ]

    async def _receive(self, messages: tuple[Message, ...], until: Callable[[], bool]) -> None:
        self.networking.inbox.extend(messages)
        self.networking.idle = False
        loop_task = asyncio.ensure_future(self.interdrone.start_interdrone())
        async with asyncio.timeout(WAIT_TIMEOUT_S):
            while not (self.networking.idle and not self.networking.inbox and until()):
                if loop_task.done():
                    loop_task.result()
                    pytest.fail("The receive loop returned")
                await asyncio.sleep(0.005)
        loop_task.cancel()


@pytest.fixture(autouse=True)
def fake_networking(monkeypatch: pytest.MonkeyPatch) -> None:
    class FakeNetworkingThread:
        def run_networking_thread(
            self, resources_ready: "queue.Queue[FakeNetworking]", _settings: FlightSettings
        ) -> None:
            resources_ready.put(FakeNetworking())

    monkeypatch.setattr(networking_thread, "NetworkingThread", FakeNetworkingThread)
    monkeypatch.setattr(interdrone_module, "ARM_RESEND_DELAY_S", 0.01)


def msg(
    id: MessageType,
    sender: int,
    data: dict[str, Any] | None = None,
    to: tuple[int, ...] = (1,),
) -> Message:
    return Message.create(id=id, drones_to_send_data=to, sender_id=sender, data=data or {})


def waypoint(waypoint_id: int, drone_id: int = 2) -> Waypoint:
    return Waypoint(drone_id=drone_id, lat=1.0, long=2.0, waypoint_id=waypoint_id)


# --- ARM ---


def test_arm_on_drone_1_is_relayed() -> None:
    swarm = Swarm(1)
    sent = swarm.receive(msg(MessageType.ARM, APP_ID))
    assert swarm.interdrone.cmd_msg == CMD_MSG.ARM
    assert sent == [(MessageType.ARM, (2, 3, 4), {})]


def test_arm_on_follower_is_acked() -> None:
    swarm = Swarm(2)
    sent = swarm.receive(msg(MessageType.ARM, 1))
    assert swarm.interdrone.cmd_msg == CMD_MSG.ARM
    assert sent == [(MessageType.ARM_ACK, (1,), {})]


def test_arm_without_every_ping_is_nacked_by_follower() -> None:
    swarm = Swarm(2)
    swarm.peer(3).ping_response = False
    sent = swarm.receive(msg(MessageType.ARM, 1))
    assert swarm.interdrone.cmd_msg == CMD_MSG.NONE
    assert sent == [(MessageType.ARM_NACK, (1,), {})]


def test_arm_without_every_ping_is_ignored_by_drone_1() -> None:
    swarm = Swarm(1, pinged=False)
    assert swarm.receive(msg(MessageType.ARM, APP_ID)) == []
    assert swarm.interdrone.cmd_msg == CMD_MSG.NONE


def test_arm_nack_resends_arm_to_that_drone() -> None:
    swarm = Swarm(1)
    swarm.peer(3).armed = True
    sent = swarm.receive(
        msg(MessageType.ARM_NACK, 3), until=lambda: len(swarm.networking.sent) == 1
    )
    assert sent == [(MessageType.ARM, (3,), {})]
    assert swarm.peer(3).armed is False


def test_arm_nack_from_self_is_ignored(caplog: pytest.LogCaptureFixture) -> None:
    swarm = Swarm(1)
    # Handled inline rather than in a resend task, so it has logged by the time the loop is idle.
    assert swarm.receive(msg(MessageType.ARM_NACK, 1)) == []
    assert "Ignoring ARM_NACK from self" in caplog.text


# --- Acks that set a flag on the sender's DroneState ---

FLAG_ACKS = [
    (MessageType.ARM_ACK, "armed"),
    (MessageType.START_TAKEOFF_ACK, "takeoff"),
    (MessageType.START_MISSION_ACK, "mission_start"),
    (MessageType.NEW_WAYPOINTS_ACK, "waypoint_up_to_date"),
    (MessageType.REACHED_WAYPOINT_ACK, "waypoint_up_to_date"),
]


@pytest.mark.parametrize(("ack", "flag"), FLAG_ACKS)
def test_ack_sets_flag_on_sender_only(ack: MessageType, flag: str) -> None:
    swarm = Swarm(1)
    assert swarm.receive(msg(ack, 3)) == []
    assert [getattr(swarm.peer(i), flag) for i in (2, 3, 4)] == [False, True, False]


@pytest.mark.parametrize(("ack", "flag"), FLAG_ACKS)
def test_ack_from_unknown_drone_changes_nothing(ack: MessageType, flag: str) -> None:
    swarm = Swarm(1)
    assert swarm.receive(msg(ack, 9)) == []
    assert not any(getattr(swarm.peer(i), flag) for i in (2, 3, 4))


# --- START_TAKEOFF and START_MISSION ---

START_COMMANDS = [
    (MessageType.START_TAKEOFF, MessageType.START_TAKEOFF_ACK, CMD_MSG.TAKEOFF),
    (MessageType.START_MISSION, MessageType.START_MISSION_ACK, CMD_MSG.MISSION),
]


@pytest.mark.parametrize(("command", "ack", "cmd_msg"), START_COMMANDS)
def test_start_command_when_armed(command: MessageType, ack: MessageType, cmd_msg: CMD_MSG) -> None:
    drone_1, follower = Swarm(1), Swarm(2)
    for swarm in (drone_1, follower):
        swarm.interdrone.cmd_msg = CMD_MSG.ARM

    assert drone_1.receive(msg(command, APP_ID)) == [(command, (2, 3, 4), {})]
    assert follower.receive(msg(command, 1)) == [(ack, (1,), {})]
    assert drone_1.interdrone.cmd_msg == follower.interdrone.cmd_msg == cmd_msg


@pytest.mark.parametrize("drone_id", [1, 2])
@pytest.mark.parametrize("current", [c for c in CMD_MSG if c is not CMD_MSG.ARM])
@pytest.mark.parametrize("command", [MessageType.START_TAKEOFF, MessageType.START_MISSION])
def test_start_command_when_not_armed_is_ignored(
    command: MessageType, current: CMD_MSG, drone_id: int
) -> None:
    swarm = Swarm(drone_id)
    swarm.interdrone.cmd_msg = current
    assert swarm.receive(msg(command, APP_ID)) == []
    assert swarm.interdrone.cmd_msg == current


# --- DISARM, LAND and EMERGENCY_LAND ---


@pytest.mark.parametrize(
    ("drone_id", "relayed"), [(1, [(MessageType.DISARM, (2, 3, 4), {})]), (2, [])]
)
def test_disarm(drone_id: int, relayed: list[Sent]) -> None:
    swarm = Swarm(drone_id)
    assert swarm.receive(msg(MessageType.DISARM, APP_ID)) == relayed
    assert swarm.interdrone.cmd_msg == CMD_MSG.DISARM
    assert swarm.vehicle.armed is False


@pytest.mark.parametrize("copies", [1, 3])
@pytest.mark.parametrize("drone_id", [1, 2])
def test_land_acts_once(drone_id: int, copies: int) -> None:
    swarm = Swarm(drone_id)
    sent = swarm.receive(*[msg(MessageType.LAND, APP_ID)] * copies)
    assert sent == ([(MessageType.LAND, (2, 3, 4), {})] if drone_id == 1 else [])
    assert swarm.interdrone.cmd_msg == CMD_MSG.LAND
    swarm.start_land.assert_called_once_with()
    swarm.start_emergency_land.assert_not_called()


@pytest.mark.parametrize("copies", [1, 3])
@pytest.mark.parametrize("drone_id", [1, 2])
def test_emergency_land_acts_once(drone_id: int, copies: int) -> None:
    swarm = Swarm(drone_id)
    sent = swarm.receive(*[msg(MessageType.EMERGENCY_LAND, APP_ID)] * copies)
    assert sent == ([(MessageType.EMERGENCY_LAND, (2, 3, 4), {})] if drone_id == 1 else [])
    assert swarm.interdrone.cmd_msg == CMD_MSG.EMERGENCY_LAND
    swarm.start_emergency_land.assert_called_once_with()
    swarm.start_land.assert_not_called()


def test_land_does_not_override_emergency_land() -> None:
    swarm = Swarm(1)
    swarm.receive(msg(MessageType.EMERGENCY_LAND, APP_ID), msg(MessageType.LAND, APP_ID))
    assert swarm.interdrone.cmd_msg == CMD_MSG.EMERGENCY_LAND
    swarm.start_land.assert_not_called()


def test_emergency_land_overrides_land() -> None:
    swarm = Swarm(1)
    swarm.receive(msg(MessageType.LAND, APP_ID), msg(MessageType.EMERGENCY_LAND, APP_ID))
    assert swarm.interdrone.cmd_msg == CMD_MSG.EMERGENCY_LAND
    swarm.start_emergency_land.assert_called_once_with()


# --- Waypoints and positions ---


def test_new_waypoints_with_matching_checksum_are_acked() -> None:
    swarm = Swarm(1)
    first, second = waypoint(100), waypoint(200)
    sent = swarm.receive(
        msg(
            MessageType.NEW_WAYPOINTS,
            2,
            {"newWaypoints": [first], "sender_drone_waypoints_checksum": 100},
        ),
        # The checksum covers the sender's whole list, not just what this message adds.
        msg(
            MessageType.NEW_WAYPOINTS,
            2,
            {"newWaypoints": [second], "sender_drone_waypoints_checksum": 300},
        ),
    )
    assert sent == [(MessageType.NEW_WAYPOINTS_ACK, (2,), {})] * 2
    assert swarm.peer(2).list_of_waypoints == [first, second]
    assert swarm.peer(3).list_of_waypoints == []
    assert not swarm.peer(2).is_stale(60)


def test_new_waypoints_with_wrong_checksum_asks_to_resync() -> None:
    swarm = Swarm(1)
    own = [waypoint(1, drone_id=1)]
    swarm.interdrone.drone.updateWaypoints(own)
    swarm.peer(2).waypoint_up_to_date = True
    sent = swarm.receive(
        msg(
            MessageType.NEW_WAYPOINTS,
            2,
            {"newWaypoints": [waypoint(100)], "sender_drone_waypoints_checksum": 999},
        )
    )
    assert sent == [
        (MessageType.RECONFIRM_WAYPOINTS, (2,), {"all_waypoints": own, "need_response": True})
    ]
    assert swarm.peer(2).waypoint_up_to_date is False


@pytest.mark.parametrize("need_response", [True, False])
def test_reconfirm_waypoints_replaces_the_list(need_response: bool) -> None:
    swarm = Swarm(1)
    own = [waypoint(1, drone_id=1)]
    swarm.interdrone.drone.updateWaypoints(own)
    swarm.peer(2).list_of_waypoints = [waypoint(100)]
    correct = [waypoint(200), waypoint(300)]
    sent = swarm.receive(
        msg(
            MessageType.RECONFIRM_WAYPOINTS,
            2,
            {"all_waypoints": correct, "need_response": need_response},
        )
    )
    reply = (MessageType.RECONFIRM_WAYPOINTS, (2,), {"all_waypoints": own, "need_response": False})
    assert sent == ([reply] if need_response else [])
    assert swarm.peer(2).list_of_waypoints == correct
    assert swarm.peer(2).waypoint_up_to_date is True
    assert not swarm.peer(2).is_stale(60)


def test_reached_waypoint_is_removed_and_acked() -> None:
    swarm = Swarm(1)
    first, second = waypoint(100), waypoint(200)
    swarm.peer(2).list_of_waypoints = [first, second]
    sent = swarm.receive(msg(MessageType.REACHED_WAYPOINT, 2, {"reached_waypoint_id": 100}))
    assert sent == [(MessageType.REACHED_WAYPOINT_ACK, (2,), {})]
    assert swarm.peer(2).list_of_waypoints == [second]
    assert swarm.peer(2).last_reached_waypoint is first
    assert first.has_visited
    assert not swarm.peer(2).is_stale(60)


def test_reached_unknown_waypoint_is_still_acked() -> None:
    swarm = Swarm(1)
    held = waypoint(100)
    swarm.peer(2).list_of_waypoints = [held]
    sent = swarm.receive(msg(MessageType.REACHED_WAYPOINT, 2, {"reached_waypoint_id": 555}))
    assert sent == [(MessageType.REACHED_WAYPOINT_ACK, (2,), {})]
    assert swarm.peer(2).list_of_waypoints == [held]
    assert swarm.peer(2).last_reached_waypoint is None


def test_position_report_is_stored() -> None:
    swarm = Swarm(1)
    report = msg(MessageType.POSITION_REPORT, 2, {"lat": 1.5, "lon": 2.5, "alt": 3.5})
    assert swarm.receive(report) == []
    assert swarm.peer(2).live_position == (1.5, 2.5)
    assert swarm.peer(2).live_altitude == 3.5
    assert not swarm.peer(2).is_stale(60)


@pytest.mark.parametrize(
    "message",
    [
        msg(
            MessageType.NEW_WAYPOINTS,
            9,
            {"newWaypoints": [], "sender_drone_waypoints_checksum": 0},
        ),
        msg(MessageType.REACHED_WAYPOINT, 9, {"reached_waypoint_id": 1}),
        msg(MessageType.RECONFIRM_WAYPOINTS, 9, {"all_waypoints": [], "need_response": True}),
        msg(MessageType.POSITION_REPORT, 9, {"lat": 1.0, "lon": 1.0, "alt": 1.0}),
    ],
    ids=lambda m: m.id.name,
)
def test_waypoint_messages_from_unknown_drone_are_ignored(message: Message) -> None:
    assert Swarm(1).receive(message) == []


# --- Photos ---


def test_share_photos_logs_each_photo_and_acks_once(monkeypatch: pytest.MonkeyPatch) -> None:
    event = MagicMock()
    monkeypatch.setattr(flight_log, "event", event)
    swarm = Swarm(1)
    photos = [
        {"cornerCoordinates": [(1, 2), (3, 4)], "mines": [(5, 6)]},
        {"cornerCoordinates": "bad", "mines": [None]},
    ]
    sent = swarm.receive(msg(MessageType.SHARE_PHOTOS, 2, {"photos": photos}))
    assert sent == [(MessageType.SHARE_PHOTOS_ACK, (2,), {})]
    assert [call.kwargs for call in event.call_args_list] == [
        {"peer": 2, "corners": [(1.0, 2.0), (3.0, 4.0)], "mines": [(5.0, 6.0)]},
        {"peer": 2, "corners": [], "mines": []},
    ]
    assert not swarm.peer(2).is_stale(60)


def test_share_photos_ack_marks_sender_as_heard() -> None:
    swarm = Swarm(1)
    assert swarm.receive(msg(MessageType.SHARE_PHOTOS_ACK, 2)) == []
    assert not swarm.peer(2).is_stale(60)
    assert swarm.peer(3).is_stale(60)


# --- App messages relayed through drone 1 ---


def test_app_coords_are_sent_on_by_drone_1_only() -> None:
    message = msg(MessageType.SEND_APP_COORDS, APP_ID, {"app_latitude": 1.0, "app_longitude": 2.0})
    # Drone 1 sends the coordinates from its own settings, not the ones it received.
    assert Swarm(1).receive(message) == [
        (
            MessageType.SEND_APP_COORDS,
            (2, 3, 4),
            {"app_latitude": 37.5, "app_longitude": -91.5},
        )
    ]
    assert Swarm(2).receive(message) == []


RELAYED_TO_TARGET = [
    (MessageType.SEND_GROUND_TRUTH_COORDS, {"lat": 11.0, "lon": 22.0}),
    (MessageType.COMMAND_OFFSET_DISTRIBUTION, {}),
]


@pytest.mark.parametrize(("command", "data"), RELAYED_TO_TARGET)
def test_command_for_another_drone_is_relayed_by_drone_1_only(
    command: MessageType, data: dict[str, Any]
) -> None:
    message = msg(command, APP_ID, data, to=(3,))
    assert Swarm(1).receive(message) == [(command, (3,), data)]
    assert Swarm(2).receive(message) == []


RELAYED_TO_APP = [
    (MessageType.SEND_GROUND_TRUTH_COORDS_ACK, {"calculating_drone_id": 3}),
    (
        MessageType.COMMAND_OFFSET_DISTRIBUTION_ACK,
        {"num_drones": 1, "drone_ack_list": [{"drone_id": 2, "acked": True}]},
    ),
]


@pytest.mark.parametrize(("ack", "data"), RELAYED_TO_APP)
def test_ack_for_the_app_is_relayed_by_drone_1_only(ack: MessageType, data: dict[str, Any]) -> None:
    drone_1 = Swarm(1)
    assert drone_1.receive(msg(ack, 3, data)) == [(ack, (APP_ID,), data)]
    assert drone_1.networking.sent[0].sender_id == 1
    assert drone_1.receive(msg(ack, 1, data)) == []
    assert Swarm(2).receive(msg(ack, 3, data)) == []


@pytest.fixture
def fast_sleep(monkeypatch: pytest.MonkeyPatch) -> None:
    """Run sleeps 100x faster: the GPS offset samples the position over 5 s."""
    real_sleep = asyncio.sleep

    async def sleep(delay: float) -> None:
        await real_sleep(delay / 100)

    monkeypatch.setattr(asyncio, "sleep", sleep)


@pytest.mark.usefixtures("fast_sleep")
@pytest.mark.parametrize(("drone_id", "ack_to"), [(1, APP_ID), (2, 1)])
def test_ground_truth_sets_offset_and_acks(drone_id: int, ack_to: int) -> None:
    swarm = Swarm(drone_id)
    sent = swarm.receive(
        msg(
            MessageType.SEND_GROUND_TRUTH_COORDS,
            APP_ID,
            {"lat": 11.0, "lon": 22.0},
            to=(drone_id,),
        ),
        until=lambda: len(swarm.networking.sent) == 1,
    )
    assert sent == [
        (
            MessageType.SEND_GROUND_TRUTH_COORDS_ACK,
            (ack_to,),
            {"calculating_drone_id": drone_id},
        )
    ]
    assert list(swarm.vehicle.parameters.values()) == [pytest.approx(1.0), pytest.approx(2.0)]
    assert swarm.interdrone.flight_settings.gps_lat_offset == pytest.approx(1.0)
    assert swarm.interdrone.flight_settings.gps_lon_offset == pytest.approx(2.0)


def test_emergency_land_is_handled_during_ground_truth_averaging() -> None:
    swarm = Swarm(2)
    swarm.receive(
        msg(MessageType.SEND_GROUND_TRUTH_COORDS, APP_ID, {"lat": 11.0, "lon": 22.0}, to=(2,)),
        msg(MessageType.EMERGENCY_LAND, 1),
    )
    swarm.start_emergency_land.assert_called_once_with()
    assert swarm.networking.sent == []  # Still averaging: no ground truth ack yet


@pytest.mark.usefixtures("fast_sleep")
def test_newer_ground_truth_replaces_the_one_in_progress() -> None:
    swarm = Swarm(1)
    sent = swarm.receive(
        msg(MessageType.SEND_GROUND_TRUTH_COORDS, APP_ID, {"lat": 50.0, "lon": 60.0}),
        msg(MessageType.SEND_GROUND_TRUTH_COORDS, APP_ID, {"lat": 11.0, "lon": 22.0}),
        until=lambda: len(swarm.networking.sent) == 1,
    )
    assert [message_id for message_id, _, _ in sent] == [MessageType.SEND_GROUND_TRUTH_COORDS_ACK]
    assert swarm.interdrone.flight_settings.gps_lat_offset == pytest.approx(1.0)
    assert swarm.interdrone.flight_settings.gps_lon_offset == pytest.approx(2.0)


@pytest.mark.usefixtures("fast_sleep")
def test_offset_distribution_waits_for_the_offset_being_calculated() -> None:
    swarm = Swarm(1)
    sent = swarm.receive(
        msg(MessageType.SEND_GROUND_TRUTH_COORDS, APP_ID, {"lat": 11.0, "lon": 22.0}),
        msg(MessageType.COMMAND_OFFSET_DISTRIBUTION, APP_ID),
        until=lambda: len(swarm.networking.sent) == 2,
    )
    assert [message_id for message_id, _, _ in sent] == [
        MessageType.SEND_GROUND_TRUTH_COORDS_ACK,
        MessageType.SEND_GPS_OFFSET,
    ]
    assert sent[1][2] == {"lat_offset": pytest.approx(1.0), "lon_offset": pytest.approx(2.0)}


@pytest.mark.usefixtures("fast_sleep")
def test_failed_offset_calculation_is_not_distributed() -> None:
    swarm = Swarm(1)
    swarm.vehicle.location.global_relative_frame.lat = None  # No GPS fix
    sent = swarm.receive(
        msg(MessageType.SEND_GROUND_TRUTH_COORDS, APP_ID, {"lat": 11.0, "lon": 22.0}),
        msg(MessageType.COMMAND_OFFSET_DISTRIBUTION, APP_ID),
        until=lambda: len(swarm.networking.sent) == 1,
    )
    assert sent == [
        (
            MessageType.COMMAND_OFFSET_DISTRIBUTION_ACK,
            (APP_ID,),
            {
                "num_drones": 3,
                "drone_ack_list": [{"drone_id": i, "acked": False} for i in (2, 3, 4)],
            },
        )
    ]


@pytest.mark.usefixtures("fast_sleep")
def test_newer_ground_truth_waits_for_the_older_param_write() -> None:
    swarm = Swarm(1)
    writes: list[tuple[str, float]] = []

    class SlowParameters(dict[str, float]):
        @override
        def __setitem__(self, name: str, value: float) -> None:
            if not writes:
                # The first write has started: replace the calculation it belongs to.
                swarm.networking.inbox.append(
                    msg(MessageType.SEND_GROUND_TRUTH_COORDS, APP_ID, {"lat": 11.0, "lon": 22.0})
                )
            writes.append((name, round(value, 6)))
            time.sleep(0.3)  # Longer than the newer calculation's (sped up) sampling

    swarm.vehicle.parameters = SlowParameters()
    swarm.receive(
        msg(MessageType.SEND_GROUND_TRUTH_COORDS, APP_ID, {"lat": 50.0, "lon": 60.0}),
        until=lambda: len(swarm.networking.sent) == 1,
    )
    assert writes == [
        ("GPS1_LAT_OFS", 40.0),
        ("GPS_LNG_OFS", 40.0),
        ("GPS1_LAT_OFS", 1.0),
        ("GPS_LNG_OFS", 2.0),
    ]


def test_send_gives_up_when_the_networking_thread_is_stalled(
    monkeypatch: pytest.MonkeyPatch, caplog: pytest.LogCaptureFixture
) -> None:
    monkeypatch.setattr(interdrone_module, "SEND_TIMEOUT_S", 0.05)
    swarm = Swarm(1)
    message = msg(MessageType.PING, 1, to=(2,))
    assert swarm.interdrone.send(message) is True

    # A loop nothing is running stands in for a stalled networking thread.
    stalled_loop = asyncio.new_event_loop()
    swarm.interdrone.networking = NetworkingInterface(
        stalled_loop, asyncio.Queue(), asyncio.Queue()
    )
    assert swarm.interdrone.send(message) is False
    assert "Networking thread is stalled: PING" in caplog.text

    stalled_loop.run_until_complete(asyncio.sleep(0))  # Finish the late send before closing
    stalled_loop.close()


@pytest.mark.parametrize(("drone_id", "report_to"), [(1, APP_ID), (2, 1)])
def test_offset_distribution_collects_acks(drone_id: int, report_to: int) -> None:
    swarm = Swarm(drone_id)
    swarm.interdrone.flight_settings.gps_lat_offset = 0.25
    swarm.interdrone.flight_settings.gps_lon_offset = 0.75
    peers = tuple(i for i in (1, 2, 3, 4) if i != drone_id)

    def reply(message: Message) -> list[Message]:
        if message.id != MessageType.SEND_GPS_OFFSET:
            return []
        return [msg(MessageType.SEND_GPS_OFFSET_ACK, i) for i in message.drones_to_send_data]

    swarm.networking.reply = reply
    sent = swarm.receive(
        msg(MessageType.COMMAND_OFFSET_DISTRIBUTION, APP_ID, to=(drone_id,)),
        until=lambda: len(swarm.networking.sent) == 2,
    )
    assert sent == [
        (MessageType.SEND_GPS_OFFSET, peers, {"lat_offset": 0.25, "lon_offset": 0.75}),
        (
            MessageType.COMMAND_OFFSET_DISTRIBUTION_ACK,
            (report_to,),
            {"num_drones": 3, "drone_ack_list": [{"drone_id": i, "acked": True} for i in peers]},
        ),
    ]


def test_gps_offset_is_stored_and_acked() -> None:
    swarm = Swarm(2)
    sent = swarm.receive(
        msg(MessageType.SEND_GPS_OFFSET, 3, {"lat_offset": 0.25, "lon_offset": 0.75})
    )
    assert sent == [(MessageType.SEND_GPS_OFFSET_ACK, (3,), {})]
    assert swarm.interdrone.flight_settings.gps_lat_offset == 0.25
    assert swarm.interdrone.flight_settings.gps_lon_offset == 0.75


# --- Status and map requests ---


def test_swarm_status_is_gathered_and_sent_to_the_app() -> None:
    swarm = Swarm(1)
    swarm.interdrone.cmd_msg = CMD_MSG.ARM

    def reply(message: Message) -> list[Message]:
        # Drone 4 never answers, so this waits out the 2 s response timeout.
        if message.id != MessageType.REQUEST_DRONE_STATUS:
            return []
        data = {"drone_cmd_msg": CMD_MSG.TAKEOFF.value}
        return [msg(MessageType.SEND_DRONE_STATUS, i, data) for i in (2, 3)]

    swarm.networking.reply = reply
    sent = swarm.receive(
        msg(MessageType.REQUEST_SWARM_STATUS, APP_ID),
        until=lambda: len(swarm.networking.sent) == 2,
    )
    status = [
        {"drone_id": i, "drone_available": available, "drone_cmd_msg": cmd_msg.value}
        for i, available, cmd_msg in (
            (1, True, CMD_MSG.ARM),
            (2, True, CMD_MSG.TAKEOFF),
            (3, True, CMD_MSG.TAKEOFF),
            (4, False, CMD_MSG.NONE),
        )
    ]
    assert sent == [
        (MessageType.REQUEST_DRONE_STATUS, (2, 3, 4), {}),
        (MessageType.SEND_SWARM_STATUS, (APP_ID,), {"num_drones": 4, "drone_status": status}),
    ]


def test_swarm_status_request_is_ignored_by_followers() -> None:
    assert Swarm(2).receive(msg(MessageType.REQUEST_SWARM_STATUS, APP_ID)) == []


def test_drone_status_request_is_answered() -> None:
    swarm = Swarm(2)
    swarm.interdrone.cmd_msg = CMD_MSG.MISSION
    assert swarm.receive(msg(MessageType.REQUEST_DRONE_STATUS, 1)) == [
        (MessageType.SEND_DRONE_STATUS, (1,), {"drone_cmd_msg": CMD_MSG.MISSION.value})
    ]


def test_map_data_request_is_answered_by_drone_1_only() -> None:
    message = msg(MessageType.REQUEST_MAP_DATA, APP_ID)
    assert Swarm(1).receive(message) == [
        (MessageType.SEND_PATHS_TO_APP, (APP_ID,), {"map_data_ready": False, "path": ""})
    ]
    assert Swarm(2).receive(message) == []


# --- The loop itself ---


@pytest.mark.parametrize(
    "message",
    [
        msg(MessageType.HEARTBEAT, 2, {"payload": ""}),
        msg(MessageType.PING_ACK, 2),
        msg(MessageType.PING_NACK, 2),
        msg(MessageType.SEND_APP_COORDS_ACK, 2),
        msg(MessageType.REQUEST_DRONE_LOCATIONS, APP_ID),
    ],
    ids=lambda m: m.id.name,
)
def test_message_with_no_action_does_not_stop_the_loop(message: Message) -> None:
    swarm = Swarm(1)
    swarm.receive(message, msg(MessageType.LAND, APP_ID))
    swarm.start_land.assert_called_once_with()


def test_loop_survives_a_handler_that_raises(caplog: pytest.LogCaptureFixture) -> None:
    swarm = Swarm(2)
    swarm.interdrone.drone._vehicle = None  # DISARM needs the vehicle, so it raises
    swarm.receive(msg(MessageType.DISARM, 1), msg(MessageType.LAND, 1))
    swarm.start_land.assert_called_once_with()
    assert "Failed to handle DISARM from drone 1" in caplog.text


@pytest.mark.parametrize("command", [MessageType.LAND, MessageType.EMERGENCY_LAND])
def test_drone_1_lands_even_if_the_relay_fails(command: MessageType) -> None:
    swarm = Swarm(1)
    swarm.networking.reply = MagicMock(side_effect=RuntimeError("networking is down"))
    swarm.receive(msg(command, APP_ID))
    start = swarm.start_land if command == MessageType.LAND else swarm.start_emergency_land
    start.assert_called_once_with()


def test_message_without_a_handler_is_logged(caplog: pytest.LogCaptureFixture) -> None:
    Swarm(1).receive(msg(MessageType.REQUEST_DRONE_LOCATIONS, APP_ID))
    assert "No handler for REQUEST_DRONE_LOCATIONS from drone 0" in caplog.text


@pytest.mark.parametrize(
    "reply",
    [
        msg(MessageType.PING_ACK, 2),
        msg(MessageType.PING_NACK, 2),
        msg(MessageType.SEND_GPS_OFFSET_ACK, 2),
        msg(MessageType.SEND_DRONE_STATUS, 2, {"drone_cmd_msg": 0}),
    ],
    ids=lambda m: m.id.name,
)
def test_reply_nothing_waits_for_is_not_logged(
    reply: Message, caplog: pytest.LogCaptureFixture
) -> None:
    Swarm(1).receive(reply)
    assert caplog.text == ""


def test_failed_offset_distribution_is_logged(caplog: pytest.LogCaptureFixture) -> None:
    swarm = Swarm(1)
    swarm.networking.reply = MagicMock(side_effect=RuntimeError("networking is down"))
    swarm.receive(
        msg(MessageType.COMMAND_OFFSET_DISTRIBUTION, APP_ID),
        until=lambda: "Background task" in caplog.text,
    )


def test_ping_drones_gets_its_acks_from_the_loop() -> None:
    swarm = Swarm(1, pinged=False)
    swarm.networking.reply = lambda message: (
        [msg(MessageType.PING_ACK, i) for i in (2, 3, 4)] if message.id == MessageType.PING else []
    )

    async def ping() -> bool:
        loop_task = asyncio.ensure_future(swarm.interdrone.start_interdrone())
        result = await swarm.interdrone.ping_drones()
        loop_task.cancel()
        return result

    assert asyncio.run(ping())
    assert all(state.ping_response for state in swarm.interdrone.drone_states)


def test_a_burst_of_messages_does_not_starve_other_tasks() -> None:
    swarm = Swarm(1)
    limit = swarm.interdrone.max_messages_per_tick
    report = msg(MessageType.POSITION_REPORT, 2, {"lat": 1.0, "lon": 2.0, "alt": 3.0})
    swarm.networking.inbox.extend([report] * (limit * 2))

    async def left_when_another_task_first_runs() -> int:
        loop_task = asyncio.ensure_future(swarm.interdrone.start_interdrone())
        await asyncio.sleep(0)
        left = len(swarm.networking.inbox)
        loop_task.cancel()
        return left

    assert asyncio.run(left_when_another_task_first_runs()) == limit


# --- Requests that wait for replies ---


async def request_status(
    swarm: Swarm, to: tuple[int, ...] = (2, 3), timeout: float = 0.3
) -> dict[int, Any]:
    """Send REQUEST_DRONE_STATUS and return the drone_cmd_msg each drone replied with."""
    replies = await swarm.interdrone._request(
        msg(MessageType.REQUEST_DRONE_STATUS, 1, to=to), {MessageType.SEND_DRONE_STATUS}, timeout
    )
    return {drone_id: reply.data["drone_cmd_msg"] for drone_id, reply in replies.items()}


def status(sender: int, cmd_msg: int) -> Message:
    return msg(MessageType.SEND_DRONE_STATUS, sender, {"drone_cmd_msg": cmd_msg})


def run_with_loop[T](swarm: Swarm, coroutine: Coroutine[Any, Any, T]) -> T:
    """Run coroutine while the receive loop is running."""

    async def run() -> T:
        loop_task = asyncio.ensure_future(swarm.interdrone.start_interdrone())
        try:
            async with asyncio.timeout(WAIT_TIMEOUT_S):
                return await coroutine
        finally:
            loop_task.cancel()

    return asyncio.run(run())


def test_request_returns_as_soon_as_every_drone_replies() -> None:
    swarm = Swarm(1)
    swarm.networking.reply = lambda _: [status(2, 1), status(3, 2)]
    # Longer than run_with_loop allows, so waiting out the timeout would fail.
    result = run_with_loop(swarm, request_status(swarm, timeout=WAIT_TIMEOUT_S * 2))
    assert result == {2: 1, 3: 2}
    assert swarm.interdrone._reply_waiters == []


def test_request_times_out_with_the_replies_it_got() -> None:
    swarm = Swarm(1)
    # Neither a drone that wasn't asked nor another message type counts as drone 3's reply.
    swarm.networking.reply = lambda _: [status(2, 1), status(4, 1), msg(MessageType.PING_ACK, 3)]
    assert run_with_loop(swarm, request_status(swarm)) == {2: 1}
    assert swarm.interdrone._reply_waiters == []


def test_request_ignores_replies_from_before_it_was_sent() -> None:
    swarm = Swarm(1)
    swarm.receive(status(2, 1), status(3, 1))
    assert run_with_loop(swarm, request_status(swarm)) == {}


def test_two_requests_at_once_both_get_the_replies() -> None:
    swarm = Swarm(1)

    def reply(_: Message) -> list[Message]:
        # Answer only once both requests are waiting.
        return [status(2, 1), status(3, 2)] if len(swarm.networking.sent) == 2 else []

    swarm.networking.reply = reply

    async def both() -> tuple[dict[int, Any], dict[int, Any]]:
        first, second = await asyncio.gather(request_status(swarm), request_status(swarm))
        return first, second

    assert run_with_loop(swarm, both()) == ({2: 1, 3: 2}, {2: 1, 3: 2})


def test_cancelled_request_stops_waiting() -> None:
    swarm = Swarm(1)

    async def cancel() -> None:
        task = asyncio.ensure_future(request_status(swarm))
        await asyncio.sleep(0.01)
        assert len(swarm.interdrone._reply_waiters) == 1
        task.cancel()
        with pytest.raises(asyncio.CancelledError):
            await task

    run_with_loop(swarm, cancel())
    assert swarm.interdrone._reply_waiters == []


def test_request_to_no_drones_returns_without_sending() -> None:
    swarm = Swarm(1)
    assert run_with_loop(swarm, request_status(swarm, to=())) == {}
    assert swarm.networking.sent == []


@pytest.mark.parametrize("drone_3_reply", [[msg(MessageType.PING_NACK, 3)], []])
def test_ping_fails_if_a_drone_nacks_or_stays_silent(drone_3_reply: list[Message]) -> None:
    swarm = Swarm(1)
    swarm.networking.reply = lambda _: [
        msg(MessageType.PING_ACK, 2),
        msg(MessageType.PING_ACK, 4),
        *drone_3_reply,
    ]
    assert run_with_loop(swarm, swarm.interdrone.ping_drones(timeout_sec=0.3)) is False
    assert [swarm.peer(i).ping_response for i in (2, 3, 4)] == [True, False, True]
