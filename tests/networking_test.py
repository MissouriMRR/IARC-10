"""
Interdrone networking test: checks that the drones can reach each other and that
drone 1's commands to the swarm get their acks back.

Run it on every drone in the mission, followers first:

    python networking_test.py -i 2
    python networking_test.py -i 3
    ...
    python networking_test.py -i 1

(from tests/, or as tests/networking_test.py from the repo root). --config defaults
to the repo root's mission_config.json either way.

No flight controller is used. ARM and START_TAKEOFF only set cmd_msg on each
drone; nothing is armed or flown.

Every drone pings the others until all of them answer, and prints the messages it
receives and sends. Drone 1 then runs these steps, each with a timeout:

    ARM              -> ARM_ACK from every peer
    START_TAKEOFF    -> START_TAKEOFF_ACK from every peer (needs ARM to have worked)
    NEW_WAYPOINTS x2 -> NEW_WAYPOINTS_ACK from every peer (checksums matched)
    REACHED_WAYPOINT -> REACHED_WAYPOINT_ACK from every peer

and prints a summary. It exits 0 if every step passed, 1 otherwise. The other
drones keep running until Ctrl+C, so restart them before running drone 1 again.
"""

import argparse
import asyncio
import os
import sys
import time

# Run as a plain script from anywhere (tests/ or the repo root), so the repo root
# has to be put on the path for the project imports below.
_REPO_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if _REPO_DIR not in sys.path:
    sys.path.insert(0, _REPO_DIR)

from flight.waypoint import Waypoint
from interdrone_communication.message_types import Message, MessageType
from state_machine.drone import Drone
from state_machine.flight_settings import FlightSettings
from state_machine.interdrone import Interdrone

# Too frequent to be worth printing.
QUIET_MESSAGES = {MessageType.PING, MessageType.PING_ACK, MessageType.HEARTBEAT}


def describe(message: Message) -> str:
    """One-line, human-readable form of a message for the live log."""
    text = f"{message.id.name} from {message.sender_id} to {list(message.drones_to_send_data)}"
    return f"{text} {message.data}" if message.data else text


class MessageLog:
    """Prints every message this drone's networking reads or sends, and keeps the reads."""

    def __init__(self, interdrone: Interdrone) -> None:
        self.self_id: int = interdrone.flight_settings.current_drone_ID
        self.received: list[tuple[float, Message]] = []
        networking = interdrone.networking
        original_read = networking.try_get_server_message
        original_send = networking.queue_client_message

        def read(timeout: float = 0.0) -> Message | None:
            message = original_read(timeout=timeout)
            if message is not None:
                self.received.append((time.time(), message))
                self._print(message, "RECV")
            return message

        def send(message: Message, timeout: float | None = None) -> None:
            self._print(message, "SEND")
            original_send(message, timeout)

        networking.try_get_server_message = read
        networking.queue_client_message = send

    def _print(self, message: Message, direction: str) -> None:
        if message.id not in QUIET_MESSAGES:
            print(f"[drone {self.self_id}] {direction} {describe(message)}")

    def senders_since(self, start: float, message_id: MessageType) -> set[int]:
        """Drones that sent this drone message_id since start."""
        return {m.sender_id for t, m in self.received if t >= start and m.id == message_id}


async def wait_for_acks(
    log: MessageLog, peers: list[int], start: float, ack_id: MessageType, timeout: float
) -> dict[int, bool]:
    """Wait until every peer has sent ack_id since start, or timeout. Returns peer -> acked."""
    deadline = time.time() + timeout
    while time.time() < deadline and not set(peers) <= log.senders_since(start, ack_id):
        await asyncio.sleep(0.1)
    acked = log.senders_since(start, ack_id)
    return {peer: peer in acked for peer in peers}


async def run_steps(
    interdrone: Interdrone, drone: Drone, log: MessageLog, timeout: float
) -> list[tuple[str, dict[int, bool]]]:
    """Drone 1's command sequence. Each result is peer -> acked."""
    self_id = interdrone.flight_settings.current_drone_ID
    peers = list(interdrone.flight_settings.other_drones_in_mission)
    results: list[tuple[str, dict[int, bool]]] = []

    async def step(name: str, ack_id: MessageType, send) -> None:
        print(f"\n[drone 1] --- {name} ---")
        start = time.time()
        await send()
        result = await wait_for_acks(log, peers, start, ack_id, timeout)
        results.append((name, result))
        print(
            f"[drone 1] {name}: "
            + ", ".join(
                f"drone {p}: {'OK' if ok else 'NO ' + ack_id.name}" for p, ok in result.items()
            )
        )

    await step("ARM", MessageType.ARM_ACK, lambda: interdrone.send_ARM(tuple(peers)))
    await step(
        "START_TAKEOFF",
        MessageType.START_TAKEOFF_ACK,
        lambda: interdrone.send_takeoff(tuple(peers)),
    )

    # The checksum sent covers all of drone 1's waypoints, so add each batch to
    # drone.waypoints before sending it. Peers ack only if their copy matches.
    batches = [
        [Waypoint(drone_id=self_id, lat=1.0, long=1.0, waypoint_id=i) for i in (1, 2, 3)],
        [Waypoint(drone_id=self_id, lat=1.0, long=1.0, waypoint_id=i) for i in (4, 5, 6)],
    ]
    for n, batch in enumerate(batches, 1):
        drone.waypoints += batch

        async def send_batch(batch=batch) -> None:
            await interdrone.send_new_waypoints(tuple(peers), batch)

        await step(f"NEW_WAYPOINTS batch {n}", MessageType.NEW_WAYPOINTS_ACK, send_batch)

    await step(
        "REACHED_WAYPOINT",
        MessageType.REACHED_WAYPOINT_ACK,
        lambda: interdrone.reached_waypoint(tuple(peers), batches[0][0]),
    )
    return results


def print_summary(results: list[tuple[str, dict[int, bool]]]) -> bool:
    """Print drone 1's results. Returns True if every step passed."""
    print("\n===== NETWORKING SUMMARY =====")
    all_passed = True
    for name, result in results:
        passed = all(result.values())
        all_passed &= passed
        failed = [p for p, ok in result.items() if not ok]
        print(
            f"{'PASS' if passed else 'FAIL'}  {name}"
            + (f" (no ack from {failed})" if failed else "")
        )
    print("==============================\n")
    return all_passed


async def main() -> int:
    parser = FlightSettings.add_flight_arguments(argparse.ArgumentParser())
    # The stock default is relative to the working directory; pin it to the repo root.
    parser.set_defaults(config=os.path.join(_REPO_DIR, "mission_config.json"))
    parser.add_argument(
        "--ping-timeout",
        type=float,
        default=60.0,
        help="Seconds to keep pinging before giving up (default 60)",
    )
    parser.add_argument(
        "--ack-timeout",
        type=float,
        default=5.0,
        help="Drone 1 only: seconds to wait for acks after each command (default 5)",
    )
    args = parser.parse_args()
    flight_settings = FlightSettings.from_mission_config(args=args)
    self_id = flight_settings.current_drone_ID

    drone = Drone()
    interdrone = Interdrone(flight_settings=flight_settings, drone=drone)
    log = MessageLog(interdrone)
    interdrone_task = asyncio.create_task(interdrone.start_interdrone())

    try:
        print(f"Drone {self_id}: pinging {flight_settings.other_drones_in_mission}")
        deadline = time.time() + args.ping_timeout
        while not await interdrone.ping_drones():
            if time.time() >= deadline:
                missing = [s.drone_id for s in interdrone.drone_states if not s.ping_response]
                print(
                    f"Drone {self_id}: FAIL, no ping answer from {missing} after {args.ping_timeout:.0f}s"
                )
                return 1
            await asyncio.sleep(0.1)
        print(f"Drone {self_id}: all drones answered ping")

        if self_id != 1:
            print("Waiting for drone 1's commands. Ctrl+C to stop.")
            while True:
                await asyncio.sleep(1)

        results = await run_steps(interdrone, drone, log, args.ack_timeout)
        return 0 if print_summary(results) else 1
    finally:
        interdrone_task.cancel()


if __name__ == "__main__":
    try:
        sys.exit(asyncio.run(main()))
    except KeyboardInterrupt:
        pass
