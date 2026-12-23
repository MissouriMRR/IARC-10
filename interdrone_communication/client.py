# Outside Imports
import asyncio
import itertools
import logging
import time
from asyncio import StreamReader, StreamWriter
from asyncio.queues import Queue
from dataclasses import dataclass

from interdrone_communication.json_message_utilities import JsonMessageUtilities

# Interdrone Imports
from interdrone_communication.message_types import Message, MessageType
from state_machine.flight_settings import FlightSettings

# A message that must not be lost is resent to the peer that missed it when its socket
# write fails, after RESEND_BACKOFF_S, doubling up to RESEND_BACKOFF_MAX_S -- and dropped
# after MAX_RESEND_ATTEMPTS (EMERGENCY_LAND and LAND never give up).
RESEND_BACKOFF_S = 0.1
RESEND_BACKOFF_MAX_S = 2.0
MAX_RESEND_ATTEMPTS = 30

# Sending a command to a peer cancels undelivered resends of these older ones. Receivers act
# on whatever arrives last, so a stale ARM could re-arm a drone after a DISARM, and a stale
# DISARM could cut the motors of a flying one.
SUPERSEDES: dict[MessageType, set[MessageType]] = {
    MessageType.ARM: {MessageType.DISARM},
    MessageType.DISARM: {MessageType.ARM, MessageType.START_MISSION},
    MessageType.LAND: {MessageType.ARM, MessageType.START_MISSION, MessageType.DISARM},
    MessageType.EMERGENCY_LAND: {MessageType.ARM, MessageType.START_MISSION, MessageType.DISARM},
}


# Used by connection_pool to store TCP connections to other servers.
@dataclass
class PersistentConnection:
    reader: StreamReader
    writer: StreamWriter
    lock: asyncio.Lock
    last_used: float


# A message waiting to be resent to one peer
@dataclass
class PendingResend:
    message: Message
    sent: int
    attempts: int = 0


class Client:
    # Client Class constructor. Used to pass in JSON Data
    def __init__(
        self,
        flight_settings: FlightSettings,
        client_in_data: Queue[Message],
        range_test_toggle: bool = False,
    ):
        self.flight_settings: FlightSettings = flight_settings
        self.client_in_data: Queue[Message] = client_in_data

        # Check for drone_id from flag in main.py
        self.drone_id: int = flight_settings.current_drone_ID

        # Instantiate other_drones lists
        self.other_drones_ips: list[str] = []
        self.other_drones_ports: list[int] = []
        self.other_drones_ids: tuple[
            int, ...
        ] = ()  # Needs to be a tuple to align with drones_to_send_data in Message class

        # Variables used
        self.connection_pool: dict[tuple[str, int], PersistentConnection] = {}
        self.connection_idle_timeout_sec: float = 30.0
        self.last_cleanup_time: float = time.monotonic()

        # Cap concurrent per message handlers to avoid unbounded task buildup (buildup kills performance).
        self.max_in_flight_message_tasks: int = 6

        # Connection attempts in progress, shared by every message to the same peer
        self._connecting: dict[tuple[str, int], asyncio.Task[PersistentConnection]] = {}

        # Undelivered messages per peer, oldest first. A peer has an entry only while its one
        # _resend_loop task is running.
        self._pending_resends: dict[tuple[str, int], list[PendingResend]] = {}
        self._resend_tasks: set[asyncio.Task[None]] = set()

        # The order commands were last sent to each peer (see SUPERSEDES)
        self._send_counter: itertools.count[int] = itertools.count()
        self._last_sent: dict[tuple[str, int, MessageType], int] = {}

        # Create a temporary list to update tuple with other_drones_ids
        temp_other_drones_ids: list[int] = list[int](self.other_drones_ids)
        # Loop through other drones to get IPs, Ports, and IDs of drones to connect to
        for drone in flight_settings.other_drone_info:
            self.other_drones_ips.append(str(drone["IP"]))
            self.other_drones_ports.append(int(drone["port"]))
            temp_other_drones_ids.append(drone["id"])
        # Update other_drones_ids tuple with temp_other_drones_ids values
        self.other_drones_ids = tuple[int, ...](temp_other_drones_ids)
        self.range_test_enabled: bool = range_test_toggle

    # Start client code and call the client_loop()
    async def start_client_async(self):
        await self.client_loop()

    # Check for new messages to send and create tasks to send them
    async def client_loop(self) -> None:
        # Keep track of background client_message_tasks
        client_message_tasks: set[asyncio.Task[None]] = set()
        while True:
            try:
                handled_message = await self._client_loop_iteration(client_message_tasks)
            except asyncio.CancelledError:
                raise
            except Exception as e:
                # The client loop is the only thing sending data off this drone. If it ever
                # raises, every outbound message stops forever and the drone silently looks
                # dead to the rest of the swarm, so no failure here may end the loop.
                print(f"Client loop error (continuing): {type(e).__name__}: {e}")
                handled_message = False

            # If no message was handled, pause briefly to avoid busy-waiting.
            if not handled_message:
                await asyncio.sleep(0.001)

    # A single pass of the client loop. Returns whether any message was dispatched.
    async def _client_loop_iteration(self, client_message_tasks: set[asyncio.Task[None]]) -> bool:
        handled_message = False
        # Check for new message from client_in_data
        while not self.client_in_data.empty():
            handled_message = True
            # Get new message from client_in_data
            message: Message = await self.client_in_data.get()

            # If too many messages tasks are currently running, wait for one to finish before adding next one
            while len(client_message_tasks) >= self.max_in_flight_message_tasks:
                done, _ = await asyncio.wait(
                    client_message_tasks,
                    return_when=asyncio.FIRST_COMPLETED,
                )
                # Consume task exceptions so they do not get logged as un-retrieved.
                for finished_task in done:
                    try:
                        finished_task.result()
                    except Exception:  # noqa: S110
                        pass
            # Create a background task to handle this message (allows for asynchronous messaging)
            client_message_task = asyncio.create_task(self.handle_message(message))
            client_message_tasks.add(client_message_task)
            client_message_task.add_done_callback(
                client_message_tasks.discard
            )  # Clean up completed tasks

        # Remove any idle TCP connections
        await self._cleanup_idle_connections()

        return handled_message

    # Create message_tasks to send data to all other drones
    async def handle_message(self, message: Message):
        # Determine which drones to send message to
        drones_to_send_data: tuple[int, ...] = ()  # NOTE COULD BE SPOT OF ERROR

        # If drones_to_send_data list has id values, only send message to those drones
        send_to_app: bool = False
        send_to_self: bool = False
        if message.drones_to_send_data != ():
            # If you to send data to the app, use ID 0
            if message.drones_to_send_data == (0,):
                send_to_app = True
            elif message.drones_to_send_data == (self.drone_id,):
                send_to_self = True
            else:
                drones_to_send_data = message.drones_to_send_data
        # Else drones_to_send_data list is empty, attempt to send data to all other drones
        else:
            drones_to_send_data = self.other_drones_ids

        # Message Preprocessing
        # Update time value for Network Speed Test message
        if message.id == MessageType.SPEED_TEST_REQUEST:
            message.data["initial_upload_time"] = time.perf_counter()

        # Create message_tasks list to store tasks for all drone connections
        message_tasks: list[asyncio.Task[None]] = []

        # Loop through other_drones_ids and create to task to send message data to them if they're in drones_to_send_data to list
        if send_to_app:
            message_task = asyncio.create_task(
                self.send_data_async(
                    server_ip=self.flight_settings.app_IP,
                    server_port=self.flight_settings.app_port,
                    message=message,
                )
            )
            message_tasks.append(message_task)
        # Allow for messages to be sent to self in some special cases
        elif send_to_self:
            message_task = asyncio.create_task(
                self.send_data_async(
                    server_ip=str(self.flight_settings.get_drone_by_id(self.drone_id)["IP"]),
                    server_port=int(self.flight_settings.get_drone_by_id(self.drone_id)["port"]),
                    message=message,
                )
            )
            message_tasks.append(message_task)
        else:
            for i in range(len(self.other_drones_ids)):
                if self.other_drones_ids[i] in drones_to_send_data:
                    message_task = asyncio.create_task(
                        self.send_data_async(
                            server_ip=self.other_drones_ips[i],
                            server_port=self.other_drones_ports[i],
                            message=message,
                        )
                    )
                    message_tasks.append(message_task)

        # Run all message_tasks concurrently
        if message_tasks:
            for result in await asyncio.gather(*message_tasks, return_exceptions=True):
                if isinstance(result, Exception):
                    logging.error("Failed to send %s: %s", message.id.name, result)

    # Writes a message to the passed in server's socket. Returns False without writing if a
    # newer command has replaced it.
    async def _write_message(
        self, server_ip: str, server_port: int, message: Message, sent: int
    ) -> bool:
        client_message_dump: str = JsonMessageUtilities.message_to_json(message=message)
        # Get the connection passed in ip and port
        conn = await self._get_or_create_connection(server_ip, server_port)

        try:
            async with conn.lock:  # conn.lock is used to reserve the socket so two threads/tasks don't send data at the same time
                # Connecting can take a second, so only check for a newer command now
                if self._superseded(server_ip, server_port, message.id, sent):
                    logging.info(
                        "Dropping undelivered %s to %s:%s: replaced by a newer command",
                        message.id.name,
                        server_ip,
                        server_port,
                    )
                    return False
                conn.writer.write((client_message_dump + "\n").encode())
                await conn.writer.drain()
        except Exception:
            await self._drop_connection(server_ip, server_port, conn)
            raise
        return True

    # Whether a command that replaces this one has been sent to the same peer since
    def _superseded(
        self, server_ip: str, server_port: int, message_id: MessageType, sent: int
    ) -> bool:
        return any(
            message_id in older and self._last_sent.get((server_ip, server_port, newer), -1) > sent
            for newer, older in SUPERSEDES.items()
        )

    # Hands a message to the peer's resend loop, starting the loop if it isn't running
    def _queue_resend(self, server_ip: str, server_port: int, message: Message, sent: int) -> None:
        key = (server_ip, server_port)
        pending = self._pending_resends.get(key)
        if pending is not None:
            pending.append(PendingResend(message, sent))
            return
        self._pending_resends[key] = [PendingResend(message, sent)]
        resend_task = asyncio.create_task(self._resend_loop(server_ip, server_port))
        self._resend_tasks.add(resend_task)
        resend_task.add_done_callback(self._resend_tasks.discard)

    # Keeps trying to deliver one peer's undelivered messages, in order, until none are left
    async def _resend_loop(self, server_ip: str, server_port: int) -> None:
        key = (server_ip, server_port)
        pending = self._pending_resends[key]
        delay = RESEND_BACKOFF_S
        try:
            while pending:
                await asyncio.sleep(delay)
                delay = min(delay * 2, RESEND_BACKOFF_MAX_S)
                for resend in pending:
                    resend.attempts += 1
                try:
                    while pending:
                        resend = pending[0]
                        if await self._write_message(
                            server_ip, server_port, resend.message, resend.sent
                        ):
                            logging.info(
                                "Delivered %s to %s:%s on resend %d",
                                resend.message.id.name,
                                server_ip,
                                server_port,
                                resend.attempts,
                            )
                        pending.pop(0)
                except Exception as e:
                    logging.debug("Resend to %s:%s failed: %r", server_ip, server_port, e)
                    self._drop_expired_resends(server_ip, server_port, pending)
        finally:
            del self._pending_resends[key]

    # Gives up on messages that have used all their resends
    def _drop_expired_resends(
        self, server_ip: str, server_port: int, pending: list[PendingResend]
    ) -> None:
        for resend in list(pending):
            if resend.attempts >= MAX_RESEND_ATTEMPTS and resend.message.id not in (
                MessageType.EMERGENCY_LAND,
                MessageType.LAND,
            ):
                logging.warning(
                    "Giving up on %s to %s:%s after %d resends",
                    resend.message.id.name,
                    server_ip,
                    server_port,
                    resend.attempts,
                )
                pending.remove(resend)

    # Takes Message and sends it to passed in server
    async def send_data_async(self, server_ip: str, server_port: int, message: Message) -> None:
        sent = next(self._send_counter)
        self._last_sent[(server_ip, server_port, message.id)] = sent
        try:
            await self._write_message(server_ip, server_port, message, sent)

        except (  # noqa: UP041
            asyncio.TimeoutError,
            asyncio.IncompleteReadError,
            # OSError covers ConnectionResetError / BrokenPipeError / ConnectionRefusedError
            # plus the platform-specific socket errors that don't map onto them (on Windows a
            # peer that vanishes can surface as a bare OSError with an unmapped winerror).
            # Every one of these means "peer unreachable", so they all need the recovery path
            # below rather than falling through to the generic handler.
            OSError,
        ):
            # Messages that need to be resent if they fail to send
            messages_that_need_resend: set[MessageType] = {
                MessageType.ARM,
                MessageType.ARM_ACK,
                MessageType.ARM_NACK,
                MessageType.DISARM,
                MessageType.START_MISSION,
                MessageType.START_MISSION_ACK,
                MessageType.REACHED_WAYPOINT,
                MessageType.REACHED_WAYPOINT_ACK,
                MessageType.RECONFIRM_WAYPOINTS,
                MessageType.EMERGENCY_LAND,
                MessageType.LAND,
                # Mission data a drone can't safely lose
                MessageType.SHARE_PHOTOS,
                MessageType.CROSS_PAIR_MINE_RELAY,
            }
            match message.id:
                # If ping message failed to send, send a PING_NACK to self server
                case MessageType.PING:
                    await self.client_in_data.put(
                        Message.create(
                            id=MessageType.PING_NACK,
                            drones_to_send_data=(self.drone_id,),
                            sender_id=(
                                server_port - 5000
                            ),  # NACK is coming from drone it failed to contact
                            data={},
                        )
                    )
                case _ if message.id in messages_that_need_resend:
                    self._queue_resend(server_ip, server_port, message, sent)
                case _:
                    # Everything else is dropped here. That is fine for a stream like
                    # POSITION_REPORT, but an app-bound reply is the only thing the app
                    # is waiting on, and dropping it silently is indistinguishable from
                    # the drone never having been asked. Say so.
                    if message.drones_to_send_data == (0,):
                        logging.warning(
                            "Could not deliver %s to the app at %s:%s -- dropping it. "
                            "Check the app's reported IP/port (sent via APP_CONFIG) is "
                            "reachable from this drone.",
                            message.id.name,
                            server_ip,
                            server_port,
                        )
            if self.range_test_enabled:
                print(
                    f"Timeout error sending data from drone #{self.flight_settings.current_drone_ID} to #{server_port - 5000}"
                )

        except Exception as e:
            raise Exception(f"Error connecting to {server_ip}:{server_port}: {e!s}")  # noqa: TRY002

    # Used to get or create a TCP connection to a specific ip and port
    async def _get_or_create_connection(
        self, server_ip: str, server_port: int
    ) -> PersistentConnection:
        key = (server_ip, server_port)
        conn = self.connection_pool.get(key)

        # If connection already exists, return it. at_eof() means the peer closed its end: a
        # write would still succeed, but the message would be lost.
        if conn is not None and not conn.writer.is_closing() and not conn.reader.at_eof():
            conn.last_used = time.monotonic()
            return conn

        # Else, establish a new connection, or wait for the attempt already in progress
        connecting = self._connecting.get(key)
        if connecting is None:
            connecting = asyncio.create_task(self._connect(server_ip, server_port))
            self._connecting[key] = connecting
            connecting.add_done_callback(lambda _: self._connecting.pop(key, None))
        return await asyncio.shield(connecting)

    # Opens a new TCP connection to a specific ip and port, replacing any stale one
    async def _connect(self, server_ip: str, server_port: int) -> PersistentConnection:
        await self._drop_connection(server_ip, server_port)
        reader, writer = await asyncio.wait_for(
            asyncio.open_connection(server_ip, server_port), timeout=1.0
        )
        conn = PersistentConnection(
            reader=reader,
            writer=writer,
            lock=asyncio.Lock(),
            last_used=time.monotonic(),
        )
        self.connection_pool[(server_ip, server_port)] = conn
        return conn  # Return new connections

    # Used to kill a TCP connection to a specific ip and port. Pass conn to kill that connection
    # only, and not a newer one that has replaced it in the pool.
    async def _drop_connection(
        self, server_ip: str, server_port: int, conn: PersistentConnection | None = None
    ) -> None:
        key = (server_ip, server_port)
        pooled = self.connection_pool.get(key)
        if conn is None:
            conn = pooled
        if conn is None:
            return
        if conn is pooled:
            del self.connection_pool[key]
        # Tearing down a socket whose peer already died raises the same error that got us
        # here (on Windows, ConnectionResetError [WinError 64]). This must never propagate:
        # callers rely on _drop_connection to run to completion before they retry/NACK, and
        # _cleanup_idle_connections calls it straight from the client loop.
        try:
            conn.writer.close()
            await asyncio.wait_for(conn.writer.wait_closed(), timeout=1.0)
        except (TimeoutError, OSError):
            pass

    # Drops connections that are closing or have been idle > 30s
    async def _cleanup_idle_connections(self) -> None:
        now = time.monotonic()

        # Only perform cleanup every 5 seconds (saves performance)
        if now - self.last_cleanup_time < 5.0:
            return
        self.last_cleanup_time = now

        keys_to_close: list[tuple[str, int]] = []
        for key, conn in self.connection_pool.items():
            # If connection is closing or is over idle time, flag connection to be closed
            if (
                conn.writer.is_closing()
                or (now - conn.last_used) > self.connection_idle_timeout_sec
            ):
                keys_to_close.append(key)

        # Close all connections flagged above
        for server_ip, server_port in keys_to_close:
            await self._drop_connection(server_ip, server_port)

    # Called when program ends to close all connections
    # TODO INTEGRATE THIS WHEN WE CREATE A SHUTDOWN STATE!!!
    async def close_all_connections(self) -> None:
        keys = list(self.connection_pool.keys())
        for server_ip, server_port in keys:
            await self._drop_connection(server_ip, server_port)

    # Helper method to run the async client
    def run(self):
        asyncio.run(self.start_client_async())
