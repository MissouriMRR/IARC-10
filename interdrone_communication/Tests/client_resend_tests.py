"""
Checks that Client resends undelivered messages, against real local sockets.

    uv run -m unittest interdrone_communication.Tests.client_resend_tests
"""

# Attributes are set in asyncSetUp, unittest's equivalent of __init__.
# pyright: reportUninitializedInstanceVariable=false

import asyncio
import json
import socket
import unittest
from asyncio import StreamReader, StreamWriter
from types import SimpleNamespace
from typing import override
from unittest.mock import patch

from interdrone_communication import client as client_module
from interdrone_communication.client import Client
from interdrone_communication.message_types import Message, MessageType


def _free_port() -> int:
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


class TestResend(unittest.IsolatedAsyncioTestCase):
    @override
    async def asyncSetUp(self) -> None:
        for name, value in (("RESEND_BACKOFF_S", 0.01), ("RESEND_BACKOFF_MAX_S", 0.05)):
            patcher = patch.object(client_module, name, value)
            patcher.start()
            self.addCleanup(patcher.stop)

        # Refuse instantly: Windows takes 2 s to refuse a connection to a closed local port.
        self.up: set[int] = set()
        self.attempts: list[int] = []
        self.connect_delay: float = 0.0
        real_open = asyncio.open_connection

        async def open_connection(ip: str, port: int) -> tuple[StreamReader, StreamWriter]:
            self.attempts.append(port)
            await asyncio.sleep(self.connect_delay)
            if port not in self.up:
                raise ConnectionRefusedError
            return await real_open(ip, port)

        patcher = patch.object(asyncio, "open_connection", open_connection)
        patcher.start()
        self.addCleanup(patcher.stop)

        self.ports: dict[int, int] = {drone_id: _free_port() for drone_id in (2, 3, 4)}
        self.received: dict[int, list[MessageType]] = {2: [], 3: [], 4: []}
        self.connections: list[StreamWriter] = []
        self.queue: asyncio.Queue[Message] = asyncio.Queue()
        settings = SimpleNamespace(
            current_drone_ID=1,
            other_drone_info=[
                {"id": i, "IP": "127.0.0.1", "port": p} for i, p in self.ports.items()
            ],
        )
        self.client: Client = Client(settings, self.queue)  # pyright: ignore[reportArgumentType]
        self.loop_task: asyncio.Task[None] = asyncio.create_task(self.client.start_client_async())

    @override
    async def asyncTearDown(self) -> None:
        self.loop_task.cancel()
        await self.client.close_all_connections()

    async def bring_up(self, drone_id: int) -> None:
        async def serve(reader: StreamReader, writer: StreamWriter) -> None:
            self.connections.append(writer)
            while line := await reader.readline():
                self.received[drone_id].append(MessageType(json.loads(line)["id"]))
            writer.close()

        server = await asyncio.start_server(serve, "127.0.0.1", self.ports[drone_id])
        self.addCleanup(server.close)
        self.up.add(self.ports[drone_id])

    async def send(self, message_id: MessageType, to: tuple[int, ...] = (2, 3, 4)) -> None:
        self.queue.put_nowait(Message.create(message_id, to, 1, {}))
        await asyncio.sleep(0.03)

    async def wait_for_received(self, drone_id: int, count: int) -> None:
        async with asyncio.timeout(5):
            while len(self.received[drone_id]) < count:
                await asyncio.sleep(0.01)

    async def test_delivered_once_when_drone_comes_back(self):
        await self.bring_up(2)
        await self.send(MessageType.EMERGENCY_LAND)
        await self.bring_up(3)
        await asyncio.sleep(0.3)
        self.assertEqual(self.received[2], [MessageType.EMERGENCY_LAND])
        self.assertEqual(self.received[3], [MessageType.EMERGENCY_LAND])

    async def test_message_after_drone_closes_connection_is_not_lost(self):
        await self.bring_up(2)
        await self.send(MessageType.ARM, (2,))
        await self.wait_for_received(2, 1)
        # The drone's program exits, which closes its end of the open connection
        self.up.clear()
        for connection in self.connections:
            connection.close()
        await asyncio.sleep(0.03)
        await self.send(MessageType.EMERGENCY_LAND, (2,))
        self.up.add(self.ports[2])
        await asyncio.sleep(0.3)
        self.assertEqual(self.received[2], [MessageType.ARM, MessageType.EMERGENCY_LAND])

    async def test_retries_do_not_multiply(self):
        await self.send(MessageType.EMERGENCY_LAND)
        await asyncio.sleep(0.5)
        for port in self.ports.values():
            self.assertGreater(self.attempts.count(port), 3)
            self.assertLess(self.attempts.count(port), 20)

    async def test_only_landing_commands_never_give_up(self):
        with patch.object(client_module, "MAX_RESEND_ATTEMPTS", 2):
            await self.send(MessageType.START_MISSION, (2,))
            await self.send(MessageType.LAND, (3,))
            await asyncio.sleep(0.4)
        self.assertEqual(self.attempts.count(self.ports[2]), 3)
        self.assertGreater(self.attempts.count(self.ports[3]), 4)

    async def test_newer_command_cancels_older_ones(self):
        cases = (
            ((MessageType.ARM, MessageType.DISARM), [MessageType.DISARM]),
            ((MessageType.DISARM, MessageType.ARM), [MessageType.ARM]),
            (
                (MessageType.ARM, MessageType.START_MISSION, MessageType.EMERGENCY_LAND),
                [MessageType.EMERGENCY_LAND],
            ),
        )
        for drone_id, (sent, expected) in zip((2, 3, 4), cases):
            with self.subTest(sent=sent):
                for message_id in sent:
                    await self.send(message_id, (drone_id,))
                await self.bring_up(drone_id)
                await asyncio.sleep(0.3)
                self.assertEqual(self.received[drone_id], expected)

    async def test_newer_command_cancels_first_send_still_connecting(self):
        await self.bring_up(2)
        self.connect_delay = 0.1
        await self.send(MessageType.ARM, (2,))
        await self.send(MessageType.DISARM, (2,))
        await asyncio.sleep(0.3)
        self.assertEqual(self.received[2], [MessageType.DISARM])
        self.assertEqual(self.attempts.count(self.ports[2]), 1)

    async def test_dead_peer_gets_one_resend_task(self):
        for _ in range(20):
            self.queue.put_nowait(Message.create(MessageType.ARM_ACK, (2,), 1, {}))
        async with asyncio.timeout(5):
            while self.attempts.count(self.ports[2]) < 5:
                await asyncio.sleep(0.01)
        self.assertEqual(len(self.client._resend_tasks), 1)  # pyright: ignore[reportPrivateUsage]
        await self.bring_up(2)
        await self.wait_for_received(2, 20)
        await asyncio.sleep(0.1)
        self.assertEqual(self.received[2], [MessageType.ARM_ACK] * 20)
        self.assertEqual(len(self.connections), 1)
        self.assertFalse(self.client._resend_tasks)  # pyright: ignore[reportPrivateUsage]

    async def test_dropping_a_failed_connection_keeps_its_replacement(self):
        await self.bring_up(2)
        await self.send(MessageType.ARM, (2,))
        await self.wait_for_received(2, 1)
        key = ("127.0.0.1", self.ports[2])
        old = self.client.connection_pool.pop(key)
        await self.send(MessageType.ARM, (2,))
        await self.wait_for_received(2, 2)
        new = self.client.connection_pool[key]
        await self.client._drop_connection(*key, old)  # pyright: ignore[reportPrivateUsage]
        self.assertTrue(old.writer.is_closing())
        self.assertIs(self.client.connection_pool[key], new)
        self.assertFalse(new.writer.is_closing())

    async def test_connection_closed_by_peer_is_closed_on_reconnect(self):
        await self.bring_up(2)
        await self.send(MessageType.ARM, (2,))
        await self.wait_for_received(2, 1)
        old = self.client.connection_pool[("127.0.0.1", self.ports[2])]
        self.connections[0].close()
        async with asyncio.timeout(5):
            while not old.reader.at_eof():
                await asyncio.sleep(0.01)
        await self.send(MessageType.ARM, (2,))
        await self.wait_for_received(2, 2)
        self.assertTrue(old.writer.is_closing())
        self.assertEqual(self.received[2], [MessageType.ARM, MessageType.ARM])

    async def test_unexpected_send_error_is_logged(self):
        with (
            patch.object(self.client, "send_data_async", side_effect=RuntimeError("boom")),
            self.assertLogs(level="ERROR") as logs,
        ):
            await self.send(MessageType.LAND, (2,))
        self.assertIn("boom", logs.output[0])


if __name__ == "__main__":
    unittest.main()
