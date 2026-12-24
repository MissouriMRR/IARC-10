"""
Checks which received messages the server passes on and which it drops as invalid.

    uv run pytest tests/server_validation_test.py
"""

# pyright: reportExplicitAny=false

import asyncio
import json
from typing import Any
from unittest.mock import AsyncMock, MagicMock

import pytest

from interdrone_communication.message_types import Message, MessageType
from interdrone_communication.server import Server
from state_machine.flight_settings import FlightSettings

# Message warns when it empties invalid data, which is what these tests trigger.
pytestmark = pytest.mark.filterwarnings("ignore::UserWarning")


def receive(*messages: tuple[int, dict[str, Any]]) -> list[Message]:
    """Send (id, data) messages over one connection. Returns what the server passed on."""

    async def run() -> list[Message]:
        passed_on: asyncio.Queue[Message] = asyncio.Queue()
        server = Server(FlightSettings(), passed_on, asyncio.Queue())
        reader = asyncio.StreamReader()
        for message_id, data in messages:
            message = {"id": message_id, "drones_to_send_data": [1], "sender_id": 2, "data": data}
            reader.feed_data((json.dumps(message) + "\n").encode())
        reader.feed_eof()
        await server.handle_client(reader, MagicMock(wait_closed=AsyncMock()))
        return [passed_on.get_nowait() for _ in range(passed_on.qsize())]

    return asyncio.run(run())


POSITION = (MessageType.POSITION_REPORT.value, {"lat": 1.0, "lon": 2.0, "alt": 3.0})


def test_valid_message_is_passed_on() -> None:
    [message] = receive(POSITION)
    assert message.id == MessageType.POSITION_REPORT
    assert message.data == {"lat": 1.0, "lon": 2.0, "alt": 3.0}


@pytest.mark.parametrize(
    ("message_id", "data"),
    [
        (MessageType.POSITION_REPORT.value, {"lat": 1.0, "lon": 2.0}),
        (MessageType.POSITION_REPORT.value, {"lat": "1", "lon": 2.0, "alt": 3.0}),
        (MessageType.APP_CONFIG.value, {}),
        (99999, {}),
    ],
    ids=["missing field", "wrong type", "handled by the server", "unknown id"],
)
def test_invalid_message_is_dropped_and_the_next_still_arrives(
    message_id: int, data: dict[str, Any], caplog: pytest.LogCaptureFixture
) -> None:
    assert [m.id for m in receive((message_id, data), POSITION)] == [MessageType.POSITION_REPORT]
    assert "Dropping invalid" in caplog.text


@pytest.mark.parametrize("command", [MessageType.LAND, MessageType.EMERGENCY_LAND, MessageType.ARM])
def test_command_with_an_unexpected_field_is_still_passed_on(command: MessageType) -> None:
    [message] = receive((command.value, {"extra": 1}))
    assert message.id == command
    assert message.data == {}
