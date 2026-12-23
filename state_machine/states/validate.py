"""Declares the Validate state class."""

from collections.abc import Awaitable, Callable
from typing import TYPE_CHECKING, ClassVar, override

from state_machine.drone import Drone
from state_machine.flight_settings import FlightSettings
from state_machine.states.state import State

if TYPE_CHECKING:
    from state_machine.interdrone import Interdrone


class Validate(State):
    """
    The Validate state of the state machine.

    This state represents the phase in which drone 1 re-checks a part of the path that has
    already been scanned.

    Attributes
    ----------
    run_callable : ClassVar[Callable[["Validate"], Awaitable[State]]]
        The callable object to call when this state is run. This object is
        shared between all instances of this class.
    target : tuple[float, float]
        The (lat, lon) this task sends the drone to.

    Methods
    -------
    run() -> Awaitable[State]:
        Execute the logic associated with this state and return the next state
        to transition to.
    """

    run_callable: ClassVar[Callable[["Validate"], Awaitable[State]]]

    def __init__(
        self,
        drone: Drone,
        flight_settings: FlightSettings,
        interdrone: "Interdrone",
        target: tuple[float, float],
    ) -> None:
        super().__init__(drone, flight_settings, interdrone)
        self.target: tuple[float, float] = target

    @override
    def run(self) -> Awaitable[State]:
        return self.run_callable()
