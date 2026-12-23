"""Declares the Center state class."""

from collections.abc import Awaitable, Callable
from typing import ClassVar, override

from state_machine.states.state import State


class Center(State):
    """
    The Center state of the state machine.

    This state represents the phase in which the drone centers itself over a mine whose
    position is known, to correct its GPS readings.

    Attributes
    ----------
    run_callable : ClassVar[Callable[["Center"], Awaitable[State]]]
        The callable object to call when this state is run. This object is
        shared between all instances of this class.

    Methods
    -------
    run() -> Awaitable[State]:
        Execute the logic associated with this state and return the next state
        to transition to.
    """

    run_callable: ClassVar[Callable[["Center"], Awaitable[State]]]

    @override
    def run(self) -> Awaitable[State]:
        return self.run_callable()
