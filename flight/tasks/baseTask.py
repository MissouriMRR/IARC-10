from abc import ABC
from enum import Enum
from time import time

from flight.tasks.taskSettings import TaskSettings


class taskState(Enum):
    UNCLAIMED = 0
    ACTIVE = 1
    COMPLETE = 2
    # TODO: How should a hung task be defined, and how should it be handled?
    # Nothing sets this state yet.
    HUNG = 3


class taskType(Enum):
    CENTER = 0
    SCAN = 1
    VALIDATION = 2


class baseTask(ABC):
    _nextId: int = 0
    settings: dict[str, dict[str, float]] = TaskSettings.settings

    def __init__(self, type: taskType):
        # Children classes should not touch these variables.
        self.__type: taskType = type
        self.__state: taskState = taskState.UNCLAIMED

        self.__claimedBy: int = -1
        self.__startTime: float = -1

        self.id: int = baseTask._nextId
        baseTask._nextId += 1

    def claim(self, droneId: int) -> bool:
        """
        Claim this task for a drone.

        Takes: droneId, the drone claiming the task.
        Returns: True if claimed, False if the task is already active (nothing changes).
        """
        if self.__state == taskState.ACTIVE:
            return False

        self.__claimedBy = droneId
        self.__state = taskState.ACTIVE
        self.__startTime = time()
        return True

    def getType(self) -> taskType:
        return self.__type

    def getId(self) -> int:
        return self.id

    def getState(self) -> taskState:
        return self.__state

    def getClaimedBy(self) -> int:
        return self.__claimedBy

    # Only to be called by children classes
    def _setComplete(self):
        self.__state = taskState.COMPLETE
