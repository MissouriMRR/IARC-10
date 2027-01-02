from abc import ABC, abstractmethod
from enum import Enum
from typing import Any
from time import time
from flight.pathfinding.tasks.taskSettings import TaskSettings

class taskState(Enum):
    UNCLAIMED=0
    ACTIVE=1
    COMPLETE=2
    HUNG=3

class taskType(Enum):
    CENTER=0
    SCAN=1
    VALIDATION=2
    

class baseTask(ABC):
    id:int = 0
    settings: dict = TaskSettings.settings
    def __init__(self,type):
        #Children classes should not touch these variables.
        self.__type: taskType=type
        self.__state: taskState=taskState.UNCLAIMED

        self.__claimedBy : int = -1
        self.__startTime: float=-1
        
        self.id: int =baseTask.id
        baseTask.id+=1

    def claim(self, droneId:int):
        self.__claimedBy=droneId
        self.__state=taskState.ACTIVE
        self.__startTime=time()


    def getType(self) -> taskType:
        return self.__type
    def getId(self) -> int:
        return self.id
    def getState(self) -> taskState:
        return self.__state

    #Only to be called by children classes
    def _setComplete(self):
        self.__state: taskState = taskState.COMPLETE