from enum import Enum
from abc import ABC, abstractmethod

class taskState(Enum):
    UNCLAIMED=0
    ACTIVE=1
    COMPLETE=2
    HUNG=3

class taskType(Enum):
    CENTER=0
    SCAN=1
    VALIDATION=2
    

class taskBase(ABC):
    id:int = 0

    def __init__(self,type):
        self._type: taskType=type
        self._state: taskState=taskState.UNCLAIMED

        self._claimedBy : int = -1
        
        self.id: int =taskBase.id
        taskBase.id+=1

    @abstractmethod
    def doClaim(self, droneID: int, *args:Any, **kwargs:Any): ...

    @abstractmethod
    def doComplete(self,*args:Any, **kwargs:Any): ...

    def getType(self) -> taskType:
        return self._type
    def getId(self) -> int:
        return self.id
    def getState(self) -> taskState:
        return self._state
