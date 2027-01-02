from typing import List, Optional

from common.detection import Detection
from common.coordinate import Coordinate
from common.footprint import Footprint
from flight.pathfinding.tasks.baseTask import baseTask,taskType

class scanTask(baseTask):
    def __init__(self,scanCoordinate: Coordinate):
        super().__init__(taskType.SCAN)
        self.coordinate: Coordinate=scanCoordinate
        #Both stay empty until scanCompleted is called.
        self.footprint: Optional[Footprint]=None
        self.mines: List[Coordinate]=[]

    def getScanCoordinate(self) -> Coordinate:
        return self.coordinate

    def scanCompleted(self,footprint: Footprint,mines: List[Detection]):
        self.footprint=footprint
        self.mines=mines
        self._setComplete()

    def getFootprint(self) -> Optional[Footprint]:
        return self.footprint

    def getMines(self) -> List[Detection]:
        return self.mines
    
