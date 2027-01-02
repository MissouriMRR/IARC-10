from typing import List, Optional

from common.detection import Detection
from common.coordinate import Coordinate
from common.footprint import Footprint
from flight.pathfinding.tasks.baseTask import baseTask,taskType

class validationTask(baseTask):
    def __init__(self,validationCoordinate: Coordinate):
        super().__init__(taskType.VALIDATION)
        self.coordinate: Coordinate=validationCoordinate
        #Both stay empty until validationCompleted is called.
        self.footprint: Optional[Footprint]=None
        self.mines: List[Detection]=[]

    def getValidationCoordinate(self) -> Coordinate:
        return self.coordinate

    def validationCompleted(self,footprint: Footprint,mines: List[Detection]):
        self.footprint=footprint
        self.mines=mines
        self._setComplete()

    def getFootprint(self) -> Optional[Footprint]:
        return self.footprint

    def getMines(self) -> List[Detection]:
        return self.mines
