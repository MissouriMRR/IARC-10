from flight.pathfinding.tasks.baseTask import baseTask,taskType

class centerTask(baseTask):
    def __init__(self,centerCoordinate):
        super().__init__(taskType.CENTER)
        self.coordinate=centerCoordinate
    def getCoordinate(self):
        return self.coordinate
    