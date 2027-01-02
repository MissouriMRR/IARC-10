from flight.lightweight_simulation.Drone import Drone
from flight.lightweight_simulation.Task import *
from flight.lightweight_simulation.TaskManager import TaskManager

"""
Velocity in units of ft/s
Acceleration in units of ft/s^2
Time in seconds
"""

drone_1 = Drone(10, 1, (0, 0), 0)
drone_2 = Drone(10, 2, (5, 0), 0)
drone_3 = Drone(10, 3, (0, 5), 0)
drone_4 = Drone(10, 4, (5, 5), 0)
taskManager = TaskManager()
taskManager.add_drone(drone_1)
taskManager.add_drone(drone_2)
taskManager.add_drone(drone_3)
taskManager.add_drone(drone_4)

curr_step = 1
while len(taskManager.tasks) > 0:
    # taskManager.debug_print()
    print("Step", curr_step)
    taskManager.step()
    curr_step += 1
    print()
# taskManager.debug_print()
