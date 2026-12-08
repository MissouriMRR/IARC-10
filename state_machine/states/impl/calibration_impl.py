# vision/config.json's own keys (hFovDeg, cameraOffsetM, modelPath, ...) --
# see RPICamera.__init__/initialize_camera for what each is read for. Paths in
# it are relative to the repo root, since that is the service WorkingDirectory.
import asyncio
import json
from logging import exception
import math

from vision.common.mine_voting import vote_on_frames



from state_machine.interdrone import CMD_MSG
from state_machine.state_tracker import update_state
from state_machine.states.calc_scan_path import CalcScanPath
from state_machine.states.calibration import Calibration, calibration
from state_machine.states.gen_predef_path import GenPreDefPath
from state_machine.states.state import State
from vision.common.detection import Detection
from vision.common.drone_coordinates import pixel_to_offset, GimbalPose

import dronekit

from pymavlink import mavutil

import logging

from state_machine.state_tracker import (
    update_drone,
    update_flight_settings,
    update_state,
)


VISION_CONFIG_PATH = "./vision/config.json"
AIRSIM_VISION_CONFIG_PATH = "./vision/airsim_config.json"



INITIAL_CALIBRATION_HEIGHT = 2.0 # height above ground for initial calibration point

NUM_FRAMES_FOR_CALIBRATION_VOTING = 5
MIN_OFFSET_FOR_CALIBRATION = 0.1  # minimum offset in meters to consider for calibration
MIN_CONSECUTIVE_CHECKS_IN_RANGE = 10  # minimum number of consecutive frames within the calibration range


async def run(self: Calibration) -> State:
    """
    Implements the run method for the Calibration state.

    This method initiates the drone calibration process and transitions to the next state.

    Returns
    -------
    Land : State
        The next state after a successful calibration.

    Raises
    ------
    asyncio.CancelledError
        If the execution of the Calibration state is canceled.

    Notes
    -----
    This method is responsible for calibrating the drone and transitioning it to the
    land state, which represents the navigation phase to land the drone.

    """
    try:
        update_state("Calibration")
        update_drone(self.drone)
        update_flight_settings(self.flight_settings)
        logging.info("Calibration state running")

        with open(VISION_CONFIG_PATH, "r", encoding="utf-8") as file:
            visionConfig = json.load(file)

        calibration_mine_poses = [
            (visionConfig["calibration_mine_poses"][i]["lat"], visionConfig["calibration_mine_poses"][i]["lon"]) 
        for i in range(len(visionConfig["calibration_mine_poses"]))]



        def move(vector: tuple[float, float, float], drone_oriented: bool = False):
            self.vehicle._master.mav.set_position_target_local_ned_send(
                0,  # time_boot_ms (not used)
                self.vehicle._master.target_system,  # target_system
                self.vehicle._master.target_component,  # target_component
                mavutil.mavlink.MAV_FRAME_BODY_FRD if drone_oriented else mavutil.mavlink.MAV_FRAME_LOCAL_OFFSET_NED,  # ty: ignore[unresolved-attribute]  # frame
                0b0101111111111000,  # type_mask (only positions enabled)
                vector[0],#north/forwards
                vector[1],#east/right
                vector[2],#down
                0,
                0,
                0,  # vx, vy, vz (ignored)
                0,
                0,
                0,  # afx, afy, afz (ignored)
                0,
                0,  # yaw, yaw_rate (ignored)
            )



        def get_mine_offset(mine: Detection = None) -> tuple[float, float]:
            """
            Gets the offset of a mine from the drone's current position based on the detected mine's pixel coordinates.
            
            Returns a tuple in format (forwards, right) in meters or none if no mine or multiple mines are detected.
            """
            if mine is None:
                frames = [
                    self.camera.capture_and_detect_mines()
                    for _ in range(visionConfig["scanFrames"])
                ]
                
                detections = vote_on_frames(
                frames,
                iou_threshold=visionConfig["voteIoU"],
                min_hits=visionConfig["minFrameHits"],
                min_average_score=visionConfig["minAverageConfidence"],
            )

                if len(detections) != 1:
                    logging.warning("No mine or multiple mines detected. Cannot determine offset.")
                    return None

                mine = detections[0]

            offset = pixel_to_offset(
                px=mine.box[0],  # box is (cx, cy, w, h) in image pixels
                py=mine.box[1],
                image_width=mine.imageSize[0],
                image_height=mine.imageSize[1],
                h_fov=visionConfig["h_fov"],
                v_fov=visionConfig["v_fov"],
                drone= (
                    self.vehicle.location.global_relative_frame.lat, 
                    self.vehicle.location.global_relative_frame.lon
                ),
                gimbal=GimbalPose(yaw=0, pitch=-90, roll=0)
            )

            return offset

        ##################################################################################

        await move(vector=(
            calibration_mine_poses[self.drone.id][0], 
            calibration_mine_poses[self.drone.id][1], 
            -INITIAL_CALIBRATION_HEIGHT
        ), drone_oriented=False)



        detections: list[Detection] = ()

        while len(detections) != 1: # Finds exactly one mine, it should be the target mine for calibration


            frames = [
                self.camera.capture_and_detect_mines()
                for _ in range(visionConfig["scanFrames"])
            ]

            detections = vote_on_frames(
                frames,
                iou_threshold=visionConfig["voteIoU"],
                min_hits=visionConfig["minFrameHits"],
                min_average_score=visionConfig["minAverageConfidence"],
            )

            if len(detections) == 0:
                await move(vector=(0,0, -0.05), drone_oriented=True)
            elif len(detections) > 1:
                await move(vector=(0,0, 0.05), drone_oriented=True)


        offset = get_mine_offset(detections[0])

        consecutive_checks_in_range = 0

        while consecutive_checks_in_range <= MIN_CONSECUTIVE_CHECKS_IN_RANGE:

            if math.sqrt(offset[0]**2 + offset[1]**2) < MIN_OFFSET_FOR_CALIBRATION:
                consecutive_checks_in_range += 1
            else:
                consecutive_checks_in_range = 0
                
            offset = get_mine_offset()
            await move(vector=offset, drone_oriented=True)


        self.drone.gps_offset = (
            calibration_mine_poses[self.drone.id][0] - self.vehicle.location.global_relative_frame.lat,
            calibration_mine_poses[self.drone.id][1] - self.vehicle.location.global_relative_frame.lon
        ) 

        
        if self.flight_settings.flight_directive == "RealTimeGen":
            return CalcScanPath(self.drone, self.flight_settings, self.interdrone)
        elif self.flight_settings.flight_directive == "Pathed" or self.flight_settings.flight_directive == "Hybrid":
            return GenPreDefPath(self.drone, self.flight_settings, self.interdrone)
        else:
            await asyncio.sleep(5)
            logging.warning("WARNING: flight directive invalid.")

        

        
    except asyncio.CancelledError as ex:
        logging.error("Calibration state canceled")


