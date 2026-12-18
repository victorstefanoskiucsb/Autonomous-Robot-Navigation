# Assemble the team's robot components with the library wheel-speed controller.
from differential_drive import DifferentialDrive
from grid_replanner import heuristic
from localization import Localization
from measured_map import MeasuredMap
from occupancy_map import OCCUPIED
from occupancy_update import update_occupancy
from sensor_processor import SensorProcessor
from settings import (DRIVING_BIAS, DRIVING_DRIFT, ENCODER_COUNTS_PER_REVOLUTION,
                      GPS_HEADING_DRIFT_RAD, GPS_POSITION_DRIFT_MM, TRACK_WIDTH_MM,
                      VIRTUAL_GPS_RATE_HZ, WHEEL_DIAMETER_MM)
from supplied_settings import (IS_PHYSICAL_XRP, SAMPLE_PERIOD_MS, VIRTUAL_GPS_LATENCY_MS,
                               make_robot_config)
from ucsb_xrp import Robot, XRPBot
from ucsb_xrp_reference import WheelSpeedController


def make_robot():
    # Return the Robot and its Localization. The mission checks the time of the last accepted camera fix.
    config = make_robot_config(dict(
        sample_period_ms=SAMPLE_PERIOD_MS if IS_PHYSICAL_XRP else 40,
        wheel_diameter_mm=WHEEL_DIAMETER_MM, track_width_mm=TRACK_WIDTH_MM,
        encoder_counts_per_revolution=ENCODER_COUNTS_PER_REVOLUTION,
    ))
    if not IS_PHYSICAL_XRP:
        from ucsb_xrp.pose_sources import configure_pose_source
        configure_pose_source(rate_hz=VIRTUAL_GPS_RATE_HZ, latency_ms=VIRTUAL_GPS_LATENCY_MS,
                              position_drift_mm=GPS_POSITION_DRIFT_MM, heading_drift_rad=GPS_HEADING_DRIFT_RAD,
                              driving_bias_percent=DRIVING_BIAS, driving_drift_percent=DRIVING_DRIFT)
    localization = Localization(config)
    robot = Robot(config, XRPBot(config), SensorProcessor(config), WheelSpeedController(config),
                  DifferentialDrive(config), localization, use_gps=True)
    return robot, localization


def check_mapping_and_search(planner):
    # Check the map update, goal heuristic and empty open set before driving.
    # A single test cell is independent of the mission map. The planner starts with an empty open set.
    sample = MeasuredMap((0, 0, 50, 50), cell_mm=50)
    cell = (0, 0)
    update_occupancy(sample, (), cell)
    if sample.state(cell) != OCCUPIED:
        raise ValueError("In occupancy_update.py, update_occupancy must mark hit_cell OCCUPIED.")
    if heuristic(planner.clearance, 0, 0) != 0:
        raise ValueError("In grid_replanner.py, heuristic must return zero when cell equals goal_cell.")
    if planner.expand_one(planner.clearance, 0, planner.open_set, planner.g, planner.parent) != []:
        raise ValueError("In grid_replanner.py, expand_one must return [] for an empty open set.")
