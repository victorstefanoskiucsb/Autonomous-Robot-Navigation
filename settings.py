SEND_PHYSICAL_OCCUPANCY_MAP = True
SEND_PHYSICAL_ASTAR_SEARCH = True

# Delivery coordinates, robot calibration, navigation and range mapping. Distances are in mm.
from ucsb_xrp import live

DELIVERY_X_MM = 1174.0
DELIVERY_Y_MM = 100.0
POSITION_TOLERANCE_MM = 45.0  # Stop inside the 50 mm scoring radius, allowing for pose error.

# Copy the physical XRP's measured settings from Challenge 3.
WHEEL_DIAMETER_MM = 60.0
ENCODER_COUNTS_PER_REVOLUTION = 585.0
TRACK_WIDTH_MM = 155.0
LEFT_START_COMMAND = 0.13
RIGHT_START_COMMAND = 0.13
LEFT_SPEED_COMMAND_GAIN = 0.0029
RIGHT_SPEED_COMMAND_GAIN = 0.0029

CRUISE_SPEED_MM_S = 70.0
STEERING_RATE_RAD_S = 1.0
APPROACH_SPEED_RATIO = 0.8
SLOWDOWN_DISTANCE_MM = 100.0
CRUISE_SPEED = live.number("navigation_cruise_speed_mm_s", CRUISE_SPEED_MM_S,
                           minimum=1.0, maximum=350.0, step=1.0, unit="mm/s", label="Cruise speed")
STEERING_RATE = live.number("navigation_steering_rate_rad_s", STEERING_RATE_RAD_S,
                            minimum=0.01, maximum=4.0, step=0.01, unit="rad/s", label="Max. turn rate")
SCAN_YAW_RATE_RAD_S = 0.50   # Peak steering modulation while driving toward a waypoint.
SCAN_PERIOD_S = 3.0         # Period of one left-right sweep. Zero yaw rate disables it.
SCAN_MIN_DISTANCE_MM = 220.0  # Return to ordinary waypoint tracking inside this distance.

CELL_MM = 50.0                # Measured occupancy cell width.
SENSOR_OFFSET_MM = 70.0       # Forward distance from axle midpoint to ultrasound sensor.
BEAM_HALF_ANGLE_DEG = 7.5
MIN_RANGE_MM = 20.0
MAP_RANGE_MM = 500.0          # Maximum distance from the sensor for mapping free space and obstacle hits.
WALL_TOLERANCE_MM = 12.0      # Allowance when attributing an echo to a known wall.
TURN_RADIUS_MM = 136.0        # Disk enclosing the rotating chassis.
RESPONSE_TIME_S = 0.4         # Look-ahead for the measured-map motion guard.

GPS_TIMEOUT_S = 5.0           # Physical XRP waits up to this long for an accepted camera fix.
VIRTUAL_GPS_RATE_HZ = 1.0
GPS_POSITION_DRIFT_MM = 3.0
GPS_HEADING_DRIFT_RAD = 0.005
DRIVING_BIAS = 1.0            # Difference in left and right ground travel [%].
DRIVING_DRIFT = 1.0           # Variation in ground travel [%].
RUN_LIMIT_S = 300
