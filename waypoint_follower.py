# Follow the issued arena waypoints using the team's Challenge 3 navigation controller.
from math import cos, pi, sin
from clearance_map import CORNER_TOLERANCE_MM, TRACKING_ALLOWANCE_MM
from navigation_controller import NavigationController
from settings import (APPROACH_SPEED_RATIO, CRUISE_SPEED, POSITION_TOLERANCE_MM, SCAN_MIN_DISTANCE_MM,
                      SCAN_PERIOD_S, SCAN_YAW_RATE_RAD_S, SLOWDOWN_DISTANCE_MM, STEERING_RATE)
from ucsb_xrp import MotionCommand, NavigationConfig, NavigationGoal, clamp


def navigation_config(tolerance):
    # Return the controller settings for a waypoint with position tolerance in mm.
    return NavigationConfig(cruise_speed_mm_s=CRUISE_SPEED.value,
                            approach_speed_mm_s=APPROACH_SPEED_RATIO * CRUISE_SPEED.value,
                            slowdown_distance_mm=SLOWDOWN_DISTANCE_MM,
                            steering_rate_rad_s=STEERING_RATE.value, position_tolerance_mm=tolerance,
                            heading_tolerance_rad=0.10, realign_heading_rad=0.25)


class WaypointFollower:
    # Issue arena waypoints to the team’s Challenge 3 controller and obtain motion commands.
    def __init__(self, destination):
        # destination is the delivery position (x, y) in mm.
        self.navigation = NavigationController(navigation_config(POSITION_TOLERANCE_MM))
        self.follow([destination])
        self.recent_pose = self.earlier_pose = None  # Two points on the actual forward approach.

    def follow(self, waypoints):
        # Replace the route, retaining its arena coordinates for the next clearance check.
        self.waypoints = waypoints
        self.navigation.start([NavigationGoal(x, y) for x, y in waypoints])

    def remember_forward(self, pose):
        # Retain axle positions about 30 mm apart from the most recent forward motion.
        recent = self.recent_pose
        if recent is None or (pose.x_mm - recent.x_mm) ** 2 + (pose.y_mm - recent.y_mm) ** 2 >= 30 ** 2:
            self.earlier_pose, self.recent_pose = recent, pose

    def reverse_distance(self, pose):
        # Bound a straight reverse to the recent approach, allowing at most the tracking allowance
        # of lateral separation from that approach. Return zero if both points are ahead.
        ux, uy = cos(pose.heading_rad), sin(pose.heading_rad)
        limit = 0.0
        for earlier in (self.recent_pose, self.earlier_pose):
            if earlier is None:
                continue
            dx, dy = pose.x_mm - earlier.x_mm, pose.y_mm - earlier.y_mm
            along, across = ux * dx + uy * dy, abs(uy * dx - ux * dy)
            if along > 0:
                limit = max(limit, along * min(1.0, TRACKING_ALLOWANCE_MM / max(1.0, across)))
        return min(50.0, limit)

    def command(self, state, elapsed_s):
        # Compute the next body command from the estimated pose and elapsed run time (s).
        navigation = self.navigation
        corner = navigation.goal_index < len(self.waypoints) - 1
        tolerance = CORNER_TOLERANCE_MM if corner else POSITION_TOLERANCE_MM
        if (navigation.config.position_tolerance_mm != tolerance or navigation.config.cruise_speed_mm_s != CRUISE_SPEED.value
                or navigation.config.steering_rate_rad_s != STEERING_RATE.value):
            navigation.set_config(navigation_config(tolerance))
        goal = navigation.current_goal()
        command = navigation.update(state.pose, state.measurements.dt_s)
        if SCAN_YAW_RATE_RAD_S and command.forward_speed_mm_s > 0:
            # Sweep the sensor on long forward legs, including detours. Steer toward the waypoint near each corner.
            dx, dy = goal.x_mm - state.pose.x_mm, goal.y_mm - state.pose.y_mm
            if dx * dx + dy * dy > SCAN_MIN_DISTANCE_MM ** 2:
                limit = STEERING_RATE.value
                steering = clamp(command.steering_rate_rad_s, -limit, limit)
                # Leave the same steering range on either side of the waypoint command.
                room = limit - abs(steering)
                amplitude = clamp(SCAN_YAW_RATE_RAD_S, -room, room)
                rate = steering + amplitude * sin(2 * pi * elapsed_s / SCAN_PERIOD_S)
                return MotionCommand(command.forward_speed_mm_s, rate)
        return command
