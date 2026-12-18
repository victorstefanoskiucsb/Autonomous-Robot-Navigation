# Drive to the delivery position and replace a blocked route using the measured map.
from grid_replanner import GridReplanner
from measured_map import MeasuredMap
from occupancy_display import SearchDisplay, publish_grid, publish_route
from robot_setup import check_mapping_and_search, make_robot
from settings import (DELIVERY_X_MM, DELIVERY_Y_MM, GPS_TIMEOUT_S, POSITION_TOLERANCE_MM, RUN_LIMIT_S,
                      SEND_PHYSICAL_ASTAR_SEARCH, SEND_PHYSICAL_OCCUPANCY_MAP)
from supplied_settings import IS_PHYSICAL_XRP
from ucsb_xrp import MotionCommand, STOP_COMMAND, elapsed_time_s, load_world
from waypoint_follower import WaypointFollower

ROUTE_CHECK_MM = 25.0   # Recheck the approach as the estimated axle position changes.
DISPLAY_PERIOD_S = 1.0 if IS_PHYSICAL_XRP else 0.4  # Minimum interval between changed map snapshots.


class MissionStopped(Exception):
    # Carry the reason for stopping out of a control step, search or reverse maneuver.
    pass


class DeliveryMission:
    # Update the measured map, check the active leg and apply the waypoint controller's command.
    def __init__(self, world, robot, localization):
        # world supplies the initial pose and wall positions. robot supplies motion and sensing.
        self.robot = robot
        self.localization = localization  # Same estimator updated by Robot.step.
        self.grid = MeasuredMap.for_world(world)  # Start with an empty map and the selected floor’s wall settings.
        self.destination = (DELIVERY_X_MM, DELIVERY_Y_MM)
        self.follower = WaypointFollower(self.destination)
        self.elapsed_s = 0.0
        self.planner = GridReplanner(self.grid, self.destination, self.hold_position)
        check_mapping_and_search(self.planner)
        self.physical_map = None
        if IS_PHYSICAL_XRP and (SEND_PHYSICAL_OCCUPANCY_MAP or SEND_PHYSICAL_ASTAR_SEARCH):
            try:
                from ucsb_xrp_service.service import configure_grid_records
            except ImportError:
                configure_grid_records = None
            if configure_grid_records is not None:
                from clearance_map import PLANNING_CELL_MM
                try:
                    records = configure_grid_records(
                        self.grid, self.planner, PLANNING_CELL_MM, lambda: round(1000 * self.elapsed_s),
                        SEND_PHYSICAL_OCCUPANCY_MAP, SEND_PHYSICAL_ASTAR_SEARCH)
                    self.physical_map = records.occupancy
                    self.planner.search_display = records.search
                except MemoryError:
                    pass
        if not IS_PHYSICAL_XRP:
            self.planner.search_display = SearchDisplay(lambda: round(1000 * self.elapsed_s))
        self.state = robot.start(world.initial_pose)
        self.start_ms = self.state.measurements.time_ms
        self.display_s = -DISPLAY_PERIOD_S
        self.map_dirty = True
        self.checked_target = None
        self.checked_x = self.state.pose.x_mm
        self.checked_y = self.state.pose.y_mm
        self.checked_rows = self.grid.rows[:]  # Occupied cells at the last route check.
        self.route_origin = None  # The first route is issued after the starting pose is available.

    def step(self, command):
        # Apply one motion command, update localization and map each numbered scan once.
        self.state = self.robot.step(command, read_range=True)
        self.elapsed_s = elapsed_time_s(self.state.measurements.time_ms, self.start_ms)
        if self.elapsed_s >= RUN_LIMIT_S:
            raise MissionStopped("time limit")
        if IS_PHYSICAL_XRP:
            capture_ms = self.localization.gps_capture_time_ms
            if capture_ms is None and self.elapsed_s >= GPS_TIMEOUT_S:
                raise MissionStopped("no camera GPS fix received and accepted at the start")
            if capture_ms is not None and elapsed_time_s(self.state.measurements.time_ms, capture_ms) >= GPS_TIMEOUT_S:
                raise MissionStopped("camera GPS fixes were lost or no longer accepted")
        if self.grid.observe(self.robot.range_sample_seq, self.state):
            self.map_dirty = True
        if (self.map_dirty and (not IS_PHYSICAL_XRP or self.physical_map is not None)
                and self.elapsed_s - self.display_s >= DISPLAY_PERIOD_S):
            if IS_PHYSICAL_XRP:
                self.physical_map.timestamp = round(1000 * self.elapsed_s)
            else:
                publish_grid(self.grid, round(1000 * self.elapsed_s))
            self.display_s = self.elapsed_s
            self.map_dirty = False

    def hold_position(self):
        # Apply zero wheel targets while A* runs. Return the latest axle coordinates (mm).
        self.step(STOP_COMMAND)
        return self.state.pose.x_mm, self.state.pose.y_mm

    def show_route(self, stopped=False):
        # Publish the waypoints when the route or active waypoint changes.
        if self.route_origin is None:
            return
        navigation = self.follower.navigation
        active = None if stopped or navigation.is_complete() else navigation.goal_index
        search = self.planner.search_display
        publish_route(self.route_origin, self.follower.waypoints, active, round(1000 * self.elapsed_s),
                      search.path_ms if search else None)
        if IS_PHYSICAL_XRP and active is not None:
            x, y = self.follower.waypoints[active]
            print("Waypoint {}/{}: ({:.0f}, {:.0f}) mm".format(active + 1, len(self.follower.waypoints), x, y))

    def reverse_step(self, speed):
        # Apply the backward speed requested by the replanner and return the new robot state.
        self.step(MotionCommand(speed, 0.0))
        return self.state

    def run(self):
        # Follow each checked leg. Return the reason for stopping and retain the final pose.
        self.hold_position()
        while IS_PHYSICAL_XRP and self.localization.gps_capture_time_ms is None:
            self.hold_position()  # The common step checks the startup time limit for GPS.
        self.route_origin = (self.state.pose.x_mm, self.state.pose.y_mm)
        self.show_route()
        navigation = self.follower.navigation
        while True:
            pose = self.state.pose
            # Delivery requires position only, even if a previously issued detour still has corners.
            if (pose.x_mm - self.destination[0]) ** 2 + (pose.y_mm - self.destination[1]) ** 2 <= POSITION_TOLERANCE_MM ** 2:
                return "delivered"
            if navigation.is_complete():
                return "controller finished outside the delivery tolerance"

            # A recent attempt can have no echo in open space. Wait if the sensor has stopped updating.
            age = self.robot.range_sample_age_s
            if age is None or age > 0.5:
                self.step(STOP_COMMAND)
                continue
            previous_index = navigation.goal_index
            command = self.follower.command(self.state, self.elapsed_s)
            if navigation.goal_index != previous_index:
                # The controller accepted this corner. Check the new leg before driving it.
                if not navigation.is_complete():
                    self.show_route()
                self.step(STOP_COMMAND)
                continue
            target = self.follower.waypoints[navigation.goal_index]
            dx, dy = pose.x_mm - self.checked_x, pose.y_mm - self.checked_y
            map_changed = self.grid.rows != self.checked_rows
            if (target is not self.checked_target or map_changed
                    or dx * dx + dy * dy >= ROUTE_CHECK_MM ** 2):
                self.checked_target = target
                self.checked_x, self.checked_y = pose.x_mm, pose.y_mm
                self.checked_rows[:] = self.grid.rows
                waypoints = self.planner.update_route((pose.x_mm, pose.y_mm), target)
                if waypoints is None and map_changed:
                    waypoints = self.planner.check_upcoming_legs(self.follower.waypoints, navigation.goal_index)
                if waypoints is not None:
                    if not waypoints:
                        distance = self.follower.reverse_distance(self.state.pose)
                        if self.planner.regain_turn_space(self.state, distance, self.reverse_step):
                            self.checked_target = None
                            continue
                        return "no clear route"
                    self.route_origin = (self.state.pose.x_mm, self.state.pose.y_mm)
                    self.follower.follow(waypoints)
                    self.show_route()
                    continue  # Check the replacement's first leg before commanding motion.

            if command.forward_speed_mm_s > 0:
                self.follower.remember_forward(self.state.pose)
            self.step(command)


robot, localization = make_robot()
try:
    mission = DeliveryMission(load_world(), robot, localization)
    result = mission.run()
except MissionStopped as stop:
    result = str(stop)
finally:
    robot.stop()

mission.show_route(stopped=True)
if mission.map_dirty and not IS_PHYSICAL_XRP:
    publish_grid(mission.grid, round(1000 * mission.elapsed_s))
pose = mission.state.pose
print("Delivery mission: {}. Estimated axle position ({:.0f}, {:.0f}) mm, elapsed {:.1f} s.".format(
    result, pose.x_mm, pose.y_mm, mission.elapsed_s))
