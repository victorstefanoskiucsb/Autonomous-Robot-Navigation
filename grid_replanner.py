# Plan a route from the XRP's axle position to the delivery point using the measured map.
from array import array
from clearance_map import ClearanceMap, CORNER_TOLERANCE_MM
from open_set import OpenSet

NO_PARENT = -1           # The entry cell has no predecessor on its path.
EXPANSIONS_PER_STEP = 4  # Service sensing and localization after this many A* expansions.


def heuristic(grid, cell, goal_cell):
    # Inputs: planning grid and the indices of the current cell and goal cell.
    # Output: h, the estimated number of grid steps from cell to goal_cell (nonnegative integer).
    return abs(grid.column(cell) - grid.column(goal_cell)) + abs(grid.row(cell) - grid.row(goal_cell))
    #raise NotImplementedError("Complete heuristic in grid_replanner.py")


class GridReplanner:
    # Keep a clear waypoint leg or replace it with waypoints around mapped obstacles.

    def __init__(self, measured, goal, hold_position):
        # measured is the MeasuredMap updated by ultrasound. goal is the fixed delivery position (x, y) in mm.
        # hold_position() applies a stop command for one control step and returns the latest
        # axle position in mm. It keeps the robot's sensors and pose estimate current during search.
        self.clearance = ClearanceMap(measured)
        self.goal = goal
        self.hold_position = hold_position
        self.search_display = None  # Virtual XRP can record the actual A* queue.
        size = self.clearance.size  # Number of cells on the planning grid.
        self.g = array('i', [size] * size)           # Best path cost from the entry, in steps.
        self.parent = array('i', [NO_PARENT] * size)  # Preceding cell on each best path.
        self.open_set = OpenSet(size, self.g)         # Discovered cells awaiting expansion.

    def update_route(self, axle, active_waypoint):
        # Check the active leg when the waypoint or occupied cells change, or when the
        # axle has moved ROUTE_CHECK_MM from the previous check in main.py.
        # Inputs
        #   axle, active_waypoint  Estimated axle position and current waypoint, each (x, y) in mm.
        # Output
        #   If the active leg is clear, return None so the controller continues toward its waypoint.
        #   If the leg is blocked, return the waypoints from find_detour(), in driving order.
        #   find_detour() returns [] if it cannot connect the current position to the delivery point.
        # Test the segment to active_waypoint with self.clearance.clear_leg(axle, active_waypoint).
        # If it is obstructed, self.find_detour() plans from the axle to the original delivery point.
        if self.clearance.clear_leg(axle, active_waypoint):
            return None 
        return self.find_detour()
        #raise NotImplementedError("Complete GridReplanner.update_route in grid_replanner.py")

    def expand_one(self, grid, goal_cell, open_set, g, parent):
        # Select one planning cell for A* and examine the paths through it to its neighbors.
        # Inputs
        #   grid       Planning grid for this search. A cell is an integer index; grid.column(cell)
        #              and grid.row(cell) give its coordinates. grid.traversable_neighbors(cell)
        #              gives the side-adjacent cells that the chassis can safely reach in one step.
        #   goal_cell  Index of the cell connected to the delivery point for this search.
        #   open_set   Cells awaiting expansion, ordered by f = g + h. Call heuristic(grid, cell, goal_cell)
        #              for the remaining cost h in steps. open_set.count is the number of entries.
        #   g          g[cell] is the best cost found from the entry, in grid steps.
        #              It starts at 0 for the entry and at grid.size for unreached cells.
        #   parent     parent[cell] is the preceding cell on that path. The entry has NO_PARENT.
        # Output
        #   Return None to continue searching, [] when the open set is exhausted, or the
        #   ordered list of cell indices from entry to goal_cell when the goal is selected.
        #   Update the open set, costs and parents in place when a shorter path is found.
        # Check whether the queue has a cell to select before open_set.remove_lowest_priority().
        # If the selected cell is the goal, use the predecessors to recover the path in driving order.
        #
        # For each traversable neighbor, compare the cost through the selected cell with
        # the neighbor's stored cost. A shorter path changes its cost, parent and priority.
        # Use open_set.insert_or_update(neighbor, priority) when the priority changes.
        if open_set.count == 0:
            return []
        cell = open_set.remove_lowest_priority()
        
        if cell == goal_cell:
            path = []
            while cell != NO_PARENT:
                path.append(cell)
                cell = parent[cell]
            path.reverse()
            return path 
        
        cost = g[cell] + 1 # every grid step costs 1

        for neighbor in grid.traversable_neighbors(cell):
            if cost < g[neighbor]:
                g[neighbor] = cost
                parent[neighbor] = cell
                open_set.insert_or_update(neighbor, cost + heuristic(grid, neighbor, goal_cell))
        return None 
        #raise NotImplementedError("Complete GridReplanner.expand_one in grid_replanner.py")

    def check_upcoming_legs(self, waypoints, active):
        # After an occupancy change, check the legs beyond the active waypoint on the updated map.
        # Return replacement waypoints if a leg is blocked, or None to keep the route.
        grid = self.clearance
        for i in range(active, len(waypoints) - 1):
            x, y = waypoints[i]
            nx, ny = waypoints[i + 1]
            if not grid.segment_clear(x, y, nx, ny, grid.measured.rows):
                return self.find_detour()
        return None

    def regain_turn_space(self, state, distance, reverse_step):
        # After a failed search, back along the recent approach only if the XRP lacks room to turn.
        # distance is the available reverse distance in mm. reverse_step(speed) applies one
        # command in mm/s and returns the updated robot state. Return True when replanning can resume.
        grid = self.clearance.measured
        pose = state.pose
        if grid.can_move(pose, 0.0):
            return False
        start_x, start_y = pose.x_mm, pose.y_mm
        elapsed = 0.0
        while elapsed < 2.0:
            pose = state.pose
            if grid.can_move(pose, 0.0):
                self.hold_position()
                return True
            # Leave one control interval to stop within the previously driven approach.
            limit = distance - 35.0 * state.measurements.dt_s
            if (limit <= 0 or (pose.x_mm - start_x) ** 2 + (pose.y_mm - start_y) ** 2 >= limit ** 2
                    or not grid.can_move(pose, -35.0)):
                break
            state = reverse_step(-35.0)
            elapsed += state.measurements.dt_s
        self.hold_position()
        return False

    def find_detour(self):
        # Supplied routing procedure. Return waypoints (x, y) in mm ending at self.goal,
        # or [] if no tested connection yields a route on the current map.
        grid = self.clearance
        axle = self.hold_position()
        while True:
            if grid.clear_leg(axle, self.goal):
                if self.search_display:
                    self.search_display.path_ms = None  # This direct route uses no grid path.
                return [self.goal]
            grid.snapshot()  # Keep the graph fixed while A* searches; motion checks use the live map.
            entries = grid.connections(axle, from_axle=True)
            exits = grid.connections(self.goal)
            latest_axle = axle
            isolated = []  # Entries from which none of the exits can be reached.
            retry = False
            for exit_cell in exits:
                disconnected = []  # Entries already known to have no path to this exit.
                for entry in entries:
                    if entry in isolated or entry in disconnected:
                        continue
                    path = self.search_grid(entry, exit_cell)
                    latest_axle = self.hold_position()
                    if path:
                        route = grid.route_waypoints(path, latest_axle, self.goal)
                        if route is not None:
                            # The axle can coast across a cell boundary while the wheels stop.
                            # Start from its new nearest clear entry before commanding a return to the old one.
                            if entry == entries[0] and route[0] == grid.center(entry):
                                nearby = grid.connections(latest_axle, from_axle=True)
                                if nearby and nearby[0] != entry:
                                    retry = True
                                    break
                            return route
                        if (grid.measured.rows != grid.search_rows and
                                grid.route_waypoints(path, latest_axle, self.goal, grid.search_rows) is not None):
                            # This candidate was usable until the obstacles changed. Search the new map.
                            retry = True
                            break
                        # If the candidate also fails on the search map, keep trying other entries.
                        # A distant new echo alone cannot fix this axle-to-path connection.
                    if not path:
                        # An exhausted open set identifies the entire region reachable from entry.
                        # Skip other entries in that region when they would repeat a failed search.
                        any_exit = any(self.g[cell] < grid.size for cell in exits)
                        skip = disconnected if any_exit else isolated
                        for cell in entries:
                            if self.g[cell] < grid.size:
                                skip.append(cell)
                if retry:
                    break
            # Declare no route only after testing the connections on a current map.
            # hold_position keeps sensing and enforces the mission time limit during retries.
            moved = (latest_axle[0] - axle[0]) ** 2 + (latest_axle[1] - axle[1]) ** 2
            if not retry and grid.measured.rows == grid.search_rows and moved <= CORNER_TOLERANCE_MM ** 2:
                return []
            axle = latest_axle

    def search_grid(self, entry, goal_cell):
        # Supplied A* loop. entry and goal_cell are indices on one snapshot of the planning grid.
        # Return a path of cell indices in driving order, or [] if these cells are disconnected.
        grid = self.clearance
        self.open_set.clear()
        for cell in range(grid.size):
            self.g[cell] = grid.size  # A shortest path can use at most grid.size - 1 steps.
        self.g[entry] = 0
        self.parent[entry] = NO_PARENT
        h = heuristic(grid, entry, goal_cell)
        self.open_set.insert_or_update(entry, h)
        if self.search_display:
            self.search_display.begin(self, entry, goal_cell)

        for count in range(1, grid.size + 2):
            path = self.expand_one(grid, goal_cell, self.open_set, self.g, self.parent)
            if path is not None:
                if self.search_display:
                    self.search_display.show(self, path)
                return path
            if count % EXPANSIONS_PER_STEP == 0:
                self.hold_position()
                if self.search_display and (count == EXPANSIONS_PER_STEP or count % 16 == 0):
                    self.search_display.show(self)
        raise RuntimeError("Check expand_one: select a minimum-priority cell, update only shorter "
                           "paths, and return [] when the open set is empty.")
