# Test axle clearance and relate planning cells to positions in the arena.
from math import ceil, floor, sqrt
from settings import TURN_RADIUS_MM

PLANNING_CELL_MM = 100       # Distance between neighboring planning centers.
TRACKING_ALLOWANCE_MM = 12   # Additional distance beyond the chassis footprint.
CORNER_TOLERANCE_MM = 25     # Acceptance radius for an intermediate waypoint.


def follows_grid_path(start, points, first, last):
    # Travel along the proposed leg from t=0 to t=1. It must reach every
    # skipped planning square in path order. Touching a square corner counts.
    sx, sy = start
    dx, dy = points[last][0] - sx, points[last][1] - sy
    half = PLANNING_CELL_MM / 2
    tx = half / abs(dx) if dx else 0
    ty = half / abs(dy) if dy else 0
    enter = 0
    for i in range(first, last):
        x, y = points[i]
        leave = 1
        if dx:
            t = (x - sx) / dx
            enter, leave = max(enter, t - tx), min(leave, t + tx)
        elif abs(x - sx) > half:
            return False
        if dy:
            t = (y - sy) / dy
            enter, leave = max(enter, t - ty), min(leave, t + ty)
        elif abs(y - sy) > half:
            return False
        if enter > leave + 1e-10:  # Allow roundoff where two grid lines meet.
            return False
    return True


def segment_near_cell(x, y, dx, dy, length, left, bottom, right, top, radius, from_axle=False):
    # Return True if the segment comes within radius of this occupied rectangle (mm).
    # First test the two endpoints against their closest points on the rectangle.
    gx = x - min(max(x, left), right)
    gy = y - min(max(y, bottom), top)
    departure = gx * dx + gy * dy
    ex, ey = x + dx, y + dy
    if departure >= 0:
        gap_squared = gx * gx + gy * gy
        if gap_squared > radius * radius:
            return False
        # A new observation may put the existing axle inside the tracking allowance.
        # Permit a departure only if the chassis fits, distance strictly increases,
        # and the endpoint clears the full allowance. Every grid edge remains strict.
        if from_axle and departure > 0 and gap_squared > TURN_RADIUS_MM ** 2:
            gx, gy = ex - min(max(ex, left), right), ey - min(max(ey, bottom), top)
            return gx * gx + gy * gy <= radius * radius
        return True
    gx, gy = ex - min(max(ex, left), right), ey - min(max(ey, bottom), top)
    if gx * dx + gy * dy <= 0:
        return gx * gx + gy * gy <= radius * radius
    # The closest approach lies between the endpoints. Project onto the line normal.
    half_x, half_y = (right - left) / 2, (top - bottom) / 2
    gap = abs((left + half_x - x) * dy - (bottom + half_y - y) * dx)
    return gap <= half_x * abs(dy) + half_y * abs(dx) + radius * length


class ClearanceMap:
    # Use the measured cell areas and inset arena walls to decide where the axle can go.
    def __init__(self, measured):
        # measured owns the live occupancy rows. Search uses a copy taken while stopped.
        self.measured = measured
        self.bounds = measured.bounds
        xmin, ymin, xmax, ymax = self.bounds
        self.radius = TURN_RADIUS_MM + TRACKING_ALLOWANCE_MM
        self.columns = ceil((xmax - xmin) / PLANNING_CELL_MM)
        self.height = ceil((ymax - ymin) / PLANNING_CELL_MM)
        self.size = self.columns * self.height
        # Precompute the axis coordinates once, including centers of partial edge cells.
        self.x = [0.5 * (xmin + i * PLANNING_CELL_MM + min(xmax, xmin + (i + 1) * PLANNING_CELL_MM))
                  for i in range(self.columns)]
        self.y = [0.5 * (ymin + i * PLANNING_CELL_MM + min(ymax, ymin + (i + 1) * PLANNING_CELL_MM))
                  for i in range(self.height)]
        self.search_rows = measured.rows[:]  # Occupied measuring cells at search start.

    def snapshot(self):
        # Freeze occupancy for one A* search so its graph stays fixed between expansions.
        for row in range(len(self.search_rows)):
            self.search_rows[row] = self.measured.rows[row]

    def column(self, cell):
        # Return the planning column for this integer cell index.
        return cell % self.columns

    def row(self, cell):
        # Return the planning row for this integer cell index.
        return cell // self.columns

    def center(self, cell):
        # Return the planning center (x_mm, y_mm) for a waypoint or endpoint connection.
        return self.x[self.column(cell)], self.y[self.row(cell)]

    def clear_leg(self, start, end):
        # Test the continuous leg from the actual axle to a waypoint against the live map.
        return self.segment_clear(start[0], start[1], end[0], end[1], self.measured.rows, True)

    def segment_clear(self, x, y, ex, ey, rows, from_axle=False):
        # Return True if the swept disk clears all occupied cell areas and known walls.
        xmin, ymin, xmax, ymax = self.bounds
        radius = self.radius
        left, right = min(x, ex) - radius, max(x, ex) + radius
        bottom, top = min(y, ey) - radius, max(y, ey) + radius
        # If the axle starts inside the tracking allowance along a wall, it may
        # move back into the arena provided the chassis itself fits at the start.
        start_radius = TURN_RADIUS_MM if from_axle else radius
        if not (xmin + start_radius < x < xmax - start_radius and
                ymin + start_radius < y < ymax - start_radius and
                xmin + radius < ex < xmax - radius and ymin + radius < ey < ymax - radius):
            return False
        size = self.measured.cell_mm
        first = max(0, ceil((left - xmin) / size) - 1)
        last = min(self.measured.columns - 1, floor((right - xmin) / size))
        mask = ((1 << (last - first + 1)) - 1) << first
        dx, dy = ex - x, ey - y
        length = sqrt(dx * dx + dy * dy)
        for row in range(max(0, ceil((bottom - ymin) / size) - 1),
                         min(len(rows), floor((top - ymin) / size) + 1)):
            occupied = rows[row] & mask
            if occupied:
                by = ymin + row * size
                for col in range(first, last + 1):
                    if occupied & self.measured.column_bits[col]:
                        bx = xmin + col * size
                        if segment_near_cell(x, y, dx, dy, length, bx, by,
                                             min(bx + size, xmax), min(by + size, ymax), radius, from_axle):
                            return False
        return True

    def traversable_neighbors(self, cell):
        # Yield the cells one legal north, south, east or west step from cell on the search map.
        col, row = self.column(cell), self.row(cell)
        for dc, dr in ((1, 0), (0, 1), (-1, 0), (0, -1)):
            nc, nr = col + dc, row + dr
            if 0 <= nc < self.columns and 0 <= nr < self.height:
                if self.segment_clear(self.x[col], self.y[row], self.x[nc], self.y[nr], self.search_rows):
                    yield nr * self.columns + nc

    def connections(self, point, from_axle=False):
        # Return nearby planning centers with a clear segment to point, nearest first.
        x, y = point
        xmin, ymin, _, _ = self.bounds
        col = floor((x - xmin) / PLANNING_CELL_MM)
        row = floor((y - ymin) / PLANNING_CELL_MM)
        options = []  # At most nine (squared distance, cell index) pairs.
        for nr in range(max(0, row - 1), min(self.height, row + 2)):
            for nc in range(max(0, col - 1), min(self.columns, col + 2)):
                cx, cy = self.x[nc], self.y[nr]
                if self.segment_clear(x, y, cx, cy, self.search_rows, from_axle):
                    options.append(((cx - x) ** 2 + (cy - y) ** 2, nr * self.columns + nc))
        options.sort()
        return [pair[1] for pair in options]

    def route_waypoints(self, path, axle, goal, rows=None):
        # Starting at the actual axle, issue the farthest point along the A* path
        # reachable by a straight leg that follows the cell path and clears the chassis.
        # The final waypoint is the exact delivery position.
        # rows defaults to the latest occupancy. The replanner can also test its search snapshot.
        if rows is None:
            rows = self.measured.rows
        points = [self.center(cell) for cell in path]
        if points[-1] != goal:
            points.append(goal)
        route = []
        start = axle
        first = 0
        while first < len(points):
            for i in range(len(points) - 1, first - 1, -1):
                point = points[i]
                if not follows_grid_path(start, points, first, i):
                    continue
                if self.segment_clear(start[0], start[1], point[0], point[1],
                                      rows, not route):
                    break
            else:
                return None
            # An entry already within the waypoint tolerance would be accepted immediately.
            # Join the first grid edge a third of the way along it, if the chassis can reach it.
            if i + 1 < len(points) and (point[0] - start[0]) ** 2 + (point[1] - start[1]) ** 2 <= CORNER_TOLERANCE_MM ** 2:
                if i != 0 or len(path) < 2:
                    return None
                nx, ny = points[1]
                point = ((2 * point[0] + nx) / 3, (2 * point[1] + ny) / 3)
                if ((point[0] - start[0]) ** 2 + (point[1] - start[1]) ** 2 <= CORNER_TOLERANCE_MM ** 2
                        or not self.segment_clear(start[0], start[1], point[0], point[1], rows, True)):
                    return None
            route.append(point)
            start = point
            first = i + 1
        return route
