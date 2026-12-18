# Publish the measured map, waypoint route and Virtual XRP search for Monitor.

import json
from supplied_settings import IS_PHYSICAL_XRP

_snapshot_number = 0
# The physical service retains the last 160 log lines. Short pieces limit the heap
# occupied by this history. Virtual XRP can use most of its 512-character line.
_part_chars = 128 if IS_PHYSICAL_XRP else 448
_first_wide_mask = 1 << 53


def _send(label, frame):
    # Encode one timestamped update. Split long messages at known boundaries so
    # Monitor can discard an incomplete update and retain the last complete one.
    global _snapshot_number
    payload = json.dumps(frame, separators=(",", ":"))
    if len(payload) <= _part_chars or (not IS_PHYSICAL_XRP and len(label) + 1 + len(payload) < 512):
        print(label, payload)
        return
    _snapshot_number += 1
    parts = (len(payload) + _part_chars - 1) // _part_chars
    for index in range(parts):
        start = index * _part_chars
        print("{}+ {} {}/{}".format(label, _snapshot_number, index, parts),
              payload[start:start + _part_chars])


def _wire_rows(rows, columns):
    # Encode masks exceeding JavaScript's exact integer range as hexadecimal strings.
    if columns <= 53:
        return rows
    return [hex(mask) if mask >= _first_wide_mask else mask for mask in rows]


def publish_grid(grid, elapsed_ms):
    # Send a complete measured map, including FREE cells and cells that lost a hit.
    _send("@roomba-grid", {
        "tMs": elapsed_ms, "origin": [grid.bounds[0], grid.bounds[1]], "cell_mm": grid.cell_mm,
        "columns": grid.columns, "rows": _wire_rows(grid.rows, grid.columns),
        "free_rows": _wire_rows(grid.free_rows, grid.columns),
    })


def publish_route(origin, waypoints, active_index, elapsed_ms, search_ms=None):
    # Send the issued route in mm. A null active index marks its end.
    frame = {"tMs": elapsed_ms, "from": origin, "waypoints": waypoints, "activeIndex": active_index}
    if search_ms is not None and active_index is not None:
        frame["searchMs"] = search_ms  # Timestamp of the Virtual XRP cell path used for this route.
    _send("@delivery-route", frame)


class SearchDisplay:
    # Sample the actual A* workspace while the Virtual XRP holds its position.
    def __init__(self, elapsed_ms):
        # elapsed_ms() returns mission time on the same clock as the map and route.
        self.elapsed_ms = elapsed_ms
        self.path_ms = None

    def begin(self, planner, entry, goal):
        # Save the geometry of this search. A center is excluded if the robot
        # cannot stand there with the required clearance on the frozen map.
        from clearance_map import PLANNING_CELL_MM
        grid = planner.clearance
        excluded = []
        for cell in range(grid.size):
            x, y = grid.center(cell)
            if not grid.segment_clear(x, y, x, y, grid.search_rows):
                excluded.append(cell)
        self.frame = {"origin": grid.bounds[:2], "cellMm": PLANNING_CELL_MM,
                      "columns": grid.columns, "rows": grid.height,
                      "entry": entry, "goal": goal, "excluded": excluded}
        planner.open_set.selections = []
        self.show(planner)

    def show(self, planner, path=None):
        # The queue holds (cell, f) for every open cell. The removal order identifies
        # expanded cells. Selecting the goal finishes the search before its neighbors are examined.
        finished = path is not None
        queue = planner.open_set
        selections = queue.selections
        selected = selections[-1] if selections else None
        self.frame["tMs"] = self.elapsed_ms()
        self.frame["selected"] = selected
        self.frame["open"] = [(cell, queue.priority[cell]) for cell in queue.cells[:queue.count]]
        self.frame["expanded"] = selections[:-1] if selected == self.frame["goal"] else selections
        if path is None:
            # Follow recorded parents to the selected cell for this intermediate view.
            path = []
            cell = selected
            while cell is not None and 0 <= cell < planner.clearance.size and len(path) < planner.clearance.size:
                path.append(cell)
                if cell == self.frame["entry"]:
                    break
                cell = planner.parent[cell]
            path.reverse()
            if path and path[0] != self.frame["entry"]:
                path = []
        self.frame["path"] = path
        _send("@delivery-search", self.frame)
        if finished:
            self.path_ms = self.frame["tMs"] if path else None
            queue.selections = None
            self.frame = None
