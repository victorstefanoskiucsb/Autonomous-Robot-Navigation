# Update the occupancy grid using data from one ultrasound scan.

from occupancy_map import FREE, OCCUPIED, UNKNOWN

# Number of scans that must cross a previously occupied cell after its last hit
# before the cell can be marked FREE.
CLEAR_PASSES = 2


def update_occupancy(grid, crossed_cells, hit_cell):
    # Update the occupancy grid using data from a new ultrasound scan.
    # Inputs
    #   grid           Occupancy grid. Read a cell's state (UNKNOWN, FREE, or
    #                  OCCUPIED) with grid.state(cell). Set it with grid.set_state(cell, state).
    #                  For each occupied cell, the grid also keeps a count of scans
    #                  whose free-space segment crossed that cell since its last hit.
    #   crossed_cells  (column, row) indices along the beam centerline within MAP_RANGE_MM
    #                  of the sensor, nearest to farthest. Excludes hit_cell and may be empty.
    #   hit_cell       (column, row) index of the estimated obstacle position, or None
    #                  if the scan has no obstacle hit within the same mapping range.
    # Output
    #   None. The function updates grid in place.

    # Loop over crossed_cells. For each cell, use previous = grid.state(cell)
    # to determine how this scan affects its state.
    #   UNKNOWN: Mark the cell FREE. A cell already marked FREE needs no change.
    #   OCCUPIED: Call grid.increment_scan_count(cell) once. Mark the cell FREE
    #             only when the returned count reaches CLEAR_PASSES.

    # If hit_cell is not None, mark it OCCUPIED and use grid.reset_scan_count(hit_cell)
    # to start its count at zero. Reset the count even if the cell was already occupied.
    for cell in crossed_cells:
        previous = grid.state(cell)
        if previous == UNKNOWN:
            grid.set_state(cell, FREE)
        elif previous == OCCUPIED:
            if grid.increment_scan_count(cell) >= CLEAR_PASSES:
                grid.set_state(cell, FREE)

    if hit_cell is not None:
        grid.set_state(hit_cell, OCCUPIED)
        grid.reset_scan_count(hit_cell)

    #raise NotImplementedError("Copy your completed update_occupancy into occupancy_update.py.")
