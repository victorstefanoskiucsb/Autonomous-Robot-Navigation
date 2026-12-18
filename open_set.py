# Priority queue for A* on the planning grid.
from array import array


class OpenSet:
    # A* priority queue. Each open cell occurs once; its priority is f = g + h.
    def __init__(self, size, g):
        # size is the number of planning cells. g is the replanner’s array of path costs
        # in grid steps. Allocate space once so each subsequent search can reuse it.
        self.cells = array('i', [0] * size)        # The first count entries are open.
        self.priority = array('i', [-1] * size)    # Negative means absent from the open set.
        self.g = g                                # Used to break ties on f.
        self.selections = None                    # Virtual Monitor may record removals in order.
        self.count = 0
        self.before_clear = None

    def clear(self):
        # Remove remaining open cells from the previous search without rebuilding the arrays.
        if self.before_clear is not None:
            self.before_clear()
        for i in range(self.count):
            self.priority[self.cells[i]] = -1
        self.count = 0

    def insert_or_update(self, cell, priority):
        # Give planning cell index cell the supplied f value in grid steps. Insert it
        # if it is absent, or change its existing priority. Returns None.
        if self.priority[cell] < 0:
            self.cells[self.count] = cell
            self.count += 1
        self.priority[cell] = priority

    def remove_lowest_priority(self):
        # Return and remove the index of a cell with minimum f. The caller checks
        # count first. Among ties prefer larger g, hence smaller h.
        best = 0
        selected = self.cells[best]
        for i in range(1, self.count):
            cell = self.cells[i]
            if (self.priority[cell] < self.priority[selected] or
                    (self.priority[cell] == self.priority[selected] and self.g[cell] > self.g[selected])):
                best, selected = i, cell
        self.count -= 1
        self.cells[best] = self.cells[self.count]
        self.priority[selected] = -1
        if self.selections is not None:
            self.selections.append(selected)
        return selected
