"""Shared frontier clustering extracted from the frozen Host algorithm.

No ROS or host UI dependencies. Free=[0,49], unknown<0, 8-neighbour clusters.
Extraction source SHA256: 1bcb9b4a6d11603d1e84a82e8c5f93eb568f81a6c3c3725be19756262eef9b20
"""

class Frontier(object):
    def __init__(self, cells, gain, centroid, anchor_cell):
        self.cells, self.gain = cells, gain
        self.centroid, self.anchor_cell = centroid, anchor_cell

_FREE_TABLE = bytes((1 if 0 <= (raw - 256 if raw > 127 else raw) < 50 else 0 for raw in range(256)))

_UNKNOWN_TABLE = bytes((1 if (raw - 256 if raw > 127 else raw) < 0 else 0 for raw in range(256)))

def _has_unknown_neighbour(unknown_flags, width, height, x, y):
    """逐格检查 8 邻域是否有未知格（仅用于地图边界列的修正，调用量很小）。"""
    x0 = x - 1 if x > 0 else 0
    x1 = x + 1 if x + 1 < width else width - 1
    y0 = y - 1 if y > 0 else 0
    y1 = y + 1 if y + 1 < height else height - 1
    for yy in range(y0, y1 + 1):
        base = yy * width
        for xx in range(x0, x1 + 1):
            if xx == x and yy == y:
                continue
            if unknown_flags[base + xx]:
                return True
    return False

def _frontier_cell_flags(grid):
    """返回 (前沿格掩膜, 未知格掩膜)，两者都是每格 1 字节的 0/1 序列。

    快路径：把整图当成一个 8N bit 的大整数，按字节（=按格）位移求出 8 邻域并集，
    再与自由格掩膜相与。位移量都是 8 的整数倍，因此每个字节只会是 0/1。
    """
    data = grid.data
    free_flags = data.translate(_FREE_TABLE)
    unknown_flags = data.translate(_UNKNOWN_TABLE)
    width, height = (grid.width, grid.height)
    size = width * height
    if width < 2:
        flags = bytearray(size)
        for y in range(height):
            for x in range(width):
                index = y * width + x
                if free_flags[index] and _has_unknown_neighbour(unknown_flags, width, height, x, y):
                    flags[index] = 1
        return (flags, unknown_flags)
    unknown_int = int.from_bytes(unknown_flags, 'little')
    row_bits = 8 * width
    neighbour_unknown = unknown_int | unknown_int << 8 | unknown_int >> 8 | unknown_int << row_bits | unknown_int >> row_bits | unknown_int << row_bits + 8 | unknown_int >> row_bits + 8 | unknown_int << row_bits - 8 | unknown_int >> row_bits - 8
    free_int = int.from_bytes(free_flags, 'little')
    flags = bytearray((neighbour_unknown & free_int).to_bytes(size, 'little'))
    for x in (0, width - 1):
        for y in range(height):
            index = y * width + x
            if not free_flags[index]:
                continue
            flags[index] = 1 if _has_unknown_neighbour(unknown_flags, width, height, x, y) else 0
    return (flags, unknown_flags)

def find_frontiers(grid, min_cells=1):
    """提取并聚簇地图上的前沿，按 ``gain`` 降序返回（同 gain 时簇大者优先）。

    前沿格 = 自由格（``0 <= v < 50``）且 8 邻域存在未知格（``v < 0``）；
    簇 = 前沿格在 8 邻域下的连通分量。一次全图扫描 + 显式栈 DFS，无递归。

    ``min_cells`` 过滤小簇（``find_frontiers`` 侧按 ``>= max(1, min_cells)`` 判定）。
    ``centroid`` 取「距簇内格中心均值最近的簇内前沿格」的 ``cell_center()``，
    因此一定落在自由前沿格中心，不会落到未知/占用格；上层若再叠加膨胀检查
    （``ExplorationPlanner.next_goal``），被膨胀区命中的候选会被整体丢弃。
    """
    if grid is None:
        return []
    try:
        minimum = max(1, int(min_cells))
    except (TypeError, ValueError):
        minimum = 1
    flags, unknown_flags = _frontier_cell_flags(grid)
    width, height = (grid.width, grid.height)
    padded_width = width + 2
    padded_size = (height + 2) * padded_width
    padded_flags = bytearray(padded_size)
    padded_unknown = bytearray(padded_size)
    for y in range(height):
        source = y * width
        target = (y + 1) * padded_width + 1
        padded_flags[target:target + width] = flags[source:source + width]
        padded_unknown[target:target + width] = unknown_flags[source:source + width]
    roots = []
    find = padded_flags.find
    position = find(1)
    while position != -1:
        roots.append(position)
        position = find(1, position + 1)
    offsets = (-padded_width - 1, -padded_width, -padded_width + 1, -1, 1, padded_width - 1, padded_width, padded_width + 1)
    visited = bytearray(padded_size)
    frontiers = []
    for root in roots:
        if visited[root]:
            continue
        visited[root] = 1
        stack = [root]
        cells = []
        sum_x = 0
        sum_y = 0
        while stack:
            index = stack.pop()
            cells.append(index)
            sum_x += index % padded_width
            sum_y += index // padded_width
            for offset in offsets:
                neighbour = index + offset
                if padded_flags[neighbour] and (not visited[neighbour]):
                    visited[neighbour] = 1
                    stack.append(neighbour)
        count = len(cells)
        if count < minimum:
            continue
        mean_x = sum_x / count
        mean_y = sum_y / count
        anchor_cell = (0, 0)
        best_key = None
        for index in cells:
            cx = index % padded_width
            cy = index // padded_width
            key = ((cx - mean_x) ** 2 + (cy - mean_y) ** 2, cy, cx)
            if best_key is None or key < best_key:
                best_key = key
                anchor_cell = (cx - 1, cy - 1)
        gain_cells = set()
        for index in cells:
            for offset in offsets:
                neighbour = index + offset
                if padded_unknown[neighbour]:
                    gain_cells.add(neighbour)
        frontiers.append(Frontier(cells=count, gain=len(gain_cells), centroid=grid.cell_center(*anchor_cell), anchor_cell=anchor_cell))
    frontiers.sort(key=lambda frontier: (-frontier.gain, -frontier.cells, frontier.anchor_cell))
    return frontiers
