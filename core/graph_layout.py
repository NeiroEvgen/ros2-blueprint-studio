"""
Layered layout for a graph that may have cycles (ROS graphs often do).

NodeGraph.auto_layout_nodes is not used: on a graph with no start node it returns with its undo
macro still open. Pure logic: no Qt.
"""
from typing import Dict, List, Tuple

DEFAULT_WIDTH = 360
DEFAULT_HEIGHT = 100
COLUMN_GAP = 120
ROW_GAP = 40
ISOLATED_COLUMNS = 4


def _forward_edges(ids, edges):
    """The edges without those that close a cycle, found by depth-first search."""
    out = {i: [] for i in ids}
    incoming = {i: 0 for i in ids}
    for a, b in edges:
        if a != b:
            out[a].append(b)
            incoming[b] += 1
    state, forward = {}, []
    # start from nodes without inputs, so that a chain reads left to right
    for start in sorted(ids, key=lambda i: (incoming[i] > 0, ids.index(i))):
        if start in state:
            continue
        state[start] = 1
        stack = [(start, iter(out[start]))]
        while stack:
            node, children = stack[-1]
            for child in children:
                if child not in state:
                    forward.append((node, child))
                    state[child] = 1
                    stack.append((child, iter(out[child])))
                    break
                if state[child] == 2:
                    forward.append((node, child))
            else:
                state[node] = 2
                stack.pop()
    return forward


def layered(ids: List[str], edges: List[Tuple[str, str]], heights: Dict[str, float],
            widths: Dict[str, float] = None) -> Dict[str, Tuple[float, float]]:
    """{id: (x, y)}. Connected nodes in columns left to right, nodes without wires in a grid below."""
    widths = widths or {}
    width_of = lambda node: widths.get(node, DEFAULT_WIDTH)
    height_of = lambda node: heights.get(node, DEFAULT_HEIGHT)
    ids = list(dict.fromkeys(ids))
    edges = [(a, b) for a, b in edges if a in ids and b in ids and a != b]
    touched = {x for edge in edges for x in edge}
    connected = [i for i in ids if i in touched]
    isolated = [i for i in ids if i not in touched]

    forward = _forward_edges(connected, edges)
    predecessors = {i: [] for i in connected}
    pending = {i: 0 for i in connected}
    successors = {i: [] for i in connected}
    for a, b in forward:
        predecessors[b].append(a)
        successors[a].append(b)
        pending[b] += 1

    rank = {i: 0 for i in connected}
    ready = [i for i in connected if pending[i] == 0]
    while ready:
        node = ready.pop()
        for child in successors[node]:
            rank[child] = max(rank[child], rank[node] + 1)
            pending[child] -= 1
            if pending[child] == 0:
                ready.append(child)

    columns: Dict[int, List[str]] = {}
    for node in connected:
        columns.setdefault(rank[node], []).append(node)

    # fewer crossings: each node sits near the middle of the nodes feeding it
    order: Dict[str, float] = {}
    for r in sorted(columns):
        def weight(node):
            sources = [order[p] for p in predecessors[node] if p in order]
            return sum(sources) / len(sources) if sources else connected.index(node)
        columns[r].sort(key=weight)
        for position, node in enumerate(columns[r]):
            order[node] = position

    positions: Dict[str, Tuple[float, float]] = {}
    bottom = x = 0.0
    for r in sorted(columns):
        y = 0.0
        for node in columns[r]:
            positions[node] = (x, y)
            y += height_of(node) + ROW_GAP
        bottom = max(bottom, y)
        x += max(width_of(node) for node in columns[r]) + COLUMN_GAP

    # each grid column is as wide as its widest node, each row as tall as its tallest
    grid_x = [0.0]
    for c in range(ISOLATED_COLUMNS):
        members = isolated[c::ISOLATED_COLUMNS]
        grid_x.append(grid_x[-1] + max(map(width_of, members), default=0) + COLUMN_GAP)
    y = bottom + (ROW_GAP * 2 if connected else 0)
    for start in range(0, len(isolated), ISOLATED_COLUMNS):
        row = isolated[start:start + ISOLATED_COLUMNS]
        for c, node in enumerate(row):
            positions[node] = (grid_x[c], y)
        y += max(map(height_of, row)) + ROW_GAP
    return positions
