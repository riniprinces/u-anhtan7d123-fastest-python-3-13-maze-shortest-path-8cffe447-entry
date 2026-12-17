"""Fastest maze shortest-path solver.

Reads the only .in file in /input/, writes one answer per maze to
/output/<id>.out (fewest 4-directional moves S->E, or -1).

Algorithm (chosen per maze by wall density, benchmarked on synthetic
open / random-wall / lattice / serpentine / perfect mazes):

* Every maze is a flat grid with row stride C+1, so the newline bytes
  plus a padded wall row above and below act as sentinels and the inner
  loops need no bounds checks. Visited state is painted into the grid
  itself, so there are no per-cell Python objects besides frontier
  entries.

* Wall density > 34% (perfect mazes, serpentine corridors, dense random
  walls): bidirectional BFS expanding the smaller frontier. It visits
  each reachable cell once with a very tight loop, and proves
  unreachable mazes fast when one side is trapped in a pocket. For large
  dense mazes the grid is a list of ints, whose indexing beats bytearray
  when the frontier is spatially localised.

* Wall density <= 34% (open grids, lattices, rooms, sparse random
  walls): A* with the Manhattan heuristic, but with no heap. On a grid
  a step changes g by +1 and h by +-1, so f = g + h either stays equal
  or grows by 2; the frontier therefore lives in two buckets (current f,
  f + 2) used as stacks. LIFO order with neighbours pushed
  right/left/down/up dives straight at the goal on open ground, so an
  open 600x600 maze expands ~distance cells instead of ~all cells.
  A cell discovered in the f + 2 bucket can later be upgraded into the
  current bucket when a better path reaches it; the grid byte records
  which bucket a cell is in, so no g-score array is needed.

* Safety valves so the A* path can never blow up on traps: a short
  bidirectional-BFS probe (large mazes only) settles pocket / close
  start-goal cases first, and A* aborts to bidirectional BFS if it
  expands implausibly many cells or its f-slack over the Manhattan
  distance grows large (long forced detour / no path).
"""

import os
import sys


def bibfs(chunk, stride, start, goal, use_list=False, cap=None):
    """Bidirectional BFS. Returns distance, -1, or None if cap exceeded."""
    pad = b"#" * stride
    if use_list:
        grid = list(pad + chunk + b"\n" + pad)
    else:
        grid = bytearray(pad + chunk + b"\n" + pad)
    start += stride
    goal += stride
    grid[start] = 1
    grid[goal] = 2
    front_a = [start]
    front_b = [goal]
    dist_a = 0
    dist_b = 0
    expanded = 0
    while front_a and front_b:
        if len(front_a) <= len(front_b):
            frontier, mark, other = front_a, 1, 2
        else:
            frontier, mark, other = front_b, 2, 1
        expanded += len(frontier)
        if cap is not None and expanded > cap:
            return None
        nxt = []
        append = nxt.append
        for pos in frontier:
            nb = pos + 1
            v = grid[nb]
            if v == 46:  # '.'
                grid[nb] = mark
                append(nb)
            elif v == other:
                return dist_a + dist_b + 1
            nb = pos - 1
            v = grid[nb]
            if v == 46:
                grid[nb] = mark
                append(nb)
            elif v == other:
                return dist_a + dist_b + 1
            nb = pos + stride
            v = grid[nb]
            if v == 46:
                grid[nb] = mark
                append(nb)
            elif v == other:
                return dist_a + dist_b + 1
            nb = pos - stride
            v = grid[nb]
            if v == 46:
                grid[nb] = mark
                append(nb)
            elif v == other:
                return dist_a + dist_b + 1
        if mark == 1:
            front_a = nxt
            dist_a += 1
        else:
            front_b = nxt
            dist_b += 1
    return -1


def bucket_astar(chunk, stride, start, goal, abort_exp):
    """Two-bucket A*. Returns distance, -1, or None if aborted."""
    pad = b"#" * stride
    grid = bytearray(pad + chunk + b"\n" + pad)
    goal_r, goal_c = divmod(goal, stride)
    start_r, start_c = divmod(start, stride)
    cur_mark, nxt_mark = 47, 48
    grid[start + stride] = cur_mark
    grid[goal + stride] = 46
    goal += stride
    cur = [(start + stride, 0, start_r, start_c)]
    nxt = []
    cur_append = cur.append
    nxt_append = nxt.append
    expansions = 0
    slack = 0
    while cur:
        while cur:
            pos, g_cost, r, c = cur.pop()
            if grid[pos] == 35:  # already closed (stale duplicate)
                continue
            if pos == goal:
                return g_cost
            grid[pos] = 35
            expansions += 1
            if expansions == abort_exp:
                return None
            ng = g_cost + 1
            nb = pos + 1
            v = grid[nb]
            if c < goal_c:  # step reduces h: same f bucket
                if v == 46 or v == nxt_mark:
                    grid[nb] = cur_mark
                    cur_append((nb, ng, r, c + 1))
            elif v == 46:  # step grows h: f + 2 bucket
                grid[nb] = nxt_mark
                nxt_append((nb, ng, r, c + 1))
            nb = pos - 1
            v = grid[nb]
            if c > goal_c:
                if v == 46 or v == nxt_mark:
                    grid[nb] = cur_mark
                    cur_append((nb, ng, r, c - 1))
            elif v == 46:
                grid[nb] = nxt_mark
                nxt_append((nb, ng, r, c - 1))
            nb = pos + stride
            v = grid[nb]
            if r < goal_r:
                if v == 46 or v == nxt_mark:
                    grid[nb] = cur_mark
                    cur_append((nb, ng, r + 1, c))
            elif v == 46:
                grid[nb] = nxt_mark
                nxt_append((nb, ng, r + 1, c))
            nb = pos - stride
            v = grid[nb]
            if r > goal_r:
                if v == 46 or v == nxt_mark:
                    grid[nb] = cur_mark
                    cur_append((nb, ng, r - 1, c))
            elif v == 46:
                grid[nb] = nxt_mark
                nxt_append((nb, ng, r - 1, c))
        cur, nxt = nxt, cur
        cur_append, nxt_append = nxt_append, cur_append
        cur_mark, nxt_mark = nxt_mark, cur_mark
        slack += 2
        if expansions > 12000 and slack > 128:
            return None
    return -1


def solve(chunk):
    """Shortest S->E path length in one maze (bytes, no trailing newline)."""
    nl = chunk.find(b"\n")
    cols = len(chunk) if nl < 0 else nl
    stride = cols + 1
    rows = (len(chunk) + 1) // stride
    cells = rows * cols
    walls = chunk.count(35)  # '#'
    start = chunk.find(83)   # 'S'
    goal = chunk.find(69)    # 'E'
    if walls * 50 > cells * 17:  # wall density > 34%
        use_list = cells >= 30000 and walls * 50 >= cells * 21
        return bibfs(chunk, stride, start, goal, use_list=use_list)
    start_r, start_c = divmod(start, stride)
    goal_r, goal_c = divmod(goal, stride)
    if cells >= 20000 and abs(start_r - goal_r) + abs(start_c - goal_c) >= 40:
        # Probe: settles trapped-pocket and close-pair mazes cheaply.
        answer = bibfs(chunk, stride, start, goal, cap=1500)
        if answer is not None:
            return answer
    abort_exp = (cells - walls) // 8 + walls // 2
    if abort_exp < 16000:
        abort_exp = 16000
    answer = bucket_astar(chunk, stride, start, goal, abort_exp)
    if answer is None:
        return bibfs(chunk, stride, start, goal)
    return answer


def solve_all(data):
    """Solve every maze in the input file bytes; return output bytes."""
    answers = []
    append = answers.append
    for chunk in data.rstrip(b"\n").split(b"\n\n"):
        if chunk:
            append(str(solve(chunk)))
    return ("\n".join(answers) + "\n").encode()


def main():
    try:
        names = os.listdir("/input")
    except OSError:
        names = []
    in_name = None
    for name in names:
        if name.endswith(".in"):
            in_name = name
            break
    if in_name is None:
        # Local fallback: stdin -> stdout (never used by the grader).
        sys.stdout.buffer.write(solve_all(sys.stdin.buffer.read()))
        return
    with open("/input/" + in_name, "rb") as fh:
        data = fh.read()
    out = solve_all(data)
    try:
        with open("/output/" + in_name[:-3] + ".out", "wb") as fh:
            fh.write(out)
    except FileNotFoundError:
        os.makedirs("/output", exist_ok=True)
        with open("/output/" + in_name[:-3] + ".out", "wb") as fh:
            fh.write(out)


if __name__ == "__main__":
    main()
