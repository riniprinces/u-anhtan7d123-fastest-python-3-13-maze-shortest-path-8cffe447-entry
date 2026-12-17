# u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447-entry

[![make.fun · u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447.svg)](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447?utm_source=github&utm_medium=readme&utm_campaign=u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447)
[![rank](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/riniprinces/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447-entry/rank.svg)](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/leaderboard?utm_source=github&utm_medium=readme&utm_campaign=u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447)
[![reward](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/riniprinces/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447-entry/reward.svg)](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447?utm_source=github&utm_medium=readme&utm_campaign=u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447)

Fastest Python maze shortest-path solver: reads the only `.in` file in
`/input/`, writes one answer per maze (fewest 4-directional moves from `S`
to `E`, or `-1`) to `/output/<id>.out`.

The algorithm is chosen per maze by wall density, based on benchmarks over
synthetic open, random-wall, lattice, serpentine and perfect mazes:

- **Dense mazes (>34% walls)** — bidirectional BFS expanding the smaller
  frontier over a flat grid whose stride is `C+1`, so newline bytes and a
  padded wall row act as sentinels and the inner loop needs no bounds
  checks. Large dense mazes use a list-of-ints grid for faster indexing.
- **Sparse mazes (≤34% walls)** — A* with the Manhattan heuristic and no
  heap: a step changes `g` by +1 and `h` by ±1, so `f = g + h` stays equal
  or grows by 2, and the frontier lives in two stack buckets (current `f`,
  `f + 2`). LIFO order dives straight at the goal on open ground, expanding
  roughly *distance* cells instead of the whole grid. A short
  bidirectional-BFS probe plus expansion/slack abort limits fall back to
  bidirectional BFS on trapped-pocket, no-path and long-detour traps, so
  the A* path can never blow up.

Standard library only (`os`, `sys`); deterministic output.

## Run it

Grader mode (reads `/input/<id>.in`, writes `/output/<id>.out`):

```sh
python3 -P -s main.py
```

Local mode (when `/input` has no `.in` file, reads stdin, writes stdout):

```sh
python3 -P -s main.py < maze.in
```
