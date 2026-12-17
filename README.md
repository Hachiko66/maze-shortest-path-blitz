[![make.fun · u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447.svg)](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447?utm_source=github&utm_medium=readme&utm_campaign=u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447)
[![rank](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/Hachiko66/maze-shortest-path-blitz/rank.svg)](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/leaderboard?utm_source=github&utm_medium=readme&utm_campaign=u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447)
[![reward](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/Hachiko66/maze-shortest-path-blitz/reward.svg)](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447?utm_source=github&utm_medium=readme&utm_campaign=u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447)

# Maze Shortest-Path Blitz

Python 3.13 entry for the make.fun speed bounty "Fastest Python 3.13
Maze Shortest-Path Solver". Reads the mazes in `/input`, writes one
shortest-path length (or -1) per maze to `/output`.

No single solver wins every maze shape: bit-parallel BFS over the
whole grid as one big integer is very fast when the path is short
relative to the grid but explodes on long corridors; a bucket A*
(Dial, two stacks) is near-linear on open and random grids but slow
in perfect mazes and rooms; bidirectional cell BFS is the robust
fallback for corridors. So each maze is routed by density, shape and
wall structure to the solver that measured fastest for that shape,
with expansion budgets and step caps so a mis-routed maze falls back
instead of timing out.
