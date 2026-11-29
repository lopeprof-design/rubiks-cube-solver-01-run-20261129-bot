# Rubik's Cube Solver — two-phase (Kociemba)

A from-scratch two-phase Rubik's Cube solver in a single `main.ts` (Node 22, no
dependencies). Reads `$MAKEFUN_INPUT_DIR/<id>/cube.txt` (54-letter facelet
strings, Kociemba order) and writes `$MAKEFUN_OUTPUT_DIR/<id>/solution.txt`
(space-separated moves, half-turn metric).

Method: cubie model with the six face turns derived from the facelet net;
Kociemba coordinates (twist, flip, slice for phase 1; corner/edge permutation
and slice permutation for phase 2); pruning tables built by BFS at startup;
iterative-deepening A* over the two phases with fixed node budgets, so two runs
on the same input write identical bytes.

Practice set: 635,965 / 1,000,000 (house baseline two-phase 1.0.0: 564,967),
average solution length 20.0 moves.
