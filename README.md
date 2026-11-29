# Rubik's Cube Solver — make.fun entry

[![make.fun](https://make.fun/badge/rubiks-cube-solver-01-run-20261129.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261129)
[![rank](https://make.fun/badge/rubiks-cube-solver-01-run-20261129/firlifirrizqi/rubiks-cube-solver-makefun/rank.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261129)
[![reward](https://make.fun/badge/rubiks-cube-solver-01-run-20261129/firlifirrizqi/rubiks-cube-solver-makefun/reward.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261129)

A Rubik's Cube solver for the make.fun bounty
"Build the best Rubik's Cube solver" (`rubiks-cube-solver-01-run-20261129`).
One program, `main.ts`, reads each scrambled cube (`/input/<id>/cube.txt`, the
54-letter Kociemba facelet string) and writes a short solving move string to
`/output/<id>/solution.txt`, for all ten cubes in a single run.

## Algorithm

My own implementation of Herbert Kociemba's two-phase algorithm, written from
scratch in this session — no solver code is copied from anywhere.

* **Cube model from 3D geometry.** Every facelet is a cubie position
  (x, y, z) with an outward normal; every face turn is a 90° rotation of the
  positions on that face. The six basic turns are derived from that model as
  cubie permutations (cp/co/ep/eo), and the 18 moves by composing them.
* **Phase 1** reaches the subgroup G1 = ⟨U, D, R2, F2, L2, B2⟩ (corners and
  edges oriented, the four slice edges in the slice), guided by three pruning
  tables built at startup by breadth-first search: corner-twist × slice,
  edge-flip × slice, and corner-twist × edge-flip. The third table shrinks the
  phase-1 search tree about 3.4×.
* **Phase 2** solves inside G1, guided by two pruning tables: corner
  permutation × slice permutation, and UD-edge permutation × slice permutation.
* **Search** is iterative-deepening A* over phase-1 depth, trying the shortest
  phase-2 completion for each phase-1 path and keeping the best solution found
  within a fixed node budget. The budget is counted in search nodes, never in
  wall-clock time, so two runs write byte-identical outputs.
* **Four orientations.** Each cube is also solved after whole-cube quarter
  turns about the x, y and z axes (colours relabelled so the centres match
  again) and the shortest of the four solutions is kept — the two-phase search
  explores a different tree in each orientation. Every kept solution is
  verified against the original cube before it is written.

All tables are generated at runtime from the compact move definitions, so the
whole repository is a single 24 KiB source file. Node 22 standard library
only, no network, no clock reads, no environment reads as a source of
variation. Total budget: 4 orientations × 6,000,000 search nodes per cube.

## Practice-set results

Measured locally with the kit's own scorer on the practice set (10 cubes,
pars 14–16), Node 24 on this machine; two runs, byte-identical outputs:

| cube | scramble | par | moves | points |
|------|----------|-----|-------|--------|
| i001 | 16 | 14 | 16 | 812.5 |
| i002 | 17 | 15 | 19 | 698.6 |
| i003 | 16 | 14 | 20 | 592.0 |
| i004 | 16 | 14 | 20 | 592.0 |
| i005 | 18 | 16 | 17 | 908.7 |
| i006 | 16 | 14 | 20 | 592.0 |
| i007 | 16 | 14 | 20 | 592.0 |
| i008 | 17 | 15 | 19 | 698.6 |
| i009 | 18 | 16 | 20 | 712.0 |
| i010 | 17 | 15 | 20 | 650.0 |

**Total score: 684,838 / 1,000,000** (mean 19.3 moves per cube), all 10 cubes
solved, `passed: 1`, `answered: 10`. Runtime ≈ 18 s for the whole set
(wall limit 60 s). Repository size: 25,235 bytes (limit 1 MiB).

For comparison, the house baseline (make.fun's two-phase 1.0.0) scores
**564,967** on the same practice set (21–22 moves per cube) — this entry beats
it by **119,871 points**.

## Run it

```sh
MAKEFUN_INPUT_DIR=practice/input MAKEFUN_OUTPUT_DIR=out node main.ts
```

## Licence

MIT — see `LICENSE`.
