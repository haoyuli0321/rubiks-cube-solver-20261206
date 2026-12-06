# Rubik's Cube solver

A two-phase solver for the 3x3x3 cube, developed by our team. It reads one
scrambled cube per instance (`/input/<id>/cube.txt`, a 54-letter facelet
string) and writes the shortest solution it finds (`/output/<id>/solution.txt`,
moves in the half-turn metric, e.g. `U R2 F'`).

## How it works

- `solver.mjs` implements Kociemba's two-phase algorithm from scratch: the
  cube is modelled by its cubies, and the six face turns are derived from the
  3D geometry of the 54 facelets rather than copied from a table. Move tables
  and pruning tables for the twist, flip, slice and permutation coordinates
  are built at start-up by breadth-first search.
- Phase 1 drives the cube into the subgroup `<U, D, R2, F2, L2, B2>` by
  iterative deepening; phase 2 finishes inside that subgroup.
- The search is run with each of the three cube axes as the phase-1 axis
  (the cube is turned, solved, and the moves mapped back), keeping the
  shortest solution found.
- The search is bounded by a fixed node count per axis, never by the clock,
  so two runs write identical bytes.

## Run

```
node main.ts            # reads /input, writes /output
```

Local check on the practice set (about 26 seconds for ten cubes):

```
MAKEFUN_INPUT_DIR=practice/input MAKEFUN_OUTPUT_DIR=out node main.ts
```

## Files

- `main.ts` — entry point: reads the set, solves every instance, writes the answers.
- `solver.mjs` — the solver: cube model, coordinate tables, two-phase search.
- `LICENSE` — MIT.
