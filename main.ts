// Entry point: solves every instance of a set and writes /output/<id>/solution.txt.
//
// The solver is a two-phase search (solver.mjs) run with each of the three
// cube axes as the phase-1 axis, keeping the shortest solution found. The
// search is bounded by a node count per axis, never by the clock, so two
// executions write identical bytes. Nothing is read outside /input and this
// program's own files; nothing is written outside /output.
//
// Usage (local, on the practice set):
//   MAKEFUN_INPUT_DIR=practice/input MAKEFUN_OUTPUT_DIR=out node main.ts
import { mkdirSync, readdirSync, readFileSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';
import { Cube, initTables, solveCubeTurn, checkSolution, moveName } from './solver.mjs';

const I = process.env.MAKEFUN_INPUT_DIR ?? '/input';
const O = process.env.MAKEFUN_OUTPUT_DIR ?? '/output';

// Search budget, in nodes, per whole-cube turn. Three turns of this size take
// about 25 seconds for a set of ten on one CPU, inside the 60-second wall.
const NODES_PER_TURN = 18000000;
// A cheap first-solution pass, only used when the main passes find nothing.
const FIRST_NODES = 1000000;
const TURNS = [0, 1, 2];

initTables();
for (const id of readdirSync(I).sort()) {
  const facelets = readFileSync(join(I, id, 'cube.txt'), 'utf8').trim();
  let best = null;
  const cube = Cube.fromFacelets(facelets);
  if (cube !== null) {
    for (const turn of TURNS) {
      const r = solveCubeTurn(cube, {
        turn,
        nodes: NODES_PER_TURN,
        first: false,
        maxLength: best ? best.length - 1 : 22,
      });
      if (r.moves && (!best || r.moves.length < best.length)) best = r.moves;
    }
    if (best === null || !checkSolution(facelets, best)) {
      // Fallback: a first-solution search, so the instance still gets an
      // answer in the stated format.
      const r = solveCubeTurn(cube, { turn: 0, nodes: FIRST_NODES, first: true });
      best = r.moves && checkSolution(facelets, r.moves) ? r.moves : [];
    }
  }
  mkdirSync(join(O, id), { recursive: true });
  writeFileSync(join(O, id, 'solution.txt'), (best ?? []).map(moveName).join(' ') + '\n');
}
