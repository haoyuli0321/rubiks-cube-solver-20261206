// solver.mjs — a two-phase Rubik's Cube solver (Kociemba's algorithm), written
// from scratch for this entry.
//
// Structure of the program:
//   1. The cube is modelled by its cubies (corners + edges). The six face
//      turns are not copied from any table: each is derived from the 3D
//      geometry of the 54 facelets (a clockwise turn is a -90 degree rotation
//      about the face's outward normal), applied to the solved cube.
//   2. The search works on Kociemba coordinates: corner twist, edge flip,
//      the slice (which positions the FR/FL/BL/BR edges sit in), and the
//      permutations of the URF..DLF corners and UR..DF edges. Move tables and
//      pruning tables for those coordinates are built at start-up by
//      breadth-first search.
//   3. Phase 1 drives the cube into the subgroup <U, D, R2, F2, L2, B2> by
//      iterative deepening; phase 2 finishes inside that subgroup. The search
//      keeps the shortest solution it finds and is bounded by a node count,
//      never by the clock, so two runs write identical bytes.
//
// The input format (54-letter facelet string, faces U R F D L B) and the move
// notation (U, U2, U', ...) are the competition's own definitions.

export const FACES = 'URFDLB';
export const moveName = (m) => FACES[(m / 3) | 0] + ['', '2', "'"][m % 3];

// ---------------------------------------------------------------- utilities

const FACT = [1, 1, 2, 6, 24, 120, 720, 5040, 40320, 362880, 3628800, 39916800, 479001600];

function Cnk(n, k) {
  if (k < 0 || k > n) return 0;
  if (k > n - k) k = n - k;
  let s = 1;
  for (let i = 0; i < k; i++) s = (s * (n - i)) / (i + 1);
  return s;
}

// ------------------------------------------------------- facelet 3D geometry

// Facelet positions, read off the net: U's top row is the back row, D's top
// row is the front row, F at the bottom of U's picture and at the top of D's.
function faceletPos(face, r, c) {
  switch (face) {
    case 0: return [c - 1, 1, r - 1]; // U
    case 1: return [1, 1 - r, 1 - c]; // R
    case 2: return [c - 1, 1 - r, 1]; // F
    case 3: return [c - 1, -1, 1 - r]; // D
    case 4: return [-1, 1 - r, c - 1]; // L
    default: return [1 - c, 1 - r, -1]; // B
  }
}
const NORMALS = [[0, 1, 0], [1, 0, 0], [0, 0, 1], [0, -1, 0], [-1, 0, 0], [0, 0, -1]];

// A clockwise turn seen from outside the face is a -90 degree rotation about
// the face's outward normal (right-hand rule about that axis).
const ROT = [
  (v) => [-v[2], v[1], v[0]], // U, about +y
  (v) => [v[0], v[2], -v[1]], // R, about +x
  (v) => [v[1], -v[0], v[2]], // F, about +z
  (v) => [v[2], v[1], -v[0]], // D, about -y
  (v) => [v[0], -v[2], v[1]], // L, about -x
  (v) => [-v[1], v[0], v[2]], // B, about -z
];

const POS = [];
const NOR = [];
for (let f = 0; f < 6; f++) {
  for (let r = 0; r < 3; r++) {
    for (let c = 0; c < 3; c++) {
      POS.push(faceletPos(f, r, c));
      NOR.push(NORMALS[f]);
    }
  }
}
const indexByPosNormal = new Map();
for (let i = 0; i < 54; i++) indexByPosNormal.set(POS[i].join(',') + '|' + NOR[i].join(','), i);

// TURN_PERM[f][i] = where the facelet at i moves under a clockwise turn of f.
const TURN_PERM = [];
for (let f = 0; f < 6; f++) {
  const perm = new Int32Array(54);
  for (let i = 0; i < 54; i++) {
    let dest = i;
    if (POS[i][0] * NORMALS[f][0] + POS[i][1] * NORMALS[f][1] + POS[i][2] * NORMALS[f][2] === 1) {
      const np = ROT[f](POS[i]);
      const nn = ROT[f](NOR[i]);
      dest = indexByPosNormal.get(np.join(',') + '|' + nn.join(','));
    }
    perm[i] = dest;
  }
  TURN_PERM.push(perm);
}

// ------------------------------------------------------------- cubie model

// Which facelets belong to each corner / edge position, in Kociemba's order.
const CORNER_FACELET = [
  [8, 9, 20], [6, 18, 38], [0, 36, 47], [2, 45, 11],
  [29, 26, 15], [27, 44, 24], [33, 53, 42], [35, 17, 51],
];
const EDGE_FACELET = [
  [5, 10], [7, 19], [3, 37], [1, 46], [32, 16], [28, 25],
  [30, 43], [34, 52], [23, 12], [21, 41], [50, 39], [48, 14],
];
const CORNER_COLOR = ['URF', 'UFL', 'ULB', 'UBR', 'DFR', 'DLF', 'DBL', 'DRB'];
const EDGE_COLOR = ['UR', 'UF', 'UL', 'UB', 'DR', 'DF', 'DL', 'DB', 'FR', 'FL', 'BL', 'BR'];

class Cube {
  constructor() {
    this.cp = [0, 1, 2, 3, 4, 5, 6, 7];
    this.co = [0, 0, 0, 0, 0, 0, 0, 0];
    this.ep = [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11];
    this.eo = [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0];
  }

  isSolved() {
    for (let i = 0; i < 8; i++) if (this.cp[i] !== i || this.co[i] !== 0) return false;
    for (let i = 0; i < 12; i++) if (this.ep[i] !== i || this.eo[i] !== 0) return false;
    return true;
  }

  toFacelets() {
    const out = new Array(54);
    for (let i = 0; i < 6; i++) out[9 * i + 4] = FACES[i];
    for (let i = 0; i < 8; i++) {
      for (let n = 0; n < 3; n++) out[CORNER_FACELET[i][(n + this.co[i]) % 3]] = CORNER_COLOR[this.cp[i]][n];
    }
    for (let i = 0; i < 12; i++) {
      for (let n = 0; n < 2; n++) out[EDGE_FACELET[i][(n + this.eo[i]) % 2]] = EDGE_COLOR[this.ep[i]][n];
    }
    return out.join('');
  }

  static fromFacelets(s) {
    if (typeof s !== 'string' || !/^[URFDLB]{54}$/.test(s)) return null;
    for (let i = 0; i < 6; i++) if (s[9 * i + 4] !== FACES[i]) return null;
    const c = new Cube();
    const seenC = new Set();
    for (let i = 0; i < 8; i++) {
      let ori = 0;
      while (ori < 3 && s[CORNER_FACELET[i][ori]] !== 'U' && s[CORNER_FACELET[i][ori]] !== 'D') ori++;
      if (ori === 3) return null;
      const col1 = s[CORNER_FACELET[i][(ori + 1) % 3]];
      const col2 = s[CORNER_FACELET[i][(ori + 2) % 3]];
      const j = CORNER_COLOR.findIndex(
        (cc) => cc[0] === s[CORNER_FACELET[i][ori]] && cc[1] === col1 && cc[2] === col2);
      if (j < 0 || seenC.has(j)) return null;
      seenC.add(j);
      c.cp[i] = j;
      c.co[i] = ori;
    }
    const seenE = new Set();
    for (let i = 0; i < 12; i++) {
      const a = s[EDGE_FACELET[i][0]];
      const b = s[EDGE_FACELET[i][1]];
      let j = EDGE_COLOR.findIndex((ec) => ec[0] === a && ec[1] === b);
      let o = 0;
      if (j < 0) {
        j = EDGE_COLOR.findIndex((ec) => ec[0] === b && ec[1] === a);
        o = 1;
      }
      if (j < 0 || seenE.has(j)) return null;
      seenE.add(j);
      c.ep[i] = j;
      c.eo[i] = o;
    }
    if (c.toFacelets() !== s) return null;
    return c;
  }
}

// The six quarter turns, as cubie permutations: turn the solved cube's
// facelets and read the cubie state back. A move applied to a cube C puts at
// position `to` the cubie that was at move.cp[to], twisted by move.co[to]
// (and the same for edges), so the move's own arrays are exactly that state.
function deriveBasicMoves() {
  const moves = [];
  const solved = new Cube();
  const fl = solved.toFacelets();
  for (let f = 0; f < 6; f++) {
    const out = new Array(54);
    for (let i = 0; i < 54; i++) out[TURN_PERM[f][i]] = fl[i];
    const after = Cube.fromFacelets(out.join(''));
    if (after === null) throw new Error('facelet geometry does not name a cube');
    moves.push({ cp: after.cp, co: after.co, ep: after.ep, eo: after.eo });
  }
  return moves;
}

const BASIC = deriveBasicMoves();

/** Applies one quarter turn of face f to cube c, in place. */
function applyBasic(c, f) {
  const mv = BASIC[f];
  const ncp = new Array(8);
  const nco = new Array(8);
  const nep = new Array(12);
  const neo = new Array(12);
  for (let i = 0; i < 8; i++) {
    const s = mv.cp[i];
    ncp[i] = c.cp[s];
    nco[i] = (c.co[s] + mv.co[i]) % 3;
  }
  for (let i = 0; i < 12; i++) {
    const s = mv.ep[i];
    nep[i] = c.ep[s];
    neo[i] = (c.eo[s] + mv.eo[i]) % 2;
  }
  c.cp = ncp;
  c.co = nco;
  c.ep = nep;
  c.eo = neo;
  return c;
}

/** Applies move number m (face x 3 + power) to cube c, in place. */
export function applyMove(c, m) {
  const f = (m / 3) | 0;
  const times = (m % 3) + 1;
  for (let k = 0; k < times; k++) applyBasic(c, f);
  return c;
}

// ------------------------------------------------------------ coordinates

// Permutation index of a tracked subset of cubies among n positions, by the
// combinadic: index = comb * k! + perm, where comb counts the chosen
// positions and perm is the Lehmer code of the tracked cubies in increasing
// position order, so the solved cube always has index 0. With fromEnd the
// positions are counted from the end (comb = sum of C(n-1-p_i, k-i) over the
// positions p_0 < p_1 < ...), which is how the slice-edge coordinate stays
// small (0..23) once the cube is inside phase 2's subgroup.
function permIndexGet(perm, tracked, n, fromEnd) {
  const k = tracked.length;
  const set = new Set(tracked);
  let comb = 0;
  let seq;
  if (!fromEnd) {
    const pos = [];
    seq = [];
    for (let i = 0; i < n; i++) {
      if (set.has(perm[i])) {
        pos.push(i);
        seq.push(perm[i]);
      }
    }
    for (let i = 0; i < k; i++) comb += Cnk(pos[i], i + 1);
  } else {
    // Scan from the end, recording the cubies in increasing position order:
    // the first cubie found (at the highest position) belongs last.
    seq = new Array(k);
    let x = 0;
    for (let j = n - 1; j >= 0; j--) {
      if (set.has(perm[j])) {
        comb += Cnk(n - 1 - j, x + 1);
        seq[k - 1 - x] = perm[j];
        x++;
      }
    }
  }
  let p = 0;
  const rem = tracked.slice();
  for (let i = 0; i < k; i++) {
    const r = rem.indexOf(seq[i]);
    p = p * (k - i) + r;
    rem.splice(r, 1);
  }
  return comb * FACT[k] + p;
}

function permIndexSet(index, tracked, n, fromEnd, out) {
  const k = tracked.length;
  const fk = FACT[k];
  let comb = (index / fk) | 0;
  let p = index % fk;
  const seq = [];
  const rem = tracked.slice();
  for (let i = 0; i < k; i++) {
    const f = FACT[k - 1 - i];
    const r = (p / f) | 0;
    p -= r * f;
    seq.push(rem[r]);
    rem.splice(r, 1);
  }
  // Decode the combination into positions, in increasing position order.
  const pos = new Array(k);
  let c = comb;
  if (!fromEnd) {
    let maxP = n - 1;
    for (let i = k - 1; i >= 0; i--) {
      let pp = i;
      for (let cand = i; cand <= maxP; cand++) {
        if (Cnk(cand, i + 1) <= c) pp = cand;
        else break;
      }
      pos[i] = pp;
      c -= Cnk(pp, i + 1);
      maxP = pp - 1;
    }
  } else {
    // comb = sum of C(n-1-p_i, k-i): the i-th position's distance from the
    // end is the largest r below the previous one with C(r, k-i) <= rest.
    let prev = n;
    for (let i = 0; i < k; i++) {
      let rr = k - 1 - i;
      for (let cand = k - 1 - i; cand < prev; cand++) {
        if (Cnk(cand, k - i) <= c) rr = cand;
        else break;
      }
      pos[i] = n - 1 - rr;
      c -= Cnk(rr, k - i);
      prev = rr;
    }
  }
  const used = new Uint8Array(n);
  for (let i = 0; i < k; i++) {
    out[pos[i]] = seq[i];
    used[pos[i]] = 1;
  }
  for (let i = 0; i < n; i++) if (!used[i]) out[i] = -1;
  return out;
}

const COORD = {
  twist: {
    get(c) {
      let v = 0;
      for (let i = 0; i < 7; i++) v = 3 * v + c.co[i];
      return v;
    },
    set(c, v) {
      let s = 0;
      for (let i = 6; i >= 0; i--) {
        c.co[i] = v % 3;
        s += c.co[i];
        v = (v / 3) | 0;
      }
      c.co[7] = (3 - (s % 3)) % 3;
    },
  },
  flip: {
    get(c) {
      let v = 0;
      for (let i = 0; i < 11; i++) v = 2 * v + c.eo[i];
      return v;
    },
    set(c, v) {
      let s = 0;
      for (let i = 10; i >= 0; i--) {
        c.eo[i] = v % 2;
        s += c.eo[i];
        v = (v / 2) | 0;
      }
      c.eo[11] = (2 - (s % 2)) % 2;
    },
  },
  // FRtoBR: the four slice edges FR, FL, BL, BR among the 12 edge positions,
  // counted from the end, so inside phase 2's subgroup it is just their
  // permutation within the slice (0..23).
  FRtoBR: {
    get(c) { return permIndexGet(c.ep, [8, 9, 10, 11], 12, true); },
    set(c, v) { permIndexSet(v, [8, 9, 10, 11], 12, true, c.ep); },
  },
  // URFtoDLF: corners URF..DLF among the 8 corner positions.
  URFtoDLF: {
    get(c) { return permIndexGet(c.cp, [0, 1, 2, 3, 4, 5], 8, false); },
    set(c, v) { permIndexSet(v, [0, 1, 2, 3, 4, 5], 8, false, c.cp); },
  },
  // URtoDF: edges UR..DF among the 12 edge positions (only meaningful inside
  // phase 2's subgroup, where the slice edges sit in the slice and these six
  // sit in the other eight positions — but the index counts all twelve, so
  // move-table entries for moves that leave the subgroup stay well defined).
  URtoDF: {
    get(c) { return permIndexGet(c.ep, [0, 1, 2, 3, 4, 5], 12, false); },
    set(c, v) { permIndexSet(v, [0, 1, 2, 3, 4, 5], 12, false, c.ep); },
  },
  URtoUL: {
    get(c) { return permIndexGet(c.ep, [0, 1, 2], 12, false); },
    set(c, v) { permIndexSet(v, [0, 1, 2], 12, false, c.ep); },
  },
  UBtoDF: {
    get(c) { return permIndexGet(c.ep, [3, 4, 5], 12, false); },
    set(c, v) { permIndexSet(v, [3, 4, 5], 12, false, c.ep); },
  },
};

function cornerParity(c) {
  let s = 0;
  for (let i = 7; i >= 1; i--) {
    for (let j = i - 1; j >= 0; j--) if (c.cp[j] > c.cp[i]) s++;
  }
  return s % 2;
}

// ------------------------------------------------------------------ tables

const N_TWIST = 2187;
const N_FLIP = 2048;
const N_FRtoBR = 11880;
const N_SLICE = 495;
const N_SUB = 24;
const N_URFtoDLF = 20160;
const N_URtoDF = 20160;

/** Phase 2's moves: U, U2, U', R2, F2, D, D2, D', L2, B2. */
const MOVES2 = [0, 1, 2, 4, 7, 9, 10, 11, 13, 16];

/**
 * Moves allowed after a move of face `last` (6 = none yet): never the same
 * face twice running, and two opposite faces only in the order U D, R L, F B
 * (the two orders name the same cube, so one of them is dropped).
 */
function nextMoves(moves, last) {
  const out = [];
  for (const m of moves) {
    const f = (m / 3) | 0;
    if (last === 6 || (f !== last && f !== last - 3)) out.push(m);
  }
  return out;
}
const ALL_MOVES = Array.from({ length: 18 }, (_, m) => m);
const NEXT1 = Array.from({ length: 7 }, (_, last) => nextMoves(ALL_MOVES, last));
const NEXT2 = Array.from({ length: 7 }, (_, last) => nextMoves(MOVES2, last));
const IN_MOVES2 = new Uint8Array(18);
for (const m of MOVES2) IN_MOVES2[m] = 1;

let T = null;

function buildMoveTable(name, size) {
  const table = new Int32Array(size * 18);
  for (let i = 0; i < size; i++) {
    const c = new Cube();
    COORD[name].set(c, i);
    for (let f = 0; f < 6; f++) {
      for (let p = 0; p < 3; p++) {
        applyBasic(c, f);
        table[i * 18 + f * 3 + p] = COORD[name].get(c);
      }
      applyBasic(c, f); // fourth quarter turn restores the cube
    }
  }
  return table;
}

function buildMerge() {
  const merge = new Int32Array(336 * 336).fill(-1);
  for (let x = 0; x < 336; x++) {
    for (let y = 0; y < 336; y++) {
      const a = new Cube();
      const b = new Cube();
      COORD.URtoUL.set(a, x);
      COORD.UBtoDF.set(b, y);
      const ep = new Array(12).fill(-1);
      let ok = true;
      for (let i = 0; i < 12; i++) {
        if (a.ep[i] !== -1) {
          if (b.ep[i] !== -1) {
            ok = false;
            break;
          }
          ep[i] = a.ep[i];
        } else if (b.ep[i] !== -1) {
          ep[i] = b.ep[i];
        }
      }
      if (!ok) continue;
      const c = new Cube();
      c.ep = ep;
      merge[x * 336 + y] = COORD.URtoDF.get(c);
    }
  }
  return merge;
}

// Breadth-first pruning table over a projected state space.
function buildPruning(size, moves, next) {
  const table = new Uint8Array(size).fill(255);
  table[0] = 0;
  const q = new Int32Array(size);
  let head = 0;
  let tail = 1;
  q[0] = 0;
  while (head < tail) {
    const i = q[head++];
    const d = table[i] + 1;
    for (const m of moves) {
      const j = next(i, m);
      if (j >= 0 && j < size && table[j] === 255) {
        table[j] = d;
        q[tail++] = j;
      }
    }
  }
  return table;
}

export function initTables() {
  if (T) return T;
  const twist = buildMoveTable('twist', N_TWIST);
  const flip = buildMoveTable('flip', N_FLIP);
  const frtoBr = buildMoveTable('FRtoBR', N_FRtoBR);
  const urfToDlf = buildMoveTable('URFtoDLF', N_URFtoDLF);
  // URtoDF's index runs to C(12,6)*720-1 outside the subgroup; only the
  // first 20160 values (six edges inside the eight non-slice positions) are
  // ever looked up, so the table is built for those.
  const urToDf = buildMoveTable('URtoDF', N_URtoDF);
  const urToUl = buildMoveTable('URtoUL', 1320);
  const ubToDf = buildMoveTable('UBtoDF', 1320);
  const merge = buildMerge();

  // The slice a move leads to depends only on the slice, not on how the
  // slice edges permute inside it, so it is tabulated once per slice.
  const sliceMove = new Int32Array(N_SLICE * 18);
  for (let s = 0; s < N_SLICE; s++) {
    for (let m = 0; m < 18; m++) sliceMove[s * 18 + m] = (frtoBr[s * 24 * 18 + m] / 24) | 0;
  }

  const sliceFlip = buildPruning(N_SLICE * N_FLIP, ALL_MOVES, (i, m) => {
    const slice = i % N_SLICE;
    const fl = (i / N_SLICE) | 0;
    return flip[fl * 18 + m] * N_SLICE + sliceMove[slice * 18 + m];
  });
  const sliceTwist = buildPruning(N_SLICE * N_TWIST, ALL_MOVES, (i, m) => {
    const slice = i % N_SLICE;
    const tw = (i / N_SLICE) | 0;
    return twist[tw * 18 + m] * N_SLICE + sliceMove[slice * 18 + m];
  });
  // Inside phase 2's subgroup the FRtoBR coordinate is just the slice-edge
  // permutation (0..23), so the projected state is (coordinate, sub, parity).
  const sliceURtoDFParity = buildPruning(N_SUB * N_URtoDF * 2, MOVES2, (i, m) => {
    const parity = i % 2;
    const sub = ((i / 2) | 0) % N_SUB;
    const c = (i / 2 / N_SUB) | 0;
    const np = parity ^ ((m % 3) === 1 ? 0 : 1);
    return (urToDf[c * 18 + m] * N_SUB + frtoBr[sub * 18 + m]) * 2 + np;
  });
  const sliceURFtoDLFParity = buildPruning(N_SUB * N_URFtoDLF * 2, MOVES2, (i, m) => {
    const parity = i % 2;
    const sub = ((i / 2) | 0) % N_SUB;
    const c = (i / 2 / N_SUB) | 0;
    const np = parity ^ ((m % 3) === 1 ? 0 : 1);
    return (urfToDlf[c * 18 + m] * N_SUB + frtoBr[sub * 18 + m]) * 2 + np;
  });

  T = {
    twist, flip, frtoBr, urfToDlf, urToDf, urToUl, ubToDf, merge,
    sliceMove, sliceFlip, sliceTwist, sliceURtoDFParity, sliceURFtoDLFParity,
  };
  return T;
}

// ------------------------------------------------------------------ search

/**
 * Solves one cube. `nodes` is the search budget in nodes (phase 1 + phase 2
 * calls together); with `first` the search stops at its first solution,
 * otherwise it keeps looking for shorter ones until the budget is spent.
 * Returns {moves, nodes} with moves null when nothing fit within maxLength.
 */
export function solveCube(cube, { nodes = 1000000, first = false, maxLength = 22 } = {}) {
  initTables();
  const flip0 = COORD.flip.get(cube);
  const twist0 = COORD.twist.get(cube);
  const frtobr0 = COORD.FRtoBR.get(cube);
  const slice0 = (frtobr0 / 24) | 0;
  const parity0 = cornerParity(cube);
  const urftodlf0 = COORD.URFtoDLF.get(cube);
  const urtoul0 = COORD.URtoUL.get(cube);
  const ubtodf0 = COORD.UBtoDF.get(cube);

  const path = new Int8Array(64);
  let best = null;
  let bestLen = maxLength + 1;
  let spent = 0;
  let stop = false;

  const dist1 = (flip, twist, slice) =>
    Math.max(T.sliceFlip[N_SLICE * flip + slice], T.sliceTwist[N_SLICE * twist + slice]);
  const dist2 = (urtodf, urftodlf, frtobr, parity) =>
    Math.max(
      T.sliceURtoDFParity[(N_SUB * urtodf + frtobr) * 2 + parity],
      T.sliceURFtoDLFParity[(N_SUB * urftodlf + frtobr) * 2 + parity],
    );

  function phase2(depth, togo, urtodf, urftodlf, frtobr, parity, last) {
    if (++spent > nodes) {
      stop = true;
      return false;
    }
    if (togo === 0) return dist2(urtodf, urftodlf, frtobr, parity) === 0;
    if (dist2(urtodf, urftodlf, frtobr, parity) > togo) return false;
    const next = NEXT2[last];
    for (let k = 0; k < next.length; k++) {
      const m = next[k];
      path[depth] = m;
      if (
        phase2(
          depth + 1, togo - 1,
          T.urToDf[urtodf * 18 + m],
          T.urfToDlf[urftodlf * 18 + m],
          T.frtoBr[frtobr * 18 + m],
          parity ^ ((m % 3) === 1 ? 0 : 1),
          (m / 3) | 0,
        )
      ) return true;
      if (stop) return false;
    }
    return false;
  }

  function startPhase2(d1) {
    let urftodlf = urftodlf0;
    let frtobr = frtobr0;
    let parity = parity0;
    let urtoul = urtoul0;
    let ubtodf = ubtodf0;
    for (let i = 0; i < d1; i++) {
      const m = path[i];
      urftodlf = T.urfToDlf[urftodlf * 18 + m];
      frtobr = T.frtoBr[frtobr * 18 + m];
      parity = parity ^ ((m % 3) === 1 ? 0 : 1);
      urtoul = T.urToUl[urtoul * 18 + m];
      ubtodf = T.ubToDf[ubtodf * 18 + m];
    }
    const urtodf = urtoul < 336 && ubtodf < 336 ? T.merge[urtoul * 336 + ubtodf] : -1;
    if (urtodf < 0) return;
    const last = d1 === 0 ? 6 : (path[d1 - 1] / 3) | 0;
    const d2min = dist2(urtodf, urftodlf, frtobr, parity);
    for (let d2 = d2min; d1 + d2 < bestLen; d2++) {
      if (phase2(d1, d2, urtodf, urftodlf, frtobr, parity, last)) {
        best = Array.from(path.subarray(0, d1 + d2));
        bestLen = d1 + d2;
        if (first) stop = true;
        return;
      }
      if (stop) return;
    }
  }

  function phase1(depth, togo, flip, twist, slice, last) {
    if (++spent > nodes) {
      stop = true;
      return;
    }
    if (togo === 0) {
      // A phase-1 solution ending in a phase-2 move is a duplicate: the same
      // full solution is found with that move opening phase 2 instead.
      if (dist1(flip, twist, slice) === 0 && (depth === 0 || !IN_MOVES2[path[depth - 1]])) {
        startPhase2(depth);
      }
      return;
    }
    if (dist1(flip, twist, slice) > togo) return;
    const next = NEXT1[last];
    for (let k = 0; k < next.length; k++) {
      const m = next[k];
      path[depth] = m;
      phase1(
        depth + 1, togo - 1,
        T.flip[flip * 18 + m],
        T.twist[twist * 18 + m],
        T.sliceMove[slice * 18 + m],
        (m / 3) | 0,
      );
      if (stop) return;
    }
  }

  for (let d1 = 0; d1 < bestLen && !stop; d1++) {
    phase1(0, d1, flip0, twist0, slice0, 6);
  }
  return { moves: best, nodes: Math.min(spent, nodes) };
}

/** Replays moves on the cube named by a facelet string; true when solved. */
export function checkSolution(facelets, moves) {
  const cube = Cube.fromFacelets(facelets);
  if (cube === null) return false;
  for (const m of moves) applyMove(cube, m);
  return cube.isSolved();
}

// ------------------------------------------------------- whole-cube turns
//
// The two-phase search is tied to one axis: phase 1 drives the cube into
// <U, D, R2, F2, L2, B2>. The same cube searched with another axis as the
// "UD" axis decomposes differently and can give a shorter solution, so the
// solver tries all three axes. A whole-cube turn is a relabelling of faces:
// rotate the facelets by a 3D rotation, solve the turned cube, and map the
// moves back (a turn of the turned cube's face f is a turn of the old face
// that rotation sent there, same power: rotations preserve handedness).

const AXIS_ROT = [
  (v) => v.slice(), // UD stays UD
  (v) => [v[0], v[2], -v[1]], // -90 degrees about x: F -> U
  (v) => [-v[1], v[0], v[2]], // +90 degrees about z: R -> U
];
// The three turns tried: the three axes, each in turn as the phase-1 axis.
const TURNS = AXIS_ROT;

/** The cube turned by turn `turn` (see TURNS), with the face map. */
function rotateCube(cube, turn) {
  const R = TURNS[turn];
  // fmap[old face] = new face: the face the old face's normal turns into.
  const fmap = new Array(6);
  for (let f = 0; f < 6; f++) {
    const nn = R(NORMALS[f]);
    fmap[f] = NORMALS.findIndex((n) => n[0] === nn[0] && n[1] === nn[1] && n[2] === nn[2]);
  }
  const fl = cube.toFacelets().split('');
  const out = new Array(54);
  for (let i = 0; i < 54; i++) {
    const np = R(POS[i]);
    const nn = R(NOR[i]);
    // The facelet moves, and its colour is renamed to the new face's name,
    // so each face keeps its own centre letter in the string.
    out[indexByPosNormal.get(np.join(',') + '|' + nn.join(','))] = FACES[fmap[FACES.indexOf(fl[i])]];
  }
  const turned = Cube.fromFacelets(out.join(''));
  if (turned === null) throw new Error('rotation does not name a cube');
  // inv[new face] = old face: a turn of the turned cube's face f is a turn
  // of the old face inv[f].
  const inv = new Array(6);
  for (let f = 0; f < 6; f++) inv[fmap[f]] = f;
  return { cube: turned, inv };
}

/**
 * Solves one cube turned by turn `turn` (0 = as given, 1 = FB axis as UD,
 * 2 = RL axis as UD), mapping the moves back to the cube as given. Same
 * options as solveCube.
 */
export function solveCubeTurn(cube, { turn = 0, nodes = 1000000, first = false, maxLength = 22 } = {}) {
  if (turn === 0) return solveCube(cube, { nodes, first, maxLength });
  const { cube: turned, inv } = rotateCube(cube, turn);
  const r = solveCube(turned, { nodes, first, maxLength });
  if (!r.moves) return r;
  return { moves: r.moves.map((m) => inv[(m / 3) | 0] * 3 + (m % 3)), nodes: r.nodes };
}

export { Cube };
