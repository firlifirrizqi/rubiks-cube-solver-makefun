// Rubik's Cube solver — my own implementation of Herbert Kociemba's two-phase
// algorithm, written from scratch for the make.fun bounty
// "Build the best Rubik's Cube solver" (rubiks-cube-solver-01-run-20261129).
//
// How it works
// -----------
// The cube is modelled twice. First, a 3D coordinate model: every facelet is a
// cubie position (x, y, z) with an outward normal, and every face turn is a 90
// degree rotation of the positions on that face. From that model the six basic
// face turns are derived as cubie permutations (cp/co/ep/eo), and the 18 moves
// (quarter, half, counter-quarter) by composing them. No move table is copied
// from anywhere: each one is computed here from the geometry.
//
// On top of that, Kociemba's two-phase search:
//   Phase 1 reaches the subgroup G1 = <U, D, R2, F2, L2, B2> (all corners and
//   edges oriented, the four slice edges in the slice). It is guided by three
//   pruning tables built at startup by breadth-first search: corner-twist x
//   slice, edge-flip x slice, and corner-twist x edge-flip.
//   Phase 2 solves inside G1, guided by two pruning tables: corner
//   permutation x slice-permutation, and UD-edge permutation x slice-permutation.
// The search is iterative-deepening A* (IDA*) over phase-1 depth, trying the
// shortest phase-2 completion for each phase-1 path, keeping the best solution
// found within a fixed node budget. The budget is counted in search nodes, never
// in wall-clock time, so two runs write byte-identical outputs.
//
// To use the budget well the cube is also solved in four whole-cube orientations
// (identity and 90 degree rotations about x, y and z, with colours relabelled so
// the centres match again) and the shortest of the four solutions is kept: the
// two-phase search explores a different tree in each orientation.
//
// Limits respected: Node 22 standard library only, no network, no clock, no
// environment reads as a source of variation; everything the program runs is in
// this one file. Total node budget: 4 orientations x 6,000,000 nodes per cube.

import { mkdirSync, readdirSync, readFileSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';

const FACES = 'URFDLB';

// ---------------------------------------------------------------- 3D model
// Axes: x: L=-1..R=+1, y: D=-1..U=+1, z: B=-1..F=+1.
// Kociemba facelet index of the facelet at cubie position p with outward normal n.
function faceletIndex(p, n) {
  const [x, y, z] = p;
  if (n[1] === 1) return 0 + (z + 1) * 3 + (x + 1); // U, B at the top of the picture
  if (n[0] === 1) return 9 + (1 - y) * 3 + (1 - z); // R, F on the left
  if (n[2] === 1) return 18 + (1 - y) * 3 + (x + 1); // F
  if (n[1] === -1) return 27 + (1 - z) * 3 + (x + 1); // D, F at the top
  if (n[0] === -1) return 36 + (1 - y) * 3 + (z + 1); // L, F on the right
  return 45 + (1 - y) * 3 + (1 - x); // B, R on the left
}

// Corner positions in Kociemba order URF UFL ULB UBR DFR DLF DBL DRB.
const CORNER_POS = [
  [1, 1, 1], [-1, 1, 1], [-1, 1, -1], [1, 1, -1],
  [1, -1, 1], [-1, -1, 1], [-1, -1, -1], [1, -1, -1],
];
// Edge positions in Kociemba order UR UF UL UB DR DF DL DB FR FL BL BR.
const EDGE_POS = [
  [1, 1, 0], [0, 1, 1], [-1, 1, 0], [0, 1, -1],
  [1, -1, 0], [0, -1, 1], [-1, -1, 0], [0, -1, -1],
  [1, 0, 1], [-1, 0, 1], [-1, 0, -1], [1, 0, -1],
];
const FACE_NORMALS = [[0, 1, 0], [1, 0, 0], [0, 0, 1], [0, -1, 0], [-1, 0, 0], [0, 0, -1]];

// Facelet slots of each corner: [U/D facelet, side1, side2] in cyclic order.
const CORNER_FACELET = CORNER_POS.map(([x, y, z]) => {
  const ud = [0, y, 0];
  const nA = [x, 0, 0];
  const nB = [0, 0, z];
  const order = (x * z > 0) === (y > 0) ? [nA, nB] : [nB, nA];
  const p = [x, y, z];
  return [ud, order[0], order[1]].map((n) => faceletIndex(p, n));
});
// Facelet slots of each edge: [primary (U/D, else F/B), secondary].
const EDGE_FACELET = EDGE_POS.map(([x, y, z]) => {
  const p = [x, y, z];
  const normals = [];
  if (x !== 0) normals.push([x, 0, 0]);
  if (y !== 0) normals.push([0, y, 0]);
  if (z !== 0) normals.push([0, 0, z]);
  const first = y !== 0 ? [0, y, 0] : [0, 0, z];
  const other = normals.find((n) => n[0] !== first[0] || n[1] !== first[1] || n[2] !== first[2]);
  return [faceletIndex(p, first), faceletIndex(p, other)];
});

const CORNER_COLOR = ['URF', 'UFL', 'ULB', 'UBR', 'DFR', 'DLF', 'DBL', 'DRB'];
const EDGE_COLOR = ['UR', 'UF', 'UL', 'UB', 'DR', 'DF', 'DL', 'DB', 'FR', 'FL', 'BL', 'BR'];

// The outward normal of a corner's k-th facelet slot, and of an edge's.
function cornerNormal(c, k) {
  const [x, y, z] = CORNER_POS[c];
  const ud = [0, y, 0];
  const nA = [x, 0, 0];
  const nB = [0, 0, z];
  const order = (x * z > 0) === (y > 0) ? [nA, nB] : [nB, nA];
  return [ud, order[0], order[1]][k];
}
function edgeNormal(e, k) {
  const [x, y, z] = EDGE_POS[e];
  const normals = [];
  if (x !== 0) normals.push([x, 0, 0]);
  if (y !== 0) normals.push([0, y, 0]);
  if (z !== 0) normals.push([0, 0, z]);
  const first = y !== 0 ? [0, y, 0] : [0, 0, z];
  const other = normals.find((n) => n[0] !== first[0] || n[1] !== first[1] || n[2] !== first[2]);
  return [first, other][k];
}

// Rotate a vector by +-90 degrees about an axis; sign +1 is the right-hand +90.
function rot(v, axis, sign) {
  const [x, y, z] = v;
  if (axis === 'x') return sign > 0 ? [x, -z, y] : [x, z, -y];
  if (axis === 'y') return sign > 0 ? [z, y, -x] : [-z, y, x];
  return sign > 0 ? [-y, x, z] : [y, -x, z];
}

// Face definitions: outward axis, plane coordinate (+1 for U/R/F, -1 for D/L/B).
const FACE_DEF = [
  { axis: 'y', s: 1 }, // U
  { axis: 'x', s: 1 }, // R
  { axis: 'z', s: 1 }, // F
  { axis: 'y', s: -1 }, // D
  { axis: 'x', s: -1 }, // L
  { axis: 'z', s: -1 }, // B
];
// FACE_PERM[f][oldIndex] = newIndex of the facelet after a clockwise quarter
// turn of face f (clockwise seen from outside = -90 about the outward normal).
// The (position, normal) of every facelet, centres included.
const FACELET_PN = (() => {
  const pn = new Array(54);
  for (let i = 0; i < 54; i++) {
    let f = null;
    for (let c = 0; c < 8 && !f; c++)
      for (let k = 0; k < 3; k++)
        if (CORNER_FACELET[c][k] === i) f = { p: CORNER_POS[c], n: cornerNormal(c, k) };
    for (let e = 0; e < 12 && !f; e++)
      for (let k = 0; k < 2; k++)
        if (EDGE_FACELET[e][k] === i) f = { p: EDGE_POS[e], n: edgeNormal(e, k) };
    if (!f) {
      const face = (i / 9) | 0;
      f = { p: FACE_NORMALS[face], n: FACE_NORMALS[face] };
    }
    pn[i] = f;
  }
  return pn;
})();
const FACE_PERM = FACE_DEF.map(({ axis, s }) => {
  const perm = new Array(54);
  const ai = axis === 'x' ? 0 : axis === 'y' ? 1 : 2;
  const sign = s > 0 ? -1 : 1;
  for (let i = 0; i < 54; i++) {
    const { p, n } = FACELET_PN[i];
    perm[i] = p[ai] === s ? faceletIndex(rot(p, axis, sign), rot(n, axis, sign)) : i;
  }
  return perm;
});

// ---------------------------------------------------------------- cubie model
// A cube state: {cp[8], co[8], ep[12], eo[12]}; identity = solved.
function solvedState() {
  return {
    cp: [0, 1, 2, 3, 4, 5, 6, 7], co: [0, 0, 0, 0, 0, 0, 0, 0],
    ep: [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
  };
}

// Facelet string of a cubie state.
function toFacelets(s) {
  const out = new Array(54);
  for (let i = 0; i < 6; i++) out[9 * i + 4] = FACES[i];
  for (let i = 0; i < 8; i++)
    for (let n = 0; n < 3; n++)
      out[CORNER_FACELET[i][(n + s.co[i]) % 3]] = CORNER_COLOR[s.cp[i]][n];
  for (let i = 0; i < 12; i++)
    for (let n = 0; n < 2; n++)
      out[EDGE_FACELET[i][(n + s.eo[i]) % 2]] = EDGE_COLOR[s.ep[i]][n];
  return out.join('');
}

// Cubie state of a facelet string, or null if it names no cube.
function fromFacelets(str) {
  if (typeof str !== 'string' || !/^[URFDLB]{54}$/.test(str)) return null;
  for (let i = 0; i < 6; i++) if (str[9 * i + 4] !== FACES[i]) return null;
  const c = solvedState();
  const seenC = new Set();
  for (let i = 0; i < 8; i++) {
    let ori = 0;
    while (ori < 3 && str[CORNER_FACELET[i][ori]] !== 'U' && str[CORNER_FACELET[i][ori]] !== 'D') ori++;
    if (ori === 3) return null;
    const col1 = str[CORNER_FACELET[i][(ori + 1) % 3]];
    const col2 = str[CORNER_FACELET[i][(ori + 2) % 3]];
    const j = CORNER_COLOR.findIndex((cc) => cc[0] === str[CORNER_FACELET[i][ori]] && cc[1] === col1 && cc[2] === col2);
    if (j < 0 || seenC.has(j)) return null;
    seenC.add(j);
    c.cp[i] = j;
    c.co[i] = ori;
  }
  const seenE = new Set();
  for (let i = 0; i < 12; i++) {
    const a = str[EDGE_FACELET[i][0]];
    const b = str[EDGE_FACELET[i][1]];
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
  if (toFacelets(c) !== str) return null;
  return c;
}

// Apply a facelet permutation to a facelet string.
function permuteFacelets(str, perm) {
  const out = new Array(54);
  for (let i = 0; i < 54; i++) out[perm[i]] = str[i];
  return out.join('');
}

// Compose: apply move mv after state s, returning a new state.
function applyMove(s, mv) {
  const cp = new Array(8), co = new Array(8), ep = new Array(12), eo = new Array(12);
  for (let i = 0; i < 8; i++) { cp[i] = s.cp[mv.cp[i]]; co[i] = (s.co[mv.cp[i]] + mv.co[i]) % 3; }
  for (let i = 0; i < 12; i++) { ep[i] = s.ep[mv.ep[i]]; eo[i] = (s.eo[mv.ep[i]] + mv.eo[i]) % 2; }
  return { cp, co, ep, eo };
}

// Derive the 6 basic cubie moves from the facelet permutations.
const SOLVED_FACELETS = 'UUUUUUUUURRRRRRRRRFFFFFFFFFDDDDDDDDDLLLLLLLLLBBBBBBBBB';
const BASIC = FACE_PERM.map((perm) => fromFacelets(permuteFacelets(SOLVED_FACELETS, perm)));
// The 18 moves: face*3 + power (0 quarter, 1 half, 2 counter-quarter).
const MOVES18 = [];
for (let f = 0; f < 6; f++) {
  MOVES18.push(BASIC[f]);
  MOVES18.push(applyMove(BASIC[f], BASIC[f]));
  MOVES18.push(applyMove(MOVES18[MOVES18.length - 1], BASIC[f]));
}
const moveName = (m) => FACES[(m / 3) | 0] + ['', '2', "'"][m % 3];

// ---------------------------------------------------------------- coordinates
const Cnk = (n, k) => {
  if (k < 0 || k > n) return 0;
  if (k > n - k) k = n - k;
  let s = 1;
  for (let i = 0; i < k; i++) s = (s * (n - i)) / (i + 1);
  return s;
};
const FACT = [1, 1, 2, 6, 24, 120, 720, 5040, 40320];

// Corner twist: base-3 number of co[0..6] (co[7] follows from the twist sum).
function twistGet(s) { let v = 0; for (let i = 0; i < 7; i++) v = 3 * v + s.co[i]; return v; }
function twistSet(v) {
  const s = solvedState();
  let sum = 0;
  for (let i = 6; i >= 0; i--) { s.co[i] = v % 3; sum += s.co[i]; v = (v / 3) | 0; }
  s.co[7] = (3 - (sum % 3)) % 3;
  return s;
}
// Edge flip: base-2 number of eo[0..10].
function flipGet(s) { let v = 0; for (let i = 0; i < 11; i++) v = 2 * v + s.eo[i]; return v; }
function flipSet(v) {
  const s = solvedState();
  let sum = 0;
  for (let i = 10; i >= 0; i--) { s.eo[i] = v % 2; sum += s.eo[i]; v = (v / 2) | 0; }
  s.eo[11] = (2 - (sum % 2)) % 2;
  return s;
}
// Slice: combination index of the positions of the 8 UD edges (0..7); 0 exactly
// when the four slice edges sit in the slice (the phase-1 goal).
function sliceGet(s) {
  let v = 0, k = 0;
  for (let i = 0; i < 12; i++) if (s.ep[i] < 8) { v += Cnk(i, k + 1); k++; }
  return v;
}
function sliceSet(v) {
  const s = solvedState();
  const pos = [];
  let rem = v;
  for (let k = 7; k >= 0; k--) {
    let p = k;
    while (Cnk(p + 1, k + 1) <= rem) p++;
    pos.push(p);
    rem -= Cnk(p, k + 1);
  }
  pos.sort((a, b) => a - b);
  const ep = new Array(12).fill(-1);
  for (let k = 0; k < 8; k++) ep[pos[k]] = k;
  let e = 8;
  for (let i = 0; i < 12; i++) if (ep[i] === -1) ep[i] = e++;
  s.ep = ep;
  return s;
}
// Corner permutation: Lehmer code of cp (8!).
function cpGet(s) {
  let v = 0;
  for (let i = 0; i < 7; i++) {
    let c = 0;
    for (let j = i + 1; j < 8; j++) if (s.cp[j] < s.cp[i]) c++;
    v += c * FACT[7 - i];
  }
  return v;
}
function cpSet(v) {
  const s = solvedState();
  const rest = [0, 1, 2, 3, 4, 5, 6, 7];
  for (let i = 0; i < 8; i++) {
    const f = FACT[7 - i];
    const idx = (v / f) | 0;
    v -= idx * f;
    s.cp[i] = rest.splice(idx, 1)[0];
  }
  return s;
}
// UD-edge permutation: Lehmer code of the edges at UD positions 0..7 (8!).
function ep8Get(s) {
  let v = 0;
  for (let i = 0; i < 7; i++) {
    let c = 0;
    for (let j = i + 1; j < 8; j++) if (s.ep[j] < s.ep[i]) c++;
    v += c * FACT[7 - i];
  }
  return v;
}
function ep8Set(v) {
  const s = solvedState();
  const rest = [0, 1, 2, 3, 4, 5, 6, 7];
  for (let i = 0; i < 8; i++) {
    const f = FACT[7 - i];
    const idx = (v / f) | 0;
    v -= idx * f;
    s.ep[i] = rest.splice(idx, 1)[0];
  }
  return s;
}
// Slice permutation: Lehmer code of the edges at slice positions 8..11 (4!).
function spGet(s) {
  let v = 0;
  for (let i = 8; i < 11; i++) {
    let c = 0;
    for (let j = i + 1; j < 12; j++) if (s.ep[j] < s.ep[i]) c++;
    v += c * FACT[11 - i];
  }
  return v;
}
function spSet(v) {
  const s = solvedState();
  const rest = [8, 9, 10, 11];
  for (let i = 8; i < 12; i++) {
    const f = FACT[11 - i];
    const idx = (v / f) | 0;
    v -= idx * f;
    s.ep[i] = rest.splice(idx, 1)[0];
  }
  return s;
}

// ---------------------------------------------------------------- tables
const N_TWIST = 2187, N_FLIP = 2048, N_SLICE = 495, N_CP = 40320, N_EP = 40320, N_SP = 24;
const MOVES2 = [0, 1, 2, 4, 7, 9, 10, 11, 13, 16]; // U U2 U' R2 F2 D D2 D' L2 B2
const IN_MOVES2 = new Uint8Array(18);
for (const m of MOVES2) IN_MOVES2[m] = 1;

// A move table for one coordinate: table[i * moves.length + k] is the coordinate
// after applying moves[k] to a cube whose coordinate is i and the rest is solved.
function buildMoveTable(size, setFn, getFn, moves) {
  const t = new Int32Array(size * moves.length);
  for (let i = 0; i < size; i++) {
    const s = setFn(i);
    for (let k = 0; k < moves.length; k++) t[i * moves.length + k] = getFn(applyMove(s, MOVES18[moves[k]]));
  }
  return t;
}

// A pruning table: breadth-first distances from index 0 under the given moves.
function buildPruning(size, moveFn, movesCount) {
  const dist = new Uint8Array(size).fill(255);
  const q = new Int32Array(size);
  dist[0] = 0;
  q[0] = 0;
  let head = 0, tail = 1;
  while (head < tail) {
    const cur = q[head++];
    const d = dist[cur];
    for (let m = 0; m < movesCount; m++) {
      const nxt = moveFn(cur, m);
      if (dist[nxt] === 255) { dist[nxt] = d + 1; q[tail++] = nxt; }
    }
  }
  return dist;
}

let T = null;
function initTables() {
  if (T) return T;
  const ALL18 = [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17];
  const twistT = buildMoveTable(N_TWIST, twistSet, twistGet, ALL18);
  const flipT = buildMoveTable(N_FLIP, flipSet, flipGet, ALL18);
  const sliceT = buildMoveTable(N_SLICE, sliceSet, sliceGet, ALL18);
  const cpT = buildMoveTable(N_CP, cpSet, cpGet, MOVES2);
  const epT = buildMoveTable(N_EP, ep8Set, ep8Get, MOVES2);
  const spT = buildMoveTable(N_SP, spSet, spGet, MOVES2);
  const pTwistSlice = buildPruning(N_TWIST * N_SLICE, (i, m) => {
    const tw = (i / N_SLICE) | 0, sl = i % N_SLICE;
    return twistT[tw * 18 + m] * N_SLICE + sliceT[sl * 18 + m];
  }, 18);
  const pFlipSlice = buildPruning(N_FLIP * N_SLICE, (i, m) => {
    const fl = (i / N_SLICE) | 0, sl = i % N_SLICE;
    return flipT[fl * 18 + m] * N_SLICE + sliceT[sl * 18 + m];
  }, 18);
  const pTwistFlip = buildPruning(N_TWIST * N_FLIP, (i, m) => {
    const tw = (i / N_FLIP) | 0, fl = i % N_FLIP;
    return twistT[tw * 18 + m] * N_FLIP + flipT[fl * 18 + m];
  }, 18);
  const pCpSp = buildPruning(N_CP * N_SP, (i, m) => {
    const cp = (i / N_SP) | 0, sp = i % N_SP;
    return cpT[cp * 10 + m] * N_SP + spT[sp * 10 + m];
  }, 10);
  const pEpSp = buildPruning(N_EP * N_SP, (i, m) => {
    const ep = (i / N_SP) | 0, sp = i % N_SP;
    return epT[ep * 10 + m] * N_SP + spT[sp * 10 + m];
  }, 10);
  T = { twistT, flipT, sliceT, cpT, epT, spT, pTwistSlice, pFlipSlice, pTwistFlip, pCpSp, pEpSp };
  return T;
}

// Allowed moves after a move of face f (6 = start): no face twice in a row, and
// opposite faces only in the order U-D, R-L, F-B (U then D is the same cube as
// D then U, so one order is enough).
const NEXT1 = [];
const NEXT2 = [];
for (let last = 0; last < 7; last++) {
  const a1 = [], a2 = [];
  for (let f = 0; f < 6; f++) {
    if (last === 6 || (f !== last && f !== last - 3)) {
      for (let p = 0; p < 3; p++) a1.push(f * 3 + p);
    }
  }
  for (let k = 0; k < MOVES2.length; k++) {
    const m = MOVES2[k];
    const f = (m / 3) | 0;
    if (last === 6 || (f !== last && f !== last - 3)) a2.push(k);
  }
  NEXT1.push(a1);
  NEXT2.push(a2);
}

// ---------------------------------------------------------------- the search
// The shortest solution found within nodeBudget search nodes (counting every
// recursive call in both phases) and maxLen moves; null when none fits.
function solveCube(state, nodeBudget, maxLen = 22) {
  initTables();
  const { twistT, flipT, sliceT, cpT, epT, spT, pTwistSlice, pFlipSlice, pTwistFlip, pCpSp, pEpSp } = T;
  const twist0 = twistGet(state), flip0 = flipGet(state), slice0 = sliceGet(state);
  const h1 = Math.max(
    pTwistSlice[twist0 * N_SLICE + slice0],
    pFlipSlice[flip0 * N_SLICE + slice0],
    pTwistFlip[twist0 * N_FLIP + flip0],
  );
  const path = new Int8Array(64);
  // Scratch cubie state for allocation-free phase-1 leaf replays.
  const scr = { cp: new Array(8), co: new Array(8), ep: new Array(12), eo: new Array(12) };
  const tmp = { cp: new Array(8), co: new Array(8), ep: new Array(12), eo: new Array(12) };
  const applyInPlace = (s, mv) => {
    const { cp, co, ep, eo } = tmp;
    for (let i = 0; i < 8; i++) { cp[i] = s.cp[mv.cp[i]]; co[i] = (s.co[mv.cp[i]] + mv.co[i]) % 3; }
    for (let i = 0; i < 12; i++) { ep[i] = s.ep[mv.ep[i]]; eo[i] = (s.eo[mv.ep[i]] + mv.eo[i]) % 2; }
    for (let i = 0; i < 8; i++) { s.cp[i] = cp[i]; s.co[i] = co[i]; }
    for (let i = 0; i < 12; i++) { s.ep[i] = ep[i]; s.eo[i] = eo[i]; }
  };
  let best = null;
  let bestLen = maxLen + 1;
  let nodes = 0;
  let stop = false;

  const h1of = (tw, fl, sl) => Math.max(
    pTwistSlice[tw * N_SLICE + sl],
    pFlipSlice[fl * N_SLICE + sl],
    pTwistFlip[tw * N_FLIP + fl],
  );
  const h2of = (cp, ep, sp) => Math.max(pCpSp[cp * N_SP + sp], pEpSp[ep * N_SP + sp]);

  function phase2(depth, togo, cp, ep, sp, lastFace) {
    if (++nodes > nodeBudget) { stop = true; return false; }
    if (togo === 0) return h2of(cp, ep, sp) === 0;
    if (h2of(cp, ep, sp) > togo) return false;
    const next = NEXT2[lastFace];
    for (let k = 0; k < next.length; k++) {
      const mi = next[k];
      const m = MOVES2[mi];
      path[depth] = m;
      if (phase2(depth + 1, togo - 1, cpT[cp * 10 + mi], epT[ep * 10 + mi], spT[sp * 10 + mi], (m / 3) | 0)) return true;
      if (stop) return false;
    }
    return false;
  }

  // A phase-1 leaf: replay the path from the original cube to get the phase-2
  // coordinates, then try the shortest phase-2 completions.
  function tryPhase2(d1) {
    for (let i = 0; i < 8; i++) { scr.cp[i] = state.cp[i]; scr.co[i] = state.co[i]; }
    for (let i = 0; i < 12; i++) { scr.ep[i] = state.ep[i]; scr.eo[i] = state.eo[i]; }
    for (let i = 0; i < d1; i++) applyInPlace(scr, MOVES18[path[i]]);
    const cp = cpGet(scr), ep = ep8Get(scr), sp = spGet(scr);
    const lastFace = d1 === 0 ? 6 : (path[d1 - 1] / 3) | 0;
    const d2min = h2of(cp, ep, sp);
    for (let d2 = d2min; d1 + d2 < bestLen; d2++) {
      if (phase2(d1, d2, cp, ep, sp, lastFace)) {
        best = Array.from(path.subarray(0, d1 + d2));
        bestLen = d1 + d2;
        return true;
      }
      if (stop) return false;
    }
    return false;
  }

  function phase1(depth, togo, tw, fl, sl, lastFace) {
    if (++nodes > nodeBudget) { stop = true; return; }
    if (togo === 0) {
      // Skip when the last phase-1 move is itself a phase-2 move: the same
      // solution is also reachable with one shorter phase 1 (G1 is a subgroup).
      if (h1of(tw, fl, sl) === 0 && (depth === 0 || !IN_MOVES2[path[depth - 1]])) tryPhase2(depth);
      return;
    }
    if (h1of(tw, fl, sl) > togo) return;
    const next = NEXT1[lastFace];
    for (let k = 0; k < next.length; k++) {
      const m = next[k];
      path[depth] = m;
      phase1(depth + 1, togo - 1, twistT[tw * 18 + m], flipT[fl * 18 + m], sliceT[sl * 18 + m], (m / 3) | 0);
      if (stop) return;
    }
  }

  for (let d1 = h1; d1 < bestLen && !stop; d1++) {
    phase1(0, d1, twist0, flip0, slice0, 6);
  }
  return { moves: best, nodes };
}

// ---------------------------------------------------------------- orientations
// A whole-cube orientation: rotate the cube about an axis by a quarter turn,
// then relabel the colours so the centres match their faces again. Solving the
// reoriented cube and mapping its moves back (through the inverse rotation)
// gives a valid solution of the original cube, but the two-phase search explores
// a different tree there, so the shortest of several orientations wins.
const normalToFace = (n) => FACES[FACE_NORMALS.findIndex((m) => m[0] === n[0] && m[1] === n[1] && m[2] === n[2])];
function makeRotation(axis, turns) {
  const r = (v) => {
    let out = v;
    for (let i = 0; i < turns; i++) out = rot(out, axis, 1);
    return out;
  };
  const perm = FACELET_PN.map(({ p, n }) => faceletIndex(r(p), r(n)));
  const relabel = {};
  const invFace = {};
  for (let f = 0; f < 6; f++) {
    const to = normalToFace(r(FACE_NORMALS[f]));
    relabel[FACES[f]] = to;
    invFace[to] = FACES[f];
  }
  const transform = (str) => {
    const out = new Array(54);
    for (let i = 0; i < 54; i++) out[perm[i]] = str[i];
    return out.join('').split('').map((c) => relabel[c]).join('');
  };
  const mapBack = (moves) => moves.map((m) => {
    const name = moveName(m);
    return invFace[name[0]] + name.slice(1);
  });
  return { transform, mapBack };
}
// The four orientations tried: the cube as given, and quarter turns about x, y, z.
const FRAMES = [null, makeRotation('x', 1), makeRotation('y', 1), makeRotation('z', 1)];
const NODES_PER_FRAME = 6000000;

// ---------------------------------------------------------------- driver
const INPUT_DIR = process.env.MAKEFUN_INPUT_DIR ?? '/input';
const OUTPUT_DIR = process.env.MAKEFUN_OUTPUT_DIR ?? '/output';

// A move list solves a cubie state when replaying it leaves the solved cube.
function solves(state, moves) {
  let s = state;
  for (const m of moves) s = applyMove(s, MOVES18[m]);
  return s.cp.every((v, i) => v === i) && s.co.every((v) => v === 0) &&
    s.ep.every((v, i) => v === i) && s.eo.every((v) => v === 0);
}

for (const id of readdirSync(INPUT_DIR).sort()) {
  let solution = '';
  try {
    const facelets = readFileSync(join(INPUT_DIR, id, 'cube.txt'), 'utf8').trim();
    const state = fromFacelets(facelets);
    if (state !== null) {
      let best = null;
      for (const frame of FRAMES) {
        const text = frame ? frame.transform(facelets) : facelets;
        const oriented = fromFacelets(text);
        if (oriented === null) continue;
        const { moves } = solveCube(oriented, NODES_PER_FRAME);
        if (!moves) continue;
        if (best === null || moves.length < best.length) {
          const mapped = frame ? frame.mapBack(moves) : moves.map(moveName);
          // Keep only solutions verified against the original cube.
          const nums = mapped.map((name) => {
            const face = FACES.indexOf(name[0]);
            return face * 3 + (name.length === 1 ? 0 : name[1] === '2' ? 1 : 2);
          });
          if (solves(state, nums)) best = mapped;
        }
      }
      if (best !== null) solution = best.join(' ');
    }
  } catch {
    solution = '';
  }
  mkdirSync(join(OUTPUT_DIR, id), { recursive: true });
  writeFileSync(join(OUTPUT_DIR, id, 'solution.txt'), solution + '\n');
}
