// Two-phase Rubik's Cube solver (Kociemba's algorithm), implemented from scratch.
// Reads $MAKEFUN_INPUT_DIR/<id>/cube.txt (54-letter facelet strings, Kociemba order:
// faces U, R, F, D, L, B, nine facelets each, row by row as seen from outside)
// and writes $MAKEFUN_OUTPUT_DIR/<id>/solution.txt (space-separated moves, half-turn metric).
//
// Method: a cubie model (corner/edge permutation + orientation) with the six face
// turns derived from the facelet net; Kociemba coordinates (twist, flip, slice for
// phase 1; corner/edge permutation and slice permutation for phase 2); pruning
// tables built by breadth-first search at startup; iterative-deepening A* over the
// two phases. All search limits are fixed node budgets, so two runs on the same
// input write identical bytes.
import { mkdirSync, readdirSync, readFileSync, writeFileSync } from 'node:fs';
import { join, resolve } from 'node:path';
import { fileURLToPath } from 'node:url';

// ---------- cube geometry: facelet permutations for the six quarter turns ----------
// Facelet index = 9 * face + row * 3 + col, faces U=0, R=1, F=2, D=3, L=4, B=5.
// A clockwise quarter turn (seen from outside the face) rotates the face's own 3x3
// block and cycles its four neighbouring strips. strips[j] receives strips[j-1]
// (mod 4), element by element, reversed when rev[j] is true.
const FACES = ['U', 'R', 'F', 'D', 'L', 'B'];
const TURNS: { strips: number[][]; rev: boolean[] }[] = [
  // U: F top row -> L top row -> B top row -> R top row -> F top row
  { strips: [[18, 19, 20], [36, 37, 38], [45, 46, 47], [9, 10, 11]], rev: [false, false, false, false] },
  // R: U right col -> B left col -> D right col -> F right col -> U right col
  { strips: [[2, 5, 8], [45, 48, 51], [29, 32, 35], [20, 23, 26]], rev: [false, false, true, false] },
  // F: U bottom row -> R left col -> D top row -> L right col -> U bottom row
  { strips: [[6, 7, 8], [9, 12, 15], [27, 28, 29], [38, 41, 44]], rev: [true, false, true, true] },
  // D: F bottom row -> R bottom row -> B bottom row -> L bottom row -> F bottom row
  { strips: [[24, 25, 26], [15, 16, 17], [51, 52, 53], [42, 43, 44]], rev: [false, false, false, false] },
  // L: U left col -> F left col -> D left col -> B right col -> U left col
  { strips: [[0, 3, 6], [18, 21, 24], [27, 30, 33], [47, 50, 53]], rev: [true, false, false, true] },
  // B: U top row -> L left col -> D bottom row -> R right col -> U top row
  { strips: [[0, 1, 2], [36, 39, 42], [33, 34, 35], [11, 14, 17]], rev: [false, true, false, true] },
];

// perm[i] = old facelet position that moves to position i.
export function faceletPerm(face: number): number[] {
  const p: number[] = new Array(54);
  for (let i = 0; i < 54; i++) p[i] = i;
  const base = 9 * face;
  for (let r = 0; r < 3; r++)
    for (let c = 0; c < 3; c++) p[base + r * 3 + c] = base + (2 - c) * 3 + r;
  const { strips, rev } = TURNS[face];
  for (let j = 0; j < 4; j++) {
    const dst = strips[j];
    const src = strips[(j + 3) % 4];
    for (let i = 0; i < 3; i++) p[dst[i]] = src[rev[j] ? 2 - i : i];
  }
  return p;
}

export function applyPerm(s: string, p: number[]): string {
  const out: string[] = new Array(54);
  for (let i = 0; i < 54; i++) out[i] = s[p[i]];
  return out.join('');
}

// ---------- cubie model ----------
// Corners URF, UFL, ULB, UBR, DFR, DLF, DBL, DRB; edges UR, UF, UL, UB, DR, DF,
// DL, DB, FR, FL, BL, BR. CORNER_FACELET[i][0] is the U/D facelet of corner i;
// EDGE_FACELET[i][0] is the U/D (or F/B for middle edges) facelet of edge i.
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

export type Cubie = { cp: number[]; co: number[]; ep: number[]; eo: number[] };

export function faceletsToCubie(s: string): Cubie {
  const cp = new Array(8);
  const co = new Array(8);
  const ep = new Array(12);
  const eo = new Array(12);
  for (let i = 0; i < 8; i++) {
    let ori = 0;
    while (ori < 3 && s[CORNER_FACELET[i][ori]] !== 'U' && s[CORNER_FACELET[i][ori]] !== 'D') ori++;
    const c0 = s[CORNER_FACELET[i][ori]];
    const c1 = s[CORNER_FACELET[i][(ori + 1) % 3]];
    const c2 = s[CORNER_FACELET[i][(ori + 2) % 3]];
    const j = CORNER_COLOR.findIndex((cc) => cc[0] === c0 && cc[1] === c1 && cc[2] === c2);
    cp[i] = j;
    co[i] = ori;
  }
  for (let i = 0; i < 12; i++) {
    const a = s[EDGE_FACELET[i][0]];
    const b = s[EDGE_FACELET[i][1]];
    let j = EDGE_COLOR.findIndex((ec) => ec[0] === a && ec[1] === b);
    let o = 0;
    if (j < 0) {
      j = EDGE_COLOR.findIndex((ec) => ec[0] === b && ec[1] === a);
      o = 1;
    }
    ep[i] = j;
    eo[i] = o;
  }
  return { cp, co, ep, eo };
}

export function cubieToFacelets(st: Cubie): string {
  const out: string[] = new Array(54);
  for (let i = 0; i < 6; i++) out[9 * i + 4] = FACES[i];
  for (let i = 0; i < 8; i++)
    for (let n = 0; n < 3; n++)
      out[CORNER_FACELET[i][(n + st.co[i]) % 3]] = CORNER_COLOR[st.cp[i]][n];
  for (let i = 0; i < 12; i++)
    for (let n = 0; n < 2; n++)
      out[EDGE_FACELET[i][(n + st.eo[i]) % 2]] = EDGE_COLOR[st.ep[i]][n];
  return out.join('');
}

// A move object: applying m to a state sends the cubie at old position m.cp[to]
// (resp. m.ep[to]) to position to, adding m.co[to] (resp. m.eo[to]) to its orientation.
function applyMove(st: Cubie, m: Cubie): Cubie {
  const cp = new Array(8);
  const co = new Array(8);
  const ep = new Array(12);
  const eo = new Array(12);
  for (let i = 0; i < 8; i++) {
    const f = m.cp[i];
    cp[i] = st.cp[f];
    co[i] = (st.co[f] + m.co[i]) % 3;
  }
  for (let i = 0; i < 12; i++) {
    const f = m.ep[i];
    ep[i] = st.ep[f];
    eo[i] = (st.eo[f] + m.eo[i]) % 2;
  }
  return { cp, co, ep, eo };
}

// compose(a, b): the move that applies b first, then a.
function compose(a: Cubie, b: Cubie): Cubie {
  const cp = new Array(8);
  const co = new Array(8);
  const ep = new Array(12);
  const eo = new Array(12);
  for (let i = 0; i < 8; i++) {
    const f = a.cp[i];
    cp[i] = b.cp[f];
    co[i] = (b.co[f] + a.co[i]) % 3;
  }
  for (let i = 0; i < 12; i++) {
    const f = a.ep[i];
    ep[i] = b.ep[f];
    eo[i] = (b.eo[f] + a.eo[i]) % 2;
  }
  return { cp, co, ep, eo };
}

const IDENTITY: Cubie = {
  cp: [0, 1, 2, 3, 4, 5, 6, 7],
  co: [0, 0, 0, 0, 0, 0, 0, 0],
  ep: [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11],
  eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
};

const SOLVED_FACELETS = 'UUUUUUUUURRRRRRRRRFFFFFFFFFDDDDDDDDDLLLLLLLLLBBBBBBBBB';

// The 18 moves, indexed face * 3 + power (0 = quarter, 1 = half, 2 = counter-quarter).
export const MOVES: Cubie[] = (() => {
  const basics: Cubie[] = [];
  for (let f = 0; f < 6; f++)
    basics.push(faceletsToCubie(applyPerm(SOLVED_FACELETS, faceletPerm(f))));
  const moves: Cubie[] = [];
  for (let f = 0; f < 6; f++) {
    let cur: Cubie = IDENTITY;
    for (let p = 0; p < 3; p++) {
      cur = compose(basics[f], cur);
      moves.push(cur);
    }
  }
  return moves;
})();

export function moveName(m: number): string {
  return FACES[(m / 3) | 0] + ['', '2', "'"][m % 3];
}

// ---------- coordinates ----------
// Binomial coefficients C[n][k] for n <= 12.
const CNK: number[][] = (() => {
  const t: number[][] = [];
  for (let n = 0; n <= 12; n++) {
    t[n] = new Array(13).fill(0);
    t[n][0] = 1;
    for (let k = 1; k <= n; k++) t[n][k] = t[n - 1][k - 1] + t[n - 1][k];
  }
  return t;
})();
const FACT = [1, 1, 2, 6, 24, 120, 720, 5040, 40320];

function twistOf(co: number[]): number {
  let t = 0;
  for (let i = 0; i < 7; i++) t = t * 3 + co[i];
  return t;
}
function coFromTwist(t: number): number[] {
  const co = new Array(8).fill(0);
  let sum = 0;
  for (let i = 6; i >= 0; i--) {
    co[i] = t % 3;
    sum += co[i];
    t = (t / 3) | 0;
  }
  co[7] = (3 - (sum % 3)) % 3;
  return co;
}
function flipOf(eo: number[]): number {
  let f = 0;
  for (let i = 0; i < 11; i++) f = f * 2 + eo[i];
  return f;
}
function eoFromFlip(f: number): number[] {
  const eo = new Array(12).fill(0);
  let sum = 0;
  for (let i = 10; i >= 0; i--) {
    eo[i] = f % 2;
    sum += eo[i];
    f = (f / 2) | 0;
  }
  eo[11] = sum % 2;
  return eo;
}
// Slice coordinate: rank of the positions of the 8 non-slice edges (combinatorial
// number system). 0 for the solved cube, 494 max.
function sliceOf(ep: number[]): number {
  let idx = 0;
  let k = 0;
  for (let p = 0; p < 12; p++) {
    if (ep[p] < 8) {
      idx += CNK[p][k + 1];
      k++;
    }
  }
  return idx;
}
function sliceToEp(idx: number): number[] {
  const r = new Array(8).fill(0);
  let rem = idx;
  let maxR = 11;
  for (let i = 7; i >= 0; i--) {
    let rr = i;
    for (let cand = maxR; cand >= i; cand--) {
      if (CNK[cand][i + 1] <= rem) {
        rr = cand;
        break;
      }
    }
    r[i] = rr;
    rem -= CNK[rr][i + 1];
    maxR = rr - 1;
  }
  const ep = new Array(12).fill(-1);
  for (let i = 0; i < 8; i++) ep[r[i]] = i;
  let s = 8;
  for (let p = 0; p < 12; p++) if (ep[p] === -1) ep[p] = s++;
  return ep;
}
// Lehmer code of a permutation (0..n!-1), 0 for the identity order.
function permCode(seq: number[]): number {
  let idx = 0;
  const n = seq.length;
  for (let i = 0; i < n; i++) {
    let cnt = 0;
    for (let j = i + 1; j < n; j++) if (seq[j] < seq[i]) cnt++;
    idx += cnt * FACT[n - 1 - i];
  }
  return idx;
}
function codeToPerm(idx: number, n: number): number[] {
  const avail: number[] = [];
  for (let i = 0; i < n; i++) avail.push(i);
  const out = new Array(n);
  for (let i = 0; i < n; i++) {
    const f = FACT[n - 1 - i];
    const q = (idx / f) | 0;
    out[i] = avail[q];
    avail.splice(q, 1);
    idx -= q * f;
  }
  return out;
}
function cornerPermOf(cp: number[]): number {
  return permCode(cp);
}
function cpFromPerm(idx: number): number[] {
  return codeToPerm(idx, 8);
}
// Edge permutation of the 8 U/D edges (only meaningful inside phase 2's subgroup).
function edgePermOf(ep: number[]): number {
  return permCode(ep.slice(0, 8));
}
function epFromEdgePerm(idx: number): number[] {
  const p = codeToPerm(idx, 8);
  return [...p, 8, 9, 10, 11];
}
// Permutation of the 4 slice edges among the middle slots.
function slicePermOf(ep: number[]): number {
  return permCode([ep[8] - 8, ep[9] - 8, ep[10] - 8, ep[11] - 8]);
}
function epFromSlicePerm(idx: number): number[] {
  const p = codeToPerm(idx, 4);
  return [0, 1, 2, 3, 4, 5, 6, 7, p[0] + 8, p[1] + 8, p[2] + 8, p[3] + 8];
}

// ---------- move tables (built once at startup) ----------
let twistMove: Uint16Array;
let flipMove: Uint16Array;
let sliceMove: Uint16Array;
let cornerMove: Uint16Array; // 40320 x 10, phase-2 moves only
let edgeMove: Uint16Array; // 40320 x 10, phase-2 moves only
let slicePermMove: Uint8Array; // 24 x 10, phase-2 moves only
// Phase-2 moves: U, U2, U', D, D2, D', R2, L2, F2, B2 (indices into MOVES).
const P2_MOVES = [0, 1, 2, 9, 10, 11, 4, 13, 7, 16];
const OPP = [3, 4, 5, 0, 1, 2]; // opposite face of U, R, F, D, L, B

function buildMoveTables(): void {
  twistMove = new Uint16Array(2187 * 18);
  for (let t = 0; t < 2187; t++) {
    const co = coFromTwist(t);
    for (let m = 0; m < 18; m++) {
      const mv = MOVES[m];
      const nc = new Array(8);
      for (let i = 0; i < 8; i++) nc[i] = (co[mv.cp[i]] + mv.co[i]) % 3;
      twistMove[t * 18 + m] = twistOf(nc);
    }
  }
  flipMove = new Uint16Array(2048 * 18);
  for (let f = 0; f < 2048; f++) {
    const eo = eoFromFlip(f);
    for (let m = 0; m < 18; m++) {
      const mv = MOVES[m];
      const ne = new Array(12);
      for (let i = 0; i < 12; i++) ne[i] = (eo[mv.ep[i]] + mv.eo[i]) % 2;
      flipMove[f * 18 + m] = flipOf(ne);
    }
  }
  sliceMove = new Uint16Array(495 * 18);
  for (let s = 0; s < 495; s++) {
    const ep = sliceToEp(s);
    for (let m = 0; m < 18; m++) {
      const mv = MOVES[m];
      const ne = new Array(12);
      for (let i = 0; i < 12; i++) ne[i] = ep[mv.ep[i]];
      sliceMove[s * 18 + m] = sliceOf(ne);
    }
  }
  cornerMove = new Uint16Array(40320 * 10);
  for (let c = 0; c < 40320; c++) {
    const cp = cpFromPerm(c);
    for (let i = 0; i < 10; i++) {
      const mv = MOVES[P2_MOVES[i]];
      const nc = new Array(8);
      for (let k = 0; k < 8; k++) nc[k] = cp[mv.cp[k]];
      cornerMove[c * 10 + i] = cornerPermOf(nc);
    }
  }
  edgeMove = new Uint16Array(40320 * 10);
  for (let e = 0; e < 40320; e++) {
    const ep = epFromEdgePerm(e);
    for (let i = 0; i < 10; i++) {
      const mv = MOVES[P2_MOVES[i]];
      const ne = new Array(12);
      for (let k = 0; k < 12; k++) ne[k] = ep[mv.ep[k]];
      edgeMove[e * 10 + i] = edgePermOf(ne);
    }
  }
  slicePermMove = new Uint8Array(24 * 10);
  for (let s = 0; s < 24; s++) {
    const ep = epFromSlicePerm(s);
    for (let i = 0; i < 10; i++) {
      const mv = MOVES[P2_MOVES[i]];
      const ne = new Array(12);
      for (let k = 0; k < 12; k++) ne[k] = ep[mv.ep[k]];
      slicePermMove[s * 10 + i] = slicePermOf(ne);
    }
  }
}

// ---------- pruning tables (breadth-first search at startup) ----------
function buildPrun(
  n1: number,
  n2: number,
  mv1: Uint16Array | Uint8Array,
  mv2: Uint16Array | Uint8Array,
  nMoves: number,
): Int8Array {
  const size = n1 * n2;
  const prun = new Int8Array(size).fill(-1);
  const q = new Int32Array(size);
  let head = 0;
  let tail = 0;
  prun[0] = 0;
  q[tail++] = 0;
  while (head < tail) {
    const cur = q[head++];
    const a = (cur / n2) | 0;
    const b = cur % n2;
    const d = prun[cur];
    const base1 = a * nMoves;
    const base2 = b * nMoves;
    for (let m = 0; m < nMoves; m++) {
      const ni = mv1[base1 + m] * n2 + mv2[base2 + m];
      if (prun[ni] < 0) {
        prun[ni] = d + 1;
        q[tail++] = ni;
      }
    }
  }
  return prun;
}

let prunST: Int8Array; // slice x twist, 18 moves
let prunSF: Int8Array; // slice x flip, 18 moves
let prunSC: Int8Array; // slice-perm x corner-perm, 10 moves
let prunSE: Int8Array; // slice-perm x edge-perm, 10 moves

function buildPruning(): void {
  prunST = buildPrun(495, 2187, sliceMove, twistMove, 18);
  prunSF = buildPrun(495, 2048, sliceMove, flipMove, 18);
  prunSC = buildPrun(24, 40320, slicePermMove, cornerMove, 10);
  prunSE = buildPrun(24, 40320, slicePermMove, edgeMove, 10);
}

// ---------- two-phase search ----------
const seq: number[] = new Array(32).fill(0);
let nodeCount = 0;
let nodeCap = 400000;
let aborted = false;
let found: number[] | null = null;

function h1(tw: number, fl: number, sl: number): number {
  const a = prunST[sl * 2187 + tw];
  const b = prunSF[sl * 2048 + fl];
  return a > b ? a : b;
}
function h2(cp: number, ep: number, sp: number): number {
  const a = prunSC[sp * 40320 + cp];
  const b = prunSE[sp * 40320 + ep];
  return a > b ? a : b;
}

function searchP2(cp: number, ep: number, sp: number, depth: number, maxDepth: number, prevFace: number, p1len: number): boolean {
  if (++nodeCount > nodeCap) {
    aborted = true;
    return false;
  }
  const h = h2(cp, ep, sp);
  if (h === 0) {
    found = seq.slice(0, p1len + depth);
    return true;
  }
  if (depth + h > maxDepth) return false;
  for (let i = 0; i < 10; i++) {
    const m = P2_MOVES[i];
    const f = (m / 3) | 0;
    if (f === prevFace) continue;
    if (prevFace >= 0 && OPP[f] === prevFace && f < prevFace) continue;
    seq[p1len + depth] = m;
    if (
      searchP2(
        cornerMove[cp * 10 + i],
        edgeMove[ep * 10 + i],
        slicePermMove[sp * 10 + i],
        depth + 1,
        maxDepth,
        f,
        p1len,
      )
    )
      return true;
    if (aborted) return false;
  }
  return false;
}

function replay(init: Cubie, len: number): Cubie {
  let st = init;
  for (let i = 0; i < len; i++) st = applyMove(st, MOVES[seq[i]]);
  return st;
}

function searchP1(
  tw: number,
  fl: number,
  sl: number,
  depth: number,
  maxDepth: number,
  prevFace: number,
  maxLen: number,
  init: Cubie,
): boolean {
  if (++nodeCount > nodeCap) {
    aborted = true;
    return false;
  }
  const h = h1(tw, fl, sl);
  if (h === 0) {
    const st = replay(init, depth);
    if (
      searchP2(
        cornerPermOf(st.cp),
        edgePermOf(st.ep),
        slicePermOf(st.ep),
        0,
        maxLen - depth,
        -1,
        depth,
      )
    )
      return true;
    if (aborted) return false;
  }
  if (depth + h > maxDepth) return false;
  for (let m = 0; m < 18; m++) {
    const f = (m / 3) | 0;
    if (f === prevFace) continue;
    if (prevFace >= 0 && OPP[f] === prevFace && f < prevFace) continue;
    seq[depth] = m;
    if (
      searchP1(
        twistMove[tw * 18 + m],
        flipMove[fl * 18 + m],
        sliceMove[sl * 18 + m],
        depth + 1,
        maxDepth,
        f,
        maxLen,
        init,
      )
    )
      return true;
    if (aborted) return false;
  }
  return false;
}

// One attempt at a fixed total length, with a fixed node budget.
let lastNodes = 0;
let lastAborted = false;
function searchLen(init: Cubie, maxLen: number, cap: number): number[] | null {
  nodeCount = 0;
  nodeCap = cap;
  aborted = false;
  found = null;
  const tw = twistOf(init.co);
  const fl = flipOf(init.eo);
  const sl = sliceOf(init.ep);
  const maxDepth1 = maxLen < 12 ? maxLen : 12;
  searchP1(tw, fl, sl, 0, maxDepth1, -1, maxLen, init);
  lastNodes = nodeCount;
  lastAborted = aborted;
  totalNodes += nodeCount;
  if (process.env.MAKEFUN_DEBUG)
    console.error(`  len ${maxLen} cap ${cap}: nodes ${nodeCount} aborted ${aborted} found ${found ? found.length : '-'}`);
  return found;
}

// Node budgets per attempt (deterministic; no wall-clock use).
const CAP_FIRST = Number(process.env.MAKEFUN_CAP_FIRST ?? 20000000);
const CAP_IMPROVE = Number(process.env.MAKEFUN_CAP_IMPROVE ?? 20000000);
// Global node budget across the whole set, so one pathological cube cannot eat
// the 60-second wall for the other nine. Past the soft limit the improvement
// passes are skipped; past the hard limit the first attempt uses a small cap.
const GLOBAL_SOFT = 350000000;
const GLOBAL_HARD = 450000000;
let totalNodes = 0;

export function solveCube(facelets: string): string {
  const init = faceletsToCubie(facelets);
  let best: number[] | null = null;
  // First secure a solution at length 21, falling back to longer ones.
  const firstCap = totalNodes > GLOBAL_HARD ? 1000000 : CAP_FIRST;
  for (let len = 21; len <= 25; len++) {
    const sol = searchLen(init, len, firstCap);
    if (sol) {
      best = sol;
      break;
    }
  }
  // Then try to shorten it, one move at a time.
  if (best && totalNodes <= GLOBAL_SOFT) {
    for (let len = best.length - 1; len >= 19; len--) {
      const sol = searchLen(init, len, CAP_IMPROVE);
      if (!sol) break;
      best = sol;
    }
  }
  if (!best) return '';
  return best.map(moveName).join(' ');
}

// ---------- entry point ----------
function main(): void {
  const t0 = Date.now();
  buildMoveTables();
  buildPruning();
  console.error(`tables ready in ${((Date.now() - t0) / 1000).toFixed(1)}s`);
  const I = process.env.MAKEFUN_INPUT_DIR ?? '/input';
  const O = process.env.MAKEFUN_OUTPUT_DIR ?? '/output';
  for (const id of readdirSync(I).sort()) {
    let solution = '';
    try {
      const facelets = readFileSync(join(I, id, 'cube.txt'), 'utf8').trim();
      solution = solveCube(facelets);
    } catch (e) {
      console.error(`${id}: error ${e}`);
      solution = '';
    }
    mkdirSync(join(O, id), { recursive: true });
    writeFileSync(join(O, id, 'solution.txt'), solution + '\n');
    const n = solution === '' ? 0 : solution.split(' ').length;
    console.error(`${id}: ${n} moves`);
  }
  console.error(`total ${((Date.now() - t0) / 1000).toFixed(1)}s`);
}

const isMain =
  process.argv[1] !== undefined &&
  resolve(process.argv[1]) === fileURLToPath(import.meta.url);
if (isMain) main();
