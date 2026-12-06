// Rubik's Cube solver for make.fun rubiks-cube-solver-01-run-20261206.
// Kociemba two-phase algorithm, implemented from scratch:
//   phase 1 coordinates: twist (2187), flip (2048), UD-slice (495)
//   phase 2 coordinates: corner permutation (40320), UD-edge permutation (40320), slice-edge permutation (24)
// Pruning tables: sliceFlip, sliceTwist, flipTwist (phase 1); cornerSlice, edgeSlice (phase 2).
// Search: for increasing phase-1 depth, enumerate phase-1 endpoints and solve phase 2 optimally under a
// shrinking total-length bound, keeping the shortest solution found. Several views of the cube are tried
// (itself, its inverse, and two axis-changing rotations) sharing one best-length bound.
// All stopping is by counted search nodes, never by the clock, so two runs produce identical output.
import { mkdirSync, readdirSync, readFileSync, writeFileSync, renameSync, unlinkSync } from 'node:fs';
import { join } from 'node:path';

// ---------- cubie model ----------
// Corners URF UFL ULB UBR DFR DLF DBL DRB (0..7); edges UR UF UL UB DR DF DL DB FR FL BL BR (0..11).
// A move number is face*3+power, faces U R F D L B (0..5), power 0 = quarter clockwise, 1 = half, 2 = counter-quarter.
const BASIC = [
  { cp: [3, 0, 1, 2, 4, 5, 6, 7], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [3, 0, 1, 2, 4, 5, 6, 7, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] }, // U
  { cp: [4, 1, 2, 0, 7, 5, 6, 3], co: [2, 0, 0, 1, 1, 0, 0, 2], ep: [8, 1, 2, 3, 11, 5, 6, 7, 4, 9, 10, 0], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] }, // R
  { cp: [1, 5, 2, 3, 0, 4, 6, 7], co: [1, 2, 0, 0, 2, 1, 0, 0], ep: [0, 9, 2, 3, 4, 8, 6, 7, 1, 5, 10, 11], eo: [0, 1, 0, 0, 0, 1, 0, 0, 1, 1, 0, 0] }, // F
  { cp: [0, 1, 2, 3, 5, 6, 7, 4], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [0, 1, 2, 3, 5, 6, 7, 4, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] }, // D
  { cp: [0, 2, 6, 3, 4, 1, 5, 7], co: [0, 1, 2, 0, 0, 2, 1, 0], ep: [0, 1, 10, 3, 4, 5, 9, 7, 8, 2, 6, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] }, // L
  { cp: [0, 1, 3, 7, 4, 5, 2, 6], co: [0, 0, 1, 2, 0, 0, 2, 1], ep: [0, 1, 2, 11, 4, 5, 6, 10, 8, 9, 3, 7], eo: [0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 1, 1] }, // B
];

function identityCubie() {
  return { cp: [0, 1, 2, 3, 4, 5, 6, 7], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] };
}
function cloneCubie(c) {
  return { cp: c.cp.slice(), co: c.co.slice(), ep: c.ep.slice(), eo: c.eo.slice() };
}
// c := c * m (apply cubie permutation m to c), in place.
function multiply(c, m) {
  const cp = new Array(8), co = new Array(8), ep = new Array(12), eo = new Array(12);
  for (let to = 0; to < 8; to++) { const from = m.cp[to]; cp[to] = c.cp[from]; co[to] = (c.co[from] + m.co[to]) % 3; }
  for (let to = 0; to < 12; to++) { const from = m.ep[to]; ep[to] = c.ep[from]; eo[to] = (c.eo[from] + m.eo[to]) % 2; }
  c.cp = cp; c.co = co; c.ep = ep; c.eo = eo;
  return c;
}
function applyMove(c, mv) {
  const face = BASIC[(mv / 3) | 0];
  for (let k = 0; k <= mv % 3; k++) multiply(c, face);
  return c;
}
function isSolved(c) {
  for (let i = 0; i < 8; i++) if (c.cp[i] !== i || c.co[i] !== 0) return false;
  for (let i = 0; i < 12; i++) if (c.ep[i] !== i || c.eo[i] !== 0) return false;
  return true;
}
function invertCubie(c) {
  const inv = identityCubie();
  for (let i = 0; i < 8; i++) { inv.cp[c.cp[i]] = i; inv.co[c.cp[i]] = (3 - c.co[i]) % 3; }
  for (let i = 0; i < 12; i++) { inv.ep[c.ep[i]] = i; inv.eo[c.ep[i]] = c.eo[i]; }
  return inv;
}

// ---------- facelet conversion (Kociemba order U R F D L B, as the checker reads it) ----------
const FACES = 'URFDLB';
const fIdx = (face, n) => 9 * FACES.indexOf(face) + n - 1;
const CORNER_FACELET = [
  [fIdx('U', 9), fIdx('R', 1), fIdx('F', 3)], [fIdx('U', 7), fIdx('F', 1), fIdx('L', 3)],
  [fIdx('U', 1), fIdx('L', 1), fIdx('B', 3)], [fIdx('U', 3), fIdx('B', 1), fIdx('R', 3)],
  [fIdx('D', 3), fIdx('F', 9), fIdx('R', 7)], [fIdx('D', 1), fIdx('L', 9), fIdx('F', 7)],
  [fIdx('D', 7), fIdx('B', 9), fIdx('L', 7)], [fIdx('D', 9), fIdx('R', 9), fIdx('B', 7)],
];
const EDGE_FACELET = [
  [fIdx('U', 6), fIdx('R', 2)], [fIdx('U', 8), fIdx('F', 2)], [fIdx('U', 4), fIdx('L', 2)], [fIdx('U', 2), fIdx('B', 2)],
  [fIdx('D', 6), fIdx('R', 8)], [fIdx('D', 2), fIdx('F', 8)], [fIdx('D', 4), fIdx('L', 8)], [fIdx('D', 8), fIdx('B', 8)],
  [fIdx('F', 6), fIdx('R', 4)], [fIdx('F', 4), fIdx('L', 6)], [fIdx('B', 6), fIdx('L', 4)], [fIdx('B', 4), fIdx('R', 6)],
];
const CORNER_COLOR = ['URF', 'UFL', 'ULB', 'UBR', 'DFR', 'DLF', 'DBL', 'DRB'];
const EDGE_COLOR = ['UR', 'UF', 'UL', 'UB', 'DR', 'DF', 'DL', 'DB', 'FR', 'FL', 'BL', 'BR'];

function fromFacelets(s) {
  const c = identityCubie();
  for (let i = 0; i < 8; i++) {
    let ori = 0;
    while (ori < 3 && s[CORNER_FACELET[i][ori]] !== 'U' && s[CORNER_FACELET[i][ori]] !== 'D') ori++;
    const col1 = s[CORNER_FACELET[i][(ori + 1) % 3]];
    const col2 = s[CORNER_FACELET[i][(ori + 2) % 3]];
    const j = CORNER_COLOR.findIndex((cc) => cc[0] === s[CORNER_FACELET[i][ori]] && cc[1] === col1 && cc[2] === col2);
    c.cp[i] = j; c.co[i] = ori;
  }
  for (let i = 0; i < 12; i++) {
    const a = s[EDGE_FACELET[i][0]], b = s[EDGE_FACELET[i][1]];
    let j = EDGE_COLOR.findIndex((ec) => ec[0] === a && ec[1] === b);
    let o = 0;
    if (j < 0) { j = EDGE_COLOR.findIndex((ec) => ec[0] === b && ec[1] === a); o = 1; }
    c.ep[i] = j; c.eo[i] = o;
  }
  return c;
}
// Validated parse: throws Error(reason) on any malformed or unreachable cube state.
// Checks: length 54, alphabet, 9 stickers per color, centers, cubie uniqueness,
// orientation sums, permutation parity, and a facelet round-trip.
function permParity(p) {
  let inv = 0;
  for (let i = 0; i < p.length; i++) for (let j = i + 1; j < p.length; j++) if (p[j] < p[i]) inv++;
  return inv % 2;
}
function parseCube(s) {
  if (typeof s !== 'string' || s.length !== 54) throw new Error(`facelet string length ${s && s.length} != 54`);
  const counts = { U: 0, R: 0, F: 0, D: 0, L: 0, B: 0 };
  for (const ch of s) {
    if (!(ch in counts)) throw new Error(`invalid facelet character '${ch}'`);
    counts[ch]++;
  }
  for (const f of FACES) if (counts[f] !== 9) throw new Error(`color ${f} appears ${counts[f]} times != 9`);
  const centers = [4, 13, 22, 31, 40, 49].map((i) => s[i]).join('');
  if (centers !== 'URFDLB') throw new Error(`centers '${centers}' != 'URFDLB'`);
  const c = fromFacelets(s);
  const isPerm = (p, n) => {
    if (!Array.isArray(p) || p.length !== n) return false;
    const seen = new Set(p);
    return seen.size === n && p.every((v) => Number.isInteger(v) && v >= 0 && v < n);
  };
  if (!isPerm(c.cp, 8)) throw new Error('corner permutation invalid (duplicate or unknown corner)');
  if (!isPerm(c.ep, 12)) throw new Error('edge permutation invalid (duplicate or unknown edge)');
  if (c.co.reduce((a, b) => a + b, 0) % 3 !== 0) throw new Error('corner orientation sum not divisible by 3 (unreachable)');
  if (c.eo.reduce((a, b) => a + b, 0) % 2 !== 0) throw new Error('edge orientation sum not even (unreachable)');
  if (permParity(c.cp) !== permParity(c.ep)) throw new Error('corner/edge permutation parity mismatch (unreachable)');
  if (toFacelets(c) !== s) throw new Error('facelet round-trip mismatch');
  return c;
}
function toFacelets(c) {
  const out = new Array(54);
  for (let i = 0; i < 6; i++) out[9 * i + 4] = FACES[i];
  for (let i = 0; i < 8; i++) for (let n = 0; n < 3; n++) out[CORNER_FACELET[i][(n + c.co[i]) % 3]] = CORNER_COLOR[c.cp[i]][n];
  for (let i = 0; i < 12; i++) for (let n = 0; n < 2; n++) out[EDGE_FACELET[i][(n + c.eo[i]) % 2]] = EDGE_COLOR[c.ep[i]][n];
  return out.join('');
}
const SOLVED_STR = 'UUUUUUUUURRRRRRRRRFFFFFFFFFDDDDDDDDDLLLLLLLLLBBBBBBBBB';
const moveName = (m) => FACES[(m / 3) | 0] + ['', '2', "'"][m % 3];
const invMove = (m) => ((m / 3) | 0) * 3 + (m % 3 === 1 ? 1 : 2 - (m % 3));

// ---------- coordinates ----------
const FACT = [1, 1, 2, 6, 24, 120, 720, 5040, 40320];
function permRank(p, n) {
  let rank = 0;
  for (let i = 0; i < n; i++) {
    let smaller = 0;
    for (let j = i + 1; j < n; j++) if (p[j] < p[i]) smaller++;
    rank += smaller * FACT[n - 1 - i];
  }
  return rank;
}
function permUnrank(rank, n, out) {
  const elems = [];
  for (let i = 0; i < n; i++) elems.push(i);
  for (let i = 0; i < n; i++) {
    const f = FACT[n - 1 - i];
    const k = (rank / f) | 0;
    rank -= k * f;
    out[i] = elems[k];
    elems.splice(k, 1);
  }
  return out;
}
function getTwist(c) { let t = 0; for (let i = 0; i < 7; i++) t = t * 3 + c.co[i]; return t; }
function setTwist(c, t) {
  let sum = 0;
  for (let i = 6; i >= 0; i--) { c.co[i] = t % 3; sum += c.co[i]; t = (t / 3) | 0; }
  c.co[7] = (3 - (sum % 3)) % 3;
}
function getFlip(c) { let f = 0; for (let i = 0; i < 11; i++) f = f * 2 + c.eo[i]; return f; }
function setFlip(c, f) {
  let sum = 0;
  for (let i = 10; i >= 0; i--) { c.eo[i] = f % 2; sum += c.eo[i]; f = (f / 2) | 0; }
  c.eo[11] = sum % 2;
}
// slice: index of the 12-bit mask of positions holding slice cubies (ep >= 8)
const SLICE_MASKS = [];
const SLICE_INDEX = new Int32Array(4096).fill(-1);
for (let a = 0; a < 12; a++) for (let b = a + 1; b < 12; b++) for (let cc = b + 1; cc < 12; cc++) for (let d = cc + 1; d < 12; d++) {
  const mask = (1 << a) | (1 << b) | (1 << cc) | (1 << d);
  SLICE_INDEX[mask] = SLICE_MASKS.length;
  SLICE_MASKS.push(mask);
}
const SLICE_SOLVED = SLICE_INDEX[0b111100000000];
function getSlice(c) {
  let mask = 0;
  for (let i = 0; i < 12; i++) if (c.ep[i] >= 8) mask |= 1 << i;
  return SLICE_INDEX[mask];
}
function setSlice(c, s) {
  const mask = SLICE_MASKS[s];
  let si = 8, ui = 0;
  for (let i = 0; i < 12; i++) c.ep[i] = (mask >> i) & 1 ? si++ : ui++;
}
function getSlicePerm(c) {
  const p = [];
  for (let i = 0; i < 12; i++) if (c.ep[i] >= 8) p.push(c.ep[i] - 8);
  return permRank(p, 4);
}
function getFRtoBR(c) { return getSlice(c) * 24 + getSlicePerm(c); }
function setFRtoBR(c, x) {
  const s = (x / 24) | 0, p = x % 24;
  const mask = SLICE_MASKS[s];
  const perm = permUnrank(p, 4, [0, 0, 0, 0]);
  let si = 0, ui = 0;
  for (let i = 0; i < 12; i++) c.ep[i] = (mask >> i) & 1 ? 8 + perm[si++] : ui++;
}
function getCornerPerm(c) { return permRank(c.cp, 8); }
function setCornerPerm(c, x) { permUnrank(x, 8, c.cp); }
function getEdgePermUD(c) { return permRank(c.ep.slice(0, 8), 8); }
function setEdgePermUD(c, x) { permUnrank(x, 8, c.ep); c.ep[8] = 8; c.ep[9] = 9; c.ep[10] = 10; c.ep[11] = 11; }
function setSlicePerm(c, p) {
  const perm = permUnrank(p, 4, [0, 0, 0, 0]);
  for (let i = 0; i < 8; i++) c.ep[i] = i;
  for (let i = 0; i < 4; i++) c.ep[8 + i] = 8 + perm[i];
}

// ---------- tables ----------
const MOVES2 = [0, 1, 2, 9, 10, 11, 4, 7, 13, 16]; // U U2 U' D D2 D' R2 F2 L2 B2
const IN_MOVES2 = new Array(18).fill(false);
for (const m of MOVES2) IN_MOVES2[m] = true;

function moveTable(size, setter, getter, moves) {
  const table = new Int32Array(size * moves.length);
  const c = identityCubie();
  for (let i = 0; i < size; i++) {
    setter(c, i);
    const base = cloneCubie(c);
    for (let k = 0; k < moves.length; k++) {
      const cc = cloneCubie(base);
      applyMove(cc, moves[k]);
      table[i * moves.length + k] = getter(cc);
    }
  }
  return table;
}
function bfsPair(size, start, transA, sizeA, transB, sizeB, nMoves) {
  // BFS over (a, b) states encoded a*sizeB+b, transitions via move tables transA/transB
  const table = new Int8Array(size).fill(-1);
  const queue = new Int32Array(size);
  let qh = 0, qt = 0;
  table[start] = 0;
  queue[qt++] = start;
  while (qh < qt) {
    const cur = queue[qh++];
    const a = (cur / sizeB) | 0, b = cur % sizeB;
    const d = table[cur] + 1;
    const aBase = a * nMoves, bBase = b * nMoves;
    for (let m = 0; m < nMoves; m++) {
      const nxt = transA[aBase + m] * sizeB + transB[bBase + m];
      if (table[nxt] < 0) { table[nxt] = d; queue[qt++] = nxt; }
    }
  }
  return table;
}

const ALL18 = [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17];
let twistMove, flipMove, sliceMove, cornerMove, edgeMove, slicePermMove;
let sliceFlip, sliceTwist, flipTwist, cornerSlice, edgeSlice;

function initTables() {
  twistMove = moveTable(2187, setTwist, getTwist, ALL18);
  flipMove = moveTable(2048, setFlip, getFlip, ALL18);
  const frtoBRMove = moveTable(11880, setFRtoBR, getFRtoBR, ALL18);
  sliceMove = new Int32Array(495 * 18);
  for (let s = 0; s < 495; s++) for (let m = 0; m < 18; m++) sliceMove[s * 18 + m] = (frtoBRMove[(s * 24) * 18 + m] / 24) | 0;
  cornerMove = moveTable(40320, setCornerPerm, getCornerPerm, MOVES2);
  edgeMove = moveTable(40320, setEdgePermUD, getEdgePermUD, MOVES2);
  slicePermMove = moveTable(24, setSlicePerm, getSlicePerm, MOVES2);

  sliceFlip = bfsPair(2048 * 495, SLICE_SOLVED, flipMove, 2048, sliceMove, 495, 18);
  sliceTwist = bfsPair(2187 * 495, SLICE_SOLVED, twistMove, 2187, sliceMove, 495, 18);
  flipTwist = bfsPair(2048 * 2187, 0, flipMove, 2048, twistMove, 2187, 18);
  cornerSlice = bfsPair(40320 * 24, 0, cornerMove, 40320, slicePermMove, 24, 10);
  edgeSlice = bfsPair(40320 * 24, 0, edgeMove, 40320, slicePermMove, 24, 10);
  buildPhase2PDB();
  buildSymmetries();
}

// Phase-2 pattern database: BFS from solved over full phase-2 states (corner, edge, slicePerm) to depth PDB_DEPTH.
// dist2PDB returns the exact distance when <= PDB_DEPTH, else PDB_DEPTH+1 as a floor.
const PDB_DEPTH = 8;
let pdbKeys = null; // sorted Float64Array of keys
let pdbDist = null; // Int8Array parallel to pdbKeys
let pdbHashKeys = null; // open-addressing hash table for O(1) lookup
let pdbHashDist = null;
let pdbHashMask = 0;
function pdbKey(corner, edge, sp) { return (corner * 40320 + edge) * 24 + sp; }
function buildPhase2PDB() {
  // BFS over full phase-2 states; dedup via the same open-addressing hash table used for lookup.
  let size = 1 << 24; // 16.7M slots, enough for depth 8 (~5M states)
  pdbHashMask = size - 1;
  pdbHashKeys = new Float64Array(size).fill(-1);
  pdbHashDist = new Int8Array(size);
  const hashOf = (key) => (Math.imul(key | 0, 2654435761) ^ Math.imul((key / 4294967296) | 0, 40503)) & pdbHashMask;
  const insert = (key, d) => {
    let h = hashOf(key);
    while (true) {
      const v = pdbHashKeys[h];
      if (v === key) return false;
      if (v === -1) { pdbHashKeys[h] = key; pdbHashDist[h] = d; return true; }
      h = (h + 1) & pdbHashMask;
    }
  };
  insert(0, 0);
  // frontier as parallel arrays of coords
  let fC = new Int32Array([0]), fE = new Int32Array([0]), fS = new Int32Array([0]);
  for (let d = 1; d <= PDB_DEPTH; d++) {
    const nC = [], nE = [], nS = [];
    for (let i = 0; i < fC.length; i++) {
      const corner = fC[i], edge = fE[i], sp = fS[i];
      for (let k = 0; k < 10; k++) {
        const nc = cornerMove[corner * 10 + k], ne = edgeMove[edge * 10 + k], ns = slicePermMove[sp * 10 + k];
        if (insert(pdbKey(nc, ne, ns), d)) { nC.push(nc); nE.push(ne); nS.push(ns); }
      }
    }
    fC = Int32Array.from(nC); fE = Int32Array.from(nE); fS = Int32Array.from(nS);
  }
}
function pdbLookup(corner, edge, sp) {
  const key = pdbKey(corner, edge, sp);
  let h = (Math.imul(key | 0, 2654435761) ^ Math.imul((key / 4294967296) | 0, 40503)) & pdbHashMask;
  while (true) {
    const v = pdbHashKeys[h];
    if (v === key) return pdbHashDist[h];
    if (v === -1) return PDB_DEPTH + 1;
    h = (h + 1) & pdbHashMask;
  }
}

// Conjugate-strengthened phase-1 bound: true distance to G1 is invariant under the 16
// symmetries preserving the UD axis, so the max of the pair-table distances over all
// conjugates is also a valid lower bound (and usually larger). Early-exits above `limit`.
const NSYM = 16;
let symTwist, symSlice, permEo, flipK, SFc, STc;
function dist1c(flip, twist, slice, limit) {
  let best = SFc[flip * 495 + slice];
  if (best > limit) return best;
  const d2 = STc[twist * 495 + slice];
  if (d2 > best) { best = d2; if (best > limit) return best; }
  for (let si = 0; si < NSYM; si++) {
    const f = ((permEo[si * 2048 + flip] ^ flipK[si * 495 + slice]) >> 1) & 2047;
    const d = flipTwist[f * 2187 + symTwist[si * 2187 + twist]];
    if (d > best) { best = d; if (best > limit) return best; }
  }
  return best;
}
// Build coordinate transforms of twist/flip/slice under conjugation by each UD-axis symmetry.
// A symmetry is a signed permutation of (x,y,z) with y -> +-y. Conjugation relabels cubie
// positions and identities by the induced permutation pi, transporting orientations via the
// facelet-normal geometry (valid for reflections too, unlike facelet-string parsing).
function buildSymmetries() {
  const syms = [];
  for (const sy of [1, -1]) {
    for (let swap = 0; swap < 2; swap++) {
      for (const sx of [1, -1]) for (const sz of [1, -1]) {
        syms.push(swap
          ? (v) => [sx * v[2], sy * v[1], sz * v[0]]
          : (v) => [sx * v[0], sy * v[1], sz * v[2]]);
      }
    }
  }
  const eq = (a, b) => a[0] === b[0] && a[1] === b[1] && a[2] === b[2];
  const cPos = [], ePos = [], cNorm = [], eNorm = [];
  for (let i = 0; i < 8; i++) {
    cPos.push(faceletGeom(CORNER_FACELET[i][0]).p);
    cNorm.push(CORNER_FACELET[i].map((f) => faceletGeom(f).n));
  }
  for (let i = 0; i < 12; i++) {
    ePos.push(faceletGeom(EDGE_FACELET[i][0]).p);
    eNorm.push(EDGE_FACELET[i].map((f) => faceletGeom(f).n));
  }
  const findPos = (arr, p) => arr.findIndex((q) => eq(q, p));
  symTwist = new Int32Array(NSYM * 2187);
  symSlice = new Int32Array(NSYM * 495);
  permEo = new Int32Array(NSYM * 2048);
  flipK = new Int32Array(NSYM * 495);
  syms.forEach((S, si) => {
    const piC = [], fC = [], piE = [], fE = [];
    for (let i = 0; i < 8; i++) {
      piC[i] = findPos(cPos, S(cPos[i]));
      fC[i] = [0, 1, 2].map((k) => cNorm[piC[i]].findIndex((n) => eq(n, S(cNorm[i][k]))));
    }
    for (let i = 0; i < 12; i++) {
      piE[i] = findPos(ePos, S(ePos[i]));
      fE[i] = [0, 1].map((k) => eNorm[piE[i]].findIndex((n) => eq(n, S(eNorm[i][k]))));
    }
    const relabel = (c) => {
      const c2 = identityCubie();
      for (let i = 0; i < 8; i++) { c2.cp[piC[i]] = piC[c.cp[i]]; c2.co[piC[i]] = fC[i][c.co[i]]; }
      for (let i = 0; i < 12; i++) { c2.ep[piE[i]] = piE[c.ep[i]]; c2.eo[piE[i]] = fE[i][c.eo[i]]; }
      return c2;
    };
    const c = identityCubie();
    for (let v = 0; v < 2187; v++) { setTwist(c, v); symTwist[si * 2187 + v] = getTwist(relabel(c)); }
    for (let v = 0; v < 495; v++) { setFRtoBR(c, v * 24); symSlice[si * 495 + v] = getSlice(relabel(c)); }
    // Flip under conjugation: eo^s[pi(i)] = eo[i] ^ fE[i][0] ^ fE[ep[i]][0]. fE[j][0] is 0 for
    // UD edges and sS (0/1) for slice edges, so the correction term depends on the slice mask:
    // eo^s[pi(i)] = eo[i] ^ sS*(sliceCubieAt(i) ^ isSlicePos(i)). Encode the 12-bit eo vector
    // with bit (11-i) = eo[i]; flip = (v >> 1) & 2047.
    const sS = fE[8][0];
    for (let flip = 0; flip < 2048; flip++) {
      let parity = 0, x = flip;
      while (x) { parity ^= x & 1; x >>= 1; }
      const v = (flip << 1) | parity; // bit (11-i) = eo[i], i=0..11
      let w = 0;
      for (let i = 0; i < 12; i++) if ((v >> (11 - i)) & 1) w |= 1 << (11 - piE[i]);
      permEo[si * 2048 + flip] = w;
    }
    for (let s = 0; s < 495; s++) {
      const M = SLICE_MASKS[s];
      let K = 0;
      for (let i = 0; i < 12; i++) {
        const k = sS & (((M >> i) & 1) ^ (i >= 8 ? 1 : 0));
        if (k) K |= 1 << (11 - piE[i]);
      }
      flipK[si * 495 + s] = K;
    }
  });
  // Precompute conjugate maxima of the two slice pair tables (exact same bound, fewer lookups).
  SFc = new Int8Array(2048 * 495);
  for (let flip = 0; flip < 2048; flip++) {
    for (let slice = 0; slice < 495; slice++) {
      let best = 0;
      for (let si = 0; si < NSYM; si++) {
        const f = ((permEo[si * 2048 + flip] ^ flipK[si * 495 + slice]) >> 1) & 2047;
        const d = sliceFlip[f * 495 + symSlice[si * 495 + slice]];
        if (d > best) best = d;
      }
      SFc[flip * 495 + slice] = best;
    }
  }
  STc = new Int8Array(2187 * 495);
  for (let twist = 0; twist < 2187; twist++) {
    for (let slice = 0; slice < 495; slice++) {
      let best = 0;
      for (let si = 0; si < NSYM; si++) {
        const d = sliceTwist[symTwist[si * 2187 + twist] * 495 + symSlice[si * 495 + slice]];
        if (d > best) best = d;
      }
      STc[twist * 495 + slice] = best;
    }
  }
}
const dist2 = (corner, edge, sp) => Math.max(
  cornerSlice[corner * 24 + sp],
  edgeSlice[edge * 24 + sp],
  pdbLookup(corner, edge, sp),
);

// ---------- search ----------
// Determinism scope: byte-identical output is guaranteed for complete executions within
// the node budget (all gating is by node counts, never wall clock). Exceptions are logged
// to stderr and placeholders keep every output format-valid regardless.
let nodes = 0;
let nodeLimit = 0;
let outerLimit = 0;   // solveView's budget; tryPhase2 may lower nodeLimit temporarily below this
let budgetHit = false; // set only when the OUTER budget is exhausted (enumeration incomplete)
let bestLen = 99;
let bestMoves = null;
const path1 = new Int8Array(24);
const path2 = new Int8Array(24);
let rootCubie = null;

// canonical move ordering: never same face twice; on one axis only allow the lower face before the higher.
// NEXT1/NEXT2[lastFace+1] precompute the allowed moves (lastFace -1..5 -> index 0..6).
function buildNext(moveList) {
  const out = [];
  for (let last = -1; last < 6; last++) {
    const list = [];
    for (const mv of moveList) {
      const face = (mv / 3) | 0;
      if (face === last) continue;
      if (last >= 0 && face % 3 === last % 3 && face < last) continue;
      list.push(mv);
    }
    out.push(Int8Array.from(list));
  }
  return out;
}
const NEXT1 = buildNext(ALL18);
const NEXT2 = buildNext(MOVES2);
const NEXT2K = NEXT2.map((list) => Int8Array.from(list, (mv) => MOVES2.indexOf(mv)));

function phase2DFS(depth, bound, corner, edge, sp, lastFace, dHere) {
  if (corner === 0 && edge === 0 && sp === 0) return depth;
  if (depth >= bound) return -1;
  if (dHere > bound - depth) return -1;
  if (nodes >= nodeLimit) { if (nodes >= outerLimit) budgetHit = true; return -2; }
  nodes++;
  const ks = NEXT2K[lastFace + 1];
  // order children by resulting dist2 ascending, in per-depth scratch arrays (no allocation)
  const rem = bound - depth - 1;
  const off = depth * 10;
  let cnt = 0;
  for (let i = 0; i < ks.length; i++) {
    const k = ks[i];
    const nc = cornerMove[corner * 10 + k], ne = edgeMove[edge * 10 + k], ns = slicePermMove[sp * 10 + k];
    let nd = Math.max(cornerSlice[nc * 24 + ns], edgeSlice[ne * 24 + ns]);
    if (nd > rem) continue;
    const pd = pdbLookup(nc, ne, ns);
    if (pd > nd) nd = pd;
    if (nd > rem) continue;
    // insertion sort by nd
    let j = cnt++;
    while (j > 0 && ordD[off + j - 1] > nd) {
      ordD[off + j] = ordD[off + j - 1]; ordK[off + j] = ordK[off + j - 1]; ordC[off + j] = ordC[off + j - 1]; ordE[off + j] = ordE[off + j - 1]; ordS[off + j] = ordS[off + j - 1];
      j--;
    }
    ordD[off + j] = nd; ordK[off + j] = k; ordC[off + j] = nc; ordE[off + j] = ne; ordS[off + j] = ns;
  }
  for (let i = 0; i < cnt; i++) {
    path2[depth] = MOVES2[ordK[off + i]];
    const r = phase2DFS(depth + 1, bound, ordC[off + i], ordE[off + i], ordS[off + i], (MOVES2[ordK[off + i]] / 3) | 0, ordD[off + i]);
    if (r >= 0) return r;
    if (r === -2) return -2;
  }
  return -1;
}
const ordD = new Int8Array(240), ordK = new Int8Array(240);
const ordC = new Int32Array(240), ordE = new Int32Array(240), ordS = new Int32Array(240);
function phase2Solve(corner, edge, sp, maxBound, lastFace) {
  const d0 = dist2(corner, edge, sp);
  for (let b = d0; b <= maxBound; b++) {
    const r = phase2DFS(0, b, corner, edge, sp, lastFace, d0);
    if (r >= 0) return r;
    if (r === -2) return -2;
  }
  return -1;
}

// At a phase-1 goal (depth d1), try to complete in phase 2 within the current best total.
const PHASE2_CALL_CAP = 600000;
// In improvement rounds, end a slice shortly after it improves the best (finding beats proving).
let improveStop = false;
function tryPhase2(d1, lastFace) {
  const c = cloneCubie(rootCubie);
  for (let i = 0; i < d1; i++) applyMove(c, path1[i]);
  const corner = getCornerPerm(c), edge = getEdgePermUD(c), sp = getSlicePerm(c);
  const maxBound = bestLen - 1 - d1;
  if (dist2(corner, edge, sp) > maxBound) return;
  const savedLimit = nodeLimit;
  nodeLimit = Math.min(nodeLimit, nodes + PHASE2_CALL_CAP);
  const len2 = phase2Solve(corner, edge, sp, maxBound, lastFace);
  nodeLimit = savedLimit;
  if (len2 >= 0) {
    bestLen = d1 + len2;
    bestMoves = [];
    for (let i = 0; i < d1; i++) bestMoves.push(path1[i]);
    for (let i = 0; i < len2; i++) bestMoves.push(path2[i]);
    if (improveStop) nodeLimit = Math.min(nodeLimit, nodes + 250000);
  }
}

// Single-walk phase-1 enumeration: DFS to phase1Cap, children ordered by dist1c (direction
// per descOrder); at G1 nodes, attempt phase-2 completion under the current best total.
let phase1Cap = 12;
// Child ordering: ascending dist1c finds good solutions fast in cap-12 enumeration; descending
// reaches late-G1-entry improvement paths sooner in cap-13/14 improvement rounds.
let descOrder = false;
const p1D = new Int8Array(240), p1M = new Int8Array(240);
const p1F = new Int32Array(240), p1T = new Int32Array(240), p1S = new Int32Array(240);
function phase1DFS(depth, flip, twist, slice, lastFace, dHere) {
  if (nodes >= nodeLimit) { if (nodes >= outerLimit) budgetHit = true; return; }
  if (dHere === 0) {
    if (depth === 0 || !IN_MOVES2[path1[depth - 1]]) tryPhase2(depth, lastFace);
    if (nodes >= nodeLimit) { if (nodes >= outerLimit) budgetHit = true; return; }
  }
  if (depth >= phase1Cap || depth + 1 >= bestLen) return;
  nodes++;
  const next = NEXT1[lastFace + 1];
  const off = depth * 18;
  const limit = Math.min(phase1Cap - depth - 1, bestLen - depth - 2);
  let cnt = 0;
  for (let i = 0; i < next.length; i++) {
    const mv = next[i];
    const nf = flipMove[flip * 18 + mv], nt = twistMove[twist * 18 + mv], ns = sliceMove[slice * 18 + mv];
    const nd = dist1c(nf, nt, ns, limit);
    if (nd > limit) continue;
    let j = cnt++;
    while (j > 0 && (descOrder ? p1D[off + j - 1] < nd : p1D[off + j - 1] > nd)) {
      p1D[off + j] = p1D[off + j - 1]; p1M[off + j] = p1M[off + j - 1]; p1F[off + j] = p1F[off + j - 1]; p1T[off + j] = p1T[off + j - 1]; p1S[off + j] = p1S[off + j - 1];
      j--;
    }
    p1D[off + j] = nd; p1M[off + j] = mv; p1F[off + j] = nf; p1T[off + j] = nt; p1S[off + j] = ns;
  }
  for (let i = 0; i < cnt; i++) {
    path1[depth] = p1M[off + i];
    phase1DFS(depth + 1, p1F[off + i], p1T[off + i], p1S[off + i], (p1M[off + i] / 3) | 0, p1D[off + i]);
    if (nodes >= nodeLimit) { if (nodes >= outerLimit) budgetHit = true; return; }
  }
}

// Solve one view at the current phase1Cap; bestLen/bestMoves are preset by the caller and updated
// in place. Returns {improved, spent, completed} — completed means the enumeration finished
// within budget (so this view+cap is exhausted at the preset bestLen... note: exhaustion is
// relative to the bestLen in force during the run; later rounds re-run deeper caps anyway).
function solveView(cubie, budget) {
  rootCubie = cubie;
  nodes = 0;
  nodeLimit = budget;
  outerLimit = budget;
  budgetHit = false;
  const flip = getFlip(cubie), twist = getTwist(cubie), slice = getSlice(cubie);
  const savedBest = bestLen;
  phase1DFS(0, flip, twist, slice, -1, dist1c(flip, twist, slice, 99));
  // nodes never exceeds budget (limits are checked before incrementing)
  return { improved: bestLen < savedBest, spent: nodes, completed: !budgetHit };
}

// ---------- rotations (whole-cube) built from facelet geometry ----------
// Facelet index -> 3D: face normal axis and in-face coordinates, derived from the net in the kit header.
function faceletGeom(idx) {
  const face = (idx / 9) | 0, n = idx % 9, r = (n / 3) | 0, col = n % 3;
  // axes: x = R direction, y = U direction, z = F direction. Position of the cubie + normal.
  switch (face) {
    case 0: return { p: [col - 1, 1, r - 1], n: [0, 1, 0] };        // U: rows back->front (F at bottom)
    case 1: return { p: [1, 1 - r, 1 - col], n: [1, 0, 0] };        // R: cols front->back
    case 2: return { p: [col - 1, 1 - r, 1], n: [0, 0, 1] };        // F
    case 3: return { p: [col - 1, -1, 1 - r], n: [0, -1, 0] };      // D: F at top
    case 4: return { p: [-1, 1 - r, col - 1], n: [-1, 0, 0] };      // L: cols back->front
    default: return { p: [1 - col, 1 - r, -1], n: [0, 0, -1] };     // B: cols right->left as seen from back
  }
}
const GEOM_INDEX = new Map();
for (let i = 0; i < 54; i++) {
  const g = faceletGeom(i);
  GEOM_INDEX.set(g.p.join(',') + '|' + g.n.join(','), i);
}
function rotationCubie(rotFn) {
  // rotate the solved cube's facelets, then read the cubie state
  const out = new Array(54);
  for (let i = 0; i < 54; i++) {
    const g = faceletGeom(i);
    const p = rotFn(g.p), n = rotFn(g.n);
    out[GEOM_INDEX.get(p.join(',') + '|' + n.join(','))] = SOLVED_STR[i];
  }
  return fromFacelets(out.join(''));
}
const rotX = (v) => [v[0], -v[2], v[1]];   // +90 deg about +x (R axis): U->F... (y->z, z->-y inverted below by test)
const rotZ = (v) => [-v[1], v[0], v[2]];   // +90 deg about +z (F axis)
// Face permutation for mapping view-frame moves back to the original frame: a view-frame move
// on face g corresponds to the original move on face rho[g], where rho[g] is the face whose
// normal is rotFn^-1 applied to g's normal (view = R c R^-1, so solutions map by R^-1 s R).
const FACE_NORMALS = [[0, 1, 0], [1, 0, 0], [0, 0, 1], [0, -1, 0], [-1, 0, 0], [0, 0, -1]];
function facePermOf(rotFn) {
  const rho = FACE_NORMALS.map((n) => {
    const m = rotFn(n);
    return FACE_NORMALS.findIndex((q) => q[0] === m[0] && q[1] === m[1] && q[2] === m[2]);
  });
  const inv = [];
  rho.forEach((v, i) => { inv[v] = i; });
  return inv;
}
// view = conjugate of cubie by rotation R: view = R^-1 * cubie * R ; solution moves map back via rho
function conjugate(cubie, R) {
  const v = cloneCubie(invertCubie(R));
  multiply(v, cubie);
  multiply(v, R);
  return v;
}
function mapMovesBack(moves, rho) {
  return moves.map((m) => rho[(m / 3) | 0] * 3 + (m % 3));
}

// ---------- solution post-processing ----------
function mergeMoves(moves) {
  let arr = moves.slice();
  let changed = true;
  while (changed) {
    changed = false;
    const out = [];
    for (let i = 0; i < arr.length; i++) {
      if (out.length && ((out[out.length - 1] / 3) | 0) === ((arr[i] / 3) | 0)) {
        const face = (arr[i] / 3) | 0;
        const total = ((out[out.length - 1] % 3) + 1 + (arr[i] % 3) + 1) % 4;
        out.pop();
        if (total !== 0) out.push(face * 3 + total - 1);
        changed = true;
      } else out.push(arr[i]);
    }
    arr = out;
  }
  return arr;
}
function verify(cubie, moves) {
  const c = cloneCubie(cubie);
  for (const m of moves) applyMove(c, m);
  return isSolved(c);
}

// ---------- driver ----------
// Rounds-based search over all cubes under one deterministic node pool:
//   A1: phase1 depth cap 12, every view interleaved across cubes (finds strong solutions)
//   A2: cap 12 completion for views whose enumeration did not finish
//   C:  cap 13 improvement search (bestLen preset, alternating child order, early stop)
//   D:  cap 14 for stragglers if pool remains
// Node counts (never wall clock) gate every round, so two complete runs are byte-identical.
// TOTAL_NODE_BUDGET is a true cap: every round and the fallback draw from one shared pool,
// limits are checked before incrementing, and the pool never goes negative. initTables and
// verification run outside the node pool but are fixed-size; grade-local total stays ~26s/60s.
const TOTAL_NODE_BUDGET = 17000000;

function makeJob(id, cubie) {
  const invBack = (ms) => ms.slice().reverse().map(invMove);
  // 6 distinct views: 3 axes (identity, rotX, rotZ conjugations) x {normal, inverse}.
  // (Rotations about the UD axis give isomorphic searches, so the other 18 rotations add nothing.)
  const RX = rotationCubie(rotX);
  const RZ = rotationCubie(rotZ);
  const rhoX = facePermOf(rotX), rhoZ = facePermOf(rotZ);
  const conjX = conjugate(cubie, RX), conjZ = conjugate(cubie, RZ);
  const views = [
    { cubie, back: (ms) => ms },
    { cubie: invertCubie(cubie), back: invBack },
    { cubie: conjX, back: (ms) => mapMovesBack(ms, rhoX) },
    { cubie: invertCubie(conjX), back: (ms) => mapMovesBack(invBack(ms), rhoX) },
    { cubie: conjZ, back: (ms) => mapMovesBack(ms, rhoZ) },
    { cubie: invertCubie(conjZ), back: (ms) => mapMovesBack(invBack(ms), rhoZ) },
  ];
  return {
    id, cubie, views,
    bestLen: 99,          // pruning bound (pre-merge length in view frame)
    answer: null,         // mapped, merged, verified moves in the original frame
    viewBest: [99, 99, 99, 99, 99, 99],
    done12: [false, false, false, false, false, false],
    done13: [false, false, false, false, false, false],
  };
}

function runView(job, vi, budget) {
  const prevBest = job.bestLen;
  bestLen = job.bestLen;
  bestMoves = null;
  let r = null;
  let accepted = false;
  try {
    r = solveView(job.views[vi].cubie, budget);
    if (r.improved && bestMoves) {
      // back-mapping, merge and verify all run inside the try: any throw lands in
      // the finally below, which restores the pre-call pruning bound.
      const mapped = mergeMoves(job.views[vi].back(bestMoves));
      if (verify(job.cubie, mapped)) {
        accepted = true;
        // Bound soundness: mapped.length === bestLen here. Canonical ordering
        // forbids same-face adjacency inside each phase, and phase 2's first
        // move excludes phase 1's last face, so the concatenated sequence has
        // no adjacent same-face pair in any view (back-mapping is a face
        // bijection / reversal+inversion, both adjacency-preserving). Hence
        // mergeMoves never shortens a search result, the pre-merge bound
        // bestLen equals the post-merge answer length, and no rival with
        // equal pre-merge length can merge to a shorter answer. Regression
        // tests assert job.bestLen === job.answer.length after every runView.
        job.bestLen = bestLen;
        if (job.answer === null || mapped.length < job.answer.length) job.answer = mapped;
        if (mapped.length < job.viewBest[vi]) job.viewBest[vi] = mapped.length;
      } else {
        console.error(`[rubik] ${job.id} view ${vi}: mapped solution failed verification; bestLen restored to ${prevBest}`);
      }
    } else if (r.improved) {
      console.error(`[rubik] ${job.id} view ${vi}: improved flag without moves; bestLen restored to ${prevBest}`);
    }
  } catch (e) {
    console.error(`[rubik] ${job.id} view ${vi}: search/verify error: ${e && e.stack || e}`);
  } finally {
    // Only a verified candidate may tighten the bound; every other path
    // (no improvement, verify failure, exception) restores the snapshot.
    if (!accepted) job.bestLen = prevBest;
  }
  if (!r) return { improved: false, spent: nodes, completed: false };
  if (!accepted && r.improved) return { improved: false, spent: r.spent, completed: r.completed };
  return r;
}

function viewOrder(job) {
  // most promising first: lowest viewBest, tie-break by view index
  return [0, 1, 2, 3, 4, 5].sort((a, b) => job.viewBest[a] - job.viewBest[b] || a - b);
}

function solveAll(jobs) {
  // One shared pool for every round including the fallback: TOTAL_NODE_BUDGET is a true cap.
  // spend is clamped to the remaining pool and the pool is clamped at >= 0 after each debit.
  let pool = TOTAL_NODE_BUDGET;
  const take = (req) => Math.max(0, Math.min(req, pool));
  const debit = (spent) => { pool = Math.max(0, pool - spent); };

  // Round A1: cap 12, interleaved by view across cubes so no cube starves if the pool runs dry.
  phase1Cap = 12;
  let roundPool = take(13000000);
  for (let vi = 0; vi < 6; vi++) {
    for (const job of jobs) {
      if (roundPool <= 0) break;
      if (job.answer !== null && job.answer.length === 0) continue;
      const r = runView(job, vi, Math.min(450000, roundPool));
      roundPool = Math.max(0, roundPool - r.spent); debit(r.spent);
      if (r.completed) job.done12[vi] = true;
    }
  }
  // Round A2: cap 12 completion for unfinished views, most promising first.
  roundPool = take(1000000);
  for (const job of jobs) {
    for (const vi of viewOrder(job)) {
      if (roundPool <= 0) break;
      if (job.done12[vi]) continue;
      const r = runView(job, vi, Math.min(800000, roundPool));
      roundPool = Math.max(0, roundPool - r.spent); debit(r.spent);
      if (r.completed) job.done12[vi] = true;
    }
  }
  // Fallback (before improvement rounds, while pool remains): any cube still unsolved gets a
  // dedicated deep run drawn from the same pool (should not happen for valid scrambles).
  descOrder = false;
  improveStop = false;
  for (const job of jobs) {
    if (job.answer === null && pool > 0) {
      const prevJobBest = job.bestLen;
      const budget = take(8000000);
      bestLen = 99; bestMoves = null;
      let r = null;
      let verified = false;
      try {
        r = solveView(job.cubie, budget);
        if (r.improved && bestMoves) {
          const mapped = mergeMoves(bestMoves);
          if (verify(job.cubie, mapped)) {
            verified = true;
            job.answer = mapped;
            job.bestLen = bestLen; // tighten only after verification completes
          } else {
            console.error(`[rubik] ${job.id} fallback: solution failed verification; bestLen restored to ${prevJobBest}`);
          }
        }
      } catch (e) {
        console.error(`[rubik] ${job.id} fallback error: ${e && e.stack || e}`);
      } finally {
        // Debit in finally so exception paths cannot leak pool accounting:
        // on a throw, `nodes` still holds this run's consumption.
        debit(r ? r.spent : nodes);
        if (!verified) job.bestLen = prevJobBest;
      }
    }
  }
  // Round C: cap 13 improvement search. Per cube (worst best first), try views in an
  // alternating descending/ascending child-order sequence (the two orders reach different
  // improvement paths), stopping a cube after 3 consecutive slices without improvement.
  phase1Cap = 13;
  improveStop = true;
  const cJobs = jobs.filter((j) => j.bestLen > 18).sort((a, b) => b.bestLen - a.bestLen);
  const cSeq = [[1, true], [2, true], [2, false], [3, true], [1, false], [3, false], [0, true], [0, false], [4, true], [5, true]];
  for (const job of cJobs) {
    let misses = 0;
    for (const [vi, desc] of cSeq) {
      if (pool <= 0 || misses >= 2 || job.bestLen <= 18) break;
      descOrder = desc;
      const before = job.bestLen;
      const r = runView(job, vi, take(1900000));
      debit(r.spent);
      if (r.completed) job.done13[vi] = true;
      misses = job.bestLen < before ? 0 : misses + 1;
    }
  }
  // Round D: cap 14 for stragglers if pool remains, best views first.
  phase1Cap = 14;
  descOrder = true;
  for (const job of jobs) {
    if (job.bestLen < 19) continue;
    for (const vi of viewOrder(job).slice(0, 2)) {
      if (pool <= 0) break;
      const r = runView(job, vi, take(2000000));
      debit(r.spent);
    }
  }
}

// ---------- main ----------
// Atomic solution write: temp file in the same directory + rename, so a crash
// mid-write can never leave a truncated solution.txt behind.
function writeSolutionAtomic(dir, content) {
  const tmp = join(dir, 'solution.txt.tmp');
  try {
    writeFileSync(tmp, content);
    renameSync(tmp, join(dir, 'solution.txt'));
  } catch (e) {
    try { unlinkSync(tmp); } catch (_) { /* tmp may not exist */ }
    throw e;
  }
}

const I = process.env.MAKEFUN_INPUT_DIR ?? '/input';
const O = process.env.MAKEFUN_OUTPUT_DIR ?? '/output';
let ids = [];
try { ids = readdirSync(I).sort(); }
catch (e) { console.error(`[rubik] cannot list input dir ${I}: ${e && e.stack || e}`); }
// Placeholders FIRST, before initTables and before any parsing: every id gets
// its output dir and a format-valid solution.txt up front, so no later failure
// (table build, bad input, search crash) can leave an id without a file.
const placeholderOk = new Set();
for (const id of ids) {
  try {
    mkdirSync(join(O, id), { recursive: true });
    writeSolutionAtomic(join(O, id), '\n');
    placeholderOk.add(id);
  } catch (e) {
    console.error(`[rubik] ${id}: cannot create placeholder output: ${e && e.stack || e}`);
  }
}
// Table build after placeholders; on failure the placeholders stay intact and
// solving is skipped (every output remains format-valid).
let tablesReady = false;
if (ids.length > 0) {
  try { initTables(); tablesReady = true; }
  catch (e) { console.error(`[rubik] initTables failed (placeholders kept, solving skipped): ${e && e.stack || e}`); }
}
// Per-ID isolation: read/validate/build each job separately; one malformed
// input affects only itself.
const jobs = [];
for (const id of ids) {
  if (!placeholderOk.has(id)) continue;
  try {
    const cubie = parseCube(readFileSync(join(I, id, 'cube.txt'), 'utf8').trim());
    const job = makeJob(id, cubie);
    if (isSolved(cubie)) job.answer = [];
    jobs.push(job);
  } catch (e) {
    console.error(`[rubik] ${id}: invalid input skipped (placeholder kept): ${e && e.message || e}`);
  }
}
if (tablesReady) {
  try { solveAll(jobs); }
  catch (e) { console.error(`[rubik] solveAll error (answers found so far are still written): ${e && e.stack || e}`); }
}
// Final writes: atomic, per-ID isolated — one id's write failure is logged and
// never blocks the remaining ids.
for (const job of jobs) {
  try {
    mkdirSync(join(O, job.id), { recursive: true });
    writeSolutionAtomic(join(O, job.id), (job.answer ?? []).map(moveName).join(' ') + '\n');
  } catch (e) {
    console.error(`[rubik] ${job.id}: cannot write solution: ${e && e.stack || e}`);
  }
}
