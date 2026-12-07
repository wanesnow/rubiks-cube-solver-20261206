// Original geometric cubie model and two-phase search. No downloaded solver code or tables.
// Tables are generated from face rotations on every fresh run; search stops by work, not time.

const FACES = 'URFDLB';
const NORMALS = [[0, 1, 0], [1, 0, 0], [0, 0, 1], [0, -1, 0], [-1, 0, 0], [0, 0, -1]];
const PHASE2 = [0, 1, 2, 4, 7, 9, 10, 11, 13, 16];
const IS_PHASE2 = new Uint8Array(18);
for (const m of PHASE2) IS_PHASE2[m] = 1;
const WORK_PER_VIEW = 700000;

type Cubie = { cp: Uint8Array; co: Uint8Array; ep: Uint8Array; eo: Uint8Array };
type Sticker = { p: number[]; n: number[] };
const dot = (a: number[], b: number[]) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const key = (p: number[], n: number[]) => p.join(',') + '/' + n.join(',');
const stickers: Sticker[] = [];
const stickerIndex = new Map<string, number>();
for (let face = 0; face < 6; face++) {
  for (let row = 0; row < 3; row++) for (let col = 0; col < 3; col++) {
    const a = col - 1, b = 1 - row;
    const p = [
      [a, 1, -b], [1, b, -a], [a, b, 1],
      [a, -1, b], [-1, b, a], [-a, b, -1],
    ][face];
    const n = NORMALS[face];
    stickerIndex.set(key(p, n), stickers.length);
    stickers.push({ p, n });
  }
}
const faceOf = (n: number[]) => NORMALS.findIndex(v => dot(v, n) === 1);
const faceletAt = (p: number[], n: number[]) => stickerIndex.get(key(p, n))!;
const cornerStickers: number[][] = [];
const edgeStickers: number[][] = [];
// All corner frames have the same handedness, with the U/D sticker first.
for (const y of [1, -1]) for (const x of [1, -1]) for (const z of [1, -1]) {
  const p = [x, y, z], ny = [0, y, 0], nx = [x, 0, 0], nz = [0, 0, z];
  const frame = x * y * z === 1 ? [ny, nx, nz] : [ny, nz, nx];
  cornerStickers.push(frame.map(n => faceletAt(p, n)));
}
for (const y of [1, -1]) {
  for (const p of [[1, y, 0], [0, y, 1], [-1, y, 0], [0, y, -1]]) {
    edgeStickers.push([faceletAt(p, [0, y, 0]), faceletAt(p, [p[0], 0, p[2]])]);
  }
}
for (const x of [1, -1]) for (const z of [1, -1]) {
  const p = [x, 0, z];
  edgeStickers.push([faceletAt(p, [0, 0, z]), faceletAt(p, [x, 0, 0])]);
}
const cornerMasks = cornerStickers.map(s => s.reduce((mask, f) => mask | (1 << ((f / 9) | 0)), 0));
const edgeMasks = edgeStickers.map(s => s.reduce((mask, f) => mask | (1 << ((f / 9) | 0)), 0));
const cornerByMask = new Int8Array(64).fill(-1);
const edgeByMask = new Int8Array(64).fill(-1);
cornerMasks.forEach((mask, i) => cornerByMask[mask] = i);
edgeMasks.forEach((mask, i) => edgeByMask[mask] = i);

function decode(s: string): Cubie {
  const cp = new Uint8Array(8), co = new Uint8Array(8), ep = new Uint8Array(12), eo = new Uint8Array(12);
  for (let i = 0; i < 8; i++) {
    const slots = cornerStickers[i];
    let mask = 0, orientation = 0;
    for (let j = 0; j < 3; j++) {
      const f = FACES.indexOf(s[slots[j]]);
      mask |= 1 << f;
      if (f === 0 || f === 3) orientation = j;
    }
    cp[i] = cornerByMask[mask];
    co[i] = orientation;
  }
  for (let i = 0; i < 12; i++) {
    const slots = edgeStickers[i], a = FACES.indexOf(s[slots[0]]), b = FACES.indexOf(s[slots[1]]);
    ep[i] = edgeByMask[(1 << a) | (1 << b)];
    eo[i] = a === ((edgeStickers[ep[i]][0] / 9) | 0) ? 0 : 1;
  }
  return { cp, co, ep, eo };
}

function clockwise(v: number[], n: number[]) {
  const along = dot(v, n);
  return [
    along * n[0] - n[1] * v[2] + n[2] * v[1],
    along * n[1] - n[2] * v[0] + n[0] * v[2],
    along * n[2] - n[0] * v[1] + n[1] * v[0],
  ];
}
const solved = [...FACES].map(f => f.repeat(9)).join('');
const turns: Cubie[] = [];
for (let face = 0; face < 6; face++) {
  const permutation = new Uint8Array(54), n = NORMALS[face];
  stickers.forEach((s, from) => {
    const to = dot(s.p, n) === 1 ? faceletAt(clockwise(s.p, n), clockwise(s.n, n)) : from;
    permutation[to] = from;
  });
  let state = solved;
  for (let power = 0; power < 3; power++) {
    state = Array.from(permutation, from => state[from]).join('');
    turns.push(decode(state));
  }
}

function inverse(c: Cubie): Cubie {
  const cp = new Uint8Array(8), co = new Uint8Array(8), ep = new Uint8Array(12), eo = new Uint8Array(12);
  for (let i = 0; i < 8; i++) { cp[c.cp[i]] = i; co[c.cp[i]] = (3 - c.co[i]) % 3; }
  for (let i = 0; i < 12; i++) { ep[c.ep[i]] = i; eo[c.ep[i]] = c.eo[i]; }
  return { cp, co, ep, eo };
}

const rotations = [
  (v: number[]) => v,
  (v: number[]) => [v[0], v[2], -v[1]],
  (v: number[]) => [v[1], -v[0], v[2]],
];
const views = rotations.map(rotate => {
  const positions = new Uint8Array(54), colours = new Uint8Array(6), undo = new Uint8Array(6);
  stickers.forEach((s, i) => positions[i] = faceletAt(rotate(s.p), rotate(s.n)));
  NORMALS.forEach((n, i) => { colours[i] = faceOf(rotate(n)); undo[colours[i]] = i; });
  return { positions, colours, undo };
});
function viewCube(s: string, view: number) {
  const v = views[view], out = new Array<string>(54);
  for (let i = 0; i < 54; i++) out[v.positions[i]] = FACES[v.colours[FACES.indexOf(s[i])]];
  return decode(out.join(''));
}

const population = new Uint8Array(4096);
for (let i = 1; i < population.length; i++) population[i] = population[i >> 1] + (i & 1);
const factorial = [1];
for (let i = 1; i <= 12; i++) factorial[i] = factorial[i - 1] * i;
function rank(p: Uint8Array, n: number, offset = 0, base = 0) {
  let result = 0, seen = 0;
  for (let i = 0; i < n; i++) {
    const value = p[offset + i] - base;
    result = result * (n - i) + value - population[seen & ((1 << value) - 1)];
    seen |= 1 << value;
  }
  return result;
}
function unrank(value: number, n: number, out: Uint8Array) {
  let mask = (1 << n) - 1;
  for (let i = 0; i < n; i++) {
    const f = factorial[n - i - 1];
    let digit = (value / f) | 0;
    value %= f;
    let bit = 0;
    for (; bit < n; bit++) if (mask & (1 << bit)) { if (digit === 0) break; digit--; }
    out[i] = bit;
    mask ^= 1 << bit;
  }
}
const sliceMasks: number[] = [];
const sliceRank = new Uint16Array(4096);
for (let mask = 4095; mask >= 0; mask--) if (population[mask] === 4) {
  sliceRank[mask] = sliceMasks.length;
  sliceMasks.push(mask);
}
const orientation = (a: Uint8Array, n: number, base: number) => {
  let value = 0;
  for (let i = 0; i < n; i++) value = value * base + a[i];
  return value;
};
const sliceOf = (ep: Uint8Array) => {
  let mask = 0;
  for (let i = 0; i < 12; i++) if (ep[i] >= 8) mask |= 1 << i;
  return sliceRank[mask];
};

function orientationMoves(n: number, base: number, count: number, corners: boolean) {
  const table = new Uint16Array(count * 18), src = new Uint8Array(n), dst = new Uint8Array(n);
  for (let value = 0; value < count; value++) {
    let x = value, sum = 0;
    for (let i = n - 2; i >= 0; i--) { src[i] = x % base; x = (x / base) | 0; sum += src[i]; }
    src[n - 1] = (base - sum % base) % base;
    for (let m = 0; m < 18; m++) {
      const perm = corners ? turns[m].cp : turns[m].ep, delta = corners ? turns[m].co : turns[m].eo;
      for (let i = 0; i < n; i++) dst[i] = (src[perm[i]] + delta[i]) % base;
      table[value * 18 + m] = orientation(dst, n - 1, base);
    }
  }
  return table;
}
function permutationMoves(n: number, moves: number[], corners: boolean, slice = false) {
  const count = factorial[n], width = moves.length, table = new Uint16Array(count * width);
  const src = new Uint8Array(n), dst = new Uint8Array(n);
  for (let value = 0; value < count; value++) {
    unrank(value, n, src);
    for (let k = 0; k < width; k++) {
      const t = turns[moves[k]], perm = corners ? t.cp : t.ep;
      for (let i = 0; i < n; i++) dst[i] = src[perm[i + (slice ? 8 : 0)] - (slice ? 8 : 0)];
      table[value * width + k] = rank(dst, n);
    }
  }
  return table;
}
function sliceMoves() {
  const table = new Uint16Array(495 * 18);
  for (let value = 0; value < 495; value++) for (let m = 0; m < 18; m++) {
    let mask = 0;
    for (let i = 0; i < 12; i++) if (sliceMasks[value] & (1 << turns[m].ep[i])) mask |= 1 << i;
    table[value * 18 + m] = sliceRank[mask];
  }
  return table;
}
function distances(a: Uint16Array, b: Uint16Array, width: number, bCount: number, queue: Uint32Array) {
  const data = new Uint8Array((a.length / width) * bCount).fill(255);
  let head = 0, tail = 1;
  queue[0] = 0;
  data[0] = 0;
  while (head < tail) {
    const value = queue[head++], ai = ((value / bCount) | 0) * width, bi = (value % bCount) * width;
    const distance = data[value] + 1;
    for (let m = 0; m < width; m++) {
      const next = a[ai + m] * bCount + b[bi + m];
      if (data[next] === 255) { data[next] = distance; queue[tail++] = next; }
    }
  }
  return data;
}

export class Solver {
  twistMove = orientationMoves(8, 3, 2187, true);
  flipMove = orientationMoves(12, 2, 2048, false);
  sliceMove = sliceMoves();
  cornerMove = permutationMoves(8, Array.from({ length: 18 }, (_, i) => i), true);
  edgeMove = permutationMoves(8, PHASE2, false);
  slicePermutationMove = permutationMoves(4, PHASE2, false, true);
  cornerPhase2Move = new Uint16Array(40320 * 10);
  twistSlice: Uint8Array;
  flipSlice: Uint8Array;
  cornerSlice: Uint8Array;
  edgeSlice: Uint8Array;
  path1 = new Uint8Array(32);
  path2 = new Uint8Array(32);
  edgeA = new Uint8Array(12);
  edgeB = new Uint8Array(12);
  root!: Cubie;
  rootCorner = 0;
  depth1 = 0;
  length2 = 0;
  work = 0;
  first = false;
  best: number[] = [];
  view = 0;
  inverted = false;

  constructor() {
    for (let c = 0; c < 40320; c++) for (let m = 0; m < 10; m++) this.cornerPhase2Move[c * 10 + m] = this.cornerMove[c * 18 + PHASE2[m]];
    const queue = new Uint32Array(2187 * 495);
    this.twistSlice = distances(this.twistMove, this.sliceMove, 18, 495, queue);
    this.flipSlice = distances(this.flipMove, this.sliceMove, 18, 495, queue);
    this.cornerSlice = distances(this.cornerPhase2Move, this.slicePermutationMove, 10, 24, queue);
    this.edgeSlice = distances(this.edgeMove, this.slicePermutationMove, 10, 24, queue);
  }

  phase2(c: number, e: number, s: number, remaining: number, last: number, at: number): boolean {
    if (c === 0 && e === 0 && s === 0) { this.length2 = at; return true; }
    if (remaining === 0) return false;
    const ci = c * 10, ei = e * 10, si = s * 10;
    for (let k = 0; k < 10; k++) {
      const m = PHASE2[k], face = (m / 3) | 0;
      if (face === last || face === last - 3) continue;
      if (this.work === 0) return false;
      this.work--;
      const nc = this.cornerPhase2Move[ci + k], ne = this.edgeMove[ei + k], ns = this.slicePermutationMove[si + k];
      if (this.cornerSlice[nc * 24 + ns] >= remaining || this.edgeSlice[ne * 24 + ns] >= remaining) continue;
      this.path2[at] = m;
      if (this.phase2(nc, ne, ns, remaining - 1, face, at + 1)) return true;
    }
    return false;
  }

  finish(last: number): boolean {
    let a = this.edgeA, b = this.edgeB, c = this.rootCorner;
    a.set(this.root.ep);
    for (let i = 0; i < this.depth1; i++) {
      const m = this.path1[i], perm = turns[m].ep;
      c = this.cornerMove[c * 18 + m];
      for (let j = 0; j < 12; j++) b[j] = a[perm[j]];
      const swap = a; a = b; b = swap;
    }
    const e = rank(a, 8), s = rank(a, 4, 8, 8);
    const lower = Math.max(this.cornerSlice[c * 24 + s], this.edgeSlice[e * 24 + s]);
    const upper = this.first ? 18 : Math.min(18, this.best.length - this.depth1 - 1);
    for (let d = lower; d <= upper && this.work > 0; d++) {
      if (!this.phase2(c, e, s, d, last, 0)) continue;
      const found: number[] = [];
      for (let i = 0; i < this.depth1; i++) found.push(this.path1[i]);
      for (let i = 0; i < this.length2; i++) found.push(this.path2[i]);
      if (this.inverted) { found.reverse(); for (let i = 0; i < found.length; i++) found[i] = ((found[i] / 3) | 0) * 3 + 2 - found[i] % 3; }
      const undo = views[this.view].undo;
      this.best = found.map(m => undo[(m / 3) | 0] * 3 + m % 3);
      return this.first || this.best.length <= 14;
    }
    return false;
  }

  phase1(t: number, f: number, s: number, remaining: number, last: number, at: number): boolean {
    if (remaining === 0) return t === 0 && f === 0 && s === 0 && this.finish(last);
    const ti = t * 18, fi = f * 18, si = s * 18;
    for (let m = 0; m < 18; m++) {
      const face = (m / 3) | 0;
      if (face === last || face === last - 3 || (remaining === 1 && IS_PHASE2[m])) continue;
      if (this.work === 0) return false;
      this.work--;
      const nt = this.twistMove[ti + m], nf = this.flipMove[fi + m], ns = this.sliceMove[si + m];
      if (this.twistSlice[nt * 495 + ns] >= remaining || this.flipSlice[nf * 495 + ns] >= remaining) continue;
      this.path1[at] = m;
      if (this.phase1(nt, nf, ns, remaining - 1, face, at + 1)) return true;
    }
    return false;
  }

  search(root: Cubie, view: number, inverted: boolean, first: boolean, work: number) {
    this.root = root;
    this.rootCorner = rank(root.cp, 8);
    this.view = view;
    this.inverted = inverted;
    this.first = first;
    this.work = work;
    const t = orientation(root.co, 7, 3), f = orientation(root.eo, 11, 2), s = sliceOf(root.ep);
    const lower = Math.max(this.twistSlice[t * 495 + s], this.flipSlice[f * 495 + s]);
    for (let d = lower; d <= 12 && this.work > 0 && (first || d < this.best.length); d++) {
      this.depth1 = d;
      if (this.phase1(t, f, s, d, -1, 0)) break;
    }
  }

  solve(facelets: string): string {
    const roots = views.map((_, i) => viewCube(facelets, i));
    this.best = [];
    this.search(roots[0], 0, false, true, 1000000);
    // A valid cube always has a phase-one path of at most 12 and phase-two path of at most 18.
    // The uncapped correctness fallback is only used if the initial fixed-work probe found none.
    if (this.best.length === 0 && (this.rootCorner !== 0 || roots[0].ep.some((v, i) => v !== i) || roots[0].co.some(v => v !== 0) || roots[0].eo.some(v => v !== 0))) {
      this.search(roots[0], 0, false, true, Number.MAX_SAFE_INTEGER);
    }
    for (let v = 0; v < 3 && this.best.length > 14; v++) {
      this.search(roots[v], v, false, false, WORK_PER_VIEW);
      if (this.best.length > 14) this.search(inverse(roots[v]), v, true, false, WORK_PER_VIEW);
    }
    return this.best.map(m => FACES[(m / 3) | 0] + ['', '2', "'"][m % 3]).join(' ');
  }
}
