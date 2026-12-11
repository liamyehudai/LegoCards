/*
 * cardcore.js — geometry, collision and joint logic for the slot-card simulator.
 *
 * No dependencies. Loads as a classic <script> (exposes window.CardCore) and as a
 * CommonJS module (require('./cardcore.js')), so the exact code the simulator runs
 * is the code the Node tests exercise.
 *
 * Conventions
 *   - Lengths are millimetres unless a name says otherwise.
 *   - Card positions are in SLOT UNITS: 1 unit = the pitch (slot-to-slot spacing).
 *   - World is Z-up, ground is z = 0.
 *   - Card local frame: u runs along the `cols` edge, v along the `rows` edge,
 *     w is the sheet normal. R is a 3x3 signed-permutation matrix (row-major)
 *     taking local -> world. card.c is the card's centre (slot units).
 *   - Because every rotation is a multiple of 90°, every card is a union of
 *     axis-aligned boxes in world space, so collision tests are exact.
 */
(function (root, factory) {
  if (typeof module === 'object' && module.exports) module.exports = factory();
  else root.CardCore = factory();
})(typeof globalThis !== 'undefined' ? globalThis : this, function () {
  'use strict';

  const EPS = 1e-6;       // mm: faces that merely touch are not collisions
  const SEAT_TOL = 1e-3;  // mm: a joint is "seated" when engagement == 2 x depth

  // Recommended starting point: the pitch from LegoCardExample.svg (54 pt = 0.75 in),
  // common 3 mm acrylic, a snug 0.1 mm fit, slot bottoms 1/4 pitch in from the grid line,
  // and edges trimmed t/2 inside the grid line (centre-line design, see derive()).
  const DEFAULTS = Object.freeze({
    pitch: 19.05, thickness: 3.0, clearance: 0.1, depthFrac: 0.25, cols: 3, rows: 2, edgeInset: 1, halfSlots: 0, roundCorners: 1, cornerRadius: 3,
    symbols: Object.freeze({ on: 1, kinds: Object.freeze(['club', 'diamond', 'heart', 'spade', 'money', 'pig', 'asterisk', 'G', 'a', 'infinity', 'eye', 'weave']), mode: 'random', seed: 7, size: 0.8, vertical: 1 }),
  });
  // LegoCardExample.svg read at 72 units/inch: 0.75" pitch, 0.1" slot, 0.25" (1/3 pitch) deep,
  // edges on the grid line.
  const ORIGINAL_SVG = Object.freeze({
    pitch: 19.05, thickness: 2.54, clearance: 0, depthFrac: 1 / 3, cols: 3, rows: 2, edgeInset: 0, halfSlots: 0, roundCorners: 0, cornerRadius: 3,
    symbols: Object.freeze({ on: 0, kinds: Object.freeze(['club', 'diamond', 'heart', 'spade', 'money', 'pig', 'asterisk', 'G', 'a', 'infinity', 'eye', 'weave']), mode: 'random', seed: 7, size: 0.8, vertical: 1 }),
  });

  // ---------------------------------------------------------------- math helpers
  const I3 = [1, 0, 0, 0, 1, 0, 0, 0, 1];
  const ROT = { // +90° right-handed rotations about world axes
    x: [1, 0, 0, 0, 0, -1, 0, 1, 0],
    y: [0, 0, 1, 0, 1, 0, -1, 0, 0],
    z: [0, -1, 0, 1, 0, 0, 0, 0, 1],
  };
  const AX = {
    '+x': [1, 0, 0], '-x': [-1, 0, 0], '+y': [0, 1, 0],
    '-y': [0, -1, 0], '+z': [0, 0, 1], '-z': [0, 0, -1],
  };

  function z0(x) { return x === 0 ? 0 : x; } // normalise -0
  function round9(x) { return z0(Math.round(x * 1e9) / 1e9); }
  function matMul(A, B) {
    const C = new Array(9);
    for (let r = 0; r < 3; r++) for (let c = 0; c < 3; c++) {
      C[r * 3 + c] = z0(A[r * 3] * B[c] + A[r * 3 + 1] * B[3 + c] + A[r * 3 + 2] * B[6 + c]);
    }
    return C;
  }
  function transpose(A) { return [A[0], A[3], A[6], A[1], A[4], A[7], A[2], A[5], A[8]]; }
  function apply(R, v) {
    return [
      z0(R[0] * v[0] + R[1] * v[1] + R[2] * v[2]),
      z0(R[3] * v[0] + R[4] * v[1] + R[5] * v[2]),
      z0(R[6] * v[0] + R[7] * v[1] + R[8] * v[2]),
    ];
  }
  function det(R) {
    return R[0] * (R[4] * R[8] - R[5] * R[7]) - R[1] * (R[3] * R[8] - R[5] * R[6]) + R[2] * (R[3] * R[7] - R[4] * R[6]);
  }
  function cross(a, b) {
    return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
  }
  function column(R, j) { return [R[j], R[3 + j], R[6 + j]]; }
  function axisOf(v) { return v[0] ? 0 : v[1] ? 1 : 2; }
  function normalAxis(R) { return axisOf(column(R, 2)); }

  /** Orientation whose local u axis points along `uAxis` and v along `vAxis` ('+x', '-z', ...). */
  function orient(uAxis, vAxis) {
    const u = AX[uAxis], v = AX[vAxis];
    if (!u || !v) throw new Error('bad axis name');
    const w = cross(u, v);
    if (!w[0] && !w[1] && !w[2]) throw new Error('u and v must be perpendicular');
    return [u[0], v[0], w[0], u[1], v[1], w[1], u[2], v[2], w[2]].map(z0);
  }

  /** All 24 proper orientations reachable by 90° turns. */
  function allOrientations() {
    const seen = new Map([[I3.join(), I3]]);
    const queue = [I3];
    while (queue.length) {
      const M = queue.shift();
      for (const a of 'xyz') {
        const N = matMul(ROT[a], M);
        const k = N.join();
        if (!seen.has(k)) { seen.set(k, N); queue.push(N); }
      }
    }
    return [...seen.values()];
  }

  // ---------------------------------------------------------------- design numbers
  /** Coarsest grid (in slots) on which every seated joint lands. */
  function gridFor(depthFrac) {
    const overlap = 2 * depthFrac; // slot units
    for (let q = 2; q <= 96; q += 2) {
      if (Math.abs(q * overlap - Math.round(q * overlap)) < 1e-6) return { step: 1 / q, q, exact: true };
    }
    return { step: 1 / 96, q: 96, exact: false };
  }

  function f2(x) { return (Math.round(x * 100) / 100).toFixed(2); }

  /*
   * Grid model. A card's footprint is cols x rows grid cells. Sheets sit on grid planes, and
   * slot bottoms sit depthFrac*pitch in from the grid line, so seats always land on the grid.
   * With edgeInset, every cut edge stops t/2 inside its grid line ("centre-line design"):
   * an edge that lands on another card's centre plane then meets that card's face instead of
   * running half a sheet into it. That is what makes corners, shelves and cards standing on
   * flat cards fit, i.e. building on all three axes. The ground behaves like a flat card at z=0.
   * With halfSlots, every edge gets a slot every half pitch (the first still half a pitch in from
   * the corner), so a crossing card seats at every position on the half-slot grid.
   */
  function derive(p) {
    const S = p.pitch, t = p.thickness;
    const slotW = t + p.clearance;            // slot width = sheet + fit allowance
    const e = p.edgeInset ? t / 2 : 0;        // edge trim inside the grid line
    const d = p.depthFrac * S;                // slot bottom, measured from the grid line
    const dp = d - e;                         // slot depth as cut, measured from the card edge
    const W = p.cols * S, H = p.rows * S;     // grid footprint
    const Wcut = W - 2 * e, Hcut = H - 2 * e; // card as cut
    const edgeMargin = S / 2 - e - slotW / 2; // cut edge -> first slot wall
    const cornerWeb = edgeMargin - dp;        // slot bottom -> wall of the perpendicular slot (= S/2 - slotW/2 - d)
    const slotStep = p.halfSlots ? S / 2 : S; // slot-to-slot spacing along an edge
    const tab = slotStep - slotW;             // material between neighbouring slots
    const spine = Math.min(W, H) - 2 * d;     // material left between opposite slots
    const overlap = 2 * dp;                   // engagement of a seated cross-lap
    const rise = p.rows - 2 * p.depthFrac;    // slots between stacked crossing layers
    const minPitch = Math.max((t + slotW / 2) / (0.5 - p.depthFrac), (t + slotW) * (S / slotStep)); // web and tabs >= t
    const grid = gridFor(p.depthFrac);

    const issues = [];
    if (tab <= 0) issues.push(['error', `Slots (${f2(slotW)} mm) are as wide as their spacing, so neighbouring slots merge.`]);
    else if (tab < t) issues.push(['warn', `The tabs between slots (${f2(tab)} mm) are narrower than the sheet and can chip. Use a pitch of at least ${f2(minPitch)} mm${p.halfSlots ? ' or one slot per cell' : ''}.`]);
    if (cornerWeb <= 0) {
      issues.push(['error', `Slots are too deep. The edge slots run into the side slots and the corners fall off. Keep the depth under ${f2(edgeMargin)} mm.`]);
    } else if (cornerWeb < 1) {
      issues.push(['error', `Corner web is only ${f2(cornerWeb)} mm, too thin to survive cutting.`]);
    } else if (cornerWeb < t - 1e-9) {
      issues.push(['warn', `Corner web (${f2(cornerWeb)} mm) is thinner than the sheet, so acrylic may crack at the corners. Use a pitch of at least ${f2((t + slotW / 2) / (0.5 - p.depthFrac))} mm or shallower slots.`]);
    }
    if (dp <= 0) issues.push(['error', `The ${f2(e)} mm edge trim is deeper than the slots (${f2(d)} mm), so nothing interlocks. Deepen the slots or use a thinner sheet.`]);
    else if (dp < t) issues.push(['warn', `Shallow joint: slots are cut ${f2(dp)} mm deep, less than the sheet is thick. Joints will wobble; a larger pitch makes them deeper.`]);
    if (!e) issues.push(['info', 'Edges sit on the grid lines, so wherever an edge lands on another card\u2019s centre plane (a shelf beside a crossing layer, a corner, a card standing on a flat card) the two overlap by half a sheet. Trim edges to fix.']);
    if (spine < t) issues.push(['warn', `Only ${f2(spine)} mm of card is left between opposite slots.`]);
    if (!grid.exact) {
      issues.push(['warn', `Seated cards don't land on a clean grid (joint overlap = ${(2 * p.depthFrac).toFixed(3)} slots). Use a depth like ¼ or ⅓ of the pitch.`]);
    } else if (grid.q > 2) {
      issues.push(['info', `Seated cards land on a 1/${grid.q}-slot grid. A depth of ¼ pitch puts every joint on the ½-slot grid.`]);
    }
    if (p.clearance === 0) issues.push(['info', 'Zero clearance means a press fit. The real fit depends on laser kerf and sheet tolerance, so cut a test comb first.']);
    else if (p.clearance > 0.4) issues.push(['warn', `A clearance of ${f2(p.clearance)} mm is loose and the cards will rattle.`]);

    // Rounded corners (like a playing card). The arc must end on straight edge before the first
    // slot, so the radius is capped at 3/4 of the edge margin.
    const rMax = Math.max(0, 0.75 * edgeMargin);
    const rWant = p.roundCorners === undefined || p.roundCorners ? Math.max(0, +p.cornerRadius >= 0 ? +p.cornerRadius : 3) : 0;
    const radius = Math.min(rWant, rMax);
    if (rWant > rMax + 1e-9) issues.push(['info', `Corner radius limited to ${f2(rMax)} mm so the rounding stops short of the first slot.`]);

    const valid = tab > 0 && cornerWeb > 0 && dp > 0;
    return { S, t, slotW, radius, rMax, slotStep, e, ground: e, d, dp, W, H, Wcut, Hcut, edgeMargin, cornerWeb, tab, spine, overlap, rise, minPitch, grid, issues, valid };
  }

  // ---------------------------------------------------------------- card outline
  /**
   * Outline polygon in grid coordinates (origin at the footprint's bottom-left grid corner,
   * v up, counter-clockwise). The cut edge sits D.e inside the grid line. Every edge cell gets
   * a slot centred on it (exactly like LegoCardExample.svg when edgeInset = 0), plus one on
   * every cell boundary between them when halfSlots is on.
   */
  function profile(p) {
    const D = derive(p);
    const S = p.pitch, W = D.W, H = D.H, d = D.d, e = D.e, hw = D.slotW / 2;
    const cut = D.dp > 1e-9; // a slot shallower than the trim doesn't exist
    const pts = [], slots = [];
    // slot centres along an edge n cells long: mid-cell, or every half pitch with halfSlots
    const along = n => (p.halfSlots
      ? Array.from({ length: 2 * n - 1 }, (_, k) => (k + 1) * S / 2)
      : Array.from({ length: n }, (_, i) => (i + 0.5) * S));
    const slot = (edge, at, dir, rect, notch) => {
      if (!cut) return;
      slots.push({ edge, at, dir, rect });
      pts.push(...notch);
    };
    pts.push([e, e]);
    for (const c of along(p.cols)) { // bottom edge, slots open downward
      slot('bottom', [c, e], [0, 1], [c - hw, e, c + hw, d], [[c - hw, e], [c - hw, d], [c + hw, d], [c + hw, e]]);
    }
    pts.push([W - e, e]);
    for (const c of along(p.rows)) { // right edge
      slot('right', [W - e, c], [-1, 0], [W - d, c - hw, W - e, c + hw], [[W - e, c - hw], [W - d, c - hw], [W - d, c + hw], [W - e, c + hw]]);
    }
    pts.push([W - e, H - e]);
    for (const c of along(p.cols).reverse()) { // top edge
      slot('top', [c, H - e], [0, -1], [c - hw, H - d, c + hw, H - e], [[c + hw, H - e], [c + hw, H - d], [c - hw, H - d], [c - hw, H - e]]);
    }
    pts.push([e, H - e]);
    for (const c of along(p.rows).reverse()) { // left edge
      slot('left', [e, c], [1, 0], [e, c - hw, d, c + hw], [[e, c + hw], [d, c + hw], [d, c - hw], [e, c - hw]]);
    }
    return { pts, outline: roundCorners(pts, D.radius), radius: D.radius, slots, W, H, e };
  }

  /**
   * Replace the four outer corners of an outline (the vertices on its bounding box corners) with
   * quarter-circle arcs of radius r, flattened into chords about 0.2 mm long.
   */
  function roundCorners(pts, r) {
    if (!(r > 1e-9)) return pts;
    const xs = pts.map(q => q[0]), ys = pts.map(q => q[1]);
    const x0 = Math.min(...xs), x1 = Math.max(...xs), y0 = Math.min(...ys), y1 = Math.max(...ys);
    const isCorner = ([x, y]) => (Math.abs(x - x0) < 1e-9 || Math.abs(x - x1) < 1e-9) && (Math.abs(y - y0) < 1e-9 || Math.abs(y - y1) < 1e-9);
    const n = Math.max(4, Math.ceil((r * Math.PI) / 2 / 0.2));
    const out = [];
    pts.forEach((c, i) => {
      if (!isCorner(c)) { out.push(c); return; }
      const a = pts[(i - 1 + pts.length) % pts.length], b = pts[(i + 1) % pts.length];
      const ua = [Math.sign(a[0] - c[0]), Math.sign(a[1] - c[1])], ub = [Math.sign(b[0] - c[0]), Math.sign(b[1] - c[1])];
      const cx = c[0] + r * (ua[0] + ub[0]), cy = c[1] + r * (ua[1] + ub[1]);       // arc centre
      const t0 = Math.atan2(c[1] + r * ua[1] - cy, c[0] + r * ua[0] - cx);          // start: tangent point on the incoming edge
      let dt = Math.atan2(c[1] + r * ub[1] - cy, c[0] + r * ub[0] - cx) - t0;       // end: tangent point on the outgoing edge
      if (dt > Math.PI) dt -= 2 * Math.PI; else if (dt < -Math.PI) dt += 2 * Math.PI;
      for (let k = 0; k <= n; k++) {
        const t = t0 + (dt * k) / n;
        out.push(k === 0 ? [c[0] + r * ua[0], c[1] + r * ua[1]] : k === n ? [c[0] + r * ub[0], c[1] + r * ub[1]] : [cx + r * Math.cos(t), cy + r * Math.sin(t)]);
      }
    });
    return out;
  }

  function uniq(vals) {
    const s = vals.slice().sort((a, b) => a - b), out = [];
    for (const v of s) if (!out.length || v - out[out.length - 1] > 1e-9) out.push(v);
    return out;
  }

  /** Split the outline into solid grid cells and merge them into rectangles. */
  function decompose(prof) {
    const xs = prof.pts.map(q => q[0]), ys = prof.pts.map(q => q[1]);
    const x0 = Math.min(...xs), x1 = Math.max(...xs), y0 = Math.min(...ys), y1 = Math.max(...ys);
    for (const s of prof.slots) { xs.push(s.rect[0], s.rect[2]); ys.push(s.rect[1], s.rect[3]); }
    const X = uniq(xs).filter(x => x >= x0 - 1e-9 && x <= x1 + 1e-9);
    const Y = uniq(ys).filter(y => y >= y0 - 1e-9 && y <= y1 + 1e-9);
    const nx = X.length - 1, ny = Y.length - 1;
    const solid = [];
    for (let j = 0; j < ny; j++) {
      const cy = (Y[j] + Y[j + 1]) / 2, row = [];
      for (let i = 0; i < nx; i++) {
        const cx = (X[i] + X[i + 1]) / 2;
        row.push(!prof.slots.some(s => cx > s.rect[0] && cx < s.rect[2] && cy > s.rect[1] && cy < s.rect[3]));
      }
      solid.push(row);
    }
    const rects = [];
    let open = new Map();
    for (let j = 0; j <= ny; j++) {
      const runs = new Map();
      if (j < ny) {
        let i = 0;
        while (i < nx) {
          if (!solid[j][i]) { i++; continue; }
          let k = i;
          while (k < nx && solid[j][k]) k++;
          runs.set(i + ',' + k, [i, k]);
          i = k;
        }
      }
      const next = new Map();
      for (const [key, r] of open) {
        if (runs.has(key)) next.set(key, r);
        else rects.push([X[r.i0], Y[r.j0], X[r.i1], Y[j]]);
      }
      for (const [key, [i0, i1]] of runs) if (!next.has(key)) next.set(key, { i0, i1, j0: j });
      open = next;
    }
    return { rects, X, Y, solid };
  }

  /** Number of separate pieces the outline falls into (1 = one card). */
  function countPieces(dec) {
    const { solid } = dec, ny = solid.length, nx = ny ? solid[0].length : 0;
    const seen = solid.map(r => r.map(() => false));
    let pieces = 0;
    for (let j = 0; j < ny; j++) for (let i = 0; i < nx; i++) {
      if (!solid[j][i] || seen[j][i]) continue;
      pieces++;
      const stack = [[i, j]];
      seen[j][i] = true;
      while (stack.length) {
        const [a, b] = stack.pop();
        for (const [da, db] of [[1, 0], [-1, 0], [0, 1], [0, -1]]) {
          const x = a + da, y = b + db;
          if (x >= 0 && y >= 0 && x < nx && y < ny && solid[y][x] && !seen[y][x]) { seen[y][x] = true; stack.push([x, y]); }
        }
      }
    }
    return pieces;
  }

  /** Everything the simulator needs about one card design, in card-centred local coordinates. */
  function buildGeometry(p) {
    const D = derive(p);
    const prof = profile(p);
    const dec = decompose(prof);
    const cx = D.W / 2, cy = D.H / 2, ht = p.thickness / 2;
    const pieces = countPieces(dec);
    if (pieces > 1 && !D.issues.some(i => i[0] === 'error')) {
      D.issues.unshift(['error', `The outline falls apart into ${pieces} pieces.`]);
    }
    return {
      p: { ...p },
      D,
      prof,
      pieces,
      localBoxes: dec.rects.map(r => [r[0] - cx, r[1] - cy, -ht, r[2] - cx, r[3] - cy, ht]),
      localBounds: [-(cx - D.e), -(cy - D.e), -ht, cx - D.e, cy - D.e, ht],
      centeredPts: prof.outline.map(q => [q[0] - cx, q[1] - cy]), // as cut, corners rounded
      holes: Object.fromEntries(SYMBOL_KINDS.map(k => [k, symbolHole(p, k, D)])),
      slots: prof.slots.map(s => ({
        edge: s.edge,
        at: [s.at[0] - cx, s.at[1] - cy, 0],        // slot mouth centre (mm, local)
        dir: [s.dir[0], s.dir[1], 0],                // inward insertion direction
        side: [Math.abs(s.dir[1]), Math.abs(s.dir[0]), 0], // slot-width direction
      })),
    };
  }

  // ---------------------------------------------------------------- placement
  function xform(R, cm, b) {
    const out = [0, 0, 0, 0, 0, 0];
    for (let i = 0; i < 3; i++) for (let j = 0; j < 3; j++) {
      const s = R[i * 3 + j];
      if (!s) continue;
      if (s > 0) { out[i] = cm[i] + b[j]; out[i + 3] = cm[i] + b[j + 3]; }
      else { out[i] = cm[i] - b[j + 3]; out[i + 3] = cm[i] - b[j]; }
    }
    return out;
  }

  /** World-space boxes (mm) for a card: [minx,miny,minz,maxx,maxy,maxz]. */
  function cardBoxes(card, G) {
    const S = G.p.pitch, cm = [card.c[0] * S, card.c[1] * S, card.c[2] * S];
    return { boxes: G.localBoxes.map(b => xform(card.R, cm, b)), bounds: xform(card.R, cm, G.localBounds) };
  }

  /** Half-size of the card along each world axis, in slots (0 along the sheet normal). */
  function halfExtents(R, p) {
    const L = [p.cols / 2, p.rows / 2, 0], out = [0, 0, 0];
    for (let i = 0; i < 3; i++) for (let j = 0; j < 3; j++) if (R[i * 3 + j]) out[i] = L[j];
    return out;
  }

  /** Anchor = min corner along in-plane axes, sheet mid-plane along the normal (slots). */
  function anchorOf(card, p) {
    const n = normalAxis(card.R), he = halfExtents(card.R, p);
    return card.c.map((v, i) => (i === n ? round9(v) : round9(v - he[i])));
  }
  function centerFromAnchor(R, anchor, p) {
    const n = normalAxis(R), he = halfExtents(R, p);
    return anchor.map((v, i) => (i === n ? round9(v) : round9(v + he[i])));
  }
  function place(p, uAxis, vAxis, anchor, color) {
    const R = orient(uAxis, vAxis);
    return { R, c: centerFromAnchor(R, anchor, p), color: color || 'clear' };
  }

  // Rotations pivot about the centre of the edge cell nearest the card's centre.
  // That point sits on a slot crossing, so a 90° turn maps slot lines onto slot lines
  // and a card that was aligned with the slot lattice stays aligned.
  function pivotLocal(p) { return [p.cols % 2 ? 0 : -0.5, p.rows % 2 ? 0 : -0.5, 0]; }
  function rotateCard(card, axis, dir, p) {
    const Q = dir > 0 ? ROT[axis] : transpose(ROT[axis]);
    const off = apply(card.R, pivotLocal(p));
    const pivot = [card.c[0] + off[0], card.c[1] + off[1], card.c[2] + off[2]];
    const r = apply(Q, [-off[0], -off[1], -off[2]]);
    return { ...card, R: matMul(Q, card.R), c: [0, 1, 2].map(i => round9(pivot[i] + r[i])) };
  }
  /** Lift a card by whole slots until it is not below the ground. */
  function groundLift(card, G) {
    const b = cardBoxes(card, G).bounds, g = G.D.ground;
    if (b[2] >= g - EPS) return card;
    const k = Math.ceil((g - b[2]) / G.p.pitch - 1e-9);
    return { ...card, c: [card.c[0], card.c[1], round9(card.c[2] + k)] };
  }

  // ---------------------------------------------------------------- collision + joints
  function ov(a, b, i) { return Math.min(a[i + 3], b[i + 3]) - Math.max(a[i], b[i]); }
  function isect(a, b) {
    return [Math.max(a[0], b[0]), Math.max(a[1], b[1]), Math.max(a[2], b[2]),
      Math.min(a[3], b[3]), Math.min(a[4], b[4]), Math.min(a[5], b[5])];
  }
  function boxesCollide(A, B) {
    if (ov(A.bounds, B.bounds, 0) <= EPS || ov(A.bounds, B.bounds, 1) <= EPS || ov(A.bounds, B.bounds, 2) <= EPS) return false;
    for (const a of A.boxes) for (const b of B.boxes) {
      if (ov(a, b, 0) > EPS && ov(a, b, 1) > EPS && ov(a, b, 2) > EPS) return true;
    }
    return false;
  }
  function pairCollides(cardA, cardB, G) { return boxesCollide(cardBoxes(cardA, G), cardBoxes(cardB, G)); }
  function cardCollides(idx, cards, G, others) {
    const me = cardBoxes(cards[idx], G);
    const list = others || cards.map((_, i) => i);
    for (const j of list) if (j !== idx && boxesCollide(me, cardBoxes(cards[j], G))) return true;
    return false;
  }

  /**
   * Full scene analysis.
   *  collisions: material overlapping material (with the overlap boxes)
   *  joints:     perpendicular cards whose sheets pass through each other's slots
   *              (seated = engagement equals 2 x slot depth)
   *  contacts:   faces touching (resting = one card sits on top of the other)
   *  floating:   cards with no chain of joints / resting contacts down to the ground
   *              (touching from the side holds nothing up)
   */
  function analyze(cards, G) {
    const n = cards.length;
    const world = cards.map(c => cardBoxes(c, G));
    const collisions = [], joints = [], contacts = [];
    const adj = Array.from({ length: n }, () => new Set());
    const link = (i, j) => { adj[i].add(j); adj[j].add(i); };
    for (let i = 0; i < n; i++) for (let j = i + 1; j < n; j++) {
      const A = world[i], B = world[j];
      if (ov(A.bounds, B.bounds, 0) < -EPS || ov(A.bounds, B.bounds, 1) < -EPS || ov(A.bounds, B.bounds, 2) < -EPS) continue;
      const hits = [];
      let touch = false, resting = false;
      for (const a of A.boxes) for (const b of B.boxes) {
        const ox = ov(a, b, 0), oy = ov(a, b, 1), oz = ov(a, b, 2);
        if (ox < -EPS || oy < -EPS || oz < -EPS) continue;
        if (ox > EPS && oy > EPS && oz > EPS) hits.push(isect(a, b));
        else if ((ox > EPS) + (oy > EPS) + (oz > EPS) === 2) { touch = true; if (oz <= EPS) resting = true; }
      }
      if (hits.length) {
        let volume = 0;
        for (const h of hits) volume += (h[3] - h[0]) * (h[4] - h[1]) * (h[5] - h[2]);
        collisions.push({ a: i, b: j, boxes: hits, volume });
        link(i, j);
        continue;
      }
      const na = normalAxis(cards[i].R), nb = normalAxis(cards[j].R);
      if (na !== nb) {
        const o = [ov(A.bounds, B.bounds, 0), ov(A.bounds, B.bounds, 1), ov(A.bounds, B.bounds, 2)];
        if (o[0] > EPS && o[1] > EPS && o[2] > EPS) {
          const axis = 3 - na - nb;
          joints.push({ a: i, b: j, axis, length: o[axis], seated: Math.abs(o[axis] - G.D.overlap) <= SEAT_TOL, box: isect(A.bounds, B.bounds) });
          link(i, j);
          continue;
        }
      }
      if (touch) { contacts.push({ a: i, b: j, resting }); if (resting) link(i, j); }
    }
    const grounded = world.map(w => w.bounds[2] <= G.D.ground + EPS);
    const supported = grounded.slice();
    const stack = [];
    grounded.forEach((g, i) => { if (g) stack.push(i); });
    while (stack.length) {
      const i = stack.pop();
      for (const j of adj[i]) if (!supported[j]) { supported[j] = true; stack.push(j); }
    }
    const floating = [], belowGround = [];
    supported.forEach((s, i) => { if (!s) floating.push(i); });
    world.forEach((w, i) => { if (w.bounds[2] < G.D.ground - EPS) belowGround.push(i); });
    const colliding = new Set();
    for (const c of collisions) { colliding.add(c.a); colliding.add(c.b); }
    return { world, collisions, joints, contacts, floating, belowGround, colliding, grounded };
  }

  // ---------------------------------------------------------------- gravity
  /** How far (mm) a card can slide along axis*sign before touching something. */
  function slideDistance(idx, cards, G, axis, sign, others) {
    const me = cardBoxes(cards[idx], G);
    let best = Infinity;
    if (axis === 2 && sign < 0) best = me.bounds[2] - G.D.ground; // ground
    const o1 = (axis + 1) % 3, o2 = (axis + 2) % 3;
    const list = others || cards.map((_, i) => i);
    for (const j of list) {
      if (j === idx) continue;
      const W = cardBoxes(cards[j], G);
      if (ov(me.bounds, W.bounds, o1) <= EPS || ov(me.bounds, W.bounds, o2) <= EPS) continue;
      for (const a of me.boxes) for (const b of W.boxes) {
        if (ov(a, b, o1) <= EPS || ov(a, b, o2) <= EPS) continue;
        let gap;
        if (sign < 0) { if (b[axis + 3] > a[axis] + EPS) continue; gap = a[axis] - b[axis + 3]; }
        else { if (b[axis] < a[axis + 3] - EPS) continue; gap = b[axis] - a[axis + 3]; }
        if (gap < best) best = gap;
      }
    }
    return Math.max(0, best);
  }

  /**
   * Where a card comes to rest if dropped straight down (centre z, slots).
   * If it ends up resting on a slot wall less than clearance/2 below a grid
   * position, it is centred in the slot instead (the clearance is play, not drift).
   */
  function dropPosition(idx, cards, G, opts) {
    opts = opts || {};
    const others = (opts.consider || cards.map((_, i) => i)).filter(j => j !== idx);
    const S = G.p.pitch, card = cards[idx];
    let z = card.c[2] - slideDistance(idx, cards, G, 2, -1, others) / S;
    const step = opts.step || G.D.grid.step;
    const n = normalAxis(card.R), he = halfExtents(card.R, G.p);
    const anchorZ = n === 2 ? z : z - he[2];
    const snapped = Math.ceil(anchorZ / step - 1e-7) * step;
    const lift = snapped - anchorZ;
    if (lift * S > 1e-9 && lift * S <= G.p.clearance / 2 + 1e-6) {
      const trial = cards.slice();
      trial[idx] = { ...card, c: [card.c[0], card.c[1], z + lift] };
      if (!cardCollides(idx, trial, G, others)) z += lift;
    }
    return round9(z);
  }

  /**
   * Re-seat a whole build under gravity, bottom-up: each card is lifted just clear of
   * anything it now overlaps, then dropped onto the cards already settled.
   * Used after the proportions change (e.g. a deeper slot lets everything sink).
   */
  function settle(cards, G) {
    const out = cards.map(c => ({ ...c, c: c.c.slice() }));
    const S = G.p.pitch;
    const order = out.map((_, i) => i).sort((a, b) => cardBoxes(out[a], G).bounds[2] - cardBoxes(out[b], G).bounds[2]);
    const settled = [];
    for (const i of order) {
      const lift = liftToClear(i, out, G, settled);
      if (lift > 0) out[i].c[2] = round9(out[i].c[2] + lift / S);
      out[i].c[2] = dropPosition(i, out, G, { consider: settled });
      settled.push(i);
    }
    return out;
  }

  /** Smallest upward move (mm) that clears every overlap between card i and the `others`. */
  function liftToClear(i, cards, G, others) {
    const me = cardBoxes(cards[i], G);
    const near = others.map(j => cardBoxes(cards[j], G))
      .filter(o => ov(me.bounds, o.bounds, 0) > EPS && ov(me.bounds, o.bounds, 1) > EPS);
    if (!near.some(o => boxesCollide(me, o))) return 0;
    // The lowest free height is one where some box of this card sits exactly on top of another box.
    const cands = new Set();
    for (const o of near) for (const a of me.boxes) for (const b of o.boxes) {
      if (ov(a, b, 0) > EPS && ov(a, b, 1) > EPS && b[5] - a[2] > EPS) cands.add(b[5] - a[2]);
    }
    const up = (box, dz) => [box[0], box[1], box[2] + dz, box[3], box[4], box[5] + dz];
    const sorted = [...cands].sort((x, y) => x - y);
    for (const dz of sorted) {
      const moved = { boxes: me.boxes.map(a => up(a, dz)), bounds: up(me.bounds, dz) };
      if (!near.some(o => boxesCollide(moved, o))) return dz;
    }
    return sorted.length ? sorted[sorted.length - 1] : 0;
  }

  /**
   * Position card B (orientation RB) so its slot `ib` is fully seated in slot `ia`
   * of card A. Returns null when the two slots can't mate. Used by the tests.
   */
  function seatPosition(A, ia, RB, ib, G) {
    const sa = G.slots[ia], sb = G.slots[ib];
    const nA = apply(A.R, sa.dir), sA = apply(A.R, sa.side), wA = column(A.R, 2);
    const nB = apply(RB, sb.dir), sB = apply(RB, sb.side), wB = column(RB, 2);
    if (nB[0] !== -nA[0] || nB[1] !== -nA[1] || nB[2] !== -nA[2]) return null;
    if (axisOf(wB) !== axisOf(sA) || axisOf(wA) !== axisOf(sB)) return null;
    const S = G.p.pitch, d2 = G.D.overlap;
    const eA = apply(A.R, sa.at), eB = apply(RB, sb.at);
    const c = [0, 1, 2].map(i => round9((A.c[i] * S + eA[i] + nA[i] * d2 - eB[i]) / S));
    return { R: RB, c, color: 'clear' };
  }

  // ---------------------------------------------------------------- example builds
  function buildExample(name, p, opts) {
    opts = opts || {};
    const rise = p.rows - 2 * p.depthFrac;
    const pal = ['red', 'blue', 'green', 'yellow', 'magenta', 'cyan'];
    const cards = [];
    const add = (u, v, anchor, color) => cards.push(place(p, u, v, anchor, color));
    const far = p.cols - 0.5;
    switch (name) {
      case 'joint':
        add('+x', '+z', [0, 0.5, 0], 'clear');
        add('+y', '+z', [0.5, 0, rise], 'red');
        break;
      case 'cabin':
      case 'tall': {
        const levels = opts.levels || (name === 'tall' ? 12 : 6);
        for (let k = 0; k < levels; k++) {
          const z = round9(k * rise);
          const col = opts.color || (name === 'tall' ? pal[k % pal.length] : (k % 2 ? 'clear' : pal[(k / 2) % pal.length]));
          if (k % 2 === 0) {
            add('+x', '+z', [0, 0.5, z], col);
            if (p.cols > 1) add('+x', '+z', [0, far, z], col);
          } else {
            add('+y', '+z', [0.5, 0, z], col);
            if (p.cols > 1) add('+y', '+z', [far, 0, z], col);
          }
        }
        break;
      }
      case 'shelves': {
        // A log cabin with flat shelves pushed into the walls' side slots on every level. Each
        // shelf's edge ends on the centre plane of the next layer's card, which is the 3-axis
        // corner that only fits with trimmed edges.
        const levels = opts.levels || 6, o = 2 * p.depthFrac;
        for (let k = 0; k < levels; k++) {
          const z = round9(k * rise), col = pal[k % pal.length];
          const upper = round9(z + p.rows - 0.5), lower = round9(z + 0.5);
          if (k % 2 === 0) {
            add('+x', '+z', [0, 0.5, z], col);
            if (p.cols > 1) add('+x', '+z', [0, far, z], col);
            add('+y', '-x', [round9(o - p.rows), 0, upper], 'clear');  // out of the left side
            add('+y', '+x', [round9(p.cols - o), 0, lower], 'clear');  // out of the right side
          } else {
            add('+y', '+z', [0.5, 0, z], col);
            if (p.cols > 1) add('+y', '+z', [far, 0, z], col);
            add('+x', '+y', [0, round9(o - p.rows), upper], 'clear');  // out of the front
            add('+x', '+y', [0, round9(p.cols - o), lower], 'clear');  // out of the back
          }
        }
        break;
      }
      case 'crate':
        for (let i = 0; i < p.cols; i++) add('+x', '+z', [0, i + 0.5, 0], 'clear');
        for (let i = 0; i < p.cols; i++) add('+y', '+z', [i + 0.5, 0, rise], pal[i % pal.length]);
        break;
      case 'dense': // egg crate with cards every half slot: only fits with halfSlots
        for (let i = 0; i < 2 * p.cols - 1; i++) add('+x', '+z', [0, (i + 1) / 2, 0], 'clear');
        for (let i = 0; i < 2 * p.cols - 1; i++) add('+y', '+z', [(i + 1) / 2, 0, rise], pal[i % pal.length]);
        break;
      case 'bridge': {
        // Two pairs of walls, joined by flat decks that slide into the walls' SIDE slots.
        const o = 2 * p.depthFrac;
        const x2 = round9(2 * p.cols - 2 * o);
        for (let j = 0; j < p.rows; j++) {
          add('+x', '+z', [0, j + 0.5, 0], 'blue');
          add('+x', '+z', [x2, j + 0.5, 0], 'blue');
        }
        for (let k = 0; k < p.rows; k++) add('+x', '+y', [round9(p.cols - o), 0, k + 0.5], k % 2 ? 'yellow' : 'clear');
        add('+y', '+z', [0.5, 0, rise], 'red');
        add('+y', '+z', [round9(x2 + p.cols - 0.5), 0, rise], 'red');
        break;
      }
      default:
        throw new Error('unknown example ' + name);
    }
    return cards.map((c, i) => ({ id: i + 1, ...c }));
  }


  // ---------------------------------------------------------------- card symbols (playing-card cut-outs)
  // Source art, in the 24-unit icon grid where the icon's card spans x 5..19, y 2..22 (y down).
  // Club, diamond, heart, spade: Material Design Icons "cards-playing-*" (Pictogrammers, Apache-2.0);
  // their first sub-path is the card outline and the rest is the symbol. Money and pig: the
  // project's own sampleSvgs (a separate path in the same grid).
  // `fit` sources are the project's symbols/*.svg (Astrick, bigG, smallA, infinity, eye, weave) in
  // their own units; they are scaled to fit a SYMBOL_FIT square centred in the icon card. A symbol
  // may have several separate pieces (each cut as its own outline); a sub-path that lies inside
  // another (like the counter of the "a") is dropped, since it falls out with the piece around it.
  const SYMBOL_KINDS = Object.freeze(['club', 'diamond', 'heart', 'spade', 'money', 'pig', 'asterisk', 'G', 'a', 'infinity', 'eye', 'weave']);
  const SYMBOL_FIT = 10;
  const SYMBOL_SOURCES = {
    club: { skipFirst: true, d: 'M17 2H7c-1.1 0-2 .9-2 2v16c0 1.1.9 2 2 2h10c1.1 0 2-.9 2-2V4c0-1.1-.9-2-2-2m-3 13c-.6 0-1.1-.3-1.5-.7l1 2.7h-3l1-2.7c-.4.4-.9.7-1.5.7c-1.1 0-2-.9-2-2s.9-2 2-2h.3c-.2-.3-.3-.7-.3-1c0-1.1.9-2 2-2s2 .9 2 2c0 .4-.1.7-.3 1h.3c1.1 0 2 .9 2 2s-.9 2-2 2' },
    diamond: { skipFirst: true, d: 'M17 2H7c-1.1 0-2 .9-2 2v16c0 1.1.9 2 2 2h10c1.1 0 2-.9 2-2V4c0-1.1-.9-2-2-2m-5 15l-3-5l3-5l3 5z' },
    heart: { skipFirst: true, d: 'M17 2H7c-1.1 0-2 .9-2 2v16c0 1.1.9 2 2 2h10c1.1 0 2-.9 2-2V4c0-1.1-.9-2-2-2m-4.4 13.8l-.6.5l-.6-.5c-2-1.9-3.4-3.1-3.4-4.6C8 10 9 9 10.2 9c.7 0 1.4.3 1.8.8c.4-.5 1.1-.8 1.8-.8c1.2 0 2.2.9 2.2 2.2c0 1.5-1.4 2.7-3.4 4.6' },
    spade: { skipFirst: true, d: 'M17 2H7c-1.1 0-2 .9-2 2v16c0 1.1.9 2 2 2h10c1.1 0 2-.9 2-2V4c0-1.1-.9-2-2-2m-3.2 13q-.6 0-1.2-.3l.9 2.3h-3l.9-2.3q-.6.3-1.2.3C9 15 8 14 8 12.8c0-1.5 1.4-2.7 3.4-4.6l.6-.5l.6.5c2 1.9 3.4 3.1 3.4 4.6c0 1.3-1 2.2-2.2 2.2' },
    money: { skipFirst: false, d: 'M15.09808,13.73517a2.26951,2.26951,0,0,1-.76448,1.76777,3.20172,3.20172,0,0,1-1.73629.7032l.00279.43011a.32759.32759,0,0,1-.326.329h-.529a.32634.32634,0,0,1-.326-.326v-.42341A3.06224,3.06224,0,0,1,9.629,15.47761a2.25108,2.25108,0,0,1-.72592-1.499.3262.3262,0,0,1,.32543-.35337h.8606a.32678.32678,0,0,1,.32189.27234,1.25655,1.25655,0,0,0,1.22887.994l.01267.00168.01229.00354a1.98089,1.98089,0,0,0,.72853.00261l.01043-.00112a1.49407,1.49407,0,0,0,.86656-.32747.93575.93575,0,0,0,.31332-.73319c0-.43291-.17789-.77584-1.04483-1.04129-.052-.01118-.10376-.02422-.16225-.04061l-.79764-.174-.00615-.0013-.4588-.11717a3.029,3.029,0,0,1-1.39615-.7086,2.07694,2.07694,0,0,1-.64023-1.56249,2.18539,2.18539,0,0,1,.74157-1.70276,3.04656,3.04656,0,0,1,1.60925-.67153V7.36077a.32634.32634,0,0,1,.326-.326h.52344a.32634.32634,0,0,1,.326.326V7.813a3.04415,3.04415,0,0,1,1.5461.6516,2.23117,2.23117,0,0,1,.79838,1.52244.32442.32442,0,0,1-.08178.24961.32778.32778,0,0,1-.24346.10823h-.83638a.32541.32541,0,0,1-.32263-.283,1.14081,1.14081,0,0,0-1.06513-.93083,3.12045,3.12045,0,0,0-.75256.00019l-.00931.0013c-.9448.12033-1.04688.72108-1.04688.97386,0,.41074.2634.70543.80528.90084l.00615.00242a2.54439,2.54439,0,0,0,.25371.08494l.00112.00019.003.00093.80062.18889.475.11046a3.32514,3.32514,0,0,1,1.54722.75535A2.10764,2.10764,0,0,1,15.09808,13.73517Z' },
    pig: { skipFirst: false, d: 'M17.93855,11.06467v.51208a1.40813,1.40813,0,0,1-1.32629,1.40309,3.33378,3.33378,0,0,1-1.74617,2.44262v1.019a.64364.64364,0,0,1-.6401.6401H13.07382V15.80139H11.02551v.6401a.64364.64364,0,0,1-.6401.6401H9.23324V15.42245A3.2976,3.2976,0,0,1,7.8916,14.14226H7.31295a.64364.64364,0,0,1-.6401-.6401V12.222a.64033.64033,0,0,1,.6401-.6401h.25091a3.32206,3.32206,0,0,1,1.41334-1.91v-.932a.639.639,0,0,1,1.09073-.45063l.85516.85516h2.40164A3.3389,3.3389,0,0,1,16.643,12.20659a.64272.64272,0,0,0,.52233-.62985v-.51208Z' },
    asterisk: { fit: true, d: 'M29.05,98.54,58.19,82.19l.49-1.42-.49-.79H56.77l-4.87-.3-16.65-.45-14.44-.6L6.82,77.88,3.3,77.13,0,72.78l.34-2.17L3.3,68.62l4.24.37,9.37.64,14.06.97,10.2.6,15.11,1.57h2.4l.34-.97-.82-.6-.64-.6L43.01,60.74,27.26,50.32l-8.25-6-4.46-3.04L12.3,38.43l-.97-6.22,4.05-4.46,5.44.37,1.39.37,5.51,4.24,11.77,9.11,15.37,11.32,2.25,1.87.9-.64.11-.45-1.01-1.69-8.36-15.11-8.92-15.37-3.97-6.37-1.05-3.82a18.58445,18.58445,0,0,1-.64-4.5l4.61-6.26,2.55-.82,6.15.82,2.59,2.25,3.82,8.74,6.19,13.76,9.6,18.71,2.81,5.55,1.5,5.14.56,1.57h.97v-.9l.79-10.54,1.46-12.94,1.42-16.65.49-4.69L82,5.2l4.61-3.04,3.6,1.72,2.96,4.24-.41,2.74L91,22.3,87.55,40.22l-2.25,12h1.31l1.5-1.5,6.07-8.06,10.2-12.75,4.5-5.06,5.25-5.59,3.37-2.66h6.37l4.69,6.97-2.1,7.2-6.56,8.32-5.44,7.05-7.8,10.5-4.87,8.4.45.67,1.16-.11,17.62-3.75,9.52-1.72,11.36-1.95,5.14,2.4.56,2.44-2.02,4.99-12.15,3-14.25,2.85-21.22,5.02-.26.19.3.37,9.56.9,4.09.22h10.01l18.64,1.39,4.87,3.22,2.92,3.94-.49,3-7.5,3.82-10.12-2.4-23.62-5.62-8.1-2.02H97.14v.67l6.75,6.6,12.37,11.17,15.49,14.4.79,3.56-1.99,2.81-2.1-.3-13.61-10.24-5.25-4.61L97.7,99.94h-.79v1.05L99.65,105l14.47,21.75.75,6.67-1.05,2.17-3.75,1.31-4.12-.75-8.47-11.89-8.74-13.39-7.05-12-.86.49-4.16,44.81-1.95,2.29-4.5,1.72-3.75-2.85-1.99-4.61,1.99-9.11,2.4-11.89,1.95-9.45,1.76-11.74,1.05-3.9-.07-.26-.86.11-8.85,12.15-13.46,18.19-10.65,11.4-2.55,1.01-4.42-2.29.41-4.09,2.47-3.64,14.74-18.75,8.89-11.62,5.74-6.71-.04-.97h-.34L25.49,114.58l-6.97.9-3-2.81.37-4.61,1.42-1.5,11.77-8.1-.04.04Z' },
    G: { fit: true, d: 'M263.821537,7247.00386 L254.211298,7247.00386 C254.211298,7248.0033 254.211298,7250.00218 254.205172,7251.00161 L259.774046,7251.00161 C259.560644,7252.00105 258.804036,7253.40026 257.734984,7254.10487 C257.733963,7254.10387 257.732942,7254.11086 257.7309,7254.10986 C256.309581,7255.04834 254.43389,7255.26122 253.041161,7254.98137 C250.85813,7254.54762 249.130492,7252.96451 248.429023,7250.95364 C248.433107,7250.95064 248.43617,7250.92266 248.439233,7250.92066 C248.000176,7249.67336 248.000176,7248.0033 248.439233,7247.00386 L248.438212,7247.00386 C249.003881,7245.1669 250.783592,7243.49084 252.969687,7243.0321 C254.727956,7242.65931 256.71188,7243.06308 258.170978,7244.42831 C258.36498,7244.23842 260.856372,7241.80579 261.043226,7241.6079 C256.0584,7237.09344 248.076756,7238.68155 245.090149,7244.51127 L245.089128,7244.51127 C245.089128,7244.51127 245.090149,7244.51127 245.084023,7244.52226 L245.084023,7244.52226 C243.606545,7247.38565 243.667809,7250.75975 245.094233,7253.48622 C245.090149,7253.48921 245.087086,7253.49121 245.084023,7253.49421 C246.376687,7256.0028 248.729215,7257.92672 251.563684,7258.6593 C254.574796,7259.44886 258.406843,7258.90916 260.973794,7256.58747 C260.974815,7256.58847 260.975836,7256.58947 260.976857,7256.59047 C263.15172,7254.63157 264.505648,7251.29445 263.821537,7247.00386' },
    a: { fit: true, d: 'M12,12.59v.06a2.10152,2.10152,0,0,1-.17.75,1.803,1.803,0,0,1-.49.7c-.03.02-.05.04-.08.04-.01,0-.02-.01-.03-.01a.06928.06928,0,0,1-.03-.1,3.70361,3.70361,0,0,0,.34-1.1.26963.26963,0,0,0-.04-.15c-.06-.07-.23-.11-.51-.11-.1,0-.22.00995-.36.02-.16.02-.29.04-.42.05-.04,0-.06,0-.07-.01-.02-.02-.02-.03-.01-.04,0-.01,0-.01.01-.03a.30355.30355,0,0,1,.05-.07,1.5966,1.5966,0,0,1,.44-.21,3.1969,3.1969,0,0,1,.67-.1.91384.91384,0,0,1,.17.01c.27.02.44.07.49005.14A.23673.23673,0,0,1,12,12.59Z M11.04,13.3a3.6502,3.6502,0,0,1-.41.27,6.84685,6.84685,0,0,1-1.75.72,7.414,7.414,0,0,1-4.56-.24,7.49166,7.49166,0,0,1-2.27-1.4A.13841.13841,0,0,1,2,12.56c0-.02.01-.03.02-.05.03-.05.08-.05.14-.01a9.70924,9.70924,0,0,0,4.95,1.32,9.64269,9.64269,0,0,0,3.52-.67c.03-.01.07-.03.13-.05a.32674.32674,0,0,0,.12-.06.16835.16835,0,0,1,.21.06C11.15,13.17,11.13,13.24,11.04,13.3Z M7.9,11.01a2.05439,2.05439,0,0,1-.78.47,2.80513,2.80513,0,0,1-.77.09,1.59371,1.59371,0,0,1-1.15-.43,1.60766,1.60766,0,0,1-.45-1.22,1.851,1.851,0,0,1,.31-1.07,1.91236,1.91236,0,0,1,.85-.68,4.54934,4.54934,0,0,1,1.21-.3c.12-.02.31-.03.55-.05v.84a2.46469,2.46469,0,0,0-.55.07.96269.96269,0,0,0-.8,1.01.88967.88967,0,0,0,.17.56.57947.57947,0,0,0,.48.22c.02,0,.05-.01.08-.01a.22513.22513,0,0,1,.07-.01.88892.88892,0,0,0,.47-.31A4.2788,4.2788,0,0,0,7.9,11.01Z M9.89,10.65a.14153.14153,0,0,1-.07.12c-.51.44-.78.67-.82.71a.24051.24051,0,0,1-.26.02,2.40165,2.40165,0,0,1-.23-.21,1.20515,1.20515,0,0,1-.13-.15,2.0874,2.0874,0,0,1-.14-.17l-.12-.18s-.37-.85-.26-1.16a1.65236,1.65236,0,0,0,.05-.33c.01-.09.01-.22.01-.42V7.65a1.726,1.726,0,0,0-.13-.79.69039.69039,0,0,0-.6-.27H7.12a.99082.99082,0,0,0-.52.19.71268.71268,0,0,0-.28.46.24937.24937,0,0,1-.18.21L5.09,7.32c-.1-.03-.15-.08-.15-.17a.17564.17564,0,0,1,.01-.06,1.73,1.73,0,0,1,.75-1.2,3.00734,3.00734,0,0,1,1.42-.44h.22a2.28078,2.28078,0,0,1,1.62.54,1.62975,1.62975,0,0,1,.17.2q.075.105.12.18A1.5423,1.5423,0,0,1,9.34,6.61c.02.1.04.17.05.21a2.0735,2.0735,0,0,1,.03.26c0,.13.01.2.01.23v2.2a1.442,1.442,0,0,0,.06.43,1.02627,1.02627,0,0,0,.14.28c.04.06.11.15.21.28A.29812.29812,0,0,1,9.89,10.65Z' },
    infinity: { fit: true, d: 'M50 487.5 C50 327.50001 137.5 175 252.50001 175 C307.5 175 355 202.50001 409.99999 275 L442.51177 324.98198 C442.50785 324.98799 442.50394 324.99399 442.50002 325 C442.79245 325.43865 443.08702 325.87944 443.3836 326.3223 C453.22895 341.02352 465.29244 358.01176 475 375 L517.50002 444.99998 C582.49998 550 594.99998 572.49999 630.00002 572.49999 C665.00001 572.49999 682.49998 542.50002 682.49998 490.00001 C682.49998 350 622.49999 237.5 547.49999 237.5 C513.61559 237.5 485.85469 261.99392 453.15109 309.13742 L421.35914 259.86095 C458.52569 211.97715 500.37712 175 552.50001 175 C659.99999 175 750 315.00001 752.50001 484.99999 C752.50001 587.5 709.99999 652.50001 632.49998 652.50001 C565.00001 652.50001 527.50001 615.00001 459.99999 500 L425 440.00001 C417.50002 425 409.99999 412.5 402.50001 400 L365.00001 342.5 C317.5 275 287.5 252.50001 250 252.50001 C182.5 252.50001 125 372.49999 125 487.5 C125 542.50002 147.5 572.49999 180 569.99998 C212.5 569.99998 232.5 550 292.5 455.00002 C292.5 455.00002 314.4001 421.1544 351.09356 364.12329 L389.7275 421.72212 C370.09535 455.65852 350 492.50002 350 492.50002 C275 622.49999 234.99999 650 177.5 650 C97.5 650 50 587.5 50 487.5 Z' },
    eye: { fit: true, d: 'M298.3 293.225 L298.3 245.54999 C303 245.275 307.675 245.05 312.375 245.05 C443.10002 240.87501 528.77498 357.425 528.77498 357.425 C528.77498 357.425 436.35001 485.79998 337.10001 485.79998 C323.97499 485.79998 310.92501 483.72502 298.575 479.69999 L298.575 334.77499 C349.475 341.00001 359.77499 363.40001 390.1 414.34999 L458.075 357.17499 C458.075 357.17499 408.47502 292.07499 324.74999 292.07499 C315.925 291.95001 307.04999 292.35001 298.32499 293.24999 Z M298.3 135.4 L298.3 206.62501 L312.375 205.85001 C494.00001 199.575 612.77499 354.825 612.77499 354.825 C612.77499 354.825 476.70002 520.30001 335.05001 520.30001 C322.825 520.30001 310.675 519.12498 298.575 517.07501 L298.575 561.2 C308.6 562.37502 318.875 563.275 328.9 563.275 C460.79998 563.275 556.27499 495.84999 648.7 416.27498 C663.92498 428.65 726.70002 458.47502 739.69998 471.37499 C651.97501 545.07499 447.27502 604.175 331.27501 604.175 C320.07501 604.175 309.5 603.65 298.85001 602.47502 L298.85001 664.59999 L800.02499 664.59999 L800.02499 135.4 Z M274.72727 479.69999 L274.72727 517.32502 C152.72727 495.55001 118.85227 368.625 118.85227 368.625 C118.85227 368.625 177.45228 303.9 274.72727 293.225 L274.72727 334.5 L274.45226 334.5 C223.42727 328.27499 183.45227 376.02501 183.45227 376.02501 C183.45227 376.02501 206.12726 456.34999 274.72727 479.69999 Z M58.05228 363.275 C58.05228 363.275 130.17727 256.775 274.72727 245.575 L274.72727 206.64999 C114.55227 219.67499 -23.84773 355.075 -23.84773 355.075 C-23.84773 355.075 54.55227 581.775 274.45228 602.47502 L274.45228 561.2 C113.12728 541.12501 58.05228 363.275 58.05228 363.275 Z' },
    weave: { fit: true, d: 'M299.81,120.65 L300.18,118.56 L300.49,116.46 L300.75,114.35 L300.95,112.25 L301.09,110.14 L301.18,108.03 L301.21,105.92 L301.18,103.81 L301.10,101.70 L300.97,99.60 L300.78,97.50 L300.53,95.41 L300.22,93.32 L299.86,91.25 L299.45,89.18 L298.98,87.12 L298.46,85.07 L297.88,83.04 L297.24,81.02 L296.55,79.02 L295.81,77.03 L295.01,75.06 L294.16,73.11 L293.25,71.17 L292.29,69.26 L291.27,67.37 L290.20,65.50 L288.51,62.69 L286.72,59.98 L284.83,57.35 L282.85,54.81 L280.78,52.36 L278.62,50.01 L276.38,47.76 L274.06,45.60 L271.67,43.54 L269.20,41.58 L266.67,39.73 L264.06,37.97 L261.40,36.32 L258.67,34.78 L255.89,33.34 L253.06,32.01 L250.18,30.80 L247.26,29.69 L244.29,28.70 L241.28,27.82 L238.24,27.06 L235.16,26.42 L232.06,25.89 L228.93,25.49 L225.78,25.21 L222.61,25.06 L219.43,25.02 L216.23,25.12 L213.03,25.34 L209.82,25.70 L207.82,26.00 L203.43,26.95 L200.41,27.65 L197.60,28.41 L195.00,29.19 L192.61,29.99 L189.78,31.05 L187.35,32.06 L185.34,32.98 L183.12,34.10 L174.64,38.99 L174.60,38.94 L115.69,72.87 L114.83,73.45 L114.03,74.11 L113.31,74.84 L112.88,75.37 L112.48,75.92 L111.96,76.80 L111.66,77.41 L111.41,78.04 L111.20,78.70 L111.03,79.36 L110.90,80.05 L110.83,80.74 L110.80,81.44 L110.71,162.20 L125.30,170.62 L125.30,140.17 L125.15,140.26 L125.15,123.01 L125.30,122.93 L125.30,91.97 L125.36,91.64 L125.51,91.37 L125.70,91.20 L190.10,54.00 L192.81,52.53 L195.57,51.21 L198.36,50.05 L201.18,49.03 L204.03,48.16 L206.90,47.44 L209.79,46.87 L212.68,46.44 L215.59,46.15 L218.49,46.01 L221.39,46.01 L224.28,46.14 L227.15,46.42 L230.00,46.83 L232.83,47.37 L235.63,48.05 L238.39,48.86 L241.11,49.80 L243.78,50.88 L246.40,52.08 L248.97,53.40 L251.47,54.86 L253.91,56.43 L256.28,58.13 L258.57,59.96 L260.77,61.90 L262.89,63.96 L264.92,66.14 L266.85,68.43 L268.68,70.84 L270.39,73.36 L272.00,76.00 L272.64,77.14 L273.26,78.29 L274.42,80.63 L275.47,83.01 L275.96,84.22 L276.85,86.65 L277.26,87.88 L277.99,90.37 L278.61,92.88 L278.88,94.14 L279.34,96.69 L279.53,97.97 L279.82,100.54 L280.00,103.12 L280.05,104.42 L280.07,105.71 L280.04,107.89 L283.00,109.64 L285.70,111.34 L288.19,113.03 L290.46,114.69 L293.01,116.68 L295.23,118.57 L297.48,120.66 L299.41,122.61Z M195.77,19.30 L194.13,17.93 L192.47,16.61 L190.77,15.34 L189.05,14.12 L187.29,12.94 L185.51,11.81 L183.69,10.74 L181.85,9.71 L179.99,8.72 L178.10,7.79 L176.19,6.91 L174.25,6.08 L172.30,5.30 L170.32,4.58 L168.32,3.90 L166.31,3.28 L164.27,2.71 L162.22,2.19 L160.16,1.73 L158.08,1.32 L155.99,0.96 L153.88,0.66 L151.76,0.42 L149.64,0.23 L147.50,0.10 L145.35,0.02 L143.20,0.00 L139.93,0.06 L136.69,0.24 L133.47,0.56 L130.29,1.00 L127.14,1.57 L124.03,2.26 L120.96,3.07 L117.94,3.99 L114.96,5.04 L112.03,6.19 L109.15,7.46 L106.34,8.83 L103.57,10.31 L100.88,11.90 L98.24,13.59 L95.67,15.37 L93.18,17.26 L90.76,19.24 L88.41,21.32 L86.15,23.48 L83.97,25.74 L81.87,28.08 L79.86,30.51 L77.95,33.02 L76.13,35.61 L74.41,38.28 L72.79,41.02 L71.27,43.84 L69.86,46.73 L68.56,49.68 L68.09,50.89 L66.49,55.86 L65.59,58.83 L64.83,61.64 L64.21,64.29 L63.72,66.75 L63.22,69.74 L62.88,72.35 L62.67,74.55 L62.53,77.03 L62.53,86.81 L62.40,86.84 L62.40,154.50 L62.45,155.53 L62.54,156.21 L62.68,156.88 L62.96,157.87 L63.20,158.50 L63.48,159.12 L63.97,160.02 L64.35,160.59 L64.76,161.13 L65.20,161.65 L65.93,162.37 L66.46,162.82 L67.01,163.23 L67.60,163.60 L137.25,203.79 L151.90,195.33 L125.48,180.10 L125.48,180.31 L110.54,171.69 L110.54,171.41 L83.67,155.94 L83.47,155.77 L83.35,155.55 L83.30,155.30 L83.30,80.90 L83.38,77.82 L83.61,74.77 L83.99,71.77 L84.52,68.82 L85.19,65.92 L86.00,63.07 L86.94,60.29 L88.02,57.56 L89.22,54.91 L90.55,52.32 L92.00,49.81 L93.56,47.38 L95.23,45.02 L97.01,42.76 L98.90,40.58 L100.89,38.50 L102.97,36.51 L105.15,34.63 L107.42,32.85 L109.77,31.18 L112.20,29.62 L114.72,28.18 L117.30,26.86 L119.96,25.66 L122.68,24.59 L125.47,23.65 L128.32,22.85 L131.22,22.19 L134.17,21.67 L137.17,21.29 L140.22,21.07 L143.30,21.00 L144.61,21.01 L145.92,21.06 L148.53,21.23 L151.12,21.51 L152.40,21.70 L154.96,22.14 L156.23,22.41 L158.75,23.03 L160.00,23.37 L162.47,24.15 L164.90,25.03 L166.10,25.51 L168.47,26.55 L170.80,27.69 L171.94,28.30 L173.07,28.93 L174.86,30.01 L177.88,28.30 L180.71,26.81 L183.42,25.50 L185.99,24.36 L188.99,23.16 L191.74,22.18 L194.67,21.27 L197.24,20.60Z M56.00,58.64 L54.00,59.37 L52.03,60.14 L50.08,60.98 L48.16,61.86 L46.26,62.79 L44.39,63.77 L42.55,64.79 L40.74,65.87 L38.96,66.99 L37.21,68.16 L35.49,69.38 L33.80,70.63 L32.15,71.94 L30.53,73.29 L28.94,74.68 L27.39,76.11 L25.88,77.59 L24.41,79.11 L22.97,80.66 L21.58,82.26 L20.22,83.90 L18.91,85.57 L17.64,87.28 L16.41,89.03 L15.23,90.82 L14.09,92.64 L13.00,94.50 L11.41,97.36 L9.95,100.27 L8.62,103.21 L7.41,106.19 L6.32,109.21 L5.36,112.24 L4.53,115.31 L3.82,118.39 L3.23,121.49 L2.76,124.61 L2.42,127.73 L2.20,130.86 L2.10,133.99 L2.13,137.12 L2.27,140.25 L2.54,143.36 L2.92,146.47 L3.43,149.55 L4.05,152.62 L4.80,155.66 L5.66,158.68 L6.65,161.66 L7.75,164.61 L8.96,167.53 L10.30,170.40 L11.75,173.22 L13.32,176.00 L15.01,178.72 L16.81,181.38 L18.72,183.99 L19.70,185.21 L23.06,188.91 L25.18,191.18 L27.24,193.24 L29.22,195.10 L31.10,196.76 L33.44,198.69 L35.53,200.29 L37.33,201.57 L39.41,202.92 L47.88,207.82 L47.82,208.02 L106.60,241.97 L107.53,242.42 L108.50,242.77 L109.49,243.02 L110.16,243.14 L110.83,243.20 L111.85,243.22 L112.53,243.17 L113.21,243.09 L113.88,242.95 L114.55,242.77 L115.21,242.55 L115.85,242.28 L116.49,241.97 L186.55,201.55 L186.55,184.70 L160.12,199.93 L160.33,200.05 L145.39,208.67 L145.25,208.59 L118.32,224.05 L118.01,224.16 L117.70,224.15 L117.50,224.10 L53.10,186.90 L50.47,185.29 L47.96,183.56 L45.56,181.73 L43.27,179.79 L41.10,177.76 L39.04,175.64 L37.11,173.43 L35.29,171.14 L33.60,168.77 L32.02,166.33 L30.58,163.82 L29.25,161.26 L28.05,158.64 L26.99,155.96 L26.05,153.25 L25.24,150.49 L24.56,147.69 L24.02,144.87 L23.61,142.02 L23.34,139.15 L23.20,136.26 L23.21,133.37 L23.35,130.47 L23.64,127.57 L24.07,124.68 L24.64,121.79 L25.36,118.93 L26.23,116.08 L27.25,113.26 L28.41,110.47 L29.73,107.71 L31.20,105.00 L31.87,103.86 L32.56,102.75 L34.01,100.56 L35.55,98.45 L36.35,97.43 L38.02,95.43 L38.88,94.46 L40.67,92.58 L41.59,91.67 L43.50,89.92 L45.47,88.25 L46.49,87.45 L48.57,85.91 L50.72,84.47 L51.82,83.78 L52.94,83.12 L54.86,82.06 L54.89,78.66 L55.01,75.47 L55.23,72.47 L55.53,69.67 L55.98,66.47 L56.51,63.60 L57.19,60.61 L57.91,58.00Z M20.19,199.35 L19.82,201.44 L19.51,203.54 L19.25,205.65 L19.05,207.75 L18.91,209.86 L18.82,211.97 L18.79,214.08 L18.82,216.19 L18.90,218.30 L19.03,220.40 L19.22,222.50 L19.47,224.59 L19.78,226.68 L20.14,228.75 L20.55,230.82 L21.02,232.88 L21.54,234.93 L22.12,236.96 L22.76,238.98 L23.45,240.98 L24.19,242.97 L24.99,244.94 L25.84,246.89 L26.75,248.83 L27.71,250.74 L28.73,252.63 L29.80,254.50 L31.49,257.31 L33.28,260.02 L35.17,262.65 L37.15,265.19 L39.22,267.64 L41.38,269.99 L43.62,272.24 L45.94,274.40 L48.33,276.46 L50.80,278.42 L53.33,280.27 L55.94,282.03 L58.60,283.68 L61.33,285.22 L64.11,286.66 L66.94,287.99 L69.82,289.20 L72.74,290.31 L75.71,291.30 L78.72,292.18 L81.76,292.94 L84.84,293.58 L87.94,294.11 L91.07,294.51 L94.22,294.79 L97.39,294.94 L100.57,294.98 L103.77,294.88 L106.97,294.66 L110.18,294.30 L112.18,294.00 L116.57,293.05 L119.59,292.35 L122.40,291.59 L125.00,290.81 L127.39,290.01 L130.22,288.95 L132.65,287.94 L134.66,287.02 L136.88,285.90 L145.36,281.01 L145.46,281.12 L204.00,247.30 L204.89,246.73 L205.45,246.30 L205.97,245.85 L206.69,245.11 L207.12,244.59 L207.52,244.04 L208.04,243.17 L208.34,242.56 L208.59,241.93 L208.80,241.29 L208.97,240.62 L209.10,239.95 L209.17,239.26 L209.20,238.56 L209.20,157.75 L194.70,149.38 L194.70,179.83 L194.85,179.74 L194.85,196.99 L194.60,197.13 L194.60,228.00 L194.54,228.36 L194.39,228.63 L194.20,228.80 L129.90,266.00 L127.19,267.47 L124.43,268.79 L121.64,269.95 L118.82,270.97 L115.97,271.84 L113.10,272.56 L110.21,273.13 L107.31,273.56 L104.41,273.85 L101.51,273.99 L98.61,274.00 L95.72,273.86 L92.84,273.59 L89.99,273.18 L87.16,272.64 L84.36,271.96 L81.60,271.15 L78.88,270.21 L76.20,269.15 L73.57,267.95 L71.00,266.62 L68.49,265.18 L66.05,263.60 L63.68,261.91 L61.39,260.09 L59.17,258.16 L57.05,256.10 L55.01,253.93 L53.08,251.64 L51.24,249.24 L49.51,246.73 L47.90,244.10 L47.26,242.96 L46.64,241.81 L45.48,239.46 L44.43,237.08 L43.94,235.87 L43.05,233.43 L42.64,232.19 L41.91,229.70 L41.59,228.44 L41.02,225.91 L40.56,223.36 L40.37,222.07 L40.08,219.49 L39.90,216.90 L39.85,215.60 L39.83,214.30 L39.86,212.05 L37.00,210.36 L34.30,208.66 L31.81,206.97 L29.00,204.91 L26.52,202.93 L24.37,201.06 L22.52,199.34 L20.59,197.39Z M124.20,300.71 L125.83,302.08 L127.49,303.40 L129.18,304.67 L130.91,305.90 L132.66,307.08 L134.45,308.21 L136.26,309.29 L138.10,310.32 L139.96,311.31 L141.85,312.24 L143.76,313.12 L145.70,313.96 L147.65,314.74 L149.63,315.47 L151.63,316.14 L153.64,316.77 L155.67,317.34 L157.72,317.85 L159.79,318.32 L161.86,318.72 L163.95,319.07 L166.05,319.37 L168.17,319.61 L170.29,319.79 L172.42,319.92 L174.56,319.99 L176.70,320.00 L179.98,319.94 L183.23,319.76 L186.45,319.44 L189.64,319.00 L192.80,318.43 L195.91,317.74 L198.99,316.93 L202.02,316.00 L205.00,314.96 L207.93,313.81 L210.81,312.54 L213.64,311.16 L216.40,309.68 L219.10,308.09 L221.73,306.40 L224.30,304.61 L226.80,302.72 L229.22,300.74 L231.56,298.66 L233.82,296.49 L236.00,294.23 L238.09,291.89 L240.10,289.45 L242.01,286.94 L243.82,284.34 L245.54,281.67 L247.15,278.92 L248.66,276.10 L250.07,273.20 L251.36,270.23 L252.48,267.34 L253.51,264.14 L254.41,261.17 L255.17,258.36 L255.79,255.71 L256.28,253.25 L256.78,250.26 L257.12,247.65 L257.33,245.45 L257.47,242.97 L257.47,233.19 L257.60,233.16 L257.60,165.15 L257.54,164.12 L257.37,163.12 L257.10,162.14 L256.87,161.50 L256.59,160.88 L256.10,160.00 L255.72,159.43 L255.31,158.90 L254.86,158.39 L254.37,157.91 L253.85,157.46 L253.29,157.05 L252.71,156.67 L182.67,116.26 L168.10,124.67 L194.52,139.90 L194.52,139.69 L209.46,148.31 L209.46,148.55 L236.23,164.06 L236.43,164.23 L236.55,164.45 L236.60,164.70 L236.60,239.10 L236.53,242.18 L236.31,245.23 L235.94,248.23 L235.42,251.18 L234.76,254.08 L233.95,256.92 L233.02,259.70 L231.95,262.43 L230.76,265.08 L229.44,267.66 L228.00,270.17 L226.45,272.60 L224.78,274.95 L223.01,277.22 L221.13,279.39 L219.15,281.48 L217.07,283.46 L214.90,285.35 L212.64,287.13 L210.29,288.80 L207.86,290.36 L205.36,291.81 L202.77,293.13 L200.12,294.34 L197.40,295.42 L194.62,296.36 L191.78,297.18 L188.88,297.85 L185.93,298.38 L182.93,298.77 L179.88,299.01 L176.80,299.10 L175.49,299.09 L174.18,299.04 L171.57,298.87 L168.98,298.59 L167.70,298.40 L165.14,297.96 L163.87,297.69 L161.35,297.07 L160.10,296.73 L157.62,295.95 L155.19,295.07 L153.98,294.59 L151.60,293.55 L149.27,292.41 L148.12,291.80 L146.99,291.17 L145.08,290.03 L142.12,291.70 L139.29,293.19 L136.58,294.50 L134.01,295.64 L131.01,296.84 L128.26,297.82 L125.33,298.73 L122.73,299.41Z M263.90,261.26 L265.90,260.53 L267.87,259.76 L269.82,258.93 L271.74,258.04 L273.64,257.11 L275.51,256.13 L277.35,255.11 L279.16,254.03 L280.94,252.91 L282.69,251.74 L284.41,250.53 L286.10,249.27 L287.75,247.96 L289.37,246.61 L290.96,245.22 L292.51,243.79 L294.02,242.31 L295.49,240.79 L296.93,239.24 L298.32,237.64 L299.68,236.00 L300.99,234.33 L302.26,232.62 L303.49,230.87 L304.67,229.08 L305.81,227.26 L306.90,225.40 L308.50,222.54 L309.96,219.63 L311.31,216.69 L312.52,213.71 L313.62,210.70 L314.58,207.66 L315.42,204.60 L316.14,201.52 L316.73,198.43 L317.20,195.32 L317.55,192.20 L317.77,189.07 L317.88,185.94 L317.85,182.82 L317.71,179.70 L317.45,176.59 L317.07,173.49 L316.56,170.41 L315.94,167.34 L315.19,164.31 L314.33,161.29 L313.35,158.31 L312.25,155.37 L311.03,152.46 L309.70,149.59 L308.25,146.77 L306.68,144.00 L304.99,141.28 L303.19,138.62 L301.28,136.01 L300.30,134.79 L296.94,131.09 L294.82,128.82 L292.76,126.76 L290.78,124.90 L288.90,123.24 L286.56,121.31 L284.47,119.71 L282.67,118.43 L280.59,117.08 L272.12,112.18 L272.16,112.03 L213.30,78.03 L212.37,77.58 L211.40,77.23 L210.41,76.98 L209.74,76.86 L209.07,76.80 L208.05,76.78 L207.37,76.83 L206.69,76.91 L206.02,77.05 L205.35,77.23 L204.69,77.45 L204.05,77.72 L203.41,78.03 L133.45,118.40 L133.45,135.30 L159.88,120.07 L159.67,119.95 L174.61,111.33 L174.84,111.46 L201.66,95.96 L201.97,95.85 L202.30,95.85 L202.50,95.90 L266.90,133.10 L269.54,134.71 L272.06,136.44 L274.47,138.28 L276.76,140.21 L278.94,142.25 L281.00,144.37 L282.94,146.58 L284.76,148.88 L286.46,151.25 L288.04,153.69 L289.49,156.20 L290.82,158.77 L292.02,161.39 L293.09,164.07 L294.03,166.79 L294.84,169.55 L295.51,172.35 L296.06,175.17 L296.46,178.02 L296.73,180.89 L296.86,183.78 L296.86,186.68 L296.71,189.57 L296.42,192.47 L295.98,195.36 L295.40,198.24 L294.68,201.11 L293.80,203.95 L292.78,206.77 L291.60,209.55 L290.28,212.30 L288.80,215.00 L288.13,216.13 L287.44,217.24 L285.99,219.40 L284.45,221.50 L283.65,222.52 L281.98,224.51 L281.12,225.47 L279.33,227.35 L278.41,228.25 L276.50,230.01 L274.53,231.67 L273.51,232.48 L271.43,234.02 L269.28,235.47 L268.18,236.16 L267.06,236.83 L265.14,237.89 L265.11,241.34 L264.99,244.53 L264.77,247.53 L264.47,250.33 L264.02,253.53 L263.49,256.40 L262.81,259.39 L262.14,261.85Z' },
  };

  /** Arc from (x1,y1) to (x2,y2), SVG endpoint parameterisation, as points (excluding the start). */
  function arcPoints(x1, y1, rx, ry, phiDeg, large, sweep, x2, y2, seg) {
    if (!rx || !ry || (x1 === x2 && y1 === y2)) return [[x2, y2]];
    const phi = (phiDeg * Math.PI) / 180, co = Math.cos(phi), si = Math.sin(phi);
    const dx = (x1 - x2) / 2, dy = (y1 - y2) / 2;
    const xp = co * dx + si * dy, yp = -si * dx + co * dy;
    rx = Math.abs(rx); ry = Math.abs(ry);
    const lam = (xp * xp) / (rx * rx) + (yp * yp) / (ry * ry);
    if (lam > 1) { rx *= Math.sqrt(lam); ry *= Math.sqrt(lam); }
    const num = rx * rx * ry * ry - rx * rx * yp * yp - ry * ry * xp * xp;
    const den = rx * rx * yp * yp + ry * ry * xp * xp;
    let k = Math.sqrt(Math.max(0, num / den));
    if (large === sweep) k = -k;
    const cxp = (k * rx * yp) / ry, cyp = (-k * ry * xp) / rx;
    const cx = co * cxp - si * cyp + (x1 + x2) / 2, cy = si * cxp + co * cyp + (y1 + y2) / 2;
    const ang = (ux, uy, vx, vy) => Math.atan2(ux * vy - uy * vx, ux * vx + uy * vy);
    const t1 = ang(1, 0, (xp - cxp) / rx, (yp - cyp) / ry);
    let dt = ang((xp - cxp) / rx, (yp - cyp) / ry, (-xp - cxp) / rx, (-yp - cyp) / ry);
    if (!sweep && dt > 0) dt -= 2 * Math.PI;
    else if (sweep && dt < 0) dt += 2 * Math.PI;
    const n = Math.max(3, Math.ceil((Math.abs(dt) * Math.max(rx, ry)) / seg));
    const out = [];
    for (let i = 1; i < n; i++) {
      const t = t1 + (dt * i) / n;
      out.push([co * rx * Math.cos(t) - si * ry * Math.sin(t) + cx, si * rx * Math.cos(t) + co * ry * Math.sin(t) + cy]);
    }
    out.push([x2, y2]);
    return out;
  }

  /**
   * SVG path data -> list of sub-paths, each a list of [x, y] points (curves and arcs flattened
   * into segments about `seg` long). Supports M L H V C S Q T A Z, relative and absolute,
   * implicit repeats and compact numbers like ".5.5" or "1-.3".
   */
  function parsePath(d, seg) {
    seg = seg || 0.08;
    let i = 0;
    const n = d.length, subs = [];
    const skip = () => { while (i < n && /[\s,]/.test(d[i])) i++; };
    const num = () => {
      skip();
      const m = /^[-+]?(?:\d+\.?\d*|\.\d+)(?:[eE][-+]?\d+)?/.exec(d.slice(i));
      if (!m) throw new Error(`path: number expected at ${i}`);
      i += m[0].length;
      return parseFloat(m[0]);
    };
    const flag = () => { skip(); const c = d[i++]; if (c !== '0' && c !== '1') throw new Error(`path: arc flag expected at ${i - 1}`); return c === '1'; };
    let x = 0, y = 0, sx = 0, sy = 0, cmd = null, prev = '', cx = 0, cy = 0, cur = null;
    const to = (nx, ny) => { cur.push([nx, ny]); x = nx; y = ny; };
    const bez = (pts) => { // cubic or quadratic Bezier from the current point
      const P = [[x, y], ...pts];
      let len = 0;
      for (let k = 1; k < P.length; k++) len += Math.hypot(P[k][0] - P[k - 1][0], P[k][1] - P[k - 1][1]);
      const steps = Math.max(2, Math.min(64, Math.ceil(len / seg)));
      for (let k = 1; k <= steps; k++) {
        const t = k / steps, u = 1 - t;
        const w = P.length === 4 ? [u * u * u, 3 * u * u * t, 3 * u * t * t, t * t * t] : [u * u, 2 * u * t, t * t];
        cur.push([w.reduce((a, wi, j) => a + wi * P[j][0], 0), w.reduce((a, wi, j) => a + wi * P[j][1], 0)]);
      }
      x = P[P.length - 1][0]; y = P[P.length - 1][1];
    };
    for (;;) {
      skip();
      if (i >= n) break;
      if (/[a-zA-Z]/.test(d[i])) cmd = d[i++];
      else if (!cmd || /[zZ]/.test(cmd)) throw new Error(`path: command expected at ${i}`);
      const rel = cmd === cmd.toLowerCase(), C = cmd.toUpperCase(), ox = rel ? x : 0, oy = rel ? y : 0;
      if (C !== 'M' && !cur) { cur = [[x, y]]; subs.push(cur); }
      switch (C) {
        case 'M': { const a = num() + ox, b = num() + oy; cur = [[a, b]]; subs.push(cur); x = sx = a; y = sy = b; cmd = rel ? 'l' : 'L'; break; }
        case 'L': { const a = num() + ox, b = num() + oy; to(a, b); break; }
        case 'H': to(num() + ox, y); break;
        case 'V': to(x, num() + oy); break;
        case 'C': { const p1 = [num() + ox, num() + oy], p2 = [num() + ox, num() + oy], e = [num() + ox, num() + oy]; bez([p1, p2, e]); cx = p2[0]; cy = p2[1]; break; }
        case 'S': {
          const p1 = /[CS]/.test(prev) ? [2 * x - cx, 2 * y - cy] : [x, y];
          const p2 = [num() + ox, num() + oy], e = [num() + ox, num() + oy];
          bez([p1, p2, e]); cx = p2[0]; cy = p2[1]; break;
        }
        case 'Q': { const q = [num() + ox, num() + oy], e = [num() + ox, num() + oy]; bez([q, e]); cx = q[0]; cy = q[1]; break; }
        case 'T': {
          const q = /[QT]/.test(prev) ? [2 * x - cx, 2 * y - cy] : [x, y];
          const e = [num() + ox, num() + oy];
          bez([q, e]); cx = q[0]; cy = q[1]; break;
        }
        case 'A': {
          const rx = num(), ry = num(), rot = num(), large = flag(), sweep = flag(), ex = num() + ox, ey = num() + oy;
          for (const q of arcPoints(x, y, rx, ry, rot, large, sweep, ex, ey, seg)) cur.push(q);
          x = ex; y = ey; break;
        }
        case 'Z': if (cur) { to(sx, sy); cur = null; } x = sx; y = sy; break;
        default: throw new Error(`path: unsupported command ${cmd}`);
      }
      prev = C;
    }
    return subs.map(sp => sp.filter((q, k) => !k || Math.hypot(q[0] - sp[k - 1][0], q[1] - sp[k - 1][1]) > 1e-9));
  }

  function polyArea(pts) { let a = 0; for (let k = 0; k < pts.length; k++) { const q = pts[k], r = pts[(k + 1) % pts.length]; a += q[0] * r[1] - r[0] * q[1]; } return a / 2; }

  function bboxOf(pts) {
    const xs = pts.map(q => q[0]), ys = pts.map(q => q[1]);
    return [Math.min(...xs), Math.min(...ys), Math.max(...xs), Math.max(...ys)];
  }
  function pointInPoly(pts, x, y) {
    let c = false;
    for (let i = 0, j = pts.length - 1; i < pts.length; j = i++) {
      const [xi, yi] = pts[i], [xj, yj] = pts[j];
      if ((yi > y) !== (yj > y) && x < ((xj - xi) * (y - yi)) / (yj - yi) + xi) c = !c;
    }
    return c;
  }

  /**
   * Each symbol as a list of closed outlines (`outlines`, the pieces cut out) in icon units (y down),
   * with the bounding box of them all and their total area.
   */
  const SYMBOLS = (() => {
    const out = {};
    for (const kind of SYMBOL_KINDS) {
      const src = SYMBOL_SOURCES[kind];
      let subs;
      if (src.fit) { // flatten at the same relative detail as the icon-grid art, then scale into the grid
        const [x0, y0, x1, y1] = bboxOf(parsePath(src.d, Infinity).flat());
        const ext = Math.max(x1 - x0, y1 - y0), k = SYMBOL_FIT / ext, mx = (x0 + x1) / 2, my = (y0 + y1) / 2;
        subs = parsePath(src.d, ext / 125).map(sp => sp.map(([x, y]) => [12 + (x - mx) * k, 12 + (y - my) * k]));
      } else subs = parsePath(src.d);
      if (src.skipFirst) subs = subs.slice(1);
      subs = subs.map(sp => {
        const a = sp[0], z = sp[sp.length - 1];
        return sp.length > 1 && Math.hypot(a[0] - z[0], a[1] - z[1]) < 1e-9 ? sp.slice(0, -1) : sp;
      }).filter(sp => sp.length >= 3 && Math.abs(polyArea(sp)) > 1e-9);
      const outlines = subs.filter((sp, i) => !subs.some((o, j) => j !== i && pointInPoly(o, sp[0][0], sp[0][1])));
      if (!outlines.length) throw new Error(`symbol ${kind}: no outline`);
      out[kind] = Object.freeze({ kind, outlines, bbox: bboxOf(outlines.flat()), area: outlines.reduce((a, o) => a + Math.abs(polyArea(o)), 0) });
    }
    return Object.freeze(out);
  })();

  /** Normalised symbol settings (missing settings mean "on, every kind, random"). */
  function symbolSettings(p) {
    const d = DEFAULTS.symbols, s = (p && p.symbols) || {};
    const kinds = Array.isArray(s.kinds) ? SYMBOL_KINDS.filter(k => s.kinds.includes(k)) : d.kinds.slice();
    const size = Number.isFinite(+s.size) ? Math.min(1, Math.max(0.2, +s.size)) : d.size;
    return { on: s.on === undefined ? d.on : (s.on ? 1 : 0), kinds, mode: s.mode === 'even' ? 'even' : 'random', seed: Number.isFinite(+s.seed) ? Math.floor(+s.seed) : d.seed, size,
      vertical: s.vertical === undefined ? d.vertical : (s.vertical ? 1 : 0) };
  }

  /**
   * Where a symbol sits on a card: centred, scaled to `size` of the largest box that keeps at least
   * one sheet thickness of material between the hole and every slot. Points are card-local mm
   * (centred, v up). With `vertical`, the symbol is turned 90° clockwise so it stands upright when
   * the card is held portrait (its long cols edge vertical), like a playing card.
   * w/h: extent along the card's u/v axes; symW/symH: the symbol's own width/height. Null when no room.
   */
  function symbolHole(p, kind, D) {
    D = D || derive(p);
    const sym = SYMBOLS[kind];
    if (!sym) return null;
    const web = Math.max(p.thickness, 1);
    const room = { w: D.W - 2 * D.d - 2 * web, h: D.H - 2 * D.d - 2 * web };
    if (room.w <= 0 || room.h <= 0) return null;
    const set = symbolSettings(p);
    const [x0, y0, x1, y1] = sym.bbox, bw = x1 - x0, bh = y1 - y0;
    const k = set.size * (set.vertical ? Math.min(room.w / bh, room.h / bw) : Math.min(room.w / bw, room.h / bh));
    const mx = (x0 + x1) / 2, my = (y0 + y1) / 2;
    const up = ([x, y]) => [(x - mx) * k, -(y - my) * k];            // symbol upright, v up
    const tf = set.vertical ? q => { const [a, b] = up(q); return [b, -a]; } : up; // turn = proper rotation, never a mirror
    const outlines = sym.outlines.map(o => o.map(tf));
    return { kind, outlines, w: (set.vertical ? bh : bw) * k, h: (set.vertical ? bw : bh) * k, symW: bw * k, symH: bh * k, vertical: !!set.vertical, room, web };
  }

  function rng(seed) { // mulberry32
    let a = seed >>> 0;
    return () => {
      a = (a + 0x6D2B79F5) >>> 0;
      let t = a;
      t = Math.imul(t ^ (t >>> 15), t | 1);
      t ^= t + Math.imul(t ^ (t >>> 7), t | 61);
      return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
    };
  }
  /**
   * Symbols for n printed cards. random: each card picks from the chosen kinds; even: the chosen
   * kinds in equal numbers (differing by at most one), shuffled. Same seed, same result.
   */
  function assignSymbols(n, p) {
    const s = symbolSettings(p);
    if (!s.on || !s.kinds.length) return Array(n).fill(null);
    const r = rng(s.seed * 7919 + 17);
    if (s.mode === 'even') {
      const out = Array.from({ length: n }, (_, i) => s.kinds[i % s.kinds.length]);
      for (let i = n - 1; i > 0; i--) { const j = Math.floor(r() * (i + 1)); [out[i], out[j]] = [out[j], out[i]]; }
      return out;
    }
    return Array.from({ length: n }, () => s.kinds[Math.floor(r() * s.kinds.length)]);
  }
  /** Symbol shown on a card in the 3D build (stable per card id). */
  function symbolForCard(id, p) {
    const s = symbolSettings(p);
    if (!s.on || !s.kinds.length) return null;
    if (s.mode === 'even') return s.kinds[(Math.max(1, id) - 1) % s.kinds.length];
    return s.kinds[Math.floor(rng((s.seed * 7919 + 17) ^ Math.imul(id, 2654435761))() * s.kinds.length)];
  }

  // ---------------------------------------------------------------- laser sheet layout
  const INCH = 25.4;
  // Glowforge (Basic/Plus/Pro): 19.5 x 11 in print area. Sizes in mm.
  const GLOWFORGE = Object.freeze({ bedW: 19.5 * INCH, bedH: 11 * INCH, sheetW: 12 * INCH, sheetH: 12 * INCH,
    sheetMargin: 0.125 * INCH, bedMargin: 0.05 * INCH, gap: 2, shared: false, kerf: 0.2 });

  /**
   * Most cards of w x h (mm) that fit a W x H area with spacing s between them. Tries a single
   * grid in either orientation and every two-block split (a grid of one orientation beside or
   * above a grid of the other), which is near-optimal for identical rectangles.
   */
  function packRect(W, H, w, h, s) {
    const fit = (L, a) => (L + s + 1e-9 >= a ? Math.floor((L + s + 1e-9) / (a + s)) : 0);
    const grid = (x, y, BW, BH, cw, ch, rot) => {
      const nx = fit(BW, cw), ny = fit(BH, ch);
      return nx && ny ? { count: nx * ny, blocks: [{ x, y, nx, ny, cw, ch, rot }] } : { count: 0, blocks: [] };
    };
    const orients = [[w, h, 0], [h, w, 1]];
    let best = { count: 0, blocks: [] };
    const consider = c => {
      if (c.count > best.count || (c.count === best.count && c.count && c.blocks.length < best.blocks.length)) best = c;
    };
    const join = (a, b) => ({ count: a.count + b.count, blocks: a.blocks.concat(b.blocks) });
    for (const [cw, ch, rot] of orients) {
      consider(grid(0, 0, W, H, cw, ch, rot));
      for (let k = 1, nx = fit(W, cw); k < nx; k++) { // k columns, then the rest of the width
        const used = k * (cw + s), a = grid(0, 0, used - s, H, cw, ch, rot);
        for (const [ow, oh, orot] of orients) consider(join(a, grid(used, 0, W - used, H, ow, oh, orot)));
      }
      for (let k = 1, ny = fit(H, ch); k < ny; k++) { // k rows, then the rest of the height
        const used = k * (ch + s), a = grid(0, 0, W, used - s, cw, ch, rot);
        for (const [ow, oh, orot] of orients) consider(join(a, grid(0, used, W, H - used, ow, oh, orot)));
      }
    }
    return best;
  }

  /** Card outline as drawn for cutting (kerf-compensated), origin at its bottom-left, v up. */
  function cutOutline(p, kerf) {
    const pts = cardOutline(p, kerf);
    const prof = profile(p);
    const x0 = Math.min(...pts.map(q => q[0])), y0 = Math.min(...pts.map(q => q[1]));
    const n = pts.map(q => [q[0] - x0, q[1] - y0]);
    return { pts: n, w: Math.max(...n.map(q => q[0])), h: Math.max(...n.map(q => q[1])), slots: prof.slots.length };
  }

  /**
   * Lay cards out on a laser bed. opts (mm): bedW, bedH, sheetW, sheetH, sheetMargin, bedMargin,
   * gap (separate cuts), shared (neighbours share one cut line), kerf, count (0 = fill).
   * The usable area is the sheet (less its margin) inside the bed's print area (less its margin);
   * a non-square sheet is tried both ways round. Coordinates are y-down, origin at the usable area's corner.
   */
  function sheetLayout(p, opts) {
    const o = { ...GLOWFORGE, ...(opts || {}) };
    const D = derive(p), out = cutOutline(p, o.kerf);
    const s = o.shared ? 0 : Math.max(0, o.gap);
    let best = null;
    for (const [sw, sh] of [[o.sheetW, o.sheetH], [o.sheetH, o.sheetW]]) {
      const W = Math.min(sw - 2 * o.sheetMargin, o.bedW - 2 * o.bedMargin);
      const H = Math.min(sh - 2 * o.sheetMargin, o.bedH - 2 * o.bedMargin);
      if (W <= 0 || H <= 0) continue;
      const pack = packRect(W, H, out.w, out.h, s);
      if (!best || pack.count > best.pack.count) best = { W, H, sheetW: sw, sheetH: sh, pack };
    }
    if (!best) return { count: 0, backs: 0, max: 0, placements: [], W: 0, H: 0, utilization: 0, outline: out, opts: o };
    const placements = [];
    for (const b of best.pack.blocks) for (let j = 0; j < b.ny; j++) for (let i = 0; i < b.nx; i++) {
      placements.push({ x: b.x + i * (b.cw + s), y: b.y + j * (b.ch + s), rot: b.rot });
    }
    placements.sort((a, b) => a.y - b.y || a.x - b.x);
    const max = placements.length;
    if (o.count > 0) placements.length = Math.min(max, Math.floor(o.count));
    // card backs: the last `backs` cards carry the art instead of a symbol
    const backs = o.art && artFit(p, o.art, D, o.artOpts) ? Math.min(placements.length, Math.max(0, Math.floor(+o.backs || 0))) : 0;
    const kinds = assignSymbols(placements.length - backs, p);
    placements.forEach((pl, i) => { pl.back = i >= placements.length - backs; pl.symbol = pl.back ? null : kinds[i]; });
    const cardArea = D.Wcut * D.Hcut - out.slots * D.slotW * Math.max(0, D.dp) - (4 - Math.PI) * D.radius * D.radius;
    return {
      W: best.W, H: best.H, sheetW: best.sheetW, sheetH: best.sheetH, gap: s, shared: !!o.shared, kerf: o.kerf,
      outline: out, placements, count: placements.length, backs, max, blocks: best.pack.blocks, cardArea,
      utilization: (placements.length * cardArea) / (best.sheetW * best.sheetH), opts: o,
    };
  }

  /** Drawn outline of one placed card in layout coordinates (y down). Sideways cards are turned 90°. */
  function placedOutline(L, pl, pts) {
    const { h } = L.outline;
    return (pts || L.outline.pts).map(([u, v]) => (pl.rot ? [pl.x + v, pl.y + u] : [pl.x + u, pl.y + (h - v)]));
  }
  /** A placed card's symbol hole in layout coordinates (a list of outlines, one per piece), or null. */
  function placedHole(p, L, pl, D) {
    if (!pl.symbol) return null;
    const hole = symbolHole(p, pl.symbol, D);
    if (!hole) return null;
    const { w, h } = L.outline; // centred card coords -> outline coords (bottom-left origin)
    return hole.outlines.map(o => placedOutline(L, pl, o.map(([u, v]) => [u + w / 2, v + h / 2])));
  }

  /**
   * Cut geometry for a layout. Separate cuts: one closed outline per card. Shared cut lines:
   * every outline is broken into its straight edges and overlapping edges are merged, so a line
   * two cards share is cut once (slot pockets facing each other become small drop-out scraps).
   */
  function layoutCuts(L, p) {
    const polys = L.placements.map(pl => placedOutline(L, pl));
    const D = p ? derive(p) : null;
    const holes = p ? L.placements.map(pl => placedHole(p, L, pl, D)).filter(Boolean) : [];
    const fit = p && L.opts && L.opts.art ? artFit(p, L.opts.art, D, L.opts.artOpts) : null;
    const backs = fit ? L.placements.map(pl => placedArt(p, L, pl, D, fit)).filter(Boolean) : [];
    const ring = pts => pts.reduce((b, q, i) => { const r = pts[(i + 1) % pts.length]; return b + Math.hypot(r[0] - q[0], r[1] - q[1]); }, 0);
    const line = pts => pts.reduce((b, q, i) => (i ? b + Math.hypot(q[0] - pts[i - 1][0], q[1] - pts[i - 1][1]) : 0), 0);
    const holeLen = holes.flat().reduce((a, pts) => a + ring(pts), 0) + backs.reduce((a, b) => a + b.cut.reduce((c, pts) => c + line(pts), 0), 0);
    const scoreLength = backs.reduce((a, b) => a + b.score.reduce((c, pts) => c + line(pts), 0), 0);
    const perim = ring;
    const extra = { backs, scoreLength };
    if (!L.shared) return { polys, holes, holeLength: holeLen, segments: null, curves: [], length: polys.reduce((a, q) => a + perim(q), 0), ...extra };
    const lines = { h: new Map(), v: new Map() };
    const key = x => (Math.round(x * 1e4) / 1e4).toFixed(4);
    // Rounded corners: runs of slanted chords are never shared, so they are cut as they are.
    const curves = [];
    let curveLen = 0;
    const axis = (a, b) => (Math.abs(a[1] - b[1]) < 1e-6 ? 'h' : Math.abs(a[0] - b[0]) < 1e-6 ? 'v' : null);
    for (const pts of polys) {
      const n = pts.length;
      let s0 = 0; // start where an axis edge ends, so no corner arc wraps round the array end
      while (s0 < n && !axis(pts[(s0 - 1 + n) % n], pts[s0])) s0++;
      let curve = null;
      for (let j = 0; j < n; j++) {
        const i = (s0 + j) % n, a = pts[i], b = pts[(i + 1) % n], dir = axis(a, b);
        if (!dir) {
          if (!curve) { curve = [a]; curves.push(curve); }
          curve.push(b); curveLen += Math.hypot(b[0] - a[0], b[1] - a[1]);
          continue;
        }
        curve = null;
        if (dir === 'h') {
          if (Math.abs(a[0] - b[0]) < 1e-9) continue;
          const k = key(a[1]); if (!lines.h.has(k)) lines.h.set(k, []);
          lines.h.get(k).push([Math.min(a[0], b[0]), Math.max(a[0], b[0])]);
        } else {
          const k = key(a[0]); if (!lines.v.has(k)) lines.v.set(k, []);
          lines.v.get(k).push([Math.min(a[1], b[1]), Math.max(a[1], b[1])]);
        }
      }
    }
    const segments = [];
    let length = 0;
    for (const [dir, map] of [['h', lines.h], ['v', lines.v]]) for (const [k, ivs] of map) {
      ivs.sort((a, b) => a[0] - b[0]);
      let cur = ivs[0].slice();
      const flush = () => { segments.push({ dir, at: +k, a: cur[0], b: cur[1] }); length += cur[1] - cur[0]; };
      for (const iv of ivs.slice(1)) {
        if (iv[0] <= cur[1] + 1e-6) cur[1] = Math.max(cur[1], iv[1]);
        else { flush(); cur = iv.slice(); }
      }
      flush();
    }
    return { polys, holes, holeLength: holeLen, segments, curves, length: length + curveLen, paths: chainSegments(segments), ...extra };
  }

  /**
   * Join the merged cut segments into long continuous paths, so the laser cuts in long runs
   * instead of stopping and starting at every corner. Segments are split where another segment
   * ends on them, then walked edge by edge (going straight on where possible). Each edge is used
   * exactly once, so nothing is cut twice.
   */
  function chainSegments(segments) {
    const K = (x, y) => `${Math.round(x * 1e4)},${Math.round(y * 1e4)}`;
    const ends = { h: new Map(), v: new Map() }; // endpoints lying on each line
    const addEnd = (dir, at, t) => { const k = Math.round(at * 1e4); if (!ends[dir].has(k)) ends[dir].set(k, []); ends[dir].get(k).push(t); };
    for (const sg of segments) {
      const p0 = sg.dir === 'h' ? [sg.a, sg.at] : [sg.at, sg.a], p1 = sg.dir === 'h' ? [sg.b, sg.at] : [sg.at, sg.b];
      for (const [x, y] of [p0, p1]) { addEnd('h', y, x); addEnd('v', x, y); }
    }
    const nodes = new Map(); // key -> { x, y, edges: [edgeIndex] }
    const edges = [];
    const node = (x, y) => { const k = K(x, y); if (!nodes.has(k)) nodes.set(k, { x, y, edges: [] }); return k; };
    for (const sg of segments) {
      const cuts = (ends[sg.dir].get(Math.round(sg.at * 1e4)) || []).filter(t => t > sg.a + 1e-6 && t < sg.b - 1e-6);
      const ts = [sg.a, ...[...new Set(cuts.map(t => Math.round(t * 1e4) / 1e4))].sort((a, b) => a - b), sg.b];
      for (let i = 0; i + 1 < ts.length; i++) {
        const [x0, y0, x1, y1] = sg.dir === 'h' ? [ts[i], sg.at, ts[i + 1], sg.at] : [sg.at, ts[i], sg.at, ts[i + 1]];
        const a = node(x0, y0), b = node(x1, y1), e = edges.length;
        edges.push({ a, b, dir: sg.dir, used: false });
        nodes.get(a).edges.push(e); nodes.get(b).edges.push(e);
      }
    }
    const free = k => nodes.get(k).edges.filter(e => !edges[e].used);
    const paths = [];
    const starts = () => { // odd-degree nodes first, so open chains start at their ends
      for (const [k] of nodes) if (free(k).length % 2) return k;
      for (const [k] of nodes) if (free(k).length) return k;
      return null;
    };
    for (let k = starts(); k !== null; k = starts()) {
      const pts = [[nodes.get(k).x, nodes.get(k).y]];
      let cur = k, lastDir = null;
      for (;;) {
        const opts = free(cur);
        if (!opts.length) break;
        const e = opts.find(i => edges[i].dir === lastDir) ?? opts[0];
        edges[e].used = true;
        cur = edges[e].a === cur ? edges[e].b : edges[e].a;
        lastDir = edges[e].dir;
        const n = nodes.get(cur), prev = pts[pts.length - 1], prev2 = pts[pts.length - 2];
        if (prev2 && ((prev2[0] === prev[0] && prev[0] === n.x) || (prev2[1] === prev[1] && prev[1] === n.y))) pts[pts.length - 1] = [n.x, n.y];
        else pts.push([n.x, n.y]);
      }
      paths.push(pts);
    }
    return paths;
  }

  /** Whole-sheet cut file (mm units, one red cut layer). */
  function layoutSVG(p, L) {
    const D = derive(p), cuts = layoutCuts(L, p), f = x => +x.toFixed(4);
    const inch = x => (x / INCH).toFixed(3);
    let body = '';
    if (cuts.segments) {
      body = cuts.paths.concat(cuts.curves).map(pts => `    <path d="M${pts.map(q => `${f(q[0])} ${f(q[1])}`).join('L')}"/>\n`).join('');
    } else {
      body = cuts.polys.map(pts => `    <polygon points="${pts.map(q => `${f(q[0])},${f(q[1])}`).join(' ')}"/>\n`).join('');
    }
    return `<?xml version="1.0" encoding="UTF-8"?>
<svg xmlns="http://www.w3.org/2000/svg" width="${f(L.W)}mm" height="${f(L.H)}mm" viewBox="0 0 ${f(L.W)} ${f(L.H)}">
  <title>${L.count} slot cards ${p.cols}x${p.rows}, pitch ${f(p.pitch)} mm</title>
  <desc>${L.count} cards (${f(D.Wcut)} x ${f(D.Hcut)} mm each) for a ${inch(L.sheetW)} x ${inch(L.sheetH)} in sheet. The artwork spans the usable area, ${inch(L.W)} x ${inch(L.H)} in: place it on the sheet ${inch(L.opts.sheetMargin)} in from the edges. ${L.shared ? 'Neighbouring cards share cut lines.' : `Cards are ${f(L.gap)} mm apart.`} Sheet ${f(p.thickness)} mm, slot ${f(D.slotW)} mm wide (${p.halfSlots ? 'every half step' : 'one per cell'}), kerf compensation ${f(L.kerf)} mm. Cut length ${(cuts.length / 1000).toFixed(2)} m.${cuts.backs.length ? ` ${cuts.backs.length} card backs (${L.opts.art.name}): black lines are scored (${(cuts.scoreLength / 1000).toFixed(2)} m), blue lines cut out.` : ''}</desc>
${backGroups(cuts.backs)}${symbolGroup(cuts.holes, f)}  <g id="card-outlines" fill="none" stroke="#ff0000" stroke-width="0.1" stroke-linecap="square">
${body}  </g>
</svg>
`;
  }
  // Card-back art: scored lines in black (one path per card), cut-outs in blue like the symbol holes.
  function backGroups(backs) {
    if (!backs.length) return '';
    const g = x => +x.toFixed(3);
    const d = list => list.map(pts => `M${pts.map(q => `${g(q[0])} ${g(q[1])}`).join('L')}`).join('');
    const cut = backs.filter(b => b.cut.length);
    return `  <g id="card-back-score" fill="none" stroke="#000000" stroke-width="0.1" stroke-linecap="round" stroke-linejoin="round">\n` +
      backs.map(b => `    <path d="${d(b.score)}"/>\n`).join('') + '  </g>\n' +
      (cut.length ? `  <g id="card-back-cutouts" fill="none" stroke="#0000ff" stroke-width="0.1">\n` + cut.map(b => `    <path d="${d(b.cut)}"/>\n`).join('') + '  </g>\n' : '');
  }
  // Symbol holes get their own colour (blue) so the laser app shows them as a separate step,
  // which can be cut first, scored instead, or skipped. One path per card, one sub-path per piece.
  function symbolGroup(holes, f) {
    if (!holes.length) return '';
    return `  <g id="symbol-cutouts" fill="none" stroke="#0000ff" stroke-width="0.1">\n` +
      holes.map(rings => `    <path d="${rings.map(pts => `M${pts.map(q => `${f(q[0])} ${f(q[1])}`).join('L')}Z`).join('')}"/>\n`).join('') + '  </g>\n';
  }

  // ---------------------------------------------------------------- card-back art
  /*
   * Artwork from an SVG file drawn on some of the cards in the sheet file, in place of their symbol:
   * black strokes are scored, blue strokes are cut out, and red (the art's own card outline) and any
   * other colour is ignored. Curves are flattened; transforms on groups and shapes are applied.
   */
  const ART_KIND = c => {
    c = String(c || '').trim().toLowerCase().replace(/\s+/g, '');
    if (/^(#000|#000000|black|rgb\(0,0,0\))$/.test(c)) return 'score';
    if (/^(#00f|#0000ff|blue|rgb\(0,0,255\))$/.test(c)) return 'cut';
    if (/^(#f00|#ff0000|red|rgb\(255,0,0\))$/.test(c)) return 'red';
    return c && c !== 'none' ? 'other' : null;
  };
  const I2 = [1, 0, 0, 1, 0, 0]; // SVG matrix(a b c d e f)
  const mulM = (m, n) => [m[0] * n[0] + m[2] * n[1], m[1] * n[0] + m[3] * n[1], m[0] * n[2] + m[2] * n[3], m[1] * n[2] + m[3] * n[3],
    m[0] * n[4] + m[2] * n[5] + m[4], m[1] * n[4] + m[3] * n[5] + m[5]];
  function parseTransform(t) {
    let m = I2;
    const re = /(matrix|translate|scale|rotate|skewX|skewY)\s*\(([^)]*)\)/g;
    for (let r; (r = re.exec(t || ''));) {
      const a = r[2].split(/[\s,]+/).filter(Boolean).map(Number);
      let n = I2;
      if (r[1] === 'matrix' && a.length === 6) n = a;
      else if (r[1] === 'translate') n = [1, 0, 0, 1, a[0] || 0, a[1] || 0];
      else if (r[1] === 'scale') n = [a[0], 0, 0, a.length > 1 ? a[1] : a[0], 0, 0];
      else if (r[1] === 'rotate') {
        const q = (a[0] * Math.PI) / 180, co = Math.cos(q), si = Math.sin(q), cx = a[1] || 0, cy = a[2] || 0;
        n = mulM(mulM([1, 0, 0, 1, cx, cy], [co, si, -si, co, 0, 0]), [1, 0, 0, 1, -cx, -cy]);
      } else if (r[1] === 'skewX') n = [1, 0, Math.tan((a[0] * Math.PI) / 180), 1, 0, 0];
      else if (r[1] === 'skewY') n = [1, Math.tan((a[0] * Math.PI) / 180), 0, 1, 0, 0];
      m = mulM(m, n);
    }
    return m;
  }
  // a basic shape as path data
  function shapeD(tag, A) {
    const n = k => parseFloat(A[k]) || 0;
    switch (tag) {
      case 'path': return A.d || '';
      case 'rect': {
        const x = n('x'), y = n('y'), w = n('width'), h = n('height');
        if (w <= 0 || h <= 0) return '';
        let rx = A.rx != null ? n('rx') : A.ry != null ? n('ry') : 0, ry = A.ry != null ? n('ry') : rx;
        rx = Math.min(rx, w / 2); ry = Math.min(ry, h / 2);
        if (!rx || !ry) return `M${x},${y}H${x + w}V${y + h}H${x}Z`;
        return `M${x + rx},${y}H${x + w - rx}A${rx},${ry} 0 0 1 ${x + w},${y + ry}V${y + h - ry}A${rx},${ry} 0 0 1 ${x + w - rx},${y + h}` +
          `H${x + rx}A${rx},${ry} 0 0 1 ${x},${y + h - ry}V${y + ry}A${rx},${ry} 0 0 1 ${x + rx},${y}Z`;
      }
      case 'circle': case 'ellipse': {
        const cx = n('cx'), cy = n('cy'), rx = tag === 'circle' ? n('r') : n('rx'), ry = tag === 'circle' ? n('r') : n('ry');
        return rx > 0 && ry > 0 ? `M${cx - rx},${cy}A${rx},${ry} 0 1 0 ${cx + rx},${cy}A${rx},${ry} 0 1 0 ${cx - rx},${cy}Z` : '';
      }
      case 'line': return `M${n('x1')},${n('y1')}L${n('x2')},${n('y2')}`;
      case 'polyline': case 'polygon': {
        const v = (A.points || '').trim().split(/[\s,]+/).filter(Boolean);
        return v.length >= 4 ? `M${v.join(' ')}${tag === 'polygon' ? 'Z' : ''}` : '';
      }
      default: return '';
    }
  }

  /**
   * Card-back art from SVG text: { score: [polyline], cut: [polyline], box, cutBox, ignored: {red, other} }
   * in the file's own coordinates (y down). Throws when there is nothing to score or cut.
   */
  function parseArtSVG(text, name) {
    text = String(text || '')
      .replace(/<!--[\s\S]*?-->/g, '').replace(/<!\[CDATA\[[\s\S]*?\]\]>/g, '')
      .replace(/<(metadata|defs|title|desc|style|script|clipPath|mask|symbol|pattern|marker)\b[\s\S]*?<\/\1>/g, '');
    const vb = /<svg\b[^>]*\bviewBox\s*=\s*["']([^"']*)["']/.exec(text);
    const vbn = vb ? vb[1].trim().split(/[\s,]+/).map(Number) : null;
    const ext = vbn && vbn.length === 4 && vbn[2] > 0 ? Math.max(vbn[2], vbn[3]) : 1000;
    const seg = ext / 800; // flattening: ~1/800 of the art, far finer than a laser line once scaled to a card
    const attrs = str => {
      const A = {};
      for (let r, re = /([\w:-]+)\s*=\s*("([^"]*)"|'([^']*)')/g; (r = re.exec(str));) A[r[1]] = r[3] !== undefined ? r[3] : r[4];
      for (const decl of (A.style || '').split(';')) { const i = decl.indexOf(':'); if (i > 0) A[decl.slice(0, i).trim()] = decl.slice(i + 1).trim(); }
      return A;
    };
    const out = { name: name || 'art', score: [], cut: [], items: [], ignored: { red: 0, other: 0 } };
    let el = 0;
    const stack = [{ m: I2, stroke: null, hidden: false }];
    for (let r, re = /<(\/?)([a-zA-Z][\w:.-]*)([^>]*?)(\/?)>/g; (r = re.exec(text));) {
      const [, close, tag, rest, self] = r;
      if (close) { if (tag === 'g' || tag === 'svg' || tag === 'a') stack.length > 1 && stack.pop(); continue; }
      const A = attrs(rest), top = stack[stack.length - 1];
      const m = A.transform ? mulM(top.m, parseTransform(A.transform)) : top.m;
      const stroke = A.stroke !== undefined && A.stroke !== 'inherit' ? A.stroke : top.stroke;
      const hidden = top.hidden || A.display === 'none' || A.visibility === 'hidden';
      if (tag === 'g' || tag === 'svg' || tag === 'a') { if (!self) stack.push({ m: tag === 'svg' ? top.m : m, stroke, hidden }); continue; }
      const d = shapeD(tag, A);
      if (!d || hidden) continue;
      const kind = ART_KIND(stroke);
      if (kind === 'red' || kind === 'other') { out.ignored[kind]++; continue; }
      if (!kind) { if (ART_KIND(A.fill) && A.fill !== 'none') out.ignored.other++; continue; }
      el++;
      for (const sp of parsePath(d, seg)) {
        if (sp.length < 2) continue;
        const pts = sp.map(([x, y]) => [m[0] * x + m[2] * y + m[4], m[1] * x + m[3] * y + m[5]]);
        out[kind].push(pts);
        out.items.push({ kind, pts, el });
      }
    }
    if (!out.score.length && !out.cut.length) throw new Error('No black (score) or blue (cut) lines found in this SVG.');
    const all = out.score.concat(out.cut).flat();
    out.box = bboxOf(all);
    out.cutBox = out.cut.length ? bboxOf(out.cut.flat()) : null;
    out.points = all.length;
    // The centre emblem: shapes lying wholly in the middle of the art (here the eye and its brackets).
    // They can be enlarged, and are never stretched.
    const [bx0, by0, bx1, by1] = out.box, cx = (bx0 + bx1) / 2, cy = (by0 + by1) / 2, rx = 0.3 * (bx1 - bx0), ry = 0.3 * (by1 - by0);
    const elBox = new Map();
    for (const it of out.items) { const b = bboxOf(it.pts), o = elBox.get(it.el); elBox.set(it.el, o ? [Math.min(o[0], b[0]), Math.min(o[1], b[1]), Math.max(o[2], b[2]), Math.max(o[3], b[3])] : b); }
    for (const it of out.items) {
      const b = elBox.get(it.el);
      it.centre = b[0] >= cx - rx && b[2] <= cx + rx && b[1] >= cy - ry && b[3] <= cy + ry;
      it.box = bboxOf(it.pts);
    }
    out.centreCount = new Set(out.items.filter(it => it.centre).map(it => it.el)).size;
    return out;
  }

  const ART_DEFAULTS = Object.freeze({ fill: true, centre: 2.3 });
  /**
   * How the art sits on a card, centred inside the slot bottoms, never mirrored (turned 90° when
   * that fits it larger). opts.fill: the art fills the card face with the same border on all four
   * sides; it is scaled to fit across, and along the other way only the middle half is stretched,
   * so the ends (corner ornaments, pigs) keep their shape. Cut-outs (blue) and the centre emblem are
   * moved, never stretched; opts.centre enlarges the emblem. Scored lines stay at least 1 mm inside
   * the slot bottoms, cut-outs at least a sheet thickness, like the symbols.
   * Returns { k, rot, w, h, border, stretch, place(item) -> centred card points (v up) }, or null.
   */
  function artFit(p, art, D, opts) {
    D = D || derive(p);
    if (!art) return null;
    const o = { ...ART_DEFAULTS, ...(opts || {}) };
    const fill = o.fill !== false && o.fill !== 0, centre = Math.min(4, Math.max(0.25, +o.centre || 1));
    const web = Math.max(p.thickness, 1), fw = D.W - 2 * D.d, fh = D.H - 2 * D.d;
    const [x0, y0, x1, y1] = art.box, cx = (x0 + x1) / 2, cy = (y0 + y1) / 2, bw = x1 - x0, bh = y1 - y0;
    const items = art.items || art.score.map(pts => ({ kind: 'score', pts })).concat(art.cut.map(pts => ({ kind: 'cut', pts })));
    const build = (rot, border) => {
      const Tu = fw - 2 * border, Tv = fh - 2 * border;
      if (Tu <= 0 || Tv <= 0) return null;
      const ex = rot ? Tv : Tu, ey = rot ? Tu : Tv;   // room along the art's own x and y
      const k = Math.min(ex / bw, ey / bh);
      if (!(k > 0)) return null;
      // stretch along the art axis with room to spare: the middle half only
      const along = !fill ? null : ex / bw > ey / bh + 1e-9 ? 0 : ey / bh > ex / bw + 1e-9 ? 1 : null;
      const len = along === 0 ? bw : bh, room = along === 0 ? ex : ey, hm = len / 4;
      const s = along === null ? 1 : (room / k - len / 2) / (len / 2);
      const st = t => (Math.abs(t) <= hm ? t * s : Math.sign(t) * (hm * s + Math.abs(t) - hm));
      const f = ([x, y]) => [k * (along === 0 ? st(x - cx) : x - cx), k * (along === 1 ? st(y - cy) : y - cy)];
      const orient = rot ? ([X, Y]) => [-Y, -X] : ([X, Y]) => [X, -Y]; // y down in the art, v up on the card
      const place = it => {
        if (it.centre) return it.pts.map(([x, y]) => orient([centre * k * (x - cx), centre * k * (y - cy)]));
        if (it.kind === 'cut' && along !== null) { // a cut-out moves with the stretch but keeps its shape
          const b = it.box || bboxOf(it.pts), ax = (b[0] + b[2]) / 2, ay = (b[1] + b[3]) / 2, A = f([ax, ay]);
          return it.pts.map(([x, y]) => orient([A[0] + k * (x - ax), A[1] + k * (y - ay)]));
        }
        return it.pts.map(q => orient(f(q)));
      };
      return { k, rot, border, stretch: s, along, w: rot ? (along === 1 ? room : bh * k) : (along === 0 ? room : bw * k),
        h: rot ? (along === 0 ? room : bw * k) : (along === 1 ? room : bh * k), place };
    };
    // grow the border until the cut-outs keep their web to the slots (converges fast: they sit near the edge)
    const settle = rot => {
      let border = 1, fit = null;
      for (let i = 0; i < 40; i++) {
        fit = build(rot, border);
        if (!fit) return null;
        let gap = Infinity;
        for (const it of items) if (it.kind === 'cut') for (const [u, v] of fit.place(it)) gap = Math.min(gap, fw / 2 - Math.abs(u), fh / 2 - Math.abs(v));
        if (gap >= web - 1e-9) return fit;
        border += web - gap + 1e-6; // a hair extra so it lands on the safe side
      }
      return null;
    };
    const a = settle(0), b = settle(1);
    const fit = !a ? b : !b ? a : b.k > a.k + 1e-9 ? b : a;
    if (!fit) return null;
    fit.map = q => fit.place({ kind: 'score', pts: [q] })[0];
    fit.centre = centre;
    return fit;
  }
  /** A placed card's back art in layout coordinates: { score: [polyline], cut: [ring] }, or null. */
  function placedArt(p, L, pl, D, fit) {
    const art = L.opts && L.opts.art;
    if (!pl.back || !art) return null;
    fit = fit || artFit(p, art, D, L.opts.artOpts);
    if (!fit) return null;
    const { w, h } = L.outline, out = { score: [], cut: [] };
    const items = art.items || art.score.map(pts => ({ kind: 'score', pts })).concat(art.cut.map(pts => ({ kind: 'cut', pts })));
    for (const it of items) out[it.kind].push(placedOutline(L, pl, fit.place(it).map(([u, v]) => [u + w / 2, v + h / 2])));
    return out;
  }

  /**
   * Card sizes that use a sheet well: for each card count, the largest pitch that still fits it
   * (bigger cards at the same count = more of the sheet used). Pitches below `minPitch` are skipped.
   */
  function bestPitches(p, opts, range) {
    const r = { min: 12, max: 40, step: 0.05, ...(range || {}) };
    const byCount = new Map();
    for (let S = r.min; S <= r.max + 1e-9; S += r.step) {
      const q = { ...p, pitch: Math.round(S * 100) / 100 };
      const L = sheetLayout(q, { ...opts, count: 0 });
      if (!L.max) continue;
      const prev = byCount.get(L.max);
      if (!prev || q.pitch > prev.pitch) byCount.set(L.max, { pitch: q.pitch, count: L.max, utilization: L.utilization, layout: L });
    }
    return [...byCount.values()].sort((a, b) => a.pitch - b.pitch);
  }

  // ---------------------------------------------------------------- cut file export
  /**
   * The card's cut outline (v up, CCW, grid coordinates): kerf-compensated by kerf/2 on every side,
   * then corners rounded (an arc grown by kerf/2 keeps its centre, so the radius grows by kerf/2).
   */
  function cardOutline(p, kerf) {
    const prof = profile(p);
    if (!kerf) return prof.outline;
    return roundCorners(offsetOrtho(prof.pts, kerf / 2), prof.radius ? prof.radius + kerf / 2 : 0);
  }

  function offsetOrtho(pts, delta) {
    const n = pts.length, out = [];
    const nrm = (a, b) => {
      const dx = b[0] - a[0], dy = b[1] - a[1], L = Math.hypot(dx, dy) || 1;
      return [dy / L, -dx / L]; // outward for a CCW polygon
    };
    for (let i = 0; i < n; i++) {
      const p0 = pts[(i - 1 + n) % n], p1 = pts[i], p2 = pts[(i + 1) % n];
      const n1 = nrm(p0, p1), n2 = nrm(p1, p2);
      const same = Math.abs(n1[0] - n2[0]) < 1e-12 && Math.abs(n1[1] - n2[1]) < 1e-12;
      out.push(same
        ? [p1[0] + delta * n1[0], p1[1] + delta * n1[1]]
        : [p1[0] + delta * (n1[0] + n2[0]), p1[1] + delta * (n1[1] + n2[1])]);
    }
    return out;
  }

  /**
   * Laser-cut SVG in millimetres. `kerf` grows the outline by kerf/2 on every side
   * so the part comes out at nominal size (slots get narrower by `kerf`).
   */
  function exportSVG(p, opts) {
    opts = opts || {};
    const kerf = +opts.kerf || 0;
    const copies = Math.max(1, Math.floor(+opts.copies || 1));
    const gap = opts.gap != null ? opts.gap : 3, margin = opts.margin != null ? opts.margin : 5;
    const pts = cardOutline(p, kerf);
    const xs = pts.map(q => q[0]), ys = pts.map(q => q[1]);
    const minx = Math.min(...xs), maxx = Math.max(...xs), miny = Math.min(...ys), maxy = Math.max(...ys);
    const w = maxx - minx, h = maxy - miny;
    const perRow = Math.max(1, opts.perRow || Math.ceil(Math.sqrt(copies)));
    const nRows = Math.ceil(copies / perRow);
    const TW = 2 * margin + perRow * w + (perRow - 1) * gap;
    const TH = 2 * margin + nRows * h + (nRows - 1) * gap;
    const f = x => +x.toFixed(4);
    let polys = '';
    const D = derive(p), kinds = assignSymbols(copies, p), holes = [];
    for (let k = 0; k < copies; k++) {
      const ox = margin + (k % perRow) * (w + gap), oy = margin + Math.floor(k / perRow) * (h + gap);
      polys += `    <polygon points="${pts.map(q => `${f(ox + q[0] - minx)},${f(oy + maxy - q[1])}`).join(' ')}"/>\n`;
      const hole = kinds[k] && symbolHole(p, kinds[k], D);
      if (hole) holes.push(hole.outlines.map(o => o.map(([u, v]) => [ox + u + D.W / 2 - minx, oy + maxy - (v + D.H / 2)])));
    }
    return `<?xml version="1.0" encoding="UTF-8"?>
<svg xmlns="http://www.w3.org/2000/svg" width="${f(TW)}mm" height="${f(TH)}mm" viewBox="0 0 ${f(TW)} ${f(TH)}">
  <title>Slot card ${p.cols}x${p.rows}</title>
  <desc>pitch ${f(p.pitch)} mm; ${p.halfSlots ? 'slots every half pitch' : 'one slot per cell'}; sheet ${f(p.thickness)} mm; card ${f(D.Wcut)} x ${f(D.Hcut)} mm (edges ${D.e ? 'trimmed ' + f(D.e) + ' mm inside the grid' : 'on the grid'}); slot ${f(D.slotW)} wide x ${f(D.dp)} deep from the edge (clearance ${f(p.clearance)} mm); kerf compensation ${f(kerf)} mm</desc>
  <g id="card-outlines" fill="none" stroke="#ff0000" stroke-width="0.1">
${polys}  </g>
${symbolGroup(holes, f)}</svg>
`;
  }

  // ---------------------------------------------------------------- 3D-printed base
  /*
   * A printed plate with grooves on every half-pitch grid line in both directions: exactly where
   * card planes sit in the simulator, so a card drops in standing up, either way round, at any
   * grid position. The plate spans whole grid cells (cell edges on whole-pitch lines, like card
   * edges), so several bases laid side by side continue the grid. Groove depth snaps to the seat
   * grid, so a card standing in a groove sits a whole number of grid steps below one standing on
   * the plate and the build stays on the simulator's grid.
   */
  // half: -1 = match the cards' slots (half steps when halfSlots is on), 0 = one groove per cell, 1 = every half step
  const BASE_DEFAULTS = Object.freeze({ cols: 6, rows: 6, floor: 3, depthFrac: 0.5, clearance: 0.3, half: -1 });

  /** Normalised base settings for card design p (sizes in grid cells, floor and clearance in mm). */
  function baseSettings(p, b) {
    b = b || {};
    const d = BASE_DEFAULTS, step = gridFor(p.depthFrac).step;
    const num = (v, def, lo, hi) => (Number.isFinite(+v) && v !== null && v !== '' ? Math.min(hi, Math.max(lo, +v)) : def);
    const want = num(b.depthFrac, d.depthFrac, 0, 1);
    const k = Math.min(Math.floor(1 / step + 1e-9), Math.max(1, Math.round(want / step)));
    const halfMode = b.half !== null && b.half !== '' && [-1, 0, 1].includes(+b.half) ? +b.half : d.half;
    return {
      cols: Math.round(num(b.cols, d.cols, 1, 40)), rows: Math.round(num(b.rows, d.rows, 1, 40)),
      floor: num(b.floor, d.floor, 0.4, 30), clearance: num(b.clearance, d.clearance, 0, 2),
      depthFrac: round9(k * step), depthSteps: k, step,
      halfMode, half: halfMode === -1 ? !!p.halfSlots : halfMode === 1,
    };
  }

  /**
   * Base solid as a closed, outward-facing triangle mesh (mm, z up, origin at a corner of the
   * bottom face). The plate is a height field on the cells between groove walls: islands at full
   * height, grooves at floor height. Every edge is shared by exactly two triangles (no T-junctions).
   */
  function baseGeometry(p, b) {
    const s = baseSettings(p, b), S = p.pitch;
    const W = s.cols * S, L = s.rows * S, gw = p.thickness + s.clearance, depth = s.depthFrac * S, H = s.floor + depth;
    const half = s.half, step = half ? S / 2 : S; // groove-to-groove spacing
    const issues = [];
    if (gw >= step - 0.8) issues.push(['error', `Grooves (${f2(gw)} mm) leave almost nothing between them at ${half ? 'half' : 'a'} ${f2(S)} mm pitch.`]);
    else if (step - gw < 2) issues.push(['warn', `Only ${f2(step - gw)} mm of plastic between neighbouring grooves; it may break off.`]);
    if (s.floor < 1.2) issues.push(['warn', `A ${f2(s.floor)} mm floor under the grooves is thin and may crack.`]);
    if (depth < p.thickness) issues.push(['warn', `Grooves ${f2(depth)} mm deep hold the cards loosely; deeper is steadier.`]);
    // groove centres: mid-cell (where cards stand), plus every whole-pitch line between them with
    // half steps, exactly like the slots along a card edge (2n - 1 of them, first half a pitch in)
    const centres = n => (half ? Array.from({ length: 2 * n - 1 }, (_, k) => (k + 1) * S / 2) : Array.from({ length: n }, (_, k) => (k + 0.5) * S));
    // cell boundaries: the two walls of every groove, plus the plate edges
    const cuts = n => {
      const out = [{ at: 0 }];
      for (const c of centres(n)) out.push({ at: c - gw / 2, groove: true }, { at: c + gw / 2 });
      out.push({ at: n * S });
      return out;
    };
    const cx = cuts(s.cols), cy = cuts(s.rows);
    const X = cx.map(c => c.at), Y = cy.map(c => c.at);
    const gX = cx.slice(0, -1).map(c => !!c.groove), gY = cy.slice(0, -1).map(c => !!c.groove); // interval i is a groove
    const nx = X.length - 1, ny = Y.length - 1;
    const h = (i, j) => (gX[i] || gY[j] ? s.floor : H);
    const tris = [];
    // quad with a given outward normal; vertex order is fixed up so the winding matches it
    const quad = (a, b2, c, d, n) => {
      const u = [b2[0] - a[0], b2[1] - a[1], b2[2] - a[2]], v = [c[0] - a[0], c[1] - a[1], c[2] - a[2]];
      const w = cross(u, v), flip = w[0] * n[0] + w[1] * n[1] + w[2] * n[2] < 0;
      tris.push(flip ? { n, v: [a, c, b2] } : { n, v: [a, b2, c] }, flip ? { n, v: [a, d, c] } : { n, v: [a, c, d] });
    };
    const xWall = (x, y0, y1, z0, z1, sx) => quad([x, y0, z0], [x, y1, z0], [x, y1, z1], [x, y0, z1], [sx, 0, 0]);
    const yWall = (y, x0, x1, z0, z1, sy) => quad([x0, y, z0], [x1, y, z0], [x1, y, z1], [x0, y, z1], [0, sy, 0]);
    for (let j = 0; j < ny; j++) for (let i = 0; i < nx; i++) {
      const z = h(i, j), [x0, x1, y0, y1] = [X[i], X[i + 1], Y[j], Y[j + 1]];
      quad([x0, y0, z], [x1, y0, z], [x1, y1, z], [x0, y1, z], [0, 0, 1]);   // top
      quad([x0, y0, 0], [x1, y0, 0], [x1, y1, 0], [x0, y1, 0], [0, 0, -1]);  // bottom
      // outside walls, split at floor height so they meet the groove walls edge to edge
      const side = (wall, at, a0, a1, sgn) => { wall(at, a0, a1, 0, s.floor, sgn); if (z > s.floor) wall(at, a0, a1, s.floor, z, sgn); };
      if (i === 0) side(xWall, x0, y0, y1, -1);
      if (i === nx - 1) side(xWall, x1, y0, y1, 1);
      if (j === 0) side(yWall, y0, x0, x1, -1);
      if (j === ny - 1) side(yWall, y1, x0, x1, 1);
      // groove walls: facing from the higher cell into the lower one
      if (i < nx - 1 && h(i + 1, j) !== z) xWall(x1, y0, y1, Math.min(z, h(i + 1, j)), Math.max(z, h(i + 1, j)), z > h(i + 1, j) ? 1 : -1);
      if (j < ny - 1 && h(i, j + 1) !== z) yWall(y1, x0, x1, Math.min(z, h(i, j + 1)), Math.max(z, h(i, j + 1)), z > h(i, j + 1) ? 1 : -1);
    }
    const grooves = { x: centres(s.cols), y: centres(s.rows) };
    return { settings: s, half, W, L, H, floor: s.floor, depth, grooveW: gw, grooves, tris, issues };
  }

  /** Binary STL (ArrayBuffer, millimetres) of the base. */
  function baseSTL(p, b) {
    const g = baseGeometry(p, b);
    const buf = new ArrayBuffer(84 + 50 * g.tris.length), dv = new DataView(buf);
    const head = `LegoCards base ${g.settings.cols}x${g.settings.rows} cells${g.half ? ' half-step' : ''}, pitch ${f2(p.pitch)} mm, groove ${f2(g.grooveW)} x ${f2(g.depth)} mm, mm units`;
    for (let i = 0; i < 80; i++) dv.setUint8(i, i < head.length ? head.charCodeAt(i) & 0x7f : 0x20);
    dv.setUint32(80, g.tris.length, true);
    let o = 84;
    for (const t of g.tris) {
      for (const x of t.n) { dv.setFloat32(o, x, true); o += 4; }
      for (const v of t.v) for (const x of v) { dv.setFloat32(o, x, true); o += 4; }
      dv.setUint16(o, 0, true); o += 2;
    }
    return buf;
  }

  return {
    EPS, SEAT_TOL, DEFAULTS, ORIGINAL_SVG, ROT, I3,
    matMul, transpose, apply, det, column, axisOf, normalAxis, orient, allOrientations, round9,
    gridFor, derive, profile, decompose, countPieces, buildGeometry,
    cardBoxes, halfExtents, anchorOf, centerFromAnchor, place, rotateCard, groundLift, pivotLocal,
    pairCollides, cardCollides, analyze, slideDistance, dropPosition, settle, seatPosition,
    buildExample, exportSVG, offsetOrtho, roundCorners, cardOutline,
    INCH, GLOWFORGE, packRect, cutOutline, sheetLayout, placedOutline, placedHole, layoutCuts, chainSegments, layoutSVG, bestPitches,
    BASE_DEFAULTS, baseSettings, baseGeometry, baseSTL, parseArtSVG, artFit, placedArt, parseTransform, ART_DEFAULTS,
    SYMBOL_KINDS, SYMBOL_SOURCES, SYMBOLS, parsePath, polyArea, symbolSettings, symbolHole, assignSymbols, symbolForCard,
  };
});
