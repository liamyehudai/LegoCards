/*
 * cardtests.js — checks that a card design actually builds.
 *
 *   node simulator/cardtests.js      full suite (recommended design, your SVG's
 *                                    proportions, SVG reproduction, thickness sweep)
 *
 * In the browser, CardTests.designTests(CardCore, params) runs the per-design part
 * (the simulator's "Run joint tests" button).
 */
(function (root, factory) {
  if (typeof module === 'object' && module.exports) module.exports = factory();
  else root.CardTests = factory();
})(typeof globalThis !== 'undefined' ? globalThis : this, function () {
  'use strict';

  const f2 = x => (Math.round(x * 100) / 100).toFixed(2);
  const neg = v => v.map(x => (x === 0 ? 0 : -x));

  function shift(card, vec, amount) {
    return { ...card, c: card.c.map((x, i) => Math.round((x + vec[i] * amount) * 1e9) / 1e9) };
  }
  function tally(list) {
    const m = new Map();
    for (const s of list) m.set(s, (m.get(s) || 0) + 1);
    return [...m].map(([k, v]) => `${v}× ${k}`).join(', ');
  }

  /** Per-design tests. Returns [{name, status: 'pass'|'warn'|'fail', detail}]. */
  function designTests(Core, p, opts) {
    opts = opts || {};
    const G = Core.buildGeometry(p), D = G.D, S = p.pitch;
    const step = D.grid.step;
    const onGrid = x => Math.abs(x / step - Math.round(x / step)) < 1e-6;
    const out = [];
    const run = (name, fn) => {
      try { const [status, detail] = fn(); out.push({ name, status, detail }); }
      catch (e) { out.push({ name, status: 'fail', detail: 'threw: ' + (e && e.message) }); }
    };

    run('Card cuts out as one piece', () => (G.pieces === 1
      ? ['pass', `corner web ${f2(D.cornerWeb)} mm`]
      : ['fail', `falls into ${G.pieces} pieces: the slots cut the corners off (corner web ${f2(D.cornerWeb)} mm)`]));

    run('Corner web is at least the sheet thickness', () => (D.cornerWeb >= p.thickness - 1e-9
      ? ['pass', `${f2(D.cornerWeb)} mm web ≥ ${f2(p.thickness)} mm sheet`]
      : [D.cornerWeb > 0 ? 'warn' : 'fail', `${f2(D.cornerWeb)} mm web < ${f2(p.thickness)} mm sheet; a pitch ≥ ${f2(D.minPitch)} mm fixes it`]));

    run('Slots fit the sheet', () => (D.slotW >= p.thickness && D.tab > 0
      ? ['pass', `slot ${f2(D.slotW)} mm for ${f2(p.thickness)} mm sheet, ${f2(D.tab)} mm tabs between slots`]
      : ['fail', `slot ${f2(D.slotW)} mm, tab ${f2(D.tab)} mm`]));

    run('Joints land on a clean grid', () => {
      if (!D.grid.exact) return ['warn', `joint overlap ${(2 * p.depthFrac).toFixed(4)} slots isn't a simple fraction`];
      if (D.grid.q > 2) return ['warn', `needs a 1/${D.grid.q}-slot grid (¼-pitch depth gives ½-slot)`];
      return ['pass', `every seat is on the ${D.grid.q === 2 ? '½' : '1/' + D.grid.q}-slot grid`];
    });

    run('24 distinct 90° orientations', () => {
      const o = Core.allOrientations();
      const ok = o.length === 24 && o.every(R => Core.det(R) === 1);
      return [ok ? 'pass' : 'fail', `${o.length} orientations, all proper rotations: ${ok}`];
    });

    run('Every slot-to-slot pairing seats cleanly', () => {
      if (G.pieces !== 1) return ['fail', 'card is not one piece'];
      const orisA = opts.quick ? [Core.orient('+x', '+z')] : Core.allOrientations();
      const orisB = Core.allOrientations();
      const play = p.clearance / 2;
      let n = 0;
      const bad = [];
      for (const RA of orisA) {
        const A = { R: RA, c: Core.centerFromAnchor(RA, [0, 0, 0], p) };
        for (let ia = 0; ia < G.slots.length; ia++) {
          const sl = G.slots[ia];
          const nA = Core.apply(RA, sl.dir), sA = Core.apply(RA, sl.side), wA = Core.column(RA, 2);
          const lateral = [sA, neg(sA), wA, neg(wA)];
          for (const RB of orisB) for (let ib = 0; ib < G.slots.length; ib++) {
            const B = Core.seatPosition(A, ia, RB, ib, G);
            if (!B) continue;
            n++;
            const an = Core.analyze([A, B], G);
            if (an.collisions.length) { bad.push('collides when seated'); continue; }
            if (an.joints.length !== 1 || !an.joints[0].seated) { bad.push('not detected as seated'); continue; }
            if (D.grid.exact && !Core.anchorOf(B, p).every(onGrid)) bad.push('seat is off the grid');
            if (!Core.pairCollides(A, shift(B, nA, 0.05 / S), G)) bad.push('can be pushed deeper than the slot');
            for (const v of lateral) if (!Core.pairCollides(A, shift(B, v, (play + 0.05) / S), G)) bad.push('slides sideways out of the slot');
            if (play > 0.02) for (const v of lateral) if (Core.pairCollides(A, shift(B, v, (play - 0.01) / S), G)) bad.push('no clearance in the slot');
            const half = Core.analyze([A, shift(B, nA, -D.overlap / 2 / S)], G);
            if (half.collisions.length || half.joints.length !== 1 || half.joints[0].seated) bad.push('half-inserted state misreported');
          }
        }
      }
      if (!n) return ['fail', 'no compatible pairings found'];
      return bad.length
        ? ['fail', `${n} pairings; ${tally(bad)}`]
        : ['pass', `${n} pairings (${orisA.length} orientations of A × 24 of B): no collisions, all seated, ` +
          `blocked ${0.05} mm deeper and ${f2(play + 0.05)} mm sideways`];
    });

    run('Rotations reverse exactly and keep cards on the slot lattice', () => {
      const card0 = Core.place(p, '+x', '+z', [0, 0.5, 0]);
      for (const ax of 'xyz') for (const dir of [1, -1]) {
        let c = card0;
        for (let k = 0; k < 4; k++) c = Core.rotateCard(c, ax, dir, p);
        if (c.R.join() !== card0.R.join() || c.c.join() !== card0.c.join()) return ['fail', `4 turns about ${ax} don't return home`];
      }
      let seed = 12345;
      const rnd = () => ((seed = (seed * 1103515245 + 12345) % 2147483648) / 2147483648);
      let c = card0;
      for (let k = 0; k < 300; k++) {
        c = Core.rotateCard(c, 'xyz'[Math.floor(rnd() * 3)], rnd() < 0.5 ? 1 : -1, p);
        const a = Core.anchorOf(c, p), nAx = Core.normalAxis(c.R);
        for (let i = 0; i < 3; i++) {
          const frac = Math.abs(a[i] - Math.floor(a[i]));
          const want = i === nAx ? 0.5 : 0; // sheet on a slot line, edges on cell lines
          if (Math.abs(frac - want) > 1e-9) return ['fail', `after ${k + 1} random turns anchor = ${a.join(', ')}`];
        }
      }
      return ['pass', '4 quarter-turns = identity on every axis; 300 random turns stay slot-aligned'];
    });

    const cabinJoints = levels => (p.cols > 1 ? 4 : 1) * (levels - 1);
    run('8-level log-cabin tower: all joints seated', () => {
      const cards = Core.buildExample('cabin', p, { levels: 8 });
      const an = Core.analyze(cards, G);
      const ok = !an.collisions.length && an.joints.length === cabinJoints(8) && an.joints.every(j => j.seated) && !an.floating.length;
      return [ok ? 'pass' : 'fail', `${cards.length} cards, ${an.joints.length}/${cabinJoints(8)} joints seated, ` +
        `${an.collisions.length} collisions, ${an.floating.length} floating, height ${f2(Math.max(...an.world.map(w => w.bounds[5])))} mm`];
    });

    run('Dropping cards one at a time builds the same tower', () => {
      const target = Core.buildExample('cabin', p, { levels: 6 });
      const built = [];
      let worst = 0;
      for (const t of target) {
        built.push({ ...t, c: [t.c[0], t.c[1], t.c[2] + 40] });
        const i = built.length - 1;
        built[i].c[2] = Core.dropPosition(i, built, G);
        worst = Math.max(worst, Math.abs(built[i].c[2] - t.c[2]));
      }
      return [worst < 1e-6 ? 'pass' : 'fail', worst < 1e-6
        ? `${target.length} cards dropped from 40 slots up all landed seated`
        : `a card landed ${f2(worst * S)} mm away from its seat`];
    });

    run('Egg-crate grid: every crossing seated', () => {
      const cards = Core.buildExample('crate', p);
      const an = Core.analyze(cards, G);
      const want = p.cols * p.cols;
      const ok = !an.collisions.length && an.joints.length === want && an.joints.every(j => j.seated);
      return [ok ? 'pass' : 'fail', `${an.joints.length}/${want} joints, ${an.collisions.length} collisions`];
    });

    run('Bridge with decks in the side slots', () => {
      const cards = Core.buildExample('bridge', p);
      const an = Core.analyze(cards, G);
      const want = p.rows * 2 * p.rows + 2 * Math.min(p.rows, p.cols);
      const ok = !an.collisions.length && an.joints.length === want && an.joints.every(j => j.seated) && !an.floating.length;
      return [ok ? 'pass' : 'fail', `${cards.length} cards, ${an.joints.length}/${want} joints seated, ${an.collisions.length} collisions, ${an.floating.length} floating`];
    });

    run('3-axis: shelves in every side slot beside the next layer', () => {
      const cards = Core.buildExample('shelves', p, { levels: 6 });
      const an = Core.analyze(cards, G);
      const want = p.cols > 1 ? 4 * 5 + 4 * 6 : null;
      const detail = `${cards.length} cards, ${an.joints.filter(j => j.seated).length}/${an.joints.length} joints seated, ` +
        `${an.collisions.length} collisions, ${an.floating.length} floating`;
      if (an.collisions.length) {
        return [p.edgeInset ? 'fail' : 'warn', `${detail}. Each shelf's edge lands on the next layer's centre plane` +
          (p.edgeInset ? '' : '; trim edges by t/2 to fix')];
      }
      const ok = an.joints.every(j => j.seated) && !an.floating.length && (want === null || an.joints.length === want);
      return [ok ? 'pass' : 'fail', detail];
    });

    run('3-axis: a card stands on a flat card on the grid', () => {
      const flat = Core.place(p, '+x', '+y', [0, 0, 1]);           // flat card, sheet on the z=1 grid plane
      const wall = Core.place(p, '+x', '+z', [0.5, 1, 6]);         // upright card dropped onto it
      const cards = [flat, wall];
      wall.c[2] = Core.dropPosition(1, cards, G);
      const z = Core.anchorOf(wall, p)[2];
      const an = Core.analyze(cards, G);
      const touching = an.contacts.length === 1 && !an.collisions.length;
      if (touching && Math.abs(z - 1) < 1e-9) return ['pass', 'its bottom edge lands exactly on the flat card\u2019s grid plane'];
      return [p.edgeInset || !touching ? 'fail' : 'warn', `it rests at z = ${Core.round9(z)} slots, ${f2((z - 1) * S)} mm off the grid` +
        (p.edgeInset ? '' : '; trim edges by t/2 to fix')];
    });

    run('Dropped crossing cards seat exactly where both slots line up', () => {
      const A = Core.place(p, '+x', '+z', [0, 0.5, 0]);
      const lines = (card, edge, axis) => G.slots.filter(sl => sl.edge === edge)
        .map(sl => Core.round9((card.c[axis] * S + Core.apply(card.R, sl.at)[axis]) / S));
      const aTop = lines(A, 'top', 0);
      const tally = { seated: 0, partial: 0, none: 0, collision: 0 }, bad = [];
      for (let i = 1; i < 2 * p.cols; i++) for (let j = 1; j < 2 * p.cols; j++) {
        const x = i / 2, y0 = 0.5 - j / 2;                          // B's sheet over A; A's sheet inside B
        const B = Core.place(p, '+y', '+z', [x, y0, p.rows + 3]);
        const cards = [A, B];
        B.c[2] = Core.dropPosition(1, cards, G);
        const an = Core.analyze(cards, G);
        const aHas = aTop.some(v => Math.abs(v - x) < 1e-9), bHas = lines(B, 'bottom', 1).some(v => Math.abs(v - 0.5) < 1e-9);
        const want = aHas && bHas ? 'seated' : aHas || bHas ? 'partial' : 'none';
        const got = an.collisions.length ? 'collision' : an.joints.length ? (an.joints[0].seated ? 'seated' : 'partial') : 'none';
        tally[got]++;
        if (got !== want) bad.push(`x=${x} y=${y0}: ${got}, expected ${want}`);
      }
      const n = (2 * p.cols - 1) ** 2;
      return [bad.length ? 'fail' : 'pass', `${n} half-slot drop spots: ${tally.seated} seat fully, ${tally.partial} sink into one slot only (wobbly), ` +
        `${tally.none} rest on the edge` + (bad.length ? `; ${bad.slice(0, 3).join('; ')}` : '')];
    });

    run('Symbol cut-outs keep a sheet thickness of material to every slot', () => {
      const Dd = Core.derive(p);
      const outline = Core.cardOutline(p).map(([x, y]) => [x - Dd.W / 2, y - Dd.H / 2]);
      const segDist = (q, a, b) => {
        const vx = b[0] - a[0], vy = b[1] - a[1], L2 = vx * vx + vy * vy;
        const t = L2 ? Math.max(0, Math.min(1, ((q[0] - a[0]) * vx + (q[1] - a[1]) * vy) / L2)) : 0;
        return Math.hypot(q[0] - a[0] - t * vx, q[1] - a[1] - t * vy);
      };
      const results = [];
      for (const vertical of [0, 1]) for (const size of [Core.symbolSettings(p).size, 1]) for (const kind of Core.SYMBOL_KINDS) {
        const hole = Core.symbolHole({ ...p, symbols: { ...Core.symbolSettings(p), size, vertical } }, kind, Dd);
        if (!hole) return ['warn', 'no room for a symbol on this card'];
        let min = Infinity;
        for (const q of hole.outlines.flat()) for (let i = 0; i < outline.length; i++) min = Math.min(min, segDist(q, outline[i], outline[(i + 1) % outline.length]));
        results.push([kind, min, hole]);
      }
      const worst = results.reduce((a, r) => (r[1] < a[1] ? r : a));
      const need = Math.max(p.thickness, 1);
      return [worst[1] >= need - 1e-6 ? 'pass' : 'fail', `all ${Core.SYMBOL_KINDS.length} fit, landscape or portrait, even at full size; closest is the ${worst[0]} at ${f2(worst[1])} mm from the outline ` +
        `(needs ≥ ${f2(need)}); a ${Core.symbolSettings(p).vertical ? 'portrait' : 'landscape'} club at this size is ${f2(Core.symbolHole(p, 'club', Dd).symH)} mm tall`];
    });

    run('Touching only from the side holds nothing up', () => {
      const A = Core.place(p, '+x', '+z', [0, 0.5, 0]);
      const side = p.cols + (p.thickness / 2 - D.e) / S;           // sheet face against A's end
      const B = Core.place(p, '+y', '+z', [side, 0, 1]);           // hanging beside A, off the ground
      const an = Core.analyze([A, B], G);
      const ok = !an.collisions.length && an.contacts.length === 1 && !an.contacts[0].resting && an.floating.join() === '1';
      return [ok ? 'pass' : 'fail', `card against A's end: ${an.contacts.length} contact, resting ${an.contacts[0] && an.contacts[0].resting}, floating [${an.floating}]`];
    });

    run('Tower re-seats when the slot depth changes', () => {
      const cards = Core.buildExample('cabin', p, { levels: 6 });
      const notes = [];
      for (const f of [0.2, 0.3]) {
        const p2 = { ...p, depthFrac: f }, G2 = Core.buildGeometry(p2);
        if (G2.pieces !== 1) { notes.push(`depth ${f}: skipped (not one piece)`); continue; }
        const s = Core.settle(cards, G2), an = Core.analyze(s, G2);
        const target = Core.buildExample('cabin', p2, { levels: 6 });
        const err = Math.max(...s.map((c, i) => Math.abs(c.c[2] - target[i].c[2])));
        if (an.collisions.length || !an.joints.every(j => j.seated) || err > 1e-6) {
          return ['fail', `depth ${f}: ${an.collisions.length} collisions, max seat error ${f2(err * S)} mm`];
        }
        notes.push(`depth ${f} pitch ✓`);
      }
      return ['pass', notes.join(', ')];
    });

    run('Detector rejects bad placements', () => {
      const A = Core.place(p, '+x', '+z', [0, 0.5, 0]);
      const rise = p.rows - 2 * p.depthFrac;
      const between = Core.place(p, '+y', '+z', [0.75, 0, rise]); // sheet between two slots
      const coplanar = Core.place(p, '+x', '+z', [1, 0.5, 0]);   // same plane, overlapping
      const onTop = Core.place(p, '+x', '+z', [0, 0.5, 6]);      // parallel card dropped on top
      const cards = [A, onTop];
      onTop.c[2] = Core.dropPosition(1, cards, G);
      const restZ = Core.anchorOf(onTop, p)[2];
      const expectZ = p.rows - 2 * D.e / S; // edges touch: trimmed edges leave a t-sized gap on the grid
      const an = Core.analyze(cards, G);
      const ok = Core.pairCollides(A, between, G) && Core.pairCollides(A, coplanar, G) &&
        Math.abs(restZ - expectZ) < 1e-9 && an.contacts.length === 1 && !an.joints.length && !an.floating.length;
      return [ok ? 'pass' : 'fail', `misaligned crossing collides, coplanar overlap collides, a card stacked in the same plane rests on the edge below (${f2(restZ * S)} mm up)`];
    });

    return out;
  }

  // ---------------------------------------------------------------- Node runner
  function runNode() {
    const path = require('path'), fs = require('fs');
    const Core = require(path.join(__dirname, 'cardcore.js'));
    const C = { g: s => `\x1b[32m${s}\x1b[0m`, y: s => `\x1b[33m${s}\x1b[0m`, r: s => `\x1b[31m${s}\x1b[0m`, b: s => `\x1b[1m${s}\x1b[0m` };
    const icon = { pass: C.g('✓'), warn: C.y('!'), fail: C.r('✗') };
    let failures = 0;
    const report = (title, results) => {
      console.log('\n' + C.b(title));
      for (const r of results) {
        if (r.status === 'fail') failures++;
        console.log(`  ${icon[r.status]} ${r.name}\n      ${r.detail}`);
      }
    };
    const t0 = Date.now();

    report('Recommended design: 19.05 mm pitch, 3 mm sheet, 0.1 mm clearance, ¼-pitch slots, edges trimmed t/2',
      designTests(Core, Core.DEFAULTS));

    report('Half-step slots: same design with a slot every half pitch', designTests(Core, { ...Core.DEFAULTS, halfSlots: 1 }));

    const orig = designTests(Core, Core.ORIGINAL_SVG);
    report('Your LegoCardExample.svg proportions: 0.75" pitch, 0.1" slot, ⅓-pitch slots', orig);

    // The SVG reproduction check: same generator, the file's own units.
    const extra = [];
    try {
      const svg = fs.readFileSync(path.join(__dirname, '..', 'LegoCardExample.svg'), 'utf8');
      const pts = svg.match(/points="([^"]+)"/)[1].trim().split(/\s+/).map(s => s.split(',').map(Number));
      const mx = Math.min(...pts.map(q => q[0])), my = Math.min(...pts.map(q => q[1]));
      const key = (x, y) => `${x.toFixed(3)},${y.toFixed(3)}`;
      const theirs = new Set(pts.map(([x, y]) => key(x - mx, y - my)));
      const prof = Core.profile({ pitch: 54, thickness: 7.2, clearance: 0, depthFrac: 1 / 3, cols: 3, rows: 2, edgeInset: 0 });
      const mine = new Set(prof.pts.map(([u, v]) => key(u, prof.H - v)));
      const same = theirs.size === mine.size && [...theirs].every(k => mine.has(k));
      extra.push({ name: 'Generator reproduces LegoCardExample.svg exactly', status: same ? 'pass' : 'fail',
        detail: `${pts.length} vertices in the file, ${prof.pts.length} generated, identical set: ${same}` });
    } catch (e) {
      extra.push({ name: 'Generator reproduces LegoCardExample.svg exactly', status: 'warn', detail: 'could not read the SVG: ' + e.message });
    }

    // What breaks: slots half a pitch deep cut the corners off.
    {
      const G = Core.buildGeometry({ ...Core.DEFAULTS, depthFrac: 0.5 });
      extra.push({ name: 'Half-pitch slots are rejected (corners fall off)', status: G.pieces > 1 ? 'pass' : 'fail',
        detail: `depth ½ pitch → ${G.pieces} pieces, corner web ${f2(G.D.cornerWeb)} mm` });
    }

    // Gravity must only push an overlapping card as far as it has to.
    {
      const p = { ...Core.DEFAULTS, edgeInset: 0 }, G = Core.buildGeometry(p);
      const wall = Core.place(p, '+x', '+z', [0, 0.5, 0], 'red');
      const shelf = Core.place(p, '+y', '-x', [0.5 - p.rows, 0, p.rows - 0.5], 'clear');  // in the wall's upper-left side slot
      const above = Core.place(p, '+y', '+z', [0.5, 0, p.rows - 0.5], 'blue');           // next layer, seated on the wall
      const before = Core.analyze([wall, shelf, above], G);
      const s = Core.settle([wall, shelf, above], G);
      const lift = (s[2].c[2] - above.c[2]) * p.pitch, shelfMove = (s[1].c[2] - shelf.c[2]) * p.pitch;
      const ok = before.collisions.length === 1 && Math.abs(lift - p.thickness / 2) < 1e-6 && Math.abs(shelfMove) < 1e-6 &&
        !Core.analyze(s, G).collisions.length;
      // A shelf can only enter its slot sideways, so if its wall gets raised, gravity must nudge it up
      // with the wall (keeping it in the slot), not throw it out and drop it on top.
      const q = Core.DEFAULTS, Gq = Core.buildGeometry(q), t = q.thickness;
      const plate = Core.place(q, '+x', '+y', [0, 0, (Gq.D.ground + t / 2) / q.pitch], 'clear');  // lying on the ground
      const wallUp = Core.place(q, '+x', '+z', [0, 1, plate.c[2] + (t / 2 - Gq.D.e) / q.pitch], 'red'); // standing on the plate
      const shelf2 = Core.place(q, '+y', '-x', [0.5 - q.rows, 0.5, q.rows - 0.5], 'clear');   // placed as if the wall were on the ground
      const s2 = Core.settle([plate, wallUp, shelf2], Gq), a2 = Core.analyze(s2, Gq);
      const rose = (s2[2].c[2] - shelf2.c[2]) * q.pitch, want = t - q.clearance / 2;
      const ok2 = Math.abs(rose - want) < 1e-6 && !a2.collisions.length && a2.joints.length === 1 && a2.joints[0].seated;
      extra.push({ name: 'Gravity lifts an overlapping card only as far as it must', status: ok && ok2 ? 'pass' : 'fail',
        detail: `card above an untrimmed shelf rises ${lift.toFixed(3)} mm (half the ${p.thickness} mm sheet); ` +
          `a shelf whose wall stands ${t} mm higher rises ${rose.toFixed(3)} mm and stays in its slot (${a2.joints.length} seated joint)` });
    }

    // Half-step slots: the dense crate only fits with them, and nothing that worked before breaks.
    {
      const on = { ...Core.DEFAULTS, halfSlots: 1 }, Gon = Core.buildGeometry(on), Goff = Core.buildGeometry(Core.DEFAULTS);
      const dense = Core.buildExample('dense', on), aOn = Core.analyze(dense, Gon), aOff = Core.analyze(dense, Goff);
      const want = (2 * on.cols - 1) ** 2;
      const regress = ['cabin', 'tall', 'crate', 'bridge', 'shelves'].filter(ex => {
        const cards = Core.buildExample(ex, Core.DEFAULTS), a0 = Core.analyze(cards, Goff), a1 = Core.analyze(cards, Gon);
        return a1.collisions.length || a1.joints.filter(j => j.seated).length !== a0.joints.filter(j => j.seated).length || a1.floating.length;
      });
      const ok = !aOn.collisions.length && aOn.joints.length === want && aOn.joints.every(j => j.seated) && aOff.collisions.length > 0 && !regress.length;
      extra.push({ name: 'Half-step slots: dense crate fits, every example still builds', status: ok ? 'pass' : 'fail',
        detail: `dense crate ${dense.length} cards: ${aOn.joints.length}/${want} seated with half-step slots, ${aOff.collisions.length} collisions without; ` +
          (regress.length ? `regressions in ${regress.join(', ')}` : 'cabin, tall, crate, bridge, shelves unchanged') });
      const svg = Core.exportSVG({ ...on, roundCorners: 0 }, {});
      const npts = svg.match(/points="([^"]+)"/)[1].trim().split(/\s+/).length;
      extra.push({ name: 'Half-step cut file has 16 slots', status: npts === 4 + 16 * 4 ? 'pass' : 'fail', detail: `${npts} outline points (4 corners + 16 slots × 4)` });
    }

    // Laser sheet layouts: Glowforge print area, 12 x 12 in sheet, 1/8 in acrylic, several card sizes.
    {
      const inside = (pts, x, y) => { // even-odd test, orthogonal polygon
        let c = false;
        for (let i = 0, j = pts.length - 1; i < pts.length; j = i++) {
          const [xi, yi] = pts[i], [xj, yj] = pts[j];
          if ((yi > y) !== (yj > y) && x < ((xj - xi) * (y - yi)) / (yj - yi) + xi) c = !c;
        }
        return c;
      };
      const problems = [];
      let checked = 0;
      for (const halfSlots of [0, 1]) for (const pitch of [19.25, 20.95, 23, 25.4]) for (const fmt of [[3, 2], [2, 2], [4, 2]]) for (const shared of [false, true]) {
        const p = { ...Core.DEFAULTS, thickness: 3.175, pitch, cols: fmt[0], rows: fmt[1], halfSlots };
        const L = Core.sheetLayout(p, { shared }), cuts = Core.layoutCuts(L), tag = `${fmt.join('x')} @${pitch} ${shared ? 'shared' : 'separate'}${halfSlots ? ' half' : ''}`;
        checked++;
        // 12 in sheet less 1/8 in margins one way; 11 in print area less 0.05 in margins the other
        if (Math.abs(L.W - 11.75 * 25.4) > 1e-6 || Math.abs(L.H - 10.9 * 25.4) > 1e-6) problems.push(`${tag}: usable area ${(L.W / 25.4).toFixed(3)} x ${(L.H / 25.4).toFixed(3)} in, expected 11.750 x 10.900`);
        const boxes = cuts.polys.map(pts => [Math.min(...pts.map(q => q[0])), Math.min(...pts.map(q => q[1])), Math.max(...pts.map(q => q[0])), Math.max(...pts.map(q => q[1]))]);
        boxes.forEach((b, i) => {
          if (b[0] < -1e-6 || b[1] < -1e-6 || b[2] > L.W + 1e-6 || b[3] > L.H + 1e-6) problems.push(`${tag}: card ${i} outside the usable area`);
          for (let j = 0; j < i; j++) {
            const c = boxes[j], gx = Math.max(c[0] - b[2], b[0] - c[2]), gy = Math.max(c[1] - b[3], b[1] - c[3]);
            if (Math.max(gx, gy) < L.gap - 1e-6) problems.push(`${tag}: cards ${j} and ${i} ${Math.max(gx, gy) < -1e-6 ? 'overlap' : 'closer than the gap'}`);
          }
        });
        if (cuts.segments) {
          // every edge of every card is cut ...
          const covered = (dir, at, a, b) => cuts.segments.some(sg => sg.dir === dir && Math.abs(sg.at - at) < 1e-4 && sg.a <= a + 1e-4 && sg.b >= b - 1e-4);
          const K = q => `${q[0].toFixed(4)},${q[1].toFixed(4)}`;
          const curveEdges = new Set(cuts.curves.flatMap(c => c.slice(1).map((q, k) => K(c[k]) + '>' + K(q))));
          cuts.polys.forEach((pts, i) => pts.forEach((q, k) => {
            const r = pts[(k + 1) % pts.length];
            const ok = Math.abs(q[1] - r[1]) < 1e-6 ? covered('h', q[1], Math.min(q[0], r[0]), Math.max(q[0], r[0]))
              : Math.abs(q[0] - r[0]) < 1e-6 ? covered('v', q[0], Math.min(q[1], r[1]), Math.max(q[1], r[1]))
              : curveEdges.has(K(q) + '>' + K(r)); // rounded corner: cut as its own curve
            if (!ok) problems.push(`${tag}: card ${i} edge not cut`);
          }));
          // ... and no cut runs through a card (material on both sides of the line)
          for (const sg of cuts.segments) for (let t = sg.a + 0.25; t < sg.b; t += 0.5) {
            const [x, y] = sg.dir === 'h' ? [t, sg.at] : [sg.at, t];
            const [dx, dy] = sg.dir === 'h' ? [0, 0.01] : [0.01, 0];
            cuts.polys.forEach((pts, i) => {
              const bx = boxes[i];
              if (x < bx[0] || x > bx[2] || y < bx[1] || y > bx[3]) return;
              if (inside(pts, x + dx, y + dy) && inside(pts, x - dx, y - dy)) problems.push(`${tag}: a cut crosses card ${i}`);
            });
          }
        }
        if (cuts.paths) { // chained paths cut exactly the merged lines, once each
          let len = 0;
          for (const pts of cuts.paths) for (let k = 1; k < pts.length; k++) {
            const [q, r] = [pts[k - 1], pts[k]], dir = Math.abs(q[1] - r[1]) < 1e-6 ? 'h' : 'v';
            if (dir === 'v' && Math.abs(q[0] - r[0]) > 1e-6) problems.push(`${tag}: diagonal path step`);
            const [at, a0, b0] = dir === 'h' ? [q[1], Math.min(q[0], r[0]), Math.max(q[0], r[0])] : [q[0], Math.min(q[1], r[1]), Math.max(q[1], r[1])];
            if (!cuts.segments.some(sg => sg.dir === dir && Math.abs(sg.at - at) < 1e-4 && sg.a <= a0 + 1e-4 && sg.b >= b0 - 1e-4)) problems.push(`${tag}: path step off the cut lines`);
            len += b0 - a0;
          }
          for (const c of cuts.curves) for (let k = 1; k < c.length; k++) len += Math.hypot(c[k][0] - c[k - 1][0], c[k][1] - c[k - 1][1]);
          if (Math.abs(len - cuts.length) > 1e-3) problems.push(`${tag}: chained length ${len.toFixed(2)} != cut length ${cuts.length.toFixed(2)} (something cut twice or missed)`);
          if (cuts.paths.length > cuts.segments.length / 3) problems.push(`${tag}: ${cuts.paths.length} paths for ${cuts.segments.length} segments, chaining isn't joining much`);
        }
        const svg = Core.layoutSVG(p, L);
        const outlinesSvg = svg.slice(svg.indexOf('<g id="card-outlines"'));
        const n = shared ? (cuts.paths && (outlinesSvg.match(/<path d="M/g) || []).length === cuts.paths.length + cuts.curves.length ? L.count : -1) : (outlinesSvg.match(/<polygon/g) || []).length;
        if (n !== L.count || !svg.includes(`width="${+L.W.toFixed(4)}mm"`)) problems.push(`${tag}: SVG doesn't match the layout`);
      }
      extra.push({ name: 'Laser sheet layouts: every card inside the area, no overlaps, every edge cut once', status: problems.length ? 'fail' : 'pass',
        detail: problems.length ? `${problems.length} problems: ${[...new Set(problems)].slice(0, 4).join('; ')}` : `${checked} layouts (4 pitches × 3 card sizes × separate/shared × slot styles) on a Glowforge with a 12 × 12 in sheet` });
      const fr = Core.bestPitches({ ...Core.DEFAULTS, thickness: 3.175 }, { shared: true }, { min: 19.25, max: 32 });
      const mono = fr.every((e, i) => !i || (e.count < fr[i - 1].count));
      extra.push({ name: 'Card-size finder: bigger cards never fit more per sheet', status: mono && fr.length > 3 ? 'pass' : 'fail',
        detail: fr.map(e => `${e.count} @ ${e.pitch} mm`).join(', ') });
    }

    // Playing-card symbols: shapes, assignment, and holes in the cut files.
    {
      const problems = [];
      const cross = (a, b, c, d) => { // proper segment intersection
        const o = (p, q, r) => Math.sign((q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0]));
        return o(a, b, c) * o(a, b, d) < 0 && o(c, d, a) * o(c, d, b) < 0;
      };
      for (const kind of Core.SYMBOL_KINDS) {
        const { outlines, bbox, area } = Core.SYMBOLS[kind];
        if (!(bbox[0] > 5 && bbox[1] > 2 && bbox[2] < 19 && bbox[3] < 22)) problems.push(`${kind}: outside the icon card`);
        if (!(area > 10)) problems.push(`${kind}: area ${area}`);
        outlines.forEach((pts, a) => outlines.slice(a).forEach((qts, b) => { // no outline crosses itself or another piece
          const same = b === 0;
          for (let i = 0; i < pts.length; i++) for (let j = same ? i + 2 : 0; j < qts.length; j++) {
            if (same && i === 0 && j === pts.length - 1) continue;
            if (cross(pts[i], pts[(i + 1) % pts.length], qts[j], qts[(j + 1) % qts.length])) { problems.push(`${kind}: outline ${a} crosses ${same ? 'itself' : 'outline ' + (a + b)}`); return; }
          }
        }));
      }
      const P = (sym) => ({ ...Core.DEFAULTS, symbols: { ...Core.DEFAULTS.symbols, ...sym } });
      const count = arr => arr.reduce((m, k) => (m[k] = (m[k] || 0) + 1, m), {});
      const one = Core.assignSymbols(30, P({ kinds: ['heart'] }));
      if (!one.every(k => k === 'heart')) problems.push('one kind selected but other kinds used');
      const two = Core.assignSymbols(40, P({ kinds: ['heart', 'diamond'] }));
      if (!two.every(k => k === 'heart' || k === 'diamond') || Object.keys(count(two)).length !== 2) problems.push('two kinds selected: wrong kinds used');
      const even = count(Core.assignSymbols(35, P({ kinds: ['club', 'heart', 'pig'], mode: 'even' })));
      if (Math.max(...Object.values(even)) - Math.min(...Object.values(even)) > 1) problems.push(`even mix unbalanced: ${JSON.stringify(even)}`);
      const r1 = Core.assignSymbols(40, P({ seed: 3 })).join(), r2 = Core.assignSymbols(40, P({ seed: 3 })).join(), r3 = Core.assignSymbols(40, P({ seed: 4 })).join();
      if (r1 !== r2 || r1 === r3) problems.push('random assignment not repeatable per seed');
      if (Object.keys(count(Core.assignSymbols(120, P({})))).length !== Core.SYMBOL_KINDS.length) problems.push('random over every kind missed some');
      if (Core.assignSymbols(5, P({ on: 0 })).some(Boolean)) problems.push('symbols off but holes assigned');
      // portrait symbols: the symbol's top points along the card's long (u) edge, its stem toward -u
      for (const vertical of [0, 1]) {
        const h = Core.symbolHole(P({ vertical }), 'spade'), src = Core.SYMBOLS.spade.outlines[0], hp = h.outlines[0];
        const stem = src.reduce((m, q, i) => (q[1] > src[m][1] ? i : m), 0); // lowest point of the icon (end of the stem)
        const us = hp.map(q => q[0]), vs = hp.map(q => q[1]);
        const ok = vertical ? Math.abs(hp[stem][0] - Math.min(...us)) < 1e-6 && h.w > h.h
          : Math.abs(hp[stem][1] - Math.min(...vs)) < 1e-6;
        if (!ok) problems.push(`${vertical ? 'portrait' : 'landscape'} spade points the wrong way`);
        // card coords are y-up and the icon is y-down, so an unmirrored outline has the opposite numeric winding
        if (Math.sign(Core.polyArea(hp)) !== -Math.sign(Core.polyArea(src))) problems.push(`${vertical ? 'portrait' : 'landscape'} spade is mirrored`);
      }
      // holes in sheet files: one per card, inside its own card
      const inside = (pts, x, y) => { let c = false; for (let i = 0, j = pts.length - 1; i < pts.length; j = i++) { const [xi, yi] = pts[i], [xj, yj] = pts[j]; if ((yi > y) !== (yj > y) && x < ((xj - xi) * (y - yi)) / (yj - yi) + xi) c = !c; } return c; };
      for (const shared of [false, true]) {
        const p = { ...Core.DEFAULTS, thickness: 3.175, pitch: 24.05 };
        const L = Core.sheetLayout(p, { shared }), cuts = Core.layoutCuts(L, p), svg = Core.layoutSVG(p, L);
        const blue = svg.slice(svg.indexOf('<g id="symbol-cutouts"'), svg.indexOf('<g id="card-outlines"'));
        if ((blue.match(/<path d="M/g) || []).length !== L.count) problems.push(`${shared ? 'shared' : 'separate'} sheet: ${(blue.match(/<path/g) || []).length} symbol holes for ${L.count} cards`);
        cuts.holes.forEach((h, i) => { if (!h.flat().every(([x, y]) => inside(cuts.polys[i], x, y))) problems.push(`hole ${i} not inside its card`); });
        // a turn keeps an outline's winding, a mirror flips it: no $ or pig may be cut back to front
        L.placements.forEach((pl, i) => {
          const src = Core.SYMBOLS[pl.symbol].outlines;
          if (cuts.holes[i].length !== src.length || cuts.holes[i].some((h, k) => Math.sign(Core.polyArea(h)) !== Math.sign(Core.polyArea(src[k])))) problems.push(`${pl.symbol} on ${pl.rot ? 'sideways' : 'upright'} card ${i} is mirrored`);
        });
        if (!L.placements.some(pl => pl.rot) || !L.placements.some(pl => !pl.rot)) problems.push('test sheet should mix upright and sideways cards');
        const off = Core.layoutSVG({ ...p, symbols: { ...p.symbols, on: 0 } }, L);
        if (off.includes('symbol-cutouts') && Core.layoutCuts(Core.sheetLayout({ ...p, symbols: { ...p.symbols, on: 0 } }, { shared }), { ...p, symbols: { on: 0 } }).holes.length) problems.push('symbols off but holes in file');
      }
      extra.push({ name: 'Playing-card symbols: clean outlines, chosen kinds only, one hole inside every card', status: problems.length ? 'fail' : 'pass',
        detail: problems.length ? problems.slice(0, 4).join('; ') : `${Core.SYMBOL_KINDS.length} symbols (${Core.SYMBOL_KINDS.map(k => Core.SYMBOLS[k].outlines.map(o => o.length).join('+')).join('/')} points), single kind / chosen pair / even mix (${Object.values(even).join('-')}) / seeded random all behave; portrait and landscape symbols point the right way; holes land inside their own cards, upright and sideways, never mirrored` });
    }

    // Cut-file export, with kerf compensation.
    {
      const p = { ...Core.DEFAULTS, roundCorners: 0 }, kerf = 0.2, D = Core.derive(p);
      const svg = Core.exportSVG(p, { kerf, margin: 0 });
      const pts = svg.match(/points="([^"]+)"/)[1].trim().split(/\s+/).map(s => s.split(',').map(Number));
      const w = Math.max(...pts.map(q => q[0])) - Math.min(...pts.map(q => q[0]));
      const h = Math.max(...pts.map(q => q[1])) - Math.min(...pts.map(q => q[1]));
      const slot = pts[4][0] - pts[1][0];
      const ok = Math.abs(w - (D.Wcut + kerf)) < 1e-3 && Math.abs(h - (D.Hcut + kerf)) < 1e-3 && Math.abs(slot - (D.slotW - kerf)) < 1e-3 && pts.length === 44;
      extra.push({ name: 'SVG cut file has the right size and kerf compensation', status: ok ? 'pass' : 'fail',
        detail: `outline ${f2(w)} × ${f2(h)} mm (card ${f2(D.Wcut)} × ${f2(D.Hcut)} + ${kerf} kerf), drawn slot ${f2(slot)} mm (cut slot ${f2(D.slotW)})` });
    }

    // Rounded corners: on by default, true arcs, same card size, stopping short of the first slot.
    {
      const problems = [];
      if (!Core.DEFAULTS.roundCorners || Core.ORIGINAL_SVG.roundCorners) problems.push('rounded corners should be on by default and off for your SVG\'s proportions');
      for (const halfSlots of [0, 1]) for (const kerf of [0, 0.2]) for (const radius of [1, 3, 50]) {
        const p = { ...Core.DEFAULTS, halfSlots, cornerRadius: radius }, D = Core.derive(p), tag = `r ${radius}${kerf ? ' kerf' : ''}${halfSlots ? ' half' : ''}`;
        const sq = kerf ? Core.offsetOrtho(Core.profile(p).pts, kerf / 2) : Core.profile(p).pts, pts = Core.cardOutline(p, kerf);
        const r = D.radius + kerf / 2;
        if (radius <= D.rMax && Math.abs(D.radius - radius) > 1e-9) problems.push(`${tag}: radius ${D.radius} instead of ${radius}`);
        if (D.radius > D.rMax + 1e-9) problems.push(`${tag}: radius over the limit`);
        const xs = pts.map(q => q[0]), ys = pts.map(q => q[1]), x0 = Math.min(...xs), x1 = Math.max(...xs), y0 = Math.min(...ys), y1 = Math.max(...ys);
        const sx = sq.map(q => q[0]), sy = sq.map(q => q[1]);
        if (Math.abs(x0 - Math.min(...sx)) > 1e-9 || Math.abs(x1 - Math.max(...sx)) > 1e-9 || Math.abs(y0 - Math.min(...sy)) > 1e-9 || Math.abs(y1 - Math.max(...sy)) > 1e-9) problems.push(`${tag}: card size changed`);
        for (const [cx, cy] of [[x0 + r, y0 + r], [x1 - r, y0 + r], [x1 - r, y1 - r], [x0 + r, y1 - r]]) {
          // every outline point in the corner's quadrant beyond the arc centre must lie on the arc
          const sx0 = Math.sign(cx - (x0 + x1) / 2), sy0 = Math.sign(cy - (y0 + y1) / 2);
          const near = pts.filter(([x, y]) => (x - cx) * sx0 >= -1e-9 && (y - cy) * sy0 >= -1e-9);
          if (near.length < 6 || near.some(([x, y]) => Math.abs(Math.hypot(x - cx, y - cy) - r) > 1e-6)) problems.push(`${tag}: corner at ${cx.toFixed(1)},${cy.toFixed(1)} is not a radius-${r.toFixed(2)} arc`);
        }
        // the straight run left between the arc and the first slot
        if (D.edgeMargin + kerf - r < 0.2 * D.edgeMargin - 1e-9) problems.push(`${tag}: arc runs into the first slot`);
        const left = Core.cardOutline({ ...p, roundCorners: 0 }, kerf);
        if (left.length !== sq.length) problems.push(`${tag}: switching rounding off should give the square outline`);
      }
      const D = Core.derive(Core.DEFAULTS);
      extra.push({ name: 'Rounded corners: true arcs, same card size, clear of the slots', status: problems.length ? 'fail' : 'pass',
        detail: problems.length ? problems.slice(0, 4).join('; ') : `default ${f2(D.radius)} mm radius (limit ${f2(D.rMax)} mm before the first slot at ${f2(D.edgeMargin)} mm); kerf grows the arc by kerf/2; square again when switched off` });
    }
    // 3D-printed base: a closed solid with grooves on the card planes, and a valid binary STL.
    {
      const problems = [];
      const K = v => v.map(x => x.toFixed(5)).join(',');
      const cases = [[Core.DEFAULTS, {}], [Core.DEFAULTS, { cols: 3, rows: 1, floor: 1.5, depthFrac: 0.25, clearance: 0 }],
        [{ ...Core.DEFAULTS, pitch: 24.05, thickness: 3.175 }, { cols: 7, rows: 4, floor: 4 }], [Core.ORIGINAL_SVG, { depthFrac: 0.4 }],
        [{ ...Core.DEFAULTS, halfSlots: 1 }, { cols: 3, rows: 2 }], [Core.DEFAULTS, { cols: 2, rows: 5, half: 1, floor: 2 }]];
      let tris = 0;
      for (const [p, b] of cases) {
        const g = Core.baseGeometry(p, b), st = g.settings, S = p.pitch, tag = `${st.cols}x${st.rows}${g.half ? ' half' : ''} @${p.pitch}`;
        tris += g.tris.length;
        if (Math.abs(g.W - st.cols * S) > 1e-9 || Math.abs(g.L - st.rows * S) > 1e-9 || Math.abs(g.H - st.floor - g.depth) > 1e-9) problems.push(`${tag}: wrong size`);
        if (Math.abs(g.grooveW - p.thickness - st.clearance) > 1e-9) problems.push(`${tag}: groove width`);
        // depth on the seat grid, at least one step, at most one pitch
        const steps = st.depthFrac / Core.gridFor(p.depthFrac).step;
        if (Math.abs(steps - Math.round(steps)) > 1e-6 || st.depthFrac <= 0 || st.depthFrac > 1 + 1e-9) problems.push(`${tag}: groove depth ${st.depthFrac} pitch is off the seat grid`);
        // closed and consistently oriented: every directed edge once, its reverse once
        const E = new Map();
        for (const t of g.tris) for (let k = 0; k < 3; k++) { const e = K(t.v[k]) + '|' + K(t.v[(k + 1) % 3]); E.set(e, (E.get(e) || 0) + 1); }
        let open = 0;
        for (const [e, c] of E) { const [a, b2] = e.split('|'); if (c !== 1 || E.get(b2 + '|' + a) !== 1) open++; }
        if (open) problems.push(`${tag}: ${open} unmatched edges (not watertight)`);
        // outward normals and the right volume: plate + islands between the grooves
        let vol = 0, flipped = 0;
        for (const t of g.tris) {
          const [a, b2, c] = t.v, u = [b2[0] - a[0], b2[1] - a[1], b2[2] - a[2]], v = [c[0] - a[0], c[1] - a[1], c[2] - a[2]];
          const nn = [u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]];
          if (nn[0] * t.n[0] + nn[1] * t.n[1] + nn[2] * t.n[2] <= 0) flipped++;
          vol += (a[0] * (b2[1] * c[2] - b2[2] * c[1]) - a[1] * (b2[0] * c[2] - b2[2] * c[0]) + a[2] * (b2[0] * c[1] - b2[1] * c[0])) / 6;
        }
        const want = g.W * g.L * st.floor + (g.W - g.grooves.x.length * g.grooveW) * (g.L - g.grooves.y.length * g.grooveW) * g.depth;
        if (flipped) problems.push(`${tag}: ${flipped} triangles face the wrong way`);
        if (Math.abs(vol - want) > 1e-6 * want) problems.push(`${tag}: volume ${vol.toFixed(1)} instead of ${want.toFixed(1)}`);
        // grooves centred on the card planes (half-pitch lines): the top there is at floor height, between them at full height
        const topAt = (x, y) => Math.max(...g.tris.filter(t => t.n[2] === 1 && t.v.some(q => q[0] <= x) && t.v.some(q => q[0] >= x) && t.v.some(q => q[1] <= y) && t.v.some(q => q[1] >= y)).map(t => t.v[0][2]));
        // the grooves match the slots along a card edge of the same length: n per n cells, or 2n - 1 with half steps
        const slotsAlong = n => Core.profile({ ...p, halfSlots: g.half ? 1 : 0, cols: n, rows: 1 }).slots.filter(sl => sl.edge === 'bottom').map(sl => sl.at[0]);
        const same = (a, b2) => a.length === b2.length && a.every((x, i) => Math.abs(x - b2[i]) < 1e-9);
        if (!same(g.grooves.x, slotsAlong(st.cols)) || !same(g.grooves.y, slotsAlong(st.rows))) problems.push(`${tag}: grooves don't line up with the card slots`);
        if (g.half !== (b.half === undefined ? !!p.halfSlots : b.half === 1)) problems.push(`${tag}: groove spacing doesn't follow the setting`);
        for (const x of g.grooves.x) {
          if (Math.abs(topAt(x, S * 0.25) - st.floor) > 1e-9 || Math.abs(topAt(x + g.grooveW / 2 + 0.05, S * 0.25) - g.H) > 1e-9) { problems.push(`${tag}: groove at ${f2(x)} mm not on its card plane`); break; }
        }
        // binary STL: header, count, 50 bytes per triangle, finite numbers
        const buf = Core.baseSTL(p, b), dv = new DataView(buf);
        if (buf.byteLength !== 84 + 50 * g.tris.length || dv.getUint32(80, true) !== g.tris.length) problems.push(`${tag}: STL size`);
        else for (let o = 84; o < buf.byteLength; o += 50) for (let k = 0; k < 12; k++) if (!Number.isFinite(dv.getFloat32(o + 4 * k, true))) { problems.push(`${tag}: STL has a bad number`); o = buf.byteLength; break; }
      }
      const s0 = Core.baseSettings(Core.DEFAULTS, { depthFrac: 0.3, cols: 0, rows: 99, floor: -1 });
      if (s0.depthFrac !== 0.5 || s0.cols !== 1 || s0.rows !== 40 || s0.floor !== 0.4 || s0.half) problems.push(`settings not clamped/snapped: ${JSON.stringify(s0)}`);
      const g0 = Core.baseGeometry(Core.DEFAULTS, {});
      extra.push({ name: '3D-printed base: watertight, grooves on the card planes, valid STL', status: problems.length ? 'fail' : 'pass',
        detail: problems.length ? problems.slice(0, 4).join('; ') : `${cases.length} bases (${tris} triangles) closed and outward-facing with exact volumes; default ${f2(g0.W)} × ${f2(g0.L)} × ${f2(g0.H)} mm, grooves ${f2(g0.grooveW)} wide × ${f2(g0.depth)} deep on a ${f2(g0.floor)} mm floor` });
    }
    // Card backs: art from card-back-glowforge.svg scored (black) and cut (blue) on some cards.
    {
      const problems = [];
      const artPath = path.join(__dirname, '..', 'card-back-glowforge.svg');
      const art = Core.parseArtSVG(fs.readFileSync(artPath, 'utf8'), 'card-back-glowforge.svg');
      const bbox = pts => [Math.min(...pts.map(q => q[0])), Math.min(...pts.map(q => q[1])), Math.max(...pts.map(q => q[0])), Math.max(...pts.map(q => q[1]))];
      if (art.centreCount !== 5) problems.push(`centre emblem is ${art.centreCount} shapes, expected the eye's 5`);
      if (!art.score.length || art.cut.length !== 4 || art.ignored.red !== 1) problems.push(`parsed ${art.score.length} score / ${art.cut.length} cut lines, ${art.ignored.red} red ignored`);
      const m = Core.parseTransform('rotate(90) translate(1 0)'), q = [m[0] * 0 + m[4], m[1] * 0 + m[5]];
      if (Math.abs(q[0]) > 1e-9 || Math.abs(q[1] - 1) > 1e-9) problems.push('rotate/translate transform order');
      const area = pts => pts.reduce((a, q, i) => { const r = pts[(i + 1) % pts.length]; return a + q[0] * r[1] - r[0] * q[1]; }, 0) / 2;
      let sizes = [];
      for (const p of [Core.DEFAULTS, { ...Core.DEFAULTS, halfSlots: 1 }, { ...Core.DEFAULTS, cols: 3, rows: 4 }, { ...Core.DEFAULTS, pitch: 25.4, thickness: 3.175 },
        { ...Core.DEFAULTS, pitch: 32.15, thickness: 3.15, clearance: 0, halfSlots: 1, cornerRadius: 5 }]) {
        const D = Core.derive(p), fit = Core.artFit(p, art, D), tag = `${p.cols}x${p.rows} @${p.pitch}${p.halfSlots ? ' half' : ''}`;
        if (!fit) { problems.push(`${tag}: no fit`); continue; }
        sizes.push(`${tag}: ${f2(fit.w)}×${f2(fit.h)} (border ${f2(fit.border)}, middle ×${fit.stretch.toFixed(2)})`);
        // inside the slot bottoms: scored lines 1 mm in, cut-outs a sheet thickness in
        const hx = D.W / 2 - D.d, hy = D.H / 2 - D.d, web = Math.max(p.thickness, 1);
        const worst = (kind, inset) => art.items.filter(it => it.kind === kind).flatMap(fit.place).reduce((a, [u, v]) => Math.min(a, hx - inset - Math.abs(u), hy - inset - Math.abs(v)), Infinity);
        const sGap = worst('score', 1), cGap = worst('cut', web);
        if (sGap < -1e-9) problems.push(`${tag}: scored lines reach the slots`);
        if (cGap < -1e-9) problems.push(`${tag}: cut-outs closer than ${web} mm to the slots`);
        // filled: the art spans the face with the same border on all four sides; the border is the outermost line's gap
        const pts = art.items.flatMap(fit.place), us = pts.map(q => q[0]), vs = pts.map(q => q[1]);
        const gaps = [hx + Math.min(...us), hx - Math.max(...us), hy + Math.min(...vs), hy - Math.max(...vs)];
        if (Math.max(...gaps) - Math.min(...gaps) > 1e-6 || Math.abs(gaps[0] - fit.border) > 1e-6) problems.push(`${tag}: borders not even (${gaps.map(f2).join(', ')} mm)`);
        // cut-outs (pigs) and the centre emblem keep their shape: same size as the plain scale (emblem x centre)
        for (const it of art.items.filter(it => it.kind === 'cut' || it.centre)) {
          const b0 = it.box, b1 = bbox(fit.place(it)), want = fit.k * (it.centre ? fit.centre : 1);
          const ws = [(b1[2] - b1[0]) / (fit.rot ? b0[3] - b0[1] : b0[2] - b0[0]), (b1[3] - b1[1]) / (fit.rot ? b0[2] - b0[0] : b0[3] - b0[1])];
          if (ws.some(x => Math.abs(x - want) > 1e-6 * want)) { problems.push(`${tag}: ${it.centre ? 'centre emblem' : 'cut-out'} stretched`); break; }
        }
        // turned or not, never mirrored (y down in the art, v up on the card: signed areas flip)
        const a0 = area(art.cut[0]), a1 = area(fit.place(art.items.find(it => it.kind === 'cut')));
        if (Math.sign(a0) !== -Math.sign(a1) || Math.abs(Math.abs(a1) - Math.abs(a0) * fit.k * fit.k) > 1e-6 * Math.abs(a1)) problems.push(`${tag}: art mirrored or wrongly scaled`);
        if (fit.stretch < 1 - 1e-9) problems.push(`${tag}: art squashed`);
      }
      // the sheet: the last 4 of 10 cards are backs, no symbol on them; black and blue groups, one path per back
      const L = Core.sheetLayout(Core.DEFAULTS, { count: 10, backs: 4, art }), svg = Core.layoutSVG(Core.DEFAULTS, L);
      const grp = id => (new RegExp(`<g id="${id}"([^>]*)>([\\s\\S]*?)</g>`).exec(svg) || []);
      const sc = grp('card-back-score'), cu = grp('card-back-cutouts');
      if (L.backs !== 4 || L.placements.filter(pl => pl.back).length !== 4 || L.placements.some(pl => pl.back && pl.symbol) || L.placements.filter(pl => pl.symbol).length !== 6) problems.push('wrong backs / symbols on the sheet');
      if (!sc[1] || !/stroke="#000000"/.test(sc[1]) || (sc[2].match(/<path/g) || []).length !== 4) problems.push('score group missing or not black');
      if (!cu[1] || !/stroke="#0000ff"/.test(cu[1]) || (cu[2].match(/<path/g) || []).length !== 4) problems.push('cut-out group missing or not blue');
      if (/NaN|Infinity/.test(svg)) problems.push('bad number in the sheet file');
      const cuts = Core.layoutCuts(L, Core.DEFAULTS);
      if (Core.sheetLayout(Core.DEFAULTS, { count: 3, backs: 9, art }).backs !== 3 || Core.sheetLayout(Core.DEFAULTS, { count: 3, backs: 2 }).backs !== 0) problems.push('backs not limited to the cards / art');
      if (!/card-back-score/.test(Core.layoutSVG(Core.DEFAULTS, Core.sheetLayout(Core.DEFAULTS, { shared: true, count: 6, backs: 2, art })))) problems.push('shared cut lines drop the backs');
      extra.push({ name: 'Card backs: art scored and cut on the chosen cards, clear of the slots', status: problems.length ? 'fail' : 'pass',
        detail: problems.length ? problems.slice(0, 4).join('; ') : `${art.score.length} scored lines + ${art.cut.length} cut-outs; art ${sizes.join(', ')} mm; 4 of 10 cards → ${(cuts.scoreLength / 1000).toFixed(2)} m scoring, file ${(svg.length / 1e6).toFixed(2)} MB` });
    }
    report('File checks', extra);

    // Thickness sweep at the recommended pitch/depth.
    console.log('\n' + C.b('Thickness sweep (19.05 mm pitch, ¼-pitch slots, 0.1 mm clearance, edges trimmed t/2)'));
    console.log('   sheet   slot  depth    web    tests   verdict');
    for (let t = 1; t <= 6.0001; t += 0.5) {
      const p = { ...Core.DEFAULTS, thickness: +t.toFixed(2) };
      const res = designTests(Core, p, { quick: true });
      const fails = res.filter(r => r.status === 'fail').length;
      failures += fails;
      const D = Core.derive(p);
      const thin = [D.cornerWeb < p.thickness && 'thin corners', D.dp < p.thickness && 'shallow slots'].filter(Boolean).join(', ');
      const verdict = fails ? C.r('BROKEN') : thin ? C.y('builds, ' + thin) : C.g('good');
      console.log(`   ${p.thickness.toFixed(2).padStart(5)}  ${D.slotW.toFixed(2).padStart(5)}  ${D.dp.toFixed(2).padStart(5)}  ${D.cornerWeb.toFixed(2).padStart(5)}   ${String(res.length - fails).padStart(2)}/${res.length}   ${verdict}`);
    }

    console.log(`\n${failures ? C.r(failures + ' failing check(s)') : C.g('All checks passed')} in ${((Date.now() - t0) / 1000).toFixed(1)} s`);
    process.exitCode = failures ? 1 : 0;
  }

  return { designTests, runNode };
});

if (typeof module === 'object' && module.exports && typeof require === 'function' && require.main === module) {
  module.exports.runNode();
}
