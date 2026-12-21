#!/usr/bin/env node
// test/qa-leco-core.mjs — Standalone QA suite for `leco-core` (zero ŘOP2STL / STL2LEČO dependencies).
// Verifies:
//   1. normalizeLegoFit() defaults, null/empty-string handling, clamping & 0.05 mm snapping.
//   2. Canonical Mode 1 templates (solid blind sockets & real-LEGO hollowBottoms) + calibration plate.
//   3. Mode 1 generic legalizeMesh() (MeshBuilder & Float32Array input, hollowBottoms, treatAsSolid, BOM, ZIP).
//   4. Mode 2 generic legalizeSliceMesh() in BOTH Manifold WASM and pure-JS modes (watertight, 0 unresolved,
//      100% Traffic Cone logos, bottomAntistuds, treatAsSolid, 0 pairwise 3D CSG collisions, neutral STL headers).

import {
  MeshBuilder, ensureCCW, ensureCW,
  addLegoStudCap, addLegoSocketCap, computeLegoGridPoints, LEGO_H, LEGO_SOCKET_CLEAR_H,
} from '../src/polygon-ops.js';
import { loadManifold, measureSolidOverlap, createCsgScope, unionMbToManifold } from '../src/csg-manifold.js';
import {
  LEGO_BRICK_H, LEGO_STUD_DIAM_DEFAULT, LEGO_SOCK_DIAM_DEFAULT, LEGO_STUD_R, LEGO_SOCK_R,
  normalizeLegoFit, buildLegoBrickTemplateMm, buildLegoSlopeTemplateMm,
  buildLegoCalibrationPlateMm, legalizeMesh, buildBomText, buildLegalizeZip,
} from '../src/legalize-core.js';
import {
  legalizeSliceMesh, sliceShellsIntoLegoPieces, buildSlicedBomText, buildSlicedZip,
} from '../src/legalize-slice-core.js';

let pass = 0;
let fail = 0;
function check(cond, msg) {
  if (cond) { pass++; console.log(`  ✓ ${msg}`); }
  else { fail++; console.error(`  ✗ FAIL: ${msg}`); }
}

console.log('=== 1. normalizeLegoFit() DEFAULTS, NULL/EMPTY & CLAMPING ===');
{
  const def1 = normalizeLegoFit({});
  const def2 = normalizeLegoFit({ studDiamMm: null, sockDiamMm: '' });
  check(def1.studDiamMm === LEGO_STUD_DIAM_DEFAULT && def1.sockDiamMm === LEGO_SOCK_DIAM_DEFAULT,
    `Empty opts -> defaults (${def1.studDiamMm}/${def1.sockDiamMm})`);
  check(def2.studDiamMm === LEGO_STUD_DIAM_DEFAULT && def2.sockDiamMm === LEGO_SOCK_DIAM_DEFAULT,
    `null / "" opts -> defaults (${def2.studDiamMm}/${def2.sockDiamMm})`);
  const clamped = normalizeLegoFit({ studDiamMm: 3.0, sockDiamMm: 7.0 });
  check(clamped.studDiamMm === 4.5 && clamped.sockDiamMm === 5.5,
    `Clamping [4.50..5.50] OK (${clamped.studDiamMm}/${clamped.sockDiamMm})`);
}

console.log('\n=== 2. CANONICAL LEČO TEMPLATES (SOLID & HOLLOW BOTTOMS) + CALIBRATION PLATE ===');
{
  for (const hollowBottoms of [false, true]) {
    for (const [sx, sy] of [[1, 1], [1, 4], [2, 2], [2, 4]]) {
      const m = buildLegoBrickTemplateMm(sx, sy, LEGO_BRICK_H, { hollowBottoms });
      const q = m.verifyManifold();
      check(q.watertight, `Brick ${sx}×${sy} hollowBottoms=${hollowBottoms}: watertight (bnd=${q.boundaryEdges} nm=${q.nonManifoldEdges})`);
    }
  }
  for (const kind of ['slope45', 'slope45_smooth', 'slope2', 'slope1']) {
    const m = buildLegoSlopeTemplateMm(kind, 2, '+y');
    const q = m.verifyManifold();
    check(q.watertight, `Slope ${kind} 2w: watertight`);
  }
  const cal = buildLegoCalibrationPlateMm();
  check(cal.mesh.verifyManifold().watertight && cal.count === 22,
    `Calibration plate (${cal.count} pcs, ${cal.widthMm}×${cal.depthMm} mm): watertight`);
}

// Generic 40 × 40 × 24 mm watertight solid box
const box = new MeshBuilder(1e-4);
box.addBox(-20, -20, 0, 20, 20, 24);
check(box.verifyManifold().watertight, 'Test box 40×40×24 mm watertight');

// Generic hollow double-walled box for treatAsSolid test
const hollowBox = new MeshBuilder(1e-4);
hollowBox.addBox(-24, -24, 0, 24, 24, 28.8);
{
  const inner = new MeshBuilder(1e-4);
  inner.addBox(-12, -12, 6.4, 12, 12, 22.4);
  const base = hollowBox.verts.length;
  for (const v of inner.verts) hollowBox.verts.push([v[0], v[1], v[2]]);
  for (const [a, b, c] of inner.faces) hollowBox.faces.push([base + a, base + c, base + b]); // inward cavity
}

const posArr = new Float32Array(box.faces.length * 9);
let off = 0;
for (const [a, b, c] of box.faces) {
  const va = box.verts[a], vb = box.verts[b], vc = box.verts[c];
  posArr[off++] = va[0]; posArr[off++] = va[1]; posArr[off++] = va[2];
  posArr[off++] = vb[0]; posArr[off++] = vb[1]; posArr[off++] = vb[2];
  posArr[off++] = vc[0]; posArr[off++] = vc[1]; posArr[off++] = vc[2];
}

console.log('\n=== 3. MODE 1: GENERIC legalizeMesh() ===');
{
  const k1Mb = legalizeMesh(box, { roofStuds: true, hollowBottoms: true });
  const k1Arr = legalizeMesh(posArr, { roofStuds: true, hollowBottoms: false });
  check(k1Mb && k1Mb.totalBricks > 0 && k1Mb.interlockAudit.zeroConn === 0,
    `MeshBuilder input: ${k1Mb?.totalBricks} bricks, zeroConn=${k1Mb?.interlockAudit.zeroConn}`);
  check(k1Arr && k1Arr.totalBricks === k1Mb.totalBricks && k1Arr.interlockAudit.zeroConn === 0,
    `Float32Array input matches MeshBuilder (${k1Arr?.totalBricks} bricks)`);

  const bom1 = buildBomText(k1Mb);
  check(!/lego|legaliz/i.test(bom1) && /LEČO/.test(bom1), 'Mode 1 BOM uses LEČO (0 trademarks)');
  const zip1 = buildLegalizeZip(k1Mb, 'test-box-leco');
  const zip1Txt = Buffer.from(zip1).toString('latin1');
  check(zip1 instanceof Uint8Array && zip1[0] === 0x50 && zip1[1] === 0x4b && !zip1Txt.includes('rop2stl LECO'),
    `Mode 1 ZIP valid (${(zip1.length / 1024).toFixed(1)} KB) with neutral STL headers`);

  const hOff = legalizeMesh(hollowBox, { hollowCore: false, treatAsSolid: false });
  const hOn = legalizeMesh(hollowBox, { hollowCore: false, treatAsSolid: true });
  const unitsOf = (k) => k.bricks.reduce((a, b) => a + b.sx * b.sy * b.sh, 0);
  check(unitsOf(hOn) > unitsOf(hOff),
    `Mode 1 treatAsSolid fills cavity (${unitsOf(hOff)} -> ${unitsOf(hOn)} plate-units)`);
}

console.log('\n=== 4. MODE 2: GENERIC legalizeSliceMesh() (WASM + PURE-JS + 3D CSG COLLISION CHECK) ===');
{
  const csg = await loadManifold();
  const kit2Pieces = [];
  for (const [label, csgArg] of [['WASM', csg], ['pure-JS', null]]) {
    const kit2 = legalizeSliceMesh(box, { csg: csgArg, roofStuds: true, bottomAntistuds: true });
    kit2Pieces.push(kit2);
    check(kit2 && kit2.totalPieces > 0 && kit2.usedWasm === Boolean(csgArg),
      `Mode 2 (${label}): ${kit2?.totalPieces} pieces, usedWasm=${kit2?.usedWasm}`);
    check(kit2.pieces.every(p => p.qa.watertight), `Mode 2 (${label}): all pieces 100% watertight`);
    check(kit2.interlockAudit.unresolved === 0, `Mode 2 (${label}): unresolved=${kit2.interlockAudit.unresolved}`);
    check(kit2.coneLogosPlaced === kit2.totalPieces,
      `Mode 2 (${label}): 100% Cone logos (${kit2.coneLogosPlaced}/${kit2.totalPieces})`);

    let realOverlaps = 0;
    for (let i = 0; i < kit2.pieces.length; i++) {
      for (let j = i + 1; j < kit2.pieces.length; j++) {
        const ov = measureSolidOverlap(csg, kit2.pieces[i].mesh, kit2.pieces[j].mesh, 1.0);
        if (ov.overlapMm3 > 0.05 && Math.min(...ov.overlapSpanMm) > 0.05) realOverlaps++;
      }
    }
    check(realOverlaps === 0, `Mode 2 (${label}): 0 pairwise 3D piece collisions`);

    const bom2 = buildSlicedBomText(kit2);
    check(!/lego|legaliz/i.test(bom2) && /LEČO/.test(bom2), `Mode 2 (${label}): BOM uses LEČO (0 trademarks)`);
    const zip2 = buildSlicedZip(kit2, 'test-box-rez');
    const zip2Txt = Buffer.from(zip2).toString('latin1');
    check(zip2 instanceof Uint8Array && zip2[0] === 0x50 && zip2[1] === 0x4b && !zip2Txt.includes('rop2stl lecalizuj-slice'),
      `Mode 2 (${label}): ZIP valid (${(zip2.length / 1024).toFixed(1)} KB) with neutral STL headers`);
  }

  // Multi-shell overlapping input (two intersecting boxes) -> WASM cleans to 0 piece collisions
  const multi = new MeshBuilder(1e-4);
  multi.addBox(-24, -20, 0, 24, 20, 24);
  multi.addBox(-10, -28, 0, 10, 28, 24);
  const kMulti = legalizeSliceMesh(multi, { csg, roofStuds: true });
  let multiOv = 0;
  for (let i = 0; i < kMulti.pieces.length; i++) {
    for (let j = i + 1; j < kMulti.pieces.length; j++) {
      const ov = measureSolidOverlap(csg, kMulti.pieces[i].mesh, kMulti.pieces[j].mesh, 1.0);
      if (ov.overlapMm3 > 0.05 && Math.min(...ov.overlapSpanMm) > 0.05) multiOv++;
    }
  }
  check(kMulti.pieces.every(p => p.qa.watertight) && kMulti.interlockAudit.unresolved === 0 && multiOv === 0,
    `Mode 2 overlapping multi-shell (WASM): ${kMulti.totalPieces} pcs, 0 collisions, unresolved=0`);

  const sOff = legalizeSliceMesh(hollowBox, { csg, treatAsSolid: false });
  const sOn = legalizeSliceMesh(hollowBox, { csg, treatAsSolid: true });
  const vOff = sOff.pieces.reduce((a, p) => a + p.qa.volume, 0);
  const vOn = sOn.pieces.reduce((a, p) => a + p.qa.volume, 0);
  check(vOn > vOff + 5000, `Mode 2 treatAsSolid strips cavity (${Math.round(vOff)} -> ${Math.round(vOn)} mm³)`);

  // Hlášení #9 (rop2stl): joint rings (studs Ø5.00 / sockets Ø5.20) must sit FULLY inside
  // their piece footprint — repair-carved joints near piece edges used to produce half-studs at seams.
  const jE = Math.max(LEGO_STUD_R, LEGO_SOCK_R) + 0.0;
  let badJoints = 0;
  let piecesChecked = 0;
  for (const kit of [...kit2Pieces, kMulti]) {
    for (const p of kit.pieces) {
      piecesChecked++;
      for (const pt of [...(p.topJointPts || []), ...(p.botJointPts || [])]) {
        if (pt[0] < p.bbox.minX + jE || pt[0] > p.bbox.maxX - jE ||
            pt[1] < p.bbox.minY + jE || pt[1] > p.bbox.maxY - jE) badJoints++;
      }
    }
  }
  check(badJoints === 0, `Mode 2: 0 joint rings crossing piece boundaries (${piecesChecked} pieces checked)`);
}

console.log('\n=== 5. MODE 2: NATIVE ENGINE STUDS/SOCKETS & 8mm GRID ALIGNMENT (HLÁŠENÍ #9) ===');
{
  const csg = await loadManifold();
  // Build a 2-shell hollow korpus + lid (strecha) + top turf (grass) with native engine LEČO studs & sockets,
  // offset by a non-8mm-multiple Y center (simulating A-180 centerXY = [0, -43.23])!
  const outer = ensureCCW([[-60, -86.46], [60, -86.46], [60, 0], [-60, 0]]);
  const inner = ensureCW([[-32, -62], [32, -62], [32, -24], [-32, -24]]);
  const rimPts = computeLegoGridPoints(outer, [inner], 1.0, { marginMm: 3.0 });
  const roofPts = computeLegoGridPoints(ensureCCW([[-44, -70], [44, -70], [44, -16], [-44, -16]]), [], 1.0, { marginMm: 3.0 });

  const korpus = new MeshBuilder(1e-4);
  korpus.addHorizontalCap(outer, [], 0, false);
  for (let i = 0; i < outer.length; i++) korpus.addVerticalWall(outer[i], outer[(i + 1) % outer.length], 0, 48);
  const innerCCW = ensureCCW([...inner]);
  const floorPts = computeLegoGridPoints(innerCCW, [], 1.0, { marginMm: 4.0 });
  addLegoStudCap(korpus, innerCCW, [], 10, floorPts, 1.0, LEGO_H);
  for (let i = 0; i < inner.length; i++) korpus.addVerticalWall(inner[i], inner[(i + 1) % inner.length], 10, 48);
  addLegoStudCap(korpus, outer, [inner], 48, rimPts, 1.0, LEGO_H);

  const strecha = new MeshBuilder(1e-4);
  addLegoSocketCap(strecha, outer, [], 48, rimPts, 1.0, LEGO_H + LEGO_SOCKET_CLEAR_H);
  for (let i = 0; i < outer.length; i++) strecha.addVerticalWall(outer[i], outer[(i + 1) % outer.length], 48, 64);
  addLegoStudCap(strecha, outer, [], 64, roofPts, 1.0, LEGO_H);

  const grassOuter = ensureCCW([[-46, -72], [46, -72], [46, -14], [-46, -14]]);
  const grass = new MeshBuilder(1e-4);
  addLegoSocketCap(grass, grassOuter, [], 64, roofPts, 1.0, LEGO_H + LEGO_SOCKET_CLEAR_H);
  for (let i = 0; i < grassOuter.length; i++) grass.addVerticalWall(grassOuter[i], grassOuter[(i + 1) % grassOuter.length], 64, 70);
  addLegoStudCap(grass, grassOuter, [], 70, roofPts, 1.0, LEGO_H);

  check(korpus.verifyManifold().watertight && strecha.verifyManifold().watertight && grass.verifyManifold().watertight,
    `Synthetic 3-shell LEČO assembly watertight (floor=${floorPts.length}, rim=${rimPts.length}, roof=${roofPts.length})`);

  const centerXY = [0, -43.23];
  for (const [label, csgArg] of [['WASM', csg], ['pure-JS', null]]) {
    const kit = sliceShellsIntoLegoPieces(
      [{ key: 'concrete', role: 'korpus', mb: korpus }, { key: 'concrete', role: 'strecha', mb: strecha }],
      [{ key: 'grass', role: 'grass', mb: grass }],
      { csg: csgArg, mmPerM: 1.0, centerXY, scaleDenom: 48 }
    );
    check(kit && kit.totalPieces > 4 && kit.pieces.every(p => p.qa.watertight),
      `Native LEČO 3-shell (${label}): ${kit?.totalPieces} watertight pieces`);
    check(kit.interlockAudit.unresolved === 0,
      `Native LEČO 3-shell (${label}): unresolved=${kit.interlockAudit.unresolved}`);
    check(kit.coneLogosPlaced === kit.totalPieces,
      `Native LEČO 3-shell (${label}): 100% Cone logos (${kit.coneLogosPlaced}/${kit.totalPieces})`);

    // Exact CSG volume audit of EVERY engine stud (floor + rim + roof + grass top): 100% WHOLE, 0 SPLIT, 0 LOST!
    const allEngineStuds = [
      ...floorPts.map(([x, y]) => [x - centerXY[0], y - centerXY[1], 10, 10 + LEGO_H]),
      ...rimPts.map(([x, y]) => [x - centerXY[0], y - centerXY[1], 48, 48 + LEGO_H]),
      ...roofPts.map(([x, y]) => [x - centerXY[0], y - centerXY[1], 64, 64 + LEGO_H]),
      ...roofPts.map(([x, y]) => [x - centerXY[0], y - centerXY[1], 70, 70 + LEGO_H]),
    ];
    const scope = createCsgScope();
    let whole = 0, split = 0, lost = 0, overlaps = 0;
    try {
      const mfs = kit.pieces.map(p => ({ p, mf: unionMbToManifold(csg, p.mesh, 1.0, scope, 0.005) }));
      for (const [sx, sy, z0, z1] of allEngineStuds) {
        const cyl = scope.track(csg.Manifold.cylinder(z1 - z0, 2.4, -1, 12).translate([sx, sy, z0]));
        const cVol = cyl.volume();
        let maxF = 0, sumF = 0;
        for (const pm of mfs) {
          const bb = pm.p.bbox;
          if (sx + 2.5 < bb.minX || sx - 2.5 > bb.maxX || sy + 2.5 < bb.minY || sy - 2.5 > bb.maxY || z1 < bb.minZ || z0 > bb.maxZ) continue;
          const inter = scope.track(pm.mf.intersect(cyl));
          if (!inter.isEmpty()) {
            const f = inter.volume() / cVol;
            if (f > maxF) maxF = f;
            sumF += f;
          }
        }
        if (maxF >= 0.85) whole++;
        else if (sumF >= 0.10) split++;
        else lost++;
      }
      for (let i = 0; i < mfs.length; i++) {
        for (let j = i + 1; j < mfs.length; j++) {
          const a = mfs[i].p.bbox, b = mfs[j].p.bbox;
          if (a.maxX < b.minX || b.maxX < a.minX || a.maxY < b.minY || b.maxY < a.minY || a.maxZ < b.minZ || b.maxZ < a.minZ) continue;
          const ov = scope.track(mfs[i].mf.intersect(mfs[j].mf));
          if (!ov.isEmpty() && ov.volume() > 0.05) {
            const ob = ov.boundingBox();
            const minSpan = Math.min(ob.max[0] - ob.min[0], ob.max[1] - ob.min[1], ob.max[2] - ob.min[2]);
            if (minSpan > 0.05) overlaps++;
          }
        }
      }
    } finally {
      scope.dispose();
    }
    check(whole === allEngineStuds.length && split === 0 && lost === 0,
      `Native LEČO 3-shell (${label}): CSG stud audit ${whole}/${allEngineStuds.length} WHOLE, split=${split}, lost=${lost}`);
    check(overlaps === 0, `Native LEČO 3-shell (${label}): 0 pairwise 3D piece collisions`);
  }
}

console.log(`\nQA LECO-CORE: PASS=${pass} FAIL=${fail}`);
if (fail > 0) process.exit(1);
