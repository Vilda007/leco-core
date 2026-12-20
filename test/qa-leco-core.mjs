#!/usr/bin/env node
// test/qa-leco-core.mjs — Standalone QA suite for `leco-core` (zero ŘOP2STL / STL2LEČO dependencies).
// Verifies:
//   1. normalizeLegoFit() defaults, null/empty-string handling, clamping & 0.05 mm snapping.
//   2. Canonical Mode 1 templates (solid blind sockets & real-LEGO hollowBottoms) + calibration plate.
//   3. Mode 1 generic legalizeMesh() (MeshBuilder & Float32Array input, hollowBottoms, treatAsSolid, BOM, ZIP).
//   4. Mode 2 generic legalizeSliceMesh() in BOTH Manifold WASM and pure-JS modes (watertight, 0 unresolved,
//      100% Traffic Cone logos, bottomAntistuds, treatAsSolid, 0 pairwise 3D CSG collisions, neutral STL headers).

import { MeshBuilder } from '../src/polygon-ops.js';
import { loadManifold, measureSolidOverlap } from '../src/csg-manifold.js';
import {
  LEGO_BRICK_H, LEGO_STUD_DIAM_DEFAULT, LEGO_SOCK_DIAM_DEFAULT, LEGO_STUD_R, LEGO_SOCK_R,
  normalizeLegoFit, buildLegoBrickTemplateMm, buildLegoSlopeTemplateMm,
  buildLegoCalibrationPlateMm, legalizeMesh, buildBomText, buildLegalizeZip,
} from '../src/legalize-core.js';
import {
  legalizeSliceMesh, buildSlicedBomText, buildSlicedZip,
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

console.log(`\nQA LECO-CORE: PASS=${pass} FAIL=${fail}`);
if (fail > 0) process.exit(1);
