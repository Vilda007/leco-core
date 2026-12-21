#!/usr/bin/env node
// test/qa-leco-core.mjs — Comprehensive standalone QA suite for `leco-core` (zero ŘOP2STL / STL2LEČO dependencies).
// Verifies:
//   1. Scale gating (`isLegalizeScaleAllowed`) & `normalizeLegoFit()` defaults, null/empty/NaN, clamping & 0.05 mm snapping.
//   2. Full canonical Mode 1 template matrix (Bricks, Smooth Bricks, Plates, Tiles, 4-dir Slopes, solid & hollowBottoms),
//      measured shrinkage-compensated stud/socket diameters (4.50..5.50 mm), and all 22 calibration tiles + plate STL.
//   3. Mode 1 generic `legalizeMesh()` (`MeshBuilder` & `Float32Array`, `hollowBottoms`, `treatAsSolid`, print plate, layer mesh, BOM, ZIP).
//   4. Mode 2 generic `legalizeSliceMesh()` in BOTH Manifold WASM and pure-JS (custom fit diameters, print plate, layer mesh,
//      bottomAntistuds, overlapping multi-shell, `treatAsSolid`, 0 joint rings crossing piece edges, 0 pairwise 3D collisions, BOM, ZIP).
//   5. Mode 2 native engine studs/sockets (`MeshBuilder._lecoJoints`), 8 mm grid alignment, native rim/grass preservation,
//      and staggered grass-vs-roof bridging ("přeplátování") in WASM + pure-JS (100% WHOLE, 0 SPLIT, 0 LOST, 0 collisions).
//   6. Sloped (10%), curved dome & corrugated CSG paths (`booleanFuseStudsCsg`, `booleanCarveBlindSocketsCsg`, single-shell dome studs).

import {
  MeshBuilder, ensureCCW, ensureCW,
  addLegoStudCap, addLegoSocketCap, computeLegoGridPoints, LEGO_H, LEGO_SOCKET_CLEAR_H,
} from '../src/polygon-ops.js';
import {
  loadManifold, measureSolidOverlap, createCsgScope, unionMbToManifold,
  countMeshShells, booleanFuseStudsCsg, booleanCarveBlindSocketsCsg,
} from '../src/csg-manifold.js';
import { meshToBinarySTL } from '../src/stl-exporter.js';
import {
  LEGO_PLATE_H, LEGO_BRICK_H, LEGO_STUD_H, LEGO_CALIB_DIAMS,
  LEGO_STUD_DIAM_DEFAULT, LEGO_SOCK_DIAM_DEFAULT, LEGO_STUD_R, LEGO_SOCK_R,
  isLegalizeScaleAllowed, normalizeLegoFit,
  buildLegoPartTemplateMm, buildLegoBrickTemplateMm, buildLegoSlopeTemplateMm,
  buildLegoCalibrationTileMm, buildLegoCalibrationPlateMm,
  legalizeMesh, buildBrickPrintPlate, buildBrickLayerMesh, buildBomText, buildLegalizeZip,
} from '../src/legalize-core.js';
import {
  legalizeSliceMesh, sliceShellsIntoLegoPieces,
  buildSlicedPrintPlate, buildSlicedLayerMesh, buildSlicedBomText, buildSlicedZip,
} from '../src/legalize-slice-core.js';

let pass = 0;
let fail = 0;
function check(cond, msg) {
  if (cond) { pass++; console.log(`  ✓ ${msg}`); }
  else { fail++; console.error(`  ✗ FAIL: ${msg}`); }
}

const measureRingDiam = (mb, cx, cy, zTarget) => {
  let maxR = 0;
  for (const v of mb.verts) {
    if (Math.abs(v[2] - zTarget) < 0.02) {
      const r = Math.hypot(v[0] - cx, v[1] - cy);
      if (r > 1.5 && r < 3.0 && r > maxR) maxR = r;
    }
  }
  return +(maxR * 2).toFixed(2);
};

console.log('=== 1. SCALE GATING & normalizeLegoFit() ===');
{
  check(isLegalizeScaleAllowed(48) === true,  'Scale 1:48 allowed');
  check(isLegalizeScaleAllowed(35) === true,  'Scale 1:35 allowed');
  check(isLegalizeScaleAllowed(24) === true,  'Scale 1:24 (custom large) allowed');
  check(isLegalizeScaleAllowed(16) === true,  'Scale 1:16 (custom large) allowed');
  check(isLegalizeScaleAllowed(72) === false, 'Scale 1:72 blocked');
  check(isLegalizeScaleAllowed(87) === false, 'Scale 1:87 blocked');
  check(isLegalizeScaleAllowed(0)  === false, 'Scale 1:0 blocked');

  const def1 = normalizeLegoFit({});
  const def2 = normalizeLegoFit({ studDiamMm: null, sockDiamMm: '' });
  const def3 = normalizeLegoFit({ studDiamMm: NaN, sockDiamMm: 'abc' });
  check(def1.studDiamMm === LEGO_STUD_DIAM_DEFAULT && def1.sockDiamMm === LEGO_SOCK_DIAM_DEFAULT,
    `Empty opts -> defaults (${def1.studDiamMm}/${def1.sockDiamMm})`);
  check(def2.studDiamMm === LEGO_STUD_DIAM_DEFAULT && def2.sockDiamMm === LEGO_SOCK_DIAM_DEFAULT,
    `null / "" opts -> defaults (${def2.studDiamMm}/${def2.sockDiamMm})`);
  check(def3.studDiamMm === LEGO_STUD_DIAM_DEFAULT && def3.sockDiamMm === LEGO_SOCK_DIAM_DEFAULT,
    `NaN / non-numeric opts -> defaults (${def3.studDiamMm}/${def3.sockDiamMm})`);
  const clamped = normalizeLegoFit({ studDiamMm: 3.0, sockDiamMm: 7.0 });
  check(clamped.studDiamMm === 4.5 && clamped.sockDiamMm === 5.5,
    `Clamping [4.50..5.50] OK (${clamped.studDiamMm}/${clamped.sockDiamMm})`);
  const snapped = normalizeLegoFit({ studDiamMm: 4.73, sockDiamMm: 4.88 });
  check(snapped.studDiamMm === 4.75 && snapped.sockDiamMm === 4.90,
    `0.05 mm step snapping OK (${snapped.studDiamMm}/${snapped.sockDiamMm})`);
}

console.log('\n=== 2. CANONICAL LEČO TEMPLATES, FIT DIAMETERS & CALIBRATION PLATE ===');
{
  for (const [sx, sy] of [[1, 1], [1, 2], [1, 4], [1, 6], [1, 8], [2, 2], [2, 4], [2, 6], [2, 8]]) {
    const mb = buildLegoPartTemplateMm('brick', sx, sy, '+y');
    const q = mb.verifyManifold();
    let minZ = Infinity, maxZ = -Infinity;
    for (const [, , z] of mb.verts) { if (z < minZ) minZ = z; if (z > maxZ) maxZ = z; }
    const hOk = Math.abs(minZ) < 1e-4 && Math.abs(maxZ - (LEGO_BRICK_H + LEGO_STUD_H)) < 1e-4;
    check(q.watertight && hOk, `Brick ${sx}×${sy} (9.6mm): watertight (bnd=${q.boundaryEdges} nm=${q.nonManifoldEdges})`);

    const ms = buildLegoPartTemplateMm('brick_smooth', sx, sy, '+y');
    const qs = ms.verifyManifold();
    let maxZS = -Infinity;
    for (const [, , z] of ms.verts) { if (z > maxZS) maxZS = z; }
    check(qs.watertight && Math.abs(maxZS - LEGO_BRICK_H) < 1e-4, `BrickSmooth ${sx}×${sy} (9.6mm): watertight smooth top`);
  }
  for (const [sx, sy] of [[1, 1], [1, 4], [2, 4], [2, 6], [4, 4], [4, 6]]) {
    const mb = buildLegoPartTemplateMm('plate', sx, sy, '+y');
    const q = mb.verifyManifold();
    let minZ = Infinity, maxZ = -Infinity;
    for (const [, , z] of mb.verts) { if (z < minZ) minZ = z; if (z > maxZ) maxZ = z; }
    const hOk = Math.abs(minZ) < 1e-4 && Math.abs(maxZ - (LEGO_PLATE_H + LEGO_STUD_H)) < 1e-4;
    check(q.watertight && hOk, `Plate ${sx}×${sy} (3.2mm): watertight (bnd=${q.boundaryEdges} nm=${q.nonManifoldEdges})`);

    const mt = buildLegoPartTemplateMm('tile', sx, sy, '+y');
    const qt = mt.verifyManifold();
    let maxZT = -Infinity;
    for (const [, , z] of mt.verts) { if (z > maxZT) maxZT = z; }
    check(qt.watertight && Math.abs(maxZT - LEGO_PLATE_H) < 1e-4, `Tile ${sx}×${sy} (3.2mm): watertight smooth top`);
  }
  for (const [sx, sy] of [[1, 1], [1, 4], [2, 2], [2, 4]]) {
    const m = buildLegoBrickTemplateMm(sx, sy, LEGO_BRICK_H, { hollowBottoms: true });
    const q = m.verifyManifold();
    check(q.watertight, `Brick ${sx}×${sy} hollowBottoms=true: watertight (bnd=${q.boundaryEdges} nm=${q.nonManifoldEdges})`);
  }
  for (const dir of ['+y', '-y', '+x', '-x']) {
    for (const w of [1, 2, 3, 4]) {
      for (const kind of ['slope45', 'slope45_smooth', 'slope2', 'slope1']) {
        const sm = buildLegoSlopeTemplateMm(kind, w, dir);
        const qm = sm.verifyManifold();
        check(qm.watertight, `${kind} ${w} (${dir}): watertight (bnd=${qm.boundaryEdges} nm=${qm.nonManifoldEdges})`);
      }
    }
  }

  // Measured shrinkage-compensation diameters (4.50..5.50 mm) on bricks & slopes
  for (const [stD, skD] of [[4.50, 4.65], [5.00, 5.20], [5.50, 4.50], [5.50, 5.50]]) {
    const bm = buildLegoBrickTemplateMm(2, 2, LEGO_BRICK_H, { studDiamMm: stD, sockDiamMm: skD });
    const bq = bm.verifyManifold();
    const gotStud = measureRingDiam(bm, 4.0, 4.0, LEGO_BRICK_H + LEGO_STUD_H);
    const gotSock = measureRingDiam(bm, 4.0, 4.0, 2.10);
    check(
      bq.watertight && Math.abs(gotStud - stD) < 0.02 && Math.abs(gotSock - skD) < 0.02,
      `Brick 2×2 fit ${stD.toFixed(2)}/${skD.toFixed(2)} mm: watertight + exact measured Ø ${gotStud}/${gotSock} mm`
    );
    const sm = buildLegoSlopeTemplateMm('slope45', 2, '+y', { studDiamMm: stD, sockDiamMm: skD });
    check(sm.verifyManifold().watertight, `Slope45 2×2 fit ${stD.toFixed(2)}/${skD.toFixed(2)} mm: watertight`);
  }

  // All 22 calibration tiles (11 stud + 11 anti-stud, 4.5..5.5 mm, h=3.20 mm, bottom deboss z=0.45 mm)
  for (const d of LEGO_CALIB_DIAMS) {
    const mStud = buildLegoCalibrationTileMm('stud', d);
    const qStud = mStud.verifyManifold();
    const gotDStud = measureRingDiam(mStud, 4.0, 4.0, 3.20);
    const hasDebossS = mStud.verts.some(v => Math.abs(v[2] - 0.45) < 0.02);
    const maxZS = Math.max(...mStud.verts.map(v => v[2]));
    check(
      qStud.watertight && Math.abs(gotDStud - d) < 0.02 && Math.abs(maxZS - 3.20) < 0.01 && hasDebossS,
      `Calib stud 2×2 Ø ${d.toFixed(1)} mm: watertight, h=${maxZS.toFixed(2)} mm, measured Ø=${gotDStud} mm, bottom stamp OK`
    );

    const mAnti = buildLegoCalibrationTileMm('antistud', d);
    const qAnti = mAnti.verifyManifold();
    const gotDAnti = measureRingDiam(mAnti, 4.0, 4.0, 1.20);
    const hasDebossA = mAnti.verts.some(v => Math.abs(v[2] - 0.45) < 0.02);
    const maxZA = Math.max(...mAnti.verts.map(v => v[2]));
    check(
      qAnti.watertight && Math.abs(gotDAnti - d) < 0.02 && Math.abs(maxZA - 3.20) < 0.01 && hasDebossA,
      `Calib anti-stud 2×2 Ø ${d.toFixed(1)} mm: watertight, h=${maxZA.toFixed(2)} mm, measured Ø=${gotDAnti} mm, bottom stamp OK`
    );
  }

  const cal = buildLegoCalibrationPlateMm();
  const cpq = cal.mesh.verifyManifold();
  const calStl = meshToBinarySTL(cal.mesh, 1.0);
  check(
    cpq.watertight && cal.count === LEGO_CALIB_DIAMS.length * 2 && cal.heightMm === 3.2 && calStl.byteLength > 100000,
    `Calibration plate (${cal.count} pcs, ${cal.widthMm}×${cal.depthMm}×${cal.heightMm} mm): watertight & valid STL (${(calStl.byteLength / 1024).toFixed(1)} KB)`
  );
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

  const plate1 = buildBrickPrintPlate(k1Mb.bricks, { hollowBottoms: true });
  const pq1 = plate1.mesh.verifyManifold();
  check(pq1.watertight && plate1.count === k1Mb.totalBricks,
    `Mode 1 print plate watertight (${plate1.widthMm}×${plate1.depthMm} mm, ${plate1.count} pcs)`);
  const layer1 = buildBrickLayerMesh(k1Mb, 0);
  check(layer1.mesh.verifyManifold().watertight && layer1.count > 0,
    `Mode 1 step 1 layer mesh watertight (${layer1.count} pcs)`);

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

console.log('\n=== 4. MODE 2: GENERIC legalizeSliceMesh() (WASM + PURE-JS + CUSTOM FIT + PLATES) ===');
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

    const plate2 = buildSlicedPrintPlate(kit2.pieces);
    check(plate2.mesh.verifyManifold().watertight && plate2.count === kit2.totalPieces,
      `Mode 2 (${label}): print plate watertight (${plate2.widthMm}×${plate2.depthMm} mm, ${plate2.count} pcs)`);
    const layer2 = buildSlicedLayerMesh(kit2, 0);
    check(layer2.mesh.verifyManifold().watertight && layer2.count > 0,
      `Mode 2 (${label}): layer 1 mesh watertight (${layer2.count} pcs)`);

    const bom2 = buildSlicedBomText(kit2);
    check(!/lego|legaliz/i.test(bom2) && /LEČO/.test(bom2), `Mode 2 (${label}): BOM uses LEČO (0 trademarks)`);
    const zip2 = buildSlicedZip(kit2, 'test-box-rez');
    const zip2Txt = Buffer.from(zip2).toString('latin1');
    check(zip2 instanceof Uint8Array && zip2[0] === 0x50 && zip2[1] === 0x4b && !zip2Txt.includes('rop2stl lecalizuj-slice'),
      `Mode 2 (${label}): ZIP valid (${(zip2.length / 1024).toFixed(1)} KB) with neutral STL headers`);
  }

  // Custom shrinkage-compensation diameters in Mode 2
  for (const [stD, skD] of [[4.60, 4.95], [5.00, 4.55], [5.30, 5.50]]) {
    const kitF = legalizeSliceMesh(box, { csg, studDiamMm: stD, sockDiamMm: skD });
    const bomF = buildSlicedBomText(kitF);
    const hasBomFit = bomF.includes(stD.toFixed(2).replace('.', ',')) && bomF.includes(skD.toFixed(2).replace('.', ','));
    check(
      kitF.pieces.every(p => p.qa.watertight) && kitF.interlockAudit.unresolved === 0 && hasBomFit,
      `Mode 2 custom fit ${stD.toFixed(2)}/${skD.toFixed(2)} mm: watertight, unresolved=0, BOM updated`
    );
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

  // Hlášení #9 (rop2stl): joint rings (studs Ø5.00 / sockets Ø5.20) must sit FULLY inside piece footprint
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

console.log('\n=== 5. MODE 2: NATIVE ENGINE STUDS/SOCKETS, 8mm GRID ALIGNMENT & GRASS STAGGERING ===');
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

    // Verify grass cuts are staggered relative to top concrete layer cuts ("přeplátování", commit 8a9ad3e)
    const grassPcs = kit.pieces.filter(p => p.role === 'grass');
    const concPcs = kit.pieces.filter(p => p.mat === 'concrete');
    const topConcIz = Math.max(...concPcs.map(p => p.iz));
    const topConcPcs = concPcs.filter(p => p.iz === topConcIz);
    const internalSeamCoords = (pcs, minKey, maxKey) => {
      const gMin = Math.min(...pcs.map(p => p.bbox[minKey]));
      const gMax = Math.max(...pcs.map(p => p.bbox[maxKey]));
      const vals = new Set();
      for (const p of pcs) {
        if (p.bbox[minKey] > gMin + 1.0) vals.add(+p.bbox[minKey].toFixed(2));
        if (p.bbox[maxKey] < gMax - 1.0) vals.add(+p.bbox[maxKey].toFixed(2));
      }
      return [...vals];
    };
    const topXs = internalSeamCoords(topConcPcs, 'minX', 'maxX');
    const topYs = internalSeamCoords(topConcPcs, 'minY', 'maxY');
    const grassXs = internalSeamCoords(grassPcs, 'minX', 'maxX');
    const grassYs = internalSeamCoords(grassPcs, 'minY', 'maxY');
    const coincidingX = grassXs.filter(gx => topXs.some(tx => Math.abs(gx - tx) < 4.0)).length;
    const coincidingY = grassYs.filter(gy => topYs.some(ty => Math.abs(gy - ty) < 4.0)).length;
    check(coincidingX === 0 && coincidingY === 0,
      `Native LEČO 3-shell (${label}): grass seams staggered from roof seams (coinciding X=${coincidingX}, Y=${coincidingY})`);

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

console.log('\n=== 6. SLOPED (10%), CURVED DOME & CORRUGATED CSG PRIMITIVES ===');
{
  const csg = await loadManifold();

  // 6a. Direct CSG stud fusion & blind socket carving on a watertight solid
  const baseBlock = new MeshBuilder(1e-4);
  baseBlock.addBox(-16, -16, 0, 16, 16, 12);
  const v0 = baseBlock.verifyManifold().volume;
  const fused = booleanFuseStudsCsg(csg, baseBlock, [
    { x: -4, y: -4, r: 2.5, zBot: 11.2, zTop: 13.75 },
    { x: +4, y: +4, r: 2.5, zBot: 11.2, zTop: 13.75 },
  ], 12);
  const fQa = fused ? fused.verifyManifold() : null;
  check(
    Boolean(fused && fQa && fQa.watertight && countMeshShells(fused) === 1 && fQa.volume > v0 + 60),
    `booleanFuseStudsCsg: single-shell watertight, volume ${v0.toFixed(0)} -> ${fQa ? fQa.volume.toFixed(0) : 0} mm³`
  );

  const carved = booleanCarveBlindSocketsCsg(csg, fused, [
    { x: -4, y: -4, r: 2.6, zBot: -0.5, zTop: 2.1 },
    { x: +4, y: +4, r: 2.6, zBot: -0.5, zTop: 2.1 },
  ], 12);
  const cQa = carved ? carved.verifyManifold() : null;
  check(
    Boolean(carved && cQa && cQa.watertight && countMeshShells(carved) === 1 && cQa.volume < fQa.volume - 60),
    `booleanCarveBlindSocketsCsg: single-shell watertight, volume ${fQa.volume.toFixed(0)} -> ${cQa ? cQa.volume.toFixed(0) : 0} mm³`
  );

  // 6b. 10% sloped block with Mode 2 slicing + roofStuds (exercises tilted carvePlanarSurfaceJoints)
  const sloped = new MeshBuilder(1e-4);
  const sx0 = -40, sx1 = 40, sy0 = -24, sy1 = 24;
  const zSlope = (x, zOff) => zOff + (x - sx0) * 0.10;
  const b0 = sloped.addVertex(sx0, sy0, 0), b1 = sloped.addVertex(sx1, sy0, 0);
  const b2 = sloped.addVertex(sx1, sy1, 0), b3 = sloped.addVertex(sx0, sy1, 0);
  const t0 = sloped.addVertex(sx0, sy0, zSlope(sx0, 22)), t1 = sloped.addVertex(sx1, sy0, zSlope(sx1, 22));
  const t2 = sloped.addVertex(sx1, sy1, zSlope(sx1, 22)), t3 = sloped.addVertex(sx0, sy1, zSlope(sx0, 22));
  sloped.addQuadIdx(b0, b3, b2, b1);
  sloped.addQuadIdx(t0, t1, t2, t3);
  sloped.addQuadIdx(b0, b1, t1, t0);
  sloped.addQuadIdx(b1, b2, t2, t1);
  sloped.addQuadIdx(b2, b3, t3, t2);
  sloped.addQuadIdx(b3, b0, t0, t3);
  const kSloped = legalizeSliceMesh(sloped, { csg, roofStuds: true });
  let slopedOv = 0;
  for (let i = 0; i < kSloped.pieces.length; i++) {
    for (let j = i + 1; j < kSloped.pieces.length; j++) {
      const ov = measureSolidOverlap(csg, kSloped.pieces[i].mesh, kSloped.pieces[j].mesh, 1.0);
      if (ov.overlapMm3 > 0.05 && Math.min(...ov.overlapSpanMm) > 0.05) slopedOv++;
    }
  }
  check(
    kSloped.pieces.every(p => p.qa.watertight) && kSloped.interlockAudit.unresolved === 0 && slopedOv === 0,
    `Mode 2 10% sloped block + roofStuds (WASM): ${kSloped.totalPieces} watertight pcs, 0 collisions, unresolved=0`
  );

  // 6c. Flat concrete base + gently crowned/curved grass dome addon with roofStuds (exercises booleanFuseStudsCsg dome path)
  const roofBase = new MeshBuilder(1e-4);
  roofBase.addBox(-32, -24, 0, 32, 24, 16);
  const domeGrass = new MeshBuilder(1e-4);
  const nx = 8, ny = 6;
  const gxMin = -28, gxMax = 28, gyMin = -20, gyMax = 20;
  const domeZ = (x, y) => {
    const ux = x / 28, uy = y / 20;
    return 16 + 4.4 + 1.4 * Math.max(0, 1 - 0.65 * (ux * ux + uy * uy));
  };
  const topGrid = [];
  const botGrid = [];
  for (let iy = 0; iy <= ny; iy++) {
    const y = gyMin + (gyMax - gyMin) * (iy / ny);
    const tRow = [], bRow = [];
    for (let ix = 0; ix <= nx; ix++) {
      const x = gxMin + (gxMax - gxMin) * (ix / nx);
      tRow.push(domeGrass.addVertex(x, y, domeZ(x, y)));
      bRow.push(domeGrass.addVertex(x, y, 16));
    }
    topGrid.push(tRow);
    botGrid.push(bRow);
  }
  for (let iy = 0; iy < ny; iy++) {
    for (let ix = 0; ix < nx; ix++) {
      domeGrass.addQuadIdx(topGrid[iy][ix], topGrid[iy][ix + 1], topGrid[iy + 1][ix + 1], topGrid[iy + 1][ix]);
      domeGrass.addQuadIdx(botGrid[iy][ix], botGrid[iy + 1][ix], botGrid[iy + 1][ix + 1], botGrid[iy][ix + 1]);
    }
  }
  for (let ix = 0; ix < nx; ix++) {
    domeGrass.addQuadIdx(botGrid[0][ix], botGrid[0][ix + 1], topGrid[0][ix + 1], topGrid[0][ix]);
    domeGrass.addQuadIdx(botGrid[ny][ix + 1], botGrid[ny][ix], topGrid[ny][ix], topGrid[ny][ix + 1]);
  }
  for (let iy = 0; iy < ny; iy++) {
    domeGrass.addQuadIdx(botGrid[iy + 1][0], botGrid[iy][0], topGrid[iy][0], topGrid[iy + 1][0]);
    domeGrass.addQuadIdx(botGrid[iy][nx], botGrid[iy + 1][nx], topGrid[iy + 1][nx], topGrid[iy][nx]);
  }
  const kDome = sliceShellsIntoLegoPieces(
    [{ key: 'concrete', role: 'body', mb: roofBase }],
    [{ key: 'grass', role: 'grass', mb: domeGrass }],
    { csg, mmPerM: 1.0, centerXY: [0, 0], roofStuds: true, scaleDenom: 48 }
  );
  const domeGrassPcs = kDome.pieces.filter(p => p.role === 'grass');
  const domeStudsTotal = domeGrassPcs.reduce((a, p) => a + (p.topStuds || 0), 0);
  check(
    kDome.pieces.every(p => p.qa.watertight) && kDome.interlockAudit.unresolved === 0 &&
    domeGrassPcs.length > 0 && domeStudsTotal > 0 &&
    domeGrassPcs.every(p => countMeshShells(p.mesh) === 1),
    `Mode 2 curved dome grass + roofStuds (WASM): ${domeGrassPcs.length} single-shell grass pcs, ${domeStudsTotal} fused dome studs, unresolved=0`
  );
}

console.log(`\nQA LECO-CORE: PASS=${pass} FAIL=${fail}`);
if (fail > 0) process.exit(1);
