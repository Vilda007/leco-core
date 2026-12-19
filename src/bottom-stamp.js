// bottom-stamp.js — Reusable watertight negative-deboss bottom stamp generator (Arial Black).
// Used by all bunker builders so EVERY printed model carries a crisp 0.5 mm recessed label
// on its underside (z = 0):
//   Line 1: "KLEPETO"
//   Line 2: object designation, e.g. "LO vz. 37 — A-180 - N"
//   Line 3: "https://klepeto.kuzelovi.cz/rop/"
//
// Orientation note:
//   Model coordinates: +X = right, +Y = front, +Z = up; bottom face is z = 0 (normal -Z).
//   When the printed model is flipped upside down to inspect the bottom (looking from -Z toward +Z
//   with the front +Y at the top), +X is on the LEFT and -X is on the RIGHT.
//   Therefore layout (u, v) [u: left-to-right, v: bottom-to-top] maps to:
//     x = centerX - (u - lineWidth / 2)
//     y = yBaseline + v
//   so the debossed text reads normally LEFT-TO-RIGHT without mirroring!

import { ARIAL_BLACK_GLYPHS } from './font-arial-black.js?v=LATEST';
import { MeshBuilder, cleanRing, ensureCCW, ensureCW } from './polygon-ops.js?v=LATEST';

export const STAMP_URL = 'https://klepeto.kuzelovi.cz/rop/';

function lookupGlyph(ch) {
  if (ARIAL_BLACK_GLYPHS[ch]) return ARIAL_BLACK_GLYPHS[ch];
  if (ch === '–' || ch === '—') return ARIAL_BLACK_GLYPHS['-'];
  const up = ch.toUpperCase();
  if (ARIAL_BLACK_GLYPHS[up]) return ARIAL_BLACK_GLYPHS[up];
  // Fallback: strip diacritics if an unknown accented char ever appears
  const base = ch.normalize('NFD').replace(/[\u0300-\u036f]/g, '');
  if (ARIAL_BLACK_GLYPHS[base]) return ARIAL_BLACK_GLYPHS[base];
  if (ARIAL_BLACK_GLYPHS[base.toUpperCase()]) return ARIAL_BLACK_GLYPHS[base.toUpperCase()];
  return ARIAL_BLACK_GLYPHS[' '];
}

function measureLineEm(text, tracking) {
  let w = 0;
  const chars = Array.from(text);
  for (let i = 0; i < chars.length; i++) {
    const g = lookupGlyph(chars[i]);
    w += g.w;
    if (i < chars.length - 1) w += tracking;
  }
  return w;
}

function pointInPoly(px, py, poly) {
  let inside = false;
  for (let i = 0, j = poly.length - 1; i < poly.length; j = i++) {
    const xi = poly[i][0], yi = poly[i][1];
    const xj = poly[j][0], yj = poly[j][1];
    if (((yi > py) !== (yj > py)) && (px < ((xj - xi) * (py - yi)) / (yj - yi) + xi)) {
      inside = !inside;
    }
  }
  return inside;
}

function distToPolyEdges(px, py, poly) {
  let minD2 = Infinity;
  const n = poly.length;
  for (let i = 0; i < n; i++) {
    const a = poly[i], b = poly[(i + 1) % n];
    const dx = b[0] - a[0], dy = b[1] - a[1];
    const l2 = dx * dx + dy * dy;
    let t = l2 > 1e-12 ? ((px - a[0]) * dx + (py - a[1]) * dy) / l2 : 0;
    t = Math.max(0, Math.min(1, t));
    const qx = a[0] + t * dx, qy = a[1] + t * dy;
    const d2 = (px - qx) * (px - qx) + (py - qy) * (py - qy);
    if (d2 < minD2) minD2 = d2;
  }
  return Math.sqrt(minD2);
}

/**
 * Lay out multi-line Arial Black glyph shapes in bottom-face world XY coordinates.
 * Returns an array of watertight-ready shape descriptors:
 *   { outerCCW, outerCW, islandsCCW: [...], islandsCW: [...] }
 */
function layoutStampShapes(lines, opts) {
  const {
    centerX = 0,
    centerY = 0,
    maxWidthM = 4.2,
    maxHeightM = 1.4,
    lineWeights = [1.0, 0.48, 0.34],
    lineGapRatio = 0.34,
    tracking = 0.045,
    scaleMul = 1.0,
    cleanEps = 2e-4,
  } = opts;

  const cleanLines = lines.map(s => String(s || '').trim()).filter(Boolean);
  if (!cleanLines.length) return [];

  const weights = cleanLines.map((_, idx) =>
    lineWeights[idx] !== undefined ? lineWeights[idx] : lineWeights[lineWeights.length - 1]
  );
  const emWidths = cleanLines.map(t => measureLineEm(t, tracking));

  // Compute maximum base unit `emBase` so every line fits inside maxWidthM and the block fits inside maxHeightM
  const CAP_H = 0.72; // Arial Black cap height in em
  let emBase = Infinity;
  for (let i = 0; i < cleanLines.length; i++) {
    const w = emWidths[i] * weights[i];
    if (w > 1e-6) emBase = Math.min(emBase, maxWidthM / w);
  }
  let totalWeightH = 0;
  for (let i = 0; i < cleanLines.length; i++) {
    totalWeightH += weights[i] * CAP_H;
    if (i < cleanLines.length - 1) totalWeightH += weights[i] * lineGapRatio;
  }
  if (totalWeightH > 1e-6) {
    emBase = Math.min(emBase, maxHeightM / totalWeightH);
  }
  emBase *= scaleMul;
  if (!Number.isFinite(emBase) || emBase <= 1e-4) return [];

  // Compute vertical baseline Y for each line (line 0 on top = larger +Y, subsequent lines below = smaller Y)
  const totalBlockH = totalWeightH * emBase;
  let yCursorTop = centerY + totalBlockH / 2;
  const shapes = [];
  let shapeSerial = 0;

  for (let li = 0; li < cleanLines.length; li++) {
    const em = emBase * weights[li];
    const lineW = emWidths[li] * em;
    const yBaseline = yCursorTop - CAP_H * em;
    yCursorTop = yBaseline - (weights[li] * lineGapRatio * emBase);

    const chars = Array.from(cleanLines[li]);
    let uCursor = 0;

    for (let ci = 0; ci < chars.length; ci++) {
      const g = lookupGlyph(chars[ci]);
      if (g.s && g.s.length > 0) {
        for (const sh of g.s) {
          // Tiny deterministic Y offset (> weldEps = 1e-5, < 0.3 mm in 1:1) guarantees no two
          // glyph holes share identical Y coordinates during Eberly hole-bridging.
          const microY = (((shapeSerial * 7) % 19) - 9) * 3.1e-5;
          shapeSerial++;

          const mapPt = ([gx, gy]) => [
            centerX - (uCursor + gx * em - lineW / 2),
            yBaseline + gy * em + microY,
          ];

          const outerRaw = cleanRing(sh.o.map(mapPt), cleanEps);
          if (outerRaw.length < 3) continue;
          const outerCCW = ensureCCW(outerRaw);
          const outerCW = ensureCW(outerRaw);

          const islandsCCW = [];
          const islandsCW = [];
          if (sh.h && sh.h.length > 0) {
            for (const h of sh.h) {
              const hRaw = cleanRing(h.map(mapPt), cleanEps);
              if (hRaw.length < 3) continue;
              islandsCCW.push(ensureCCW(hRaw));
              islandsCW.push(ensureCW(hRaw));
            }
          }

          shapes.push({ outerCCW, outerCW, islandsCCW, islandsCW });
        }
      }
      uCursor += (g.w + tracking) * em;
    }
  }
  return shapes;
}

/**
 * Add a flat bottom cap at z = zBase (normal -Z) with a watertight negative-deboss text stamp
 * recessed upward to z = zBase + depthM.
 *
 * Guarantees 0 boundary edges and 0 non-manifold edges by stitching:
 *   1. Main bottom cap at z = zBase with all glyph outer contours cut out as holes (normal -Z).
 *   2. Bottom caps of inner letter islands (O, P, A, 0, 8, ...) at z = zBase (normal -Z).
 *   3. Recessed letter roofs at z = zBase + depthM (with island cutouts, normal -Z).
 *   4. Vertical recess side walls (zBase -> zBase + depthM) along every glyph outer & island edge.
 */
export function addBottomCapWithStamp(meshBuilder, outerRing, opts = {}) {
  const outer = ensureCCW(outerRing);
  const zBase = opts.zBase ?? 0;
  const depthM = opts.depthM ?? 0;
  const lines = opts.lines || [];

  if (!lines.length || depthM <= 1e-5) {
    meshBuilder.addHorizontalCap(outer, [], zBase, false);
    return;
  }

  // Auto-compute default center from outerRing bbox if omitted
  let minX = Infinity, maxX = -Infinity, minY = Infinity, maxY = -Infinity;
  for (const [x, y] of outer) {
    if (x < minX) minX = x;
    if (x > maxX) maxX = x;
    if (y < minY) minY = y;
    if (y > maxY) maxY = y;
  }
  const resolvedOpts = {
    centerX: (minX + maxX) / 2,
    centerY: (minY + maxY) / 2,
    maxWidthM: (maxX - minX) * 0.68,
    maxHeightM: (maxY - minY) * 0.45,
    marginM: 0.12,
    ...opts,
  };

  // Auto-shrink slightly if any glyph vertex would get too close to or outside the base perimeter,
  // and guard against rare horizontal bridge-ray vertex coincidences in earcut hole splicing.
  const countCapBoundary = (ring, holesCW) => {
    const testMb = new MeshBuilder(meshBuilder.eps || 1e-5);
    testMb.addHorizontalCap(ring, holesCW, zBase, false);
    const deg = new Map();
    for (const [i0, i1, i2] of testMb.faces) {
      for (const [u, v] of [[i0, i1], [i1, i2], [i2, i0]]) {
        const k = u < v ? `${u}_${v}` : `${v}_${u}`;
        deg.set(k, (deg.get(k) || 0) + 1);
      }
    }
    let actualBnd = 0;
    for (const c of deg.values()) {
      if (c === 1) actualBnd++;
      else if (c !== 2) return -1;
    }
    return actualBnd;
  };
  const baseOuterBnd = countCapBoundary(outer, []);
  const verifyCapHoles = (outerRing, holesCW) => {
    if (baseOuterBnd <= 0) return false;
    let expectedBnd = baseOuterBnd;
    for (const h of holesCW) expectedBnd += h.length;
    const actualBnd = countCapBoundary(outerRing, holesCW);
    return actualBnd === expectedBnd;
  };

  let shapes = [];
  const yNudges = [0, -0.023, +0.029, -0.053, +0.061, -0.097];
  for (const dy of yNudges) {
    let scaleMul = 1.0;
    let candidate = [];
    for (let attempt = 0; attempt < 8; attempt++) {
      candidate = layoutStampShapes(lines, { ...resolvedOpts, centerY: resolvedOpts.centerY + dy, scaleMul });
      let ok = true;
      for (const sh of candidate) {
        for (const [x, y] of sh.outerCCW) {
          if (!pointInPoly(x, y, outer) || distToPolyEdges(x, y, outer) < resolvedOpts.marginM) {
            ok = false;
            break;
          }
        }
        if (!ok) break;
      }
      if (ok) break;
      scaleMul *= 0.88;
    }
    if (candidate.length && verifyCapHoles(outer, candidate.map(sh => sh.outerCW))) {
      shapes = candidate;
      break;
    }
  }

  if (!shapes.length) {
    meshBuilder.addHorizontalCap(outer, [], zBase, false);
    return;
  }

  const zRecess = zBase + depthM;

  // 1. Main bottom cap at z = zBase with all glyph outer contours as CW holes (normal -Z)
  const allOuterHolesCW = shapes.map(sh => sh.outerCW);
  meshBuilder.addHorizontalCap(outer, allOuterHolesCW, zBase, false);

  // 2–4. For each glyph shape: island bottom caps, recessed letter ceiling, and vertical side walls
  for (const sh of shapes) {
    // 2. Inner island bottom faces stay flush at z = zBase (normal -Z)
    for (const islCCW of sh.islandsCCW) {
      meshBuilder.addHorizontalCap(islCCW, [], zBase, false);
    }

    // 3. Recessed letter ceiling at z = zRecess (normal -Z)
    meshBuilder.addHorizontalCap(sh.outerCCW, sh.islandsCW, zRecess, false);

    // 4a. Outer recess vertical walls (CW hole orientation -> normal points INTO glyph cavity)
    const oCW = sh.outerCW;
    for (let i = 0; i < oCW.length; i++) {
      meshBuilder.addVerticalWall(oCW[i], oCW[(i + 1) % oCW.length], zBase, zRecess);
    }

    // 4b. Island vertical walls (CCW pillar orientation -> normal points OUT of island into cavity)
    for (const islCCW of sh.islandsCCW) {
      for (let i = 0; i < islCCW.length; i++) {
        meshBuilder.addVerticalWall(islCCW[i], islCCW[(i + 1) % islCCW.length], zBase, zRecess);
      }
    }
  }
}

/**
 * Replace a vertical wall quad (p0 -> p1 in CCW outer ring order, z0 -> z1) with a
 * watertight negative-debossed text panel recessed inward by depthM.
 * Falls back to plain addVerticalWall if text does not fit.
 */
export function addDebossedWallText(meshBuilder, p0, p1, z0, z1, text, opts = {}) {
  const dx = p1[0] - p0[0], dy = p1[1] - p0[1];
  const len = Math.hypot(dx, dy);
  const h = z1 - z0;
  const depthM = opts.depthM ?? 0.05;
  if (len < 0.2 || h < 0.2 || !text || depthM <= 1e-5) {
    meshBuilder.addVerticalWall(p0, p1, z0, z1);
    return;
  }
  const dirU = [dx / len, dy / len];
  const nOut = [dirU[1], -dirU[0]];

  const tmp = new MeshBuilder(meshBuilder.eps || 1e-5);
  const rect = [[0, z0], [len, z0], [len, z1], [0, z1]];
  addBottomCapWithStamp(tmp, rect, {
    zBase: 0,
    depthM,
    lines: [String(text)],
    centerX: opts.centerU !== undefined ? (len - opts.centerU) : len / 2,
    centerY: (z0 + z1) / 2,
    maxWidthM: opts.maxWidthM ?? len * 0.86,
    maxHeightM: opts.maxHeightM ?? h * 0.62,
    lineWeights: [1.0],
    marginM: opts.marginM ?? Math.min(0.08, h * 0.12),
    tracking: opts.tracking ?? 0.04,
  });

  // Orientation-preserving transform from tmp (x, y, z) -> world (X, Y, Z)
  const vMap = new Array(tmp.verts.length);
  for (let i = 0; i < tmp.verts.length; i++) {
    const [tx, ty, tz] = tmp.verts[i];
    const u = len - tx;
    vMap[i] = meshBuilder.addVertex(
      p0[0] + dirU[0] * u - nOut[0] * tz,
      p0[1] + dirU[1] * u - nOut[1] * tz,
      ty
    );
  }
  for (const [i0, i1, i2] of tmp.faces) {
    meshBuilder.addTri(vMap[i0], vMap[i1], vMap[i2]);
  }
}
