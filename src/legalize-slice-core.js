// legalize-slice-core.js — Generic Exact Analytical Half-Space Watertight LEČO Slicer (Mode 2).
// Part of leco-core (shared between ŘOP2STL and STL2LEČO).
// Exact analytical half-space watertight mesh slicer with staggered running-bond vertical cuts
// and real LEČO interlocking joints (Ø 5.00 × 1.75 mm studs + Ø 5.20 × 2.10 mm blind sockets).

import {
  MeshBuilder, signedArea, ensureCCW, ensureCW, triangulatePolygon,
} from './polygon-ops.js?v=LATEST';
import {
  findConeLogoPlacement, extrudeConeLogoRecesses, CONE_LOGO_DEPTH,
} from './cone-logo.js?v=LATEST';
import { meshToBinarySTL } from './stl-exporter.js?v=LATEST';
import {
  LEGO_BRICK_PITCH, LEGO_PLATE_H, LEGO_STUD_R, LEGO_STUD_H, LEGO_SOCK_R, LEGO_SOCK_H, LEGO_SLOPE_SOCK_H, LEGO_STUD_SEGS,
  normalizeLegoFit, buildZipArchive,
} from './legalize-core.js?v=LATEST';
import {
  getLoadedManifold, triangulateWithManifold, cleanUnionMeshCsg,
  booleanFuseStudsCsg, booleanCarveBlindSocketsCsg, booleanUnionMeshesCsg,
} from './csg-manifold.js?v=LATEST';

// Active Manifold WASM handle scoped to the current `sliceModelIntoLegoPieces` invocation.
let _activeCsg = null;

// ============================================================================
// 1. 2D GEOMETRY & VERTICAL SOLIDITY HELPERS
// ============================================================================
function pointInPoly2D(px, py, poly) {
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

function distToPolyEdges2D(px, py, poly) {
  let minD2 = Infinity;
  for (let i = 0, n = poly.length; i < n; i++) {
    const a = poly[i], b = poly[(i + 1) % n];
    const dx = b[0] - a[0], dy = b[1] - a[1];
    const l2 = dx * dx + dy * dy;
    let t = l2 > 1e-12 ? ((px - a[0]) * dx + (py - a[1]) * dy) / l2 : 0;
    if (t < 0) t = 0; else if (t > 1) t = 1;
    const qx = a[0] + t * dx, qy = a[1] + t * dy;
    const d2 = (px - qx) * (px - qx) + (py - qy) * (py - qy);
    if (d2 < minD2) minD2 = d2;
  }
  return Math.sqrt(minD2);
}

function circleRing(cx, cy, r, segs) {
  const pts = [];
  for (let k = 0; k < segs; k++) {
    const a = (2 * Math.PI * k) / segs;
    pts.push([cx + r * Math.cos(a), cy + r * Math.sin(a)]);
  }
  return pts;
}

function buildVerticalRayIndex(mb, minX, minY, cellSize, nx, ny) {
  const cells = new Array(nx * ny);
  const tris = [];
  const verts = mb.verts;
  for (let i = 0; i < mb.faces.length; i++) {
    const [ia, ib, ic] = mb.faces[i];
    const a = verts[ia], b = verts[ib], c = verts[ic];
    const area2 = (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]);
    if (Math.abs(area2) < 1e-8) continue;
    const o = tris.length;
    tris.push(a[0], a[1], a[2], b[0], b[1], b[2], c[0], c[1], c[2], 1 / area2);
    const ix0 = Math.max(0, Math.floor((Math.min(a[0], b[0], c[0]) - minX) / cellSize));
    const ix1 = Math.min(nx - 1, Math.floor((Math.max(a[0], b[0], c[0]) - minX) / cellSize));
    const iy0 = Math.max(0, Math.floor((Math.min(a[1], b[1], c[1]) - minY) / cellSize));
    const iy1 = Math.min(ny - 1, Math.floor((Math.max(a[1], b[1], c[1]) - minY) / cellSize));
    for (let iy = iy0; iy <= iy1; iy++) {
      for (let ix = ix0; ix <= ix1; ix++) {
        const ci = iy * nx + ix;
        if (!cells[ci]) cells[ci] = [o];
        else cells[ci].push(o);
      }
    }
  }
  return { tris, cells, minX, minY, cellSize, nx, ny };
}

function verticalRayHits(idx, px, py) {
  const ix = Math.floor((px - idx.minX) / idx.cellSize);
  const iy = Math.floor((py - idx.minY) / idx.cellSize);
  if (ix < 0 || iy < 0 || ix >= idx.nx || iy >= idx.ny) return null;
  const bucket = idx.cells[iy * idx.nx + ix];
  if (!bucket) return null;
  const tris = idx.tris;
  const qx = px + 1.37e-4, qy = py + 2.11e-4;
  const raw = [];
  for (let k = 0; k < bucket.length; k++) {
    const o = bucket[k];
    const ax = tris[o], ay = tris[o + 1], az = tris[o + 2];
    const bx = tris[o + 3], by = tris[o + 4], bz = tris[o + 5];
    const cx = tris[o + 6], cy = tris[o + 7], cz = tris[o + 8];
    const invA = tris[o + 9];
    const u = ((by - cy) * (qx - cx) + (cx - bx) * (qy - cy)) * invA;
    if (u < 0 || u > 1) continue;
    const v = ((cy - ay) * (qx - cx) + (ax - cx) * (qy - cy)) * invA;
    if (v < 0 || u + v > 1) continue;
    const z = u * az + v * bz + (1 - u - v) * cz;
    // invA > 0 (+Z normal) exits solid (-1); invA < 0 (-Z normal) enters solid (+1)
    raw.push({ z, delta: invA > 0 ? -1 : +1 });
  }
  if (!raw.length) return null;
  raw.sort((a, b) => a.z - b.z);
  const hits = [];
  let depth = 0;
  for (let i = 0; i < raw.length; i++) {
    const prev = depth;
    depth = Math.max(0, depth + raw[i].delta);
    if ((prev === 0 && depth > 0) || (prev > 0 && depth === 0)) {
      hits.push(raw[i].z);
    }
  }
  return hits.length ? hits : null;
}

function isContinuouslySolidZ(idx, px, py, zLow, zHigh) {
  const hits = verticalRayHits(idx, px, py);
  if (!hits) return false;
  let inside = false;
  for (let i = 0; i < hits.length; i++) {
    const h = hits[i];
    if (h <= zLow) inside = !inside;
    else if (h < zHigh) return false;
    else break;
  }
  return inside;
}

/**
 * Validate LEGO stud/socket centers on a horizontal seam `zCut` between lower shell `rayBot`
 * (solid from zLowBot..zSeamBot) and upper shell `rayTop` (solid from zSeamTop..zHighTop).
 * Combines:
 *   1. Exact 8.0 mm global LEGO grid points (real LEGO compatibility!).
 *   2. Fine 2.0 mm centerline fallback for thin walls (e.g. 10.4 mm rear wall at 1:48) that fall between 8 mm grid lines!
 */
function validateSeamJointPoints(
  rayBot, zLowBot, zSeamBot,
  rayTop, zSeamTop, zHighTop,
  bbox, originX, originY,
  { thinDenseCore = false, avoidXCuts = [], avoidYCuts = [], minCutMargin = 3.15, studR = LEGO_STUD_R, sockR = LEGO_SOCK_R } = {}
) {
  const maxJointR = Math.max(studR, sockR);
  const rChk = maxJointR + 0.36; // probe ring around widest joint (stud or socket; fits >= 5.95 mm walls!)
  const probeOffsets = [
    [0, 0],
    [+rChk, 0], [-rChk, 0], [0, +rChk], [0, -rChk],
    [+rChk * 0.72, +rChk * 0.72], [-rChk * 0.72, +rChk * 0.72],
    [+rChk * 0.72, -rChk * 0.72], [-rChk * 0.72, -rChk * 0.72],
  ];

  const isCutSafe = (gx, gy) => {
    for (let i = 0; i < avoidXCuts.length; i++) {
      if (Math.abs(gx - avoidXCuts[i]) < minCutMargin) return false;
    }
    for (let i = 0; i < avoidYCuts.length; i++) {
      if (Math.abs(gy - avoidYCuts[i]) < minCutMargin) return false;
    }
    return true;
  };

  const isSolidPair = (gx, gy) => {
    if (!isCutSafe(gx, gy)) return false;
    for (let k = 0; k < probeOffsets.length; k++) {
      const px = gx + probeOffsets[k][0];
      const py = gy + probeOffsets[k][1];
      if (!isContinuouslySolidZ(rayBot, px, py, zLowBot, zSeamBot)) return false;
      if (!isContinuouslySolidZ(rayTop, px, py, zSeamTop, zHighTop)) return false;
    }
    return true;
  };

  // Pass 1: Standard 8.0 mm LEGO grid
  const ix0 = Math.floor((bbox.minX - originX) / LEGO_BRICK_PITCH);
  const ix1 = Math.ceil((bbox.maxX - originX) / LEGO_BRICK_PITCH);
  const iy0 = Math.floor((bbox.minY - originY) / LEGO_BRICK_PITCH);
  const iy1 = Math.ceil((bbox.maxY - originY) / LEGO_BRICK_PITCH);

  const solidSet = new Set();
  const rawGrid = [];
  for (let iy = iy0; iy <= iy1; iy++) {
    for (let ix = ix0; ix <= ix1; ix++) {
      const gx = originX + (ix + 0.5) * LEGO_BRICK_PITCH;
      const gy = originY + (iy + 0.5) * LEGO_BRICK_PITCH;
      if (isSolidPair(gx, gy)) {
        solidSet.add(`${ix}_${iy}`);
        rawGrid.push([ix, iy, gx, gy]);
      }
    }
  }

  let pts;
  if (!thinDenseCore || rawGrid.length <= 120) {
    pts = rawGrid.map(r => [r[2], r[3]]);
  } else {
    pts = [];
    for (const [ix, iy, gx, gy] of rawGrid) {
      const isInterior = solidSet.has(`${ix - 1}_${iy}`) && solidSet.has(`${ix + 1}_${iy}`) &&
        solidSet.has(`${ix}_${iy - 1}`) && solidSet.has(`${ix}_${iy + 1}`);
      if (!isInterior || ((ix + iy) & 1) === 0) pts.push([gx, gy]);
    }
  }

  // Pass 2: Fast O(1)-hashed thin-wall centerline supplement (0.9 mm step) — fills thin walls/piers
  // (e.g. 6.25..10.4 mm partition walls at 1:48) that fell between 8.0 mm grid lines, keeping >= 7.6 mm spacing
  // between thin-wall points AND >= 10.8 mm clearance from Pass 1 (8mm LEGO grid) so symmetric thick slabs stay purely on-grid!
  {
    const pass1Pts = pts.slice();
    const minSepPass1Sq = 10.8 * 10.8;
    const isNearPass1 = (x, y) => {
      for (let i = 0; i < pass1Pts.length; i++) {
        const dx = x - pass1Pts[i][0], dy = y - pass1Pts[i][1];
        if (dx * dx + dy * dy < minSepPass1Sq) return true;
      }
      return false;
    };
    const minSep = 7.6;
    const minSep2 = minSep * minSep;
    const hashCell = new Map();
    const hKey = (cx, cy) => `${cx}_${cy}`;
    const addHash = (x, y) => {
      const k = hKey(Math.floor(x / minSep), Math.floor(y / minSep));
      if (!hashCell.has(k)) hashCell.set(k, []);
      hashCell.get(k).push([x, y]);
    };
    const isNearExisting = (x, y) => {
      const cx = Math.floor(x / minSep), cy = Math.floor(y / minSep);
      for (let dy = -1; dy <= 1; dy++) {
        for (let dx = -1; dx <= 1; dx++) {
          const list = hashCell.get(hKey(cx + dx, cy + dy));
          if (!list) continue;
          for (let i = 0; i < list.length; i++) {
            const rx = x - list[i][0], ry = y - list[i][1];
            if (rx * rx + ry * ry < minSep2) return true;
          }
        }
      }
      return false;
    };
    for (let i = 0; i < pts.length; i++) addHash(pts[i][0], pts[i][1]);

    const step = 0.9;
    for (let gy = bbox.minY + 3.0; gy <= bbox.maxY - 3.0; gy += step) {
      for (let gx = bbox.minX + 3.0; gx <= bbox.maxX - 3.0; gx += step) {
        if (isNearPass1(gx, gy) || isNearExisting(gx, gy)) continue;
        if (isSolidPair(gx, gy)) {
          // Center locally across thin wall width in X and Y so joint sits right on the wall medial axis!
          let cx = gx, cy = gy;
          let xLo = gx, xHi = gx;
          while (xLo - 0.25 >= gx - 2.5 && isSolidPair(xLo - 0.25, cy)) xLo -= 0.25;
          while (xHi + 0.25 <= gx + 2.5 && isSolidPair(xHi + 0.25, cy)) xHi += 0.25;
          cx = 0.5 * (xLo + xHi);
          let yLo = gy, yHi = gy;
          while (yLo - 0.25 >= gy - 2.5 && isSolidPair(cx, yLo - 0.25)) yLo -= 0.25;
          while (yHi + 0.25 <= gy + 2.5 && isSolidPair(cx, yHi + 0.25)) yHi += 0.25;
          cy = 0.5 * (yLo + yHi);
          if (!isNearPass1(cx, cy) && !isNearExisting(cx, cy) && isSolidPair(cx, cy)) {
            pts.push([cx, cy]);
            addHash(cx, cy);
          } else {
            pts.push([gx, gy]);
            addHash(gx, gy);
          }
        }
      }
    }
  }

  return pts;
}

// ============================================================================
// 2. COLLINEAR-SAFE WATERTIGHT CAP TRIANGULATOR & HALF-SPACE MESH CLIPPER
// ============================================================================
function projectToPlane2D(p, axis) {
  if (axis === 2) return [p[0], p[1]];
  if (axis === 0) return [p[1], p[2]];
  return [p[2], p[0]];
}

function unprojectFromPlane2D(u, v, axis, val) {
  if (axis === 2) return [u, v, val];
  if (axis === 0) return [val, u, v];
  return [v, val, u];
}

/**
 * Chain directed boundary segments `[vidA, vidB]` (exact integer vertex IDs in `verts3D`)
 * into exact simple closed 2D loops of `[u, v, vid]`.
 * Topological integer chaining guarantees 0 floating-point hash splits and 100% loop closure!
 */
function stitchDirectedLoopsById(segIds, verts3D, axis) {
  const edgeCounts = new Map(); // "ka|kb" -> count
  for (let i = 0; i < segIds.length; i++) {
    const [ka, kb] = segIds[i];
    if (ka === kb) continue;
    const revKey = `${kb}|${ka}`;
    if (edgeCounts.get(revKey) > 0) {
      edgeCounts.set(revKey, edgeCounts.get(revKey) - 1);
    } else {
      const fwdKey = `${ka}|${kb}`;
      edgeCounts.set(fwdKey, (edgeCounts.get(fwdKey) || 0) + 1);
    }
  }

  const outMap = new Map();
  for (const [ek, cnt] of edgeCounts.entries()) {
    if (cnt <= 0) continue;
    const sep = ek.indexOf('|');
    const ka = Number(ek.slice(0, sep));
    const kb = Number(ek.slice(sep + 1));
    if (!outMap.has(ka)) outMap.set(ka, []);
    for (let c = 0; c < cnt; c++) outMap.get(ka).push({ to: kb, used: false });
  }

  const pt2 = (vid) => {
    const uv = projectToPlane2D(verts3D[vid], axis);
    return [uv[0], uv[1], vid];
  };

  const loops = [];
  for (const [startK, edges] of outMap.entries()) {
    for (const firstEdge of edges) {
      if (firstEdge.used) continue;
      firstEdge.used = true;
      const loop = [pt2(startK)];
      let prevK = startK;
      let currK = firstEdge.to;
      let guard = segIds.length + 32;

      while (currK !== startK && guard-- > 0) {
        const currPt = pt2(currK);
        loop.push(currPt);
        const nextList = outMap.get(currK);
        if (!nextList) break;

        const avail = nextList.filter(e => !e.used);
        if (!avail.length) break;
        let chosen = avail[0];
        if (avail.length > 1) {
          const prevPt = pt2(prevK);
          const inAng = Math.atan2(prevPt[1] - currPt[1], prevPt[0] - currPt[0]);
          let bestTurn = Infinity;
          for (const e of avail) {
            const np = pt2(e.to);
            let turn = Math.atan2(np[1] - currPt[1], np[0] - currPt[0]) - inAng;
            while (turn <= 0) turn += 2 * Math.PI;
            if (turn < bestTurn) { bestTurn = turn; chosen = e; }
          }
        }
        chosen.used = true;
        prevK = currK;
        currK = chosen.to;
      }

      if (currK === startK && loop.length >= 3) {
        loops.push(loop);
      }
    }
  }
  return loops;
}

function buildPolygonHierarchy(loops, keepPositive) {
  const items = loops
    .map(pts => {
      const area = signedArea(pts);
      return {
        pts,
        area,
        absArea: Math.abs(area),
        // True topological orientation directly from outward side-triangle normals!
        // Works cleanly even when multiple watertight sub-shells overlap (e.g. embrasure frames, roof pins)!
        isOuter: keepPositive ? (area < 0) : (area > 0),
      };
    })
    .filter(it => it.absArea > 1e-4);

  const outers = items.filter(it => it.isOuter).sort((a, b) => b.absArea - a.absArea);
  const holes  = items.filter(it => !it.isOuter);

  const groups = outers.map(it => ({
    outerCCW: ensureCCW(it.pts),
    absArea: it.absArea,
    holesCW: [],
  }));

  // Attach each true hole to the smallest enclosing outer contour
  for (const h of holes) {
    const testPt = h.pts[0];
    let bestG = null;
    for (let i = groups.length - 1; i >= 0; i--) {
      if (groups[i].absArea > h.absArea && pointInPoly2D(testPt[0], testPt[1], groups[i].outerCCW)) {
        bestG = groups[i];
        break;
      }
    }
    if (bestG) bestG.holesCW.push(ensureCW(h.pts));
  }
  return groups;
}

/**
 * Collapse strictly collinear intermediate vertices along straight boundary edges of a 2D ring
 * (preserving optional 3rd element `vid` on every vertex!), returning `{ clean, chains }`.
 */
function collapseCollinearRing(ring, epsDist = 1e-5) {
  const pts = [];
  for (let i = 0; i < ring.length; i++) {
    const p = ring[i];
    const prev = pts.length ? pts[pts.length - 1] : null;
    if (!prev || (prev[2] !== undefined && p[2] !== undefined ? prev[2] !== p[2] : Math.hypot(p[0] - prev[0], p[1] - prev[1]) > 1e-6)) {
      pts.push(p);
    }
  }
  while (pts.length > 1 && (pts[0][2] !== undefined && pts[pts.length - 1][2] !== undefined ? pts[0][2] === pts[pts.length - 1][2] : Math.hypot(pts[0][0] - pts[pts.length - 1][0], pts[0][1] - pts[pts.length - 1][1]) <= 1e-6)) {
    pts.pop();
  }
  if (pts.length <= 3) return { clean: pts, chains: [] };

  const n = pts.length;
  const isLocalStraight = (i) => {
    const a = pts[(i - 1 + n) % n], b = pts[i], c = pts[(i + 1) % n];
    const acx = c[0] - a[0], acy = c[1] - a[1], acLen = Math.hypot(acx, acy);
    if (acLen < 1e-9) return true;
    const perp = Math.abs((b[0] - a[0]) * acy - (b[1] - a[1]) * acx) / acLen;
    if (perp > epsDist) return false;
    const dot = (b[0] - a[0]) * acx + (b[1] - a[1]) * acy;
    return dot > 1e-8 && dot < acLen * acLen - 1e-8;
  };

  let startIdx = 0;
  for (let i = 0; i < n; i++) {
    if (!isLocalStraight(i)) { startIdx = i; break; }
  }

  const ordered = [];
  for (let k = 0; k < n; k++) ordered.push(pts[(startIdx + k) % n]);

  const cornerIdxs = [0];
  let anchor = 0;
  while (anchor < n) {
    let end = anchor + 1;
    while (end + 1 <= n) {
      const candEnd = end + 1;
      const remainingPossible = cornerIdxs.length + (n - candEnd);
      if (candEnd === n && cornerIdxs.length < 3) break;
      if (candEnd < n && remainingPossible < 2) break;
      const a = ordered[anchor];
      const c = ordered[candEnd % n];
      const acx = c[0] - a[0], acy = c[1] - a[1], acLen = Math.hypot(acx, acy);
      if (acLen < 1e-9) break;
      let ok = true;
      let prevDot = 0;
      for (let m = anchor + 1; m < candEnd; m++) {
        const b = ordered[m];
        const abx = b[0] - a[0], aby = b[1] - a[1];
        const perp = Math.abs(abx * acy - aby * acx) / acLen;
        if (perp > epsDist) { ok = false; break; }
        const dot = abx * acx + aby * acy;
        if (dot <= prevDot + 1e-9 || dot >= acLen * acLen - 1e-9) { ok = false; break; }
        prevDot = dot;
      }
      if (!ok) break;
      end = candEnd;
      if (candEnd === n) break;
    }
    if (end >= n) break;
    cornerIdxs.push(end);
    anchor = end;
  }

  if (cornerIdxs.length < 3 || cornerIdxs.length === n) return { clean: pts, chains: [] };

  const clean = cornerIdxs.map(i => ordered[i]);
  const chains = [];
  for (let ci = 0; ci < cornerIdxs.length; ci++) {
    const i0 = cornerIdxs[ci];
    const i1 = ci + 1 < cornerIdxs.length ? cornerIdxs[ci + 1] : n;
    const mids = [];
    for (let k = i0 + 1; k < i1; k++) mids.push(ordered[k]);
    if (mids.length > 0) {
      chains.push({ from: ordered[i0], to: ordered[i1 % n], mids });
    }
  }
  return { clean, chains };
}

/**
 * Watertight 2D polygon-with-holes triangulator preserving EVERY collinear boundary vertex
 * AND returning exact `vid` tags when present on input vertices!
 */
function triangulateCapWatertight(outerCCW, holesCW = []) {
  const outRes = collapseCollinearRing(ensureCCW(outerCCW));
  const allChains = [...outRes.chains];
  const cleanHoles = [];
  for (const h of holesCW) {
    const hRes = collapseCollinearRing(ensureCW(h));
    cleanHoles.push(hRes.clean);
    for (const ch of hRes.chains) allChains.push(ch);
  }

  // Track exact original vertex records (including optional `vid` tag!).
  // Prefer C++/WASM sweep-line triangulation (~11x faster with holes) when Manifold is loaded.
  const wasmTri = _activeCsg ? triangulateWithManifold(_activeCsg, outRes.clean, cleanHoles) : null;
  const { points, triangles } = wasmTri || triangulatePolygon(outRes.clean, cleanHoles);
  // Recover `vid` tags by order: triangulatePolygon emits outRes.clean first, then holes sorted by maxX!
  // Map by exact coordinate string from the cleaned input rings (guaranteed exact float match!)
  const vidByExact = new Map();
  const regRing = (r) => {
    for (let i = 0; i < r.length; i++) {
      if (r[i][2] !== undefined) vidByExact.set(`${r[i][0]},${r[i][1]}`, r[i][2]);
    }
  };
  regRing(outRes.clean);
  for (const h of cleanHoles) regRing(h);

  const taggedPts = points.map(([u, v]) => {
    const vid = vidByExact.get(`${u},${v}`);
    return vid !== undefined ? [u, v, vid] : [u, v];
  });

  if (!allChains.length) return { points: taggedPts, triangles };

  const idxByExact = new Map();
  for (let i = 0; i < taggedPts.length; i++) {
    const k = `${taggedPts[i][0]},${taggedPts[i][1]}`;
    if (!idxByExact.has(k)) idxByExact.set(k, i);
  }

  let tris = triangles.slice();
  for (const ch of allChains) {
    const uIdx = idxByExact.get(`${ch.from[0]},${ch.from[1]}`);
    const vIdx = idxByExact.get(`${ch.to[0]},${ch.to[1]}`);
    if (uIdx === undefined || vIdx === undefined) continue;

    const midIdxs = ch.mids.map(m => {
      const idx = taggedPts.length;
      taggedPts.push(m[2] !== undefined ? [m[0], m[1], m[2]] : [m[0], m[1]]);
      idxByExact.set(`${m[0]},${m[1]}`, idx);
      return idx;
    });

    const nextTris = [];
    let expanded = false;
    for (let t = 0; t < tris.length; t++) {
      const [a, b, c] = tris[t];
      let opp = -1;
      if (!expanded) {
        if (a === uIdx && b === vIdx) opp = c;
        else if (b === uIdx && c === vIdx) opp = a;
        else if (c === uIdx && a === vIdx) opp = b;
      }
      if (opp !== -1) {
        expanded = true;
        const seq = [uIdx, ...midIdxs, vIdx];
        for (let s = 0; s < seq.length - 1; s++) {
          nextTris.push([seq[s], seq[s + 1], opp]);
        }
      } else {
        nextTris.push(tris[t]);
      }
    }
    tris = nextTris;
  }

  return { points: taggedPts, triangles: tris };
}

function safePlaneValue(mb, axis, val) {
  let v = val;
  for (let step = 0; step < 60; step++) {
    let hit = false;
    for (let i = 0; i < mb.verts.length; i++) {
      if (Math.abs(mb.verts[i][axis] - v) < 2.2e-4) { hit = true; break; }
    }
    if (!hit) return v;
    v = val + (step % 2 === 0 ? 1 : -1) * Math.ceil((step + 1) / 2) * 0.013;
  }
  return v;
}

function computeTriComponents(mb) {
  const nV = mb.verts.length;
  const par = new Int32Array(nV);
  for (let i = 0; i < nV; i++) par[i] = i;
  const find = (x) => { while (par[x] !== x) { par[x] = par[par[x]]; x = par[x]; } return x; };
  for (let i = 0; i < mb.faces.length; i++) {
    const [a, b, c] = mb.faces[i];
    const ra = find(a), rb = find(b);
    if (ra !== rb) par[ra] = rb;
    const rc = find(c), ra2 = find(a);
    if (ra2 !== rc) par[ra2] = rc;
  }
  const faceComp = new Int32Array(mb.faces.length);
  for (let i = 0; i < mb.faces.length; i++) faceComp[i] = find(mb.faces[i][0]);
  return faceComp;
}

/**
 * Clip a closed watertight MeshBuilder (in mm) by axis-aligned plane `p[axis] = val`.
 * Groups cut segments by connected component ID so nested sub-shells (e.g. embrasure steel frames
 * overlapping concrete apertures) NEVER interfere during loop reconstruction or triangulation!
 * Returns `{ mesh, studCount, jointPts }` where `mesh` is 100% watertight 2-manifold (bnd=0, nm=0).
 */
export function clipMeshByPlane(mb, axis, rawVal, keepPositive, zJointOpts = null) {
  if (!mb || !mb.faces.length) return { mesh: new MeshBuilder(1e-4), studCount: 0, jointPts: [] };

  const val = safePlaneValue(mb, axis, rawVal);
  const out = new MeshBuilder(1e-4);
  const faceComp = computeTriComponents(mb);
  const cutSegsByComp = new Map();
  const verts = mb.verts;
  const sgn = keepPositive ? 1 : -1;

  const keptMap = new Int32Array(verts.length).fill(-1);
  const getKeptVert = (origIdx) => {
    let ni = keptMap[origIdx];
    if (ni !== -1) return ni;
    const p = verts[origIdx];
    ni = out.verts.length;
    out.verts.push([p[0], p[1], p[2]]);
    keptMap[origIdx] = ni;
    return ni;
  };

  // Canonical edge intersection cache keyed by undirected {min(ia,ib), max(ia,ib)}!
  const edgeCache = new Map();
  const interpEdgeVert = (ia, ib, dA, dB) => {
    const ek = ia < ib ? `${ia}_${ib}` : `${ib}_${ia}`;
    let ni = edgeCache.get(ek);
    if (ni !== undefined) return ni;
    const a = verts[ia], b = verts[ib];
    const t = dA / (dA - dB);
    const p = [
      a[0] + t * (b[0] - a[0]),
      a[1] + t * (b[1] - a[1]),
      a[2] + t * (b[2] - a[2]),
    ];
    p[axis] = val;
    ni = out.verts.length;
    out.verts.push(p);
    edgeCache.set(ek, ni);
    return ni;
  };

  const pushCutSeg = (cid, va, vb) => {
    let list = cutSegsByComp.get(cid);
    if (!list) { list = []; cutSegsByComp.set(cid, list); }
    list.push([va, vb]);
  };

  for (let i = 0; i < mb.faces.length; i++) {
    const [ia, ib, ic] = mb.faces[i];
    const A = verts[ia], B = verts[ib], C = verts[ic];
    const dA = sgn * (A[axis] - val);
    const dB = sgn * (B[axis] - val);
    const dC = sgn * (C[axis] - val);
    const inA = dA > 0, inB = dB > 0, inC = dC > 0;
    const count = (inA ? 1 : 0) + (inB ? 1 : 0) + (inC ? 1 : 0);

    if (count === 0) continue;
    if (count === 3) {
      out.faces.push([getKeptVert(ia), getKeptVert(ib), getKeptVert(ic)]);
      continue;
    }

    const cid = faceComp[i];
    let i0, i1, i2, d0, d1, d2;
    if (count === 1) {
      if (inA) { i0 = ia; i1 = ib; i2 = ic; d0 = dA; d1 = dB; d2 = dC; }
      else if (inB) { i0 = ib; i1 = ic; i2 = ia; d0 = dB; d1 = dC; d2 = dA; }
      else { i0 = ic; i1 = ia; i2 = ib; d0 = dC; d1 = dA; d2 = dB; }
      const v0 = getKeptVert(i0);
      const v01 = interpEdgeVert(i0, i1, d0, d1);
      const v20 = interpEdgeVert(i2, i0, d2, d0);
      out.faces.push([v0, v01, v20]);
      pushCutSeg(cid, v20, v01);
    } else {
      if (!inC) { i0 = ia; i1 = ib; i2 = ic; d0 = dA; d1 = dB; d2 = dC; }
      else if (!inA) { i0 = ib; i1 = ic; i2 = ia; d0 = dB; d1 = dC; d2 = dA; }
      else { i0 = ic; i1 = ia; i2 = ib; d0 = dC; d1 = dA; d2 = dB; }
      const v0 = getKeptVert(i0);
      const v1 = getKeptVert(i1);
      const v12 = interpEdgeVert(i1, i2, d1, d2);
      const v20 = interpEdgeVert(i2, i0, d2, d0);
      out.faces.push([v0, v1, v12]);
      out.faces.push([v0, v12, v20]);
      pushCutSeg(cid, v20, v12);
    }
  }

  let studCount = 0;
  const placedJoints = [];
  const placedKeys = new Set();
  if (cutSegsByComp.size > 0) {
    const flipWinding = keepPositive;
    const emitCap = (outerCCW, allHolesCW) => {
      const { points, triangles } = triangulateCapWatertight(outerCCW, allHolesCW);
      const vIdx = points.map((pt) => {
        if (pt[2] !== undefined) return pt[2];
        const p3 = unprojectFromPlane2D(pt[0], pt[1], axis, val);
        return out.addVertex(p3[0], p3[1], p3[2]);
      });
      for (const [t0, t1, t2] of triangles) {
        if (flipWinding) out.faces.push([vIdx[t0], vIdx[t2], vIdx[t1]]);
        else out.faces.push([vIdx[t0], vIdx[t1], vIdx[t2]]);
      }
    };

    const studR = (zJointOpts && zJointOpts.studR) || LEGO_STUD_R;
    const sockR = (zJointOpts && zJointOpts.sockR) || LEGO_SOCK_R;
    const sockH = (zJointOpts && zJointOpts.sockH) || LEGO_SOCK_H;
    const maxJointR = Math.max(studR, sockR);

    for (const segIds of cutSegsByComp.values()) {
      if (segIds.length < 3) continue;
      const loops = stitchDirectedLoopsById(segIds, out.verts, axis);
      const groups = buildPolygonHierarchy(loops, keepPositive);

      for (const g of groups) {
        let jointPts = [];
        if (axis === 2 && zJointOpts && zJointOpts.candidatePts && zJointOpts.candidatePts.length) {
          const margin = zJointOpts.mode === 'studs' ? (studR + 0.24) : (sockR + 0.26);
          for (const [gx, gy] of zJointOpts.candidatePts) {
            const pk = `${gx.toFixed(2)}_${gy.toFixed(2)}`;
            if (placedKeys.has(pk)) continue;
            if (!pointInPoly2D(gx, gy, g.outerCCW)) continue;
            if (distToPolyEdges2D(gx, gy, g.outerCCW) < margin) continue;
            let ok = true;
            for (const h of g.holesCW) {
              if (pointInPoly2D(gx, gy, h) || distToPolyEdges2D(gx, gy, h) < margin) {
                ok = false;
                break;
              }
            }
            if (ok && zJointOpts.mode === 'sockets' && zJointOpts.pieceRay) {
              if (!isSocketContained3D(zJointOpts.pieceRay, null, null, gx, gy, val, sockR, sockH)) {
                ok = false;
              }
            }
            if (ok) jointPts.push([gx, gy]);
          }
        }

        if (axis === 2 && jointPts.length > 0 && zJointOpts.mode === 'studs') {
          const studRingsCCW = [];
          const studHolesCW = [];
          for (const [gx, gy] of jointPts) {
            placedKeys.add(`${gx.toFixed(2)}_${gy.toFixed(2)}`);
            const r = circleRing(gx, gy, studR, LEGO_STUD_SEGS);
            studRingsCCW.push(ensureCCW(r));
            studHolesCW.push(ensureCW(r));
            placedJoints.push([gx, gy, val]);
          }
          emitCap(g.outerCCW, [...g.holesCW, ...studHolesCW]);
          for (const stCCW of studRingsCCW) {
            for (let k = 0; k < stCCW.length; k++) {
              out.addVerticalWall(stCCW[k], stCCW[(k + 1) % stCCW.length], val, val + LEGO_STUD_H);
            }
            out.addHorizontalCap(stCCW, [], val + LEGO_STUD_H, true);
          }
          studCount += jointPts.length;
        } else if (axis === 2 && jointPts.length > 0 && zJointOpts.mode === 'sockets') {
          const sockRingsCCW = [];
          const sockHolesCW = [];
          for (const [gx, gy] of jointPts) {
            placedKeys.add(`${gx.toFixed(2)}_${gy.toFixed(2)}`);
            const r = circleRing(gx, gy, sockR, LEGO_STUD_SEGS);
            sockRingsCCW.push(ensureCCW(r));
            sockHolesCW.push(ensureCW(r));
            placedJoints.push([gx, gy, val]);
          }
          emitCap(g.outerCCW, [...g.holesCW, ...sockHolesCW]);
          for (let s = 0; s < sockHolesCW.length; s++) {
            const skCW = sockHolesCW[s], skCCW = sockRingsCCW[s];
            for (let k = 0; k < skCW.length; k++) {
              out.addVerticalWall(skCW[k], skCW[(k + 1) % skCW.length], val, val + sockH);
            }
            out.addHorizontalCap(skCCW, [], val + sockH, false);
          }
          studCount += jointPts.length;
        } else {
          emitCap(g.outerCCW, g.holesCW);
        }
      }
    }
  }

  return { mesh: out, studCount, jointPts: placedJoints };
}

/**
 * Verify strict 2D polygon containment + 3D solid containment for a blind anti-stud cavity
 * (`r = sockR`, depth `zBot .. zBot + sockH`) so it NEVER punches through side walls or sloped roofs!
 */
function isSocketContained3D(pieceRay, outerCCW, holesCW, gx, gy, zSurf, sockR, sockH, raySurfZFn = null, goDown = false) {
  const margin = sockR + 0.26;
  if (outerCCW) {
    if (!pointInPoly2D(gx, gy, outerCCW)) return false;
    if (distToPolyEdges2D(gx, gy, outerCCW) < margin) return false;
  }
  if (holesCW) {
    for (const h of holesCW) {
      if (pointInPoly2D(gx, gy, h) || distToPolyEdges2D(gx, gy, h) < margin) return false;
    }
  }
  const rProbe = sockR + 0.24;
  const pts = [[gx, gy]];
  for (let k = 0; k < 16; k++) {
    const a = (2 * Math.PI * k) / 16;
    pts.push([gx + rProbe * Math.cos(a), gy + rProbe * Math.sin(a)]);
  }
  for (let k = 0; k < 4; k++) {
    const a = (2 * Math.PI * k) / 4;
    pts.push([gx + sockR * 0.55 * Math.cos(a), gy + sockR * 0.55 * Math.sin(a)]);
  }
  if (goDown) {
    const zBotReq = zSurf - sockH - 0.35;
    for (const [px, py] of pts) {
      const z1 = raySurfZFn ? raySurfZFn(px, py) : zSurf;
      if (!isContinuouslySolidZ(pieceRay, px, py, zBotReq, z1 - 0.05)) return false;
    }
  } else {
    const zTopReq = zSurf + sockH + 0.40;
    for (const [px, py] of pts) {
      const z0 = raySurfZFn ? raySurfZFn(px, py) : zSurf;
      if (!isContinuouslySolidZ(pieceRay, px, py, z0 + 0.05, zTopReq)) return false;
    }
  }
  return true;
}

/**
 * Verify strict 2D polygon containment + solid base support for a stud (`r = studR`)
 * so its circular base NEVER overhangs outer edges, vertical cuts, or holes!
 */
function isStudContained2DAnd3D(pieceRay, outerCCW, holesCW, gx, gy, zTop, studR, raySurfZFn = null) {
  const margin = studR + 0.24;
  if (outerCCW) {
    if (!pointInPoly2D(gx, gy, outerCCW)) return false;
    if (distToPolyEdges2D(gx, gy, outerCCW) < margin) return false;
  }
  if (holesCW) {
    for (const h of holesCW) {
      if (pointInPoly2D(gx, gy, h) || distToPolyEdges2D(gx, gy, h) < margin) return false;
    }
  }
  const rProbe = studR + 0.22;
  const pts = [[gx, gy]];
  for (let k = 0; k < 12; k++) {
    const a = (2 * Math.PI * k) / 12;
    pts.push([gx + rProbe * Math.cos(a), gy + rProbe * Math.sin(a)]);
  }
  for (const [px, py] of pts) {
    const z1 = raySurfZFn ? raySurfZFn(px, py) : zTop;
    if (!isContinuouslySolidZ(pieceRay, px, py, z1 - 0.95, z1 - 0.04)) return false;
  }
  return true;
}

/**
 * Fit z = a*x + b*y + c over a list of 3D points (returns `{ a, b, c, maxErr }`).
 */
function fitPlaneZ(pts3D) {
  let sx = 0, sy = 0, sz = 0, sxx = 0, syy = 0, sxy = 0, sxz = 0, syz = 0;
  const n = pts3D.length;
  for (const [x, y, z] of pts3D) {
    sx += x; sy += y; sz += z;
    sxx += x * x; syy += y * y; sxy += x * y;
    sxz += x * z; syz += y * z;
  }
  // Solve 3x3 normal equations with Gaussian elimination
  const A = [
    [sxx, sxy, sx, sxz],
    [sxy, syy, sy, syz],
    [sx,  sy,  n,  sz],
  ];
  for (let col = 0; col < 3; col++) {
    let piv = col;
    for (let r = col + 1; r < 3; r++) if (Math.abs(A[r][col]) > Math.abs(A[piv][col])) piv = r;
    if (Math.abs(A[piv][col]) < 1e-9) {
      const avgZ = sz / Math.max(1, n);
      return { a: 0, b: 0, c: avgZ, maxErr: Math.max(...pts3D.map(p => Math.abs(p[2] - avgZ))) };
    }
    [A[col], A[piv]] = [A[piv], A[col]];
    for (let r = 0; r < 3; r++) {
      if (r === col) continue;
      const f = A[r][col] / A[col][col];
      for (let c2 = col; c2 < 4; c2++) A[r][c2] -= f * A[col][c2];
    }
  }
  const a = A[0][3] / A[0][0];
  const b = A[1][3] / A[1][1];
  const c = A[2][3] / A[2][2];
  let maxErr = 0;
  for (const [x, y, z] of pts3D) {
    const e = Math.abs(z - (a * x + b * y + c));
    if (e > maxErr) maxErr = e;
  }
  return { a, b, c, maxErr };
}

/**
 * Carve watertight sockets, studs, or blind circular periscope slots directly into ANY planar face patch
 * (horizontal OR sloped e.g. 10% `A-sikmy`!), preserving exact boundary vertex IDs & remaining geometry intact!
 * `items` is array of `{ x, y, r, depth, isStud }` (with optional `zFilter` `(zAvg) => boolean`).
 */
function carvePlanarSurfaceJoints(mb, pieceRay, direction, items, { zTarget = null, zTol = 0.10, maxTilt = 0.25 } = {}) {
  if (!mb || !mb.faces.length || !items || !items.length) {
    return { mesh: mb, count: 0, jointPts: [] };
  }
  const isBottom = direction === 'bottom';
  const verts = mb.verts;
  const candIndices = [];
  const normInfo = [];

  for (let i = 0; i < mb.faces.length; i++) {
    const [ia, ib, ic] = mb.faces[i];
    const A = verts[ia], B = verts[ib], C = verts[ic];
    const ux = B[0] - A[0], uy = B[1] - A[1], uz = B[2] - A[2];
    const vx = C[0] - A[0], vy = C[1] - A[1], vz = C[2] - A[2];
    let nx = uy * vz - uz * vy, ny = uz * vx - ux * vz, nz = ux * vy - uy * vx;
    const len = Math.hypot(nx, ny, nz);
    if (len < 1e-8) continue;
    nx /= len; ny /= len; nz /= len;
    if (isBottom ? (nz > -0.80) : (nz < +0.80)) continue;
    if (Math.hypot(nx, ny) / Math.abs(nz) > maxTilt) continue;
    if (zTarget !== null) {
      if (Math.abs(A[2] - zTarget) > zTol || Math.abs(B[2] - zTarget) > zTol || Math.abs(C[2] - zTarget) > zTol) continue;
    }
    normInfo[i] = { nx, ny, nz };
    candIndices.push(i);
  }
  if (!candIndices.length) return { mesh: mb, count: 0, jointPts: [] };

  // Group candidate faces into coplanar touching patches via undirected edge adjacency!
  const edgeToFaces = new Map();
  for (const fi of candIndices) {
    const [ia, ib, ic] = mb.faces[fi];
    for (const [u, v] of [[ia, ib], [ib, ic], [ic, ia]]) {
      const ek = u < v ? `${u}_${v}` : `${v}_${u}`;
      if (!edgeToFaces.has(ek)) edgeToFaces.set(ek, []);
      edgeToFaces.get(ek).push(fi);
    }
  }
  const visited = new Set();
  const patches = [];
  for (const startFi of candIndices) {
    if (visited.has(startFi)) continue;
    const queue = [startFi];
    visited.add(startFi);
    const patchFaces = [];
    const patchVertIds = new Set();
    const n0 = normInfo[startFi];
    while (queue.length) {
      const fi = queue.pop();
      patchFaces.push(fi);
      const [ia, ib, ic] = mb.faces[fi];
      patchVertIds.add(ia); patchVertIds.add(ib); patchVertIds.add(ic);
      for (const [u, v] of [[ia, ib], [ib, ic], [ic, ia]]) {
        const ek = u < v ? `${u}_${v}` : `${v}_${u}`;
        for (const nb of (edgeToFaces.get(ek) || [])) {
          if (visited.has(nb)) continue;
          const nn = normInfo[nb];
          if (n0.nx * nn.nx + n0.ny * nn.ny + n0.nz * nn.nz > 0.996) {
            visited.add(nb);
            queue.push(nb);
          }
        }
      }
    }
    const plane = fitPlaneZ([...patchVertIds].map(vid => verts[vid]));
    if (plane.maxErr <= 0.14) {
      patches.push({ faces: patchFaces, plane });
    }
  }
  if (!patches.length) return { mesh: mb, count: 0, jointPts: [] };

  const replaceFaces = new Set();
  const patchEdits = [];
  const usedItems = new Set();

  for (const p of patches) {
    const { faces, plane } = p;
    const segIds = [];
    for (const fi of faces) {
      const [ia, ib, ic] = mb.faces[fi];
      segIds.push([ia, ib], [ib, ic], [ic, ia]);
    }
    const loops = stitchDirectedLoopsById(segIds, verts, 2);
    if (!loops.length) continue;
    const groups = buildPolygonHierarchy(loops, isBottom);
    const zFn = (x, y) => plane.a * x + plane.b * y + plane.c;

    const groupOps = [];
    let anyInPatch = false;
    for (const g of groups) {
      const pts = [];
      for (let ii = 0; ii < items.length; ii++) {
        if (usedItems.has(ii)) continue;
        const it = items[ii];
        if (!pointInPoly2D(it.x, it.y, g.outerCCW)) continue;
        const zHere = zFn(it.x, it.y);
        if (it.zApprox !== undefined && Math.abs(zHere - it.zApprox) > (it.zApproxTol || 0.6)) continue;
        const ok = it.isStud
          ? isStudContained2DAnd3D(pieceRay, g.outerCCW, g.holesCW, it.x, it.y, zHere, it.r, zFn)
          : isSocketContained3D(pieceRay, g.outerCCW, g.holesCW, it.x, it.y, zHere, it.r, it.depth, zFn, !isBottom);
        if (!ok) continue;
        // Also ensure no overlap with prior items already accepted in this group
        if (pts.some(o => Math.hypot(o.x - it.x, o.y - it.y) < o.r + it.r + 0.55)) continue;
        usedItems.add(ii);
        pts.push({ ...it, zHere });
        anyInPatch = true;
      }
      groupOps.push({ g, pts });
    }
    if (anyInPatch) {
      for (const fi of faces) replaceFaces.add(fi);
      patchEdits.push({ zFn, groupOps });
    }
  }

  if (!patchEdits.length) return { mesh: mb, count: 0, jointPts: [] };

  const out = new MeshBuilder(1e-4);
  for (let i = 0; i < verts.length; i++) out.verts.push([verts[i][0], verts[i][1], verts[i][2]]);
  for (let i = 0; i < mb.faces.length; i++) {
    if (!replaceFaces.has(i)) {
      const f = mb.faces[i];
      out.faces.push([f[0], f[1], f[2]]);
    }
  }

  const placedJoints = [];
  for (const pe of patchEdits) {
    const { zFn, groupOps } = pe;
    for (const { g, pts } of groupOps) {
      const holesCW = [];
      for (const it of pts) {
        holesCW.push(ensureCW(circleRing(it.x, it.y, it.r, LEGO_STUD_SEGS)));
      }
      const { points, triangles } = triangulateCapWatertight(g.outerCCW, [...g.holesCW, ...holesCW]);
      const vIdx = points.map((pt) => {
        if (pt[2] !== undefined) return pt[2];
        return out.addVertex(pt[0], pt[1], zFn(pt[0], pt[1]));
      });
      for (const [t0, t1, t2] of triangles) {
        if (isBottom) out.faces.push([vIdx[t0], vIdx[t2], vIdx[t1]]);
        else out.faces.push([vIdx[t0], vIdx[t1], vIdx[t2]]);
      }

      for (const it of pts) {
        const ring = circleRing(it.x, it.y, it.r, LEGO_STUD_SEGS);
        const ccw = ensureCCW(ring);
        const cw = ensureCW(ring);
        placedJoints.push([it.x, it.y, it.zHere, it]);
        if (it.isStud) {
          const zTop = it.zHere + it.depth;
          for (let k = 0; k < ccw.length; k++) {
            const p0 = ccw[k], p1 = ccw[(k + 1) % ccw.length];
            const z0 = zFn(p0[0], p0[1]), z1 = zFn(p1[0], p1[1]);
            out.addQuadPts([p0[0], p0[1], z0], [p1[0], p1[1], z1], [p1[0], p1[1], zTop], [p0[0], p0[1], zTop]);
          }
          out.addHorizontalCap(ccw, [], zTop, true);
        } else if (isBottom) {
          // Blind bottom socket rising upward into solid
          const zMaxRing = Math.max(...cw.map(p => zFn(p[0], p[1])));
          const zTop = zMaxRing + it.depth;
          for (let k = 0; k < cw.length; k++) {
            const p0 = cw[k], p1 = cw[(k + 1) % cw.length];
            const z0 = zFn(p0[0], p0[1]), z1 = zFn(p1[0], p1[1]);
            out.addQuadPts([p0[0], p0[1], z0], [p1[0], p1[1], z1], [p1[0], p1[1], zTop], [p0[0], p0[1], zTop]);
          }
          out.addHorizontalCap(ccw, [], zTop, false);
        } else {
          // Top-opening blind slot descending down into concrete roof
          const zMinRing = Math.min(...cw.map(p => zFn(p[0], p[1])));
          const zBot = zMinRing - it.depth;
          for (let k = 0; k < cw.length; k++) {
            const p0 = cw[k], p1 = cw[(k + 1) % cw.length];
            const z0 = zFn(p0[0], p0[1]), z1 = zFn(p1[0], p1[1]);
            out.addQuadPts([p0[0], p0[1], zBot], [p1[0], p1[1], zBot], [p1[0], p1[1], z1], [p0[0], p0[1], z0]);
          }
          out.addHorizontalCap(ccw, [], zBot, true);
        }
      }
    }
  }
  return { mesh: out, count: placedJoints.length, jointPts: placedJoints };
}

/**
 * Carve blind LEČO sockets directly into downward-facing (-Z) faces coplanar with `zPlane`,
 * preserving any hanging skirt/visor/drip-lip geometry extending below `zPlane` 100% intact & watertight!
 */
function carveSocketsIntoCoplanarBottom(mb, zPlane, candidatePts, fit = null) {
  if (!mb || !mb.faces.length || !candidatePts || !candidatePts.length) {
    return { mesh: mb, studCount: 0, jointPts: [] };
  }
  const sockR = (fit && fit.sockR) || LEGO_SOCK_R;
  const sockH = (fit && fit.sockH) || LEGO_SOCK_H;
  const bb = meshBBox(mb);
  const pieceRay = buildVerticalRayIndex(
    mb, bb.minX - 1, bb.minY - 1, LEGO_BRICK_PITCH,
    Math.max(1, Math.ceil((bb.maxX - bb.minX + 2) / LEGO_BRICK_PITCH)),
    Math.max(1, Math.ceil((bb.maxY - bb.minY + 2) / LEGO_BRICK_PITCH))
  );
  const items = candidatePts.map(([x, y]) => ({ x, y, r: sockR, depth: sockH, isStud: false }));
  const res = carvePlanarSurfaceJoints(mb, pieceRay, 'bottom', items, { zTarget: zPlane, zTol: 0.12 });
  return {
    mesh: res.mesh,
    studCount: res.count,
    jointPts: res.jointPts.map(([x, y, z]) => [x, y, z]),
  };
}

function nudgeCutsAwayFromPoints(cuts, pts, minClearMm, minBound, maxBound) {
  if (!pts || !pts.length) return cuts;
  const out = [];
  for (const c0 of cuts) {
    let c = c0;
    let ok = false;
    for (const delta of [0, -8, +8, -16, +16, -24, +24]) {
      const cand = c0 + delta;
      if (cand <= minBound + 14 || cand >= maxBound - 14) continue;
      if (pts.every(v => Math.abs(cand - v) >= minClearMm)) {
        c = cand;
        ok = true;
        break;
      }
    }
    if (ok) out.push(c);
  }
  return out.sort((a, b) => a - b);
}

/**
 * Hlášení rop2stl #9: move x/y piece cut planes into the nearest JOINT GAP between
 * engine-placed stud centers so a cut never bisects a stud ring (minClear around every
 * center). Deterministic: the gap position closest to the original plane wins; planes
 * already clear stay put.
 */
function nudgeCutsBetweenJointGaps(cuts, pts, minClearMm, minBound, maxBound) {
  if (!pts || !pts.length) return cuts;
  const sorted = [...new Set(pts.map((v) => Math.round(v * 1000) / 1000))].sort((a, b) => a - b);
  const gaps = [];
  for (let i = 0; i + 1 < sorted.length; i++) {
    if (sorted[i + 1] - sorted[i] >= minClearMm * 2 + 0.05) gaps.push((sorted[i] + sorted[i + 1]) / 2);
  }
  gaps.unshift(sorted[0] - minClearMm - 8);
  gaps.push(sorted[sorted.length - 1] + minClearMm + 8);
  const loB = minBound + 14, hiB = maxBound - 14;
  const out = [];
  for (const c0 of cuts) {
    if (c0 >= loB && c0 <= hiB && sorted.every((p) => Math.abs(c0 - p) >= minClearMm)) { out.push(c0); continue; }
    let best = null, bestD = Infinity;
    for (const g of gaps) {
      const d = Math.abs(g - c0);
      if (d < bestD && g >= loB && g <= hiB && sorted.every((p) => Math.abs(g - p) >= minClearMm)) { best = g; bestD = d; }
    }
    out.push(best !== null ? best : c0);
  }
  return out.sort((a, b) => a - b);
}

// ============================================================================
// 3. UNIFIED MULTI-STORY SLICER WITH AUTOMATIC SLIVER MERGING & 100% CONNECTORS
// ============================================================================
function scaleMeshToMm(srcMb, mmPerM, offsetXY, offsetZ = 0) {
  const dst = new MeshBuilder(1e-4);
  const vMap = new Array(srcMb.verts.length);
  for (let i = 0; i < srcMb.verts.length; i++) {
    const v = srcMb.verts[i];
    vMap[i] = dst.addVertex(
      v[0] * mmPerM - offsetXY[0],
      v[1] * mmPerM - offsetXY[1],
      v[2] * mmPerM - offsetZ
    );
  }
  for (let i = 0; i < srcMb.faces.length; i++) {
    const [a, b, c] = srcMb.faces[i];
    dst.addTri(vMap[a], vMap[b], vMap[c]);
  }
  if (Array.isArray(srcMb._lecoJoints) && srcMb._lecoJoints.length) {
    dst._lecoJoints = srcMb._lecoJoints.map(j => ({
      x: j.x * mmPerM - offsetXY[0],
      y: j.y * mmPerM - offsetXY[1],
      z0: j.z0 * mmPerM - offsetZ,
      z1: j.z1 * mmPerM - offsetZ,
      r: j.r * mmPerM,
      kind: j.kind,
    }));
  }
  return dst;
}

/**
 * Align a slicer grid origin (`origin + k * pitch` = cut planes, `origin + (k + 0.5) * pitch` = studs)
 * to the dominant 8 mm lattice phase of engine-placed LEČO joints so cuts naturally land at the exact
 * midpoint (`+pitch/2`) between engine studs and slicer studs share the same global 8 mm grid.
 */
function alignOriginToJointPhase(origin, vals, pitch = LEGO_BRICK_PITCH) {
  if (!vals || !vals.length) return origin;
  const buckets = new Map();
  for (const v of vals) {
    const m = ((v % pitch) + pitch) % pitch;
    const key = Math.round(m * 20) % Math.round(pitch * 20);
    let b = buckets.get(key);
    if (!b) { b = { sum: 0, count: 0 }; buckets.set(key, b); }
    b.sum += m;
    b.count++;
  }
  let best = null;
  for (const b of buckets.values()) {
    if (!best || b.count > best.count) best = b;
  }
  if (!best) return origin;
  const studPhase = best.sum / best.count;
  const targetOriginPhase = (studPhase + pitch * 0.5) % pitch;
  const curPhase = ((origin % pitch) + pitch) % pitch;
  let delta = targetOriginPhase - curPhase;
  while (delta > pitch * 0.5) delta -= pitch;
  while (delta <= -pitch * 0.5) delta += pitch;
  return origin + delta;
}

/**
 * Match intact native engine LEČO joints (`{ x, y, z0, z1, r, kind }`) that physically belong to
 * `mb` (checking both strict 2D footprint containment and intact 12-gon cap/ceiling ring vertices).
 * Returns `[x, y, z0, depth]` tuples matching `botJointPts` / `topJointPts` format.
 */
function matchNativeJointsInBody(mb, bb, joints) {
  if (!joints || !joints.length || !mb || !mb.verts.length) return [];
  const verts = mb.verts;
  const out = [];
  for (const j of joints) {
    const r = j.r || LEGO_SOCK_R;
    const pad = r + 0.08;
    if (j.x < bb.minX + pad || j.x > bb.maxX - pad || j.y < bb.minY + pad || j.y > bb.maxY - pad) continue;
    if (j.z1 < bb.minZ - 0.5 || j.z0 > bb.maxZ + 0.5) continue;
    const r2 = (r + 0.28) * (r + 0.28);
    let hits = 0;
    for (let i = 0; i < verts.length; i++) {
      const v = verts[i];
      if (Math.abs(v[2] - j.z1) <= 0.45) {
        const dx = v[0] - j.x, dy = v[1] - j.y;
        if (dx * dx + dy * dy <= r2) {
          hits++;
          if (hits >= 8) break;
        }
      }
    }
    if (hits >= 8) out.push([j.x, j.y, j.z0, Math.max(0.4, j.z1 - j.z0)]);
  }
  return out;
}

function meshBBox(mb) {
  let minX = Infinity, maxX = -Infinity;
  let minY = Infinity, maxY = -Infinity;
  let minZ = Infinity, maxZ = -Infinity;
  for (let i = 0; i < mb.verts.length; i++) {
    const [x, y, z] = mb.verts[i];
    if (x < minX) minX = x; if (x > maxX) maxX = x;
    if (y < minY) minY = y; if (y > maxY) maxY = y;
    if (z < minZ) minZ = z; if (z > maxZ) maxZ = z;
  }
  return { minX, maxX, minY, maxY, minZ, maxZ };
}

/**
 * Find the true structural roof height of a mesh by measuring solid cross-section area via `ray`
 * (ignores narrow rooftop periscopes, ventilator caps, and widely-spaced armored bells < 25% of peak area!).
 */
function findMainRoofTopZ(ray, bb) {
  const spanZ = bb.maxZ - bb.minZ;
  if (spanZ < 10) return bb.maxZ;
  const nx = 16, ny = 10;
  const cols = [];
  for (let iy = 0; iy < ny; iy++) {
    const py = bb.minY + ((iy + 0.5) / ny) * (bb.maxY - bb.minY);
    for (let ix = 0; ix < nx; ix++) {
      const px = bb.minX + ((ix + 0.5) / nx) * (bb.maxX - bb.minX);
      const hits = verticalRayHits(ray, px, py);
      if (hits) cols.push(hits);
    }
  }
  if (!cols.length) return bb.maxZ;

  const steps = 40;
  const counts = new Int32Array(steps + 1);
  let maxCnt = 0;
  for (let s = 0; s <= steps; s++) {
    const z = bb.minZ + (spanZ * s) / steps;
    let cnt = 0;
    for (let c = 0; c < cols.length; c++) {
      const h = cols[c];
      let inside = false;
      for (let i = 0; i < h.length; i++) {
        if (h[i] <= z) inside = !inside;
        else break;
      }
      if (inside) cnt++;
    }
    counts[s] = cnt;
    if (cnt > maxCnt) maxCnt = cnt;
  }

  let mainTop = bb.minZ;
  const thresh = Math.max(2, maxCnt * 0.28);
  for (let s = 0; s <= steps; s++) {
    if (counts[s] >= thresh) mainTop = bb.minZ + (spanZ * s) / steps;
  }
  return Math.max(mainTop, bb.minZ + spanZ * 0.55);
}

/**
 * Find the true horizontal mating plane between lower shell `loSh` and upper shell `hiSh`.
 * Handles shells with hanging visors/skirts/drip-lips extending below their wall-seating plane (e.g. C-180 strecha!).
 */
function findShellContactZ(loSh, hiSh) {
  const zLowBound = Math.max(loSh.bb.minZ, hiSh.bb.minZ) - 0.5;
  const zHighBound = Math.min(loSh.bb.maxZ, hiSh.bb.maxZ) + 0.5;
  const x0 = Math.max(loSh.bb.minX, hiSh.bb.minX);
  const x1 = Math.min(loSh.bb.maxX, hiSh.bb.maxX);
  const y0 = Math.max(loSh.bb.minY, hiSh.bb.minY);
  const y1 = Math.min(loSh.bb.maxY, hiSh.bb.maxY);
  if (x1 <= x0 || y1 <= y0) return hiSh.bb.minZ;

  const candMap = new Map();
  const addCand = (z) => {
    if (z < zLowBound || z > zHighBound) return;
    const key = Math.round(z * 20);
    if (!candMap.has(key)) candMap.set(key, z);
  };
  addCand(hiSh.bb.minZ);
  addCand(loSh.bb.maxZ);

  const collectHorizZ = (mb, wantUp) => {
    const verts = mb.verts;
    for (let i = 0; i < mb.faces.length; i++) {
      const [ia, ib, ic] = mb.faces[i];
      const a = verts[ia], b = verts[ib], c = verts[ic];
      const zAvg = (a[2] + b[2] + c[2]) / 3;
      if (zAvg < zLowBound || zAvg > zHighBound) continue;
      if (Math.abs(a[2] - b[2]) > 0.04 || Math.abs(a[2] - c[2]) > 0.04) continue;
      const area2 = (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]);
      if (wantUp ? area2 > 1e-3 : area2 < -1e-3) addCand(zAvg);
    }
  };
  collectHorizZ(loSh.mb, true);
  collectHorizZ(hiSh.mb, false);

  const nx = 18, ny = 14;
  const cols = [];
  for (let iy = 0; iy < ny; iy++) {
    const py = y0 + ((iy + 0.5) / ny) * (y1 - y0);
    for (let ix = 0; ix < nx; ix++) {
      const px = x0 + ((ix + 0.5) / nx) * (x1 - x0);
      cols.push([px, py]);
    }
  }

  let bestZ = hiSh.bb.minZ;
  let bestScore = -1;
  for (const z of candMap.values()) {
    let score = 0;
    for (let i = 0; i < cols.length; i++) {
      const [px, py] = cols[i];
      if (isContinuouslySolidZ(loSh.ray, px, py, z - 1.2, z - 0.12) &&
          isContinuouslySolidZ(hiSh.ray, px, py, z + 0.12, z + 1.2)) {
        score++;
      }
    }
    if (score > bestScore || (score === bestScore && Math.abs(z - hiSh.bb.minZ) < Math.abs(bestZ - hiSh.bb.minZ))) {
      bestScore = score;
      bestZ = z;
    }
  }
  return bestZ;
}

/**
 * Globally optimize horizontal Z-cut planes (and course count `nCand`, allowing slightly fewer taller
 * or more shorter courses!) via 1D dynamic programming so NO cut ever creates:
 *   - a paper-thin horizontal floor wafer (< 4.8 mm below an interior/exterior floor or terrace),
 *   - a < 3.6 mm thin wall stub above a floor,
 *   - a < 4.2 mm thin ceiling / overhang visor lip above a void/lintel/embrasure.
 */
function chooseOptimalZCutPlanes(sh, zStart, zEnd, targetDz, minCourseH = 6.4) {
  const shSpan = zEnd - zStart;
  if (shSpan < minCourseH * 2 - 0.05) return [];

  const verts = sh.mb.verts;
  const faces = sh.mb.faces;
  const upBins = new Map();
  const downBins = new Map();

  for (let i = 0; i < faces.length; i++) {
    const [ia, ib, ic] = faces[i];
    const a = verts[ia], b = verts[ib], c = verts[ic];
    const zMinT = Math.min(a[2], b[2], c[2]);
    const zMaxT = Math.max(a[2], b[2], c[2]);
    if (zMaxT <= zStart + 0.4 || zMinT >= zEnd - 0.4) continue;

    const ux = b[0] - a[0], uy = b[1] - a[1], uz = b[2] - a[2];
    const vx = c[0] - a[0], vy = c[1] - a[1], vz = c[2] - a[2];
    const nx = uy * vz - uz * vy;
    const ny = uz * vx - ux * vz;
    const nz = ux * vy - uy * vx;
    const len = Math.hypot(nx, ny, nz);
    if (len < 1e-6) continue;
    const nzN = nz / len;
    const area = 0.5 * len;
    const cx = (a[0] + b[0] + c[0]) / 3;
    const cy = (a[1] + b[1] + c[1]) / 3;

    if (nzN >= 0.78 && zMaxT < zEnd - 1.0) {
      if (!isContinuouslySolidZ(sh.ray, cx, cy, zMaxT + 0.22, zMaxT + 2.0)) {
        const bk = Math.round(zMaxT * 2) / 2;
        upBins.set(bk, (upBins.get(bk) || 0) + area);
      }
    } else if (nzN <= -0.15 && zMinT > zStart + 1.5) {
      if (!isContinuouslySolidZ(sh.ray, cx, cy, zMinT - 1.5, zMinT - 0.15)) {
        const bk = Math.round(zMinT * 2) / 2;
        downBins.set(bk, (downBins.get(bk) || 0) + area);
      }
    }
  }

  const upSurfs = [...upBins.entries()].filter(([, area]) => area >= 8.0);
  const downSurfs = [...downBins.entries()].filter(([, area]) => area >= 2.2);

  const zCutPenalty = (z) => {
    let pen = 0;
    for (let i = 0; i < upSurfs.length; i++) {
      const [zUp, area] = upSurfs[i];
      if (z >= zUp - 4.8 && z <= zUp + 0.18) {
        pen += area * 260 * (1 + (5.0 - Math.max(0, zUp - z)));
      } else if (z >= zUp - 7.8 && z < zUp - 4.8 && area >= 350) {
        pen += area * 6.0;
      } else if (z > zUp + 0.18 && z < zUp + 3.8) {
        pen += area * 120 * (4.0 - (z - zUp));
      }
    }
    for (let i = 0; i < downSurfs.length; i++) {
      const [zDn, area] = downSurfs[i];
      if (z >= zDn - 0.18 && z <= zDn + 4.4) {
        pen += area * 240 * (1 + (4.6 - Math.max(0, z - zDn)));
      } else if (z >= zDn - 3.6 && z < zDn - 0.18) {
        pen += area * 90 * (3.8 - (zDn - z));
      }
    }
    return pen;
  };

  const maxCourses = Math.max(1, Math.min(8, Math.floor((shSpan + 0.05) / minCourseH)));
  if (maxCourses <= 1) return [];
  const baseN = Math.max(2, Math.min(maxCourses, Math.round(shSpan / targetDz)));
  const minN = Math.max(2, baseN - 2);
  const maxN = Math.min(maxCourses, baseN + 2);

  const step = 0.4;
  const zGrid = [zStart];
  for (let z = zStart + step; z < zEnd - 0.15; z += step) zGrid.push(z);
  zGrid.push(zEnd);
  const G = zGrid.length;
  const penGrid = zGrid.map((z, idx) => (idx === 0 || idx === G - 1) ? 0 : zCutPenalty(z));

  let bestCost = Infinity;
  let bestCuts = [];

  for (let nCand = minN; nCand <= maxN; nCand++) {
    const dp = Array.from({ length: nCand + 1 }, () => new Float64Array(G).fill(Infinity));
    const prev = Array.from({ length: nCand + 1 }, () => new Int32Array(G).fill(-1));
    dp[0][0] = 0;

    for (let s = 1; s <= nCand; s++) {
      const isLast = s === nCand;
      const jMin = isLast ? G - 1 : 1;
      const jMax = isLast ? G - 1 : G - 2;
      for (let j = jMin; j <= jMax; j++) {
        const zJ = zGrid[j];
        if ((zEnd - zJ) < (nCand - s) * minCourseH - 0.05) continue;
        const cutPen = isLast ? 0 : penGrid[j];
        for (let i = 0; i < j; i++) {
          const base = dp[s - 1][i];
          if (!Number.isFinite(base)) continue;
          const dz = zJ - zGrid[i];
          if (dz < minCourseH - 0.02) break;
          const regCost = (dz - targetDz) * (dz - targetDz) * 3.0;
          const candCost = base + regCost + cutPen;
          if (candCost < dp[s][j]) {
            dp[s][j] = candCost;
            prev[s][j] = i;
          }
        }
      }
    }

    const totalCost = dp[nCand][G - 1] + Math.abs(nCand - baseN) * 45.0;
    if (totalCost < bestCost) {
      bestCost = totalCost;
      const cuts = [];
      let cur = G - 1;
      for (let s = nCand; s >= 2; s--) {
        cur = prev[s][cur];
        if (cur <= 0) break;
        cuts.push(zGrid[cur]);
      }
      cuts.reverse();
      if (cuts.length === nCand - 1) bestCuts = cuts;
    }
  }

  return bestCuts;
}

/**
 * Nudge (or drop) vertical X/Y cut planes so they NEVER slice longitudinally within `< minClearMm`
 * of a parallel vertical wall face (preventing 1..4 mm thin vertical wall laminates/fins!).
 */
function nudgeCutsAwayFromParallelWalls(cuts, axis, mb, minClearMm, minB, maxB, zRange = null) {
  if (!cuts.length || !mb || !mb.faces.length) return cuts;
  const verts = mb.verts;
  const faces = mb.faces;
  const zLo = zRange && zRange[0] !== null && zRange[0] !== undefined ? zRange[0] : -Infinity;
  const zHi = zRange && zRange[1] !== null && zRange[1] !== undefined ? zRange[1] : +Infinity;
  const bins = new Map();
  for (let i = 0; i < faces.length; i++) {
    const [ia, ib, ic] = faces[i];
    const a = verts[ia], b = verts[ib], c = verts[ic];
    if (Math.max(a[2], b[2], c[2]) <= zLo + 0.3 || Math.min(a[2], b[2], c[2]) >= zHi - 0.3) continue;
    const ux = b[0] - a[0], uy = b[1] - a[1], uz = b[2] - a[2];
    const vx = c[0] - a[0], vy = c[1] - a[1], vz = c[2] - a[2];
    const nx = uy * vz - uz * vy;
    const ny = uz * vx - ux * vz;
    const nz = ux * vy - uy * vx;
    const len = Math.hypot(nx, ny, nz);
    if (len < 1e-6) continue;
    const nAxis = axis === 0 ? Math.abs(nx / len) : Math.abs(ny / len);
    if (nAxis < 0.92 || Math.abs(nz / len) > 0.25) continue;
    const coord = (a[axis] + b[axis] + c[axis]) / 3;
    const bk = Math.round(coord * 4) / 4;
    bins.set(bk, (bins.get(bk) || 0) + 0.5 * len);
  }
  const wallCoords = [...bins.entries()].filter(([, area]) => area >= 14.0).map(([coord]) => coord);
  if (!wallCoords.length) return cuts;

  const isWallSafe = (x) => {
    for (let i = 0; i < wallCoords.length; i++) {
      const d = Math.abs(x - wallCoords[i]);
      if (d > 0.18 && d < minClearMm) return false;
    }
    return true;
  };

  const out = [];
  const minEdge = 14.0;
  for (let ci = 0; ci < cuts.length; ci++) {
    const c = cuts[ci];
    if (isWallSafe(c) && (out.length === 0 || c - out[out.length - 1] >= minEdge)) {
      out.push(c);
      continue;
    }
    let picked = null;
    for (let step = LEGO_BRICK_PITCH; step <= 16.0; step += LEGO_BRICK_PITCH) {
      for (const sgn of [-1, +1]) {
        const cand = c + sgn * step;
        if (cand <= minB + minEdge || cand >= maxB - minEdge) continue;
        if (out.length > 0 && cand - out[out.length - 1] < minEdge) continue;
        if (ci + 1 < cuts.length && cuts[ci + 1] - cand < minEdge * 0.75) continue;
        if (isWallSafe(cand)) {
          picked = cand;
          break;
        }
      }
      if (picked !== null) break;
    }
    if (picked !== null) out.push(picked);
  }
  return out;
}

/**
 * Test if point (px, py, pz) lies strictly inside a closed triangle subset `triList` using +Z vertical ray parity.
 */
function isPointInsideFaceSubset(px, py, pz, verts, triList) {
  const qx = px + 1.37e-4, qy = py + 2.11e-4;
  let crossings = 0;
  for (let i = 0; i < triList.length; i++) {
    const [ia, ib, ic] = triList[i];
    const a = verts[ia], b = verts[ib], c = verts[ic];
    if (Math.max(a[0], b[0], c[0]) < qx || Math.min(a[0], b[0], c[0]) > qx) continue;
    if (Math.max(a[1], b[1], c[1]) < qy || Math.min(a[1], b[1], c[1]) > qy) continue;
    const area2 = (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]);
    if (Math.abs(area2) < 1e-8) continue;
    const invA = 1 / area2;
    const u = ((b[1] - c[1]) * (qx - c[0]) + (c[0] - b[0]) * (qy - c[1])) * invA;
    if (u < 0 || u > 1) continue;
    const v = ((c[1] - a[1]) * (qx - c[0]) + (a[0] - c[0]) * (qy - c[1])) * invA;
    if (v < 0 || u + v > 1) continue;
    const zHit = u * a[2] + v * b[2] + (1 - u - v) * c[2];
    if (zHit > pz) crossings++;
  }
  return (crossings & 1) === 1;
}

/**
 * Analyze physical rigid-body components of a block mesh and assign each placed bottom socket & top stud
 * to its exact rigid-body component.
 * Automatically fuses overlapping/embedded closed sub-shells (e.g. concrete shooting table embedded 15 mm
 * into the curved parapet wall, embedded embrasure frames, alignment pin roots) while keeping genuinely
 * disconnected floating islands (e.g. an overhanging visor over open air) strictly separate!
 */
export function analyzeMeshComponentsWithJoints(mb, botJointPts = [], topJointPts = []) {
  const nV = mb.verts.length;
  const parent = new Int32Array(nV);
  for (let i = 0; i < nV; i++) parent[i] = i;
  const find = (x) => {
    while (parent[x] !== x) { parent[x] = parent[parent[x]]; x = parent[x]; }
    return x;
  };
  const unite = (a, b) => {
    const ra = find(a), rb = find(b);
    if (ra !== rb) parent[ra] = rb;
  };
  for (let i = 0; i < mb.faces.length; i++) {
    const [a, b, c] = mb.faces[i];
    unite(a, b);
    unite(b, c);
  }

  const used = new Uint8Array(nV);
  for (let i = 0; i < mb.faces.length; i++) {
    const [a, b, c] = mb.faces[i];
    used[a] = 1; used[b] = 1; used[c] = 1;
  }

  const compMap = new Map();
  for (let i = 0; i < nV; i++) {
    if (!used[i]) continue;
    const r = find(i);
    let c = compMap.get(r);
    if (!c) {
      c = {
        root: r,
        minX: Infinity, maxX: -Infinity,
        minY: Infinity, maxY: -Infinity,
        minZ: Infinity, maxZ: -Infinity,
        botSockets: 0, topStuds: 0,
        vertIds: [], faces: [],
      };
      compMap.set(r, c);
    }
    c.vertIds.push(i);
    const v = mb.verts[i];
    if (v[0] < c.minX) c.minX = v[0]; if (v[0] > c.maxX) c.maxX = v[0];
    if (v[1] < c.minY) c.minY = v[1]; if (v[1] > c.maxY) c.maxY = v[1];
    if (v[2] < c.minZ) c.minZ = v[2]; if (v[2] > c.maxZ) c.maxZ = v[2];
  }

  const assignJoint = (gx, gy, gz, field) => {
    const maxR2 = (2.56 + 0.55) * (2.56 + 0.55);
    let bestRoot = -1;
    let bestD2 = Infinity;
    for (let i = 0; i < nV; i++) {
      if (!used[i]) continue;
      const v = mb.verts[i];
      const dz = Math.abs(v[2] - gz);
      if (dz > 0.45) continue;
      const dx = v[0] - gx, dy = v[1] - gy;
      const d2 = dx * dx + dy * dy;
      if (d2 <= maxR2 && d2 < bestD2) {
        bestD2 = d2;
        bestRoot = find(i);
      }
    }
    if (bestRoot !== -1) {
      const c = compMap.get(bestRoot);
      if (c) c[field]++;
    }
  };

  for (let i = 0; i < botJointPts.length; i++) {
    assignJoint(botJointPts[i][0], botJointPts[i][1], botJointPts[i][2], 'botSockets');
  }
  for (let i = 0; i < topJointPts.length; i++) {
    assignJoint(topJointPts[i][0], topJointPts[i][1], topJointPts[i][2], 'topStuds');
  }

  const rawComps = [...compMap.values()];
  if (rawComps.length <= 1) {
    return rawComps.map(c => ({
      minX: c.minX, maxX: c.maxX, minY: c.minY, maxY: c.maxY, minZ: c.minZ, maxZ: c.maxZ,
      botSockets: c.botSockets, topStuds: c.topStuds,
    }));
  }

  const m = rawComps.length;
  const cPar = new Int32Array(m);
  for (let i = 0; i < m; i++) cPar[i] = i;
  const cFind = (x) => { while (cPar[x] !== x) { cPar[x] = cPar[cPar[x]]; x = cPar[x]; } return x; };

  const compDims = rawComps.map(c => {
    const dx = c.maxX - c.minX, dy = c.maxY - c.minY, dz = c.maxZ - c.minZ;
    return { dx, dy, dz, minD: Math.min(dx, dy, dz), vol: dx * dy * dz };
  });
  const isTinyAttachedDetail = (idx) => compDims[idx].minD < 2.6 || compDims[idx].vol < 180;

  const boxNear = (a, b, tol) =>
    a.minX <= b.maxX + tol && a.maxX >= b.minX - tol &&
    a.minY <= b.maxY + tol && a.maxY >= b.minY - tol &&
    a.minZ <= b.maxZ + tol && a.maxZ >= b.minZ - tol;
  const boxInside = (inner, outer, tol) =>
    inner.minX >= outer.minX - tol && inner.maxX <= outer.maxX + tol &&
    inner.minY >= outer.minY - tol && inner.maxY <= outer.maxY + tol &&
    inner.minZ >= outer.minZ - tol && inner.maxZ <= outer.maxZ + tol;
  // Thin door/shutter/plate sub-shell (< 5.6 mm, physically thinner than a Ø 5.12 mm LEGO socket)
  // recessed strictly inside a structural wall opening (e.g. TO-Srub closed armored rear door R239).
  const isThinRecessedPanel = (idx) => Math.min(compDims[idx].dx, compDims[idx].dy) < 5.6;

  // Fast pass 1: Transitively fuse tiny wall/roof-mounted decorative sub-shells (ventilator louvers,
  // embrasure trim bars, alignment pin roots, ladder rails, periscope tubes + mushroom caps) touching/embedded
  // in any neighboring component, AND thin recessed door/shutter panels strictly inside a host wall AABB!
  for (let i = 0; i < m; i++) {
    for (let j = i + 1; j < m; j++) {
      if (cFind(i) === cFind(j)) continue;
      if ((isTinyAttachedDetail(i) || isTinyAttachedDetail(j)) && boxNear(rawComps[i], rawComps[j], 1.5)) {
        cPar[cFind(j)] = cFind(i);
      } else if (isThinRecessedPanel(i) && !isThinRecessedPanel(j) && boxInside(rawComps[i], rawComps[j], 1.5)) {
        cPar[cFind(i)] = cFind(j);
      } else if (isThinRecessedPanel(j) && !isThinRecessedPanel(i) && boxInside(rawComps[j], rawComps[i], 1.5)) {
        cPar[cFind(j)] = cFind(i);
      }
    }
  }

  // Pass 2: For remaining structural components whose 3D AABBs overlap (e.g. C-180 cantilevered concrete
  // shooting table embedded 40 mm into the curved parapet wall), test genuine 3D solid penetration!
  const structuralIds = [];
  for (let i = 0; i < m; i++) {
    if (!isTinyAttachedDetail(i)) structuralIds.push(i);
  }
  if (structuralIds.length > 1) {
    let facesPopulated = false;
    const ensureFaces = () => {
      if (facesPopulated) return;
      facesPopulated = true;
      for (let i = 0; i < mb.faces.length; i++) {
        const f = mb.faces[i];
        const c = compMap.get(find(f[0]));
        if (c) c.faces.push(f);
      }
    };
    const penetrates = (src, host) => {
      ensureFaces();
      const verts = mb.verts;
      const isSmallFixture = Math.min(src.maxX - src.minX, src.maxY - src.minY) < 6.5;
      const step = Math.max(1, Math.floor(src.vertIds.length / 48));
      for (let k = 0; k < src.vertIds.length; k += step) {
        const v = verts[src.vertIds[k]];
        if (v[0] < host.minX || v[0] > host.maxX || v[1] < host.minY || v[1] > host.maxY) continue;
        if (v[2] >= host.minZ && v[2] <= host.maxZ && isPointInsideFaceSubset(v[0], v[1], v[2], verts, host.faces)) return true;
        if (isSmallFixture) {
          if (v[2] - 0.16 >= host.minZ && v[2] - 0.16 <= host.maxZ && isPointInsideFaceSubset(v[0], v[1], v[2] - 0.16, verts, host.faces)) return true;
          if (v[2] + 0.16 >= host.minZ && v[2] + 0.16 <= host.maxZ && isPointInsideFaceSubset(v[0], v[1], v[2] + 0.16, verts, host.faces)) return true;
        }
      }
      const fStep = Math.max(1, Math.floor(src.faces.length / 24));
      for (let k = 0; k < src.faces.length; k += fStep) {
        const [ia, ib, ic] = src.faces[k];
        const a = verts[ia], b = verts[ib], c = verts[ic];
        const px = (a[0] + b[0] + c[0]) / 3;
        const py = (a[1] + b[1] + c[1]) / 3;
        const pz = (a[2] + b[2] + c[2]) / 3;
        if (px < host.minX || px > host.maxX || py < host.minY || py > host.maxY || pz < host.minZ || pz > host.maxZ) continue;
        if (isPointInsideFaceSubset(px, py, pz, verts, host.faces)) return true;
      }
      return false;
    };

    for (let si = 0; si < structuralIds.length; si++) {
      for (let sj = si + 1; sj < structuralIds.length; sj++) {
        const i = structuralIds[si], j = structuralIds[sj];
        if (cFind(i) === cFind(j)) continue;
        if (!boxNear(rawComps[i], rawComps[j], 0.20)) continue;
        if (penetrates(rawComps[i], rawComps[j]) || penetrates(rawComps[j], rawComps[i])) {
          cPar[cFind(j)] = cFind(i);
        }
      }
    }
  }

  const merged = new Map();
  for (let i = 0; i < m; i++) {
    const r = cFind(i);
    const src = rawComps[i];
    let dst = merged.get(r);
    if (!dst) {
      dst = {
        minX: src.minX, maxX: src.maxX, minY: src.minY, maxY: src.maxY, minZ: src.minZ, maxZ: src.maxZ,
        botSockets: src.botSockets, topStuds: src.topStuds,
      };
      merged.set(r, dst);
    } else {
      if (src.minX < dst.minX) dst.minX = src.minX; if (src.maxX > dst.maxX) dst.maxX = src.maxX;
      if (src.minY < dst.minY) dst.minY = src.minY; if (src.maxY > dst.maxY) dst.maxY = src.maxY;
      if (src.minZ < dst.minZ) dst.minZ = src.minZ; if (src.maxZ > dst.maxZ) dst.maxZ = src.maxZ;
      dst.botSockets += src.botSockets;
      dst.topStuds += src.topStuds;
    }
  }
  return [...merged.values()];
}

/**
 * Partition a closed mesh into genuinely separate physical rigid-body MeshBuilders,
 * keeping embedded/overlapping sub-shells and tiny (< 2.6 mm) surface trim attached to their host body.
 */
function extractRigidBodyMeshes(mb) {
  if (!mb || mb.faces.length <= 1) return mb && mb.faces.length ? [mb] : [];
  const nV = mb.verts.length;
  const parent = new Int32Array(nV);
  for (let i = 0; i < nV; i++) parent[i] = i;
  const find = (x) => { while (parent[x] !== x) { parent[x] = parent[parent[x]]; x = parent[x]; } return x; };
  for (let i = 0; i < mb.faces.length; i++) {
    const [a, b, c] = mb.faces[i];
    const ra = find(a), rb = find(b);
    if (ra !== rb) parent[ra] = rb;
    const rc = find(c), ra2 = find(a);
    if (ra2 !== rc) parent[ra2] = rc;
  }

  const compMap = new Map();
  for (let fi = 0; fi < mb.faces.length; fi++) {
    const f = mb.faces[fi];
    const r = find(f[0]);
    let c = compMap.get(r);
    if (!c) {
      c = { minX: Infinity, maxX: -Infinity, minY: Infinity, maxY: -Infinity, minZ: Infinity, maxZ: -Infinity, vertSet: new Set(), faces: [] };
      compMap.set(r, c);
    }
    c.faces.push(f);
    for (let k = 0; k < 3; k++) {
      const vi = f[k];
      c.vertSet.add(vi);
      const v = mb.verts[vi];
      if (v[0] < c.minX) c.minX = v[0]; if (v[0] > c.maxX) c.maxX = v[0];
      if (v[1] < c.minY) c.minY = v[1]; if (v[1] > c.maxY) c.maxY = v[1];
      if (v[2] < c.minZ) c.minZ = v[2]; if (v[2] > c.maxZ) c.maxZ = v[2];
    }
  }
  const rawComps = [...compMap.values()].map(c => ({ ...c, vertIds: [...c.vertSet] }));
  const m = rawComps.length;
  if (m <= 1) return [mb];

  const cPar = new Int32Array(m);
  for (let i = 0; i < m; i++) cPar[i] = i;
  const cFind = (x) => { while (cPar[x] !== x) { cPar[x] = cPar[cPar[x]]; x = cPar[x]; } return x; };

  const compDims = rawComps.map(c => {
    const dx = c.maxX - c.minX, dy = c.maxY - c.minY, dz = c.maxZ - c.minZ;
    return { dx, dy, dz, minD: Math.min(dx, dy, dz), vol: dx * dy * dz };
  });
  const isTinyAttachedDetail = (idx) => compDims[idx].minD < 2.6 || compDims[idx].vol < 180;
  const isThinRecessedPanel = (idx) => Math.min(compDims[idx].dx, compDims[idx].dy) < 5.6;
  const boxNear = (a, b, tol) =>
    a.minX <= b.maxX + tol && a.maxX >= b.minX - tol &&
    a.minY <= b.maxY + tol && a.maxY >= b.minY - tol &&
    a.minZ <= b.maxZ + tol && a.maxZ >= b.minZ - tol;
  const boxInside = (inner, outer, tol) =>
    inner.minX >= outer.minX - tol && inner.maxX <= outer.maxX + tol &&
    inner.minY >= outer.minY - tol && inner.maxY <= outer.maxY + tol &&
    inner.minZ >= outer.minZ - tol && inner.maxZ <= outer.maxZ + tol;

  for (let i = 0; i < m; i++) {
    for (let j = i + 1; j < m; j++) {
      if (cFind(i) === cFind(j)) continue;
      if ((isTinyAttachedDetail(i) || isTinyAttachedDetail(j)) && boxNear(rawComps[i], rawComps[j], 1.5)) {
        cPar[cFind(j)] = cFind(i);
      } else if (isThinRecessedPanel(i) && !isThinRecessedPanel(j) && boxInside(rawComps[i], rawComps[j], 1.5)) {
        cPar[cFind(i)] = cFind(j);
      } else if (isThinRecessedPanel(j) && !isThinRecessedPanel(i) && boxInside(rawComps[j], rawComps[i], 1.5)) {
        cPar[cFind(j)] = cFind(i);
      }
    }
  }

  const penetrates = (src, host) => {
    const verts = mb.verts;
    const isSmallFixture = Math.min(src.maxX - src.minX, src.maxY - src.minY) < 6.5;
    const step = Math.max(1, Math.floor(src.vertIds.length / 48));
    for (let k = 0; k < src.vertIds.length; k += step) {
      const v = verts[src.vertIds[k]];
      if (v[0] < host.minX || v[0] > host.maxX || v[1] < host.minY || v[1] > host.maxY) continue;
      if (v[2] >= host.minZ && v[2] <= host.maxZ && isPointInsideFaceSubset(v[0], v[1], v[2], verts, host.faces)) return true;
      if (isSmallFixture) {
        if (v[2] - 0.16 >= host.minZ && v[2] - 0.16 <= host.maxZ && isPointInsideFaceSubset(v[0], v[1], v[2] - 0.16, verts, host.faces)) return true;
        if (v[2] + 0.16 >= host.minZ && v[2] + 0.16 <= host.maxZ && isPointInsideFaceSubset(v[0], v[1], v[2] + 0.16, verts, host.faces)) return true;
      }
    }
    const fStep = Math.max(1, Math.floor(src.faces.length / 24));
    for (let k = 0; k < src.faces.length; k += fStep) {
      const [ia, ib, ic] = src.faces[k];
      const a = verts[ia], b = verts[ib], c = verts[ic];
      const px = (a[0] + b[0] + c[0]) / 3, py = (a[1] + b[1] + c[1]) / 3, pz = (a[2] + b[2] + c[2]) / 3;
      if (px < host.minX || px > host.maxX || py < host.minY || py > host.maxY || pz < host.minZ || pz > host.maxZ) continue;
      if (isPointInsideFaceSubset(px, py, pz, verts, host.faces)) return true;
    }
    return false;
  };

  for (let i = 0; i < m; i++) {
    if (isTinyAttachedDetail(i)) continue;
    for (let j = i + 1; j < m; j++) {
      if (isTinyAttachedDetail(j) || cFind(i) === cFind(j)) continue;
      if (!boxNear(rawComps[i], rawComps[j], 0.20)) continue;
      if (penetrates(rawComps[i], rawComps[j]) || penetrates(rawComps[j], rawComps[i])) {
        cPar[cFind(j)] = cFind(i);
      }
    }
  }

  const groups = new Map();
  for (let i = 0; i < m; i++) {
    const r = cFind(i);
    if (!groups.has(r)) groups.set(r, []);
    groups.get(r).push(rawComps[i]);
  }
  if (groups.size <= 1) return [mb];

  const outMeshes = [];
  const verts = mb.verts;
  for (const compList of groups.values()) {
    const sub = new MeshBuilder(1e-4);
    const vMap = new Map();
    const mapV = (vi) => {
      let ni = vMap.get(vi);
      if (ni !== undefined) return ni;
      const p = verts[vi];
      ni = sub.verts.length;
      sub.verts.push([p[0], p[1], p[2]]);
      vMap.set(vi, ni);
      return ni;
    };
    for (const c of compList) {
      for (const [ia, ib, ic] of c.faces) {
        sub.faces.push([mapV(ia), mapV(ib), mapV(ic)]);
      }
    }
    outMeshes.push(sub);
  }
  return outMeshes;
}

function buildGridCuts(minV, maxV, origin, stepMm, shiftMm, minEdgeMarginMm = 20) {
  const cuts = [];
  const start = origin + Math.floor((minV - origin) / stepMm) * stepMm + shiftMm;
  for (let c = start; c < maxV; c += stepMm) {
    if (c > minV + minEdgeMarginMm && c < maxV - minEdgeMarginMm) {
      cuts.push(c);
    }
  }
  return cuts;
}

/**
 * Thin a block's stud/socket list to at most `maxPerBlock` points (preserving perimeter points first!)
 * so large blocks stay hand-snappable (ideal clutch force!) and triangulate 15× faster.
 * Deterministic purely from the sorted point coordinates so bottom sockets & top studs ALWAYS match 1-to-1!
 */
function thinSeamPointsUniform(pts, maxTotal = 260) {
  if (pts.length <= maxTotal) return pts;
  // NEVER drop isolated or 1-wall-wide points! Only thin deep interior points that have >= 4 neighbors within 9.5 mm.
  let minX = Infinity, maxX = -Infinity, minY = Infinity, maxY = -Infinity;
  for (const [x, y] of pts) {
    if (x < minX) minX = x; if (x > maxX) maxX = x;
    if (y < minY) minY = y; if (y > maxY) maxY = y;
  }
  const cell = 9.5;
  const buckets = new Map();
  for (let i = 0; i < pts.length; i++) {
    const [x, y] = pts[i];
    const k = `${Math.floor(x / cell)}_${Math.floor(y / cell)}`;
    if (!buckets.has(k)) buckets.set(k, []);
    buckets.get(k).push(i);
  }
  const countNeighbors = (idx) => {
    const [x, y] = pts[idx];
    const cx = Math.floor(x / cell), cy = Math.floor(y / cell);
    let n = 0;
    for (let dy = -1; dy <= 1; dy++) {
      for (let dx = -1; dx <= 1; dx++) {
        const b = buckets.get(`${cx + dx}_${cy + dy}`);
        if (!b) continue;
        for (const j of b) {
          if (j !== idx && Math.hypot(x - pts[j][0], y - pts[j][1]) <= 9.5) n++;
        }
      }
    }
    return n;
  };
  const keep = [];
  const stride = Math.max(2, Math.ceil(Math.sqrt(pts.length / maxTotal)));
  for (let i = 0; i < pts.length; i++) {
    const [x, y] = pts[i];
    const isDenseCore = countNeighbors(i) >= 4;
    const ix = Math.round((x - minX) / LEGO_BRICK_PITCH);
    const iy = Math.round((y - minY) / LEGO_BRICK_PITCH);
    if (!isDenseCore || (ix % stride === 0 && iy % stride === 0)) keep.push([x, y]);
  }
  return keep;
}

/**
 * Clip a horizontal band into XY range [xMin..xMax] × [yMin..yMax] and apply exact Z-bottom sockets & Z-top studs.
 * When `preserveHangingBot = true`, carves sockets directly into the coplanar `zBotCut` bottom face without
 * truncating hanging skirts/visors/drip-lips below `zBotCut` (e.g. C-180 cantilevered 180° visor).
 */
function clipSingleBodyWithJoints(xyBodyMb, zBotCut, zTopCut, botPts, topPts, preserveHangingBot = false, fit = null, nativeOpts = null) {
  let mb = xyBodyMb;
  const b0 = meshBBox(mb);
  let botSockets = 0;
  let topStuds = 0;
  let botJointPts = [];
  let topJointPts = [];
  const studR = (fit && fit.studR) || LEGO_STUD_R;
  const sockR = (fit && fit.sockR) || LEGO_SOCK_R;
  // Joint-edge clearance: ring must fit INSIDE the piece footprint (hlášení #9 — half-studs at piece seams).
  // Old constant 2.4 mm dates from Ø4.5 joints; with studs Ø5.00/sockets Ø5.20 the ring radius is 2.5/2.6!
  const jR = Math.max(studR, sockR) + 0.36;
  const hadBotCut = zBotCut !== null && (preserveHangingBot ? (b0.minZ <= zBotCut + 0.08 && b0.maxZ > zBotCut + 0.5) : (b0.minZ < zBotCut - 0.02));
  const hadTopCut = zTopCut !== null && b0.maxZ > zTopCut + 0.02;
  const nativeBotJoints = (nativeOpts && nativeOpts.nativeBotJoints) || null;
  const nativeTopJoints = (nativeOpts && nativeOpts.nativeTopJoints) || null;

  if (hadBotCut) {
    const subBot = botPts.filter(([gx, gy]) =>
      gx > b0.minX + jR && gx < b0.maxX - jR && gy > b0.minY + jR && gy < b0.maxY - jR
    );
    const botRay = (!preserveHangingBot && subBot.length > 0) ? buildPieceRay(mb, b0) : null;
    const resB = preserveHangingBot
      ? carveSocketsIntoCoplanarBottom(mb, zBotCut, subBot, { studR, sockR })
      : clipMeshByPlane(mb, 2, zBotCut, true, { mode: 'sockets', candidatePts: subBot, studR, sockR, pieceRay: botRay });
    mb = resB.mesh;
    botSockets = resB.studCount;
    botJointPts = resB.jointPts || [];
  } else if (nativeBotJoints && nativeBotJoints.length) {
    botJointPts = matchNativeJointsInBody(mb, b0, nativeBotJoints);
    botSockets = botJointPts.length;
  }
  if (!mb.faces.length) return [];

  let preTopMb = mb;
  if (hadTopCut) {
    const subTop = topPts.filter(([gx, gy]) =>
      gx > b0.minX + jR && gx < b0.maxX - jR && gy > b0.minY + jR && gy < b0.maxY - jR
    );
    const resT = clipMeshByPlane(mb, 2, zTopCut, false, { mode: 'studs', candidatePts: subTop, studR, sockR });
    mb = resT.mesh;
    topStuds = resT.studCount;
    topJointPts = resT.jointPts || [];
  } else if (nativeTopJoints && nativeTopJoints.length) {
    topJointPts = matchNativeJointsInBody(mb, meshBBox(mb), nativeTopJoints);
    topStuds = topJointPts.length;
  }
  if (!mb.faces.length) return [];

  // If Z-cuts split an arch into >=2 separate physical bodies, emit each physical body individually!
  const finalBodies = extractRigidBodyMeshes(mb);
  if (finalBodies.length <= 1) {
    const bb = meshBBox(mb);
    const qa = mb.verifyManifold();
    const components = analyzeMeshComponentsWithJoints(mb, botJointPts, topJointPts);
    return [{ mb, xyMb: xyBodyMb, preTopMb, bb, qa, botSockets, topStuds, hadBotCut, hadTopCut, components, botJointPts, topJointPts }];
  }

  const assignPtsToBody = (bodyMb, bodyBb, pts) => {
    const out = [];
    for (const pt of pts) {
      const [gx, gy, gz] = pt;
      if (gx < bodyBb.minX - 0.5 || gx > bodyBb.maxX + 0.5 || gy < bodyBb.minY - 0.5 || gy > bodyBb.maxY + 0.5) continue;
      let hit = false;
      for (let i = 0; i < bodyMb.verts.length; i++) {
        const v = bodyMb.verts[i];
        if (Math.abs(v[2] - gz) <= 0.45 && Math.hypot(v[0] - gx, v[1] - gy) <= Math.max(studR, sockR) + 0.55) {
          hit = true;
          break;
        }
      }
      if (hit) out.push(pt);
    }
    return out;
  };

  return finalBodies.map((bMb) => {
    const bb = meshBBox(bMb);
    const qa = bMb.verifyManifold();
    const bBot = (!hadBotCut && nativeBotJoints && nativeBotJoints.length)
      ? matchNativeJointsInBody(bMb, bb, nativeBotJoints)
      : assignPtsToBody(bMb, bb, botJointPts);
    const bTop = (!hadTopCut && nativeTopJoints && nativeTopJoints.length)
      ? matchNativeJointsInBody(bMb, bb, nativeTopJoints)
      : assignPtsToBody(bMb, bb, topJointPts);
    const components = analyzeMeshComponentsWithJoints(bMb, bBot, bTop);
    return {
      mb: bMb,
      xyMb: xyBodyMb,
      preTopMb: bMb,
      bb,
      qa,
      botSockets: bBot.length,
      topStuds: bTop.length,
      hadBotCut,
      hadTopCut,
      components,
      botJointPts: bBot,
      topJointPts: bTop,
    };
  });
}

function clipBlockWithJoints(bandMb, xMin, xMax, yMin, yMax, zBotCut, zTopCut, botPts, topPts, preserveHangingBot = false, fit = null, nativeOpts = null) {
  let mb = bandMb;
  if (Number.isFinite(xMin)) mb = clipMeshByPlane(mb, 0, xMin, true).mesh;
  if (!mb.faces.length) return null;
  if (Number.isFinite(xMax)) mb = clipMeshByPlane(mb, 0, xMax, false).mesh;
  if (!mb.faces.length) return null;
  if (Number.isFinite(yMin)) mb = clipMeshByPlane(mb, 1, yMin, true).mesh;
  if (!mb.faces.length) return null;
  if (Number.isFinite(yMax)) mb = clipMeshByPlane(mb, 1, yMax, false).mesh;
  if (!mb.faces.length) return null;

  const xyBodies = extractRigidBodyMeshes(mb);
  const subBlocks = [];
  for (const xyB of xyBodies) {
    for (const sb of clipSingleBodyWithJoints(xyB, zBotCut, zTopCut, botPts, topPts, preserveHangingBot, fit, nativeOpts)) {
      subBlocks.push(sb);
    }
  }
  return subBlocks.length ? subBlocks : null;
}

/**
 * Slice a single horizontal band `bandMb` into staggered XY blocks, automatically merging any narrow
 * sliver or cantilevered overhang block that lacks required bottom support or top studs back into its
 * anchored neighbor! Enforces per-connected-component support so ZERO floating islands can ever exist.
 */
function sliceBandGuaranteedConnected(
  bandMb, xCuts, yCuts, zBotCut, zTopCut, botPts, topPts,
  requireBot, requireTop, preserveHangingBot = false, fit = null, minSideMm = 7.5, nativeOpts = null
) {
  const xEdges = [-Infinity, ...xCuts, +Infinity];
  const yEdges = [-Infinity, ...yCuts, +Infinity];
  const sockR = (fit && fit.sockR) || LEGO_SOCK_R;
  const zTopRef = zTopCut !== null ? zTopCut : (nativeOpts && nativeOpts.nativeTopZ != null ? nativeOpts.nativeTopZ : null);

  const isValidSingleBlock = (res) => {
    if (!res) return true;
    if (!res.qa.watertight) return false;
    if (!res.components.length) return false;
    for (let ci = 0; ci < res.components.length; ci++) {
      const comp = res.components[ci];
      const w = comp.maxX - comp.minX;
      const d = comp.maxY - comp.minY;
      const h = comp.maxZ - comp.minZ;
      if (Math.min(w, d) < minSideMm || Math.max(w, d) < 7.5 || h < 3.0) {
        return false;
      }
      if (requireBot && comp.botSockets < 1) return false;
      if (requireTop && zTopRef !== null && comp.maxZ > zTopRef - 0.5 && comp.topStuds < 1) return false;
      if ((requireBot || requireTop) && (comp.botSockets + comp.topStuds) < 1) return false;
    }
    if (!carveConeLogoOnBottom(res.mb, res.botJointPts || [], sockR, { dryRun: true }).placed) {
      return false;
    }
    return true;
  };

  const isValidBlock = (resList) => {
    if (!resList) return true;
    for (let i = 0; i < resList.length; i++) {
      if (!isValidSingleBlock(resList[i])) return false;
    }
    return true;
  };

  const xIntervals = [];
  for (let xi = 0; xi < xEdges.length - 1; xi++) {
    xIntervals.push([xEdges[xi], xEdges[xi + 1]]);
  }

  const stripCache = new Map();
  const buildStrip = (x0, x1) => {
    const sk = `${x0}|${x1}`;
    if (stripCache.has(sk)) return stripCache.get(sk);

    let stripMb = bandMb;
    if (Number.isFinite(x0)) stripMb = clipMeshByPlane(stripMb, 0, x0, true).mesh;
    if (!stripMb.faces.length) {
      const r = { ok: true, blocks: [] };
      stripCache.set(sk, r);
      return r;
    }
    if (Number.isFinite(x1)) stripMb = clipMeshByPlane(stripMb, 0, x1, false).mesh;
    if (!stripMb.faces.length) {
      const r = { ok: true, blocks: [] };
      stripCache.set(sk, r);
      return r;
    }

    const yCache = new Map();
    const getYBlock = (y0, y1) => {
      const yk = `${y0}|${y1}`;
      if (yCache.has(yk)) return yCache.get(yk);
      const res = clipBlockWithJoints(stripMb, -Infinity, +Infinity, y0, y1, zBotCut, zTopCut, botPts, topPts, preserveHangingBot, fit, nativeOpts);
      yCache.set(yk, res);
      return res;
    };

    const yInts = [];
    for (let yi = 0; yi < yEdges.length - 1; yi++) yInts.push([yEdges[yi], yEdges[yi + 1]]);

    while (true) {
      const results = yInts.map(([y0, y1]) => getYBlock(y0, y1));
      const badIdx = results.findIndex(r => r !== null && !isValidBlock(r));
      if (badIdx === -1) {
        const out = { ok: true, blocks: results.filter(Boolean).flat() };
        stripCache.set(sk, out);
        return out;
      }
      if (yInts.length <= 1) {
        const out = { ok: false, blocks: results.filter(Boolean).flat() };
        stripCache.set(sk, out);
        return out;
      }
      const mergeWithPrev = badIdx > 0 && (badIdx === yInts.length - 1 || results[badIdx - 1] !== null);
      if (mergeWithPrev) {
        yInts[badIdx - 1] = [yInts[badIdx - 1][0], yInts[badIdx][1]];
        yInts.splice(badIdx, 1);
      } else {
        yInts[badIdx] = [yInts[badIdx][0], yInts[badIdx + 1][1]];
        yInts.splice(badIdx + 1, 1);
      }
    }
  };

  while (true) {
    const stripResults = xIntervals.map(([x0, x1]) => buildStrip(x0, x1));
    const badStripIdx = stripResults.findIndex(sr => !sr.ok);
    if (badStripIdx === -1 || xIntervals.length <= 1) {
      const out = [];
      for (const sr of stripResults) {
        for (const b of sr.blocks) out.push(b);
      }
      return out;
    }
    const mergeWithPrev = badStripIdx > 0 && (badStripIdx === xIntervals.length - 1 || stripResults[badStripIdx - 1].blocks.length > 0);
    if (mergeWithPrev) {
      xIntervals[badStripIdx - 1] = [xIntervals[badStripIdx - 1][0], xIntervals[badStripIdx][1]];
      xIntervals.splice(badStripIdx, 1);
    } else {
      xIntervals[badStripIdx] = [xIntervals[badStripIdx][0], xIntervals[badStripIdx + 1][1]];
      xIntervals.splice(badStripIdx + 1, 1);
    }
  }
}

function buildPieceRay(mb, bb = null) {
  const b = bb || meshBBox(mb);
  return buildVerticalRayIndex(
    mb, b.minX - 1, b.minY - 1, LEGO_BRICK_PITCH,
    Math.max(1, Math.ceil((b.maxX - b.minX + 2) / LEGO_BRICK_PITCH)),
    Math.max(1, Math.ceil((b.maxY - b.minY + 2) / LEGO_BRICK_PITCH))
  );
}

/**
 * Slice a built bunker model into interlocking exact-contour pieces connected by LEČO studs & anti-studs!
 * Works on BOTH interior and exterior modes, single-story and two-story bunkers, at all scales <= 1:48.
 */
export {
  verticalRayHits, scaleMeshToMm, meshBBox, buildPieceRay,
  computeTriComponents, buildVerticalRayIndex, circleRing,
};

/**
 * Generic Mode 2 entry point: slice ordered structural shells (`concreteRaw`, `topAddonRaw`)
 * into watertight interlocking LEČO pieces.
 */
export function sliceShellsIntoLegoPieces(concreteRaw, topAddonRaw = [], opts = {}) {
  const csg = (opts && opts.csg !== undefined) ? opts.csg : getLoadedManifold();
  const prevCsg = _activeCsg;
  _activeCsg = csg || null;
  try {
    return _sliceShellsIntoLegoPiecesImpl(concreteRaw, topAddonRaw, opts, csg || null);
  } finally {
    _activeCsg = prevCsg;
  }
}

/**
 * Strip fully-enclosed internal cavity shells from a multi-shell mesh when `treatAsSolid` is active.
 */
function stripInternalCavityShells(mb) {
  if (!mb || mb.faces.length <= 1) return mb;
  const nV = mb.verts.length;
  const parent = new Int32Array(nV);
  for (let i = 0; i < nV; i++) parent[i] = i;
  const find = (x) => { while (parent[x] !== x) { parent[x] = parent[parent[x]]; x = parent[x]; } return x; };
  for (let i = 0; i < mb.faces.length; i++) {
    const [a, b, c] = mb.faces[i];
    const ra = find(a), rb = find(b);
    if (ra !== rb) parent[ra] = rb;
    const rc = find(c), ra2 = find(a);
    if (ra2 !== rc) parent[ra2] = rc;
  }

  const compMap = new Map();
  for (let fi = 0; fi < mb.faces.length; fi++) {
    const f = mb.faces[fi];
    const r = find(f[0]);
    let comp = compMap.get(r);
    if (!comp) {
      comp = {
        faces: [],
        minX: Infinity, maxX: -Infinity,
        minY: Infinity, maxY: -Infinity,
        minZ: Infinity, maxZ: -Infinity,
        vol6: 0,
        samplePt: null,
        bestArea2: -1,
      };
      compMap.set(r, comp);
    }
    comp.faces.push(f);
    const a = mb.verts[f[0]], b = mb.verts[f[1]], c = mb.verts[f[2]];
    for (const v of [a, b, c]) {
      if (v[0] < comp.minX) comp.minX = v[0]; if (v[0] > comp.maxX) comp.maxX = v[0];
      if (v[1] < comp.minY) comp.minY = v[1]; if (v[1] > comp.maxY) comp.maxY = v[1];
      if (v[2] < comp.minZ) comp.minZ = v[2]; if (v[2] > comp.maxZ) comp.maxZ = v[2];
    }
    const cx = b[1] * c[2] - b[2] * c[1];
    const cy = b[2] * c[0] - b[0] * c[2];
    const cz = b[0] * c[1] - b[1] * c[0];
    comp.vol6 += a[0] * cx + a[1] * cy + a[2] * cz;

    const abx = b[0] - a[0], aby = b[1] - a[1], abz = b[2] - a[2];
    const acx = c[0] - a[0], acy = c[1] - a[1], acz = c[2] - a[2];
    const nx = aby * acz - abz * acy;
    const ny = abz * acx - abx * acz;
    const nz = abx * acy - aby * acx;
    const area2 = nx * nx + ny * ny + nz * nz;
    if (area2 > comp.bestArea2) {
      comp.bestArea2 = area2;
      comp.samplePt = [(a[0] + b[0] + c[0]) / 3, (a[1] + b[1] + c[1]) / 3, (a[2] + b[2] + c[2]) / 3];
    }
  }

  const comps = [...compMap.values()];
  if (comps.length <= 1) return mb;

  for (const comp of comps) {
    comp.bbVol = Math.max(0, comp.maxX - comp.minX) * Math.max(0, comp.maxY - comp.minY) * Math.max(0, comp.maxZ - comp.minZ);
    comp.ray = null;
  }

  const boxInside = (inner, outer, tol = 1e-3) =>
    inner.minX >= outer.minX - tol && inner.maxX <= outer.maxX + tol &&
    inner.minY >= outer.minY - tol && inner.maxY <= outer.maxY + tol &&
    inner.minZ >= outer.minZ - tol && inner.maxZ <= outer.maxZ + tol;

  const isPointInsideComp = (comp, pt) => {
    if (!comp.ray) {
      const cMb = new MeshBuilder(1e-4);
      const vMap = new Int32Array(nV).fill(-1);
      for (const [ia, ib, ic] of comp.faces) {
        const mapV = (vi) => {
          if (vMap[vi] < 0) {
            vMap[vi] = cMb.verts.length;
            cMb.verts.push([mb.verts[vi][0], mb.verts[vi][1], mb.verts[vi][2]]);
          }
          return vMap[vi];
        };
        cMb.faces.push([mapV(ia), mapV(ib), mapV(ic)]);
      }
      comp.ray = buildPieceRay(cMb, comp);
    }
    const hits = verticalRayHits(comp.ray, pt[0], pt[1]);
    if (!hits || !hits.length) return false;
    let inside = false;
    for (let k = 0; k < hits.length; k++) {
      if (hits[k] <= pt[2]) inside = !inside;
      else break;
    }
    return inside;
  };

  const keptComps = [];
  for (let i = 0; i < comps.length; i++) {
    const ci = comps[i];
    let isInternal = false;
    for (let j = 0; j < comps.length; j++) {
      if (i === j) continue;
      const cj = comps[j];
      if (cj.bbVol <= ci.bbVol) continue;
      if (!boxInside(ci, cj)) continue;
      if ((ci.vol6 < -1e-4 && cj.vol6 > 1e-4) || (ci.samplePt && isPointInsideComp(cj, ci.samplePt))) {
        isInternal = true;
        break;
      }
    }
    if (!isInternal) keptComps.push(ci);
  }

  if (keptComps.length === comps.length || !keptComps.length) return mb;

  const out = new MeshBuilder(1e-4);
  const vMap = new Int32Array(nV).fill(-1);
  for (const comp of keptComps) {
    for (const [ia, ib, ic] of comp.faces) {
      const mapV = (vi) => {
        if (vMap[vi] < 0) {
          vMap[vi] = out.verts.length;
          out.verts.push([mb.verts[vi][0], mb.verts[vi][1], mb.verts[vi][2]]);
        }
        return vMap[vi];
      };
      out.faces.push([mapV(ia), mapV(ib), mapV(ic)]);
    }
  }
  return out;
}

/**
 * Convenience generic entry point for a single MeshBuilder already in mm (e.g. STL2LEČO).
 */
export function legalizeSliceMesh(mb, opts = {}) {
  const mat = (opts && opts.material === 'grass') ? 'grass' : (opts && opts.material === 'metal' ? 'metal' : 'concrete');
  const treatAsSolid = Boolean(opts && opts.treatAsSolid);
  const srcMb = treatAsSolid ? stripInternalCavityShells(mb) : mb;
  return sliceShellsIntoLegoPieces([{ key: mat, role: 'body', mb: srcMb }], [], {
    mmPerM: 1.0,
    centerXY: [0, 0],
    allowAutoBaseSocket: true,
    autoBlockFromMesh: true,
    ...opts,
  });
}

function _sliceShellsIntoLegoPiecesImpl(concreteRaw, topAddonRaw, fitOpts, csg) {
  const fit = normalizeLegoFit(fitOpts);
  // Volba "Study na střeše": top-study na stropnici i na záhozu.
  const roofStudsOpt = !!(fitOpts && fitOpts.roofStuds);
  const bottomAntistudsOpt = Boolean(fitOpts && fitOpts.bottomAntistuds);
  const allowAutoBaseSocket = Boolean(fitOpts && fitOpts.allowAutoBaseSocket);
  const mmPerM = (fitOpts && fitOpts.mmPerM > 0) ? fitOpts.mmPerM : 1.0;
  const centerXY = (fitOpts && Array.isArray(fitOpts.centerXY)) ? fitOpts.centerXY : [0, 0];
  const scaleDenom = (fitOpts && fitOpts.scaleDenom > 0) ? fitOpts.scaleDenom : 48;
  const isCorrugated = Boolean(fitOpts && fitOpts.isCorrugated);
  const allowMultiLayerRoofStuds = Boolean(fitOpts && fitOpts.allowMultiLayerRoofStuds);
  const thinDenseCore = Boolean(fitOpts && fitOpts.thinDenseCore);
  // Hlášení rop2stl #9: collect engine-placed LEČO studs/sockets automatically from MeshBuilder._lecoJoints
  // (transformed by scaleMeshToMm into slicer mm space) + optional explicit fitOpts.avoidJointPts fallback.
  const explicitAvoidPts = Array.isArray(fitOpts && fitOpts.avoidJointPts)
    ? fitOpts.avoidJointPts.filter((a) => Array.isArray(a) && a.length >= 4 &&
        Number.isFinite(a[0]) && Number.isFinite(a[1]) && Number.isFinite(a[2]) && Number.isFinite(a[3]))
    : [];
  const jointClearMm = Math.max(fit.studR, fit.sockR) + 0.36;

  const allRaw = [...concreteRaw, ...topAddonRaw];
  if (!allRaw.length) return null;

  let globalMinZ = Infinity;
  for (const item of allRaw) {
    for (const v of item.mb.verts) {
      const zm = v[2] * mmPerM;
      if (zm < globalMinZ) globalMinZ = zm;
    }
  }

  const mkShell = (item) => {
    const mb = scaleMeshToMm(item.mb, mmPerM, centerXY, globalMinZ);
    const bb = meshBBox(mb);
    const ray = buildPieceRay(mb, bb);
    const joints = Array.isArray(mb._lecoJoints) ? mb._lecoJoints.slice() : [];
    return { key: item.key, role: item.role, mb, bb, ray, joints };
  };

  const concreteShells = concreteRaw.map(mkShell);
  const addonShells = topAddonRaw.map(mkShell);
  const activePeriscopes = Array.isArray(fitOpts && fitOpts.activePeriscopes)
    ? fitOpts.activePeriscopes
    : [];
  if (activePeriscopes.length && typeof fitOpts.onStripPeriscopes === 'function') {
    for (const sh of concreteShells) fitOpts.onStripPeriscopes(sh, activePeriscopes);
  }
  // Pre-union overlapping sub-shells (e.g. embrasure frames, buttresses, vaulted arches, 128-shell TO-Srub)
  // via Manifold CSG so sliced pieces are 100% single-shell and overlapping sub-shells never plug sockets!
  if (csg) {
    for (const sh of [...concreteShells, ...addonShells]) {
      const cleaned = cleanUnionMeshCsg(csg, sh.mb, 1e-4, 0.01);
      if (cleaned !== sh.mb && cleaned.faces.length) {
        sh.mb = cleaned;
        sh.bb = meshBBox(cleaned);
        sh.ray = buildPieceRay(cleaned, sh.bb);
      }
    }
  }

  // Ensure flat-bottom thin roof turf (`C-180`, 1:60-1:48 LO37) has enough vertical margin for blind anti-studs
  let grassShell = addonShells.find(s => s.role === 'grass' && (s.bb.maxZ - s.bb.minZ) >= 1.6) || null;
  if (grassShell && (grassShell.bb.maxZ - grassShell.bb.minZ) < 3.45) {
    const zMinG = grassShell.bb.minZ;
    let botMin = Infinity, botMax = -Infinity;
    for (let fx = 0.25; fx <= 0.75; fx += 0.25) {
      for (let fy = 0.25; fy <= 0.75; fy += 0.25) {
        const px = grassShell.bb.minX + fx * (grassShell.bb.maxX - grassShell.bb.minX);
        const py = grassShell.bb.minY + fy * (grassShell.bb.maxY - grassShell.bb.minY);
        const hh = verticalRayHits(grassShell.ray, px, py);
        if (hh && hh.length >= 2) {
          if (hh[0] < botMin) botMin = hh[0];
          if (hh[0] > botMax) botMax = hh[0];
        }
      }
    }
    if (Number.isFinite(botMin) && (botMax - botMin) < 0.28) {
      const curSpan = grassShell.bb.maxZ - zMinG;
      const zScale = 3.55 / Math.max(1.6, curSpan);
      for (const v of grassShell.mb.verts) {
        if (v[2] > zMinG) v[2] = zMinG + (v[2] - zMinG) * zScale;
      }
      if (grassShell.joints.length) {
        for (const j of grassShell.joints) {
          if (j.z0 > zMinG) j.z0 = zMinG + (j.z0 - zMinG) * zScale;
          if (j.z1 > zMinG) j.z1 = zMinG + (j.z1 - zMinG) * zScale;
        }
      }
      grassShell.bb = meshBBox(grassShell.mb);
      grassShell.ray = buildPieceRay(grassShell.mb, grassShell.bb);
    }
  }

  const allShells = [...concreteShells, ...addonShells];
  // Unified slicer-space list of engine-placed LEČO joints (auto-tracked via MeshBuilder._lecoJoints,
  // falling back to explicit fitOpts.avoidJointPts shifted by centerXY/globalMinZ if no _lecoJoints exist).
  const avoidJointPts = [];
  for (const sh of allShells) {
    for (const j of sh.joints) avoidJointPts.push([j.x, j.y, j.z0, j.z1]);
  }
  if (!avoidJointPts.length && explicitAvoidPts.length) {
    for (const [px, py, pz0, pz1] of explicitAvoidPts) {
      avoidJointPts.push([px - centerXY[0], py - centerXY[1], pz0 - globalMinZ, pz1 - globalMinZ]);
    }
  }

  let gMinX = Infinity, gMaxX = -Infinity;
  let gMinY = Infinity, gMaxY = -Infinity;
  let gMinZ = Infinity, gMaxZ = -Infinity;
  for (const sh of allShells) {
    if (sh.bb.minX < gMinX) gMinX = sh.bb.minX; if (sh.bb.maxX > gMaxX) gMaxX = sh.bb.maxX;
    if (sh.bb.minY < gMinY) gMinY = sh.bb.minY; if (sh.bb.maxY > gMaxY) gMaxY = sh.bb.maxY;
    if (sh.bb.minZ < gMinZ) gMinZ = sh.bb.minZ; if (sh.bb.maxZ > gMaxZ) gMaxZ = sh.bb.maxZ;
  }
  const spanX = gMaxX - gMinX;
  const spanY = gMaxY - gMinY;

  // Global 8.0 mm LEČO stud grid centered on bunker — when engine-placed LEČO studs exist,
  // align originX/originY so cut planes sit at exact +4 mm midpoints between engine studs!
  const nxGrid = Math.max(1, Math.round(spanX / LEGO_BRICK_PITCH));
  const nyGrid = Math.max(1, Math.round(spanY / LEGO_BRICK_PITCH));
  let originX = (gMinX + gMaxX) / 2 - (nxGrid * LEGO_BRICK_PITCH) / 2;
  let originY = (gMinY + gMaxY) / 2 - (nyGrid * LEGO_BRICK_PITCH) / 2;
  if (avoidJointPts.length) {
    originX = alignOriginToJointPhase(originX, avoidJointPts.map(p => p[0]), LEGO_BRICK_PITCH);
    originY = alignOriginToJointPhase(originY, avoidJointPts.map(p => p[1]), LEGO_BRICK_PITCH);
  }

  const maxSpanXY = Math.max(spanX, spanY);
  const spanZ = gMaxZ - gMinZ;
  const autoBlockMm = (fitOpts && fitOpts.autoBlockFromMesh)
    ? (maxSpanXY > 420 ? 112 : maxSpanXY > 280 ? 80 : maxSpanXY > 180 ? 56 : maxSpanXY > 120 ? 48 : 32)
    : (spanX > 600 ? 112 : spanX > 420 ? 88 : spanX > 280 ? 64 : (scaleDenom <= 35 ? 48 : 40));
  const totalFaces = allShells.reduce((acc, sh) => acc + sh.mb.faces.length, 0);
  const targetBlockMm = (fitOpts && fitOpts.blockStepMm)
    || ((fitOpts && fitOpts.autoBlockFromMesh && totalFaces > 50000) ? Math.max(64, autoBlockMm) : autoBlockMm);
  const staggerXMm = Math.round((targetBlockMm / 2) / LEGO_BRICK_PITCH) * LEGO_BRICK_PITCH;
  const staggerYMm = Math.max(16, Math.round((targetBlockMm * 0.4) / LEGO_BRICK_PITCH) * LEGO_BRICK_PITCH);
  const targetDz = (fitOpts && fitOpts.layerHeightMm)
    || ((fitOpts && fitOpts.autoBlockFromMesh)
      ? (spanZ > 220 ? 32.0 : spanZ > 120 ? 22.4 : spanZ > 28 ? 12.8 : 9.6)
      : (spanZ > 220 ? 32.0 : (scaleDenom <= 35 ? 19.2 : 16.0)));

  // Precompute true horizontal contact plane between adjacent shells (handles hanging visors/skirts like C-180!)
  const shellContacts = [];
  const shellNativeSeams = [];
  for (let si = 0; si < concreteShells.length - 1; si++) {
    const loSh = concreteShells[si];
    const hiSh = concreteShells[si + 1];
    const cz = findShellContactZ(loSh, hiSh);
    shellContacts.push(cz);
    // Detect native pre-studded engine interlock at this shell boundary (e.g. korpus rim studs <-> strecha rim sockets):
    // preserve them intact instead of chopping at contactZ ± 0.08 and double-carving mismatched slicer joints!
    const loStuds = loSh.joints.filter(j => j.kind === 'stud' && Math.abs(j.z0 - cz) <= 0.45);
    const hiSocks = hiSh.joints.filter(j => j.kind === 'socket' && Math.abs(j.z0 - cz) <= 0.45);
    const matedStuds = [];
    const matedSocks = [];
    for (const s of loStuds) {
      const m = hiSocks.find(k => Math.hypot(s.x - k.x, s.y - k.y) <= 0.45);
      if (m) { matedStuds.push(s); matedSocks.push(m); }
    }
    shellNativeSeams.push(matedStuds.length >= 2 ? { contactZ: cz, topStuds: matedStuds, botSockets: matedSocks } : null);
  }

  // Build ordered list of horizontal layer specs across the unified concrete stack!
  const layers = [];
  for (let si = 0; si < concreteShells.length; si++) {
    const sh = concreteShells[si];
    const prevSh = si > 0 ? concreteShells[si - 1] : null;
    const nextSh = si < concreteShells.length - 1 ? concreteShells[si + 1] : null;
    const prevContactZ = prevSh ? shellContacts[si - 1] : null;
    const nextContactZ = nextSh ? shellContacts[si] : null;
    const prevNative = prevSh ? shellNativeSeams[si - 1] : null;
    const nextNative = nextSh ? shellNativeSeams[si] : null;
    const hasHangingBot = prevSh !== null && !prevNative && sh.bb.minZ < prevContactZ - 0.15;

    const zStart = prevSh ? (prevNative || hasHangingBot ? prevContactZ : (prevContactZ + 0.08)) : sh.bb.minZ;
    const zEnd = nextSh ? (nextNative ? nextContactZ : (nextContactZ - 0.08)) : findMainRoofTopZ(sh.ray, sh.bb);
    const shSpan = Math.max(1, zEnd - zStart);

    const minCourseH = 9.6;
    let internalCuts = chooseOptimalZCutPlanes(sh, zStart, zEnd, targetDz, minCourseH);
    // Hlášení rop2stl #9: a horizontal z-cut slicing straight through a standing engine stud or socket band
    // is avoided when alternatives exist.
    if (avoidJointPts.length && internalCuts.length) {
      const safe = internalCuts.filter((z) => !avoidJointPts.some(([, , z0, z1]) => z > z0 - 0.55 && z < z1 + 0.55));
      if (safe.length) internalCuts = safe;
    }
    const nCourses = internalCuts.length + 1;

    for (let ci = 0; ci < nCourses; ci++) {
      const isFirstInShell = ci === 0;
      const isLastInShell = ci === nCourses - 1;
      const useNativeBot = isFirstInShell && Boolean(prevNative);
      const useNativeTop = isLastInShell && Boolean(nextNative);
      const zBotCut = isFirstInShell ? (prevSh && !useNativeBot ? zStart : null) : internalCuts[ci - 1];
      const zTopCut = isLastInShell ? (nextSh && !useNativeTop ? zEnd : null) : internalCuts[ci];

      layers.push({
        sh,
        zBotCut,
        zTopCut,
        preserveHangingBot: isFirstInShell && hasHangingBot,
        nativeBotJoints: useNativeBot ? prevNative.botSockets : [],
        nativeTopJoints: useNativeTop ? nextNative.topStuds : [],
        nativeTopZ: useNativeTop ? nextNative.contactZ : null,
        botMateSh: isFirstInShell ? prevSh : sh,
        topMateSh: isLastInShell ? nextSh : sh,
        botSeamZ: isFirstInShell && prevSh ? (useNativeBot ? prevContactZ : (prevContactZ - 0.08)) : zBotCut,
        topSeamZ: isLastInShell && nextSh ? (useNativeTop ? nextContactZ : (nextContactZ + 0.08)) : zTopCut,
      });
    }
  }

  // Precompute staggered XY cut planes & EXACT concentric joint points for every seam `k`,
  // dropping any internal Z-cut that fails to produce >= 1 valid stud/anti-stud joint!
  let layerXCuts = [];
  let layerYCuts = [];
  let seamJoints = [];
  const maxRSlot = activePeriscopes.length ? Math.max(...activePeriscopes.map(p => p.rSlot)) : 0;
  const pXs = activePeriscopes.map(p => p.px);
  const pYs = activePeriscopes.map(p => p.py);

  const rebuildCutsAndSeams = () => {
    layerXCuts = [];
    layerYCuts = [];
    for (let iz = 0; iz < layers.length; iz++) {
      const isOdd = (iz % 2) === 1;
      let xc = buildGridCuts(gMinX, gMaxX, originX, targetBlockMm, isOdd ? staggerXMm : 0, 20);
      let yc = buildGridCuts(gMinY, gMaxY, originY, targetBlockMm, isOdd ? staggerYMm : 0, 20);
      if (activePeriscopes.length && iz >= Math.max(0, layers.length - 2)) {
        xc = nudgeCutsAwayFromPoints(xc, pXs, maxRSlot + 2.8, gMinX, gMaxX);
        yc = nudgeCutsAwayFromPoints(yc, pYs, maxRSlot + 2.8, gMinY, gMaxY);
      }
      const Lsh = layers[iz].sh;
      xc = nudgeCutsAwayFromParallelWalls(xc, 0, Lsh.mb, 5.8, Lsh.bb.minX, Lsh.bb.maxX, Lsh.role === 'strecha' ? null : [layers[iz].zBotCut, layers[iz].zTopCut]);
      yc = nudgeCutsAwayFromParallelWalls(yc, 1, Lsh.mb, 5.8, Lsh.bb.minY, Lsh.bb.maxY, Lsh.role === 'strecha' ? null : [layers[iz].zBotCut, layers[iz].zTopCut]);
      // Hlášení rop2stl #9: the layer's x/y cuts must fall between engine studs whose
      // z-band overlaps this layer — otherwise the vertical cut bisects the stud ring.
      if (avoidJointPts.length) {
        const zLo = (layers[iz].zBotCut != null ? layers[iz].zBotCut : Lsh.bb.minZ) - 0.4;
        const zHi = (layers[iz].zTopCut != null ? layers[iz].zTopCut : Lsh.bb.maxZ) + 0.4;
        const sxPts = [], syPts = [];
        for (const [px, py, pz0, pz1] of avoidJointPts) {
          if (pz1 >= zLo && pz0 <= zHi) { sxPts.push(px); syPts.push(py); }
        }
        if (sxPts.length) xc = nudgeCutsBetweenJointGaps(xc, sxPts, jointClearMm, gMinX, gMaxX);
        if (syPts.length) yc = nudgeCutsBetweenJointGaps(yc, syPts, jointClearMm, gMinY, gMaxY);
      }
      layerXCuts.push(xc);
      layerYCuts.push(yc);
    }
    seamJoints = [];
    for (let k = 0; k < layers.length - 1; k++) {
      const lo = layers[k];
      const hi = layers[k + 1];
      if (lo.nativeTopJoints.length > 0 && hi.nativeBotJoints.length > 0) {
        seamJoints.push([]);
        continue;
      }
      const zBotSeam = lo.zTopCut;
      const zTopSeam = hi.zBotCut;
      const avoidX = [...layerXCuts[k], ...layerXCuts[k + 1]];
      const avoidY = [...layerYCuts[k], ...layerYCuts[k + 1]];
      const zTopProbe = hi.preserveHangingBot ? (zTopSeam + 0.08) : zTopSeam;
      const rawPts = validateSeamJointPoints(
        lo.sh.ray, zBotSeam - 1.5, zBotSeam,
        hi.sh.ray, zTopProbe, zTopProbe + LEGO_SOCK_H + 0.9,
        {
          minX: Math.max(lo.sh.bb.minX, hi.sh.bb.minX),
          maxX: Math.min(lo.sh.bb.maxX, hi.sh.bb.maxX),
          minY: Math.max(lo.sh.bb.minY, hi.sh.bb.minY),
          maxY: Math.min(lo.sh.bb.maxY, hi.sh.bb.maxY),
        },
        originX, originY,
        { thinDenseCore, avoidXCuts: avoidX, avoidYCuts: avoidY, minCutMargin: 3.15, studR: fit.studR, sockR: fit.sockR }
      );
      seamJoints.push(thinSeamPointsUniform(rawPts, 240));
    }
  };

  rebuildCutsAndSeams();
  for (let guard = 0; guard < 12; guard++) {
    let emptyInternalIdx = -1;
    for (let k = 0; k < seamJoints.length; k++) {
      if (seamJoints[k].length === 0 && layers[k].sh === layers[k + 1].sh) {
        emptyInternalIdx = k;
        break;
      }
    }
    if (emptyInternalIdx === -1) break;
    const lo = layers[emptyInternalIdx];
    const hi = layers[emptyInternalIdx + 1];
    lo.zTopCut = hi.zTopCut;
    lo.nativeTopJoints = hi.nativeTopJoints;
    lo.nativeTopZ = hi.nativeTopZ;
    lo.topMateSh = hi.topMateSh;
    lo.topSeamZ = hi.topSeamZ;
    layers.splice(emptyInternalIdx + 1, 1);
    rebuildCutsAndSeams();
  }

  const pieces = [];
  let totalStuds = 0;

  // Slice every concrete layer with guaranteed bottom sockets (iz > 0) and top studs (iz < nLayers - 1)!
  for (let iz = 0; iz < layers.length; iz++) {
    const L = layers[iz];
    let bandMb = L.sh.mb;
    if (L.zBotCut !== null && !L.preserveHangingBot && L.sh.bb.minZ < L.zBotCut - 0.6) {
      bandMb = clipMeshByPlane(bandMb, 2, L.zBotCut - 0.5, true).mesh;
    }
    if (!bandMb.faces.length) continue;
    if (L.zTopCut !== null && L.sh.bb.maxZ > L.zTopCut + 0.6) {
      bandMb = clipMeshByPlane(bandMb, 2, L.zTopCut + 0.5, false).mesh;
    }
    if (!bandMb.faces.length) continue;

    const botPts = iz > 0 ? seamJoints[iz - 1] : [];
    const topPts = iz < layers.length - 1 ? seamJoints[iz] : [];
    const requireBot = iz > 0 && (botPts.length > 0 || L.nativeBotJoints.length > 0);
    const requireTop = iz < layers.length - 1 && (topPts.length > 0 || L.nativeTopJoints.length > 0);
    const nativeOpts = (L.nativeBotJoints.length || L.nativeTopJoints.length)
      ? { nativeBotJoints: L.nativeBotJoints, nativeTopJoints: L.nativeTopJoints, nativeTopZ: L.nativeTopZ }
      : null;

    // Partition bandMb into intrinsic physical rigid bodies FIRST so freestanding interior partition
    // walls never block outer perimeter slicing, and every physical brick becomes its own separate piece!
    const bandBodies = extractRigidBodyMeshes(bandMb);
    const blocks = [];
    for (const bodyMb of bandBodies) {
      const bodyBb = meshBBox(bodyMb);
      const bodyW = bodyBb.maxX - bodyBb.minX;
      const bodyD = bodyBb.maxY - bodyBb.minY;
      const intrinsicMinSide = Math.max(5.8, Math.min(7.5, Math.min(bodyW, bodyD) - 0.15));
      const bodyXCuts = layerXCuts[iz].filter(c => c > bodyBb.minX + 9.6 && c < bodyBb.maxX - 9.6);
      const bodyYCuts = layerYCuts[iz].filter(c => c > bodyBb.minY + 9.6 && c < bodyBb.maxY - 9.6);
      const subBlks = sliceBandGuaranteedConnected(
        bodyMb, bodyXCuts, bodyYCuts,
        L.zBotCut, L.zTopCut, botPts, topPts,
        requireBot, requireTop, L.preserveHangingBot, fit, intrinsicMinSide, nativeOpts
      );
      for (const sb of subBlks) blocks.push(sb);
    }

    for (const blk of blocks) {
      if (!blk.qa.watertight) continue;
      totalStuds += blk.topStuds;
      pieces.push({
        id: pieces.length,
        iz,
        role: L.sh.role,
        mat: L.sh.key,
        mesh: blk.mb,
        qa: blk.qa,
        bbox: blk.bb,
        botSockets: blk.botSockets,
        topStuds: blk.topStuds,
        topSlots: 0,
        botPegs: 0,
        botJointPts: blk.botJointPts || [],
        topJointPts: blk.topJointPts || [],
        exposedTopStudPts: [],
        slotPts: [],
        hadBotCut: blk.hadBotCut,
        hadTopCut: blk.hadTopCut,
        zBotCut: L.zBotCut,
        zTopCut: L.zTopCut,
        preserveHangingBot: L.preserveHangingBot,
        components: blk.components,
        wMm: +(blk.bb.maxX - blk.bb.minX).toFixed(1),
        dMm: +(blk.bb.maxY - blk.bb.minY).toFixed(1),
        hMm: +(blk.bb.maxZ - blk.bb.minZ).toFixed(1),
        cxMm: (blk.bb.minX + blk.bb.maxX) / 2,
        cyMm: (blk.bb.minY + blk.bb.maxY) / 2,
        czMm: (blk.bb.minZ + blk.bb.maxZ) / 2,
        _xyMb: blk.xyMb,
        _preTopMb: blk.preTopMb,
      });
    }
  }

  // Pass 2: Symmetric 2-way concrete-to-concrete 1-to-1 seam synchronization!
  // Repair carves (studs/sockets) must keep the full joint ring inside the piece footprint (hlášení #9).
  const jE = Math.max(fit.studR, fit.sockR) + 0.36;
  let interlockRepaired = 0;
  for (let iz = 0; iz < layers.length - 1; iz++) {
    if (layers[iz].nativeTopJoints.length > 0 && layers[iz + 1].nativeBotJoints.length > 0) continue;
    const lows = pieces.filter(p => p.iz === iz);
    const highs = pieces.filter(p => p.iz === iz + 1);
    if (!lows.length || !highs.length) continue;
    const lowRays = lows.map(l => ({ p: l, ray: buildPieceRay(l.mesh, l.bbox), keptTop: null }));
    const highRays = highs.map(h => ({ p: h, ray: buildPieceRay(h.mesh, h.bbox), keptBot: [...h.botJointPts] }));

    // 2a. Check every lower piece top stud -> upper piece bottom socket (check botJointPts FIRST!)
    for (const lr of lowRays) {
      const lo = lr.p;
      if (!lo.topJointPts.length) { lr.keptTop = []; continue; }
      const kept = [];
      for (const pt of lo.topJointPts) {
        const [sx, sy, sz] = pt;
        const zS = sz === undefined ? lo.zTopCut : sz;
        // 1) Already mated socket in upper layer?
        const matedHr = highRays.find(hr =>
          sx >= hr.p.bbox.minX - 0.2 && sx <= hr.p.bbox.maxX + 0.2 &&
          sy >= hr.p.bbox.minY - 0.2 && sy <= hr.p.bbox.maxY + 0.2 &&
          hr.keptBot.some(([ax, ay, az]) =>
            Math.abs(ax - sx) <= 0.45 && Math.abs(ay - sy) <= 0.45 && Math.abs((az ?? zS) - zS) <= 0.55
          )
        );
        if (matedHr) {
          kept.push(pt);
          continue;
        }
        // 2) Covered solidly by an upper piece without socket yet? Try carving!
        const coverHr = highRays.find(hr => {
          const hb = hr.p.bbox;
          if (sx < hb.minX + jE || sx > hb.maxX - jE || sy < hb.minY + jE || sy > hb.maxY - jE) return false;
          const hh = verticalRayHits(hr.ray, sx, sy);
          return hh && hh.length >= 2 && Math.abs(hh[0] - zS) <= 0.45;
        });
        if (!coverHr) continue;
        const zCarve = coverHr.p.zBotCut !== null ? coverHr.p.zBotCut : zS;
        const resC = carveSocketsIntoCoplanarBottom(coverHr.p.mesh, zCarve, [[sx, sy]], fit);
        const qaC = resC.studCount > 0 ? resC.mesh.verifyManifold() : null;
        if (qaC && qaC.watertight) {
          coverHr.p.mesh = resC.mesh;
          coverHr.p.qa = qaC;
          coverHr.p.botSockets += resC.studCount;
          coverHr.p.botJointPts.push(...(resC.jointPts || []));
          coverHr.keptBot.push(...(resC.jointPts || []));
          coverHr.ray = buildPieceRay(coverHr.p.mesh, coverHr.p.bbox);
          interlockRepaired += resC.studCount;
          kept.push(pt);
        }
      }
      lr.keptTop = kept;
    }

    // 2b. Check every upper piece bottom socket -> must match surviving lower stud (carve stud if missing, or strip socket!)
    for (const hr of highRays) {
      const hi = hr.p;
      const validBot = [];
      for (const bpt of hi.botJointPts) {
        const [bx, by, bz] = bpt;
        const matchedLr = lowRays.find(lr =>
          lr.keptTop.some(([tx, ty, tz]) =>
            Math.abs(tx - bx) <= 0.45 && Math.abs(ty - by) <= 0.45 && Math.abs((tz ?? bz) - bz) <= 0.55
          )
        );
        if (matchedLr) {
          validBot.push(bpt);
          continue;
        }
        const coverLr = lowRays.find(lr => {
          const lb = lr.p.bbox;
          return bx > lb.minX + jE && bx < lb.maxX - jE && by > lb.minY + jE && by < lb.maxY - jE && lr.p.hadTopCut;
        });
        if (coverLr && coverLr.p.zTopCut !== null) {
          const resS = carvePlanarSurfaceJoints(coverLr.p.mesh, coverLr.ray, 'top', [{ x: bx, y: by, r: fit.studR, depth: LEGO_STUD_H, isStud: true }], { zTarget: coverLr.p.zTopCut, zTol: 0.14 });
          const qaS = resS.count > 0 ? resS.mesh.verifyManifold() : null;
          if (qaS && qaS.watertight) {
            coverLr.p.mesh = resS.mesh;
            coverLr.p.qa = qaS;
            coverLr.p.bbox = meshBBox(resS.mesh);
            coverLr.p.topStuds += resS.count;
            coverLr.p.topJointPts.push(...resS.jointPts.map(([x, y, z]) => [x, y, z]));
            coverLr.keptTop.push(...resS.jointPts.map(([x, y, z]) => [x, y, z]));
            coverLr.ray = buildPieceRay(coverLr.p.mesh, coverLr.p.bbox);
            totalStuds += resS.count;
            interlockRepaired += resS.count;
            validBot.push(bpt);
            continue;
          }
        }
      }
      hr.keptBot = validBot;
    }

    // 2c. Rebuild any low piece that dropped uncovered studs, or any high piece that dropped unmated sockets
    for (const lr of lowRays) {
      const lo = lr.p;
      if (lr.keptTop.length < lo.topJointPts.length && lo._xyMb && lo.hadTopCut && lo.zTopCut !== null) {
        let mb = lo._xyMb;
        if (lo.hadBotCut && lo.zBotCut !== null) {
          const resB = lo.preserveHangingBot
            ? carveSocketsIntoCoplanarBottom(mb, lo.zBotCut, lo.botJointPts.map(([x, y]) => [x, y]), fit)
            : clipMeshByPlane(mb, 2, lo.zBotCut, true, { mode: 'sockets', candidatePts: lo.botJointPts.map(([x, y]) => [x, y]), studR: fit.studR, sockR: fit.sockR });
          mb = resB.mesh;
          lo.botSockets = resB.studCount;
          lo.botJointPts = resB.jointPts || [];
        }
        const prevT = lo.topStuds;
        const resT = clipMeshByPlane(mb, 2, lo.zTopCut, false, {
          mode: 'studs',
          candidatePts: lr.keptTop.map(([x, y]) => [x, y]),
          studR: fit.studR,
          sockR: fit.sockR,
        });
        const qaT = resT.mesh.faces.length ? resT.mesh.verifyManifold() : null;
        if (qaT && qaT.watertight) {
          lo.mesh = resT.mesh;
          lo.qa = qaT;
          lo.bbox = meshBBox(resT.mesh);
          lo.topStuds = resT.studCount;
          lo.topJointPts = resT.jointPts || [];
          totalStuds += (resT.studCount - prevT);
        }
      }
    }
    for (const hr of highRays) {
      const hi = hr.p;
      hr.keptBot = hr.keptBot.filter(([bx, by, bz]) =>
        lowRays.some(lr => (lr.p.topJointPts || []).some(([tx, ty, tz]) =>
          Math.abs(tx - bx) <= 0.45 && Math.abs(ty - by) <= 0.45 && Math.abs((tz ?? bz) - bz) <= 0.55
        ))
      );
      if (hr.keptBot.length < hi.botJointPts.length && hi._xyMb && hi.hadBotCut && hi.zBotCut !== null) {
        let mb = hi._xyMb;
        const resB = hi.preserveHangingBot
          ? carveSocketsIntoCoplanarBottom(mb, hi.zBotCut, hr.keptBot.map(([x, y]) => [x, y]), fit)
          : clipMeshByPlane(mb, 2, hi.zBotCut, true, { mode: 'sockets', candidatePts: hr.keptBot.map(([x, y]) => [x, y]), studR: fit.studR, sockR: fit.sockR });
        mb = resB.mesh;
        if (hi.hadTopCut && hi.zTopCut !== null) {
          const prevT = hi.topStuds;
          const resT = clipMeshByPlane(mb, 2, hi.zTopCut, false, { mode: 'studs', candidatePts: hi.topJointPts.map(([x, y]) => [x, y]), studR: fit.studR, sockR: fit.sockR });
          mb = resT.mesh;
          hi.topStuds = resT.studCount;
          hi.topJointPts = resT.jointPts || [];
          totalStuds += (resT.studCount - prevT);
        }
        const qaHi = mb.faces.length ? mb.verifyManifold() : null;
        if (qaHi && qaHi.watertight) {
          hi.mesh = mb;
          hi.qa = qaHi;
          hi.bbox = meshBBox(mb);
          hi.botSockets = resB.studCount;
          hi.botJointPts = resB.jointPts || [];
        }
      }
    }
  }

  // Pass 2d: Direct local mated-pair repair for freestanding pillars, narrow walls, detached cut-cap islands,
  // and protruding T/L-wall peninsulas that missed global seamJoints!
  const tryCarveLocalMatedPair = (lo, hi, restrictBox = null) => {
    if (!lo || !hi || lo === hi) return 0;
    if (lo.zTopCut === null || hi.zBotCut === null || Math.abs(lo.zTopCut - hi.zBotCut) > 0.35) return 0;
    const minM = Math.max(fit.studR, fit.sockR) + 0.22;
    let rawOx0 = Math.max(lo.bbox.minX, hi.bbox.minX);
    let rawOx1 = Math.min(lo.bbox.maxX, hi.bbox.maxX);
    let rawOy0 = Math.max(lo.bbox.minY, hi.bbox.minY);
    let rawOy1 = Math.min(lo.bbox.maxY, hi.bbox.maxY);
    if (restrictBox) {
      rawOx0 = Math.max(rawOx0, restrictBox.minX);
      rawOx1 = Math.min(rawOx1, restrictBox.maxX);
      rawOy0 = Math.max(rawOy0, restrictBox.minY);
      rawOy1 = Math.min(rawOy1, restrictBox.maxY);
    }
    const ox0 = rawOx0 + minM;
    const ox1 = rawOx1 - minM;
    const oy0 = rawOy0 + minM;
    const oy1 = rawOy1 - minM;
    if (ox0 > ox1 + 0.05 || oy0 > oy1 + 0.05) return 0;

    const loRay = buildPieceRay(lo.mesh, lo.bbox);
    const hiRay = buildPieceRay(hi.mesh, hi.bbox);
    const cx = (ox0 + ox1) / 2;
    const cy = (oy0 + oy1) / 2;
    const fullSpanX = rawOx1 - rawOx0;
    const fullSpanY = rawOy1 - rawOy0;
    const prefDx = (fullSpanX >= fullSpanY && fullSpanX >= 10.0 && fullSpanY < 12.0) ? Math.min(8.5, (ox1 - ox0) * 0.38) : 0;
    const prefDy = (fullSpanY > fullSpanX && fullSpanY >= 10.0 && fullSpanX < 12.0) ? Math.min(8.5, (oy1 - oy0) * 0.38) : 0;

    const ringOffs = [[0, 0]];
    for (let k = 0; k < 8; k++) {
      const a = (k / 8) * Math.PI * 2;
      ringOffs.push([minM * Math.cos(a), minM * Math.sin(a)]);
    }
    const cands = [];
    const step = 0.55;
    for (let y = oy0; y <= oy1 + 1e-6; y += step) {
      const gy = Math.min(oy1, y);
      for (let x = ox0; x <= ox1 + 1e-6; x += step) {
        const gx = Math.min(ox1, x);
        if ((lo.topJointPts || []).some(([tx, ty]) => Math.hypot(tx - gx, ty - gy) < 7.2)) continue;
        if ((hi.botJointPts || []).some(([bx, by]) => Math.hypot(bx - gx, by - gy) < 7.2)) continue;
        let ringOk = true;
        for (let rk = 0; rk < ringOffs.length; rk++) {
          const px = gx + ringOffs[rk][0];
          const py = gy + ringOffs[rk][1];
          if (!isContinuouslySolidZ(loRay, px, py, lo.zTopCut - 1.2, lo.zTopCut - 0.05) ||
              !isContinuouslySolidZ(hiRay, px, py, hi.zBotCut + 0.05, hi.zBotCut + fit.sockH + 0.45)) {
            ringOk = false;
            break;
          }
        }
        if (!ringOk) continue;
        const dPref = Math.min(
          Math.hypot(gx - (cx + prefDx), gy - (cy + prefDy)),
          Math.hypot(gx - (cx - prefDx), gy - (cy - prefDy))
        );
        const shortClear = fullSpanX <= fullSpanY
          ? Math.min(gx - rawOx0, rawOx1 - gx)
          : Math.min(gy - rawOy0, rawOy1 - gy);
        cands.push({ gx, gy, score: shortClear * 4.0 - dPref * 0.35 });
      }
    }
    cands.sort((a, b) => b.score - a.score);

    for (let ci = 0; ci < Math.min(cands.length, 64); ci++) {
      const { gx, gy } = cands[ci];
      const resS = carvePlanarSurfaceJoints(
        lo.mesh, loRay, 'top',
        [{ x: gx, y: gy, r: fit.studR, depth: LEGO_STUD_H, isStud: true }],
        { zTarget: lo.zTopCut, zTol: 0.16 }
      );
      const qaS = resS.count === 1 ? resS.mesh.verifyManifold() : null;
      if (!qaS || !qaS.watertight) continue;

      const resB = carveSocketsIntoCoplanarBottom(hi.mesh, hi.zBotCut, [[gx, gy]], fit);
      const qaB = resB.studCount === 1 ? resB.mesh.verifyManifold() : null;
      if (!qaB || !qaB.watertight) continue;

      const nextHiBot = [...(hi.botJointPts || []), ...(resB.jointPts || [])];
      if (!carveConeLogoOnBottom(resB.mesh, nextHiBot, fit.sockR, { dryRun: true }).placed) continue;

      lo.mesh = resS.mesh;
      lo.qa = qaS;
      lo.bbox = meshBBox(resS.mesh);
      lo.topStuds += 1;
      lo.topJointPts.push(...resS.jointPts.map(([x, y, z]) => [x, y, z]));
      lo._xyMb = null;
      lo._ray = null;

      hi.mesh = resB.mesh;
      hi.qa = qaB;
      hi.bbox = meshBBox(resB.mesh);
      hi.botSockets += 1;
      hi.botJointPts = nextHiBot;
      hi._xyMb = null;
      hi._ray = null;

      totalStuds += 1;
      interlockRepaired += 1;
      return 1;
    }
    return 0;
  };

  for (const p of pieces) {
    if (p.role === 'periscope' || p.role === 'hatch' || p.role === 'embrasure') continue;
    if (p.iz > 0 && p.botSockets === 0 && p.zBotCut !== null) {
      const candLows = pieces.filter(lo =>
        lo !== p && lo.iz < p.iz && lo.zTopCut !== null && Math.abs(lo.zTopCut - p.zBotCut) <= 0.35 &&
        lo.bbox.maxX > p.bbox.minX + 4.5 && lo.bbox.minX < p.bbox.maxX - 4.5 &&
        lo.bbox.maxY > p.bbox.minY + 4.5 && lo.bbox.minY < p.bbox.maxY - 4.5
      );
      for (const lo of candLows) {
        if (tryCarveLocalMatedPair(lo, p) > 0) break;
      }
    }
    if ((p.topStuds === 0 && (p.hadTopCut || p.botSockets === 0)) && p.zTopCut !== null) {
      const candHighs = pieces.filter(hi =>
        hi !== p && hi.iz > p.iz && hi.zBotCut !== null && Math.abs(hi.zBotCut - p.zTopCut) <= 0.35 &&
        hi.bbox.maxX > p.bbox.minX + 4.5 && hi.bbox.minX < p.bbox.maxX - 4.5 &&
        hi.bbox.maxY > p.bbox.minY + 4.5 && hi.bbox.minY < p.bbox.maxY - 4.5
      );
      for (const hi of candHighs) {
        if (tryCarveLocalMatedPair(p, hi) > 0) break;
      }
    }
  }

  // Pass 2d-islands: Pin every unpinned top/bottom cut-cap island & protruding T-wall pier (>= 5.65 mm wide)!
  for (const p of pieces) {
    if (p.role === 'periscope' || p.role === 'hatch' || p.role === 'embrasure') continue;
    if (p.zTopCut !== null) {
      const tPatches = extractCoplanarZPatches(p.mesh, p.zTopCut, true);
      const candHighs = pieces.filter(hi =>
        hi !== p && hi.iz > p.iz && hi.zBotCut !== null && Math.abs(hi.zBotCut - p.zTopCut) <= 0.35
      );
      for (const tp of tPatches) {
        if ((tp.maxX - tp.minX) < 5.65 || (tp.maxY - tp.minY) < 5.65 || tp.area < 30.0) continue;
        const inPatch = (p.topJointPts || []).filter(([sx, sy]) =>
          sx >= tp.minX - 0.3 && sx <= tp.maxX + 0.3 && sy >= tp.minY - 0.3 && sy <= tp.maxY + 0.3
        );
        if (inPatch.length === 0) {
          for (const hi of candHighs) {
            if (hi.bbox.maxX > tp.minX + 4.5 && hi.bbox.minX < tp.maxX - 4.5 &&
                hi.bbox.maxY > tp.minY + 4.5 && hi.bbox.minY < tp.maxY - 4.5) {
              if (tryCarveLocalMatedPair(p, hi, tp) > 0) break;
            }
          }
        } else if (tp.area >= 120.0) {
          // Check for any unpinned protruding peninsula/pier wing (> 18.5 mm from nearest stud on this patch)
          let farPt = null, farDist = 18.5;
          const stepF = Math.max(1, Math.floor(tp.faces.length / 40));
          for (let fi = 0; fi < tp.faces.length; fi += stepF) {
            const [ia, ib, ic] = p.mesh.faces[tp.faces[fi]];
            const fx = (p.mesh.verts[ia][0] + p.mesh.verts[ib][0] + p.mesh.verts[ic][0]) / 3;
            const fy = (p.mesh.verts[ia][1] + p.mesh.verts[ib][1] + p.mesh.verts[ic][1]) / 3;
            let minD = Infinity;
            for (const [sx, sy] of (p.topJointPts || [])) {
              const d = Math.hypot(fx - sx, fy - sy);
              if (d < minD) minD = d;
            }
            if (minD > farDist) { farDist = minD; farPt = [fx, fy]; }
          }
          if (farPt) {
            const penBox = { minX: farPt[0] - 10.5, maxX: farPt[0] + 10.5, minY: farPt[1] - 10.5, maxY: farPt[1] + 10.5 };
            for (const hi of candHighs) {
              if (hi.bbox.maxX > penBox.minX + 4.5 && hi.bbox.minX < penBox.maxX - 4.5 &&
                  hi.bbox.maxY > penBox.minY + 4.5 && hi.bbox.minY < penBox.maxY - 4.5) {
                if (tryCarveLocalMatedPair(p, hi, penBox) > 0) break;
              }
            }
          }
        }
      }
    }
  }

  // Pass 2e: Coplanar / 3D CSG welding for intrinsic thin walls & unpinned slivers
  interlockRepaired += weldZeroConnectorOrphans(pieces, csg);

  // Helper: locate exposed top concrete piece at (gx, gy) matching zExpect (works across flat, stepped lomeny, 10% sloped, crowned roofs!)
  const concretePieces = pieces.filter(p => p.mat === 'concrete');
  const ensurePieceRay = (p) => {
    if (!p._ray) p._ray = buildPieceRay(p.mesh, p.bbox);
    return p._ray;
  };
  const findExposedConcreteAt = (gx, gy, zExpect = null, tol = 0.48) => {
    let best = null;
    let bestDist = Infinity;
    for (const cP of concretePieces) {
      if (gx < cP.bbox.minX - 0.1 || gx > cP.bbox.maxX + 0.1 || gy < cP.bbox.minY - 0.1 || gy > cP.bbox.maxY + 0.1) continue;
      const ch = verticalRayHits(ensurePieceRay(cP), gx, gy);
      if (!ch || ch.length < 2) continue;
      const zCTop = ch[ch.length - 1];
      if (zExpect !== null) {
        const d = Math.abs(zCTop - zExpect);
        if (d <= tol && d < bestDist) {
          bestDist = d;
          best = { piece: cP, zCTop };
        }
      } else if (!best || zCTop > best.zCTop) {
        best = { piece: cP, zCTop };
      }
    }
    if (!best) return null;
    // Confirm NO other concrete piece covers (gx, gy) directly above best.zCTop
    for (const oP of concretePieces) {
      if (oP === best.piece) continue;
      if (gx < oP.bbox.minX || gx > oP.bbox.maxX || gy < oP.bbox.minY || gy > oP.bbox.maxY) continue;
      const oh = verticalRayHits(ensurePieceRay(oP), gx, gy);
      if (oh && oh.length >= 2 && oh[oh.length - 1] > best.zCTop + 0.5 && oh[0] <= best.zCTop + 0.6) {
        return null;
      }
    }
    return best;
  };

  // Accumulate top planar surface operations (periscope slots + concrete-to-grass studs + optional concrete roof studs)
  const concreteTopOps = new Map(); // pieceId -> item[]
  const addConcreteOp = (cP, item) => {
    if (!concreteTopOps.has(cP.id)) concreteTopOps.set(cP.id, []);
    concreteTopOps.get(cP.id).push(item);
  };

  // Queue R246 periscope blind slots on top concrete pieces (clamped to local roof slab thickness!)
  const periHostMap = new Map();
  for (const peri of activePeriscopes) {
    const found = findExposedConcreteAt(peri.px, peri.py, null);
    if (!found) continue;
    const ch = verticalRayHits(ensurePieceRay(found.piece), peri.px, peri.py);
    const localSlabT = (ch && ch.length >= 2) ? (ch[ch.length - 1] - ch[ch.length - 2]) : 10.0;
    const slotDepth = +Math.min(3.40, Math.max(2.05, localSlabT - 0.80)).toFixed(2);
    const pegLen = +(slotDepth - 0.35).toFixed(2);
    addConcreteOp(found.piece, {
      x: peri.px,
      y: peri.py,
      r: peri.rSlot,
      depth: slotDepth,
      pegLen,
      isStud: false,
      isSlot: true,
      peri,
      zApprox: found.zCTop,
      zApproxTol: 0.65,
    });
    periHostMap.set(peri.idx, { peri, cPiece: found.piece, zApprox: found.zCTop, pegLen });
  }

  // Pass 3: Universal `zához stropu` (`grassShell`) slicing + exact 1-to-1 concrete<->grass connector bijection
  const grassBlockData = [];
  if (grassShell) {
    const gMaxClear = activePeriscopes.length ? Math.max(...activePeriscopes.map(p => p.rDome)) : 0;
    const topLayerIdx = layers.length - 1;
    const topIsOdd = topLayerIdx >= 0 ? ((topLayerIdx % 2) === 1) : false;
    const gStaggerX = topIsOdd ? 0 : staggerXMm;
    const gStaggerY = topIsOdd ? 0 : staggerYMm;
    const topXCuts = topLayerIdx >= 0 ? (layerXCuts[topLayerIdx] || []) : [];
    const topYCuts = topLayerIdx >= 0 ? (layerYCuts[topLayerIdx] || []) : [];
    let gXCuts = nudgeCutsAwayFromPoints(
      buildGridCuts(grassShell.bb.minX, grassShell.bb.maxX, originX, targetBlockMm, gStaggerX, 20),
      pXs, gMaxClear + 2.8, grassShell.bb.minX, grassShell.bb.maxX
    );
    let gYCuts = nudgeCutsAwayFromPoints(
      buildGridCuts(grassShell.bb.minY, grassShell.bb.maxY, originY, targetBlockMm, gStaggerY, 20),
      pYs, gMaxClear + 2.8, grassShell.bb.minY, grassShell.bb.maxY
    );
    // Ensure grass cuts never coincide with the top concrete layer's cuts (staggered bridging / "přeplátování")
    if (topXCuts.length) {
      gXCuts = nudgeCutsAwayFromPoints(gXCuts, topXCuts, LEGO_BRICK_PITCH * 0.9, grassShell.bb.minX, grassShell.bb.maxX);
    }
    if (topYCuts.length) {
      gYCuts = nudgeCutsAwayFromPoints(gYCuts, topYCuts, LEGO_BRICK_PITCH * 0.9, grassShell.bb.minY, grassShell.bb.maxY);
    }
    // Hlášení rop2stl #9: nudge grass XY cuts between any engine-placed grass studs/sockets.
    if (avoidJointPts.length) {
      const gZLo = grassShell.bb.minZ - 0.4, gZHi = grassShell.bb.maxZ + 0.4;
      const gsx = [], gsy = [];
      for (const [px, py, pz0, pz1] of avoidJointPts) {
        if (pz1 >= gZLo && pz0 <= gZHi) { gsx.push(px); gsy.push(py); }
      }
      if (gsx.length) gXCuts = nudgeCutsBetweenJointGaps(gXCuts, gsx, jointClearMm, grassShell.bb.minX, grassShell.bb.maxX);
      if (gsy.length) gYCuts = nudgeCutsBetweenJointGaps(gYCuts, gsy, jointClearMm, grassShell.bb.minY, grassShell.bb.maxY);
    }

    // Detect if grassShell ALREADY has native engine bottom sockets mated to concrete top studs (opts.lego = true):
    // preserve them natively without double-carving extra unmated slicer sockets!
    const allConcreteTopStuds = [];
    for (const csh of concreteShells) {
      for (const j of csh.joints) {
        if (j.kind === 'stud' && j.z0 >= grassShell.bb.minZ - 0.6 && j.z0 <= grassShell.bb.maxZ + 0.6) {
          allConcreteTopStuds.push(j);
        }
      }
    }
    const nativeGrassBotSocks = grassShell.joints.filter(j => j.kind === 'socket');
    const nativeGrassTopStuds = grassShell.joints.filter(j => j.kind === 'stud');
    const nativeGrassMated = [];
    for (const sock of nativeGrassBotSocks) {
      const cStud = allConcreteTopStuds.find(s =>
        Math.hypot(s.x - sock.x, s.y - sock.y) <= 0.45 && Math.abs(s.z0 - sock.z0) <= 0.45
      );
      if (!cStud) continue;
      // Locate the concrete piece owning this native top stud
      const hostP = concretePieces.find(cP =>
        matchNativeJointsInBody(cP.mesh, cP.bbox, [cStud]).length > 0
      );
      if (hostP) nativeGrassMated.push({ sock, cStud, cPiece: hostP });
    }

    if (nativeGrassMated.length >= 2) {
      const gxEdges = [-Infinity, ...gXCuts, +Infinity];
      const gyEdges = [-Infinity, ...gYCuts, +Infinity];
      const clipNativeGrassCell = (stripMb, y0, y1) => {
        let mb = stripMb;
        if (Number.isFinite(y0)) mb = clipMeshByPlane(mb, 1, y0, true).mesh;
        if (!mb.faces.length) return null;
        if (Number.isFinite(y1)) mb = clipMeshByPlane(mb, 1, y1, false).mesh;
        if (!mb.faces.length) return null;
        const bb = meshBBox(mb);
        const ray = buildPieceRay(mb, bb);
        const qa = mb.verifyManifold();
        const localSocks = matchNativeJointsInBody(mb, bb, nativeGrassMated.map(m => m.sock));
        const localTopStuds = matchNativeJointsInBody(mb, bb, nativeGrassTopStuds);
        const placedItems = [];
        for (const [sx, sy, sz, sd] of localSocks) {
          const rec = nativeGrassMated.find(m => Math.abs(m.sock.x - sx) <= 0.1 && Math.abs(m.sock.y - sy) <= 0.1);
          if (rec) placedItems.push({ x: sx, y: sy, z: sz, depth: sd, cand: { cPiece: rec.cPiece, zCTop: rec.cStud.z0, zGBot: sz, sockD: sd }, native: true });
        }
        const comps = analyzeMeshComponentsWithJoints(mb, placedItems.map(pi => [pi.x, pi.y, pi.z]), localTopStuds);
        const valid = qa.watertight && placedItems.length >= 1 &&
          (bb.maxX - bb.minX) >= 7.5 && (bb.maxY - bb.minY) >= 7.5 && (bb.maxZ - bb.minZ) >= 2.8 &&
          comps.length > 0 && comps.every(cm => cm.botSockets >= 1) &&
          carveConeLogoOnBottom(mb, placedItems.map(pi => [pi.x, pi.y, pi.z]), fit.sockR, { dryRun: true }).placed;
        return {
          valid,
          native: true,
          preSocketMb: mb,
          mb,
          qa,
          bb,
          ray,
          comps,
          botSockets: placedItems.length,
          placedItems,
          nativeTopStuds: localTopStuds,
        };
      };

      const gXInts = [];
      for (let xi = 0; xi < gxEdges.length - 1; xi++) gXInts.push([gxEdges[xi], gxEdges[xi + 1]]);
      const solveNativeGrassStrip = (x0, x1) => {
        let stripMb = grassShell.mb;
        if (Number.isFinite(x0)) stripMb = clipMeshByPlane(stripMb, 0, x0, true).mesh;
        if (!stripMb.faces.length) return { ok: true, blocks: [] };
        if (Number.isFinite(x1)) stripMb = clipMeshByPlane(stripMb, 0, x1, false).mesh;
        if (!stripMb.faces.length) return { ok: true, blocks: [] };

        const yCache = new Map();
        const getCell = (y0, y1) => {
          const k = `${y0}|${y1}`;
          if (!yCache.has(k)) yCache.set(k, clipNativeGrassCell(stripMb, y0, y1));
          return yCache.get(k);
        };
        const yInts = [];
        for (let yi = 0; yi < gyEdges.length - 1; yi++) yInts.push([gyEdges[yi], gyEdges[yi + 1]]);
        while (true) {
          const results = yInts.map(([y0, y1]) => getCell(y0, y1));
          const badIdx = results.findIndex(r => r !== null && !r.valid);
          if (badIdx === -1) return { ok: true, blocks: results.filter(Boolean) };
          if (yInts.length <= 1) return { ok: false, blocks: results.filter(Boolean) };
          const mergePrev = badIdx > 0 && (badIdx === yInts.length - 1 || results[badIdx - 1] !== null);
          if (mergePrev) {
            yInts[badIdx - 1] = [yInts[badIdx - 1][0], yInts[badIdx][1]];
            yInts.splice(badIdx, 1);
          } else {
            yInts[badIdx] = [yInts[badIdx][0], yInts[badIdx + 1][1]];
            yInts.splice(badIdx + 1, 1);
          }
        }
      };

      while (true) {
        const sRes = gXInts.map(([x0, x1]) => solveNativeGrassStrip(x0, x1));
        const badIdx = sRes.findIndex(sr => !sr.ok);
        if (badIdx === -1 || gXInts.length <= 1) {
          for (const sr of sRes) {
            for (const gb of sr.blocks) {
              grassBlockData.push(gb);
              for (const pi of gb.placedItems) {
                const cP = pi.cand.cPiece;
                if (!cP.topJointPts.some(([tx, ty]) => Math.hypot(tx - pi.x, ty - pi.y) <= 0.45)) {
                  cP.topJointPts.push([pi.x, pi.y, pi.cand.zCTop]);
                  cP.topStuds++;
                  totalStuds++;
                }
              }
            }
          }
          break;
        }
        const mergePrev = badIdx > 0 && (badIdx === gXInts.length - 1 || sRes[badIdx - 1].blocks.length > 0);
        if (mergePrev) {
          gXInts[badIdx - 1] = [gXInts[badIdx - 1][0], gXInts[badIdx][1]];
          gXInts.splice(badIdx, 1);
        } else {
          gXInts[badIdx] = [gXInts[badIdx][0], gXInts[badIdx + 1][1]];
          gXInts.splice(badIdx + 1, 1);
        }
      }
    } else {
    const isNearCut = (val, cuts) => cuts.some(c => Math.abs(val - c) < 3.15);
    const grassCandidates = [];
    const ixStart = Math.ceil((grassShell.bb.minX - originX) / LEGO_BRICK_PITCH);
    const ixEnd = Math.floor((grassShell.bb.maxX - originX) / LEGO_BRICK_PITCH);
    const iyStart = Math.ceil((grassShell.bb.minY - originY) / LEGO_BRICK_PITCH);
    const iyEnd = Math.floor((grassShell.bb.maxY - originY) / LEGO_BRICK_PITCH);

    for (let ix = ixStart; ix <= ixEnd; ix++) {
      const gx = originX + ix * LEGO_BRICK_PITCH;
      if (isNearCut(gx, gXCuts)) continue;
      for (let iy = iyStart; iy <= iyEnd; iy++) {
        const gy = originY + iy * LEGO_BRICK_PITCH;
        if (isNearCut(gy, gYCuts)) continue;
        if (activePeriscopes.some(p => Math.hypot(gx - p.px, gy - p.py) < p.rDome + fit.sockR + 0.85)) continue;
        const gh = verticalRayHits(grassShell.ray, gx, gy);
        if (!gh || gh.length < 2) continue;
        const zGBot = gh[0], zGTop = gh[1];
        const localT = zGTop - zGBot;
        if (localT < 2.55) continue;
        const sockD = localT >= (fit.sockH + 0.90) ? fit.sockH : LEGO_SLOPE_SOCK_H;
        if (localT - sockD < 0.75) continue;
        if (!isContinuouslySolidZ(grassShell.ray, gx, gy, zGBot + 0.05, zGBot + sockD + 0.35)) continue;

        const host = findExposedConcreteAt(gx, gy, zGBot, 0.45);
        if (!host) continue;
        const { piece: cP, zCTop } = host;
        if (gx < cP.bbox.minX + 2.5 || gx > cP.bbox.maxX - 2.5 || gy < cP.bbox.minY + 2.5 || gy > cP.bbox.maxY - 2.5) continue;
        if (!isContinuouslySolidZ(ensurePieceRay(cP), gx, gy, zCTop - 1.25, zCTop - 0.05)) continue;

        grassCandidates.push({ x: gx, y: gy, zGBot, zCTop, sockD, cPieceId: cP.id, cPiece: cP });
      }
    }

    if (grassCandidates.length > 0) {
      const gxEdges = [-Infinity, ...gXCuts, +Infinity];
      const gyEdges = [-Infinity, ...gYCuts, +Infinity];
      const clipGrassCell = (stripMb, y0, y1) => {
        let mb = stripMb;
        if (Number.isFinite(y0)) mb = clipMeshByPlane(mb, 1, y0, true).mesh;
        if (!mb.faces.length) return null;
        if (Number.isFinite(y1)) mb = clipMeshByPlane(mb, 1, y1, false).mesh;
        if (!mb.faces.length) return null;
        const bb = meshBBox(mb);
        const ray = buildPieceRay(mb, bb);
        const localCands = grassCandidates.filter(c =>
          c.x > bb.minX + 2.5 && c.x < bb.maxX - 2.5 &&
          c.y > bb.minY + 2.5 && c.y < bb.maxY - 2.5
        );
        let res;
        if (csg && isCorrugated && localCands.length > 0) {
          // Exact 3D Manifold CSG blind sockets on corrugated underside (no planar collar hack needed!)
          const accepted = [];
          const cutters = [];
          for (const c of localCands) {
            if (!isSocketContained3D(ray, null, null, c.x, c.y, c.zGBot, fit.sockR, c.sockD)) continue;
            if (accepted.some(o => Math.hypot(o.x - c.x, o.y - c.y) < fit.sockR * 2 + 0.55)) continue;
            const ringPts = [[0, 0], [fit.sockR, 0], [-fit.sockR, 0], [0, fit.sockR], [0, -fit.sockR]];
            let zLow = c.zGBot, zHigh = c.zGBot;
            for (const [dx, dy] of ringPts) {
              const hh = verticalRayHits(ray, c.x + dx, c.y + dy);
              if (hh && hh.length >= 2) {
                if (hh[0] < zLow) zLow = hh[0];
                if (hh[0] > zHigh) zHigh = hh[0];
              }
            }
            accepted.push(c);
            cutters.push({ x: c.x, y: c.y, r: fit.sockR, zBot: zLow - 0.85, zTop: zHigh + c.sockD });
          }
          const carved = cutters.length ? booleanCarveBlindSocketsCsg(csg, mb, cutters, LEGO_STUD_SEGS) : null;
          if (carved && carved.faces.length) {
            res = {
              mesh: carved,
              count: accepted.length,
              jointPts: accepted.map(c => [c.x, c.y, c.zGBot, { cand: c }]),
            };
          }
        }
        if (!res) {
          const sub = localCands.flatMap(c => {
            // Pure-JS fallback collar on corrugated underside when WASM is unavailable
            const pts = [[3, 0], [-3, 0], [0, 3], [0, -3], [2.1, 2.1], [-2.1, -2.1], [2.1, -2.1], [-2.1, 2.1]].map(([dx, dy]) => {
              const h = verticalRayHits(grassShell.ray, c.x + dx, c.y + dy);
              return h && h.length >= 2 ? h[0] : null;
            }).filter(v => v != null);
            const hasPts = pts.length > 0;
            const hMax = hasPts ? Math.max(...pts) : c.zGBot, hMin = hasPts ? Math.min(...pts) : c.zGBot;
            const wavy = isCorrugated && (hMax - hMin) > 0.12;
            const items = [];
            if (wavy) items.push({ x: c.x, y: c.y, r: fit.sockR + 1.1, depth: 0.8, isStud: false, zApprox: c.zGBot, zApproxTol: 0.55, collar: true, cand: c });
            items.push({ x: c.x, y: c.y, r: fit.sockR, depth: c.sockD, isStud: false, zApprox: c.zGBot, zApproxTol: 0.55, cand: c });
            return items;
          });
          res = carvePlanarSurfaceJoints(mb, ray, 'bottom', sub, { maxTilt: 0.28 });
        }
        const qa = res.mesh.verifyManifold();
        const comps = analyzeMeshComponentsWithJoints(res.mesh, res.jointPts.map(([x, y, z]) => [x, y, z]), []);
        const valid = qa.watertight && res.count >= 1 &&
          (bb.maxX - bb.minX) >= 7.5 && (bb.maxY - bb.minY) >= 7.5 && (bb.maxZ - bb.minZ) >= 2.8 &&
          comps.length > 0 && comps.every(cm => cm.botSockets >= 1) &&
          carveConeLogoOnBottom(res.mesh, res.jointPts.map(([x, y, z]) => [x, y, z]), fit.sockR, { dryRun: true }).placed;
        return {
          valid,
          preSocketMb: mb,
          mb: res.mesh,
          qa,
          bb,
          ray,
          comps,
          botSockets: res.count,
          placedItems: res.jointPts.map(([x, y, z, it]) => ({ x, y, z, cand: it.cand })),
        };
      };

      const gXInts = [];
      for (let xi = 0; xi < gxEdges.length - 1; xi++) gXInts.push([gxEdges[xi], gxEdges[xi + 1]]);
      const solveGrassStrip = (x0, x1) => {
        let stripMb = grassShell.mb;
        if (Number.isFinite(x0)) stripMb = clipMeshByPlane(stripMb, 0, x0, true).mesh;
        if (!stripMb.faces.length) return { ok: true, blocks: [] };
        if (Number.isFinite(x1)) stripMb = clipMeshByPlane(stripMb, 0, x1, false).mesh;
        if (!stripMb.faces.length) return { ok: true, blocks: [] };

        const yCache = new Map();
        const getCell = (y0, y1) => {
          const k = `${y0}|${y1}`;
          if (!yCache.has(k)) yCache.set(k, clipGrassCell(stripMb, y0, y1));
          return yCache.get(k);
        };
        const yInts = [];
        for (let yi = 0; yi < gyEdges.length - 1; yi++) yInts.push([gyEdges[yi], gyEdges[yi + 1]]);
        while (true) {
          const results = yInts.map(([y0, y1]) => getCell(y0, y1));
          const badIdx = results.findIndex(r => r !== null && !r.valid);
          if (badIdx === -1) return { ok: true, blocks: results.filter(Boolean) };
          if (yInts.length <= 1) return { ok: false, blocks: results.filter(Boolean) };
          const mergePrev = badIdx > 0 && (badIdx === yInts.length - 1 || results[badIdx - 1] !== null);
          if (mergePrev) {
            yInts[badIdx - 1] = [yInts[badIdx - 1][0], yInts[badIdx][1]];
            yInts.splice(badIdx, 1);
          } else {
            yInts[badIdx] = [yInts[badIdx][0], yInts[badIdx + 1][1]];
            yInts.splice(badIdx + 1, 1);
          }
        }
      };

      while (true) {
        const sRes = gXInts.map(([x0, x1]) => solveGrassStrip(x0, x1));
        const badIdx = sRes.findIndex(sr => !sr.ok);
        if (badIdx === -1 || gXInts.length <= 1) {
          for (const sr of sRes) {
            for (const gb of sr.blocks) {
              grassBlockData.push(gb);
              for (const pi of gb.placedItems) {
                addConcreteOp(pi.cand.cPiece, {
                  x: pi.x,
                  y: pi.y,
                  r: fit.studR,
                  depth: LEGO_STUD_H,
                  isStud: true,
                  isGrassStud: true,
                  zApprox: pi.cand.zCTop,
                  zApproxTol: 0.55,
                });
              }
            }
          }
          break;
        }
        const mergePrev = badIdx > 0 && (badIdx === gXInts.length - 1 || sRes[badIdx - 1].blocks.length > 0);
        if (mergePrev) {
          gXInts[badIdx - 1] = [gXInts[badIdx - 1][0], gXInts[badIdx][1]];
          gXInts.splice(badIdx, 1);
        } else {
          gXInts[badIdx] = [gXInts[badIdx][0], gXInts[badIdx + 1][1]];
          gXInts.splice(badIdx + 1, 1);
        }
      }
    }
    }
  }

  // Pass 4: When `roofStudsOpt && !grassShell`, queue exposed roof top studs on concrete roof surfaces
  if (roofStudsOpt && !grassShell) {
    const isLomeny = allowMultiLayerRoofStuds;
    const maxIz = layers.length - 1;
    const nativeRoofStuds = concreteShells.flatMap(sh => sh.joints.filter(j => j.kind === 'stud'));
    for (const p of concretePieces) {
      if (p.iz !== maxIz && !isLomeny) continue;
      const pRay = ensurePieceRay(p);
      const existingNative = matchNativeJointsInBody(p.mesh, p.bbox, nativeRoofStuds);
      const gx0 = originX + Math.ceil((p.bbox.minX + 2.6 - originX) / LEGO_BRICK_PITCH) * LEGO_BRICK_PITCH;
      const gy0 = originY + Math.ceil((p.bbox.minY + 2.6 - originY) / LEGO_BRICK_PITCH) * LEGO_BRICK_PITCH;
      for (let gx = gx0; gx <= p.bbox.maxX - 2.6; gx += LEGO_BRICK_PITCH) {
        for (let gy = gy0; gy <= p.bbox.maxY - 2.6; gy += LEGO_BRICK_PITCH) {
          if (activePeriscopes.some(pe => Math.hypot(gx - pe.px, gy - pe.py) < pe.rSlot + fit.studR + 0.7)) continue;
          const host = findExposedConcreteAt(gx, gy, null);
          if (!host || host.piece !== p) continue;
          if ((p.topJointPts || []).some(([tx, ty]) => Math.hypot(tx - gx, ty - gy) < fit.studR * 2 + 0.5)) continue;
          if (existingNative.some(([nx, ny, nz]) => Math.hypot(nx - gx, ny - gy) < fit.studR * 2 + 0.5 && Math.abs(nz - host.zCTop) < 2.5)) continue;
          addConcreteOp(p, {
            x: gx,
            y: gy,
            r: fit.studR,
            depth: LEGO_STUD_H,
            isStud: true,
            isExposedStud: true,
            zApprox: host.zCTop,
            zApproxTol: 0.45,
          });
        }
      }
    }
  }

  // Pass 5: Apply queued concrete top operations (slots + grass-mating studs + exposed roof studs) in ONE clean carve!
  const acceptedGrassStudKeys = new Set();
  const ptKey = (x, y) => `${Math.round(x * 10)}|${Math.round(y * 10)}`;
  const placedPeriscopeResults = new Map(); // peri.idx -> { peri, zRoofHere }

  for (const [pieceId, items] of concreteTopOps) {
    const cP = pieces.find(p => p.id === pieceId);
    if (!cP || !items.length) continue;
    const cRay = ensurePieceRay(cP);
    const resT = carvePlanarSurfaceJoints(cP.mesh, cRay, 'top', items, { maxTilt: 0.28 });
    const qaT = resT.count > 0 ? resT.mesh.verifyManifold() : null;
    if (qaT && qaT.watertight) {
      cP.mesh = resT.mesh;
      cP.qa = qaT;
      cP.bbox = meshBBox(resT.mesh);
      cP._ray = null;
      for (const [jx, jy, jz, it] of resT.jointPts) {
        if (it.isSlot) {
          cP.topSlots = (cP.topSlots || 0) + 1;
          cP.slotPts.push([jx, jy, jz, it.r]);
          placedPeriscopeResults.set(it.peri.idx, { peri: it.peri, zRoofHere: jz, pegLen: it.pegLen || 3.0 });
        } else if (it.isStud) {
          cP.topStuds++;
          totalStuds++;
          cP.topJointPts.push([jx, jy, jz]);
          if (it.isGrassStud) acceptedGrassStudKeys.add(ptKey(jx, jy));
          if (it.isExposedStud) cP.exposedTopStudPts.push([jx, jy, jz]);
        }
      }
    }
  }

  // Re-sync any grass block if concrete declined one of its mating studs (ensures 100% 1-to-1 bijection!)
  const gIz = layers.length;
  for (const gb of grassBlockData) {
    if (!gb.qa.watertight) continue;
    if (!gb.native) {
      const keptItems = gb.placedItems.filter(pi => acceptedGrassStudKeys.has(ptKey(pi.x, pi.y)));
      if (keptItems.length < gb.placedItems.length && keptItems.length > 0) {
        const sub = keptItems.map(pi => ({
          x: pi.x, y: pi.y, r: fit.sockR, depth: pi.cand.sockD, isStud: false,
          zApprox: pi.cand.zGBot, zApproxTol: 0.55, cand: pi.cand,
        }));
        const resRe = carvePlanarSurfaceJoints(gb.preSocketMb, buildPieceRay(gb.preSocketMb, gb.bb), 'bottom', sub, { maxTilt: 0.28 });
        const qaRe = resRe.count > 0 ? resRe.mesh.verifyManifold() : null;
        if (qaRe && qaRe.watertight) {
          gb.mb = resRe.mesh;
          gb.qa = qaRe;
          gb.botSockets = resRe.count;
          gb.placedItems = resRe.jointPts.map(([x, y, z, it]) => ({ x, y, z, cand: it.cand }));
        }
      }
    }
    const botJointPts = gb.placedItems.map(pi => pi.depth ? [pi.x, pi.y, pi.z, pi.depth] : [pi.x, pi.y, pi.z]);
    const baseRay = buildPieceRay(gb.mb, gb.bb);
    let gStuds = 0;
    const exposedTopStudPts = [];
    const topJointPts = [];
    if (gb.native && Array.isArray(gb.nativeTopStuds) && gb.nativeTopStuds.length) {
      for (const [sx, sy, sz] of gb.nativeTopStuds) {
        topJointPts.push([sx, sy, sz]);
        exposedTopStudPts.push([sx, sy, sz]);
        gStuds++;
        totalStuds++;
      }
    }

    // Volba "Study na střeše" s záhozem: studové kolíky přísně UVNITŘ půdorysu každého dílku trávy!
    if (roofStudsOpt && grassShell && !(gb.native && gb.nativeTopStuds && gb.nativeTopStuds.length > 0)) {
      const rChk = fit.studR + 0.15;
      const offs = [[0, 0]];
      for (let k = 0; k < 8; k++) {
        const a = (k / 8) * Math.PI * 2;
        offs.push([rChk * Math.cos(a), rChk * Math.sin(a)]);
        offs.push([rChk * 0.55 * Math.cos(a), rChk * 0.55 * Math.sin(a)]);
      }
      const candStuds = [];
      const gx0 = originX + Math.ceil((gb.bb.minX + fit.studR + 0.25 - originX) / LEGO_BRICK_PITCH) * LEGO_BRICK_PITCH;
      const gy0 = originY + Math.ceil((gb.bb.minY + fit.studR + 0.25 - originY) / LEGO_BRICK_PITCH) * LEGO_BRICK_PITCH;
      for (let gx = gx0; gx <= gb.bb.maxX - fit.studR - 0.25; gx += LEGO_BRICK_PITCH) {
        for (let gy = gy0; gy <= gb.bb.maxY - fit.studR - 0.25; gy += LEGO_BRICK_PITCH) {
          if (activePeriscopes.some(pe => Math.hypot(gx - pe.px, gy - pe.py) < pe.rDome + fit.studR + 0.6)) continue;
          let minZT = Infinity, maxZT = -Infinity, ok = true;
          for (const [ox, oy] of offs) {
            const hh = verticalRayHits(baseRay, gx + ox, gy + oy);
            if (!hh || hh.length < 2) { ok = false; break; }
            const zTop = hh[hh.length - 1];
            if (zTop < minZT) minZT = zTop;
            if (zTop > maxZT) maxZT = zTop;
          }
          if (!ok || (maxZT - minZT) > 0.55) continue;
          for (const [ox, oy] of offs) {
            if (!isContinuouslySolidZ(baseRay, gx + ox, gy + oy, minZT - 1.1, minZT - 0.05)) {
              ok = false; break;
            }
          }
          if (!ok) continue;
          candStuds.push({ x: gx, y: gy, r: fit.studR, depth: LEGO_STUD_H, isStud: true, zMin: minZT, zMax: maxZT });
        }
      }

      const placedPlanar = new Set();
      if (candStuds.length > 0) {
        const resGTop = carvePlanarSurfaceJoints(gb.mb, baseRay, 'top', candStuds, { maxTilt: 0.28 });
        const qaGTop = resGTop.count > 0 ? resGTop.mesh.verifyManifold() : null;
        if (qaGTop && qaGTop.watertight) {
          gb.mb = resGTop.mesh;
          gb.qa = qaGTop;
          for (const [jx, jy, jz] of resGTop.jointPts) {
            placedPlanar.add(ptKey(jx, jy));
            topJointPts.push([jx, jy, jz]);
            exposedTopStudPts.push([jx, jy, jz]);
            gStuds++;
            totalStuds++;
          }
        }
      }
      // For curved dome turf where no planar patch exists, fuse studs anchored strictly into base
      // using true 3D Manifold CSG union (zero self-intersecting internal shells; addLimb fallback when !csg).
      const domeStuds = candStuds.filter(cs => !placedPlanar.has(ptKey(cs.x, cs.y)));
      if (domeStuds.length > 0) {
        const fused = csg
          ? booleanFuseStudsCsg(
              csg, gb.mb,
              domeStuds.map(cs => ({ x: cs.x, y: cs.y, r: fit.studR, zBot: cs.zMin - 0.85, zTop: cs.zMax + LEGO_STUD_H })),
              LEGO_STUD_SEGS
            )
          : null;
        const fusedQa = fused ? fused.verifyManifold() : null;
        if (fused && fusedQa && fusedQa.watertight) {
          gb.mb = fused;
          gb.qa = fusedQa;
          for (const cs of domeStuds) {
            topJointPts.push([cs.x, cs.y, cs.zMin]);
            exposedTopStudPts.push([cs.x, cs.y, cs.zMin]);
            gStuds++;
            totalStuds++;
          }
        } else {
          for (const cs of domeStuds) {
            gb.mb.addLimb([cs.x, cs.y, cs.zMin - 0.85], [cs.x, cs.y, cs.zMax + LEGO_STUD_H], fit.studR, fit.studR, LEGO_STUD_SEGS);
            topJointPts.push([cs.x, cs.y, cs.zMin]);
            exposedTopStudPts.push([cs.x, cs.y, cs.zMin]);
            gStuds++;
            totalStuds++;
          }
          gb.qa = gb.mb.verifyManifold();
        }
      }
      if (gStuds > 0) {
        gb.bb = meshBBox(gb.mb);
      }
    }

    pieces.push({
      id: pieces.length,
      iz: gIz,
      role: 'grass',
      mat: 'grass',
      mesh: gb.mb,
      qa: gb.qa,
      bbox: gb.bb,
      botSockets: gb.botSockets,
      topStuds: gStuds,
      topSlots: 0,
      botPegs: 0,
      botJointPts,
      topJointPts,
      exposedTopStudPts,
      slotPts: [],
      hadBotCut: gb.placedItems.length > 0,
      hadTopCut: false,
      components: analyzeMeshComponentsWithJoints(gb.mb, botJointPts, topJointPts),
      wMm: +(gb.bb.maxX - gb.bb.minX).toFixed(1),
      dMm: +(gb.bb.maxY - gb.bb.minY).toFixed(1),
      hMm: +(gb.bb.maxZ - gb.bb.minZ).toFixed(1),
      cxMm: (gb.bb.minX + gb.bb.maxX) / 2,
      cyMm: (gb.bb.minY + gb.bb.maxY) / 2,
      czMm: (gb.bb.minZ + gb.bb.maxZ) / 2,
      _baseRay: baseRay,
    });
  }

  // Pass 5b: Optional baseplate anti-studs on resting bottom surface (or automatic fallback on 1-layer flat parts)
  if (bottomAntistudsOpt || allowAutoBaseSocket) {
    for (const p of pieces) {
      if (p.role === 'periscope' || p.role === 'hatch' || p.role === 'embrasure' || p.role === 'grass') continue;
      const needsAutoBaseSocket = allowAutoBaseSocket && (p.botSockets + p.topStuds) === 0 && !roofStudsOpt;
      if ((bottomAntistudsOpt && p.iz === 0 && !p.hadBotCut) || (needsAutoBaseSocket && !p.hadBotCut)) {
        const pbb = p.bbox;
        const zBase = pbb.minZ;
        if (Math.abs(zBase - gMinZ) <= 0.35 || needsAutoBaseSocket) {
          const candBotPts = [];
          const ix0 = Math.floor((pbb.minX - originX) / LEGO_BRICK_PITCH);
          const ix1 = Math.ceil((pbb.maxX - originX) / LEGO_BRICK_PITCH);
          const iy0 = Math.floor((pbb.minY - originY) / LEGO_BRICK_PITCH);
          const iy1 = Math.ceil((pbb.maxY - originY) / LEGO_BRICK_PITCH);
          for (let iy = iy0; iy <= iy1; iy++) {
            for (let ix = ix0; ix <= ix1; ix++) {
              const gx = originX + (ix + 0.5) * LEGO_BRICK_PITCH;
              const gy = originY + (iy + 0.5) * LEGO_BRICK_PITCH;
              if (gx > pbb.minX + fit.sockR + 0.25 && gx < pbb.maxX - fit.sockR - 0.25 &&
                  gy > pbb.minY + fit.sockR + 0.25 && gy < pbb.maxY - fit.sockR - 0.25) {
                candBotPts.push([gx, gy]);
              }
            }
          }
          if (!candBotPts.length) {
            const cx = (pbb.minX + pbb.maxX) / 2;
            const cy = (pbb.minY + pbb.maxY) / 2;
            const dx = (pbb.maxX - pbb.minX) >= 13.0 ? 3.2 : 0;
            const dy = (pbb.maxX - pbb.minX) < 13.0 && (pbb.maxY - pbb.minY) >= 13.0 ? 3.2 : 0;
            candBotPts.push([cx + dx, cy + dy]);
          }

          let resB = carveSocketsIntoCoplanarBottom(p.mesh, zBase, candBotPts, fit);
          if (resB.studCount > 0 && !carveConeLogoOnBottom(resB.mesh, [...(p.botJointPts || []), ...resB.jointPts], fit.sockR, { dryRun: true }).placed && resB.jointPts.length >= 2) {
            const cx = (pbb.minX + pbb.maxX) / 2;
            const cy = (pbb.minY + pbb.maxY) / 2;
            const sortedByCenter = [...resB.jointPts].sort((a, b) => Math.hypot(a[0] - cx, a[1] - cy) - Math.hypot(b[0] - cx, b[1] - cy));
            for (let dropN = 1; dropN <= Math.min(2, sortedByCenter.length - 1); dropN++) {
              const dropSet = new Set(sortedByCenter.slice(0, dropN).map(pt => `${pt[0].toFixed(2)}_${pt[1].toFixed(2)}`));
              const subPts = resB.jointPts
                .filter(pt => !dropSet.has(`${pt[0].toFixed(2)}_${pt[1].toFixed(2)}`))
                .map(([x, y]) => [x, y]);
              const tryB = carveSocketsIntoCoplanarBottom(p.mesh, zBase, subPts, fit);
              if (tryB.studCount >= 1 && tryB.mesh.verifyManifold().watertight &&
                  carveConeLogoOnBottom(tryB.mesh, [...(p.botJointPts || []), ...tryB.jointPts], fit.sockR, { dryRun: true }).placed) {
                resB = tryB;
                break;
              }
            }
          }

          if (resB.studCount > 0 && resB.mesh.verifyManifold().watertight) {
            p.mesh = resB.mesh;
            p.qa = resB.mesh.verifyManifold();
            p.bbox = meshBBox(resB.mesh);
            p._ray = null;
            p.botSockets += resB.studCount;
            p.botJointPts = [...(p.botJointPts || []), ...resB.jointPts];
            p.exposedBotSocketPts = [...(p.exposedBotSocketPts || []), ...resB.jointPts];
            p.components = analyzeMeshComponentsWithJoints(p.mesh, p.botJointPts, p.topJointPts || []);
            totalStuds += resB.studCount;
          }
        }
      }
    }
  }

  // Pass 6: Optional adapter hook for standalone addon pieces (e.g. R246 periscopes, PK01 hatch)
  const periIz = layers.length + (grassShell ? 1 : 0);
  if (typeof fitOpts.onEmitAddonPieces === 'function') {
    fitOpts.onEmitAddonPieces({
      pieces,
      periIz,
      activePeriscopes,
      placedPeriscopeResults,
      grassShell,
      gMaxZ,
      globalMinZ,
      mmPerM,
      centerXY,
    });
  }

  // Pass 6c: Carve constant-size 0.2 mm negative Traffic Cone logo on the underside of EVERY structural piece!
  let coneLogosPlaced = 0;
  for (const p of pieces) {
    if (p.role === 'periscope' || p.role === 'hatch' || p.role === 'embrasure') continue;
    let logoRes = carveConeLogoOnBottom(p.mesh, p.botJointPts || [], fit.sockR);
    // Fallback: if dense anti-studs on a narrow piece block every 3.6x4.8 mm spot, free 1 redundant mated stud/socket pair!
    if (!logoRes.placed && (p.botJointPts || []).length >= 2 && p._xyMb && p.hadBotCut && p.zBotCut !== null) {
      for (let dropIdx = 0; dropIdx < p.botJointPts.length && !logoRes.placed; dropIdx++) {
        const [dx, dy, dz] = p.botJointPts[dropIdx];
        const mateLo = pieces.find(lo =>
          lo !== p && lo.role !== 'periscope' && lo.role !== 'hatch' && lo.role !== 'embrasure' &&
          (lo.topJointPts || []).length >= 2 && lo._xyMb && lo.hadTopCut && lo.zTopCut !== null &&
          lo.topJointPts.some(([tx, ty, tz]) => Math.abs(tx - dx) <= 0.45 && Math.abs(ty - dy) <= 0.45 && Math.abs((tz ?? dz) - dz) <= 0.55)
        );
        if (!mateLo) continue;
        const nextHiBot = p.botJointPts.filter((_, i) => i !== dropIdx);
        let hiMb = p._xyMb;
        const resHiB = p.preserveHangingBot
          ? carveSocketsIntoCoplanarBottom(hiMb, p.zBotCut, nextHiBot.map(([x, y]) => [x, y]), fit)
          : clipMeshByPlane(hiMb, 2, p.zBotCut, true, { mode: 'sockets', candidatePts: nextHiBot.map(([x, y]) => [x, y]), studR: fit.studR, sockR: fit.sockR });
        hiMb = resHiB.mesh;
        if (p.hadTopCut && p.zTopCut !== null) {
          hiMb = clipMeshByPlane(hiMb, 2, p.zTopCut, false, { mode: 'studs', candidatePts: (p.topJointPts || []).map(([x, y]) => [x, y]), studR: fit.studR, sockR: fit.sockR }).mesh;
        }
        if (!hiMb.faces.length || !hiMb.verifyManifold().watertight) continue;
        const tryLogo = carveConeLogoOnBottom(hiMb, resHiB.jointPts || [], fit.sockR);
        if (!tryLogo.placed) continue;

        // Also rebuild mateLo without that 1 stud so 1-to-1 bijection stays 100% intact!
        const nextLoTop = mateLo.topJointPts.filter(([tx, ty, tz]) => !(Math.abs(tx - dx) <= 0.45 && Math.abs(ty - dy) <= 0.45 && Math.abs((tz ?? dz) - dz) <= 0.55));
        let loMb = mateLo._xyMb;
        if (mateLo.hadBotCut && mateLo.zBotCut !== null) {
          loMb = (mateLo.preserveHangingBot
            ? carveSocketsIntoCoplanarBottom(loMb, mateLo.zBotCut, (mateLo.botJointPts || []).map(([x, y]) => [x, y]), fit)
            : clipMeshByPlane(loMb, 2, mateLo.zBotCut, true, { mode: 'sockets', candidatePts: (mateLo.botJointPts || []).map(([x, y]) => [x, y]), studR: fit.studR, sockR: fit.sockR })).mesh;
        }
        const resLoT = clipMeshByPlane(loMb, 2, mateLo.zTopCut, false, { mode: 'studs', candidatePts: nextLoTop.map(([x, y]) => [x, y]), studR: fit.studR, sockR: fit.sockR });
        if (!resLoT.mesh.faces.length || !resLoT.mesh.verifyManifold().watertight) continue;

        if (mateLo.coneLogo) {
          const reLoLogo = carveConeLogoOnBottom(resLoT.mesh, mateLo.botJointPts || [], fit.sockR);
          if (!reLoLogo.placed) continue;
          mateLo.mesh = reLoLogo.mesh;
        } else {
          mateLo.mesh = resLoT.mesh;
        }
        mateLo.qa = mateLo.mesh.verifyManifold();
        mateLo.bbox = meshBBox(mateLo.mesh);
        totalStuds += (resLoT.studCount - mateLo.topStuds);
        mateLo.topStuds = resLoT.studCount;
        mateLo.topJointPts = resLoT.jointPts || [];

        p.botSockets = resHiB.studCount;
        p.botJointPts = resHiB.jointPts || [];
        logoRes = tryLogo;
      }
    }
    if (logoRes.placed) {
      p.mesh = logoRes.mesh;
      p.qa = logoRes.mesh.verifyManifold();
      p.bbox = meshBBox(logoRes.mesh);
      p.coneLogo = true;
      coneLogosPlaced++;
    } else {
      p.coneLogo = false;
    }
  }

  // Pass 7: Strict Interlock, 2D Stud Footprint, and 3D Anti-Stud Containment Audit
  let zeroConn = 0;
  let unmatedCovered = 0;
  let outsideStuds = 0;
  let exposedSockets = 0;
  let multiConnCount = 0;
  let structCount = 0;

  const isExposedStud = (p, sx, sy) => (p.exposedTopStudPts || []).some(([ex, ey]) => Math.abs(ex - sx) < 0.25 && Math.abs(ey - sy) < 0.25);

  for (const p of pieces) {
    if (p.role === 'periscope' || p.role === 'hatch' || p.role === 'embrasure') {
      p.matedConnections = p.role === 'embrasure' ? 2 : p.botPegs;
      continue;
    }
    structCount++;
    const ray = p._baseRay || buildPieceRay(p.mesh, p.bbox);
    let matedBot = 0;
    let matedTop = 0;

    // Every bottom anti-stud must match a lower top stud (unless it is an exposed baseplate socket)
    // AND remain strictly contained inside p's volume!
    const exposedBotSet = new Set(
      (p.exposedBotSocketPts || []).map(([ex, ey]) => `${Math.round(ex * 10)}|${Math.round(ey * 10)}`)
    );
    let exposedBotCount = 0;
    for (const bpt of (p.botJointPts || [])) {
      const [bx, by, bz, bDepth] = bpt;
      const isExposedBot = exposedBotSet.has(`${Math.round(bx * 10)}|${Math.round(by * 10)}`);
      const matchedLo = pieces.some(lo =>
        lo !== p && lo.role !== 'periscope' &&
        (lo.topJointPts || []).some(([tx, ty, tz]) =>
          Math.abs(tx - bx) <= 0.45 && Math.abs(ty - by) <= 0.45 && Math.abs((tz ?? bz) - bz) <= 0.55
        )
      );
      if (matchedLo) matedBot++;
      else if (isExposedBot) exposedBotCount++;
      else unmatedCovered++;

      // Check 3D anti-stud containment against ray (handles both horizontal and tilted e.g. 10% A-sikmy undersides!)
      const rWall = fit.sockR + 0.14;
      const zCheckBase = bz !== undefined ? bz : p.bbox.minZ;
      const sockLen = (bDepth > 0) ? bDepth : (p.mat === 'grass' ? LEGO_SLOPE_SOCK_H : fit.sockH);
      let sockOk = true;
      for (let k = 0; k < 8; k++) {
        const a = (k / 8) * Math.PI * 2;
        const px = bx + rWall * Math.cos(a), py = by + rWall * Math.sin(a);
        const hh = verticalRayHits(ray, px, py);
        if (!hh || hh.length < 2 || Math.abs(hh[0] - zCheckBase) > 0.90 ||
            !isContinuouslySolidZ(ray, px, py, hh[0] + 0.06, hh[0] + sockLen + 0.12)) {
          sockOk = false;
          break;
        }
      }
      if (!sockOk) exposedSockets++;
    }

    // Every stud (except exposed roofStuds) must match an upper anti-stud; ALL studs must stay inside p's 2D footprint!
    for (const [sx, sy, sz] of (p.topJointPts || [])) {
      if (!isExposedStud(p, sx, sy)) {
        const matchedHi = pieces.some(hi =>
          hi !== p && hi.role !== 'periscope' &&
          (hi.botJointPts || []).some(([bx, by, bz]) =>
            Math.abs(bx - sx) <= 0.45 && Math.abs(by - sy) <= 0.45 && Math.abs((bz ?? sz) - sz) <= 0.55
          )
        );
        if (matchedHi) matedTop++;
        else unmatedCovered++;
      }
      const rChk = fit.studR - 0.15;
      for (let k = 0; k < 8; k++) {
        const a = (k / 8) * Math.PI * 2;
        const hh = verticalRayHits(ray, sx + rChk * Math.cos(a), sy + rChk * Math.sin(a));
        if (!hh || hh.length < 2) { outsideStuds++; break; }
      }
    }

    p.matedConnections = matedBot + matedTop + (p.topSlots || 0);
    if (pieces.length > 1 && (p.matedConnections + exposedBotCount + (p.exposedTopStudPts || []).length) < 1) zeroConn++;
    if (p.matedConnections >= 2) multiConnCount++;
  }

  for (const p of pieces) {
    delete p._xyMb;
    delete p._preTopMb;
    delete p._ray;
    delete p._baseRay;
  }

  const interlockAudit = {
    repaired: interlockRepaired,
    unresolved: zeroConn + unmatedCovered + outsideStuds + exposedSockets,
    zeroConn,
    unmatedCovered,
    outsideStuds,
    exposedSockets,
    multiConnRatio: structCount ? +(multiConnCount / structCount).toFixed(3) : 1,
  };

  // Re-index active layers cleanly (structural Vxx-yy, standalone periscopes P01.., hatches PK01.., embrasures ST01..)
  const structuralPieces = pieces.filter(p => p.role !== 'periscope' && p.role !== 'hatch' && p.role !== 'embrasure');
  const periscopePieces = pieces.filter(p => p.role === 'periscope');
  const hatchPieces = pieces.filter(p => p.role === 'hatch');
  const embrasurePieces = pieces.filter(p => p.role === 'embrasure');
  const usedLayers = [...new Set(structuralPieces.map(p => p.iz))].sort((a, b) => a - b);
  const layerRemap = new Map(usedLayers.map((oldIz, newIz) => [oldIz, newIz]));
  const layerCounts = new Array(usedLayers.length).fill(0);
  for (const p of structuralPieces) {
    p.iz = layerRemap.get(p.iz);
    layerCounts[p.iz]++;
    p.code = `V${String(p.iz + 1).padStart(2, '0')}-${String(layerCounts[p.iz]).padStart(2, '0')}`;
  }
  const addonLayerIz = usedLayers.length;
  for (let pi = 0; pi < periscopePieces.length; pi++) {
    periscopePieces[pi].iz = addonLayerIz;
    periscopePieces[pi].code = `P${String(pi + 1).padStart(2, '0')}`;
  }
  for (let hi = 0; hi < hatchPieces.length; hi++) {
    hatchPieces[hi].iz = addonLayerIz;
    hatchPieces[hi].code = `PK${String(hi + 1).padStart(2, '0')}`;
  }
  for (let ei = 0; ei < embrasurePieces.length; ei++) {
    embrasurePieces[ei].iz = addonLayerIz;
    embrasurePieces[ei].code = `ST${String(ei + 1).padStart(2, '0')}`;
  }

  const addonCount = periscopePieces.length + hatchPieces.length + embrasurePieces.length;
  const totalLayerCount = usedLayers.length + (addonCount ? 1 : 0);
  if (addonCount) layerCounts.push(addonCount);

  const dzAvg = (gMaxZ - gMinZ) / Math.max(1, usedLayers.length);
  return {
    mode: 'slice',
    usedWasm: Boolean(csg),
    spec: (fitOpts && fitOpts.spec) || null,
    meta: (fitOpts && fitOpts.meta) || null,
    studDiamMm: fit.studDiamMm,
    sockDiamMm: fit.sockDiamMm,
    pieces,
    periscopeCount: periscopePieces.length,
    embrasureCount: embrasurePieces.length,
    coneLogosPlaced,
    nLayers: totalLayerCount,
    layerCounts,
    totalPieces: pieces.length,
    totalStuds,
    interlockAudit,
    blockStepMm: targetBlockMm,
    dzMm: +dzAvg.toFixed(1),
    bbox: { minX: gMinX, maxX: gMaxX, minY: gMinY, maxY: gMaxY, minZ: gMinZ, maxZ: gMaxZ },
  };
}

function extractCoplanarZPatches(mb, zApprox, wantPositiveNz) {
  const verts = mb.verts;
  const cand = [];
  for (let i = 0; i < mb.faces.length; i++) {
    const [ia, ib, ic] = mb.faces[i];
    const A = verts[ia], B = verts[ib], C = verts[ic];
    if (Math.abs(A[2] - zApprox) > 0.12 || Math.abs(B[2] - zApprox) > 0.12 || Math.abs(C[2] - zApprox) > 0.12) continue;
    const ux = B[0] - A[0], uy = B[1] - A[1], uz = B[2] - A[2];
    const vx = C[0] - A[0], vy = C[1] - A[1], vz = C[2] - A[2];
    const nx = uy * vz - uz * vy, ny = uz * vx - ux * vz, nz = ux * vy - uy * vx;
    const len = Math.hypot(nx, ny, nz);
    if (len < 1e-9) continue;
    const uNz = nz / len;
    if (wantPositiveNz ? (uNz < 0.995) : (uNz > -0.995)) continue;
    cand.push({ fi: i, area: 0.5 * len, z: (A[2] + B[2] + C[2]) / 3 });
  }
  if (!cand.length) return [];
  const infoByFi = new Map(cand.map(c => [c.fi, c]));
  const edgeMap = new Map();
  for (const c of cand) {
    const [ia, ib, ic] = mb.faces[c.fi];
    for (const [u, v] of [[ia, ib], [ib, ic], [ic, ia]]) {
      const ek = u < v ? `${u}_${v}` : `${v}_${u}`;
      if (!edgeMap.has(ek)) edgeMap.set(ek, []);
      edgeMap.get(ek).push(c.fi);
    }
  }
  const vis = new Set();
  const patches = [];
  for (const c of cand) {
    if (vis.has(c.fi)) continue;
    const q = [c.fi];
    vis.add(c.fi);
    const faces = [];
    let area = 0, zSum = 0;
    let minX = Infinity, maxX = -Infinity, minY = Infinity, maxY = -Infinity;
    while (q.length) {
      const fi = q.pop();
      faces.push(fi);
      const ci = infoByFi.get(fi);
      area += ci.area;
      zSum += ci.z;
      const [ia, ib, ic] = mb.faces[fi];
      for (const vid of [ia, ib, ic]) {
        const p = verts[vid];
        if (p[0] < minX) minX = p[0]; if (p[0] > maxX) maxX = p[0];
        if (p[1] < minY) minY = p[1]; if (p[1] > maxY) maxY = p[1];
      }
      for (const [u, v] of [[ia, ib], [ib, ic], [ic, ia]]) {
        const ek = u < v ? `${u}_${v}` : `${v}_${u}`;
        for (const nb of (edgeMap.get(ek) || [])) {
          if (!vis.has(nb)) { vis.add(nb); q.push(nb); }
        }
      }
    }
    patches.push({ faces, area, zPlane: zSum / faces.length, minX, maxX, minY, maxY });
  }
  return patches;
}

function weldZeroConnectorOrphans(pieces, csg = null) {
  const applyWeldedHost = (host, out, qa) => {
    host.mesh = out;
    host.qa = qa;
    host.bbox = meshBBox(out);
    host.wMm = +(host.bbox.maxX - host.bbox.minX).toFixed(1);
    host.dMm = +(host.bbox.maxY - host.bbox.minY).toFixed(1);
    host.hMm = +(host.bbox.maxZ - host.bbox.minZ).toFixed(1);
    host.cxMm = (host.bbox.minX + host.bbox.maxX) / 2;
    host.cyMm = (host.bbox.minY + host.bbox.maxY) / 2;
    host.czMm = (host.bbox.minZ + host.bbox.maxZ) / 2;
    host._xyMb = null;
    host._ray = null;
    return true;
  };

  // True 3D CSG union weld: cleanly merges any touching/adjacent orphan into its host
  // (works across coplanar, sloped, stepped, or vertical seams with guaranteed 2-manifold output!).
  const tryWeldCsg = (host, orphan, shiftZDir = 0) => {
    if (!csg) return false;
    const merged = booleanUnionMeshesCsg(csg, host.mesh, orphan.mesh, { shiftZDir, shiftMm: 0.04 });
    if (!merged || !merged.faces.length) return false;
    const qa = merged.verifyManifold();
    if (!qa.watertight) return false;
    return applyWeldedHost(host, merged, qa);
  };
  // Fallback B: Sub-patch hole weld when orphan's seam footprint lies strictly inside a larger flat cut patch on host!
  const tryWeldSubPatchIntoHost = (host, orphan, oPatches, hPatches, orphanAboveHost) => {
    if (oPatches.length !== 1) return false;
    const op = oPatches[0];
    const hp = hPatches.find(h =>
      h.area > op.area + 0.3 &&
      op.minX >= h.minX + 0.06 && op.maxX <= h.maxX - 0.06 &&
      op.minY >= h.minY + 0.06 && op.maxY <= h.maxY - 0.06
    );
    if (!hp) return false;

    const hSegs = [];
    for (const fi of hp.faces) {
      const [a, b, c] = host.mesh.faces[fi];
      hSegs.push([a, b], [b, c], [c, a]);
    }
    const oSegs = [];
    for (const fi of op.faces) {
      const [a, b, c] = orphan.mesh.faces[fi];
      oSegs.push([a, b], [b, c], [c, a]);
    }
    const hLoops = stitchDirectedLoopsById(hSegs, host.mesh.verts, 2);
    const oLoops = stitchDirectedLoopsById(oSegs, orphan.mesh.verts, 2);
    if (!hLoops.length || oLoops.length !== 1) return false;

    const hGroups = buildPolygonHierarchy(hLoops, !orphanAboveHost);
    const oGroups = buildPolygonHierarchy(oLoops, orphanAboveHost);
    if (oGroups.length !== 1 || oGroups[0].holesCW.length !== 0) return false;
    const oOuter = oGroups[0].outerCCW;

    // Locate enclosing host polygon group and verify strict clearance from edges & stud/socket holes
    let targetHg = null;
    for (const hg of hGroups) {
      let ok = true;
      for (const [ox, oy] of oOuter) {
        if (!pointInPoly2D(ox, oy, hg.outerCCW) || distToPolyEdges2D(ox, oy, hg.outerCCW) < 0.08) {
          ok = false; break;
        }
        for (const hole of hg.holesCW) {
          if (pointInPoly2D(ox, oy, hole) || distToPolyEdges2D(ox, oy, hole) < 0.12) {
            ok = false; break;
          }
        }
        if (!ok) break;
      }
      if (ok) { targetHg = hg; break; }
    }
    if (!targetHg) return false;

    const zWeld = hp.zPlane;
    const out = new MeshBuilder(1e-4);
    for (let i = 0; i < host.mesh.verts.length; i++) {
      const v = host.mesh.verts[i];
      out.verts.push([v[0], v[1], v[2]]);
    }
    const hDrop = new Set(hp.faces);
    for (let i = 0; i < host.mesh.faces.length; i++) {
      if (!hDrop.has(i)) {
        const f = host.mesh.faces[i];
        out.faces.push([f[0], f[1], f[2]]);
      }
    }

    // Map orphan vertices into `out` (snapping seam boundary vertices to exact `zWeld`)
    const oBndSet = new Set(oOuter.map(pt => pt[2]).filter(v => v !== undefined));
    const oMap = new Int32Array(orphan.mesh.verts.length);
    for (let i = 0; i < orphan.mesh.verts.length; i++) {
      const v = orphan.mesh.verts[i];
      const zVal = oBndSet.has(i) ? zWeld : v[2];
      oMap[i] = out.verts.length;
      out.verts.push([v[0], v[1], zVal]);
    }

    const holeRingCW = ensureCW(oOuter.map(pt => [pt[0], pt[1], oMap[pt[2]]]));
    for (const hg of hGroups) {
      const extra = hg === targetHg ? [holeRingCW] : [];
      const { points, triangles } = triangulateCapWatertight(hg.outerCCW, [...hg.holesCW, ...extra]);
      const vIdx = points.map((pt) => pt[2] !== undefined ? pt[2] : out.addVertex(pt[0], pt[1], zWeld));
      for (const [t0, t1, t2] of triangles) {
        if (orphanAboveHost) out.faces.push([vIdx[t0], vIdx[t1], vIdx[t2]]);
        else out.faces.push([vIdx[t0], vIdx[t2], vIdx[t1]]);
      }
    }

    const oDrop = new Set(op.faces);
    for (let i = 0; i < orphan.mesh.faces.length; i++) {
      if (!oDrop.has(i)) {
        const [a, b, c] = orphan.mesh.faces[i];
        out.faces.push([oMap[a], oMap[b], oMap[c]]);
      }
    }

    const qa = out.verifyManifold();
    if (!qa.watertight) return false;

    host.mesh = out;
    host.qa = qa;
    host.bbox = meshBBox(out);
    host.wMm = +(host.bbox.maxX - host.bbox.minX).toFixed(1);
    host.dMm = +(host.bbox.maxY - host.bbox.minY).toFixed(1);
    host.hMm = +(host.bbox.maxZ - host.bbox.minZ).toFixed(1);
    host.cxMm = (host.bbox.minX + host.bbox.maxX) / 2;
    host.cyMm = (host.bbox.minY + host.bbox.maxY) / 2;
    host.czMm = (host.bbox.minZ + host.bbox.maxZ) / 2;
    host._xyMb = null;
    host._ray = null;
    return true;
  };

  const tryWeldOrphanToHost = (host, orphan, zSeam, orphanAboveHost) => {
    const oPatches = extractCoplanarZPatches(orphan.mesh, zSeam, !orphanAboveHost);
    const hPatches = extractCoplanarZPatches(host.mesh, zSeam, orphanAboveHost);
    if (!oPatches.length || !hPatches.length) return false;

    const matchedH = [];
    const matchedO = [];
    let allCongruent = true;
    for (const op of oPatches) {
      const hp = hPatches.find(h =>
        !matchedH.includes(h) &&
        Math.abs(h.area - op.area) <= Math.max(0.35, op.area * 0.015) &&
        Math.abs(h.minX - op.minX) <= 0.08 && Math.abs(h.maxX - op.maxX) <= 0.08 &&
        Math.abs(h.minY - op.minY) <= 0.08 && Math.abs(h.maxY - op.maxY) <= 0.08
      );
      if (!hp) { allCongruent = false; break; }
      matchedO.push(op);
      matchedH.push(hp);
    }
    if (!allCongruent) {
      return tryWeldSubPatchIntoHost(host, orphan, oPatches, hPatches, orphanAboveHost);
    }

    const zWeld = matchedH[0].zPlane;
    const hDrop = new Set();
    const oDrop = new Set();
    const hBndVerts = new Set();
    const oBndVerts = new Set();

    const collectBoundaryVerts = (mb, patchFaces, dropSet, bndSet) => {
      const eCnt = new Map();
      for (const fi of patchFaces) {
        dropSet.add(fi);
        const [ia, ib, ic] = mb.faces[fi];
        for (const [u, v] of [[ia, ib], [ib, ic], [ic, ia]]) {
          const ek = u < v ? `${u}_${v}` : `${v}_${u}`;
          eCnt.set(ek, (eCnt.get(ek) || 0) + 1);
        }
      }
      for (const [ek, cnt] of eCnt.entries()) {
        if (cnt === 1) {
          const sep = ek.indexOf('_');
          bndSet.add(Number(ek.slice(0, sep)));
          bndSet.add(Number(ek.slice(sep + 1)));
        }
      }
    };
    for (const hp of matchedH) collectBoundaryVerts(host.mesh, hp.faces, hDrop, hBndVerts);
    for (const op of matchedO) collectBoundaryVerts(orphan.mesh, op.faces, oDrop, oBndVerts);

    const seamPts = [];
    const findOrAddSeamPt = (x, y) => {
      for (let i = 0; i < seamPts.length; i++) {
        if (Math.hypot(seamPts[i][0] - x, seamPts[i][1] - y) <= 0.005) return i;
      }
      seamPts.push([x, y, zWeld]);
      return seamPts.length - 1;
    };
    const hSeamMap = new Map();
    for (const vid of hBndVerts) {
      const v = host.mesh.verts[vid];
      hSeamMap.set(vid, findOrAddSeamPt(v[0], v[1]));
    }
    const oSeamMap = new Map();
    for (const vid of oBndVerts) {
      const v = orphan.mesh.verts[vid];
      oSeamMap.set(vid, findOrAddSeamPt(v[0], v[1]));
    }

    const out = new MeshBuilder(1e-4);
    const seamOutIdx = seamPts.map(([x, y, z]) => out.verts.push([x, y, z]) - 1);
    const pushTriClean = (a, b, c) => {
      if (a !== b && b !== c && c !== a) out.faces.push([a, b, c]);
    };

    const appendMeshWithSeamSplit = (srcMb, dropFaces, seamMap) => {
      const vMap = new Int32Array(srcMb.verts.length).fill(-1);
      for (const [vid, sid] of seamMap.entries()) vMap[vid] = seamOutIdx[sid];
      const mapV = (vid) => {
        if (vMap[vid] !== -1) return vMap[vid];
        const p = srcMb.verts[vid];
        const ni = out.verts.length;
        out.verts.push([p[0], p[1], p[2]]);
        vMap[vid] = ni;
        return ni;
      };

      for (let fi = 0; fi < srcMb.faces.length; fi++) {
        if (dropFaces.has(fi)) continue;
        const [ia, ib, ic] = srcMb.faces[fi];
        const sa = seamMap.get(ia), sb = seamMap.get(ib), sc = seamMap.get(ic);
        const edgesOnSeam = [
          sa !== undefined && sb !== undefined ? [0, ia, ib, ic, sa, sb] : null,
          sb !== undefined && sc !== undefined ? [1, ib, ic, ia, sb, sc] : null,
          sc !== undefined && sa !== undefined ? [2, ic, ia, ib, sc, sa] : null,
        ].filter(Boolean);

        if (edgesOnSeam.length === 1) {
          const [, , , wOrig, su, sv] = edgesOnSeam[0];
          if (su === sv) continue;
          const pU = seamPts[su], pV = seamPts[sv];
          const dx = pV[0] - pU[0], dy = pV[1] - pU[1];
          const l2 = dx * dx + dy * dy;
          const len = Math.sqrt(l2);
          if (len > 1e-4) {
            const mids = [];
            for (let s = 0; s < seamPts.length; s++) {
              if (s === su || s === sv) continue;
              const ax = seamPts[s][0] - pU[0], ay = seamPts[s][1] - pU[1];
              const perp = Math.abs(ax * dy - ay * dx) / len;
              if (perp > 0.015) continue;
              const dot = (ax * dx + ay * dy) / len;
              if (dot > 0.005 && dot < len - 0.005) {
                mids.push({ sid: s, dot });
              }
            }
            if (mids.length > 0) {
              mids.sort((a, b) => a.dot - b.dot);
              const wOut = mapV(wOrig);
              const seq = [seamOutIdx[su], ...mids.map(m => seamOutIdx[m.sid]), seamOutIdx[sv]];
              for (let k = 0; k < seq.length - 1; k++) {
                pushTriClean(seq[k], seq[k + 1], wOut);
              }
              continue;
            }
          }
        }
        pushTriClean(mapV(ia), mapV(ib), mapV(ic));
      }
    };

    appendMeshWithSeamSplit(host.mesh, hDrop, hSeamMap);
    appendMeshWithSeamSplit(orphan.mesh, oDrop, oSeamMap);

    const qa = out.verifyManifold();
    if (!qa.watertight) return false;

    host.mesh = out;
    host.qa = qa;
    host.bbox = meshBBox(out);
    host.wMm = +(host.bbox.maxX - host.bbox.minX).toFixed(1);
    host.dMm = +(host.bbox.maxY - host.bbox.minY).toFixed(1);
    host.hMm = +(host.bbox.maxZ - host.bbox.minZ).toFixed(1);
    host.cxMm = (host.bbox.minX + host.bbox.maxX) / 2;
    host.cyMm = (host.bbox.minY + host.bbox.maxY) / 2;
    host.czMm = (host.bbox.minZ + host.bbox.maxZ) / 2;
    host._xyMb = null;
    host._ray = null;
    return true;
  };

  let weldedCount = 0;
  for (let passW = 0; passW < 4; passW++) {
    let weldedAny = false;
    for (let pi = 0; pi < pieces.length; pi++) {
      const orphan = pieces[pi];
      if (orphan.role === 'periscope' || orphan.role === 'hatch' || orphan.role === 'embrasure') continue;
      if ((orphan.botSockets + orphan.topStuds) > 0) continue;

      let welded = false;
      if (orphan.zBotCut !== null) {
        const lowHosts = pieces.filter(h =>
          h !== orphan && h.role !== 'periscope' && h.role !== 'hatch' && h.role !== 'embrasure' &&
          (h.botSockets + h.topStuds) > 0 &&
          h.bbox.maxZ >= orphan.zBotCut - 0.12 &&
          h.bbox.maxX > orphan.bbox.minX + 1.0 && h.bbox.minX < orphan.bbox.maxX - 1.0 &&
          h.bbox.maxY > orphan.bbox.minY + 1.0 && h.bbox.minY < orphan.bbox.maxY - 1.0
        );
        for (const host of lowHosts) {
          if (tryWeldCsg(host, orphan, -1) || tryWeldOrphanToHost(host, orphan, orphan.zBotCut, true)) {
            welded = true;
            break;
          }
        }
      }
      if (!welded && orphan.zTopCut !== null) {
        const highHosts = pieces.filter(h =>
          h !== orphan && h.role !== 'periscope' && h.role !== 'hatch' && h.role !== 'embrasure' &&
          (h.botSockets + h.topStuds) > 0 &&
          h.bbox.minZ <= orphan.zTopCut + 0.12 &&
          h.bbox.maxX > orphan.bbox.minX + 1.0 && h.bbox.minX < orphan.bbox.maxX - 1.0 &&
          h.bbox.maxY > orphan.bbox.minY + 1.0 && h.bbox.minY < orphan.bbox.maxY - 1.0
        );
        for (const host of highHosts) {
          if (tryWeldCsg(host, orphan, +1) || tryWeldOrphanToHost(host, orphan, orphan.zTopCut, false)) {
            welded = true;
            break;
          }
        }
      }
      // Fallback for vertical-cut / side-adjacent orphans when Manifold CSG is available
      if (!welded && csg) {
        const sideHosts = pieces.filter(h =>
          h !== orphan && h.role !== 'periscope' && h.role !== 'hatch' && h.role !== 'embrasure' &&
          h.mat === orphan.mat &&
          (h.botSockets + h.topStuds) > 0 &&
          h.bbox.maxX >= orphan.bbox.minX - 0.15 && h.bbox.minX <= orphan.bbox.maxX + 0.15 &&
          h.bbox.maxY >= orphan.bbox.minY - 0.15 && h.bbox.minY <= orphan.bbox.maxY + 0.15 &&
          h.bbox.maxZ >= orphan.bbox.minZ - 0.15 && h.bbox.minZ <= orphan.bbox.maxZ + 0.15
        );
        for (const host of sideHosts) {
          if (tryWeldCsg(host, orphan, 0)) {
            welded = true;
            break;
          }
        }
      }
      if (welded) {
        pieces.splice(pi, 1);
        pi--;
        weldedCount++;
        weldedAny = true;
      }
    }
    if (!weldedAny) break;
  }
  return weldedCount;
}

function carveConeLogoOnBottom(mb, botJointPts = [], sockR = LEGO_SOCK_R, { dryRun = false } = {}) {
  if (!mb || !mb.faces.length) return { mesh: mb, placed: false };
  const bb = meshBBox(mb);
  if ((bb.maxX - bb.minX) < 3.8 || (bb.maxY - bb.minY) < 3.8) return { mesh: mb, placed: false };
  const verts = mb.verts;
  const candIndices = [];
  const normInfo = [];

  // Collect ALL downward-facing triangles (flat z=const, stepped undersides, 10% sloped roofs, arch facets)
  for (let i = 0; i < mb.faces.length; i++) {
    const [ia, ib, ic] = mb.faces[i];
    const A = verts[ia], B = verts[ib], C = verts[ic];
    const ux = B[0] - A[0], uy = B[1] - A[1], uz = B[2] - A[2];
    const vx = C[0] - A[0], vy = C[1] - A[1], vz = C[2] - A[2];
    let nx = uy * vz - uz * vy, ny = uz * vx - ux * vz, nz = ux * vy - uy * vx;
    const len = Math.hypot(nx, ny, nz);
    if (len < 1e-8) continue;
    nx /= len; ny /= len; nz /= len;
    if (nz > -0.62) continue;
    normInfo[i] = { nx, ny, nz, area: 0.5 * len };
    candIndices.push(i);
  }
  if (!candIndices.length) return { mesh: mb, placed: false };

  const edgeToFaces = new Map();
  for (const fi of candIndices) {
    const [ia, ib, ic] = mb.faces[fi];
    for (const [u, v] of [[ia, ib], [ib, ic], [ic, ia]]) {
      const ek = u < v ? `${u}_${v}` : `${v}_${u}`;
      if (!edgeToFaces.has(ek)) edgeToFaces.set(ek, []);
      edgeToFaces.get(ek).push(fi);
    }
  }
  const visited = new Set();
  const patches = [];
  for (const startFi of candIndices) {
    if (visited.has(startFi)) continue;
    const q = [startFi];
    visited.add(startFi);
    const faces = [];
    const patchVertIds = new Set();
    const n0 = normInfo[startFi];
    let areaSum = 0;
    let zSum = 0;
    while (q.length) {
      const fi = q.pop();
      faces.push(fi);
      areaSum += normInfo[fi].area;
      const [ia, ib, ic] = mb.faces[fi];
      patchVertIds.add(ia); patchVertIds.add(ib); patchVertIds.add(ic);
      zSum += (verts[ia][2] + verts[ib][2] + verts[ic][2]) / 3;
      for (const [u, v] of [[ia, ib], [ib, ic], [ic, ia]]) {
        const ek = u < v ? `${u}_${v}` : `${v}_${u}`;
        for (const nb of (edgeToFaces.get(ek) || [])) {
          if (visited.has(nb)) continue;
          const nn = normInfo[nb];
          if (n0.nx * nn.nx + n0.ny * nn.ny + n0.nz * nn.nz > 0.996) {
            visited.add(nb);
            q.push(nb);
          }
        }
      }
    }
    if (areaSum < 16.0) continue; // Cone logo needs at least ~3.6 x 4.8 mm patch
    const plane = fitPlaneZ([...patchVertIds].map(vid => verts[vid]));
    if (plane.maxErr <= 0.14) {
      patches.push({
        faces,
        plane,
        area: areaSum,
        avgZ: zSum / faces.length,
        isHoriz: n0.nz < -0.985 ? 0 : 1,
      });
    }
  }
  if (!patches.length) return { mesh: mb, placed: false };

  // Prefer horizontal downward faces first, then larger area / lower resting Z
  patches.sort((a, b) => (a.isHoriz - b.isHoriz) || (b.area - a.area) || (a.avgZ - b.avgZ));

  let ray = null;
  for (const p of patches) {
    const { faces, plane } = p;
    const segIds = [];
    for (const fi of faces) {
      const [ia, ib, ic] = mb.faces[fi];
      segIds.push([ia, ib], [ib, ic], [ic, ia]);
    }
    const loops = stitchDirectedLoopsById(segIds, verts, 2);
    if (!loops.length) continue;
    const groups = buildPolygonHierarchy(loops, true);
    const zFn = (x, y) => plane.a * x + plane.b * y + plane.c;

    for (const g of groups) {
      const rejected = [];
      for (let attempt = 0; attempt < 4; attempt++) {
        const placement = findConeLogoPlacement(g.outerCCW, g.holesCW, botJointPts, sockR, (shapes, cx, cy) => {
          if (rejected.some(([rx, ry]) => Math.hypot(rx - cx, ry - cy) < 2.0)) return false;
          if (!ray) ray = buildPieceRay(mb, bb);
          for (const sh of shapes) {
            for (const [px, py] of sh.ccw) {
              const z0 = zFn(px, py);
              if (!isContinuouslySolidZ(ray, px, py, z0 + 0.04, z0 + CONE_LOGO_DEPTH + 0.55)) return false;
            }
          }
          return true;
        });
        if (!placement) break;

        const replaceSet = new Set(faces);
        const out = new MeshBuilder(1e-4);
        for (let i = 0; i < verts.length; i++) out.verts.push([verts[i][0], verts[i][1], verts[i][2]]);
        for (let i = 0; i < mb.faces.length; i++) {
          if (!replaceSet.has(i)) {
            const f = mb.faces[i];
            out.faces.push([f[0], f[1], f[2]]);
          }
        }

        for (const og of groups) {
          const extraHoles = og === g ? placement.shapes.map(s => s.cw) : [];
          const { points, triangles } = triangulateCapWatertight(og.outerCCW, [...og.holesCW, ...extraHoles]);
          const vIdx = points.map((pt) => {
            if (pt[2] !== undefined) return pt[2];
            return out.addVertex(pt[0], pt[1], zFn(pt[0], pt[1]));
          });
          for (const [t0, t1, t2] of triangles) {
            out.faces.push([vIdx[t0], vIdx[t2], vIdx[t1]]);
          }
          if (og === g) {
            for (const sh of placement.shapes) {
              const cw = sh.cw;
              const ccw = sh.ccw;
              const zCeil = Math.max(...cw.map(pt => zFn(pt[0], pt[1]))) + CONE_LOGO_DEPTH;
              for (let k = 0; k < cw.length; k++) {
                const p0 = cw[k], p1 = cw[(k + 1) % cw.length];
                const z0 = zFn(p0[0], p0[1]), z1 = zFn(p1[0], p1[1]);
                out.addQuadPts([p0[0], p0[1], z0], [p1[0], p1[1], z1], [p1[0], p1[1], zCeil], [p0[0], p0[1], zCeil]);
              }
              out.addHorizontalCap(ccw, [], zCeil, false);
            }
          }
        }

        if (out.verifyManifold().watertight) {
          return { mesh: out, placed: true, cx: placement.cx, cy: placement.cy };
        }
        rejected.push([placement.cx, placement.cy]);
      }
    }
  }
  return { mesh: mb, placed: false };
}

// ============================================================================
// 4. PRINT PLATES, LAYER STLS, BOM & ZIP ARCHIVE FOR SLICED LEČO KIT
// ============================================================================
function appendTranslatedMm(dstMb, srcMb, dx, dy, dz) {
  const base = dstMb.verts.length;
  for (let i = 0; i < srcMb.verts.length; i++) {
    const v = srcMb.verts[i];
    dstMb.verts.push([v[0] + dx, v[1] + dy, v[2] + dz]);
  }
  for (let i = 0; i < srcMb.faces.length; i++) {
    const f = srcMb.faces[i];
    dstMb.faces.push([f[0] + base, f[1] + base, f[2] + base]);
  }
}

export function buildSlicedPrintPlate(pieces, { gapMm = 2.8, maxRowWidthMm = 205 } = {}) {
  const sorted = [...pieces].sort((a, b) => (b.wMm * b.dMm) - (a.wMm * a.dMm));
  let totalArea = 0;
  for (const p of sorted) totalArea += (p.wMm + gapMm) * (p.dMm + gapMm);
  const targetW = Math.min(maxRowWidthMm, Math.max(90, Math.sqrt(totalArea * 1.2)));

  const mb = new MeshBuilder(1e-4);
  let curX = 0, curY = 0, rowH = 0, usedW = 0;
  for (const p of sorted) {
    if (curX > 0 && curX + p.wMm > targetW) {
      curX = 0;
      curY += rowH + gapMm;
      rowH = 0;
    }
    appendTranslatedMm(mb, p.mesh, curX - p.bbox.minX, curY - p.bbox.minY, -p.bbox.minZ);
    curX += p.wMm + gapMm;
    if (curX - gapMm > usedW) usedW = curX - gapMm;
    if (p.dMm > rowH) rowH = p.dMm;
  }
  return {
    mesh: mb,
    widthMm: +usedW.toFixed(1),
    depthMm: +(curY + rowH).toFixed(1),
    count: sorted.length,
  };
}

export function buildSlicedPrintPlates(pieces, { gapMm = 2.8, maxW = 205, maxD = 205 } = {}) {
  const sorted = [...pieces].sort((a, b) => (b.wMm * b.dMm) - (a.wMm * a.dMm));
  const plates = [];
  let mb = new MeshBuilder(1e-4);
  let curX = 0, curY = 0, rowH = 0, usedW = 0, count = 0;
  const flush = () => {
    if (!count) return;
    plates.push({ mesh: mb, widthMm: +usedW.toFixed(1), depthMm: +(curY + rowH).toFixed(1), count });
    mb = new MeshBuilder(1e-4);
    curX = 0; curY = 0; rowH = 0; usedW = 0; count = 0;
  };
  for (const p of sorted) {
    if (curX > 0 && curX + p.wMm > maxW) {
      curX = 0;
      curY += rowH + gapMm;
      rowH = 0;
    }
    if (curY > 0 && curY + p.dMm > maxD) flush();
    appendTranslatedMm(mb, p.mesh, curX - p.bbox.minX, curY - p.bbox.minY, -p.bbox.minZ);
    curX += p.wMm + gapMm;
    if (curX - gapMm > usedW) usedW = curX - gapMm;
    if (p.dMm > rowH) rowH = p.dMm;
    count++;
  }
  flush();
  return plates;
}

export function buildSlicedLayerMesh(kit, iz) {
  const layerPieces = kit.pieces.filter(p => p.iz === iz);
  return buildSlicedPrintPlate(layerPieces, { gapMm: 2.5, maxRowWidthMm: 205 });
}

export function buildSlicedBomText(kit) {
  const s = kit.spec;
  const meta = kit.meta || {};
  const fit = normalizeLegoFit({ studDiamMm: kit.studDiamMm, sockDiamMm: kit.sockDiamMm });
  const appTitle = meta.appTitle || (s ? 'ŘOP2STL' : 'STL2LEČO');
  const scaleStr = meta.scaleLabel || (s ? ` · 1:${s.scaleDenom}` : '');
  const objLabel = meta.objectLabel || (s ? (s.name || s.id) : '3D model');
  const webUrl = meta.webUrl || (s ? 'https://klepeto.kuzelovi.cz/rop/' : 'https://klepeto.kuzelovi.cz/leco/');
  const lines = [];
  lines.push(`${appTitle} — LEČALIZUJ! (Přesný tvar rozřezaný na LEČO dílky${scaleStr})`);
  lines.push(`Objekt: ${objLabel}`);
  lines.push(`Vrstvy: ${kit.nLayers} (výška vrstvy ~${kit.dzMm} mm) · mřížka řezů ${kit.blockStepMm} mm na vazbu`);
  lines.push(`Celkem dílků: ${kit.totalPieces} ks · zacvakávací LEČO spoje: ${kit.totalStuds} párů (stud Ø ${fit.studDiamMm.toFixed(2).replace('.', ',')} / anti-stud Ø ${fit.sockDiamMm.toFixed(2).replace('.', ',')} mm)`);
  if (kit.periscopeCount) {
    lines.push(`Samostatné periskopy R246: ${kit.periscopeCount} ks (čep pro zasunutí do slotu ve stropnici)`);
  }
  lines.push(`Web: ${webUrl}`);
  lines.push('');
  lines.push('=== PŘEHLED DÍLKŮ PO VRSTVÁCH ===');
  for (let iz = 0; iz < kit.nLayers; iz++) {
    const lp = kit.pieces.filter(p => p.iz === iz);
    const isAddonLayer = lp.length > 0 && lp.every(p => p.role === 'periscope' || p.role === 'hatch' || p.role === 'embrasure');
    lines.push(`\n${isAddonLayer ? 'Samostatné příslušenství (periskopy / poklop / střílny)' : `Vrstva ${String(iz + 1).padStart(2, '0')}`} (${lp.length} dílků):`);
    for (const p of lp) {
      if (p.role === 'periscope') {
        lines.push(`  - ${p.code}  ${p.wMm} × ${p.dMm} × ${p.hMm} mm  [samostatný periskop: čep Ø ${p.pegDiamMm} mm -> slot Ø ${p.slotDiamMm} mm]  [${p.mat}]`);
      } else if (p.role === 'hatch') {
        lines.push(`  - ${p.code}  ${p.wMm} × ${p.dMm} × ${p.hMm} mm  [samostatný ocelový poklop šachty na 2 pantech]  [${p.mat}]`);
      } else if (p.role === 'embrasure') {
        lines.push(`  - ${p.code}  ${p.wMm} × ${p.dMm} × ${p.hMm} mm  [samostatná ocelolitinová střílna (${p.embrasureLabel || p.code})]  [${p.mat}]`);
      } else {
        const slotInfo = p.topSlots ? `, sloty periskopů: ${p.topSlots}×` : '';
        lines.push(`  - ${p.code}  ${p.wMm} × ${p.dMm} × ${p.hMm} mm  [dole: ${p.botSockets}× anti-stud, nahoře: ${p.topStuds}× stud${slotInfo}]  [${p.mat}]`);
      }
    }
  }
  return lines.join('\n') + '\n';
}

export function buildSlicedPartsOnlyZip(kit, tag = 'rop2stl-leco-rez') {
  const prefix = (kit.meta && kit.meta.stlPrefix) || (kit.spec ? 'rop2stl' : 'stl2leco');
  const entries = [{ name: 'soupiska-a-navod-BOM.txt', data: buildSlicedBomText(kit) }];
  for (const p of kit.pieces) {
    const matLabel = p.role === 'periscope' ? 'periskop' : (p.role === 'hatch' ? 'poklop' : (p.role === 'embrasure' ? 'strilna' : p.mat));
    entries.push({
      name: `dily/${p.code}_${matLabel}.stl`,
      data: meshToBinarySTL(p.mesh, 1.0, { headerText: `${prefix} lecalizuj-slice ${tag} ${p.code}` }),
    });
  }
  return buildZipArchive(entries);
}

export function buildSlicedZip(kit, tag = 'rop2stl-leco-rez') {
  const prefix = (kit.meta && kit.meta.stlPrefix) || (kit.spec ? 'rop2stl' : 'stl2leco');
  const entries = [];
  entries.push({ name: 'soupiska-a-navod-BOM.txt', data: buildSlicedBomText(kit) });

  const plates = buildSlicedPrintPlates(kit.pieces, { maxW: 205, maxD: 205 });
  for (let pi = 0; pi < plates.length; pi++) {
    const p = plates[pi];
    const suf = plates.length > 1 ? `-p${pi + 1}` : '';
    entries.push({
      name: `desky/${tag}-deska${suf}.stl`,
      data: meshToBinarySTL(p.mesh, 1.0, { headerText: `${prefix} lecalizuj-slice ${tag} plate${suf} (${p.count} pcs)` }),
    });
  }

  for (let iz = 0; iz < kit.nLayers; iz++) {
    const layer = buildSlicedLayerMesh(kit, iz);
    if (!layer.count) continue;
    const n2 = String(iz + 1).padStart(2, '0');
    entries.push({
      name: `vrstvy/vrstva-${n2}_${layer.count}ks.stl`,
      data: meshToBinarySTL(layer.mesh, 1.0, { headerText: `${prefix} lecalizuj-slice ${tag} layer-${n2}` }),
    });
  }

  for (const p of kit.pieces) {
    const matLabel = p.role === 'periscope' ? 'periskop' : (p.role === 'hatch' ? 'poklop' : (p.role === 'embrasure' ? 'strilna' : p.mat));
    entries.push({
      name: `dily/${p.code}_${matLabel}.stl`,
      data: meshToBinarySTL(p.mesh, 1.0, { headerText: `${prefix} lecalizuj-slice ${tag} ${p.code}` }),
    });
  }

  return buildZipArchive(entries);
}
