// cone-logo.js — Watertight negative-deboss Traffic Cone logo (0.2 mm recess, constant size).
// Used on the underside of EVERY Mode 2 ("Přesný tvar na LEČO dílky") piece.
// Narrowest feature >= 0.42 mm (> 0.4 mm nozzle extrusion width); total footprint 3.60 x 4.80 mm
// so it fits cleanly between 8.0 mm-pitch anti-studs on upper layers as well as flat bottoms.

import { ensureCCW, ensureCW } from './polygon-ops.js?v=LATEST';

export const CONE_LOGO_W = 3.60;
export const CONE_LOGO_H = 4.80;
export const CONE_LOGO_DEPTH = 0.20;

function roundedRectRing(cx, y0, w, h, r, segs = 3) {
  const hw = w / 2;
  const rr = Math.min(r, hw * 0.45, h * 0.45);
  const pts = [];
  const corners = [
    [cx + hw - rr, y0 + rr, -Math.PI / 2, 0],
    [cx + hw - rr, y0 + h - rr, 0, Math.PI / 2],
    [cx - hw + rr, y0 + h - rr, Math.PI / 2, Math.PI],
    [cx - hw + rr, y0 + rr, Math.PI, 1.5 * Math.PI],
  ];
  for (const [kx, ky, a0, a1] of corners) {
    for (let s = 0; s <= segs; s++) {
      const a = a0 + ((a1 - a0) * s) / segs;
      pts.push([kx + rr * Math.cos(a), ky + rr * Math.sin(a)]);
    }
  }
  return pts;
}

const RAW_CONE_SHAPES = (() => {
  const yBase = -CONE_LOGO_H / 2;
  const hwAt = (y) => 1.40 - ((y - 0.87) * (1.40 - 0.34)) / (4.80 - 0.87);
  return [
    // 1. Bottom base bar (y: 0.00..0.45, w: 3.60)
    roundedRectRing(0, yBase + 0.00, 3.60, 0.45, 0.16, 3),
    // 2. Bottom black band (y: 0.87..1.62)
    [
      [-hwAt(0.87), yBase + 0.87],
      [ hwAt(0.87), yBase + 0.87],
      [ hwAt(1.62), yBase + 1.62],
      [-hwAt(1.62), yBase + 1.62],
    ],
    // 3. Middle black band (y: 2.17..2.97)
    [
      [-hwAt(2.17), yBase + 2.17],
      [ hwAt(2.17), yBase + 2.17],
      [ hwAt(2.97), yBase + 2.97],
      [-hwAt(2.97), yBase + 2.97],
    ],
    // 4. Top black band with rounded top cap (y: 3.52..4.80)
    (() => {
      const yb = yBase + 3.52;
      const yt = yBase + 4.80;
      const rTop = 0.14;
      const hwB = hwAt(3.52);
      const hwT = hwAt(4.80) - rTop;
      const pts = [
        [-hwB, yb],
        [ hwB, yb],
      ];
      for (let s = 0; s <= 3; s++) {
        const a = (Math.PI / 2) * (s / 3);
        pts.push([hwT + rTop * Math.cos(a), yt - rTop + rTop * Math.sin(a)]);
      }
      for (let s = 0; s <= 3; s++) {
        const a = Math.PI / 2 + (Math.PI / 2) * (s / 3);
        pts.push([-hwT + rTop * Math.cos(a), yt - rTop + rTop * Math.sin(a)]);
      }
      return pts;
    })(),
  ];
})();

/**
 * Return the 4 CCW/CW polygon rings for the traffic cone logo centered at (cx, cy).
 * `rot` can be 0 (0°), 1 (90°), 2 (180°), 3 (270°), or boolean (`true` -> 1, `false` -> 0).
 */
export function getConeLogoShapes(cx, cy, rot = 0) {
  const rIdx = typeof rot === 'boolean' ? (rot ? 1 : 0) : (((rot % 4) + 4) % 4);
  return RAW_CONE_SHAPES.map((ring) => {
    const mapped = ring.map(([lx, ly]) => {
      // Base bottom-view flip: ux = -lx, uy = ly
      const ux = -lx, uy = ly;
      let px, py;
      if (rIdx === 0) { px = ux; py = uy; }
      else if (rIdx === 1) { px = -uy; py = ux; }
      else if (rIdx === 2) { px = -ux; py = -uy; }
      else { px = uy; py = -ux; }
      return [cx + px, cy + py];
    });
    return {
      ccw: ensureCCW(mapped),
      cw: ensureCW(mapped),
    };
  });
}

/**
 * Extrude the 0.2 mm negative recesses of the cone logo upward from zBot into the solid.
 */
export function extrudeConeLogoRecesses(mb, shapes, zBot, depth = CONE_LOGO_DEPTH) {
  const zCeil = zBot + depth;
  for (const sh of shapes) {
    const cw = sh.cw;
    for (let k = 0; k < cw.length; k++) {
      mb.addVerticalWall(cw[k], cw[(k + 1) % cw.length], zBot, zCeil);
    }
    mb.addHorizontalCap(sh.ccw, [], zCeil, false);
  }
}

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

function segDist2D(ax, ay, bx, by, px, py) {
  const dx = bx - ax, dy = by - ay;
  const l2 = dx * dx + dy * dy;
  let t = l2 > 1e-12 ? ((px - ax) * dx + (py - ay) * dy) / l2 : 0;
  if (t < 0) t = 0; else if (t > 1) t = 1;
  return Math.hypot(px - (ax + t * dx), py - (ay + t * dy));
}

function polyCentroid2D(poly) {
  let a = 0, cx = 0, cy = 0;
  for (let i = 0, n = poly.length; i < n; i++) {
    const [x0, y0] = poly[i];
    const [x1, y1] = poly[(i + 1) % n];
    const cross = x0 * y1 - x1 * y0;
    a += cross;
    cx += (x0 + x1) * cross;
    cy += (y0 + y1) * cross;
  }
  if (Math.abs(a) < 1e-8) return [poly[0][0], poly[0][1]];
  return [cx / (3 * a), cy / (3 * a)];
}

/**
 * Find a valid placement (cx, cy, rot, shapes) for the constant-size cone logo on a planar bottom cap,
 * strictly inside `outerPoly` (and outside any `existingHoles`), and clear of all `botSockets`!
 */
export function findConeLogoPlacement(outerPoly, existingHoles = [], botSockets = [], sockR = 2.60, acceptFn = null) {
  let minX = Infinity, maxX = -Infinity, minY = Infinity, maxY = -Infinity;
  for (const [x, y] of outerPoly) {
    if (x < minX) minX = x; if (x > maxX) maxX = x;
    if (y < minY) minY = y; if (y > maxY) maxY = y;
  }
  if ((maxX - minX) < CONE_LOGO_W + 0.35 && (maxY - minY) < CONE_LOGO_W + 0.35) return null;

  const cx0 = (minX + maxX) / 2;
  const cy0 = (minY + maxY) / 2;
  const [centX, centY] = polyCentroid2D(outerPoly);
  const edgeMargin = 0.22;

  const isClear = (cx, cy, rIdx, minSocketDist, holeMargin) => {
    const hw = (rIdx % 2 === 1 ? CONE_LOGO_H : CONE_LOGO_W) / 2;
    const hh = (rIdx % 2 === 1 ? CONE_LOGO_W : CONE_LOGO_H) / 2;
    if (cx - hw < minX + edgeMargin || cx + hw > maxX - edgeMargin ||
        cy - hh < minY + edgeMargin || cy + hh > maxY - edgeMargin) {
      return null;
    }
    const shapes = getConeLogoShapes(cx, cy, rIdx);
    for (const sh of shapes) {
      const ring = sh.ccw;
      for (let i = 0; i < ring.length; i++) {
        const a = ring[i], b = ring[(i + 1) % ring.length];
        const mid = [(a[0] + b[0]) / 2, (a[1] + b[1]) / 2];
        for (const [sx, sy] of [a, mid]) {
          if (!pointInPoly2D(sx, sy, outerPoly)) return null;
          if (distToPolyEdges2D(sx, sy, outerPoly) < edgeMargin) return null;
          for (const h of existingHoles) {
            if (pointInPoly2D(sx, sy, h) || distToPolyEdges2D(sx, sy, h) < holeMargin) return null;
          }
        }
        for (const [bx, by] of botSockets) {
          if (segDist2D(a[0], a[1], b[0], b[1], bx, by) < minSocketDist) return null;
        }
      }
    }
    return shapes;
  };

  const candidates = [
    [centX, centY],
    [cx0, cy0],
  ];

  // Midpoints & 4-way nudges between nearby anti-studs (intersections of the 8mm grid)
  for (let i = 0; i < botSockets.length; i++) {
    for (let j = i + 1; j < botSockets.length; j++) {
      const d = Math.hypot(botSockets[i][0] - botSockets[j][0], botSockets[i][1] - botSockets[j][1]);
      if (d < 13.0) {
        const mx = (botSockets[i][0] + botSockets[j][0]) / 2;
        const my = (botSockets[i][1] + botSockets[j][1]) / 2;
        candidates.push(
          [mx, my],
          [mx, my + 0.45], [mx, my - 0.45], [mx + 0.45, my], [mx - 0.45, my],
          [mx, my + 0.70], [mx, my - 0.70], [mx + 0.70, my], [mx - 0.70, my]
        );
      }
    }
  }

  // Exhaustive fine interior grid sorted by distance to polygon centroid!
  const spanW = maxX - minX, spanD = maxY - minY;
  const step = Math.max(0.65, Math.min(1.2, Math.max(spanW, spanD) / 45));
  const gridPts = [];
  for (let x = minX + 2.0; x <= maxX - 2.0; x += step) {
    for (let y = minY + 2.0; y <= maxY - 2.0; y += step) {
      if (pointInPoly2D(x, y, outerPoly)) {
        gridPts.push([x, y, Math.hypot(x - centX, y - centY)]);
      }
    }
  }
  gridPts.sort((a, b) => a[2] - b[2]);
  for (const [gx, gy] of gridPts) candidates.push([gx, gy]);

  for (const [minSock, hMarg] of [[sockR + 0.22, 0.22], [sockR + 0.10, 0.10]]) {
    for (const rIdx of [0, 2, 1, 3]) {
      for (const [cx, cy] of candidates) {
        const shapes = isClear(cx, cy, rIdx, minSock, hMarg);
        if (shapes && (!acceptFn || acceptFn(shapes, cx, cy))) {
          return { cx, cy, rotated90: (rIdx % 2) === 1, rotIdx: rIdx, shapes };
        }
      }
    }
  }
  return null;
}
