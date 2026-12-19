# leco-core

> [Česká verze (README.md)](README.md)

Shared generic **LEČO** core (Mode 1 voxelizer + Mode 2 exact analytical slicer + Manifold 3D WASM CSG + exporters) for **[ŘOP2STL](https://github.com/Vilda007/rop2stl)** and **[STL2LEČO](https://github.com/Vilda007/stl2leco)**.

Pure ES modules with no bundler required — designed to run directly in the browser (including static FTP hosting) as well as in Node.js.

## Modules (`src/`)

| File | Purpose |
|---|---|
| `src/polygon-ops.js` | 2D computational geometry, earcut triangulation with holes, `MeshBuilder`, `verifyManifold()` |
| `src/font-arial-black.js` | Arial Black vector glyphs (103 characters including Czech diacritics) |
| `src/bottom-stamp.js` | Negative debossed bottom stamp (`0.50 mm`) |
| `src/cone-logo.js` | Negative debossed Traffic Cone logo (`0.20 mm`, `3.60 × 4.80 mm`) |
| `src/stl-exporter.js` | Binary STL serializer (`meshToBinarySTL`, automatic `Z = 0` build-plate placement) |
| `src/csg-manifold.js` | Lazy singleton `manifold-3d` WASM loader (`loadManifold`, `getLoadedManifold`), `createCsgScope`, 3D CSG helpers |
| `src/legalize-core.js` | **Mode 1**: `legalizeVoxelGroups`, `legalizeMesh`, brick/plate/slope templates, calibration kit, print plates, BOM, pure-JS ZIP |
| `src/legalize-slice-core.js` | **Mode 2**: `sliceShellsIntoLegoPieces`, `legalizeSliceMesh`, topological half-space slicer, 3D stud/anti-stud connectors, Cone logo, print plates, BOM, ZIP |

## Main Entry Points & Options

### Mode 1 (`legalize-core.js`)
- `legalizeMesh(input, opts)` — accepts a `MeshBuilder` or `Float32Array` (`positionsMm`).
- `legalizeVoxelGroups(groups, opts)` — accepts `{ concrete, metal, grass }` arrays of `Float32Array`.
- Key options: `studDiamMm`, `sockDiamMm`, `roofStuds`, `hollowBottoms` (hollow undersides with tubes/pins vs. blind sockets), `treatAsSolid` (fills enclosed internal cavities), `hollowCore`, `periscopeCirclesMm`, `meta`.

### Mode 2 (`legalize-slice-core.js`)
- `legalizeSliceMesh(mb, opts)` — slices a single `MeshBuilder` in mm.
- `sliceShellsIntoLegoPieces(concreteRaw, topAddonRaw, opts)` — generic multi-layer slicer (used e.g. by the ŘOP2STL adapter for stories and periscopes).
- Key options: `csg` (Manifold WASM instance or `null` for pure-JS fallback), `roofStuds`, `bottomAntistuds`, `treatAsSolid` (`stripInternalCavityShells`), `studDiamMm`, `sockDiamMm`, `meta`.

## Syncing Into Target Projects

Both target repositories include `tools/sync-leco-core.py`:

```bash
python tools/sync-leco-core.py --check   # verify 100% match with leco-core/src
python tools/sync-leco-core.py --pull    # pull leco-core/src -> web/js/leco-core/
python tools/sync-leco-core.py --push    # push local edits -> leco-core/src
```

In target repositories, `csg-manifold.js` resolves `../vendor/manifold/manifold.js` and `manifold.wasm` (with a jsDelivr CDN fallback).

## Geometric Invariants

- Every generated piece and print plate MUST pass `verifyManifold()` (`watertight: true`, `boundaryEdges: 0`, `nonManifoldEdges: 0`).
- Every piece has `>= 1` connection (`zeroConn === 0`), 1-to-1 seam bijection (`unmatedCovered === 0`), and 2D/3D stud & anti-stud containment (`outsideStuds === 0`, `exposedSockets === 0`).

## License

The `leco-core` codebase is licensed under **CC BY-NC-SA 4.0** (see [LICENSE](LICENSE)).
