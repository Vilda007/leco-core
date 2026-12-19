# leco-core

> [English version (README.en.md)](README.en.md)

Sdílené generické LEČO jádro (Režim 1 voxelizér + Režim 2 přesný řezač + Manifold 3D WASM CSG + exportéry) pro projekty **[ŘOP2STL](https://github.com/Vilda007/rop2stl)** a **[STL2LEČO](https://github.com/Vilda007/stl2leco)**.

Čisté ES moduly bez bundleru — navržené pro přímé spuštění v prohlížeči (včetně statického FTP hostingu) i v Node.js.

## Moduly (`src/`)

| Soubor | Účel |
|---|---|
| `src/polygon-ops.js` | 2D výpočetní geometrie, earcut triangulace s děrami, `MeshBuilder`, `verifyManifold()` |
| `src/font-arial-black.js` | Vektorové glyphy Arial Black (103 znaků vč. české diakritiky) |
| `src/bottom-stamp.js` | Negativní spodní razítko (`0,50 mm`) |
| `src/cone-logo.js` | Negativní logo dopravního kuželu (`0,20 mm`, `3,60 × 4,80 mm`) |
| `src/stl-exporter.js` | Binární STL serializér (`meshToBinarySTL`, automatické usazení na `Z = 0`) |
| `src/csg-manifold.js` | Lazy singleton loader `manifold-3d` WASM (`loadManifold`, `getLoadedManifold`), `createCsgScope`, 3D CSG operace |
| `src/legalize-core.js` | **Režim 1**: `legalizeVoxelGroups`, `legalizeMesh`, šablony kostek/destiček/šikmin, kalibrační sada, tiskové desky, BOM, pure-JS ZIP |
| `src/legalize-slice-core.js` | **Režim 2**: `sliceShellsIntoLegoPieces`, `legalizeSliceMesh`, topologický řezač, 3D stud/anti-stud konektory, Cone logo, desky, BOM, ZIP |

## Hlavní vstupní body a volby

### Režim 1 (`legalize-core.js`)
- `legalizeMesh(input, opts)` — přijímá `MeshBuilder` nebo `Float32Array` (`positionsMm`).
- `legalizeVoxelGroups(groups, opts)` — přijímá `{ concrete, metal, grass }` pole `Float32Array`.
- Hlavní volby: `studDiamMm`, `sockDiamMm`, `roofStuds`, `hollowBottoms` (duté spodky s trubičkami/čepy vs. slepé dutiny), `treatAsSolid` (vyplnění vnitřních dutin), `hollowCore`, `periscopeCirclesMm`, `meta`.

### Režim 2 (`legalize-slice-core.js`)
- `legalizeSliceMesh(mb, opts)` — rozřezání jednoho `MeshBuilder` v mm.
- `sliceShellsIntoLegoPieces(concreteRaw, topAddonRaw, opts)` — obecné vícevrstvé řezání (využívá např. ŘOP2STL adaptér pro patra a periskopy).
- Hlavní volby: `csg` (Manifold WASM instance nebo `null` pro pure-JS fallback), `roofStuds`, `bottomAntistuds`, `treatAsSolid` (`stripInternalCavityShells`), `studDiamMm`, `sockDiamMm`, `meta`.

## Synchronizace do cílových projektů

Oba cílové projekty obsahují `tools/sync-leco-core.py`:

```bash
python tools/sync-leco-core.py --check   # ověří 100% shodu s leco-core/src
python tools/sync-leco-core.py --pull    # stáhne leco-core/src -> web/js/leco-core/
python tools/sync-leco-core.py --push    # propíše lokální úpravy -> leco-core/src
```

V cílových repozitářích se `csg-manifold.js` odkazuje na `../vendor/manifold/manifold.js` a `manifold.wasm` (s CDN fallbackem).

## Geometrické invarianty

- Každý vygenerovaný díl i tisková deska musí projít `verifyManifold()` (`watertight: true`, `boundaryEdges: 0`, `nonManifoldEdges: 0`).
- Každý díl má `>= 1` spoj (`zeroConn === 0`), 1:1 bijekci spár (`unmatedCovered === 0`), 2D/3D obsah studů a anti-studů (`outsideStuds === 0`, `exposedSockets === 0`).

## Licence

Kód jádra `leco-core` je šířen pod licencí **CC BY-NC-SA 4.0**.
