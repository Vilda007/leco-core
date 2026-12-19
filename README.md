# leco-core

Sdílené generické LEČO jádro (Mode 1 voxelizér + Mode 2 přesný řezač + Manifold WASM CSG + exportéry) pro projekty **ŘOP2STL** a **STL2LEČO**.

## Struktura

- `src/polygon-ops.js` — 2D výpočetní geometrie, earcut triangulace, `MeshBuilder`
- `src/font-arial-black.js` — vektorový font Arial Black (vč. CZ diakritiky)
- `src/bottom-stamp.js` — negativní spodní razítko
- `src/cone-logo.js` — negativní kuželové logo (0,2 mm)
- `src/stl-exporter.js` — binární STL serializér
- `src/csg-manifold.js` — lazy loader `manifold-3d` WASM + CSG pomocné funkce
- `src/legalize-core.js` — Mode 1 (`legalizeVoxelGroups`, `legalizeMesh`, šablony kostek/destiček/šikmin, kalibrační sada, tiskové desky, BOM, ZIP)
- `src/legalize-slice-core.js` — Mode 2 (`sliceShellsIntoLegoPieces`, `legalizeSliceMesh`, přesný řezač, 3D konektory, tiskové desky, BOM, ZIP)

## Synchronizace do projektů

V cílovém repozitáři (`rop2stl`, `stl2leco`):
```bash
python tools/sync-leco-core.py --pull
python tools/sync-leco-core.py --check
```

## Licence

Kód jádra `leco-core` je šířen pod licencí **CC BY-NC-SA 4.0**.
