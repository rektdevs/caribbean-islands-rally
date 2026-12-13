# Caribbean Islands Rally

A browser driving, boating and flying game written in C++ and compiled to WebAssembly + WebGL2, set on 1:1 models of
six Caribbean islands: Dominica, Martinique, Saint Lucia, Saint Vincent, Grenada and Barbados.

- `game/`: the game: C++ engine (`src/`), web page (`web/shell.html`), packed island data (`assets/<island>/`),
  `build.sh`. See [game/README.md](game/README.md) for controls, architecture, checks and profiling.
- `scripts/`: the data pipeline. `island.py <id>` builds an island end to end (Copernicus DEM, ESA WorldCover,
  Overture roads and buildings → heightmap, surface map, roads, buildings, stages, spawns, harbours, helipads, minimap).
  Saint Lucia was built with the earlier single-island scripts (`build_rasters.py`, `build_roads.py`, `build_extras.py`,
  `pack_game_assets.py`, `make_stages.py`, `make_boat_heli_spawns.py`) and then moved into `game/assets/saint-lucia/`.

**Play:** https://rektdevs.github.io/caribbean-islands-rally/ (add `#martinique`, `#dominica`, … to open an island)

## Build and run
```bash
source /path/to/emsdk/emsdk_env.sh
cd game && ./build.sh
cd build && python3 -m http.server 8000   # http://localhost:8000/#martinique
```

Pushing to `main` rebuilds the game and redeploys GitHub Pages (`.github/workflows/pages.yml`).

## Licence
Code: MIT ([LICENSE](LICENSE)). Island data: its own open licences, see [DATA_LICENSES.md](DATA_LICENSES.md).
Terrain: Copernicus DEM GLO-30 © DLR/ESA/Airbus · Land cover: ESA WorldCover 2021 (CC BY 4.0) ·
Roads and buildings: © OpenStreetMap contributors, Overture Maps Foundation (ODbL).
