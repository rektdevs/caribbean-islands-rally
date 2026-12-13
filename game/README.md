# Caribbean Islands Rally (C++ → WebAssembly + WebGL2)

A browser driving / boating / flying game on 1:1 models of four Caribbean islands (10 m terrain grid each):
Saint Lucia, Saint Vincent, Martinique and Barbados. Pick the island on the title screen; the page loads
`assets/<island>/` (also reachable directly as `index.html#martinique` etc.).

Add or rebuild an island's data: `python3 scripts/island.py <saint-vincent|martinique|barbados>` (configs for
bounding box, UTM zone, towns, harbours and airports live at the top of that script), then `./build.sh`.
One player or two-player split screen (top/bottom). Vehicles: rally car, speedboat (5 harbours), helicopter
(Hewanorra and George F. L. Charles airports). Camera orbits with mouse drag / right stick / I J K L and zooms with the
wheel; the minimap zooms with the wheel, = / − (player 2: ] / [) or the d-pad.

## Build & run
```bash
source /opt/emsdk/emsdk_env.sh     # Emscripten SDK
./build.sh                         # -> build/ (static site, ~16 MB)
cd build && python3 -m http.server 8000   # open http://localhost:8000
```
`build/` can be hosted on any static host (GitHub Pages, Netlify, itch.io HTML5, S3…). It must be served over http(s), not opened as a file.

## Controls
| | Keyboard | Gamepad (standard / Xbox layout) |
|---|---|---|
| Throttle / brake-reverse | W / S, arrows | RT / LT (analog) |
| Steer | A D, arrows | Left stick (analog, curved response) |
| Handbrake | Space | A |
| Look back | B | B |
| Camera (7 views) | C / V | Y / View |
| Reset to road | R | X |
| Shift up / down (manual) | E / Q | RB / LB |
| Pause menu | Esc / P | Start |
| Minimap | M | D-pad down |
Menus work with keyboard, mouse, touch or gamepad. Gamepad rumble on impacts and rough surfaces. Settings persist in the browser.

## Code (src/)
- `car.cpp`: rigid-body car (quaternion orientation, inertia tensor) at 240 Hz. Four suspension struts (spring, bump/rebound
  damping, bump stops, anti-roll bars); tyre model with load-sensitive grip, Pacejka-style lateral curve and a friction circle
  (wheelspin, lock-ups, handbrake rear lock); engine torque curve, rev limiter, engine braking; 6-speed auto/manual gearbox;
  AWD; optional ABS and speed-sensitive steering; body-to-ground contact for rollovers; impulse collisions.
- `boat.cpp`: speedboat: thrust, planing drag, keel grip, rudder authority from speed and prop wash, heave/pitch/roll
  springs riding the swell, grounding in shallows.
- `heli.cpp`: helicopter: rotor spool-up, self-levelling cyclic, yaw, altitude-hold collective with auto-flare near the
  ground, skid landings, rotor strikes on trees and buildings, crash and return to the helipad.
- `traffic.cpp`: AI vehicles on the real road graph, driving on the left, slowing for curves, following, turning at junctions.
- `models.cpp`: procedural lofted rally car with livery, cockpit, spoked wheels, 5 traffic vehicle types, 4 tree species.
- `world.cpp`: map data, bicubic terrain, LOD chunks (5 m near the car up to 160 m far), trees, buildings with gable roofs, and the
  drivable road model: centrelines resampled with Catmull-Rom splines every ~4 m; height profiles smoothed (Gaussian, 12 m) and
  reconciled where roads meet or cross (shared heights, relaxed into each profile, grades limited to 30 %); terrain cut and filled
  within 14 m of each road; crowned road surface with exact width plus 2.5 m soft verges. The physics drives on this geometry
  (spatial index of 1.3 M segment entries), so grip comes from the real road rather than a 10 m raster.
  Measured along all 1,880 km of road centrelines (scripts/road_roughness_baseline.py for the old surface): curvature RMS
  14.8 -> 7.9 mm/m², p99 grade 37 % -> 26 %, centreline on road grip 59.4 % -> 100 %.
- `main.cpp`: rendering (shadow maps, two depth ranges, sky with clouds, sea), cameras, stages, JS interface.
- `web/shell.html`: menus, HUD, input (keyboard / gamepad / touch), audio.

## Assets (assets/)
height.png (16-bit heights) · surface.png (surface classes) · roads/buildings as binary, also wrapped in PNG
(`*_bin.png`) for hosts that only serve common file types · stages.txt · spawns.txt.
Regenerate with `scripts/pack_game_assets.py` and `scripts/make_stages.py`.

## Checks and profiling
- Warnings (expect 0 outside stb_image.h):
  `em++ -std=c++17 -Wall -Wextra -Wshadow -Wno-missing-field-initializers -fsyntax-only src/*.cpp`
- Memory / undefined-behaviour check: build with `-O1 -g -fsanitize=address,undefined -sASSERTIONS=2
  -sINITIAL_MEMORY=512MB -sMAXIMUM_MEMORY=4GB` (otherwise the same flags as build.sh), output beside index.html, and play;
  sanitizer reports appear in the browser console.
- Frame statistics: `Module._perf_ptr()` points at floats: physics, traffic, terrain streaming, render and whole-frame
  CPU ms, draw calls, triangles, chunks rebuilt, render width/height, then draw calls per category (misc, far terrain,
  near terrain, trees, buildings, roads, shadow, vehicles). Load phases are timed in the console.
- Distant terrain (beyond ~2.6 km) is drawn from a few prebuilt 10 km tiles at 80 m spacing; near chunks beyond 3.3 km
  are released. Resolution "Auto" lowers the render scale (to 60 %) when the frame rate falls under 50 fps.
