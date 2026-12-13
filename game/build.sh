#!/bin/bash
# Build the web version. Requires Emscripten:  source /opt/emsdk/emsdk_env.sh
# Output in build/ is a static site: serve it from any web server (python3 -m http.server, GitHub Pages, Netlify...).
set -e
cd "$(dirname "$0")"
rm -rf build && mkdir -p build/assets
em++ -O2 -std=c++17 src/main.cpp src/world.cpp src/models.cpp src/car.cpp src/traffic.cpp src/boat.cpp src/heli.cpp -o build/index.html --shell-file web/shell.html \
  -sUSE_WEBGL2=1 -sMIN_WEBGL_VERSION=2 -sMAX_WEBGL_VERSION=2 \
  -sALLOW_MEMORY_GROWTH=1 -sINITIAL_MEMORY=256MB -sFORCE_FILESYSTEM=1 \
  -sEXPORTED_FUNCTIONS=_main,_spawn,_change_vehicle,_start_stage,_cmd,_set_input,_set_view,_set_paused,_set_mode,_set_setting,_set_players,_cam_orbit,_hud_ptr,_perf_ptr,_start_at,_terrain_h \
  -sEXPORTED_RUNTIME_METHODS=ccall,FS,HEAPF32,addRunDependency,removeRunDependency
sed -i "1s/^<!doctype *html>/<!DOCTYPE html>\n/" build/index.html
for isl in saint-lucia saint-vincent martinique barbados grenada dominica; do
  [ -f assets/$isl/minimap_hi.jpg ] || continue  # skip islands still being built
  mkdir -p build/assets/$isl
  cp assets/$isl/{height.png,surface.png,roads_bin.png,buildings_bin.png,meta.json,spawns.txt,stages.txt,boats.txt,helipads.txt,minimap_hi.jpg} build/assets/$isl/
done
echo "Built: $(du -sh build | cut -f1) in build/"
