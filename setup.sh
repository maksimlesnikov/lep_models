#!/bin/bash
# Настройка симулятора Клевера под задачу ЛЭП.
set -e
# образ Клевера использует локаль latin-1, а в скриптах есть русский текст
export LANG=C.UTF-8 LC_ALL=C.UTF-8 PYTHONIOENCODING=utf-8
HERE="$(cd "$(dirname "$0")" && pwd)"
CLOVER="$(rospack find clover)"
ARUCO="$(rospack find aruco_pose)"
DESC="$(rospack find clover_description)"
SIM="$(rospack find clover_simulation)"
WORLD="$SIM/resources/worlds/clover_aruco.world"

python3 "$HERE/make_map.py" "$ARUCO/map/lep_map.txt"
rosrun clover_simulation aruco_gen --single-model "$ARUCO/map/lep_map.txt"
python3 "$HERE/patch_clover.py" "$CLOVER" "$DESC"
[ -f "$WORLD.orig" ] || cp "$WORLD" "$WORLD.orig"
python3 "$HERE/make_world.py" --template "$WORLD.orig" --out "$WORLD" "$@"
echo "Готово. Запуск: roslaunch clover_simulation simulator.launch"
