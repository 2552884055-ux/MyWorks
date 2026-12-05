#!/usr/bin/env bash
set -eo pipefail
source devel/setup.bash
work="$PWD/logs/thesis-experiments/ray-overlay"
mkdir -p "$work/src/plan_env"
cp -a src/ego-planner/src/planner/plan_env/. "$work/src/plan_env/"
python3 - "$work/src/plan_env/src/grid_map.cpp" <<'PY'
import sys
from pathlib import Path
p=Path(sys.argv[1])
s=p.read_text()
first=s.index('void GridMap::raycastProcess()')
last=s.index('  min_x = min(min_x, md_.camera_pos_',first)
part=s[first:last]
part=part.replace('  RayCaster raycaster;', '''  bool clear_free_space = true;
  ros::param::getCached("/thesis/ray_free_clear", clear_free_space);
  RayCaster raycaster;''',1)
part=part.replace('vox_idx = setCacheOccupancy(pt_w, 0);',
    'vox_idx = clear_free_space ? setCacheOccupancy(pt_w, 0) : INVALID_IDX;')
part=part.replace('    // raycasting between camera center and point',
    '    if (!clear_free_space) continue;\n\n    // raycasting between camera center and point',1)
assert part.count('clear_free_space')==5
p.write_text(s[:first]+part+s[last:])
PY
cd "$work"
catkin_make --pkg plan_env -j8
