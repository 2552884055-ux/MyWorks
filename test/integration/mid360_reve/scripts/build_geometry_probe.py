#!/usr/bin/env python3
"""Build a read-only FAST-LIO geometry probe from the existing catkin build."""
from pathlib import Path
import argparse
import re
import shlex
import subprocess


def insert_once(source, anchor, added):
    if source.count(anchor) != 1:
        raise ValueError(f"Expected one insertion point: {anchor!r}")
    return source.replace(anchor, added, 1)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    root = Path(__file__).resolve().parents[4]
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=True)
    source_path = root / "src/FAST_LIO_GLOBAL/src/laserMapping.cpp"
    source = source_path.read_text()
    source = '#include <cstdlib>\n#include <iomanip>\n' + source
    source = insert_once(source, 'using RadarImuWindow',
                         'static M3D geometry_information = M3D::Zero();\n'
                         'static int geometry_matches = 0;\n\nusing RadarImuWindow')
    source = insert_once(source, '    // Degeneracy-aware LiDAR translational projection',
                         '''    const auto translation_jacobian = ekfom_data.h_x.leftCols<3>();
    geometry_information.noalias() = translation_jacobian.transpose() * translation_jacobian;
    geometry_matches = effct_feat_num;

    // Degeneracy-aware LiDAR translational projection''')
    source = insert_once(source, '            double solve_H_time = 0;',
                         '''            double solve_H_time = 0;
            geometry_matches = 0;''')
    source = insert_once(source, '            state_point = kf.get_x();\n            euler_cur',
                         '''            state_point = kf.get_x();
            static std::ofstream geometry_csv(std::getenv("LIO_GEOMETRY_CSV"));
            geometry_csv << std::fixed << std::setprecision(9) << lidar_end_time
                         << ',' << geometry_matches << std::setprecision(15);
            for (int row = 0; row < 3; ++row)
                for (int col = row; col < 3; ++col)
                    geometry_csv << ',' << (geometry_matches ? geometry_information(row, col) : 0.0);
            for (int axis = 0; axis < 3; ++axis)
                geometry_csv << ',' << state_point.pos(axis);
            geometry_csv << std::endl;
            euler_cur''')

    target = root / "build/FAST_LIO_GLOBAL/CMakeFiles/fastlio_mapping_global.dir"
    flags_text = (target / "flags.make").read_text()
    flags = []
    for key in ("DEFINES", "INCLUDES", "FLAGS"):
        flag_line = re.search(rf"^CXX_{key} = (.*)$", flags_text, re.M)[1]
        flags.extend(flag for flag in shlex.split(flag_line) if flag != "-g")
    probe = output / source_path.name
    probe.write_text(source)
    obj = output / "laserMapping.cpp.o"
    link = shlex.split((target / "link.txt").read_text())
    compiler = link[0]
    subprocess.run([compiler, *flags, "-iquote", str(source_path.parent),
                    "-c", str(probe), "-o", str(obj)], check=True)
    index = next(i for i, arg in enumerate(link) if arg.endswith("/laserMapping.cpp.o"))
    link[index] = str(obj)
    link[link.index("-o") + 1] = str(output / "fastlio_geometry_probe")
    subprocess.run(link, cwd=target.parents[1], check=True)


if __name__ == "__main__":
    main()
