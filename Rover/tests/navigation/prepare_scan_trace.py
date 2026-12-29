#!/usr/bin/env python3
"""Second read-only build. Record the rows used in each map update."""
import argparse
import shutil
from pathlib import Path

import analyze_rest_evidence as ev
from prepare_filter_trace import MODES

WRAPPER = """
void record_rows(state_input &s, esekfom::dyn_share_modified<double> &data) {
    h_model_input(s, data);
    if (!data.valid) throw std::runtime_error("invalid scan");
    static std::ofstream rows("matches.txt");
    static std::ofstream support("neighbors.txt");
    rows << std::setprecision(17);
    support << std::setprecision(17);
    int m = 0;
    for (int j = 0; j < time_seq[k]; ++j) {
        const int index = idx+j+1;
        if (!point_selected_surf[index]) continue;
        const auto &point = feats_down_body->points[index];
        rows << std::llround(time_current*1000.)*1000000LL << ' ' << data.M_Noise
             << ' ' << point.x << ' ' << point.y << ' ' << point.z << ' ' << data.z(m);
        for (int c = 0; c < 12; ++c) rows << ' ' << data.h_x(m,c);
        rows << '\\n';
        const auto &neighbors = Nearest_Points[index];
        if (neighbors.size() < NUM_MATCH_POINTS) throw std::runtime_error("short neighborhood");
        support << std::llround(time_current*1000.)*1000000LL << ' ' << m;
        for (int p = 0; p < NUM_MATCH_POINTS; ++p)
            support << ' ' << neighbors[p].x << ' ' << neighbors[p].y << ' ' << neighbors[p].z;
        support << '\\n';
        ++m;
    }
    if (m != data.z.rows() || !rows || !support) throw std::runtime_error("incomplete matches");
}
"""


def stage(root, out):
    if root.resolve() == out.resolve():
        raise ValueError('choose a fresh study directory')
    out.mkdir()
    shutil.copytree(root/'source', out/'source')
    cpp = out/'source/src/laserMapping.cpp'
    text = cpp.read_text()
    marker = 'int main(int argc, char **argv) {'
    arg = 'df_dx_input, h_model_input);'
    if text.count(marker) != 1 or text.count(arg) != 1:
        raise ValueError('unexpected source')
    cpp.write_text(text.replace(marker, WRAPPER+marker).replace(arg, 'df_dx_input, record_rows);'))
    for lane in ('M', 'Y'):
        inputs = ev.read(root/lane/'manifest.json')['inputs']
        for mode in MODES:
            target = out/lane/mode
            target.mkdir(parents=True)
            for name, digest in inputs['controls'][mode].items():
                file = root/lane/mode/name
                if ev.sha(file) != digest:
                    raise ValueError('changed input')
                shutil.copyfile(file, target/name)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root', type=Path)
    parser.add_argument('out', type=Path)
    args = parser.parse_args()
    stage(args.root, args.out)
