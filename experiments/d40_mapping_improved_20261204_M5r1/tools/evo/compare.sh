#!/usr/bin/env bash
# 바퀴 odom·EKF·SLAM 궤적 비교(evo 1.38.0, local_data/pkg_1204). 사용: compare.sh <bag 폴더> <새 결과 폴더(local_data 아래)>
# 결과: *.tum(원본 수치) · traj.txt(길이·시간) · plot_*.png · diff_*.zip/png(SLAM 과의 '차이') · summary.md
# **참값이 없다. 차이는 정확도(오차)가 아니다.**
set -eo pipefail
H="$(cd "$(dirname "$0")" && pwd)"; ROOT="$(cd "$H/../../../.." && pwd)"; P="$ROOT/local_data/pkg_1204"
BAG="$(realpath "$1")"; OUT="$2"; [ ! -e "$OUT" ] || { echo "이미 있음: $OUT" >&2; exit 2; }
( set +u; source /opt/ros/humble/setup.bash; PYTHONNOUSERSITE=1 python3 -s -B "$H/traj_export.py" "$BAG" "$OUT" )
OUT="$(realpath "$OUT")"; mkdir -p "$OUT/evo"
export HOME="$P/evo_home" PYTHONNOUSERSITE=1 MPLBACKEND=Agg
B="$P/evo_venv/bin"
"$B/evo_config" set plot_backend Agg plot_seaborn_style whitegrid >/dev/null
cd "$OUT"
"$B/evo_traj" tum wheel.tum ekf.tum slam.tum --full_check > evo/traj.txt 2>&1 || true
"$B/evo_traj" tum wheel.tum ekf.tum --ref slam.tum --t_max_diff 0.05 --align_origin --plot_mode xy --save_plot evo/plot.png > evo/plot.log 2>&1
for n in wheel ekf; do
  "$B/evo_ape" tum slam.tum $n.tum --align_origin --t_max_diff 0.05 --plot_mode xy --save_plot evo/diff_${n}.png --save_results evo/diff_${n}.zip > evo/diff_${n}.txt 2>&1
done
"$B/evo_ape" tum ekf.tum wheel.tum --align_origin --t_max_diff 0.05 -r angle_deg --plot_mode xy --save_plot evo/yaw_wheel_vs_ekf.png --save_results evo/yaw_wheel_vs_ekf.zip > evo/yaw_wheel_vs_ekf.txt 2>&1
python3 -I - "$OUT" <<'PY'
import json, math, re, sys
from pathlib import Path
o = Path(sys.argv[1])
rows = []
for n in ('wheel', 'ekf', 'slam'):
    p = [[float(v) for v in l.split()] for l in open(o / (n + '.tum'))]
    length = sum(math.hypot(b[1] - a[1], b[2] - a[2]) for a, b in zip(p, p[1:]))
    rows.append('| %s | %d | %.0f | %.2f | %.3f |' % (n, len(p), p[-1][0] - p[0][0], length, math.hypot(p[-1][1] - p[0][1], p[-1][2] - p[0][2])))
def stat(f):
    t = (o / 'evo' / f).read_text()
    return ' / '.join('%s %s' % (k, re.search(r'^\s*%s\s+([0-9.]+)' % k, t, re.M).group(1)) for k in ('mean', 'rmse', 'max'))
(o / 'summary.md').write_text('# 궤적 비교(참값 없음 → 차이이며 정확도가 아니다)\n\n원본: %s\n\n| 궤적 | 표본 | 시간 s | 길이 m | 시작-끝 거리 m |\n|---|---|---|---|---|\n%s\n\n'
    '시작 자세만 맞춘 뒤의 차이\n\n* SLAM 대비 바퀴 odom 위치 차이 m: %s\n* SLAM 대비 EKF 위치 차이 m: %s\n* EKF 대비 바퀴 odom 방향 차이 deg: %s\n'
    % (json.loads((o / 'counts.json').read_text())['bag'], '\n'.join(rows), stat('diff_wheel.txt'), stat('diff_ekf.txt'), stat('yaw_wheel_vs_ekf.txt')))
PY
cat summary.md
