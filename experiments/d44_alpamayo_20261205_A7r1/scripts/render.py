"""[d44] 발표용 결과 화면: 실제 LIMO RGB + 영어 명령 + 모델 원본 waypoint + 로봇 기준 평면 경로 + 계측.

평면도 좌표: 로봇(원점)에서 위쪽이 전방(+x), 왼쪽이 로봇의 왼쪽(+y). 가로·세로 축척은 같다.
카메라 영상 위에는 경로를 투영하지 않는다: 이 1280×720 UVC 모드의 내부 파라미터(K, D)가 확인되지 않았다.
점 번호는 모델의 '이동 단계' 순서이며 시간이 아니다. 오프라인 처리 결과이며 충돌 검사·주행 검증이 아니다.

사용: python3 -s render.py panels <results.jsonl> <bag_extract.json> <출력 폴더>
"""
import json
import math
import sys
import textwrap
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager
from PIL import Image

import analyze as A

font_manager.fontManager.addfont('/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc')
plt.rcParams['font.family'] = font_manager.FontProperties(fname='/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc').get_name()
plt.rcParams['axes.unicode_minus'] = False

COLORS = ['#2a78d6', '#eb6834', '#1baf7a', '#8a4fd0', '#c2185b']   # seed 0..4
NOTE = ('오프라인 처리 결과(실시간·실차 제어 아님) · 카메라 보정 미확보로 영상 위 투영 없음 · '
        '점 번호 = 이동 단계 순서(시간 아님) · LiDAR는 유리를 놓칠 수 있음, 충돌·주행 가능 판정 아님')


def topdown(ax, rows, scan):
    """rows: [(seed, waypoints)]. 가로축은 왼쪽(+y)이 화면 왼쪽에 오도록 뒤집는다."""
    reach = max([0.8] + [math.hypot(p[0], p[1]) for _, w in rows for p in w])
    half = max(1.2, reach * 1.25)
    if scan:
        ax.scatter([p[1] for p in scan], [p[0] for p in scan], s=5, c='#9a9a96', label='LiDAR(/scan, 같은 시각)')
    ax.add_patch(plt.Circle((0, 0), A.RADIUS, fill=False, ls=':', color='#555', lw=1))
    ax.plot([0], [0], marker='^', ms=11, color='black', ls='')
    for seed, w in rows:
        xs = [0] + [p[1] for p in w]; ys = [0] + [p[0] for p in w]
        first = seed == rows[0][0]
        ax.plot(xs, ys, '-o', color=COLORS[seed % 5], lw=2.2 if first else 1.0, ms=5 if first else 3,
                alpha=1 if first else 0.65, label=f'seed {seed}')
        if first:
            for i, p in enumerate(w, 1):
                ax.annotate(str(i), (p[1], p[0]), textcoords='offset points', xytext=(5, 2), fontsize=8, color=COLORS[seed % 5])
                ax.annotate('', xy=(p[1] + 0.09 * math.sin(p[2]), p[0] + 0.09 * math.cos(p[2])), xytext=(p[1], p[0]),
                            arrowprops=dict(arrowstyle='->', color=COLORS[seed % 5], lw=1))
    ax.set_xlim(half, -half); ax.set_ylim(-0.4 * half, 1.6 * half)
    ax.set_aspect('equal'); ax.grid(color='#e1e0d9', lw=0.7); ax.set_axisbelow(True)
    ax.set_xlabel('← 로봇 왼쪽 +y [m]'); ax.set_ylabel('전방 +x [m]')
    ax.legend(loc='upper left', fontsize=8, framealpha=0.9)
    ax.set_title('로봇 기준 평면 경로 (점선 원: 0.22 m)', fontsize=11)


LABEL = {'STOP': '위치 이동 없음(제자리 정지·회전)', 'NEAR_LIDAR': 'LiDAR 점 0.22 m 이내', 'BACKWARD': '후진', 'JUMP': '큰 점프'}


def panel(job, results, bag, load_info, out):
    rss_all = next(r for r in results if r['kind'] == 'end')['max_rss_gib']
    rs = [r for r in results if r.get('job') == job['job'] and r.get('ok')]
    r0 = rs[0]
    scan, _ = bag.scan_points(job['meta']['t_obs']['wall_epoch'])
    fig = plt.figure(figsize=(16, 9), dpi=120)
    cam = fig.add_axes([0.02, 0.47, 0.56, 0.45]); cam.imshow(Image.open(r0['frame_files'][-1])); cam.axis('off')
    cam.set_title(f"실제 LIMO RGB (12-04 녹화, 영상 {job['meta']['t_obs']['video_t']:.1f} s) · {job['meta']['desc']}", fontsize=11)
    n = len(r0['frame_files'])
    if n > 1:
        for i, f in enumerate(r0['frame_files'][:-1]):
            a = fig.add_axes([0.02 + i * 0.08, 0.385, 0.077, 0.075]); a.imshow(Image.open(f).resize((320, 180))); a.axis('off')
            a.set_title(f"단계 {r0['frame_indices'][i]}", fontsize=7, pad=1)
    topdown(fig.add_axes([0.63, 0.1, 0.35, 0.82]), [(r['seed'], r['waypoints']) for r in rs], scan)
    fig.text(0.02, 0.955, '명령: "' + r0['goal'] + '"', fontsize=14, weight='bold')
    table = ['모델 원본 출력 seed 0  [전방 m, 왼쪽 m, yaw rad]']
    table += [f'{i}:  {p[0]:+.3f}  {p[1]:+.3f}  {p[2]:+.3f}' for i, p in enumerate(r0['waypoints'], 1)]
    fig.text(0.02, 0.36, '\n'.join(table), fontsize=10, va='top', linespacing=1.5)
    res = r0['resources']
    flags = {}
    for p in job['per_seed']:
        for f in p['flags']:
            flags[f] = flags.get(f, 0) + 1
    info = [f"추론 성공 {job['ok']}/{job['calls']}  (출력 [8,3] float32, finite)",
            f"입력 프레임 {n}장 · 토큰 {job['tokens']}",
            f"추론 시간 평균 {job['total_s_mean']:.2f} s",
            f"GPU 텐서 피크 {job['peak_alloc_gib']:.2f} GiB",
            f"추론 중 프로세스 RAM {res.get('max_rss_gib', 0):.2f} GiB (로딩 포함 최대 {rss_all:.2f})",
            f"seed {len(rs)}개 끝점 산포(RMS) {job['end_spread_rms_m']:.3f} m",
            f"seed 0 길이 {job['per_seed'][0]['length_m']:.2f} m · 끝 yaw {job['per_seed'][0]['end_yaw_deg']:+.0f}°",
            '이상 표시: ' + (', '.join(f'{LABEL.get(k, k)} {v}/{len(rs)}' for k, v in flags.items()) or '해당 없음'),
            f"LiDAR 최소 거리(seed 0) {job['per_seed'][0].get('min_lidar_dist_m', '-')} m",
            f"{load_info}"]
    fig.text(0.34, 0.36, '\n'.join(info), fontsize=10.5, va='top', linespacing=1.55)
    fig.text(0.02, 0.012, textwrap.fill(NOTE, 170), fontsize=9, color='#a33')
    fig.savefig(out)
    plt.close(fig)


def main_panels(results_path, bag_path, outdir):
    results = A.load(results_path)
    bag = A.Bag(bag_path)
    env = results[0]; load = next(r for r in results if r['kind'] == 'load')
    load_info = f"{env.get('gpu', 'CPU')} · {env['dtype']} + SDPA · 모델 로딩 {load['load_s']:.1f} s"
    out = Path(outdir); out.mkdir(parents=True, exist_ok=True)
    for job in A.summarize(results, bag):
        if job['ok']:
            panel(job, results, bag, load_info, out / f"{job['job']}.png")
            print(job['job'])


if __name__ == '__main__':
    if sys.argv[1] == 'panels':
        main_panels(*sys.argv[2:5])
