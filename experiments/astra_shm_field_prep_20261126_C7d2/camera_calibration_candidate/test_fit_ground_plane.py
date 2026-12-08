"""합성 데이터로 fit_ground_plane.py 검증: 알려진 높이·피치·롤의 바닥 평면 깊이 영상 → 복원 오차. (센서·로봇 불필요)"""
import json, subprocess, sys, tempfile, os
import numpy as np
def synth(h, pitch, roll, noise_mm=2.0, scale=1.0, W=640, Hh=400, fx=460.0, obstacle=True, seed=1):
    K = np.array([[fx, 0, W / 2], [0, fx, Hh / 2], [0, 0, 1.0]]); u, v = np.meshgrid(np.arange(W), np.arange(Hh))
    d_opt = np.stack([(u - K[0, 2]) / K[0, 0], (v - K[1, 2]) / K[1, 1], np.ones_like(u, float)], -1)          # 광학: x 오른쪽, y 아래, z 앞
    d_flu = np.stack([d_opt[..., 2], -d_opt[..., 0], -d_opt[..., 1]], -1)                                      # 카메라 FLU: x 앞, y 왼쪽, z 위
    cp, sp, cr, sr = np.cos(pitch), np.sin(pitch), np.cos(roll), np.sin(roll)
    Ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]]); Rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]]); R = Ry @ Rx   # +pitch: x 가 아래(-z)로 숙임
    d_b = d_flu @ R.T; with_hit = d_b[..., 2] < -1e-6; t = np.full(u.shape, np.nan); t[with_hit] = -h / d_b[..., 2][with_hit]   # 카메라 원점 높이 h, 바닥 z=0
    z = t * 1.0                                                                                                 # 광학 z = t (d_opt.z = 1)
    z = np.where((z > 0.2) & (z < 4.0), z, np.nan)
    if obstacle: z[100:180, 400:520] = 0.9      # 바닥 위 물체(ROI 일부를 오염) — RANSAC 이 무시해야 함
    rng = np.random.default_rng(seed); z = z * scale + rng.normal(0, noise_mm * 1e-3, z.shape)
    depth_mm = np.where(np.isfinite(z), np.round(z * 1000), 0).astype(np.uint16); return depth_mm, K
fails = 0
def run(name, h, pitch, roll, scale=1.0, depth_scale=1.0, tol_h=0.005, tol_deg=0.5):
    global fails
    depth, K = synth(h, pitch, roll, scale=scale)
    with tempfile.TemporaryDirectory() as td:
        f = os.path.join(td, 'd.npz'); np.savez(f, depth=depth, K=K)
        out = subprocess.run([sys.executable, 'fit_ground_plane.py', '--npz', f, '--depth-scale', str(depth_scale)], capture_output=True, text=True)
    r = json.loads(out.stdout); eh = r['camera_height_m'] - h * (scale * depth_scale); ep = np.degrees(r['pitch_rad_nose_down_positive'] - pitch); er = np.degrees(r['roll_rad'] - roll)
    ok = abs(eh) <= tol_h and abs(ep) <= tol_deg and abs(er) <= tol_deg
    print(f"{name}: 참값 h={h} pitch={np.degrees(pitch):.2f}° roll={np.degrees(roll):.2f}° scale={scale} → 추정 h={r['camera_height_m']} pitch={r['pitch_deg']}° roll={r['roll_deg']}° inlier={r['inlier_ratio']} 오차 h={eh*1000:.1f} mm pitch={ep:.2f}° roll={er:.2f}° {'OK' if ok else 'FAIL'}")
    fails += 0 if ok else 1
run('기준(0.19 m, 6°, 0°)', 0.19, 0.104, 0.0)
run('피치 변화(0.19 m, 3°, 롤 1°)', 0.19, np.radians(3), np.radians(1))
run('피치 반대(0.21 m, -2°)', 0.21, np.radians(-2), 0.0)
run('스케일 편향 0.906(Depth가 짧게 측정)', 0.19, 0.104, 0.0, scale=0.906, tol_h=0.005)   # 추정 h 는 참값*0.906 — 보정 안 하면 0.172
run('스케일 보정 1/0.906 적용', 0.19, 0.104, 0.0, scale=0.906, depth_scale=1 / 0.906)
print('FAIL 수', fails); sys.exit(1 if fails else 0)
