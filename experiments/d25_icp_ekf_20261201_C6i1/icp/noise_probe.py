"""정지 실기록에서 빔별 거리 잡음·결측률(합성 잡음값의 근거). 사용: python3 -s -B noise_probe.py"""
import numpy as np, data
base = '../../../'
for p in ('local_data/raw_results/limo_runs/20261130_field_192905/data/bag/bag_0.db3', 'local_data/robot_originals_20261122/limo-real-auto-mapping__20261113_run_009/bag/bag_0.db3'):
    sc, imu, odom, _ = data.load(base + p)
    sc = sc[:300]; n = min(len(s.ranges) for s in sc)
    R = np.array([s.ranges[:n] for s in sc], float); v = np.isfinite(R) & (R >= 0.15) & (R <= 9.5)
    good = v.mean(0) > 0.95
    R2 = np.where(v, R, np.nan)[:, good]; sd = np.nanstd(R2, axis=0); mad = 1.4826 * np.nanmedian(np.abs(R2 - np.nanmedian(R2, axis=0)), axis=0); med = np.nanmedian(R2, axis=0)
    print(p[-55:], '빔', n, '유효율 %.3f' % v.mean(), '| 빔별 std 중앙 %.4f p90 %.4f m, MAD-σ 중앙 %.4f, 거리 중앙 %.2f | σ(1m 미만) %.4f σ(1~3m) %.4f σ(3m+) %.4f' % (np.median(sd), np.percentile(sd, 90), np.median(mad), np.median(med), *[np.median(sd[(med >= a) & (med < b)]) if ((med >= a) & (med < b)).any() else np.nan for a, b in ((0, 1), (1, 3), (3, 99))]))
    if len(imu): print('   gyro_z 정지 평균 %.5f std %.5f rad/s' % (imu[:, 1].mean(), imu[:, 1].std()))
