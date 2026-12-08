"""프레임당 계산 시간(1스레드). 합성 room_arc seed 0의 170장. 다른 계산과 동시에 돈 값이면 부하를 함께 적는다."""
import os, numpy as np, synth, data, icp_lib as L
sc, tr, imu = synth.generate('room_arc', 0)
for v in ('base', 'gyro', 'p2l', 'huber', 'combo'):
    ms = []
    for rep in range(2):
        o = L.Odom(**L.VARIANTS[v])
        for k, s in enumerate(sc):
            r = o.step(s.t, s, data.gyro_between(imu, sc[k - 1].t, s.t) if (k and o.gyro) else None)
            if k: ms.append(r['ms'])
    print('%-6s 중앙 %.2f ms p95 %.2f ms 최대 %.2f ms (n=%d)' % (v, np.median(ms), np.percentile(ms, 95), max(ms), len(ms)))
print('loadavg', os.getloadavg(), 'OPENBLAS', os.environ.get('OPENBLAS_NUM_THREADS'))
