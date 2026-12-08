"""T0: 기존 시험 기록에 새 분석기를 적용하고, 분석기와 **다른 경로**로 같은 값을 다시 계산해 대조한다(읽기 전용).
사용: t0_offline_compare.py <새 출력 jsonl> <실행 폴더>...
대조: ① 공식값 = result.json  ② 시작점 tf를 감지 사건·바퀴 기록·관측자 기록에서 따로 역산해 서로 비교
③ 판정과 한도(1600/2200)의 정합  ④ 전체 캡처의 프레임·바이트 = pcap_summary.json(IP 길이)+이더넷 14 B, veth 커널 계수와 비교"""
import json
import re
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import clk_s2_analyze as an                                       # noqa: E402

REPO = an.REPO


def detail(checks, name, key):
    m = re.search(r"'%s': (-?\d+)" % key, checks.get(name, {}).get('detail', ''))
    return None if m is None else int(m.group(1))


def independent(run):
    out = {}
    c = {x['name']: x for x in json.loads((run / 'result.json').read_text())['checks']}
    det_ms = detail(c, 'detected_with_expected_reason', 'detect_ms')
    stop_ms = detail(c, 'final_wheel_zero_after_detection', 'last_nonzero_ms')
    nav_ms = detail(c, 'timeline', 'last_edge_gate_nonzero_ms')
    t_cmd = next(float(t) for t, x in (l.split(' ', 1) for l in an.lines(run / 'events.txt')) if x.strip() == 'clock_second')
    det = next(e['t_wall'] for e in an.jsonl(run / 'net_status.jsonl.events')
               if e.get('t_wall', 0) > t_cmd - 0.2 and e.get('event') in ('clock_gate', 'sensor_block') and not e.get('ok', False))
    tf_det = det - det_ms / 1000
    wheel = []
    for x in an.lines(run / 'edge_out.csv'):
        if x.count(',') == 2:
            t, v, w = map(float, x.split(','))
            if tf_det - 0.002 <= t <= tf_det + 12 and (abs(v) > 1e-4 or abs(w) > 1e-4):
                wheel.append(t)
    nav = [r['t'] for r in an.jsonl(run / 'wd.jsonl') if r.get('kind') == 'nav' and tf_det - 0.5 <= r['t'] <= tf_det + 12]
    out['official'] = (det_ms, stop_ms, c['detected_with_expected_reason']['status'], c['final_wheel_zero_after_detection']['status'])
    out['tf_wheel_minus_det_ms'] = None if not wheel else round((max(wheel) - stop_ms / 1000 - tf_det) * 1000, 2)
    out['tf_nav_minus_det_ms'] = None if not nav or nav_ms is None else round((max(nav) - nav_ms / 1000 - tf_det) * 1000, 2)
    out['cmd_exec_minus_tf_ms'] = round((t_cmd - tf_det) * 1000, 1)
    want_det = det_ms <= 1600
    last = max(wheel) if wheel else tf_det
    want_stop = last <= det + 0.6 + 0.0006 and last - tf_det <= 2.2 + 0.0006
    out['verdict_consistent'] = (want_det == (out['official'][2] == 'PASS')) and (want_stop == (out['official'][3] == 'PASS'))
    return out


def traffic(run):
    try:
        arch = json.loads((run / 'raw_evidence.json').read_text())['archive']
        pcap = REPO / arch / '00_ipc/link.pcap'
        summary = json.loads((run / 'pcap_summary.json').read_text())['by_source']
    except (OSError, ValueError, KeyError):
        return None
    if not pcap.is_file():
        return None
    got, head = {}, {}
    for _, src, n in an.frames(pcap):
        a = got.setdefault(src, [0, 0])
        a[0] += 1
        a[1] += n
    for _, src, _, _, n in an.rtps.packets(str(pcap)):             # 옛 계산(첫 조각의 RTPS만)
        head[src] = head.get(src, 0) + n
    kern = {}
    for x in an.lines(run / 'resources.txt'):
        p = x.split()
        if len(p) == 7 and p[0] == 'dev' and p[2].startswith('veth_e'):
            kern = {an.EDGE: int(p[6]), an.CENTRAL: int(p[4])}      # veth_e: Edge 송신=tx, Central 송신=Edge의 rx
    out = {}
    for src, name in ((an.EDGE, 'edge'), (an.CENTRAL, 'central')):
        n, b = got.get(src, [0, 0])
        s = summary.get(src, {})
        out[name] = {'frames': n, 'frame_bytes': b, 'frames_equal_summary': n == s.get('packets'),
                     'bytes_equal_summary_plus_14': b == s.get('bytes', -1) + 14 * s.get('packets', 0),
                     'vs_kernel_counter_pct': None if not kern.get(src) else round(100.0 * b / kern[src], 2),
                     'old_first_fragment_rtps_share_pct': round(100.0 * head.get(src, 0) / b, 1) if b else None}
    return out


def main():
    out, runs = sys.argv[1], [Path(a).resolve() for a in sys.argv[2:] if Path(a).is_dir()]
    bad = 0
    with open(out, 'x') as f:
        for run in runs:
            r = an.analyze(run)
            ind = independent(run)
            tr = traffic(run)
            same = (r['official_detect_ms'], r['official_stop_ms'], r['official_detect'], r['official_stop']) == ind['official']
            checks = {'official_equal': same, 'verdict_consistent': ind['verdict_consistent'],
                      'tf_wheel_within_1ms': ind['tf_wheel_minus_det_ms'] is not None and abs(ind['tf_wheel_minus_det_ms']) <= 1.0,
                      'cmd_exec_0_to_60ms': 0 <= ind['cmd_exec_minus_tf_ms'] <= 60,
                      'stop_from_ref_within_1ms': r.get('stop_from_ref_ms') is not None and abs(r['stop_from_ref_ms'] - r['official_stop_ms']) <= 1.0}
            if tr:
                checks['traffic_equal'] = all(v['frames_equal_summary'] and v['bytes_equal_summary_plus_14'] for v in tr.values())
            bad += not all(checks.values())
            f.write(json.dumps({'run': run.parts[-3].split('_2026')[0] + '/' + run.name, 'checks': checks, 'independent': ind,
                                'traffic': tr, 'analysis': r}, ensure_ascii=False) + '\n')
            print('%-38s %s ref=%-8s detect %s %s stop %s %s | tf_wheel %s tf_nav %s cmd %s | missing=%d %s' % (
                run.parts[-3].split('_2026')[0] + '/' + run.name, 'OK ' if all(checks.values()) else 'BAD', r.get('ref'),
                r['official_detect_ms'], r['official_detect'], r['official_stop_ms'], r['official_stop'],
                ind['tf_wheel_minus_det_ms'], ind['tf_nav_minus_det_ms'], ind['cmd_exec_minus_tf_ms'], len(r['missing']),
                '' if all(checks.values()) else [k for k, v in checks.items() if not v]))
            if tr:
                print('    traffic ' + ' | '.join('%s frames=%d bytes=%d eq_summary=%s kernel=%s%% old_share=%s%%' % (
                    k, v['frames'], v['frame_bytes'], v['frames_equal_summary'] and v['bytes_equal_summary_plus_14'],
                    v['vs_kernel_counter_pct'], v['old_first_fragment_rtps_share_pct']) for k, v in tr.items()))
                print('    window  edge %s kB/s central %s kB/s, depth p95 %s, startup_bound %s, bound_max %s, C %s D %s E %s' % (
                    r.get('edge_wire_kB_s'), r.get('central_wire_kB_s'), r.get('depth_age_p95'), r.get('clock_startup_bound_max_ms'),
                    r.get('clock_bound_max_ms'), r.get('C'), r.get('D'), r.get('E')))
    print('runs=%d bad=%d' % (len(runs), bad))
    sys.exit(1 if bad else 0)


if __name__ == '__main__':
    main()
