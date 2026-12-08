"""늦은 참여 전체의 비교(읽기 전용). (1) 캡처가 있는 f4 실행: GUID prefix 대소와 Central의 첫 응답, central_net 로그의 참가자 생성 시각과
SPDP 위상의 관계. (2) 캡처가 없는 과거 실행: 로그의 생성 시각으로 '다음 주기 공지' 시각을 예측해 관측 감지 시각과 비교한다."""
import json
import math
import re
import sys
from collections import OrderedDict
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import rtps_join as r                                            # noqa: E402
from rtps_spdp import raw                                        # noqa: E402

EXP = Path('/home/USER_NAME/school/2026-2/Capstone1_limo/experiments')
RAW = EXP.parent / 'local_data/raw_results/d5_vnet_raw/d5_p0fix_v1_20261129_M3t7'
PERIOD = 3.0


def cmd_time(run, command):
    return next(float(t) for t, c in (l.split(' ', 1) for l in (run / 'events.txt').read_text().splitlines()) if c.strip() == command)


def net_log_times(run):
    """net.log의 rcl 'Found security directory'(참가자 생성 직전)와 startup 'participant' 줄."""
    t = None
    for line in (run / 'net.log').read_text(errors='replace').splitlines():
        m = re.search(r'\[(\d{10}\.\d+)\] \[rcl\]: Found security directory', line)
        if m:
            t = float(m.group(1))
            break
    return t


def captured():
    rows_out = []
    for run in sorted(x for x in (EXP / 'd5_p0fix_v1_20261129_M3t7/runs').glob('f4-*') if x.is_dir()):
        ev = [l.split(' ', 1) for l in (run / 'events.txt').read_text().splitlines()] if (run / 'events.txt').exists() else []
        cmds = [c.strip() for _, c in ev if c.strip() in ('clock_start', 'clock_second', 'wd_start', 'gate_restart', 'safety_start',
                                                          'gate_restart_nowatch')]
        t_net = net_log_times(run)
        pcap = RAW / run.name / '00_ipc/link.pcap'
        born, spdp_c, replies = OrderedDict(), [], {}
        need = None
        for t, src, dst, sp, dp, p, subs in raw(str(pcap)):
            born.setdefault(p, (t, src))
            if src == '10.77.0.2':
                if any(r.label(k, d) == 'DATA:SPDP' for k, d in subs) and (not spdp_c or t - spdp_c[-1] > 0.5):
                    spdp_c.append(t)
                for k, d in subs:
                    if k == 0x0e:
                        replies.setdefault(bytes(d[:12]), t)
        central = [p for p, (t, s) in born.items() if s == '10.77.0.2'][0]
        # 위상: (SPDP 시각 - 참가자 생성 로그 시각) mod 3
        ph = sorted(((t - t_net) % PERIOD) for t in spdp_c) if t_net else []
        phase = ph[len(ph) // 2] if ph else None
        for command in cmds:
            t0 = cmd_time(run, command)
            new = [(p, t) for p, (t, s) in born.items() if s == '10.77.0.1' and t0 - 0.05 <= t <= t0 + 2.0]
            for p, tb in new[:1]:
                nxt = next((t for t in spdp_c if t > tb), None)
                rep = replies.get(p)
                rows_out.append((run.name, command, p.hex()[:8], central.hex()[:8], 'new<central' if p < central else 'new>central',
                                 tb - t0, None if rep is None else rep - tb, None if nxt is None else nxt - tb, phase))
    print('captured late joins: run command new_prefix central_prefix order join_s central_first_reply_after_join_s next_periodic_after_join_s phase_s')
    for x in rows_out:
        print(' %-22s %-20s %s %s %-11s %.3f %s %s %s' % (x[:5] + (x[5],) + tuple('%.3f' % v if v is not None else '-' for v in x[6:])))


def history():
    print('history (clock_second): run filter qos net_log predicted_wait_to_next_periodic observed_detect_s observed_minus_predicted')
    for run in sorted(p.parent for p in EXP.glob('*/runs/*/events.txt') if ' clock_second' in p.read_text()):
        t0 = cmd_time(run, 'clock_second')
        t_net = net_log_times(run)
        env = (run / 'env.txt').read_text() if (run / 'env.txt').exists() else ''
        f = re.search(r'filter=(\S+)', env)
        q = re.search(r'clock_qos=(\S+)', env)
        det = None
        try:
            for l in (run / 'net_status.jsonl.events').read_text().splitlines():
                e = json.loads(l)
                if e.get('t_wall', 0) > t0 and e.get('event') == 'clock_gate' and not e.get('ok'):
                    det = (e['t_wall'] - t0, e.get('reason'))
                    break
        except OSError:
            pass
        ready = None
        log = run / 'clock_second.log'
        if log.exists():
            m = re.search(r'\[(\d{10}\.\d+)\] \[rcl\]: Found security directory', log.read_text(errors='replace'))
            ready = m and float(m.group(1)) - t0
        pred = None
        if t_net is not None and ready is not None:
            join = t0 + ready + 0.01
            pred_t = t_net + math.ceil((join - t_net - PHASE) / PERIOD) * PERIOD + PHASE
            pred = pred_t - t0
        name = '%s/%s' % (run.parts[-3].split('_2026')[0], run.name)
        print(' %-44s %-6s %-11s reporter_init=%s predicted_next=%s detect=%s %s diff=%s' % (
            name, f and f.group(1), q and q.group(1), ready and '%.3f' % ready, pred and '%.3f' % pred,
            det and '%.3f' % det[0], det and det[1], det and pred and '%.3f' % (det[0] - pred)))


if __name__ == '__main__':
    if sys.argv[1] == 'captured':
        captured()
    else:
        PHASE = float(sys.argv[2])
        history()
