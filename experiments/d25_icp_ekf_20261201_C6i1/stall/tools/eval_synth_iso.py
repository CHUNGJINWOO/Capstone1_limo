#!/usr/bin/env python3
"""[d25] eval_synth의 사례를 하위 프로세스로 나눠 돌린다(판정·사례 정의는 eval_synth 그대로). 죽은 사례·변형은 died.json에 남기고 다시 돌리지 않는다.
사용: python3 -s -B tools/eval_synth_iso.py <새 결과 폴더>"""
import json, os, subprocess, sys, time
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent))
import eval_synth as E
import harness as H


def case_lists():
    moves = [dict(env=e, kind=k, v=v, noise=n, seed=s) for e in E.ENVS for k, v in (('straight', 0.08), ('straight', 0.14), ('arc', 0.10), ('pause', 0.10))
             for n in (0.002, 0.004, 0.008, 0.012) for s in (101, 102, 103)]
    stalls = [dict(env=e, kind=k, wheel=w, noise=n, seed=s) for e in E.ENVS for k in ('start', 'moving') for w in ('spin', 'stalled')
              for n in (0.002, 0.004, 0.008, 0.012) for s in (101, 102, 103, 104, 105)]
    return moves, stalls


def worker(out, chunk):
    ids = json.loads(Path(chunk).read_text())
    E.winit()
    moves, stalls = case_lists()
    items = E.scripts()
    jobs = [('t5', i) for i in range(len(items))] + [('t4_move', i) for i in range(len(moves))] + [('t4_stall', i) for i in range(len(stalls))]
    original = H.run_case
    with open(chunk + '.prog', 'a') as prog, open(chunk + '.res', 'a') as res:
        for j in ids:
            kind, i = jobs[j]

            def logged(variant, *a, **k):
                prog.write('V %d %s\n' % (j, variant)); prog.flush()
                return original(variant, *a, **k)
            H.run_case = logged
            prog.write('B %d\n' % j); prog.flush()
            r = E.t5(items[i]) if kind == 't5' else E.t4_move(moves[i]) if kind == 't4_move' else E.t4_stall(stalls[i])
            res.write(json.dumps(dict(id=j, r=r)) + '\n'); res.flush()
    os._exit(0)


def main():
    out = Path(sys.argv[1]); out.mkdir(); work = out / 'chunks'; work.mkdir()
    E.winit()
    moves, stalls = case_lists(); items = E.scripts()
    jobs = [('t5', i) for i in range(len(items))] + [('t4_move', i) for i in range(len(moves))] + [('t4_stall', i) for i in range(len(stalls))]
    queue = [list(range(k, min(k + 30, len(jobs)))) for k in range(0, len(jobs), 30)]
    running, done, died, n = [], {}, [], 0
    print('작업', len(jobs), flush=True)
    while queue or running:
        while queue and len(running) < 3:
            ids = queue.pop(0); f = work / ('c%04d.json' % n); n += 1; f.write_text(json.dumps(ids))
            p = subprocess.Popen([sys.executable, '-s', '-B', str(Path(__file__).resolve()), '--worker', str(out), str(f)],
                                 stdout=open(str(f) + '.log', 'w'), stderr=subprocess.STDOUT)
            running.append((p, f, ids, time.time()))
        time.sleep(0.5)
        for item in list(running):
            p, f, ids, t0 = item
            rc = p.poll(); timeout = False
            if rc is None:
                if time.time() - t0 < 900:
                    continue
                p.kill(); rc = p.wait(); timeout = True
            running.remove(item)
            got = set()
            rf = Path(str(f) + '.res')
            if rf.exists():
                for line in rf.read_text().split('\n'):
                    if line.endswith('}'):
                        x = json.loads(line); done[x['id']] = x['r']; got.add(x['id'])
            left = [i for i in ids if i not in got]
            if left:
                pf = Path(str(f) + '.prog')
                lines = pf.read_text().split('\n') if pf.exists() else []
                cur = [int(l.split()[1]) for l in lines if l.startswith('B ') and int(l.split()[1]) not in got]
                bad = cur[-1] if cur else left[0]
                var = [l.split()[2] for l in lines if l.startswith('V %d ' % bad)]
                died.append(dict(job=jobs[bad], rc=rc, timeout=timeout, variant=var[-1] if var else None, chunk=f.name))
                print('작업 실패', died[-1], flush=True)
                again = [i for i in left if i != bad]
                if again:
                    queue.insert(0, again)
            if n % 10 == 0 or not queue:
                print('진행: 완료 %d 실패 %d / %d' % (len(done), len(died), len(jobs)), flush=True)
    for tag in ('t5', 't4_move', 't4_stall'):
        rows = [done[j] for j, (k, _) in enumerate(jobs) if k == tag and j in done]
        (out / (tag + '.json')).write_text(json.dumps(rows, ensure_ascii=False))
    (out / 'died.json').write_text(json.dumps(died, ensure_ascii=False, indent=1))
    print('끝: 계획 %d, 완료 %d, 실패 %d, 미산출 %d' % (len(jobs), len(done), len(died), len(jobs) - len(done)), flush=True)


if __name__ == '__main__':
    if len(sys.argv) > 1 and sys.argv[1] == '--worker':
        worker(sys.argv[2], sys.argv[3])
    else:
        main()
