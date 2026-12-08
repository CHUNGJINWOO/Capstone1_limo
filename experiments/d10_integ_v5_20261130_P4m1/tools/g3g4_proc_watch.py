"""[관측 전용] 실행 한 번에 속한 프로세스(환경 D5_RUN)의 pid·명령·생존 시각과, 로그에 예외·충돌 줄이 **처음 보인 시각**을 기록한다.

사용: proc_watch.py <run id> <실행 폴더> <결과 json> <중지 파일>   — 중지 파일이 생기거나 600 s가 지나면 끝낸다. 신호를 보내지 않는다.
- 'NSpid'를 함께 남긴다: launch 기록의 pid는 이름공간 안 번호라 이것으로 대응시킨다.
- 로그 줄 관측 시각은 0.05 s 주기 읽기라 실제 발생보다 **늦을 수는 있어도 빠를 수 없다.** 그래서 '정리 단계였다'는 판정에는 프로세스가
  정리 시작까지 살아 있었다는 관측을 함께 요구한다(판정기).
- 명령줄의 키 저장소 경로는 가린다. 좀비를 보면 종료 상태값을 남긴다(못 보면 없음 — 지어내지 않는다).
"""
import json
import os
import re
import sys
import time

PATTERN = re.compile(r'Traceback \(most recent|process has died|^[A-Za-z_][\w.]*(Error|Exception|Interrupt)\b|dumped core|Segmentation fault'
                     r'|terminate called|tcache|Fatal Python|double free|corrupted|free\(\): invalid|SIGSEGV|SIGABRT')


def cmdline(pid):
    with open('/proc/%s/cmdline' % pid, 'rb') as f:
        argv = [a.decode(errors='replace') for a in f.read().split(b'\0') if a]
    return re.sub(r'/tmp/d5(sec|clk)-[A-Za-z0-9]+\S*', r'/tmp/d5\1-***', ' '.join(argv))[:420]


def stat_fields(pid):
    with open('/proc/%s/stat' % pid) as f:
        text = f.read()
    return text[text.rindex(')') + 2:].split()


def ns_pids(pid):
    with open('/proc/%s/status' % pid) as f:
        for line in f:
            if line.startswith('NSpid:'):
                return [int(x) for x in line.split()[1:]]
    return []


def scan_logs(run_dir, run_id, offsets, lines):
    paths = [os.path.join(run_dir, n) for n in (os.listdir(run_dir) if os.path.isdir(run_dir) else []) if n.endswith('.log')]
    paths.append(os.path.join(os.path.dirname(run_dir), run_id + '.console.log'))
    for path in paths:
        try:
            with open(path, 'rb') as f:
                f.seek(offsets.get(path, 0))
                chunk = f.read()
        except OSError:
            continue
        cut = chunk.rfind(b'\n') + 1                              # 끝나지 않은 줄은 다음에 읽는다
        if not cut:
            continue
        offsets[path] = offsets.get(path, 0) + cut
        now = time.time()
        for text in chunk[:cut].decode(errors='replace').splitlines():
            if PATTERN.search(text) and len(lines) < 4000:
                lines.append({'file': os.path.basename(path), 't_seen': now, 'text': text[:400]})


def main(run_id, run_dir, out, stop):
    # [V3d 2026-11-30] 표식 없는 프로세스는 (pid, 시작 시각) 짝으로 기억한다. pid만 기억하면 그 pid가 나중에 이 실행의 프로세스로
    # 재사용될 때 영영 보지 못한다(k10a-normal: Safety Gate를 관측하지 못함 → 판정기가 근거 부족으로 정상 중단).
    mine, other, lines, offsets, end = {}, {}, [], {}, time.time() + 600
    marker = ('D5_RUN=%s' % run_id).encode()
    last_proc = 0.0
    while time.time() < end:
        stopping = os.path.exists(stop)
        scan_logs(run_dir, run_id, offsets, lines)
        now = time.time()
        if now - last_proc >= 0.1:
            last_proc = now
            live = {p for p in os.listdir('/proc') if p.isdigit()}
            for gone in set(other) - live:
                del other[gone]
            for pid in live:
                try:
                    start = stat_fields(pid)[19]           # 시작 시각(clock ticks): pid가 재사용되면 바뀐다
                except (OSError, IndexError):
                    continue
                if other.get(pid) == start:
                    continue
                try:
                    if pid in mine and mine[pid].get('start_ticks') not in (None, start):
                        mine['%s@%s' % (pid, mine[pid]['start_ticks'])] = mine.pop(pid)   # 이전 프로세스 기록 보존
                    if pid not in mine:
                        with open('/proc/%s/environ' % pid, 'rb') as f:
                            if marker not in f.read().split(b'\0'):
                                other[pid] = start
                                continue
                        mine[pid] = {'pid': int(pid), 'ppid': int(stat_fields(pid)[1]), 'nspid': ns_pids(pid), 'cmd': cmdline(pid),
                                     'first_wall': now, 'start_ticks': start}
                    fields = stat_fields(pid)
                    item = mine[pid]
                    if fields[0] == 'Z':
                        item['zombie_exit_code_raw'] = int(fields[-1])
                    else:
                        item['last_wall'] = now
                        text = cmdline(pid)
                        if text:
                            item['cmd'] = text                    # exec 뒤의 실제 명령
                except (OSError, ValueError, IndexError):
                    continue
        if stopping:
            break
        time.sleep(0.05)
    with open(out, 'x') as f:
        json.dump({'run': run_id, 'ended_wall': time.time(), 'stopped_by_file': os.path.exists(stop), 'processes': list(mine.values()),
                   'log_lines': lines}, f)
    return 0


if __name__ == '__main__':
    sys.exit(main(*sys.argv[1:5]))
