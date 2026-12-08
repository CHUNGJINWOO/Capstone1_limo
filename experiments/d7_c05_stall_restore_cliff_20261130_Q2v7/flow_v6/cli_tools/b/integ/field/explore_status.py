#!/usr/bin/env python3
"""[Claude-05 2026-11-30] 자동 탐색(P1) 상태 보기 — Central 실행 폴더의 기록만 읽는다(ROS·서버·네트워크 없음).

[왜] P1은 후보가 소진되거나 결과를 확인할 수 없으면 **스스로 멈추지만**, 목표 게이트의 맵핑 상태는 RUNNING으로 남는다
  (게이트는 탐색기 상태를 구독하지 않는다). 운영자가 '탐색 중'으로 오해하지 않게 두 기록을 함께 본다.
[입력] gate_log.jsonl(맵핑 상태·승인·frontier 요청 결과) + launcher.log(탐색 노드 메시지; run_isolated가 그래프 출력을 여기에 쓴다).
  다른 실행 방식(시험 구동기)은 --log로 탐색 노드 출력이 있는 파일을 준다. 탐색 노드 기록이 없으면 '기록 없음'으로 표시하고
  frontier 활동 시각만으로 판정한다(정지 이유는 알 수 없다).
[출력] 사람용 몇 줄과 마지막 줄 `EXPLORE_STATUS <판정> ...`. 판정:
  EXPLORING            맵핑 RUNNING이고 최근 frontier 활동이 있음
  EXPLORER_STOPPED:<이유>  맵핑 RUNNING인데 탐색기가 멈춤(FRONTIER_CANDIDATES_EXHAUSTED 등). **탐색 완료의 증거가 아니다**
  NO_RECENT_FRONTIER   맵핑 RUNNING인데 --stale 초 넘게 frontier 활동이 없음
  NOT_RUNNING:<상태>    맵핑이 RUNNING이 아님
  NO_DATA              기록이 없음
[종료값] 0 정상(EXPLORING·NOT_RUNNING), 1 확인 필요, 2 입력 없음.
[단위] 시간 [s]. 나이는 같은 노트북의 단조 시계(gate_log의 t_mono)로 잰다 — 다른 PC에 복사한 기록에는 --now-mono를 준다.
이 도구는 아무것도 바꾸지 않고 정지·재개를 보내지 않는다.

사용: explore_status.py (--run <Central 실행 폴더> | --v6 <V6 실행 사본>) [--log 파일] [--stale 60] [--watch 초]
"""
from __future__ import annotations

import argparse
import json
import re
import sys
import time
from collections import Counter
from pathlib import Path

CAUSES = ('FRONTIER_CANDIDATES_EXHAUSTED', 'FRONTIER_TERMINAL_UNCONFIRMED', 'No frontiers found', 'All frontiers traversed')


def newest_run(v6: Path):
    runs = [p for p in (v6 / 'candidate/central/runs').glob('*') if (p / 'gate_log.jsonl').is_file()]
    return max(runs, key=lambda p: (p / 'gate_log.jsonl').stat().st_mtime) if runs else None


def read_gate(path: Path):
    mapping, armed, last_t = None, None, None
    results = {}                 # frontier request_id → (t, outcome, code) 최신 값
    try:
        lines = path.read_text(errors='replace').splitlines()
    except OSError:
        return None
    for line in lines:
        try:
            d = json.loads(line)
        except ValueError:
            continue
        t = d.get('t_mono')
        kind = d.get('type')
        if kind == 'mapping':
            mapping = d.get('state')
        elif kind in ('armed', 'disarmed'):
            armed = kind == 'armed'
        rid = d.get('request_id')
        if isinstance(rid, str) and rid.startswith('frontier-') and 'outcome' in d:
            results[rid] = (t, d.get('outcome'), d.get('code') or '')
            if isinstance(t, (int, float)):
                last_t = t if last_t is None else max(last_t, t)
        if kind == 'mapping' and d.get('state') == 'RUNNING' and isinstance(t, (int, float)):
            last_t = t if last_t is None else max(last_t, t)      # 방금 시작·재개했으면 그 시각부터 센다
    return {'mapping': mapping, 'armed': armed, 'results': results, 'last_activity': last_t}


def read_explorer(path: Path):
    """탐색 노드의 마지막 상태. 재개 메시지가 나오면 이전 정지 이유는 지운다."""
    state, cause = None, None
    try:
        with open(path, errors='replace') as f:
            for line in f:
                if '[explore_node]' not in line:
                    continue
                if re.search(r'Exploration (resuming|started)', line):
                    state, cause = 'ACTIVE', None
                    continue
                hit = next((c for c in CAUSES if c in line), None)
                if hit:
                    cause = hit
                if 'Exploration stopped' in line or 'exploration paused' in line:
                    state = 'STOPPED'
    except OSError:
        return {'state': None, 'cause': None}
    return {'state': state, 'cause': cause}


def judge(gate, explorer, now_mono: float, stale_s: float):
    if gate is None or gate['mapping'] is None:
        return 'NO_DATA', None
    if gate['mapping'] != 'RUNNING':
        return 'NOT_RUNNING:%s' % gate['mapping'], None
    age = None if gate['last_activity'] is None else now_mono - gate['last_activity']
    if explorer['state'] == 'STOPPED':
        return 'EXPLORER_STOPPED:%s' % (explorer['cause'] or 'NO_REASON_LOGGED'), age
    if age is None or age > stale_s:
        return 'NO_RECENT_FRONTIER', age
    return 'EXPLORING', age


def report(run: Path, now_mono: float, stale_s: float, log: Path = None):
    gate, explorer = read_gate(run / 'gate_log.jsonl'), read_explorer(log or run / 'launcher.log')
    verdict, age = judge(gate, explorer, now_mono, stale_s)
    lines = ['실행 폴더: %s' % run]
    if gate:
        outcomes = Counter('%s%s' % (o, ':' + c if c else '') for _, o, c in gate['results'].values())
        recent = sorted(gate['results'].values(), key=lambda r: r[0] or 0)[-3:]
        lines += ['맵핑 %s · 승인 %s · 탐색기 %s%s' % (gate['mapping'], {True: 'armed', False: 'disarmed', None: '기록 없음'}[gate['armed']],
                  explorer['state'] or '기록 없음', ' (%s)' % explorer['cause'] if explorer['cause'] else ''),
                  'frontier 목표 %d건: %s' % (len(gate['results']), dict(outcomes) or '없음'),
                  '최근 3건: %s' % ([r[1] + (':' + r[2] if r[2] else '') for r in recent] or '없음')]
    if verdict.startswith('EXPLORER_STOPPED'):
        lines.append('탐색기가 멈췄다. 완료로 판단하지 않는다: 일시정지 → 지도 저장 → 구역·거부 이유 확인.')
    success = 0 if not gate else sum(1 for _, o, _ in gate['results'].values() if o == 'SUCCEEDED')
    lines.append('EXPLORE_STATUS %s success=%d idle_s=%s' % (verdict, success, 'unknown' if age is None else '%.0f' % age))
    code = 2 if verdict == 'NO_DATA' else 0 if verdict == 'EXPLORING' or verdict.startswith('NOT_RUNNING') else 1
    return code, '\n'.join(lines)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    g = ap.add_mutually_exclusive_group(required=True)
    g.add_argument('--run')
    g.add_argument('--v6')
    ap.add_argument('--log')
    ap.add_argument('--stale', type=float, default=60.0)
    ap.add_argument('--now-mono', type=float)
    ap.add_argument('--watch', type=float, default=0.0)
    a = ap.parse_args(argv)
    while True:
        run = Path(a.run) if a.run else newest_run(Path(a.v6))
        if run is None or not run.is_dir():
            print('EXPLORE_STATUS NO_DATA (실행 폴더 없음)')
            return 2
        code, text = report(run, a.now_mono if a.now_mono is not None else time.monotonic(), a.stale,
                            Path(a.log) if a.log else None)
        print(text, flush=True)
        if not a.watch:
            return code
        try:
            time.sleep(a.watch)
        except KeyboardInterrupt:
            return code


if __name__ == '__main__':
    sys.exit(main())
