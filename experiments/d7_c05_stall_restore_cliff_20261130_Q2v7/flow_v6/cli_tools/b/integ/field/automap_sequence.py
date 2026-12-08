#!/usr/bin/env python3
"""[Claude-05 2026-11-30] SSH·CLI 분산 자동 맵핑의 **순서 안내** 스크립트. 한 단계씩 보여 주고 사람이 확인해야 넘어간다.

[이 스크립트가 직접 실행하는 것 — 읽기 전용·정지 방향·파일만]
  fleet_cli.py status --json (읽기) / fleet_cli.py halt (pause→disarm, 확인 입력 뒤) / explore_status.py / central_map.sh 의
  save·restore·emergency·classify·snapshot·continuity(로봇을 움직이지 않음, 확인 입력 뒤) / collect_automap_evidence.py
[직접 실행하지 않고 명령만 보여 주는 것 — 사람이 실행] LIMO(SSH)의 모든 명령, 서버·중계·Central·Agent 기동과 종료,
  fleet_cli session(arm·start·resume·goal은 session 안에서 사람이), 감시(watch) 창.
[하지 않는 것] 안전 래치 해제(원격 해제 금지: 로봇 앞 사람만), 구동 승인 메모·operator_note 만들기, session에 입력 넣기,
  토큰·키 읽기(파일 **경로**만 전달), 확인 입력 건너뛰기. 순서를 지키는 것이 안전을 보증하지 않는다 — 판정은 게이트·Edge가 한다.
[입력] 각 단계에서 `done`(했음·확인함) / `y`(이 명령을 실행) / `abort`(정지 방향 요청 후 종료). 다른 입력·입력 끝은 진행하지 않는다.
[기록] --log 새 파일에 단계·입력·실행 결과를 남긴다.
[종료값] 0 단계 완료, 1 확인 실패로 중단, 2 인자 오류, 3 사용자 중단.

사용: automap_sequence.py --stage mapping|restore|latch|recover|finish --v6 <V6> --central <지금 Central 기록 폴더> --token-file <0600 admin>
        --log <새 파일> [--new-central <OUT2>] [--save <복구 후보 폴더>] [--preserve <보존 상위 폴더>] [--robot-id limo-01]
        [--server http://127.0.0.1:18480] [--evidence-out <새 폴더>] [--server-data <dir>] [--dry-run]
"""
from __future__ import annotations

import argparse
import datetime
import json
import shlex
import subprocess
import sys
import time
from pathlib import Path


class Stop(Exception):
    def __init__(self, code, why):
        super().__init__(why)
        self.code = code


class Sequence:
    def __init__(self, a, ask=input, run=None):
        self.a, self.ask_fn = a, ask
        self.run_fn = run or self._subprocess
        self.v6 = Path(a.v6)
        self.field = self.v6 / 'integ' / 'field'
        self.log = open(a.log, 'x', encoding='utf-8')

    # ---- 기본 동작 ----
    def say(self, text):
        print(text, flush=True)
        self.log.write('%s %s\n' % (datetime.datetime.now().astimezone().isoformat(timespec='seconds'), text))
        self.log.flush()

    def ask(self, prompt, accept):
        try:
            answer = self.ask_fn('%s [%s/abort] > ' % (prompt, '/'.join(accept))).strip().lower()
        except (EOFError, KeyboardInterrupt):
            answer = 'abort'                                   # 입력이 끊기면 진행하지 않는다
        self.log.write('INPUT %s -> %r\n' % (prompt, answer))
        if answer == 'abort':
            raise Stop(3, '사용자 중단')
        if answer not in accept:
            raise Stop(1, '확인되지 않은 입력(%r): 진행하지 않는다' % answer)
        return answer

    def human(self, who, title, *commands, confirm='done'):
        self.say('\n■ %s — [%s]이 실행하고 확인' % (title, who))
        for c in commands:
            self.say('    ' + c)
        self.ask('실행했고 통과를 확인했으면', [confirm])

    def _subprocess(self, argv, timeout):
        r = subprocess.run(argv, capture_output=True, text=True, timeout=timeout)
        return r.returncode, r.stdout + r.stderr

    def tool(self, title, argv, timeout=600, confirm=True):
        line = ' '.join(shlex.quote(str(x)) for x in argv)
        self.say('\n■ %s\n    %s' % (title, line))
        if confirm:
            self.ask('이 명령을 실행할까요', ['y'])
        if self.a.dry_run:
            self.say('    (dry-run: 실행하지 않음)')
            return 0, ''
        try:
            code, output = self.run_fn([str(x) for x in argv], timeout)
        except (OSError, subprocess.TimeoutExpired) as exc:
            code, output = 127, '%s: %s' % (type(exc).__name__, exc)
        self.say(output.rstrip()[-3000:] or '(출력 없음)')
        self.say('    종료값 %d' % code)
        return code, output

    def need(self, ok, why):
        if not ok and not self.a.dry_run:
            raise Stop(1, why)

    # ---- 읽기·도구 ----
    def cli(self, *cmd):
        return [sys.executable, '-I', self.field / 'fleet_cli.py', '--token-file', self.a.token_file,
                '--robot-id', self.a.robot_id, '--server', self.a.server, *cmd]

    def quiet_status(self, title):
        """fleet_cli status --json의 JSON 한 줄(quiet·report_fresh)을 읽는다. 읽지 못하면 통과로 보지 않는다."""
        code, output = self.tool(title, self.cli('status', '--json'), timeout=30, confirm=False)
        if self.a.dry_run:
            return
        found = None
        for line in output.splitlines():
            try:
                d = json.loads(line)
            except ValueError:
                continue
            if isinstance(d, dict) and 'quiet' in d:
                found = d
        self.need(code == 0 and found is not None and found.get('quiet') is True and found.get('report_fresh') is True,
                  '정지·승인 해제 상태를 확인하지 못함(quiet·report_fresh). session에서 mapstop·disarm 후 다시')

    def central_map(self, title, central, *args, expect):
        code, output = self.tool(title, ['bash', self.field / 'central_map.sh', central, self.v6, *args])
        last = [l for l in output.splitlines() if l.startswith(expect.split('_')[0] + '_') or l.startswith('MAP_CLASS')]
        self.need(code == 0 and any(l.startswith(expect) for l in last), '%s 결과가 아니다: %s' % (expect, last[-1:] or '결과 줄 없음'))
        return output

    def halt(self):
        self.say('\n정지 방향 요청(pause → disarm). 이것은 물리 정지 수단이 아니다: 로봇이 움직이면 먼저 비상 정지.')
        code, _ = self.tool('halt', self.cli('halt'), timeout=60, confirm=False)
        if code != 0:
            self.say('!! halt가 확인되지 않았다(종료값 %d). 웹 관제의 정지와 로봇의 비상 정지를 사용하고 눈으로 확인한다.' % code)

    def session_cmd(self):
        return ' '.join(shlex.quote(str(x)) for x in self.cli('session'))

    def map_cmd(self, central, *args):
        return ' '.join(shlex.quote(str(x)) for x in ['bash', self.field / 'central_map.sh', central, self.v6, *args])

    # ---- 단계 ----
    def stage_mapping(self):
        a = self.a
        self.human('LIMO 앞 사람', '동시 실행·물리 안전 확인',
                   "ssh <LIMO> 'bash -s' < %s/stack_check.sh   # STACK_CLEAR만 통과" % self.field,
                   '비상 정지 담당, 주행 구역(계단·낙차 없음), 바닥 시작 표시')
        self.human('운영자', '서버·중계·Central(--checkpoint 포함)·Agent 기동(RUN_SHEET F5~F8, 구동 승인 메모는 사람이 작성)',
                   '자동 탐색은 현장 P1 승인 뒤에만 --explore true --frontier-p1', '기록 폴더: %s' % a.central)
        self.human('운영자(별도 창)', '지도 보존 감시 시작 — arm 전에', self.map_cmd(a.central, 'watch', a.preserve),
                   '`WATCH_START` 줄을 확인')
        self.human('운영자(별도 창)', '운영 session: lease → arm → start (이동을 여는 입력은 사람만)', self.session_cmd(),
                   '다른 창의 explore 상태: %s %s --v6 %s --watch 10' % (sys.executable, self.field / 'explore_status.py', self.v6))
        self.tool('탐색 상태', [sys.executable, self.field / 'explore_status.py', '--v6', self.v6], timeout=30, confirm=False)
        self.human('운영자', '충분히 맵핑한 뒤 session에서 pause (로봇 정지 확인, 바닥에 위치·방향 테이프)')
        save = Path(a.central) / ('save_' + time.strftime('%H%M%S'))
        self.central_map('지도·pose graph 저장', a.central, 'save', save, expect='SAVE_OK')
        self.say('\n복구 후보: %s  (복구 단계에서 --save로 지정)' % save)

    def stage_restore(self):
        a = self.a
        self.need(bool(a.save) and bool(a.new_central), '--save와 --new-central이 필요하다')
        self.central_map('복구 후보 등급 확인', a.central, 'classify', a.save, expect='MAP_CLASS TF_VERIFIED_RESTORE_CANDIDATE')
        self.human('운영자', 'session에서 mapstop → disarm → quit')
        self.quiet_status('정지·승인 해제 확인')
        self.human('운영자', 'Central 정지(로봇은 옮기지 않는다) 후 새 기록 폴더로 Central·Agent 기동. **arm 하지 않는다**',
                   'bash %s %s' % (self.field / 'central_real_stop.sh', a.central), '새 기록 폴더: %s' % a.new_central,
                   '저장 뒤 로봇이 움직였다면 중단(복구 판정이 불통과가 맞다)')
        self.human('운영자(별도 창)', '새 Central에도 지도 보존 감시 시작', self.map_cmd(a.new_central, 'watch', a.preserve))
        self.quiet_status('새 Central: 승인 전 상태 확인')
        work = Path(a.new_central) / ('restore_' + time.strftime('%H%M%S'))
        self.central_map('복구·위치 정합 확인(승인 전)', a.new_central, 'restore', a.save, work, expect='RESTORE_PASS')
        self.human('LIMO 앞 사람과 운영자', '화면의 지도 모양·로봇 위치가 실제와 같은지, 주변·비상 정지 확인', confirm='done')
        self.human('운영자(별도 창)', '통과했을 때만 session에서 lease → arm → start (P1은 현장 승인)', self.session_cmd())
        self.tool('탐색 상태', [sys.executable, self.field / 'explore_status.py', '--v6', self.v6], timeout=30, confirm=False)
        self.human('운영자', '지도 확장 확인 뒤 session에서 pause')
        save = Path(a.new_central) / ('save_' + time.strftime('%H%M%S'))
        self.central_map('확장 지도 저장', a.new_central, 'save', save, expect='SAVE_OK')

    def stage_latch(self):
        a = self.a
        self.say('\n시계 차단·통신 장애: **Central을 끄거나 다시 켜지 않는다.** 로봇 정지는 비상 정지·LIMO 앞에서 확인한다. '
                 '이 스크립트는 래치를 해제하지 않는다(승인·배포된 시계 복구가 있을 때만 recover 단계).')
        self.halt()
        self.human('LIMO 앞 사람', '로봇이 멈췄는지 눈으로 확인하고 위치에 테이프')
        output = self.central_map('비상 보존(TF 미검증)', a.central, 'emergency', a.preserve, 'sequence-latch', expect='EMERGENCY_SAVED')
        self.say('이 보존본은 복구·주행에 쓸 수 없다. 이어서 맵핑하려면 **이전의 복구 후보(SAVE_OK)** 가 있고 그 뒤 로봇이 '
                 '움직이지 않은 경우에만 restore 단계를 쓴다. 그 밖에는 새로 맵핑한다.')
        if a.evidence_out:
            self.stage_evidence()
        return output

    def stage_recover(self):
        """[Claude-06과 합의 2026-11-30] Central·SLAM을 유지하는 시계 복구(E1)의 앞뒤 확인. 복구 요청 자체는 사람이 E1 절차로 한다."""
        a = self.a
        stamp = time.strftime('%H%M%S')
        before, after = (Path(a.preserve) / ('snapshot_%s_%s.json' % (w, stamp)) for w in ('before', 'after'))
        self.say('\n시계 복구 확인: **Central을 끄지 않는다.** E1 시계 복구가 승인·배포된 실행 사본에서만 진행한다. 로봇은 옮기지 않는다.')
        self.halt()
        self.human('LIMO 앞 사람', '로봇이 멈췄는지 눈으로 확인하고 위치·방향에 테이프')
        self.central_map('복구 전 비상 보존(TF 미검증)', a.central, 'emergency', a.preserve, 'pre-recovery %s' % stamp, expect='EMERGENCY_SAVED')
        self.central_map('복구 전 지도·SLAM 기록', a.central, 'snapshot', before, expect='SNAPSHOT_OK')
        self.human('운영자', 'E1 절차(Claude-06 문서)로 복구를 요청하고 net_status의 events에서 clock_recover_done을 확인',
                   '실패(clock_recover_failed·rejected)면 abort: arm 하지 않는다')
        self.central_map('복구 후 지도·SLAM 기록', a.central, 'snapshot', after, expect='SNAPSHOT_OK')
        self.central_map('지도 연속성 비교', a.central, 'continuity', before, after, expect='MAP_CONTINUITY SAME')
        self.human('LIMO 앞 사람과 운영자', '화면의 지도·로봇 위치가 실제(테이프)와 같은지 확인. SAME은 위치 정합·주행 승인이 아니다')
        self.say('주행을 다시 여는 것은 평소의 게이트 확인과 사람 승인으로만 한다.')

    def stage_evidence(self):
        a = self.a
        argv = [sys.executable, self.field / 'collect_automap_evidence.py', '--out', a.evidence_out, '--central', a.central,
                '--v6', self.v6]
        if a.new_central:
            argv += ['--central', a.new_central]
        if a.preserve and Path(a.preserve).is_dir() and not str(Path(a.preserve).resolve()).startswith(str(Path(a.central).resolve())):
            argv += ['--extra', a.preserve]
        if a.server_data:
            argv += ['--server-data', a.server_data]
        code, output = self.tool('증거 보존', argv, timeout=900)
        self.need(code == 0, '증거 보존에 오류가 있다(출력 확인, 원본은 지우지 않는다)')

    def stage_finish(self):
        self.halt()
        self.quiet_status('정지·승인 해제 확인')
        self.human('운영자', '감시·session 종료 → Agent·중계·서버 → Central 정지 → LIMO 기록기·Edge launch 종료',
                   'bash %s %s' % (self.field / 'central_real_stop.sh', self.a.new_central or self.a.central),
                   '%s <LIMO>   # LIMO 기록 회수(승인된 접속에서만)' % (self.field / 'fetch_results.sh'))
        if self.a.evidence_out:
            self.stage_evidence()

    def execute(self):
        try:
            self.say('AUTOMAP_SEQUENCE stage=%s dry_run=%s' % (self.a.stage, self.a.dry_run))
            if not (self.field / 'fleet_cli.py').is_file():
                self.say('!! %s 에 fleet_cli.py가 없다: status·halt·session을 쓸 수 없다. 정지는 웹 관제와 비상 정지.' % self.field)
            getattr(self, 'stage_' + self.a.stage)()
            self.say('\nSEQUENCE_DONE %s' % self.a.stage)
            return 0
        except (Stop, KeyboardInterrupt) as exc:
            code = exc.code if isinstance(exc, Stop) else 3      # 실행 중 Ctrl-C도 중단으로 본다
            self.say('\nSEQUENCE_STOPPED %s: %s' % (self.a.stage, exc if isinstance(exc, Stop) else '사용자 중단(Ctrl-C)'))
            if code == 3 and self.a.stage in ('mapping', 'restore'):
                self.halt()                                     # 중단할 때는 정지 방향 요청만 보낸다
            return code
        finally:
            self.log.close()


def parse(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--stage', required=True, choices=['mapping', 'restore', 'latch', 'recover', 'finish'])
    ap.add_argument('--v6', required=True)
    ap.add_argument('--central', required=True)
    ap.add_argument('--new-central')
    ap.add_argument('--save')
    ap.add_argument('--preserve')
    ap.add_argument('--token-file', required=True)
    ap.add_argument('--robot-id', default='limo-01')
    ap.add_argument('--server', default='http://127.0.0.1:18480')
    ap.add_argument('--evidence-out')
    ap.add_argument('--server-data')
    ap.add_argument('--log', required=True)
    ap.add_argument('--dry-run', action='store_true')
    a = ap.parse_args(argv)
    a.preserve = a.preserve or str(Path(a.central) / 'preserve')
    return a


def main(argv=None) -> int:
    a = parse(argv)
    if Path(a.log).exists():
        print('이미 있는 기록 파일(덮어쓰지 않는다): %s' % a.log)
        return 2
    return Sequence(a).execute()


if __name__ == '__main__':
    sys.exit(main())
