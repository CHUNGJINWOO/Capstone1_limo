"""기존 시험 기록에 새 판정을 다시 적용한다(읽기 전용. 기록을 쓰거나 바꾸지 않는다). **원래 판정을 대체하지 않는다.**

사용: replay_records.py gate <패치 적용 사본> <f8 폴더>        새 s4c_gate를 f8 기록에 적용(후보 해시 확인만 건너뜀: 사본은 f8이 아니다)
      replay_records.py g3g4 <g3g4 도구 폴더> <experiments>   g3g4_verify_run을 기존 통과·실패 기록에 적용
종료 0 = 모든 기록이 기대와 같음. 실패 기록이 통과로 나오면 1.
"""
import contextlib
import io
import json
import sys
from pathlib import Path


def gate(tree, f8):
    for p in ('candidate/clock_sync', 'candidate/gate', 'candidate/edge_link', 'tests/vnet', 'analysis'):
        sys.path.insert(0, str(tree / p))
    import s4c_gate
    s4c_gate.base.ROOT = f8
    s4c_gate.base.check_candidate = lambda *a, **k: None
    rc = 0
    for name, kind, want in (('f8a-normal', 'normal', 0), ('f8a-fdaudit', 'check', 0), ('f8a-ikill', 'fault', 0), ('f8b-acl', 'check', 34)):
        out = io.StringIO()
        sys.argv = ['s4c_gate.py', 'runs/' + name, 'baseline/candidate.sha256', kind]
        try:
            with contextlib.redirect_stdout(out):
                s4c_gate.main()
            code = 0
        except SystemExit as exc:
            code = exc.code
        print('REPLAY_GATE %s kind=%s code=%s expected=%s %s' % (name, kind, code, want, out.getvalue().strip()[:400]))
        rc |= code != want
    return rc


def g3g4(tools, experiments):
    sys.path.insert(0, str(tools))
    import g3g4_verify_run as v
    rc = seen_pass = seen_fail = 0
    for run in sorted((experiments / 'd5_wd_reg_run_20261129_C9w4/runs').iterdir()):
        if not run.is_dir() or not (run / 'result.json').is_file():
            continue
        result = json.loads((run / 'result.json').read_text())
        failed = bool(result.get('summary', {}).get('FAIL'))
        found = v.problems(run, result.get('scenario'))
        print('REPLAY_G3G4 %s recorded_fail=%s verify=%s' % (run.name, failed, found or 'OK'))
        seen_pass += not failed
        rc |= bool(found) != failed
        wrong = v.problems(run, 'i1_contract')                # 다른 시험의 기록은 이 시험의 통과가 아니다
        rc |= not wrong
    for folder in ('d5_wd_reg_run_20261129_B4k7', 'd5_i1_int_20261129_f4', 'd5_wd_diag_run_20261129_N3p8'):
        base = experiments / folder / 'runs'
        for run in sorted(base.iterdir()) if base.is_dir() else []:
            try:
                result = json.loads((run / 'result.json').read_text())
            except (OSError, ValueError):
                continue
            if result.get('summary', {}).get('FAIL'):
                found = v.problems(run, result.get('scenario'))
                print('REPLAY_G3G4_OLD_FAIL %s/%s verify=%s' % (folder, run.name, found or 'OK'))
                seen_fail += 1
                rc |= not found
    print('REPLAY_G3G4_COUNTS passed_records=%d old_failed_records=%d' % (seen_pass, seen_fail))
    return int(rc or not seen_pass or not seen_fail)


if __name__ == '__main__':
    mode, a, b = sys.argv[1], Path(sys.argv[2]), Path(sys.argv[3])
    sys.exit({'gate': gate, 'g3g4': g3g4}[mode](a, b))
