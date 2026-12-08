"""새 G3·G4 확인기를 기존 실행 기록에 적용한다(읽기 전용. 원래 판정을 대체하지 않는다).
사용: replay_verify.py <통합 사본(패치 적용)> <experiments 폴더>     판정기(analysis·tests/vnet)는 패치 적용 사본의 것을 쓴다.
출력: 기록마다 문제 목록. 종료 1 = 점검 FAIL이 있는 기록이 하나라도 통과로 나옴(그 밖의 차이는 보고만 한다)."""
import json
import sys
from pathlib import Path

tree, exps = Path(sys.argv[1]).resolve(), Path(sys.argv[2]).resolve()
sys.path[:0] = [str(tree / 'tools'), str(tree / 'analysis'), str(tree / 'tests' / 'vnet')]
import g3g4_verify_run as v                                       # noqa: E402

wrong = count = 0
for folder in ('d5_wd_reg_run_20261129_C9w4', 'd5_wd_reg_run_20261129_B4k7', 'd5_i1_int_20261129_f4', 'd5_p0fix_v1_20261129_M3t7'):
    for run in sorted((exps / folder / 'runs').iterdir()):
        if not run.is_dir() or not (run / 'result.json').is_file():
            continue
        result = json.loads((run / 'result.json').read_text())
        scen = result.get('scenario', '')
        if not (scen.startswith('i1') or scen == 'fleet'):
            continue
        failed = bool(result.get('summary', {}).get('FAIL'))
        found = v.problems(run, scen)
        count += 1
        wrong += failed and not found
        print('REPLAY %s/%s scen=%s recorded_fail=%s verify=%s' % (folder.split('_')[-1], run.name, scen, failed, found or 'OK'))
print('REPLAY_DONE records=%d failed_record_accepted=%d' % (count, wrong))
sys.exit(1 if wrong or not count else 0)
