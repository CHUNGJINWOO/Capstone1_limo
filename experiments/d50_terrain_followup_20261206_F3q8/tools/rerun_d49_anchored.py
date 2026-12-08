#!/usr/bin/env python3
"""[d50] d49 의 합성 평가를 '측정 바닥 기준 합성'(inject_anchored.py)으로 다시 실행한다. d49 코드·결과는 읽기만 한다.

원리: d49 평가 모듈이 쓰는 inject.inject 만 바꿔 끼운다. 장면 선택·판정기·문턱은 d49 그대로이므로 달라진 숫자는
합성 기준의 영향이다. 이것도 d49 설정을 만지며 본 장면의 개발용 평가이며 독립 검증이 아니다.

사용: rerun_d49_anchored.py methods <출력(새)>   |   rerun_d49_anchored.py trav <출력(새)>
"""
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(HERE / 'tools'))
import ground_state  # noqa: E402,F401  (d49 모듈 경로 설정)
import inject as J  # noqa: E402
import inject_anchored as A  # noqa: E402
import eval_methods  # noqa: E402
import eval_traversability  # noqa: E402

if __name__ == '__main__':
    which, out = sys.argv[1:]
    J.inject = A.inject
    if which == 'methods':
        eval_methods.main(out, '25', 'west2', 'manual9')
    else:
        eval_traversability.main(out)
    print('anchor', A.stats)
