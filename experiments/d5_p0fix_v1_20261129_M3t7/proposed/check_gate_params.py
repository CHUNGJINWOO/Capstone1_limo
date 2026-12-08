#!/usr/bin/env python3
"""Safety Gate 실행 설정 검사(제안 도구, 오프라인). 실행 전에 막아야 할 두 가지를 본다.

  1) 넘긴 매개변수 이름이 그 Gate 판본에 선언돼 있는가(오타·다른 판본의 이름은 ROS가 조용히 무시한다).
  2) 필수 설정이 모두 들어 있고 값이 맞는가(기본값이 '꺼짐'인 안전 설정은 빠뜨리면 꺼진 채 실행된다).
사용: check_gate_params.py <gate.py> <실행 파일(.sh 또는 launch.py)> <required.json> <판본 키>
종료 코드 0 = 이상 없음, 1 = 미선언 이름·누락·값 불일치, 2 = 입력을 해석하지 못함(검사 실패를 통과로 보지 않는다).
"""
import json
import re
import sys

ROS_COMMON = {'use_sim_time'}


def declared(source):
    return set(re.findall(r"declare_parameter\(\s*['\"]([\w.]+)['\"]", source))


def passed(text):
    """셸의 `-p 이름:=값`과 launch의 gate_params 사전을 읽는다. 값의 따옴표는 벗긴다."""
    out = {}
    block = text
    m = re.search(r'start_safety\(\)\s*\{(.*?)\n(?=start_|\[ )', text, re.S)
    if m:
        block = m.group(1)
    for name, value in re.findall(r'-p\s+([\w.]+):=("[^"]*"|\$\([^)]*\)|\S+)', block):
        out[name] = value.strip('"')
    m = re.search(r'gate_params\s*=\s*\{(.*?)\}', text, re.S)
    if m:
        for name, value in re.findall(r"['\"]([\w.]+)['\"]\s*:\s*('[^']*'|\"[^\"]*\"|[\w.\[\]]+)", m.group(1)):
            out[name] = value.strip('\'"')
    return out


def main():
    if len(sys.argv) != 5:
        print(__doc__)
        return 2
    gate, runner, req_path, key = sys.argv[1:]
    names = declared(open(gate).read())
    got = passed(open(runner).read())
    required = json.load(open(req_path)).get(key)
    if not names or not got or required is None:
        print('검사 불가: 선언 %d개, 전달 %d개, 필수 목록 %s' % (len(names), len(got), '있음' if required else '없음'))
        return 2
    problems = ['UNDECLARED %s (이 Gate에 없는 이름: 무시된다)' % n for n in sorted(got) if n not in names | ROS_COMMON]
    for n, want in sorted(required.items()):
        if n not in names:
            problems.append('REQUIRED_NOT_DECLARED %s (이 판본에 없다)' % n)
        elif n not in got:
            problems.append('MISSING %s (필수, 기대값 %s)' % (n, want))
        elif want != '*' and want not in got[n] and not got[n].startswith('$('):
            problems.append('VALUE %s=%s (기대 %s)' % (n, got[n], want))
        elif got[n].startswith('$('):
            problems.append('NOT_STATIC %s=%s (시험용 전환식: 실차 구성에는 고정값이어야 한다)' % (n, got[n][:60]))
    print('gate=%s declared=%d passed=%d required=%d' % (gate.rsplit('/', 3)[-3], len(names), len(got), len(required)))
    for p in problems:
        print('  ' + p)
    print('RESULT', 'FAIL' if problems else 'OK')
    return 1 if problems else 0


if __name__ == '__main__':
    sys.exit(main())
