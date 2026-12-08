#!/usr/bin/env python3
"""1단계 통합 확인: 실행 중인 프로세스마다 실제로 매핑된 rmw_fastrtps·Fast DDS 경로를 읽어, 수정 rmw가 의도한 곳에만 들어갔는지 판정한다(읽기 전용).

사용: rmw_scope_check.py [--run <D5_RUN 값>] [--acl-prefix <install_r1 경로>] [--json]
  --run을 주면 환경변수 D5_RUN이 그 값인 프로세스만 본다(run_vnet.sh가 모든 시험 프로세스에 넣는다). 없으면 rmw_fastrtps를 적재한 내 프로세스 전부.
  PID namespace 안의 프로세스를 보려면 그 namespace 안에서(또는 호스트에서 같은 uid로) 실행한다.
판정(프로세스별)
  STOCK        rmw_cpp·rmw_shared 모두 /opt/ros
  ACL          둘 다 수정 prefix
  MIXED        한 프로세스에 두 판이 섞임 → 결함
  CLOCK_STOCK  시계 수신부 쌍(clock_ingest_node·spawn_clock_pair·그 자식)이 배포판 → 1단계 기대값
  CLOCK_ACL    시계 수신부 쌍에 수정 rmw가 적재됨 → 1단계 위반(신원 검사가 거부해야 정상)
  INTENT_MISS  D5_ACL_RMW=1인데 수정 rmw가 적재되지 않음 / UNINTENDED 표시 없이 수정 rmw가 적재됨
전체 종료 코드: 위반(MIXED·CLOCK_ACL·INTENT_MISS·UNINTENDED)이 있으면 1, 대상 프로세스가 0개면 2(성공으로 세지 않는다), 아니면 0.
한계: 읽는 순간의 상태다. 이미 끝난 프로세스·아직 RMW를 적재하지 않은 프로세스는 보이지 않는다(NO_RMW로 표시).
"""
import argparse
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))


def read(path):
    try:
        with open(path, 'rb') as f:
            return f.read()
    except OSError:
        return None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--run', default='')
    ap.add_argument('--acl-prefix', default=os.path.realpath(os.path.join(HERE, '..', 'build_iso', 'install_r1')))
    ap.add_argument('--json', action='store_true')
    a = ap.parse_args()
    rows, bad = [], 0
    parents = {}
    for pid in filter(str.isdigit, os.listdir('/proc')):
        st = read('/proc/%s/stat' % pid)
        if st:
            try:
                parents[pid] = st.decode(errors='replace').rsplit(')', 1)[1].split()[1]
            except IndexError:
                pass
    cmds = {p: (read('/proc/%s/cmdline' % p) or b'').replace(b'\0', b' ').decode(errors='replace').strip() for p in parents}

    def in_clock_pair(pid):
        seen = 0
        while pid in cmds and seen < 20:
            if 'clock_ingest_node' in cmds[pid] or 'spawn_clock_pair' in cmds[pid]:
                return True
            pid, seen = parents.get(pid, ''), seen + 1
        return False

    for pid in sorted(parents, key=int):
        env = read('/proc/%s/environ' % pid)
        maps = read('/proc/%s/maps' % pid)
        if env is None or maps is None:
            continue                                   # 다른 사용자의 프로세스 등
        envd = dict(x.split('=', 1) for x in env.decode(errors='replace').split('\0') if '=' in x)
        if a.run and envd.get('D5_RUN') != a.run:
            continue
        libs = sorted({l.split()[-1] for l in maps.decode(errors='replace').splitlines()
                       if 'librmw_fastrtps_cpp.so' in l or 'librmw_fastrtps_shared_cpp.so' in l or 'libfastrtps.so' in l})
        rmw = [l for l in libs if 'librmw_fastrtps' in l]
        if not rmw and not a.run:
            continue
        acl = [os.path.realpath(l).startswith(a.acl_prefix + '/') for l in rmw]
        intent = envd.get('D5_ACL_RMW') == '1'
        clock = in_clock_pair(pid)
        if not rmw:
            verdict = 'NO_RMW'
        elif any(acl) and not all(acl):
            verdict = 'MIXED'
        elif clock:
            verdict = 'CLOCK_ACL' if all(acl) else 'CLOCK_STOCK'
        elif all(acl):
            verdict = 'ACL' if intent else 'UNINTENDED'
        else:
            verdict = 'INTENT_MISS' if intent else 'STOCK'
        if verdict in ('MIXED', 'CLOCK_ACL', 'INTENT_MISS', 'UNINTENDED'):
            bad += 1
        rows.append({'pid': int(pid), 'verdict': verdict, 'intent_acl': intent, 'clock_pair': clock, 'cmd': cmds[pid][:110], 'libs': libs})
    counted = [r for r in rows if r['verdict'] != 'NO_RMW']
    if a.json:
        print(json.dumps({'processes': rows, 'violations': bad}, ensure_ascii=False, indent=1))
    else:
        for r in rows:
            print('%-12s pid=%-7d %s' % (r['verdict'], r['pid'], r['cmd']))
        print('SUMMARY processes_with_rmw=%d violations=%d' % (len(counted), bad))
    sys.exit(1 if bad else (2 if not counted else 0))


if __name__ == '__main__':
    main()
