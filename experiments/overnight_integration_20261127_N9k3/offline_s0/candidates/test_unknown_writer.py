#!/usr/bin/env python3
"""_motor_path_status 의 이름 미확인 발행자 처리 시험(ROS 통신 없음, 가짜 그래프).
사용: test_unknown_writer.py <ros_adapter.py> — 배포본과 후보를 같은 시험으로 비교한다."""
import importlib.util, sys, time, types
from pathlib import Path
SRC = Path(__file__).resolve().parents[1] / 'ws/src/limo_robot_agent/limo_robot_agent'
pkg = types.ModuleType('limo_robot_agent'); pkg.__path__ = [str(SRC)]; sys.modules['limo_robot_agent'] = pkg
spec = importlib.util.spec_from_file_location('limo_robot_agent.ra_under_test', sys.argv[1]); m = importlib.util.module_from_spec(spec); spec.loader.exec_module(m)
cls = next(v for v in vars(m).values() if isinstance(v, type) and '_motor_path_status' in vars(v))
R = []


def check(n, c, d=''):
    R.append(bool(c)); print(('PASS ' if c else 'FAIL ') + n + ('' if c else f' :: {d}'))


def P(name, gid, ns='/'):
    return types.SimpleNamespace(node_name=name, node_namespace=ns, endpoint_gid=[gid] * 24)


def robot(driver, locked=()):
    r = cls.__new__(cls); r._motor_path_latch = None; r.g = {'driver': list(driver), 'locked': list(locked)}
    r.get_publishers_info_by_topic = lambda t: {'/cmd_vel': [], '/limo_driver/cmd_vel': r.g['driver'], '/cmd_vel_locked': r.g['locked']}[t]
    r._motor_path_allowed = lambda pubs: False
    return r


GN, UNK = cls.GATE_WRITER[1], '_NODE_NAME_UNKNOWN_'
age = lambda r: [r._unknown_writers.__setitem__(k, time.monotonic() - 6) for k in list(r._unknown_writers)]

r = robot([P(UNK, 1)]); s, i = r._motor_path_status(); check('01 미확인 직후: UNKNOWN(허가 불가)·래치 없음', s == 'UNKNOWN' and not i['foreign_writer_latched'], (s, i))
r.g['driver'] = [P(GN, 1)]; s, i = r._motor_path_status(); check('02 같은 GID 가 Gate 로 확인 → ARMED·래치 없음', s == 'ARMED' and not i['foreign_writer_latched'] and i['cmd_vel_publishers'] == [GN], (s, i))
r = robot([P(UNK, 1)]); r._motor_path_status(); getattr(r, '_unknown_writers', None) and age(r); s, i = r._motor_path_status(); check('03 5 s 넘게 미확인 → 래치', i['foreign_writer_latched'] and s == 'ARMED', (s, i))
r = robot([P(UNK, 1)]); r._motor_path_status(); r.g['driver'] = [P('teleop_node', 1)]; s, i = r._motor_path_status(); check('04 다른 노드로 확인 → 래치', i['foreign_writer_latched'] and 'teleop_node' in i['foreign_writers_seen'], (s, i))
r = robot([P(GN, 2), P(UNK, 1), P('teleop_node', 3)]); s, i = r._motor_path_status(); check('05 미확인과 다른 외부 발행자 동시 → 즉시 래치', i['foreign_writer_latched'] and 'teleop_node' in i['foreign_writers_seen'], (s, i))
r = robot([P(UNK, 1)], [P(GN, 9)]); r._motor_path_status(); r.g['driver'] = []; s, i = r._motor_path_status(); check('06 이름 없이 사라짐 → 래치', s == 'ARMED' and i['foreign_writer_latched'], (s, i))
r = robot([P(UNK, 1)]); r._motor_path_status(); r.g['driver'] = []; s, i = r._motor_path_status(); check('07 사라지고 잠금 증거도 없음 → 래치', s == 'ARMED' and i['foreign_writer_latched'], (s, i))
r = robot([P(GN, 2), P(UNK, 1)]); r._motor_path_status(); r.g['driver'] = [P(GN, 2)]; s, i = r._motor_path_status(); check('08 Gate 옆의 미확인 발행자가 사라짐 → 래치', i['foreign_writer_latched'], (s, i))
r = robot([P(UNK, 1)]); r._motor_path_status(); r.g['driver'] = [P(UNK, 4)]; s, i = r._motor_path_status(); check('09 미확인 GID 교체 → 앞의 것은 사라진 것으로 래치', i['foreign_writer_latched'], (s, i))
r = robot([P('teleop_node', 3)]); r._motor_path_status(); r.g['driver'] = [P(GN, 2)]; s, i = r._motor_path_status(); check('10 래치는 해제되지 않음', i['foreign_writer_latched'] and s == 'ARMED', (s, i))
r.g['driver'] = [P(GN, 2), P(UNK, 5)]; s, i = r._motor_path_status(); check('11 래치 후 미확인 발행자: 유예 없음', s == 'ARMED' and i['foreign_writer_latched'], (s, i))
r = robot([], [P(GN, 9)]); s, i = r._motor_path_status(); check('12 잠금 구성: LOCKED 유지', s == 'LOCKED' and not i['foreign_writer_latched'], (s, i))
r = robot([P(GN, 2)]); s, i = r._motor_path_status(); check('13 Gate 만 발행: ARMED·래치 없음', s == 'ARMED' and not i['foreign_writer_latched'], (s, i))
x = P(UNK, 1); x.endpoint_gid = []; r = robot([x]); s, i = r._motor_path_status(); check('14 GID 없음 → 유예 없이 래치', i['foreign_writer_latched'], (s, i))
r = robot([P(GN, 2)]); r.get_publishers_info_by_topic = lambda t: (_ for _ in ()).throw(RuntimeError('graph')); s, i = r._motor_path_status(); check('15 그래프 조회 실패 → UNKNOWN', s == 'UNKNOWN', (s, i))
r = robot([P(UNK, 1)]); r._motor_path_status(); real = r.get_publishers_info_by_topic
r.get_publishers_info_by_topic = lambda t: (_ for _ in ()).throw(RuntimeError('graph')); r._motor_path_status(); r.get_publishers_info_by_topic = real
r.g['driver'] = [P(GN, 2 - 1)]; s, i = r._motor_path_status(); check('16 조회 실패를 사이에 둬도 Gate 확인 → 래치 없음', s == 'ARMED' and not i['foreign_writer_latched'], (s, i))
print(f'{sum(R)}/{len(R)} PASS'); sys.exit(0 if all(R) else 1)
