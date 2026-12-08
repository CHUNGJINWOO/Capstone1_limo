"""D4 수신 상태 투영. 원격 보고는 상태 표시용이며 목표 수용이나 주행 권한을 발급하지 않는다."""
import math
import time


def _text(value):
    return value[:120] if isinstance(value, str) and value.strip() else None


def _age(value):
    return value if type(value) in (int, float) and math.isfinite(value) and value >= 0 else None


def _link(report, age, online, budget=2.0):
    if not online:
        return 'OFFLINE'
    if age is None or not isinstance(report, dict):
        return 'UNRECEIVED'
    source_age = _age(report.get('report_age_s'))
    if age > budget or (source_age is not None and source_age + age > budget):
        return 'STALE'
    if source_age is None:
        return 'UNKNOWN'
    if report.get('connected') is False:
        return 'OFFLINE'
    return 'ONLINE' if report.get('connected') is True else 'UNKNOWN'


def runtime_view(robot):
    """로봇별 인증 Agent가 전달한 현재 표본만 사용한다. 누락된 필드는 이전 표본에서 복원하지 않는다."""
    now = time.time()
    ts = _age(robot.get('state_ts'))
    age = _age(now - ts) if ts is not None else None
    state = robot.get('state') or {}
    bundle = state.get('distributed')
    bundle = bundle if isinstance(bundle, dict) else {}
    online = robot.get('online') is True
    edge, central = bundle.get('edge'), bundle.get('central')
    edge_state, central_state = _link(edge, age, online), _link(central, age, online)
    edge = edge if edge_state == 'ONLINE' else {}
    central = central if central_state == 'ONLINE' else {}
    sensors = {}
    for name in ('lidar', 'imu', 'depth'):
        entries = edge.get('sensors')
        item = entries.get(name) if isinstance(entries, dict) else None
        data_age = _age(item.get('age_s')) if isinstance(item, dict) else None
        if data_age is not None:
            data_age += age + edge['report_age_s']
        status = ('STALE' if data_age is not None and data_age > 2 else
                  'UNKNOWN' if isinstance(item, dict) and data_age is None else
                  'UNRECEIVED' if data_age is None and edge_state == 'ONLINE' else
                  edge_state if data_age is None else 'FRESH')
        sensors[name] = {'status': status, 'data_age_s': data_age}
    reasons = ['CENTRAL_GOAL_GATE_UNAVAILABLE', 'EDGE_DRIVE_AUTHORITY_UNVERIFIED']
    for report in (edge, central):
        advertised = report.get('block_reasons')
        if isinstance(advertised, list):
            reasons.extend(x for v in advertised[:12] if (x := _text(v)))
    epoch = edge.get('epoch')
    return {'edge': edge_state, 'central': central_state, 'edge_session': _text(edge.get('session_id')),
            'edge_boot': _text(edge.get('boot_id')), 'edge_epoch': epoch if type(epoch) is int and epoch >= 0 else None,
            'central_session': _text(central.get('central_session')), 'sensors': sensors,
            'codec': _text(edge.get('codec')), 'safety_gate': _text(edge.get('safety_gate')),
            'watchdog': _text(edge.get('watchdog')),
            **{k: _text(central.get(k)) for k in ('slam', 'amcl', 'nav2', 'frontier', 'map_id', 'map_version', 'localization')},
            'drive_authority': False, 'motion_allowed': False, 'block_reasons': list(dict.fromkeys(reasons))}
