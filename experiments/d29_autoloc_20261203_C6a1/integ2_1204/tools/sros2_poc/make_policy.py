"""[Claude-06 12-04 격리 PoC] 위치 복구 경로의 SROS2 최소 권한 정책(시험용). 실차 전체 구성(Nav2·AMCL·드라이버)의 정책이 아니다."""
import sys
PARAM = ('describe_parameters', 'get_parameter_types', 'get_parameters', 'list_parameters', 'set_parameters', 'set_parameters_atomically')
E = {  # enclave: (node, publish, subscribe, reply, request)
    'gate': ('ekf_input_gate', ['localization/odom_gated', 'localization/imu_gated', 'localization/status'],
             ['odom', 'imu', 'odometry/filtered', 'initialpose', 'localization/confirm', 'localization/operator_check', 'map', 'parameter_events'],
             [], ['slam_toolbox/pause_new_measurements', 'slam_toolbox/get_parameters']),
    'safety': ('light_safety', ['cmd_vel_locked', 'safety/status'],
               ['cmd_vel_checked', 'cmd_vel_nav', 'safety/authority', 'scan', 'odom', 'localization/status', 'limo_base/state', 'safety/estop', 'parameter_events'],
               ['safety/reset'], ['limo_base/get_parameters']),
    'agent': ('robot_agent', ['initialpose', 'localization/confirm', 'localization/operator_check', 'safety/authority'],
              ['localization/status', 'parameter_events'], [], []),
    'operator': ('operator_node', [], ['localization/status', 'safety/status', 'parameter_events'], [], ['safety/reset']),
    'sensors': ('sensors_node', ['odom', 'imu', 'scan', 'limo_base/state'], ['parameter_events'], [], []),
    'map': ('map_source', ['map'], ['parameter_events'], [], []),
}


def block(tag, attr, names):
    return '' if not names else f'<{tag} {attr}="ALLOW">' + ''.join(f'<{tag[:-1]}>{n}</{tag[:-1]}>' for n in names) + f'</{tag}>'


out = ['<?xml version="1.0" encoding="UTF-8"?>', '<policy version="0.2.0"><enclaves>']
for enc, (node, pub, sub, reply, req) in E.items():
    out.append(f'<enclave path="/{enc}"><profiles><profile ns="/" node="{node}">'
               + block('services', 'reply', ['~/' + p for p in PARAM] + reply) + block('services', 'request', req)
               + block('topics', 'publish', ['rosout', 'parameter_events'] + pub) + block('topics', 'subscribe', sub)
               + '</profile></profiles></enclave>')
out.append('</enclaves></policy>')
open(sys.argv[1], 'w').write('\n'.join(out) + '\n')
