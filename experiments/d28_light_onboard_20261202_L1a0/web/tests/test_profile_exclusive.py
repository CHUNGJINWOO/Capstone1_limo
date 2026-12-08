#!/usr/bin/env python3
"""[Claude-04 D28 v5] 서버 옵션 --onboard-locked-mapping과 --onboard-navigation을 함께 준 서버에서도 한 Agent는 한 프로파일로만 받아들여지는지 확인(ROS 없음).
실행: test_profile_exclusive.py <fleet_control 사본>"""
import sys, tempfile
from pathlib import Path
from types import SimpleNamespace
sys.path.insert(0, str(Path(sys.argv[1]).resolve() / 'server'))
from fleet_server.db import DB
from fleet_server.service import Fleet

d = tempfile.mkdtemp(prefix='c04excl-')
base = dict(offline_after_s=6, command_ttl_s=120, resend_after_s=1, onboard_locked_mapping=True, onboard_navigation=True, onboard_nav_unverified=False, onboard_allow_motion=False)
f = Fleet(DB(d + '/fleet.db'), SimpleNamespace(**base))
real = dict(mode='real', simulated=False, missions_enabled=False)
cases = {
    'mapping agent': dict(real, mapping_profile='onboard', mapping_worker=True),
    'nav agent': dict(real, missions_enabled=True, navigation_profile='onboard_nav', navigation_localization=True),
    'both declared': dict(real, missions_enabled=True, mapping_profile='onboard', mapping_worker=True, navigation_profile='onboard_nav', navigation_localization=True),
    'plain real agent': dict(real),
}
want = {'mapping agent': (True, False), 'nav agent': (False, True), 'both declared': (False, False), 'plain real agent': (False, False)}
bad = 0
for name, agent in cases.items():
    f.robots['limo'] = {'agent': agent}
    got = (f._onboard_profile('limo'), f._onboard_nav_profile('limo'))
    ok = got == want[name] and not all(got)
    bad += not ok
    print('[%s] %s mapping=%s nav=%s' % ('PASS' if ok else 'FAIL', name, *got))
# 서버 옵션이 하나만 켜진 경우: 다른 프로파일의 Agent는 받지 않는다
for off, key, expect in (('onboard_navigation', 'nav agent', (False, False)), ('onboard_navigation', 'mapping agent', (True, False)),
                         ('onboard_locked_mapping', 'mapping agent', (False, False)), ('onboard_locked_mapping', 'nav agent', (False, True))):
    f2 = Fleet(DB(tempfile.mkdtemp(prefix='c04excl-') + '/fleet.db'), SimpleNamespace(**dict(base, **{off: False})))
    f2.robots['limo'] = {'agent': cases[key]}
    got = (f2._onboard_profile('limo'), f2._onboard_nav_profile('limo'))
    ok = got == expect
    bad += not ok
    print('[%s] option %s off, %s -> %s' % ('PASS' if ok else 'FAIL', off, key, got))
print('SUMMARY fail=%d' % bad)
sys.exit(1 if bad else 0)
