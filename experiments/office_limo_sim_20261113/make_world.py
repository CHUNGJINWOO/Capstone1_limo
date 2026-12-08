#!/usr/bin/env python3
"""Derive an Office+LIMO world from the rmf_demos Office Fortress world: add the Sensors (ogre2) and IMU systems the LIMO model needs (the rmf Office world has none).
Reads ~/rmf_demos_humble/ws/install/.../office_ign/office.world (never edited), writes ./office_limo.world."""
import os, re
src = os.path.expanduser('~/rmf_demos_humble/ws/install/rmf_demos_maps/share/rmf_demos_maps/maps/office_ign/office.world')
s = open(src).read()
extra = '''    <plugin filename="libignition-gazebo-sensors-system.so" name="ignition::gazebo::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
    <plugin filename="libignition-gazebo-imu-system.so" name="ignition::gazebo::systems::Imu"/>
'''
assert 'ignition::gazebo::systems::Sensors' not in s
i = s.index('<plugin filename="libignition-gazebo-physics-system.so"')
s = s[:i] + extra.lstrip() + '    ' + s[i:]
open(os.path.join(os.path.dirname(os.path.abspath(__file__)), 'office_limo.world'), 'w').write(s)
print('wrote office_limo.world', len(s))
