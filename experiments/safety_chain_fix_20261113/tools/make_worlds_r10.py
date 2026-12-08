#!/usr/bin/env python3
"""make_worlds_r10.py - SIM_ONLY residual-risk worlds (2026-11-17). Sources are READ ONLY:
experiments/cliff_gazebo_20261117_P4d8/scenario_edge.world (other agent) and experiments/office_limo_sim_20261113/office_limo.world.
  gap.world    : the 30 cm platform split by a 0.15 m wide full-depth gap: A x[8.54,10.24], gap [10.24,10.39], B [10.39,11.89] (y -7.98..-5.98)
  person.world : flat office + a person-sized cylinder (r 0.25, h 1.7) at world (12.09, -6.98)
  wall.world   : flat office + a wall box (0.1 x 2.0 x 1.0) whose near face is at world x 12.04
Each insertion must match exactly once."""
import os
HERE = os.path.dirname(os.path.abspath(__file__)); WS = os.path.dirname(HERE); EXP = os.path.dirname(WS); OUT = os.path.join(WS, 'office', 'worlds_r10')
edge = open(os.path.join(EXP, 'cliff_gazebo_20261117_P4d8', 'scenario_edge.world')).read()
office = open(os.path.join(EXP, 'office_limo_sim_20261113', 'office_limo.world')).read()
def box(name, x, y, z, sx, sy, sz):
    return (f'<model name="{name}"><static>true</static><pose>{x} {y} {z} 0 0 0</pose><link name="link"><collision name="collision"><geometry><box><size>{sx} {sy} {sz}</size></box></geometry></collision>'
            f'<visual name="visual"><geometry><box><size>{sx} {sy} {sz}</size></box></geometry><material><ambient>0.45 0.45 0.45 1</ambient><diffuse>0.45 0.45 0.45 1</diffuse></material></visual></link></model>')
old = box('cliff_test_platform', 9.64, -6.98, 0.15, 2.2, 2.0, 0.3)
assert edge.count(old) == 1, edge.count(old)
gap = edge.replace(old, box('r10_platform_a', 9.39, -6.98, 0.15, 1.7, 2.0, 0.3) + box('r10_platform_b', 11.14, -6.98, 0.15, 1.5, 2.0, 0.3))
open(os.path.join(OUT, 'gap.world'), 'w').write(gap)
assert office.count('</world>') == 1
cyl = ('<model name="r10_person"><static>true</static><pose>12.09 -6.98 0.85 0 0 0</pose><link name="link"><collision name="collision"><geometry><cylinder><radius>0.25</radius><length>1.7</length></cylinder></geometry></collision>'
       '<visual name="visual"><geometry><cylinder><radius>0.25</radius><length>1.7</length></cylinder></geometry></visual></link></model>')
open(os.path.join(OUT, 'person.world'), 'w').write(office.replace('</world>', cyl + '</world>'))
open(os.path.join(OUT, 'wall.world'), 'w').write(office.replace('</world>', box('r10_wall', 12.09, -6.98, 0.5, 0.1, 2.0, 1.0) + '</world>'))
print(sorted(os.listdir(OUT)))
