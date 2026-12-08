#!/usr/bin/env python3
"""Numeric comparison (no ROS, no robot) of footprint models against the bundle's actual Nav2 costmap settings.
Rules: cell cost 254 lethal (obstacle cell), 253 inscribed (obstacle within the inscribed radius), else 252*exp(-k*(d-inscribed)) up to inflation_radius
(d = obstacle-to-robot-CENTRE distance). NavFn treats cost >= 253 as non-traversable."""
import math, re, os
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
txt = open(os.path.join(ROOT, 'src/limo_capstone/config/integrated_nav2_depth_slow_params.yaml')).read()
k = float(re.search(r'cost_scaling_factor:\s*([\d.]+)', txt).group(1)); res_m = 0.05
def cost(d, r_ins, r_inf): return 254 if d <= 0 else (253 if d <= r_ins else (int(252 * math.exp(-k * (d - r_ins))) if d <= r_inf else 0))
print(f'actual settings: cost_scaling_factor {k}, resolution {res_m} m, controller use_collision_detection false, planner NavfnPlanner (circle based)')
corner = math.hypot(0.163, 0.11)
print(f'\nREAL BODY (mesh + spec, tablet NOT included): front 0.161, rear 0.163, half-width 0.110, corner radius {corner:.3f} m')
print(f'A. body contact distance (obstacle point to robot centre): ahead 0.161 | sideways 0.110 | in-place rotation sweep {corner:.3f} m')
for name, r_ins, r_inf in (('old circle r=0.18 / inflation 0.28', 0.18, 0.28), ('current circle r=0.22 / inflation 0.40', 0.22, 0.40)):
    print(f'\nB. {name}\n   planner refuses (lethal/inscribed) d <= {r_ins:.2f}; margin over body: front {r_ins-0.161:+.3f}, side {r_ins-0.11:+.3f}, ROTATION {r_ins-corner:+.3f} m')
    for d in (r_ins, r_ins + 0.05, r_ins + 0.10, r_ins + 0.15, r_inf): print(f'   obstacle at {d:.2f} m -> cost {cost(d, r_ins, r_inf):3d}')
    print(f'   narrowest corridor NavFn accepts: > {2*r_ins:.2f} m (about {2*r_ins+res_m:.2f} m with cell rounding); body width 0.22 m')
print('\nC. Polygon footprint (assumed body + 0.03 pad: x -0.193..0.191, y +-0.14)')
ins, circ_r = 0.14, math.hypot(0.193, 0.14)
print(f'   inscribed radius {ins:.2f} m, circumscribed radius {circ_r:.3f} m. NavFn ignores the polygon shape: using it would lower the planner-refuse radius to {ins:.2f} m,')
print(f'   i.e. corridors > {2*ins:.2f} m would be planned while the {circ_r:.3f} m corner radius collides when rotating => needs a footprint-aware planner/controller.')
print('   => circle 0.22 stays as the conservative proxy (not reduced). A smaller planner radius needs separate approval.')
