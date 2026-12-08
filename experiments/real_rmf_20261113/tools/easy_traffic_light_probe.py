#!/usr/bin/env python3
"""Feasibility probe (isolated RMF domain, no robot, no Mission Manager): can Open-RMF 2.1.8 hold an OBSERVATION-ONLY participant that needs
no charging waypoint, no nav graph and no task API?  Uses Adapter.add_easy_traffic_light + update_idle_location. Prints what RMF publishes."""
import json, os, sys, threading, time, subprocess
import numpy as np
import rclpy
import rmf_adapter as adpt
import rmf_adapter.geometry as geometry
import rmf_adapter.vehicletraits as traits
os.environ.setdefault('ROS_DOMAIN_ID', '151'); os.environ.setdefault('ROS_LOCALHOST_ONLY', '1')
sch = subprocess.Popen(['bash', '-c', 'exec ros2 run rmf_traffic_ros2 rmf_traffic_schedule'], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True)
time.sleep(3)
adpt.init_rclcpp()
adapter = adpt.Adapter.make('limo_observer_probe')
vt = traits.VehicleTraits(linear=traits.Limits(0.15, 0.15), angular=traits.Limits(0.5, 0.5), profile=traits.Profile(geometry.make_final_convex_circle(0.25)))
vt.differential.reversible = False
got = {}
def on_handle(h): got['h'] = h
adapter.add_easy_traffic_light(on_handle, 'limo_observer_fleet', 'ROBOT_USER', vt, lambda: print('pause requested'), lambda: print('resume requested'))
adapter.start()
t0 = time.time()
while 'h' not in got and time.time() - t0 < 15: time.sleep(0.2)
print('participant handle created:', 'h' in got, f'({time.time() - t0:.1f}s)')
if 'h' in got:
    for i in range(10):
        got['h'].update_idle_location('real_map002', np.array([0.0 + 0.1 * i, 0.0, 0.0])); time.sleep(0.3)
    print('update_idle_location x10 accepted (no charger, no graph, no tasks)')
os.killpg(sch.pid, 15)
os._exit(0 if 'h' in got else 1)
