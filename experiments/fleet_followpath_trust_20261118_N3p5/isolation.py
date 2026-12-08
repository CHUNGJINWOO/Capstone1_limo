"""Isolation guard copied from terminal_race_20261117_T5a1/sim_adapter.py (require_isolation only). NO functional override: production Agent/Server code runs unmodified by the test."""
import copy
import os
import socket


def require_isolation():
    if (os.environ.get('CAPSTONE_PRIVATE_ROS_TEST') != '1'
        or os.environ.get('CAPSTONE_GAZEBO_SIM') != '1'
        or os.environ.get('ROS_LOCALHOST_ONLY') != '1'
        or os.environ.get('ROS_DOMAIN_ID') in (None, '', '0')
        or {name for _, name in socket.if_nameindex()} != {'lo'}
        or os.path.exists('/dev/serial')
        or any(os.path.exists('/dev/' + n) for n in ('ttyUSB0', 'ttyACM0', 'limo'))):
        raise RuntimeError('SIM_ONLY requires isolated loopback and masked motor devices')
    # The runner mounts a private tmpfs over /dev; marker is created there only.
    if not os.path.isfile('/dev/capstone_sim_masked'):
        raise RuntimeError('SIM_ONLY requires the private /dev mask')
    with open('/proc/self/mountinfo', encoding='utf-8') as mounts:
        masked = any(len(line.split()) > 5 and line.split()[4] == '/dev' and ' - tmpfs ' in line for line in mounts)
    if not masked:
        raise RuntimeError('SIM_ONLY requires /dev on private tmpfs')


