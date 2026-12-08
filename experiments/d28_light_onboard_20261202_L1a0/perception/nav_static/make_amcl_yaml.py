#!/usr/bin/env python3
"""AMCL 매개변수 파일 생성(nav_static_test.launch.py의 AMCL 값). 사용: make_amcl_yaml.py <출력 yaml>"""
import sys
from pathlib import Path

import yaml

sys.path.insert(0, str(Path(__file__).resolve().parent))
from importlib.machinery import SourceFileLoader

mod = SourceFileLoader('nsl', str(Path(__file__).resolve().parent / 'nav_static_test.launch.py')).load_module()
Path(sys.argv[1]).write_text(yaml.safe_dump({'amcl': {'ros__parameters': dict(mod.AMCL, use_sim_time=False)}}))
