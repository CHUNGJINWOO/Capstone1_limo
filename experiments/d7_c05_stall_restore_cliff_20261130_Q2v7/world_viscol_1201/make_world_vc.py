#!/usr/bin/env python3
"""[Claude-05 12-01] 시험용 월드 사본 만들기: 가구의 **충돌 형상을 보이는(visual) 형상에 맞춘다**(사용자 요청). ROS·Gazebo 실행 없음.

[왜] 모의 LiDAR는 보이는 형상을 보는데 의자·책상의 충돌 형상은 훨씬 크다. 로봇이 LiDAR에 보이지 않는 부피에 닿는다
  (../harness_fix3_1201/HARNESS_FIX3_20261201.md §0, ../furniture_contact_1201/).
[바꾸는 것] 아래 모델마다 `<이름>_vc` 모델을 새로 만들어 collision의 mesh를 **같은 모델의 visual mesh**로 바꾸고, 월드 사본에서
  include의 uri만 새 모델로 바꾼다. 원본 월드·모델·mesh 파일은 읽기만 한다. mesh는 복사하지 않고 원본을 model://로 가리킨다.
[바꾸지 않는 것] 자세·이름·visual·벽·바닥·문, 보이는 형상과 충돌 형상이 이미 같은 모델(BigCubicle·Drawer·WhiteCabinet·Coke).
[주의] 시험 전용이다. 이 월드의 결과는 원래 월드의 결과와 직접 비교할 수 없다. 상세 mesh 충돌의 물리 동작은 Gazebo에서
  확인해야 한다. 모델 원본은 rmf_demos의 자산(각 폴더의 LICENSE, 예: CC BY 4.0)이며 model.sdf를 고친 것이다.
사용: python3 -s -B make_world_vc.py <새 출력 폴더>"""
import hashlib
import json
import os
import re
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

CHANGE = ('AdjTable', 'ConfTable', 'Fridge', 'OfficeChairBlack', 'OfficeChairBlue', 'OfficeChairGrey', 'RecTable',
          'SmallCubicle', 'SquareShelf')
SUFFIX = '_vc'
WORLD_OUT = 'office_limo_viscol.world'


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def model_sdf(source_text, name):
    """원본 model.sdf에서 collision의 mesh uri를 visual의 mesh uri로 바꾸고 모델 이름에 접미사를 붙인다. 구성이 예상과 다르면 거부."""
    root = ET.fromstring(source_text)
    model = root.find('model')
    if len(root.findall('model')) != 1 or model is None:
        raise ValueError('%s: model이 하나가 아니다' % name)
    changed = 0
    for link in model.findall('link'):
        visuals, collisions = link.findall('visual'), link.findall('collision')
        if not collisions and not visuals:
            continue
        if len(visuals) != 1 or len(collisions) != 1:
            raise ValueError('%s: visual·collision이 하나씩이 아니다' % name)
        v, c = visuals[0], collisions[0]
        vm, cm = v.find('geometry/mesh'), c.find('geometry/mesh')
        if vm is None or cm is None:
            raise ValueError('%s: mesh가 아니다' % name)
        for tag in ('pose',):
            if (v.findtext(tag) or '').split() != (c.findtext(tag) or '').split():
                raise ValueError('%s: visual과 collision의 자세가 다르다' % name)
        if (vm.findtext('scale') or '1 1 1').split() != (cm.findtext('scale') or '1 1 1').split():
            raise ValueError('%s: scale이 다르다' % name)
        if cm.find('submesh') is not None or vm.find('submesh') is not None:
            raise ValueError('%s: submesh 지정은 다루지 않는다' % name)
        cm.find('uri').text = vm.findtext('uri').strip()
        changed += 1
    if changed != 1:
        raise ValueError('%s: 바꾼 link가 1개가 아니다(%d)' % (name, changed))
    model.set('name', name + SUFFIX)
    return '<?xml version="1.0" ?>\n' + ET.tostring(root, encoding='unicode') + '\n'


def world_text(source_text):
    """include의 uri만 바꾼다. (새 글, 모델별 바꾼 수)"""
    counts = {n: 0 for n in CHANGE}

    def swap(match):
        name = match.group(2)
        if name not in counts:
            return match.group(0)
        counts[name] += 1
        return match.group(1) + name + SUFFIX + match.group(3)

    text = re.sub(r'(<uri>\s*model://)([A-Za-z0-9_]+)(\s*</uri>)', swap, source_text)
    if any(n == 0 for n in counts.values()):
        raise ValueError('월드에 없는 모델: %s' % [n for n, c in counts.items() if not c])
    return text, counts


def build(out, repo, home=None):
    out = Path(out)
    if out.exists():
        raise SystemExit('덮어쓰지 않는다: %s' % out)
    source = Path(repo) / 'experiments/office_limo_sim_20261113/office_limo.world'
    models = Path(home or os.path.expanduser('~/rmf_demos_humble')) / 'models'
    text, counts = world_text(source.read_text())
    prepared, sources = {}, {'world': {'path': str(source.relative_to(repo)), 'sha256': sha(source)}, 'models': {}}
    for name in CHANGE:
        sdf = models / name / 'model.sdf'
        prepared[name] = model_sdf(sdf.read_text(), name)
        meshes = sorted({u.strip() for u in re.findall(r'<uri>\s*model://([^<]+?)\s*</uri>', sdf.read_text())})
        sources['models'][name] = {'model_sdf_sha256': sha(sdf), 'mesh_sha256': {m: sha(models / m) for m in meshes},
                                   'instances': counts[name]}
    out.mkdir(parents=True)
    (out / WORLD_OUT).write_text(text)
    for name, body in prepared.items():
        folder = out / (name + SUFFIX)
        folder.mkdir()
        (folder / 'model.sdf').write_text(body)
        (folder / 'model.config').write_text(
            '<?xml version="1.0"?>\n<model>\n  <name>%s</name>\n  <version>1.0</version>\n  <sdf version="1.6">model.sdf</sdf>\n'
            '  <description>Test-only copy of rmf_demos model %s with collision geometry equal to its visual mesh.</description>\n'
            '</model>\n' % (name + SUFFIX, name))
    (out / 'SOURCES.json').write_text(json.dumps(sources, ensure_ascii=False, indent=1) + '\n')
    return counts


if __name__ == '__main__':
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    repository = next(p for p in Path(__file__).resolve().parents if (p / 'capstone_ws').is_dir())
    print(build(sys.argv[1], repository))
