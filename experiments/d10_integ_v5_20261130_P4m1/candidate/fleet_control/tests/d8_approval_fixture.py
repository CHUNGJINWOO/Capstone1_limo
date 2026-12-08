"""[D8 시험 전용] 합성 평가 정책·근거와 게이트 확인 대체. 제품 코드는 가져오지 않는다. 여기의 승인은 실제 지도 승인이 아니다."""
import base64
import hashlib
import tempfile
import threading
import uuid
from pathlib import Path
from types import SimpleNamespace

from fleet_server import map_approval
from fleet_server.map_registry import MapRegistry

RAW = b'unit synthetic evidence'
POLICY = SimpleNamespace(policy_id='unit-synthetic', sha256=hashlib.sha256(b'unit-synthetic/1').hexdigest(),
                         evaluate=lambda identity, scope, items: ('PASS', []))


def item(data=RAW, used_for_mapping=False, **over):
    return dict({'kind': 'unit', 'sha256': hashlib.sha256(data).hexdigest(), 'data_b64': base64.b64encode(data).decode('ascii'),
                 'used_for_mapping': used_for_mapping}, **over)


def evaluation_body(**over):
    return dict({'policy_id': POLICY.policy_id, 'scope': 'SIMULATION', 'items': [item()], 'request_id': uuid.uuid4().hex}, **over)


def approval_body(evaluation_id, **over):
    return dict({'evaluation_id': evaluation_id, 'reason': 'unit', 'request_id': uuid.uuid4().hex}, **over)


def enable(reg, policy=POLICY):
    reg.approval_policies = {policy.policy_id: policy}


def prove(reg, mvid):
    """합성 정책으로 평가·검토 승인한 상태를 만든다(임시 DB)."""
    enable(reg)
    result = map_approval.request_evaluation(reg, mvid, 'unit-admin', evaluation_body())
    map_approval.approve(reg, mvid, 'unit-admin', approval_body(result['evaluation_id']))


def allow_gate_permit(fleet):
    """게이트의 지도 승인 확인 기능이 있다고 가정한다(제품에는 없다)."""
    fleet.gate_map_permit_problem = lambda robot_id: None


# ---- 옛 단일 구성 시험의 정상 전제 -------------------------------------------------------------------------------------
LEGACY_MAP_NAMES = ('map1', 'm', 'map-v1', 'map-v5')    # 저장소 없이 쓰이던 시험의 지도 이름
_shared = None


def _synthetic_map():
    """프로세스당 하나: 임시 Registry에 등록하고 합성 근거로 승인한 지도."""
    global _shared
    if _shared is None:
        folder = tempfile.TemporaryDirectory(prefix='d8_synthetic_map_')
        root = Path(folder.name)
        reg = MapRegistry(str(root / 'registry.db'), str(root / 'store'))
        reg.create_facility('fac', 'Unit', actor='unit'); reg.create_building('bld', 'fac', 'B', actor='unit')
        reg.create_floor('fl1', 'bld', '1F', actor='unit')
        yaml = (b'image: map.pgm\nmode: trinary\nresolution: 0.05\norigin: [-1.0, -1.0, 0.0]\nnegate: 0\n'
                b'occupied_thresh: 0.65\nfree_thresh: 0.196\n')
        made = reg.register_map_bundle(floor_id='fl1', label='synthetic', yaml_bytes=yaml, pgm_bytes=b'P5\n40 40\n255\n' + bytes([254]) * 1600,
                                       actor='unit', actor_role='operator')['map_version']
        mvid = made['map_version_id']
        reg.verify_map_version(mvid, status='VERIFIED', evidence={'method': 'unit'}, actor='unit', actor_role='admin', reason='unit')
        prove(reg, mvid)
        _shared = (folder, reg, mvid, reg.one('SELECT pgm_sha256 FROM map_versions WHERE map_version_id=?', (mvid,))['pgm_sha256'])
    return _shared


def attach_single_config(fleet):
    """[시험 전용] 이 Fleet 객체 하나에 '승인된 저장 지도를 불러온 시뮬레이션'이라는 전제를 만든다.

    제품의 판정 코드(saved_map_driving_problem·loaded_map_problem·proof_problem)는 그대로 실행한다. 바꾸는 것은 시험 전용
    세 가지다: 옛 시험의 지도 이름을 합성 지도의 별명으로, 환경을 시뮬레이션으로, 그 지도의 불러오기 기록을 지도 검사에서만
    보이게(목표 검사 등 다른 코드는 기록이 없는 그대로). fleet.d8_detach()로 되돌린다. 설정값·환경변수는 없다."""
    _, reg, mvid, pgm_sha = _synthetic_map()
    cls, local = type(fleet), threading.local()

    def alias(name):
        return mvid if name in LEGACY_MAP_NAMES else name

    def nav_load(robot_id):
        record = cls._nav_load(fleet, robot_id)
        return record if record is not None else getattr(local, 'loaded', None)

    def loaded_map_problem(robot_id, name):
        local.loaded = {'map_version_id': alias(name), 'pgm_sha256': pgm_sha}
        try:
            return cls.loaded_map_problem(fleet, robot_id, alias(name))
        finally:
            local.loaded = None

    overrides = {'single_config_is_real': lambda robot: False,
                 '_map_row': lambda name: cls._map_row(fleet, alias(name)),
                 '_map_quarantined': lambda name: cls._map_quarantined(fleet, alias(name)),
                 '_map_integrity_ok': lambda name: cls._map_integrity_ok(fleet, alias(name)),
                 'map_proof_problem': lambda name, scope=None: cls.map_proof_problem(fleet, alias(name), scope),
                 '_nav_load': nav_load, 'loaded_map_problem': loaded_map_problem}
    fleet.map_registry = reg
    for name, value in overrides.items():
        setattr(fleet, name, value)

    def detach():
        for name in list(overrides) + ['d8_detach']:
            fleet.__dict__.pop(name, None)
        fleet._map_registry, fleet._map_registry_attached = None, False
    fleet.d8_detach = detach
    return fleet
