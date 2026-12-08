"""[D8] 게이트가 저장한 YAML의 image 이름(<이름>.pgm)을 번들 규칙(map.pgm)으로 맞춘다(원본 해시 기록)."""
import sys
from pathlib import Path

g = Path(sys.argv[1]) / 'server/fleet_server/distributed_gate.py'
text = g.read_text()


def sub(old, new):
    global text
    assert text.count(old) == 1, (text.count(old), old[:80])
    text = text.replace(old, new)


sub("""            try:
                prep = reg._prepare_web_upload(request, yaml_bytes, pgm_bytes, None, None, dict(checks), payload['operator'])""",
    """            try:
                # 게이트는 <이름>.yaml/<이름>.pgm으로 저장한다. 번들 규칙은 map.pgm이므로 image 줄만 바꾸고 원본 해시를 남긴다
                # (register_map_bundle_from_dir의 정규화와 같은 방식). 다른 파일을 가리키는 YAML은 받지 않는다.
                image = parse_ros_map_yaml(yaml_bytes, expected_image_name='')['image']
                if image not in (payload['name'] + '.pgm', 'map.pgm'):
                    raise ApiError(422, 'map_registry_rejected', 'map.yaml image %r is not the saved file' % image[:80])
                stored = re.sub(r'(?m)^(\\s*image\\s*:\\s*).*$', r'\\1map.pgm', yaml_bytes.decode('utf-8'), count=1).encode('utf-8')
                expected = {'yaml_sha256': hashlib.sha256(stored).hexdigest(), 'pgm_sha256': checks['pgm_sha256']}
                prep = reg._prepare_web_upload(request, stored, pgm_bytes, None, None, expected, payload['operator'])""")
sub("""                evidence = dict(prep['evidence'], method='distributed_save', command_id=c['command_id'], robot_id=robot_id,""",
    """                evidence = dict(prep['evidence'], method='distributed_save', command_id=c['command_id'], robot_id=robot_id,
                                gate_saved_sha256=checks, image_line_normalized_from=image,""")
sub("""        from .map_registry import MapRegistryError
        from .service import ApiError
        if not self.gate_enabled():
            raise ApiError(409, 'central_goal_gate_unavailable', 'Central 목표 게이트 연결이 꺼져 있습니다')
        reg = self.map_registry""", """        from .map_registry import MapRegistryError, parse_ros_map_yaml
        from .service import ApiError
        if not self.gate_enabled():
            raise ApiError(409, 'central_goal_gate_unavailable', 'Central 목표 게이트 연결이 꺼져 있습니다')
        reg = self.map_registry""")
g.write_text(text)
print('image normalization applied')
