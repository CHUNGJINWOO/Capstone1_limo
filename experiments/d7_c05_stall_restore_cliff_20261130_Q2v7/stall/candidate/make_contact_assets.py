#!/usr/bin/env python3
"""접촉을 '직접 측정'하기 위한 시뮬 자료 사본 생성기: 로봇 모델에 접촉 센서를, 월드에 접촉 시스템 플러그인을 **추가만** 한다.

왜: z1 분석의 접촉은 참값 자세와 SDF 형상으로 계산한 추정이었다. Gazebo 접촉 센서는 물리 엔진이 실제로 접촉을 보고한 사건이다.
바꾸지 않는 것: 질량·관성·충돌 형상·마찰·센서(LiDAR·depth·IMU)·구동 플러그인. 원본 파일은 읽기만 하며, 출력이 이미 있으면 실패한다.
토픽: /limo/contacts (ignition.msgs.Contacts) — 지면과의 접촉도 함께 오므로 분석에서 ground_plane을 제외한다.
사용: make_contact_assets.py <model.sdf> <world.sdf> <출력 model.sdf> <출력 world.sdf>
"""
import re
import sys
from pathlib import Path

TOPIC = '/limo/contacts'
PLUGIN = '    <plugin filename="libignition-gazebo-contact-system.so" name="ignition::gazebo::systems::Contact"/>\n'


def add_sensors(model: str):
    """각 <link> 안의 충돌 형상마다 접촉 센서 1개를 그 link의 닫는 태그 앞에 넣는다."""
    names = []

    def per_link(match):
        body = match.group(0)
        sensors = ''
        for name in re.findall(r'<collision name="([^"]+)"', body):
            names.append(name)
            sensors += ('      <sensor name="contact_%s" type="contact"><always_on>1</always_on><update_rate>50</update_rate>'
                        '<contact><collision>%s</collision><topic>%s</topic></contact></sensor>\n' % (name, name, TOPIC))
        return body[:body.rindex('</link>')] + sensors + body[body.rindex('</link>'):] if sensors else body

    out = re.sub(r'<link name=.*?</link>', per_link, model, flags=re.S)
    if not names:
        raise ValueError('충돌 형상을 찾지 못했다')
    return out, names


def add_plugin(world: str) -> str:
    if 'gazebo::systems::Contact"' in world:
        raise ValueError('접촉 플러그인이 이미 있다')
    marker = re.search(r'^[ \t]*<plugin filename="libignition-gazebo-physics-system.so"[^\n]*\n', world, flags=re.M)
    if not marker:
        raise ValueError('physics 플러그인 줄을 찾지 못했다')
    return world[:marker.end()] + PLUGIN + world[marker.end():]


def main():
    model_in, world_in, model_out, world_out = map(Path, sys.argv[1:5])
    model, names = add_sensors(model_in.read_text())
    world = add_plugin(world_in.read_text())
    for path, text in ((model_out, model), (world_out, world)):
        path.parent.mkdir(parents=True, exist_ok=True)
        with open(path, 'x') as f:
            f.write(text)
    print('contact sensors: %s' % ' '.join(names))


if __name__ == '__main__':
    main()
