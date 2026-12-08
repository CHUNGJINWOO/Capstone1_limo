#!/usr/bin/env python3
"""[2026-12-04] 서버 PC 에서 운영자가 '실측 근거를 남기고' 저장 지도를 검증 처리한다. 웹 API 는 열지 않는다(기존 정책: verify 미노출).

사용:
  verify_map.py <data_dir> list
  verify_map.py <data_dir> render <map_version_id> <새 PNG 경로>          # 1 m 격자 그림. 지도상의 길이를 읽는다
  verify_map.py <data_dir> verify <map_version_id> --by 이름 --measure 앞뒤벽:지도m:실측m --measure 좌우벽:지도m:실측m --layout-matches

학습 메모: VERIFIED 는 '버튼을 눌렀다'가 아니라 '실제 공간과 대조했다'는 뜻이어야 한다. 그래서 서로 다른 두 곳 이상의
실측과 지도 길이를 요구하고, 차이가 허용치를 넘으면 거절한다. 판정 자체는 기존 MapRegistry.verify_map_version(무결성 검사 포함)이 한다.
"""
import argparse
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / 'server'))
from fleet_server.map_registry import MapRegistry, parse_pgm_p5      # noqa: E402

TOLERANCE_M = 0.15          # 벽 사이 거리 허용 오차(격자 0.05 m 와 줄자 오차를 감안)
MIN_LENGTH_M = 1.0          # 너무 짧은 길이는 대조 근거가 되지 않는다


def measurement(text):
    parts = text.rsplit(':', 2)
    if len(parts) != 3 or not parts[0].strip():
        raise argparse.ArgumentTypeError('이름:지도길이m:실측길이m')
    try:
        shown, real = float(parts[1]), float(parts[2])
    except ValueError:
        raise argparse.ArgumentTypeError('길이는 숫자(m)')
    if not (MIN_LENGTH_M <= shown < 500 and MIN_LENGTH_M <= real < 500):
        raise argparse.ArgumentTypeError(f'길이는 {MIN_LENGTH_M} m 이상의 유한한 값')
    return {'name': parts[0].strip()[:60], 'map_m': shown, 'real_m': real, 'error_m': round(abs(shown - real), 3)}


def check(measures, layout_matches):
    """근거가 부족하면 사유를 돌려준다."""
    if not layout_matches:
        return '--layout-matches 필요: 벽·문·고정 장애물 배치를 실제 공간과 눈으로 대조해야 한다'
    if len({m['name'] for m in measures}) < 2:
        return '이름이 다른 실측이 2개 이상 필요(가능하면 서로 직각인 방향)'
    bad = [m for m in measures if m['error_m'] > TOLERANCE_M]
    if bad:
        return f'허용 오차 {TOLERANCE_M} m 초과: ' + ', '.join(f"{m['name']} {m['error_m']} m" for m in bad)
    return None


def open_registry(data):
    if not (data / 'map_registry.db').is_file():
        sys.exit(f'map_registry.db 가 없다: {data}')
    return MapRegistry(str(data / 'map_registry.db'), str(data / 'map_store'))


def render(reg, mvid, out):
    """PGM 을 4배 확대해 1 m 격자와 지도 좌표를 적은 그림으로 저장한다(읽기 전용)."""
    from PIL import Image, ImageDraw
    row = reg.one('SELECT resolution, origin_x, origin_y FROM map_versions WHERE map_version_id=?', (mvid,))
    meta = reg.get_map_version(mvid)
    parsed = parse_pgm_p5(reg.read_bundle_file(mvid, 'map.pgm'))
    width, height = parsed['width'], parsed['height']
    res = (row or {}).get('resolution') or meta.get('resolution')
    ox = (row or {}).get('origin_x') if row and row.get('origin_x') is not None else meta['origin'][0]
    oy = (row or {}).get('origin_y') if row and row.get('origin_y') is not None else meta['origin'][1]
    scale = 4
    img = Image.frombytes('L', (width, height), bytes(parsed['canonical_bytes'][-width * height:])).resize((width * scale, height * scale), Image.NEAREST).convert('RGB')
    draw = ImageDraw.Draw(img)
    for axis, origin, cells in (('x', ox, width), ('y', oy, height)):
        k = int(origin) - 1
        while k <= origin + cells * res:
            p = (k - origin) / res * scale
            if 0 <= p < cells * scale:
                if axis == 'x':
                    draw.line([(p, 0), (p, height * scale)], fill=(90, 160, 255), width=1); draw.text((p + 2, 2), f'x={k}', fill=(0, 60, 200))
                else:
                    q = height * scale - p
                    draw.line([(0, q), (width * scale, q)], fill=(90, 160, 255), width=1); draw.text((2, q - 12), f'y={k}', fill=(0, 60, 200))
            k += 1
    if Path(out).exists():
        sys.exit(f'이미 있음(덮어쓰지 않음): {out}')
    img.save(out)
    print(f'{out}  ({width}x{height} 칸, {res} m/칸, 격자 1 m)')


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('data_dir', type=Path)
    sub = ap.add_subparsers(dest='cmd', required=True)
    sub.add_parser('list')
    r = sub.add_parser('render'); r.add_argument('map_version_id'); r.add_argument('out')
    v = sub.add_parser('verify'); v.add_argument('map_version_id'); v.add_argument('--by', required=True)
    v.add_argument('--measure', action='append', type=measurement, default=[]); v.add_argument('--layout-matches', action='store_true')
    a = ap.parse_args(argv)
    reg = open_registry(a.data_dir)
    try:
        if a.cmd == 'list':
            for m in reg.q('SELECT map_version_id, floor_id, source_mode, verification_status FROM map_versions ORDER BY rowid'):
                print(m['floor_id'], m['verification_status'], m['source_mode'], m['map_version_id'])
        elif a.cmd == 'render':
            render(reg, a.map_version_id, a.out)
        else:
            why = check(a.measure, a.layout_matches)
            if why:
                sys.exit('검증 거절: ' + why)
            evidence = {'method': 'operator_tape_measure', 'tolerance_m': TOLERANCE_M, 'measurements': a.measure, 'layout_matches': True}
            mv = reg.verify_map_version(a.map_version_id, status='VERIFIED', evidence=evidence, actor=a.by, actor_role='operator',
                                        reason='field inspection with tape measurements')
            print('VERIFIED', mv.get('map_version_id'))
    finally:
        reg.close()


if __name__ == '__main__':
    main()
