"""지도 화면 녹화 결과에서 보고용 파일만 새 폴더로 복사한다 — 인증 정보·브라우저 프로필이 섞이지 않게. (claude-02, 2026-11-26)

무엇: record_web_ui_virtual.py의 출력 폴더(frames/frame_*.png, web_ui_recording.webp, .chrome_profile/ …)에서
      **PNG 프레임과 WebP만** 복사한다. `.chrome_profile`(localStorage에 토큰이 남을 수 있음)·기타 파일은 복사하지 않는다.
왜: 녹화 도구는 토큰을 로그인 입력칸에 주입하고 브라우저 프로필을 출력 폴더 안에 만든다. 결과를 공유·보고할 때 그 폴더 전체가
    나가면 안 된다. 로그인 직후 몇 장은 입력 화면이 찍힐 수 있으므로 --skip-first로 앞 프레임을 뺀다(사람이 첫 프레임을 눈으로 확인할 것).
한계: 이 도구는 PNG 내부 글자를 읽지 않는다(토큰이 화면에 보였는지는 판정 못 한다). 원본 폴더는 바꾸지 않는다.
사용: python3 package_recording.py <녹화폴더> <새 출력폴더> [--skip-first N]   (출력 폴더는 새 폴더여야 함)
"""
import hashlib, json, os, shutil, sys
from pathlib import Path


def main(src, dst, skip):
    src, dst = Path(src), Path(dst)
    if dst.exists():
        raise SystemExit(f'out dir exists (no overwrite): {dst}')
    frames = sorted((src / 'frames').glob('frame_*.png'))[skip:]
    webp = src / 'web_ui_recording.webp'
    if not frames:
        raise SystemExit('no frames to package')
    (dst / 'frames').mkdir(parents=True)
    rows = []
    for f in frames:
        shutil.copy2(f, dst / 'frames' / f.name); rows.append(f'frames/{f.name}')
    if webp.is_file():
        shutil.copy2(webp, dst / webp.name); rows.append(webp.name)
    excluded = sorted(p.name for p in src.iterdir() if p.name not in ('frames', webp.name))
    man = {'source': str(src), 'skipped_first_frames': skip, 'copied': len(rows), 'excluded_top_level': excluded,
           'sha256': {r: hashlib.sha256((dst / r).read_bytes()).hexdigest() for r in rows},
           'note': 'WebP는 원본 전체 프레임으로 만든 것이라 skip 이전 프레임을 포함할 수 있음 — 공유 전 직접 확인'}
    (dst / 'MANIFEST.json').write_text(json.dumps(man, indent=1, ensure_ascii=False))
    print(json.dumps({k: man[k] for k in ('copied', 'excluded_top_level', 'skipped_first_frames')}, ensure_ascii=False))


if __name__ == '__main__':
    a = sys.argv[1:]
    skip = int(a[a.index('--skip-first') + 1]) if '--skip-first' in a else 0
    pos = [x for i, x in enumerate(a) if not x.startswith('--') and (i == 0 or a[i - 1] != '--skip-first')]
    if len(pos) != 2:
        raise SystemExit(__doc__)
    main(pos[0], pos[1], skip)
