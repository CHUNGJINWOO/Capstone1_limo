"""정확히 한 번 나타나는 구절만 바꾸는 편집 도구. 사용: from sub import sub; sub(path, [(old, new), ...])"""
from pathlib import Path


def sub(path, pairs):
    p = Path(path)
    text = p.read_text()
    for old, new in pairs:
        n = text.count(old)
        assert n == 1, f'{path}: expected 1 match, found {n}: {old[:90]!r}'
        text = text.replace(old, new)
    p.write_text(text)
