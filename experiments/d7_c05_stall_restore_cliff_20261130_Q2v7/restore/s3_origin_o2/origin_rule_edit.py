"""o2와 r3 core에 같은 원점 규칙을 적용하는 편집 도구(내 작업 사본에만 사용)."""
import sys
from pathlib import Path

NEW_RULE = '''ORIGIN_ROUNDING_LIMIT_M = 100.0   # 3자리 반올림 값을 인정하는 관측 원점 절댓값 상한. 100 m 이상은 최대 0.5 m까지 어긋난다


def origin_matches(saved: float, observed: float) -> bool:
    """YAML의 원점 값이 관측한 /map 원점을 map_saver가 저장한 것과 같은가.

    nav2 map_saver는 YAML 원점을 **유효숫자 3자리**로 쓴다(yaml-cpp Precision(3)). 원점 절댓값이 10 m 이상이면 최대 5 cm
    어긋난다(11-30 s3 기록: -16.5315 → -16.5). 0.01 m 이내(기존 조건)이거나, 관측 원점 절댓값이 100 m 미만이면서 저장기의
    반올림 결과와 정확히 같은 값만 인정한다(허용 오차를 넓히지 않는다). 100 m 이상은 반올림 오차가 칸 여러 개라 거부한다.
    저장된 지도를 map_server로 불러오면 YAML의 반올림 값이 쓰이므로, 이 검사의 통과는 지도 정확도·주행 가능성의 확인이 아니다."""
    if abs(saved - observed) < 0.01:
        return True
    return abs(observed) < ORIGIN_ROUNDING_LIMIT_M and abs(saved - float('%.3g' % observed)) < 1e-9
'''

NEW_VERIFY = '''    def same_content(g):
        return classes.shape == (g.height, g.width) and abs(res - g.resolution) < 1e-6 and np.array_equal(classes, g.classes())

    matches = [g for g in candidates if same_content(g)
               and origin_matches(origin[0], g.origin[0]) and origin_matches(origin[1], g.origin[1])]
    if not matches:
        raise CheckpointError('RASTER_MISMATCH', 'saved map matches none of %d observed /map versions' % len(candidates))
    # 반올림으로만 일치하는 후보가 끼어 있고 원점이 서로 다른 후보가 둘 이상이면, YAML만으로는 어느 /map을 저장했는지 알 수 없다.
    # 최신 것을 고르면 manifest에 다른 지도의 원점이 기록될 수 있으므로 거부한다(다음 주기에 다시 저장).
    rounded_only = any(abs(origin[i] - g.origin[i]) >= 0.01 for g in matches for i in (0, 1))
    if rounded_only and len({(round(g.origin[0], 6), round(g.origin[1], 6)) for g in matches}) > 1:
        raise CheckpointError('RASTER_ORIGIN_AMBIGUOUS', 'rounded YAML origin matches %d different /map origins' % len(matches))
    return matches[-1]                                                         # 최신 버전
'''


def main(path):
    p = Path(path)
    t = p.read_text()
    # 1) 원점 규칙
    if 'def origin_matches(' in t:                       # r2 작업본: 기존 함수 교체
        a = t.index('def origin_matches(')
        b = t.index('def verify_raster(')
        t = t[:a] + NEW_RULE.split('\n\n\n', 1)[1] + '\n\n' + t[b:]
        t = t.replace('def origin_matches(', NEW_RULE.split('\n\n\n', 1)[0] + '\n\n\ndef origin_matches(', 1)
    else:                                                # V3e 원본: 함수 추가
        marker = 'def verify_raster(directory: Path, candidates: List[Grid]) -> Grid:'
        assert t.count(marker) == 1
        t = t.replace(marker, NEW_RULE + '\n\n' + marker)
    # 2) 후보 선택
    start = t.index('def verify_raster(')
    loop = t.index('    for g in reversed(candidates):', start)
    end = t.index("    raise CheckpointError('RASTER_MISMATCH', 'saved map matches none of %d observed /map versions' % len(candidates))\n", loop)
    end += len("    raise CheckpointError('RASTER_MISMATCH', 'saved map matches none of %d observed /map versions' % len(candidates))\n")
    t = t[:loop] + NEW_VERIFY + t[end:]
    p.write_text(t)


if __name__ == '__main__':
    main(sys.argv[1])
