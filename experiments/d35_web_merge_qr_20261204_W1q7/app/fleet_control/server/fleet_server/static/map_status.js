'use strict';
/* 지도 화면의 '지금 무엇을 보고 있는가'를 하나로 정한다(2026-12-04, 12-03 휴대폰 관제 개선). 표시 전용이다.
   학습 메모
   - 자동 맵핑 중에는 저장 지도가 아직 없으므로 map=NONE · verified=false 가 정상 단계다. '버전 불일치'로 경고하지 않는다.
   - 저장 지도 NAV 는 지도 ID 일치 · 검증(VERIFIED) · 위치 확정을 각각 본다.
   - 이 파일은 Safety Gate·주행 허용 판정을 만들거나 바꾸지 않는다. 그 표시는 상단 상태 줄이 서버 증거로 따로 낸다. */
(function (root, factory) {
  const api = factory();
  if (typeof module === 'object' && module.exports) module.exports = api;
  root.MapStatus = api;
})(typeof globalThis !== 'undefined' ? globalThis : this, function () {
  const MAPPING_ACTIVE = ['STARTING', 'MAPPING', 'PAUSING', 'PAUSED', 'SAVING', 'STOPPING', 'RESETTING'];
  const MAPPING_TEXT = { STARTING: '시작 중', MAPPING: '진행 중', PAUSING: '일시정지 중', PAUSED: '일시정지', SAVING: '저장 중', STOPPING: '종료 중', RESETTING: '초기화 중' };
  const out = (key, tone, label, summary) => ({ key, tone, label, summary });

  /** input: { disconnected, robot, mappingState, preview } → { key, tone: ok|info|warn|bad, label, summary } */
  function describe(input) {
    const { disconnected, robot, mappingState, preview } = input || {};
    if (disconnected) return out('comm', 'bad', '통신 장애', '서버와 연결이 끊겼습니다. 지도와 로봇 상태는 마지막으로 받은 값입니다.');
    if (preview) {
      const st = preview.error ? '불러오기 오류' : preview.loading ? '불러오는 중' : (preview.verification_status || 'UNKNOWN');
      return out('saved', preview.error || preview.verification_status === 'REJECTED' ? 'bad' : 'warn', '저장 지도 열람',
        `로봇 탑재 지도가 아닙니다(${st}). 목표 지정·전송은 차단됩니다.`);
    }
    if (!robot) return out('none', 'info', '로봇 미선택', '표시할 로봇 지도가 없습니다.');
    if (robot.online !== true) return out('offline', 'bad', '로봇 오프라인', '로봇이 연결돼 있지 않습니다. 지도가 보이면 과거 자료입니다.');
    if (!(Number.isFinite(robot.state_age_s) && robot.state_age_s >= 0 && robot.state_age_s <= 2))
      return out('stale', 'bad', '통신 지연', '로봇 상태가 2초 넘게 갱신되지 않았습니다. 지도는 과거 자료일 수 있습니다.');
    const s = robot.state || {};
    if (MAPPING_ACTIVE.includes(mappingState))
      return out('mapping', 'info', '실시간 자동 맵핑 · ' + MAPPING_TEXT[mappingState],
        '만드는 중인 지도입니다. 저장 지도 검증·위치 확정 단계가 아닙니다. 주행 허용과 Safety Gate는 상단 상태를 따릅니다.');
    if (mappingState === 'UNKNOWN') return out('mapping_unknown', 'bad', '맵핑 상태 미확인', '맵핑 결과를 확인할 수 없습니다(UNKNOWN). 현장 확인이 필요합니다.');
    if (mappingState === 'FAILED') return out('mapping_failed', 'bad', '맵핑 실패', '맵핑 패널의 실패 사유를 확인하세요.');
    const mapId = s.map_version_id || null, locId = s.localization_map_version_id || null;
    if (mapId || locId) {
      if (mapId && locId && mapId !== locId) return out('nav_mismatch', 'bad', '저장 지도 NAV · 지도 버전 불일치', `주행 지도 ${mapId} ≠ 위치 추정 지도 ${locId}`);
      const verified = s.map_verified === true, localized = s.localization_status === 'CONFIRMED' && !!mapId && locId === mapId;
      if (verified && localized) return out('nav', 'ok', '저장 지도 NAV', `지도 ${mapId} · 검증·위치 확정 보고(주행 승인 아님)`);
      const miss = [];
      if (!verified) miss.push('지도 미검증');
      if (!localized) miss.push('위치 미확정');
      return out('nav_unready', 'warn', '저장 지도 NAV · ' + miss.join(' · '), `지도 ${mapId || '미적재'} · Localization ${s.localization_status || 'UNKNOWN'}`);
    }
    if (robot.map_meta) return out('live', 'info', '실시간 지도 표시', '로봇이 보내는 지도입니다. 저장 지도는 적재돼 있지 않습니다.');
    return out('no_map', 'warn', '지도 없음', '로봇이 아직 지도를 보내지 않았습니다.');
  }

  /** 지도 아래 작은 표지(mapinfo)에 붙일 경고. 맵핑 중에는 '버전 불일치/미검증'을 붙이지 않는다. */
  function flags(input) {
    const d = describe(Object.assign({}, input, { preview: null }));
    const list = [];
    if (input.robot && input.robot.online !== true) list.push('OFFLINE 과거');
    if (input.robot?.state?.map?.status === 'STALE') list.push('STALE');
    if (d.key === 'stale') list.push('상태 지연');
    if (d.key === 'nav_mismatch') list.push('지도 버전 불일치');
    if (d.key === 'nav_unready') list.push('NAV 조건 미충족');
    if (d.key === 'mapping') list.push('맵핑 중(저장 전)');
    if (d.key === 'mapping_unknown') list.push('맵핑 UNKNOWN');
    return list;
  }

  /** 상세 표에서 지도·위치 ID가 없을 때의 설명(원시 값은 그대로 두고 뜻만 덧붙인다). */
  function noneNote(mappingState, id) {
    if (id) return id;
    return MAPPING_ACTIVE.includes(mappingState) ? 'NONE(맵핑 중 · 저장 전)' : 'NONE(저장 지도 미적재)';
  }

  return { describe, flags, noneNote, MAPPING_ACTIVE };
});
