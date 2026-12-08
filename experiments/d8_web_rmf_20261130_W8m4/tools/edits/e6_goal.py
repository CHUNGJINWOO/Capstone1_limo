"""[D8] 지도 클릭 목표: 결과 불명 뒤 같은 목표의 재전송은 같은 멱등 키, 차단 사유 설명."""
import sys
from pathlib import Path

S = Path(sys.argv[1]) / 'server/fleet_server/static'


def sub(name, old, new):
    p = S / name
    text = p.read_text()
    assert text.count(old) == 1, (name, text.count(old), old[:80])
    p.write_text(text.replace(old, new))


sub('state_helpers.js', """  return {
    GATE_FAULT_STATES,""", """  /** [D8] 목표 요청의 멱등 키. 응답을 확인하지 못한 요청과 **같은 내용**을 다시 보내면 같은 키를 쓴다(서버가 앞 임무를 돌려준다).
      확정 응답(2xx·4xx)을 받았거나 내용이 바뀌면 새 키다. 5xx·통신 실패는 처리 여부를 모른다. */
  function createGoalKeys(newId) {
    let pending = null;
    const signature = (b) => JSON.stringify([b.robot_id, b.goal && [b.goal.frame_id, b.goal.x, b.goal.y, b.goal.yaw_rad], b.note,
      b.map_id, b.map_version, b.lease_id, b.lease_epoch]);
    return {
      keyFor(body) { return pending && pending.sig === signature(body) ? pending.key : 'ui-' + newId(); },
      unanswered(body) { pending = { sig: signature(body), key: body.idempotency_key }; },
      answered() { pending = null; },
    };
  }

  return {
    createGoalKeys,
    GATE_FAULT_STATES,""")
sub('app.js', """      map_version: ref?.map_version ?? shown?.map_version ?? robotObj?.distributed?.map_version ?? null,
      idempotency_key: 'ui-' + uuid(),
    };
    try {
      const r = await api('/missions', { method: 'POST', body: JSON.stringify(body) });
      if (!r.ok) {
        const j = await r.json().catch(() => ({}));
        $('merr').textContent = (j.error && j.error.message) || `오류 ${r.status}`;
      } else {""", """      map_version: ref?.map_version ?? shown?.map_version ?? robotObj?.distributed?.map_version ?? null,
    };
    body.idempotency_key = goalKeys.keyFor(body);
    try {
      const r = await api('/missions', { method: 'POST', body: JSON.stringify(body) });
      if (r.status < 500) goalKeys.answered(); else goalKeys.unanswered(body);
      if (!r.ok) {
        const j = await r.json().catch(() => ({}));
        const code = j.error && j.error.code;
        $('merr').textContent = r.status >= 500 ? `결과 불명(HTTP ${r.status}) · 임무 목록을 확인하세요. 같은 목표를 다시 보내면 중복 임무가 만들어지지 않습니다`
          : ((j.error && j.error.message) || `오류 ${r.status}`) + (code ? ` [${code}]` : '');
      } else {""")
sub('app.js', """    } catch (e) {
      $('merr').textContent = '임무 생성 요청 실패';
    }""", """    } catch (e) {
      goalKeys.unanswered(body);
      $('merr').textContent = '결과 불명(응답 없음) · 임무가 만들어졌을 수 있습니다. 임무 목록을 확인하세요. 자동으로 다시 보내지 않으며, 같은 목표를 다시 보내면 중복 임무가 만들어지지 않습니다';
    }""")
sub('app.js', """  function robotLeaseKey(rid) {""", """  const goalKeys = H.createGoalKeys(() => uuid());
  function robotLeaseKey(rid) {""")
sub('app.js', """        : [`서버 점검: ${(sv.reasons || []).join(', ') || '사유 미수신'}`];""",
    """        : [`서버 점검: ${(sv.reasons || []).map((c) => (window.DistributedOpsPanel ? window.DistributedOpsPanel.explainReason(c) : c)).join(', ') || '사유 미수신'}`];""")
sub('distributed_ops_panel.js', """    ['SAVED_MAP_', '선택한 저장 지도의 적용·위치 확인이 끝나지 않았습니다'],""", """    ['SAVED_MAP_UNVERIFIED', '검증되지 않은 지도입니다 · 위치추정 시험만 가능하며 주행은 검증(VERIFIED) 뒤에만 엽니다'],
    ['SAVED_MAP_MAP_UNVERIFIED', '검증되지 않은 지도입니다 · 위치추정 시험만 가능하며 주행은 검증(VERIFIED) 뒤에만 엽니다'],
    ['SAVED_MAP_REGISTRY_MAP_REVOKED', '검증이 폐기·거부된 지도입니다 · 다른 지도를 선택해야 합니다'],
    ['SAVED_MAP_SELECTION_REQUIRED', 'Central이 저장 지도 모드인데 등록 지도 선택 기록이 없습니다 · 지도를 선택하세요'],
    ['SAVED_MAP_', '선택한 저장 지도의 적용·위치 확인이 끝나지 않았습니다'],
    ['MAPPING_NOT_STOPPED', '맵핑 시작은 맵핑이 꺼진 상태에서만 가능합니다'],
    ['MAPPING_NOT_PAUSED', '재개는 정지가 확인된 일시 정지 상태에서만 가능합니다'],""")
sub('distributed_ops_panel.js', """    ['SAVED_MAP_UNVERIFIED', '검증되지 않은 지도입니다 · 위치추정 시험만 가능하며 주행은 검증(VERIFIED) 뒤에만 엽니다'],
""", "")
print('goal edits applied')
