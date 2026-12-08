"""[D8] 화면 변경(한 번만 적용)."""
import sys
from pathlib import Path

S = Path(sys.argv[1]) / 'server/fleet_server/static'


def sub(path, old, new):
    text = path.read_text()
    assert text.count(old) == 1, (path.name, text.count(old), old[:80])
    path.write_text(text.replace(old, new))


p = S / 'distributed_ops_panel.js'
sub(p, "PAUSED: '일시 정지 · 세션 유지(이동 임무 차단, RESUME 가능)'", "PAUSED: '일시 정지 · 세션 유지(이동 임무 차단, RESUME 가능)'")
sub(p, """    SELECTION_RECORD_INVALID: '선택 기록 손상(이동 차단) · 선택 해제 필요',
  };""", """    SELECTION_RECORD_INVALID: '선택 기록 손상(이동 차단) · 선택 해제 필요',
    SELECTION_REQUIRED: 'Central이 저장 지도 모드인데 선택 기록 없음(이동 차단) · 등록 지도 선택 필요',
    MAP_UNVERIFIED: '지도 적용·위치추정 확인됨 · 검증되지 않은 지도(이동 차단)',
    REGISTRY_MAP_REVOKED: '검증이 폐기·거부된 지도(이동 차단)',
  };""")
sub(p, """    const diff = view.differences && view.differences.length ? ` (${view.differences.join(', ')})` : '';
    return CENTRAL_MAP_LABEL[view.state] + diff + name;""", """    const diff = view.differences && view.differences.length ? ` (${view.differences.join(', ')})` : '';
    const status = view.selected && view.selected.current_verification_status;
    return CENTRAL_MAP_LABEL[view.state] + diff + name + (status ? ` · 검증 상태 ${status}` : '');""")
sub(p, """      if (op === 'mapping_resume' && !['PAUSED', 'PAUSE_REQUESTED'].includes(gate.mapping)) reasons.push('일시 정지 상태 아님');""",
    """      if (op === 'mapping_resume' && gate.mapping !== 'PAUSED') reasons.push('정지가 확인된 일시 정지 상태 아님');""")
sub(p, """    if (status === 'RECONCILIATION_REQUIRED') return { done: true, ok: false, text: '결과 불명 · 운영자 확인 필요' + tail };""",
    """    if (status === 'RECONCILIATION_REQUIRED') return { done: true, ok: false, text: '결과 불명 · 운영자 확인 필요' + tail };
    if (FINAL.includes(status) && String(detail || '').startsWith('SAVED_NOT_REGISTERED')) return { done: true, ok: false, text: '지도 파일은 저장됨 · Registry 등록 실패' + tail };
    if (FINAL.includes(status) && String(detail || '').startsWith('SAVED_REGISTRATION_UNCONFIRMED')) return { done: true, ok: false, text: '지도 파일은 저장됨 · 등록 결과 미확인(지도 목록 확인)' + tail };""")
sub(p, """  function mount(host, { request, getMe, getRobot, getMissions, isConnected, getServerBoot, confirmFn }) {""",
    """  /** SAVE를 어디에 남길지. 선택한 층이 없으면 Central 파일 저장만 한다(등록하지 않음). */
  function saveTarget(selection) {
    const floor = selection && selection.floorId;
    if (!floor) return { body: {}, note: '층 미선택 · SAVE는 Central에 PGM·YAML만 저장하고 Registry에 등록하지 않습니다' };
    const body = selection.areaId ? { floor_id: floor, area_id: selection.areaId } : { floor_id: floor };
    return { body, note: `SAVE 뒤 층 ${floor}${selection.areaId ? ' · 구역 ' + selection.areaId : ''}에 UNVERIFIED로 등록(pose graph 없음 · 주행에는 검증 필요)` };
  }

  function mount(host, { request, getMe, getRobot, getMissions, isConnected, getServerBoot, confirmFn, getSelection }) {""")
sub(p, """    host.append(title, motion, why, stopNotice, evidenceNote, evidenceList, mapping, row, name, place, savedState, savedRow, savedHelp, log);""",
    """    const saveNote = el('p', '', 'small'); saveNote.id = 'distSaveTarget';
    host.append(title, motion, why, stopNotice, evidenceNote, evidenceList, mapping, row, name, saveNote, place, savedState, savedRow, savedHelp, log);""")
sub(p, """      mapping.textContent = mappingLabel(robot, connected);""", """      mapping.textContent = mappingLabel(robot, connected);
      saveNote.textContent = saveTarget(getSelection ? getSelection() : null).note;""")
sub(p, """      if (op === 'save') body.name = name.value.trim();""",
    """      if (op === 'save') Object.assign(body, { name: name.value.trim() }, saveTarget(getSelection ? getSelection() : null).body);""")
sub(p, """  return { explainReason, safetyEvidence, locationLabel,""", """  return { saveTarget, explainReason, safetyEvidence, locationLabel,""")
print('web edits applied')
