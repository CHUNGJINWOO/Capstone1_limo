"""[D8] RMF 어댑터: 새 목표를 받을 수 없는 상태에서는 입찰을 거절하고, 이동 차단 사유를 남긴다."""
import sys
from pathlib import Path

p = Path(sys.argv[1]) / 'rmf_adapter/limo_rmf_adapter/runner.py'
text = p.read_text()


def sub(old, new):
    global text
    assert text.count(old) == 1, (text.count(old), old[:80])
    text = text.replace(old, new)


sub("""        if not self.lease_ok(): return False, f'no control lease ({self.lease_reason})'
""", """        if not self.lease_ok(): return False, f'no control lease ({self.lease_reason})'
        # [D8] motion_allowed는 진행 중 임무의 연결 판정이다. 새 목표만 막는 안전 증거(예: STALL_PENDING)는 서버가 접수 때
        # 거부하므로, 입찰 단계에서 미리 거절한다. 보고가 없으면 판단하지 않는다(서버·게이트가 최종 거부).
        blocked = ((self.robot or {}).get('distributed') or {}).get('new_goal_block')
        if blocked: return False, f'new goal blocked: {blocked}'
""")
sub("""            if prev != self.link: self._ev('link', f'{prev} -> {self.link}')""",
    """            if prev != self.link:
                why = ', '.join(str(x) for x in (runtime.get('block_reasons') or [])[:6]) if runtime and self.link == LINK_RECONCILE else ''
                self._ev('link', f'{prev} -> {self.link}' + (f' (motion blocked: {why})' if why else ''))""")
p.write_text(text)
print('rmf edits applied')
