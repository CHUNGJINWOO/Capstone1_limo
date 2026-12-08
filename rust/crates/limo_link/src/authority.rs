//! # 주행 승인(drive authority) — "통신 연결"과 "움직여도 된다는 승인"을 분리하는 Central 쪽 상태
//!
//! ## 왜 분리하나
//! 링크 복구(세션 재개설)와 주행 승인은 다른 질문에 답한다.
//!  - 링크: "Central과 LIMO가 서로 말할 수 있는가?"  → 끊기고 복구되는 것은 일상적이다. 복구되면 **자동으로** 새 세션을 열어도 된다.
//!  - 승인: "지금 이 로봇이 0이 아닌 속도로 움직여도 된다고 누가 허락했는가?" → 안전 정지(센서 정지, 외부 writer 충돌,
//!    Edge 재시작 …) 뒤에는 **사람 또는 임무 계층의 새 승인**이 있어야 다시 움직인다. 링크가 복구됐다는 사실만으로는 재개하지 않는다.
//!
//! 둘을 한 상태로 합치면 "통신이 돌아왔으니 이전 임무를 이어서 달린다"는 위험한 동작이 자연스럽게 생긴다.
//!
//! ## 규칙 (후보 계약 — **독립 재검증(codex-02) 전이며 확정된 설계가 아니다**, 문서: ARCHITECTURE_BASELINE, REVIEW_DISPOSITION_R1_R13)
//!  1. 승인(`grant`)은 에폭(epoch) 번호를 올린다. 이 객체는 **Mission Admission의 결정을 Central에 옮겨 둔 것**이다(발급 권한은 임무 계층).
//!  2. Central은 승인이 있으면 Edge에 `Approve` 프레임을 보낸다(요청자가 본 boot·fault_epoch를 싣는다). **유효성은 Edge 코어가 직접 검사**한다.
//!  3. Edge가 **어떤 이유로든** 정지(통신 타임아웃 포함)하거나 래치되거나 재시작하면 `fault_epoch`/`boot`가 바뀌므로 Edge의 승인은 소멸하고,
//!     Central도 승인을 **철회**한다. **통신이 복구되어도 자동으로 움직이지 않는다** — 세션 재개설과 0 속도 무장까지만 자동이다.
//!  4. 다시 움직이려면 임무 계층이 `grant()`를 새로 호출해야 한다(새 에폭 → 현재 fault_epoch에 묶인 새 `Approve`).
//!
//! ## 한계 (중요)
//! 이 객체 자체는 Central 안의 정책 상태라 Central이 오작동하면 의미가 없다. 그래서 **Edge가 독립적으로 검증**한다(코어의 `NOT_APPROVED`,
//! `STALE_FAULT_EPOCH`, `APPROVAL_REPLAY`, `BOOT_MISMATCH`). 다만 Edge는 **요청자를 인증하지 못한다**(서비스 접근 제어는 별도 과제).

use crate::frame::{edge_state, stop_cause};

/// 승인이 철회된 이유(진단·로그용).
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum RevokeReason {
    /// Edge가 래치(FAULT_LATCHED)를 보고.
    EdgeLatched,
    /// Edge가 정지(통신 원인 포함)를 보고했거나 정지 세대(fault_epoch)가 바뀜 — 통신이 복구돼도 승인은 승계되지 않는다.
    EdgeStopped,
    /// Edge가 통신이 아닌 원인(안전)으로 정지했다고 보고.
    EdgeSafetyStop,
    /// Edge 프로세스가 재시작됨(boot ID 변경).
    EdgeRestarted,
    /// 운영자 또는 임무 계층이 직접 철회.
    Operator,
}

/// 주행 승인 상태. 스레드 간 공유는 호출자가 `Arc<Mutex<_>>`로 한다(상태가 작고 갱신이 드물다).
#[derive(Debug, Default)]
pub struct DriveAuthority {
    /// 가장 최근 승인의 출처(Mission Admission 역할 식별자). Edge의 allowlist에 등록돼 있어야 수락된다.
    issuer: u64,
    epoch: u64,
    granted: bool,
    last_revoke: Option<RevokeReason>,
}

impl DriveAuthority {
    /// 처음에는 승인되지 않은 상태다(기본 안전: 승인 없이는 움직이지 않는다).
    pub fn new() -> Self {
        Self::default()
    }

    /// 새 승인(`issuer`: 승인을 결정한 주체 — 임무 계층의 식별자이지 Central 링크의 것이 아니다). 에폭을 올리고 이전 철회 이유를 지운다. 반환: 새 에폭.
    pub fn grant(&mut self, issuer: u64) -> u64 {
        self.issuer = issuer;
        self.epoch += 1;
        self.granted = true;
        self.last_revoke = None;
        self.epoch
    }

    /// 승인 철회. 이미 철회된 상태면 처음 이유를 보존한다(원인 덮어쓰기 방지).
    pub fn revoke(&mut self, why: RevokeReason) {
        if self.granted {
            self.granted = false;
            self.last_revoke = Some(why);
        }
    }

    /// 지금 비영 속도를 내보내도 되는가.
    pub fn permits(&self) -> bool {
        self.granted
    }

    pub fn issuer(&self) -> u64 {
        self.issuer
    }

    pub fn epoch(&self) -> u64 {
        self.epoch
    }

    pub fn last_revoke(&self) -> Option<&RevokeReason> {
        self.last_revoke.as_ref()
    }
}

/// Edge heartbeat가 알려 준 상태에 대한 Central의 반응.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum EdgeAction {
    /// 정상(또는 세션 진행 중) — 아무것도 하지 않는다.
    Normal,
    /// 이 세션으로는 더 못 간다 → 새 세션을 연다. `revoke`가 Some이면 승인도 철회한다(None이면 통신 복구만 → 승인 유지).
    Reopen { revoke: Option<RevokeReason> },
    /// Edge 래치 → 승인 철회, 로컬 reset 전까지 Edge가 새 세션을 거부한다(Central은 재시도만 한다).
    Latched,
}

/// heartbeat의 (state, cause)를 Central 행동으로 옮기는 순수 함수(표로 시험하기 쉽게 분리).
///
/// 표:
///  - BOOT_STOPPED   : 세션이 없다 → 새로 연다(승인은 그대로; 래치 뒤라면 이미 철회돼 있다)
///  - SESSION_PENDING/ARMED/DRIVING : 정상
///  - TIMEOUT_STOPPED: 원인과 무관하게 새 세션 + 승인 철회(통신 복구만으로는 자동 재개 금지)
///  - FAULT_LATCHED  : 승인 철회 + 래치 처리
///  - 알 수 없는 값   : 가장 안전한 쪽(래치)으로 해석한다
pub fn classify_edge_status(state: u8, cause: u8) -> EdgeAction {
    match state {
        edge_state::BOOT_STOPPED => EdgeAction::Reopen { revoke: None },
        edge_state::SESSION_PENDING | edge_state::ARMED | edge_state::DRIVING => EdgeAction::Normal,
        edge_state::TIMEOUT_STOPPED => EdgeAction::Reopen {
            revoke: if cause == stop_cause::COMMS {
                None
            } else {
                Some(RevokeReason::EdgeSafetyStop)
            },
        },
        _ => EdgeAction::Latched, // FAULT_LATCHED 및 알 수 없는 값
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn starts_unapproved_and_grant_raises_epoch() {
        let mut a = DriveAuthority::new();
        assert!(!a.permits(), "기본은 승인 없음");
        assert_eq!(a.grant(7), 1);
        assert!(a.permits());
        a.revoke(RevokeReason::EdgeLatched);
        assert!(!a.permits());
        assert_eq!(a.grant(7), 2, "재승인은 새 에폭");
    }

    #[test]
    fn first_revoke_reason_is_preserved() {
        let mut a = DriveAuthority::new();
        a.grant(7);
        a.revoke(RevokeReason::EdgeSafetyStop);
        a.revoke(RevokeReason::Operator);
        assert_eq!(a.last_revoke(), Some(&RevokeReason::EdgeSafetyStop));
    }

    #[test]
    fn classification_table() {
        use EdgeAction::*;
        assert_eq!(
            classify_edge_status(edge_state::DRIVING, stop_cause::NONE),
            Normal
        );
        assert_eq!(
            classify_edge_status(edge_state::ARMED, stop_cause::NONE),
            Normal
        );
        assert_eq!(
            classify_edge_status(edge_state::SESSION_PENDING, stop_cause::NONE),
            Normal
        );
        assert_eq!(
            classify_edge_status(edge_state::BOOT_STOPPED, stop_cause::NONE),
            Reopen { revoke: None }
        );
        // 통신 원인의 정지 → 자동 재개 허용(승인 유지)
        assert_eq!(
            classify_edge_status(edge_state::TIMEOUT_STOPPED, stop_cause::COMMS),
            Reopen { revoke: None }
        );
        // 안전 원인의 정지 → 승인 철회
        assert_eq!(
            classify_edge_status(edge_state::TIMEOUT_STOPPED, stop_cause::SAFETY),
            Reopen {
                revoke: Some(RevokeReason::EdgeSafetyStop)
            }
        );
        assert_eq!(
            classify_edge_status(edge_state::FAULT_LATCHED, stop_cause::COMMS),
            Latched
        );
        assert_eq!(
            classify_edge_status(edge_state::FAULT_LATCHED, stop_cause::SAFETY),
            Latched
        );
        assert_eq!(
            classify_edge_status(200, 0),
            Latched,
            "알 수 없는 상태는 래치로 취급"
        );
    }
}
