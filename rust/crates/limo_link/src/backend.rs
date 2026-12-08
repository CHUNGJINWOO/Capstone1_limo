//! # Edge 판정 백엔드 추상화 — 같은 Zenoh 링크 코드로 "모의 판정기"와 "실제 C++ 코어"를 모두 구동한다
//!
//! ## 왜 trait인가
//! 링크 코드(`run_edge_with`)는 프레임 수신·heartbeat·출력 주기만 담당하고, "이 명령을 받아들일까?"는 백엔드가 판단한다.
//! 시험용 모의(`MockBackend`)와 실제 규칙(`CoreBackend`, C++ `EdgeGateCore` FFI)을 같은 인터페이스로 바꿔 끼우면
//! (1) 링크 시험을 실제 규칙으로 돌릴 수 있고 (2) 모의가 실제와 달라지는 것을 차등 시험으로 잡을 수 있다.
//!
//! ## 안전
//! 두 구현 모두 모터에 연결되지 않는다. 실차에서 판정은 ROS 2 C++ 노드(`edge_command_gate`)가 하며, 이 trait은 그 대체물이 아니다.

use std::time::{Duration, Instant};

use limo_session::Envelope;

use crate::edge_mock::{EdgeGateMock, Verdict};
use crate::frame::{edge_state, stop_cause};

/// heartbeat에 실을 Edge 상태 묶음.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct EdgeStatus {
    pub state: u8,
    pub cause: u8,
    /// 정지 세대(정지 이벤트마다 증가). 승인은 이 값에 묶인다.
    pub fault_epoch: u32,
    pub approved: bool,
}

/// 명령 하나의 판정 결과.
#[derive(Debug, Clone, PartialEq)]
pub enum CmdOutcome {
    Armed,
    /// `token_age`: 백엔드가 알려 줄 수 있을 때만(실제 코어는 알려 주지 않는다).
    Accepted {
        token_age: Option<Duration>,
    },
    /// 사유 문자열(모의: 열거형 이름, 코어: 사유 코드).
    Rejected(String),
}

pub trait EdgeBackend: Send {
    /// Edge 프로세스 시작마다 바뀌는 값(재시작 식별).
    fn boot(&self) -> u64;
    fn generation(&self) -> u32;
    fn issue_token(&mut self, now: Instant) -> u64;
    /// 세션 열기. 거부되면 `Err(사유)` — 이때 Grant를 보내지 않는다.
    fn open(&mut self, session_id: u64, now: Instant) -> Result<(u32, u64), String>;
    fn on_cmd(&mut self, e: &Envelope, now: Instant) -> CmdOutcome;
    /// 주기 호출: 시간 경과에 따른 전이를 처리하고 지금 내보낼 (vx, wz)를 돌려준다.
    fn output(&mut self, now: Instant) -> (f64, f64);
    /// heartbeat에 실어 보낼 상태. 값은 `frame::edge_state`/`stop_cause`. 낡은 상태를 보고하지 않으려면 먼저 `poll`을 부른다.
    fn status(&self) -> EdgeStatus;
    /// 시간 경과 전이를 처리한다(멱등).
    fn poll(&mut self, now: Instant);
    /// 주행 승인 요청. 거부 사유는 `Err`.
    fn approve(
        &mut self,
        issuer: u64,
        boot: u64,
        fault_epoch: u32,
        approval_epoch: u64,
        valid_ms: u32,
        now: Instant,
    ) -> Result<(), String>;
    /// 안전 정지 주입(시험용): 비통신 원인의 래치.
    fn inject_safety_stop(&mut self, reason: &str);
    /// 로컬 운영자 reset(실제 Gate의 `reset_latch`). 래치가 아니면 false.
    fn local_reset(&mut self) -> bool;
}

// ------------------------------------------------------------------------------------------------ 모의 백엔드

/// 기존 `EdgeGateMock`을 감싼 백엔드. **레거시 동작을 그대로 유지**한다(앞선 실험 결과의 재현성).
/// 실제 규칙과의 차이는 `tests/gate_conformance.rs`가 목록으로 고정한다.
pub struct MockBackend {
    g: EdgeGateMock,
    safety_latched: bool,
    last_cmd_at: Option<Instant>,
}

impl MockBackend {
    pub fn new(seed: u64) -> Self {
        MockBackend {
            g: EdgeGateMock::new(seed),
            safety_latched: false,
            last_cmd_at: None,
        }
    }
}

impl EdgeBackend for MockBackend {
    fn boot(&self) -> u64 {
        self.g.boot
    }
    fn generation(&self) -> u32 {
        self.g.generation()
    }
    fn issue_token(&mut self, now: Instant) -> u64 {
        self.g.issue_token(now)
    }
    fn open(&mut self, session_id: u64, _now: Instant) -> Result<(u32, u64), String> {
        if self.safety_latched {
            return Err("LATCHED_RESET_REQUIRED".into()); // 실제 코어와 같은 사유
        }
        Ok(self.g.open(session_id))
    }
    fn on_cmd(&mut self, e: &Envelope, now: Instant) -> CmdOutcome {
        if self.safety_latched {
            return CmdOutcome::Rejected("LATCHED".into());
        }
        match self.g.on_cmd(e, now) {
            Verdict::Armed => CmdOutcome::Armed,
            Verdict::Accepted { token_age } => {
                self.last_cmd_at = Some(now);
                CmdOutcome::Accepted {
                    token_age: Some(token_age),
                }
            }
            Verdict::Rejected(r) => CmdOutcome::Rejected(format!("{r:?}")),
        }
    }
    fn output(&mut self, now: Instant) -> (f64, f64) {
        self.g.tick(now);
        if self.safety_latched {
            return (0.0, 0.0);
        }
        self.g.output(now)
    }
    fn status(&self) -> EdgeStatus {
        // 레거시 모의에는 승인 개념이 없다: 항상 승인된 것으로 보고하고(approve는 무조건 수락) fault_epoch는 고정이다.
        // 정확한 규칙 검증에는 쓰지 말 것 — 차이는 tests/gate_conformance.rs가 목록으로 고정한다.
        let (state, cause) = if self.safety_latched {
            (edge_state::FAULT_LATCHED, stop_cause::SAFETY)
        } else if self.g.generation() == 0 {
            // 모의에는 정확한 상태기계가 없어 근사한다: 세대 0 = 세션 없음, 이후는 구동으로 본다.
            (edge_state::BOOT_STOPPED, stop_cause::NONE)
        } else {
            (edge_state::DRIVING, stop_cause::NONE)
        };
        EdgeStatus {
            state,
            cause,
            fault_epoch: 1,
            approved: true,
        }
    }
    fn poll(&mut self, now: Instant) {
        self.g.tick(now);
    }
    fn approve(
        &mut self,
        _issuer: u64,
        _boot: u64,
        _fe: u32,
        _ap: u64,
        _valid_ms: u32,
        _now: Instant,
    ) -> Result<(), String> {
        Ok(())
    }
    fn inject_safety_stop(&mut self, _reason: &str) {
        self.safety_latched = true;
    }
    fn local_reset(&mut self) -> bool {
        let was = self.safety_latched;
        self.safety_latched = false;
        was
    }
}

// ------------------------------------------------------------------------------------------------ 실제 코어 백엔드

/// 실제 C++ `EdgeGateCore`(FFI) 백엔드. `real_core` 기능을 켠 빌드에서만 존재한다(C++ 컴파일러 필요).
#[cfg(feature = "real_core")]
pub struct CoreBackend {
    core: edge_gate_sys::EdgeGateCore,
    base: Instant,
    boot: u64,
    nonce_state: u64,
}

#[cfg(feature = "real_core")]
impl CoreBackend {
    /// `seed`는 boot ID·nonce 생성용(시험 재현성). 실제 Edge 노드는 난수 장치로 nonce를 만든다.
    /// `issuers`: 이 Edge가 승인 출처로 받아들이는 주체 목록(비어 있으면 아무도 승인할 수 없다).
    pub fn new(seed: u64, allow_zero_rearm: bool, issuers: &[u64]) -> Self {
        let boot = (seed.rotate_left(23) ^ 0xC2B2_AE3D_27D4_EB4F) | 1; // 0은 "미지정"이라 피한다
        CoreBackend {
            core: edge_gate_sys::EdgeGateCore::new(allow_zero_rearm, boot, issuers),
            base: Instant::now(),
            boot,
            nonce_state: seed | 1,
        }
    }

    /// 단조 시각 → 코어가 쓰는 나노초(기준점 이후).
    fn ns(&self, now: Instant) -> i64 {
        i64::try_from(now.saturating_duration_since(self.base).as_nanos()).unwrap_or(i64::MAX)
    }

    fn next_nonce(&mut self) -> u64 {
        // xorshift64 — 시험용(보안 난수 아님).
        let mut x = self.nonce_state;
        x ^= x << 13;
        x ^= x >> 7;
        x ^= x << 17;
        self.nonce_state = x;
        x
    }
}

#[cfg(feature = "real_core")]
impl EdgeBackend for CoreBackend {
    fn boot(&self) -> u64 {
        self.boot
    }
    fn generation(&self) -> u32 {
        self.core.generation()
    }
    fn issue_token(&mut self, now: Instant) -> u64 {
        let ns = self.ns(now);
        self.core.issue_token(ns)
    }
    fn open(&mut self, session_id: u64, now: Instant) -> Result<(u32, u64), String> {
        let nonce = self.next_nonce();
        let ns = self.ns(now);
        let r = self.core.open_session(session_id, nonce, ns);
        if r.accepted {
            // 멱등 재전송이면 코어가 처음 발급한 nonce를 돌려준다(방금 만든 nonce가 아니라 코어가 준 값을 써야 무장이 성공한다).
            Ok((r.generation, r.nonce))
        } else {
            Err(r.reason)
        }
    }
    fn on_cmd(&mut self, e: &Envelope, now: Instant) -> CmdOutcome {
        let ns = self.ns(now);
        let d = self.core.on_command(
            e.session_id,
            e.generation,
            e.seq,
            e.echo_token,
            e.nonce,
            e.ttl_ms,
            e.vx,
            e.wz,
            ns,
        );
        match (d.accepted, d.reason.as_str()) {
            (true, "ARMED" | "REARMED") => CmdOutcome::Armed,
            (true, _) => CmdOutcome::Accepted { token_age: None },
            (false, _) => CmdOutcome::Rejected(d.reason),
        }
    }
    fn output(&mut self, now: Instant) -> (f64, f64) {
        let ns = self.ns(now);
        self.core.output(ns)
    }
    fn status(&self) -> EdgeStatus {
        use edge_gate_sys::State;
        // 정지 원인은 코어가 직접 분류해 둔 값(C++ StopCause)을 쓴다 — 사유 문자열을 해석하지 않는다.
        let cause = self.core.cause_code();
        let state = match self.core.state() {
            State::BootStopped => edge_state::BOOT_STOPPED,
            State::SessionPending => edge_state::SESSION_PENDING,
            State::Armed => edge_state::ARMED,
            State::Driving => edge_state::DRIVING,
            State::TimeoutStopped => edge_state::TIMEOUT_STOPPED,
            State::FaultLatched => edge_state::FAULT_LATCHED,
        };
        EdgeStatus {
            state,
            cause,
            fault_epoch: self.core.fault_epoch(),
            approved: self.core.approved(),
        }
    }
    fn poll(&mut self, now: Instant) {
        let ns = self.ns(now);
        self.core.poll(ns);
    }
    fn approve(
        &mut self,
        issuer: u64,
        boot: u64,
        fault_epoch: u32,
        approval_epoch: u64,
        valid_ms: u32,
        now: Instant,
    ) -> Result<(), String> {
        let ns = self.ns(now);
        let r = self.core.approve_drive(
            issuer,
            boot,
            fault_epoch,
            approval_epoch,
            i64::from(valid_ms) * 1_000_000,
            ns,
        );
        if r.accepted {
            Ok(())
        } else {
            Err(r.reason)
        }
    }
    fn inject_safety_stop(&mut self, reason: &str) {
        self.core.fault(reason);
    }
    fn local_reset(&mut self) -> bool {
        self.core.reset_latch()
    }
}
