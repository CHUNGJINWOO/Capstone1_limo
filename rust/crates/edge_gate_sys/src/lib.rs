//! # edge_gate_sys — 실제 C++ `EdgeGateCore`를 Rust에서 호출하는 FFI 래퍼 (시험·연동 준비용)
//!
//! ## 왜 필요한가
//! LIMO의 속도 명령 판정 규칙(세션·세대·seq·에코 토큰·유효기간·재무장·래치)은 C++ `EdgeGateCore` 한 곳에 있다.
//! Rust Central 링크(`limo_link`)를 시험할 때 Rust로 "비슷하게" 만든 모의 판정기를 쓰면 규칙이 어긋난 채로 통과할 수 있다
//! (차등 시험에서 실제로 11곳이 달랐다 — `tests/gate_conformance.rs`). 이 크레이트는 **원본 C++ 코어를 그대로** 링크해
//! 같은 규칙으로 시험하게 한다. 규칙을 Rust로 다시 쓰지 않는다(중복 구현 금지).
//!
//! ## 시스템 안의 위치
//! Central(Rust, limo_link) ──Zenoh──▶ [Edge 쪽 시험 어댑터] ──FFI──▶ C++ EdgeGateCore.
//! 실차에서는 이 어댑터 자리를 ROS 2 C++ 노드(`edge_command_gate`)가 맡고, Rust 게이트웨이는 프레임을
//! `CmdEnvelope` 메시지로 **전달만** 한다(판정은 C++ 노드). 이 크레이트는 그 연동을 ROS 없이 격리 시험하기 위한 것이다.
//!
//! ## 시간
//! 모든 메서드는 호출자가 넘긴 단조 시각 `now_ns`(나노초, 임의 기준점)만 사용한다 → 실제 대기 없이 결정적으로 시험 가능.
//!
//! ## unsafe 범위와 안전 조건 (이 크레이트만 unsafe 허용)
//! - 핸들(`*mut c_void`)은 `eg_new`가 만든 객체를 가리키며 `Drop`에서 정확히 한 번 해제한다(이중 해제 없음: 핸들은 복제 불가).
//! - 문자열 출력 버퍼는 Rust 쪽 고정 배열이고 길이를 함께 넘긴다. C 쪽은 NUL 종료 + 잘림 처리한다.
//! - 코어는 **스레드 안전하지 않다**. `Send`(다른 스레드로 옮김)는 허용하지만 `Sync`(동시 접근)는 허용하지 않는다:
//!   한 번에 한 스레드만 `&mut self`로 접근하게 컴파일러가 강제한다.
//! - C++ 예외는 shim에서 잡아 실패 코드로 바꾼다(경계를 넘는 예외는 미정의 동작).
#![allow(unsafe_code)]

use std::ffi::{c_char, c_int, c_void, CString};

extern "C" {
    fn eg_new(
        allow_zero_rearm: c_int,
        boot_id: u64,
        issuers: *const u64,
        n_issuers: usize,
    ) -> *mut c_void;
    fn eg_free(h: *mut c_void);
    fn eg_issue_token(h: *mut c_void, now_ns: i64) -> u64;
    fn eg_open(
        h: *mut c_void,
        sid: u64,
        nonce: u64,
        now_ns: i64,
        generation: *mut u32,
        out_nonce: *mut u64,
        reason: *mut c_char,
        cap: usize,
    ) -> c_int;
    #[allow(clippy::too_many_arguments)]
    fn eg_approve(
        h: *mut c_void,
        issuer_id: u64,
        boot_id: u64,
        fault_epoch: u32,
        approval_epoch: u64,
        valid_ns: i64,
        now_ns: i64,
        reason: *mut c_char,
        cap: usize,
    ) -> c_int;
    fn eg_revoke(h: *mut c_void, now_ns: i64) -> c_int;
    fn eg_poll(h: *mut c_void, now_ns: i64);
    fn eg_fault_epoch(h: *mut c_void) -> u32;
    fn eg_approved(h: *mut c_void) -> c_int;
    fn eg_approval_epoch(h: *mut c_void) -> u64;
    fn eg_approval_issuer(h: *mut c_void) -> u64;
    fn eg_cause(h: *mut c_void) -> c_int;
    #[allow(clippy::too_many_arguments)]
    fn eg_on_command(
        h: *mut c_void,
        sid: u64,
        gen: u32,
        seq: u64,
        echo: u64,
        nonce: u64,
        ttl_ms: u32,
        vx: f64,
        wz: f64,
        now_ns: i64,
        reason: *mut c_char,
        cap: usize,
    ) -> c_int;
    fn eg_output(h: *mut c_void, now_ns: i64, vx: *mut f64, wz: *mut f64) -> c_int;
    fn eg_state(h: *mut c_void) -> c_int;
    fn eg_generation(h: *mut c_void) -> u32;
    fn eg_last_reason(h: *mut c_void, buf: *mut c_char, cap: usize);
    fn eg_set_inputs(h: *mut c_void, ok: c_int);
    fn eg_fault(h: *mut c_void, reason: *const c_char);
    fn eg_reset(h: *mut c_void) -> c_int;
}

/// C++ `State` 열거형과 같은 값(숫자는 `EdgeHeartbeat.state`로 그대로 나가므로 바꾸지 않는다).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum State {
    BootStopped = 0,
    SessionPending = 1,
    Armed = 2,
    Driving = 3,
    TimeoutStopped = 4,
    FaultLatched = 5,
}

impl State {
    fn from_code(c: c_int) -> State {
        match c {
            0 => State::BootStopped,
            1 => State::SessionPending,
            2 => State::Armed,
            3 => State::Driving,
            4 => State::TimeoutStopped,
            // 알 수 없는 값은 가장 안전한 쪽(래치)으로 해석한다.
            _ => State::FaultLatched,
        }
    }
}

/// 명령 판정 결과.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Decision {
    pub accepted: bool,
    /// C++ 코어의 사유 코드 문자열(예: `ACCEPTED`, `OLD_SESSION`, `STALE_TOKEN`).
    pub reason: String,
}

/// 세션 열기 결과.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct OpenOutcome {
    pub accepted: bool,
    pub generation: u32,
    /// 이 세션을 무장할 nonce. 멱등 재전송(`SESSION_REOPENED_IDEMPOTENT`)이면 처음 발급한 값이라 요청 때 넘긴 값과 다를 수 있다.
    pub nonce: u64,
    pub reason: String,
}

/// 승인 요청 결과.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ApproveOutcome {
    pub accepted: bool,
    pub reason: String,
}

/// 원본 C++ `EdgeGateCore` 핸들. 복제 불가(소유권이 하나라 이중 해제가 없다).
pub struct EdgeGateCore {
    h: *mut c_void,
}

// 안전 근거: 핸들은 이 구조체만 소유하고 코어는 스레드-로컬 상태나 전역 상태를 쓰지 않는다. 다른 스레드로 "옮기는" 것은
// 안전하다. 동시 접근(Sync)은 구현하지 않는다.
unsafe impl Send for EdgeGateCore {}

const REASON_CAP: usize = 96;

fn read_reason(buf: &[c_char; REASON_CAP]) -> String {
    let bytes: Vec<u8> = buf
        .iter()
        .take_while(|&&c| c != 0)
        .map(|&c| c as u8)
        .collect();
    String::from_utf8_lossy(&bytes).into_owned()
}

impl EdgeGateCore {
    /// 기본 설정(노드 기본 파라미터와 동일)의 코어. `allow_zero_rearm=false`가 기본 정책(정지 뒤에는 새 세션 필요).
    /// `issuers`: 주행 승인을 발급할 수 있는 주체(승인 출처) 목록. 비어 있으면 아무도 승인할 수 없다(fail-closed).
    pub fn new(allow_zero_rearm: bool, boot_id: u64, issuers: &[u64]) -> EdgeGateCore {
        // SAFETY: issuers 포인터·길이는 이 호출 동안 살아 있는 슬라이스의 것이고 C++ 쪽은 호출 안에서 복사만 한다(저장하지 않음).
        // 실패 시 null을 돌려주므로 아래에서 확인한다.
        let h = unsafe {
            eg_new(
                c_int::from(allow_zero_rearm),
                boot_id,
                issuers.as_ptr(),
                issuers.len(),
            )
        };
        assert!(!h.is_null(), "EdgeGateCore 생성 실패(메모리 부족)");
        EdgeGateCore { h }
    }

    /// heartbeat용 토큰 발급(송신 시각은 코어가 `now_ns`로 기억한다).
    pub fn issue_token(&mut self, now_ns: i64) -> u64 {
        // SAFETY: h는 살아 있는 핸들이고 &mut self로 단독 접근이다.
        unsafe { eg_issue_token(self.h, now_ns) }
    }

    /// 새 제어 세션. nonce는 호출자가 정한다(코어를 결정적으로 유지하기 위한 C++ 설계).
    pub fn open_session(&mut self, sid: u64, nonce: u64, now_ns: i64) -> OpenOutcome {
        let mut buf = [0 as c_char; REASON_CAP];
        let mut generation = 0u32;
        let mut out_nonce = 0u64;
        // SAFETY: buf·generation·out_nonce는 이 스택 프레임이 소유한 유효한 쓰기 대상이고 cap은 buf의 실제 길이다.
        let r = unsafe {
            eg_open(
                self.h,
                sid,
                nonce,
                now_ns,
                &mut generation,
                &mut out_nonce,
                buf.as_mut_ptr(),
                REASON_CAP,
            )
        };
        OpenOutcome {
            accepted: r == 1,
            generation,
            nonce: out_nonce,
            reason: if r < 0 {
                "FFI_ERROR".into()
            } else {
                read_reason(&buf)
            },
        }
    }

    /// 명령 판정. 반환값이 수락이어도 실제 출력은 `output()`의 가속 제한을 거친다.
    #[allow(clippy::too_many_arguments)]
    pub fn on_command(
        &mut self,
        sid: u64,
        gen: u32,
        seq: u64,
        echo_token: u64,
        nonce: u64,
        ttl_ms: u32,
        vx: f64,
        wz: f64,
        now_ns: i64,
    ) -> Decision {
        let mut buf = [0 as c_char; REASON_CAP];
        // SAFETY: 위와 같다. 값 타입 인자 + 유효한 출력 버퍼.
        let r = unsafe {
            eg_on_command(
                self.h,
                sid,
                gen,
                seq,
                echo_token,
                nonce,
                ttl_ms,
                vx,
                wz,
                now_ns,
                buf.as_mut_ptr(),
                REASON_CAP,
            )
        };
        Decision {
            accepted: r == 1,
            reason: if r < 0 {
                "FFI_ERROR".into()
            } else {
                read_reason(&buf)
            },
        }
    }

    /// 주기 호출: 만료·연결 상실 전이를 처리하고 지금 내보낼 (vx[m/s], wz[rad/s])를 돌려준다. 오류 시 (0, 0).
    pub fn output(&mut self, now_ns: i64) -> (f64, f64) {
        let (mut vx, mut wz) = (0.0, 0.0);
        // SAFETY: vx·wz는 유효한 쓰기 대상.
        let r = unsafe { eg_output(self.h, now_ns, &mut vx, &mut wz) };
        if r == 0 {
            (vx, wz)
        } else {
            (0.0, 0.0) // 오류 시 정지가 안전한 쪽
        }
    }

    pub fn state(&self) -> State {
        // SAFETY: 읽기 전용 호출.
        State::from_code(unsafe { eg_state(self.h) })
    }

    pub fn generation(&self) -> u32 {
        // SAFETY: 읽기 전용 호출.
        unsafe { eg_generation(self.h) }
    }

    /// 시간 경과 전이만 처리(멱등). 상태를 읽기 전에 불러 낡은 상태를 보고하지 않게 한다.
    pub fn poll(&mut self, now_ns: i64) {
        // SAFETY: 값 타입 인자, 핸들은 단독 접근.
        unsafe { eg_poll(self.h, now_ns) }
    }

    /// 주행 승인(코어가 boot·fault_epoch·approval_epoch·유효기간을 검사한다).
    pub fn approve_drive(
        &mut self,
        issuer_id: u64,
        boot_id: u64,
        fault_epoch: u32,
        approval_epoch: u64,
        valid_ns: i64,
        now_ns: i64,
    ) -> ApproveOutcome {
        let mut buf = [0 as c_char; REASON_CAP];
        // SAFETY: 유효한 출력 버퍼, 값 타입 인자.
        let r = unsafe {
            eg_approve(
                self.h,
                issuer_id,
                boot_id,
                fault_epoch,
                approval_epoch,
                valid_ns,
                now_ns,
                buf.as_mut_ptr(),
                REASON_CAP,
            )
        };
        ApproveOutcome {
            accepted: r == 1,
            reason: if r < 0 {
                "FFI_ERROR".into()
            } else {
                read_reason(&buf)
            },
        }
    }

    /// 승인 즉시 철회. 승인이 없었으면 false.
    pub fn revoke_drive(&mut self, now_ns: i64) -> bool {
        // SAFETY: 값 타입 인자.
        unsafe { eg_revoke(self.h, now_ns) == 1 }
    }

    pub fn fault_epoch(&self) -> u32 {
        // SAFETY: 읽기 전용.
        unsafe { eg_fault_epoch(self.h) }
    }

    pub fn approved(&self) -> bool {
        // SAFETY: 읽기 전용.
        unsafe { eg_approved(self.h) == 1 }
    }

    /// 마지막으로 수락된 승인의 출처(감사용).
    pub fn approval_issuer(&self) -> u64 {
        // SAFETY: 읽기 전용.
        unsafe { eg_approval_issuer(self.h) }
    }

    pub fn approval_epoch(&self) -> u64 {
        // SAFETY: 읽기 전용.
        unsafe { eg_approval_epoch(self.h) }
    }

    /// 마지막 정지 원인 분류: 0 없음, 1 통신, 2 안전(C++ `StopCause`와 같은 숫자).
    pub fn cause_code(&self) -> u8 {
        // SAFETY: 읽기 전용. 범위를 벗어난 값은 가장 보수적인 안전(2)으로 해석한다.
        u8::try_from(unsafe { eg_cause(self.h) }).unwrap_or(2)
    }

    /// 마지막 거부·전이 사유(예: `LINK_LOST`, `CMD_TIMEOUT`, `LOCAL_INPUT_STALE`).
    pub fn last_reason(&self) -> String {
        let mut buf = [0 as c_char; REASON_CAP];
        // SAFETY: 유효한 출력 버퍼.
        unsafe { eg_last_reason(self.h, buf.as_mut_ptr(), REASON_CAP) };
        read_reason(&buf)
    }

    /// 로컬 필수 입력(예: /scan, /odom) 신선도. false면 새 명령 거부 + 주행 중 정지.
    pub fn set_local_inputs(&mut self, ok: bool) {
        // SAFETY: 값 타입 인자.
        unsafe { eg_set_inputs(self.h, c_int::from(ok)) }
    }

    /// 외부 고장 주입(예: 출력 토픽 writer 충돌) → FAULT_LATCHED.
    pub fn fault(&mut self, reason: &str) {
        let c = CString::new(reason.replace('\0', "")).unwrap_or_default();
        // SAFETY: c는 NUL 종료 문자열이고 호출 동안 살아 있다.
        unsafe { eg_fault(self.h, c.as_ptr()) }
    }

    /// 로컬 운영자 reset(FAULT_LATCHED → BOOT_STOPPED). 래치가 아니면 false.
    pub fn reset_latch(&mut self) -> bool {
        // SAFETY: 값 타입 없음, 핸들만.
        unsafe { eg_reset(self.h) == 1 }
    }
}

impl Drop for EdgeGateCore {
    fn drop(&mut self) {
        // SAFETY: h는 eg_new가 만든 핸들이고 Drop은 한 번만 실행된다.
        unsafe { eg_free(self.h) }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const MS: i64 = 1_000_000;

    #[test]
    fn arm_drive_timeout_and_new_session_required() {
        let mut g = EdgeGateCore::new(false, 9, &[1]);
        let _ = g.issue_token(0);
        let o = g.open_session(100, 777, 10 * MS);
        assert!(o.accepted, "{o:?}");
        let tok = g.issue_token(20 * MS);
        let d = g.on_command(100, o.generation, 1, tok, 777, 200, 0.0, 0.0, 30 * MS);
        assert_eq!((d.accepted, d.reason.as_str()), (true, "ARMED"));
        let tok = g.issue_token(40 * MS);
        // 새 계약: 승인 전에는 비영 속도 거부
        let d = g.on_command(100, o.generation, 2, tok, 0, 200, 0.1, 0.0, 50 * MS);
        assert_eq!((d.accepted, d.reason.as_str()), (false, "NOT_APPROVED"));
        let a = g.approve_drive(1, 9, g.fault_epoch(), 1, 20_000 * MS, 55 * MS);
        assert!(a.accepted, "{a:?}");
        let d = g.on_command(100, o.generation, 3, tok, 0, 200, 0.1, 0.0, 60 * MS);
        assert_eq!((d.accepted, d.reason.as_str()), (true, "ACCEPTED"));
        assert_eq!(g.state(), State::Driving);
        // 유효기간(≤250 ms) 지난 뒤 출력은 0, 같은 세션의 다음 명령은 거부(새 세션 필요)
        let (vx, wz) = g.output(400 * MS);
        assert_eq!((vx, wz), (0.0, 0.0));
        assert_eq!(g.state(), State::TimeoutStopped);
        let tok = g.issue_token(410 * MS);
        let d = g.on_command(100, o.generation, 4, tok, 0, 200, 0.1, 0.0, 420 * MS);
        assert_eq!(
            (d.accepted, d.reason.as_str()),
            (false, "NEW_SESSION_REQUIRED")
        );
    }

    #[test]
    fn long_outage_latches_and_needs_local_reset() {
        let mut g = EdgeGateCore::new(false, 9, &[1]);
        let _ = g.issue_token(0);
        let o = g.open_session(1, 5, MS);
        let tok = g.issue_token(2 * MS);
        assert!(
            g.on_command(1, o.generation, 1, tok, 5, 200, 0.0, 0.0, 3 * MS)
                .accepted
        );
        assert!(
            g.approve_drive(1, 9, g.fault_epoch(), 1, 20_000 * MS, 4 * MS)
                .accepted
        );
        let tok = g.issue_token(4 * MS);
        assert!(
            g.on_command(1, o.generation, 2, tok, 0, 200, 0.1, 0.0, 5 * MS)
                .accepted
        );
        let _ = g.output(400 * MS);
        let _ = g.output(3000 * MS);
        assert_eq!(g.state(), State::FaultLatched);
        assert_eq!(g.last_reason(), "LINK_LOST");
        assert!(!g.open_session(2, 6, 3100 * MS).accepted);
        assert!(g.reset_latch());
        assert!(g.open_session(2, 6, 3200 * MS).accepted);
    }

    /// **회귀 시험(codex-02 P0, 2026-11-26 수정)**: DRIVING의 만료가 `output()`에서만 처리되던 결함. 만료 후 `output()` 호출 전에
    /// 새 명령이 먼저 들어오면 코어가 만료를 못 보고 수락했다(이전에는 이 시험이 "현재 동작"을 단언했다). 이제 모든 진입점이 시간 전이를
    /// 먼저 처리하므로 거부되어야 한다. 원본 C++ 시험은 `test_edge_gate_regression.cpp`.
    #[test]
    fn expired_target_is_not_revived_by_a_late_command() {
        let mut g = EdgeGateCore::new(false, 9, &[1]);
        let _ = g.issue_token(0);
        let o = g.open_session(1, 5, MS);
        let tok = g.issue_token(2 * MS);
        assert!(
            g.on_command(1, o.generation, 1, tok, 5, 200, 0.0, 0.0, 3 * MS)
                .accepted
        );
        assert!(
            g.approve_drive(1, 9, g.fault_epoch(), 1, 20_000 * MS, 4 * MS)
                .accepted
        );
        let tok = g.issue_token(5 * MS);
        assert!(
            g.on_command(1, o.generation, 2, tok, 0, 250, 0.1, 0.0, 10 * MS)
                .accepted
        ); // 만료 시각 260 ms
        let tok2 = g.issue_token(261 * MS);
        let d = g.on_command(1, o.generation, 3, tok2, 0, 250, 0.1, 0.0, 262 * MS);
        assert!(!d.accepted, "만료된 세션이 되살아남: {d:?}");
        assert_eq!(d.reason, "NEW_SESSION_REQUIRED");
        assert_ne!(g.state(), State::Driving);
    }
}
