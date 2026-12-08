//! # limo_session — Central(노트북) 쪽 제어 세션 상태와 제한된 송신 큐 (std만, R2 Tokio 판의 기준선)
//!
//! ## 역할 분리
//! - **최종 명령 승인 책임은 LIMO의 C++ Edge Command Gate**에 있다(세션·세대·seq·에코 토큰·유효기간 검사).
//! - 이 크레이트는 그 반대편: Central이 "올바른 봉투를 만들 책임" — 세션 ID 생성, 세대·nonce 보관, seq 증가, 최신 heartbeat
//!   토큰을 **발행 직전에** 붙이기, 그리고 입력(추정기·센서)이 오래됐으면 명령을 만들지 않기.
//!   (Edge는 오래된 명령에 새 토큰을 붙여 보낸 것을 구별할 수 없으므로, 이 책임이 Central에 있다 — EDGE_GATE_SAFETY_ANALYSIS 참조.)
//!
//! ## Rust 학습 포인트
//! - **소유권**: [`Session`]은 상태를 소유하고, 명령 생성은 `&mut self`(배타적 빌림)로만 가능 → 두 스레드가 동시에 seq를 올리는
//!   경쟁 조건을 컴파일 단계에서 막는다. 스레드 간 공유가 필요하면 `Arc<Mutex<Session>>`처럼 명시해야 한다.
//! - **Option**: 아직 heartbeat를 받지 못했으면 토큰이 `None` → 명령 생성이 `Err`가 되어 "토큰 0" 명령이 나가지 않는다.
//! - **제한된 채널**: `std::sync::mpsc::sync_channel(cap)`은 용량이 찬 경우 `try_send`가 실패 → 오래된 것을 쌓지 않고
//!   "최신 우선"으로 버리는 정책을 구현할 수 있다([`LatestSender`]). Send/Sync: 채널 끝은 `Send`라 다른 스레드로 옮길 수 있다.

use std::sync::mpsc::{sync_channel, Receiver, SyncSender, TrySendError};
use std::time::{Duration, Instant};

/// Edge가 OpenSession으로 준 값.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Grant {
    pub generation: u32,
    pub nonce: u64,
}

/// 보낼 명령 봉투(ROS CmdEnvelope와 같은 필드). 직렬화는 상위(ROS/Zenoh) 몫.
#[derive(Debug, Clone, PartialEq)]
pub struct Envelope {
    pub session_id: u64,
    pub generation: u32,
    pub seq: u64,
    pub echo_token: u64,
    pub nonce: u64,
    pub ttl_ms: u32,
    pub vx: f64,
    pub wz: f64,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum SessionError {
    NotGranted,
    NoHeartbeat,
    HeartbeatStale { age_ms: u128 },
    InputsStale { age_ms: u128 },
    NonFinite,
}

/// Central 세션 상태.
#[derive(Debug)]
pub struct Session {
    pub session_id: u64,
    grant: Option<Grant>,
    armed: bool,
    seq: u64,
    last_token: Option<(u64, Instant)>,
    last_input: Option<Instant>,
    /// heartbeat 토큰이 이보다 오래되면 명령을 만들지 않는다(Edge의 max_cmd_age보다 작게 잡아 거부를 미리 피함).
    pub max_token_age: Duration,
    /// 추정기·센서 입력이 이보다 오래되면 명령을 만들지 않는다(오래된 데이터로 계산한 명령 방지).
    pub max_input_age: Duration,
}

impl Session {
    pub fn new(session_id: u64) -> Self {
        Session {
            session_id,
            grant: None,
            armed: false,
            seq: 0,
            last_token: None,
            last_input: None,
            max_token_age: Duration::from_millis(300),
            max_input_age: Duration::from_millis(400),
        }
    }

    pub fn on_grant(&mut self, g: Grant) {
        // 새 세대 = 새 세션: seq를 0부터, 재무장 필요. 이전 세대의 상태를 끌고 가지 않는다.
        self.grant = Some(g);
        self.armed = false;
        self.seq = 0;
    }
    pub fn on_heartbeat(&mut self, token: u64, now: Instant) {
        self.last_token = Some((token, now));
    }
    pub fn on_input(&mut self, now: Instant) {
        self.last_input = Some(now);
    }
    /// 링크 상실·정지 통보 시: 다음 명령 전에 새 세션(OpenSession)이 필요하다(Edge 기본 정책과 일치).
    pub fn invalidate(&mut self) {
        self.grant = None;
        self.armed = false;
    }

    /// 발행 직전에 호출: 검사를 통과하면 봉투를 만든다. 첫 명령은 자동으로 0속도 + nonce(무장).
    pub fn make(&mut self, vx: f64, wz: f64, now: Instant) -> Result<Envelope, SessionError> {
        let g = self.grant.ok_or(SessionError::NotGranted)?;
        let (token, t_at) = self.last_token.ok_or(SessionError::NoHeartbeat)?;
        let age = now.saturating_duration_since(t_at);
        if age > self.max_token_age {
            return Err(SessionError::HeartbeatStale {
                age_ms: age.as_millis(),
            });
        }
        if !self.armed {
            self.seq += 1;
            self.armed = true;
            return Ok(Envelope {
                session_id: self.session_id,
                generation: g.generation,
                seq: self.seq,
                echo_token: token,
                nonce: g.nonce,
                ttl_ms: 200,
                vx: 0.0,
                wz: 0.0,
            });
        }
        if !(vx.is_finite() && wz.is_finite()) {
            return Err(SessionError::NonFinite);
        }
        match self.last_input {
            Some(t) if now.saturating_duration_since(t) <= self.max_input_age => {}
            Some(t) => {
                return Err(SessionError::InputsStale {
                    age_ms: now.saturating_duration_since(t).as_millis(),
                })
            }
            None => return Err(SessionError::InputsStale { age_ms: u128::MAX }),
        }
        self.seq += 1;
        Ok(Envelope {
            session_id: self.session_id,
            generation: g.generation,
            seq: self.seq,
            echo_token: token,
            nonce: 0,
            ttl_ms: 200,
            vx,
            wz,
        })
    }
}

/// 최신 우선 송신 큐: 용량이 차면 새 항목을 넣기 위해 "가장 오래된 것"을 버리는 대신, 이번 항목을 버리고 버림 수를 센다.
/// (용량 1이면 "처리 중인 것 + 대기 1개"; 수신 쪽이 느리면 오래된 명령이 쌓이지 않는다.)
pub struct LatestSender<T> {
    tx: SyncSender<T>,
    pub dropped: u64,
}

impl<T> LatestSender<T> {
    pub fn send(&mut self, item: T) -> bool {
        match self.tx.try_send(item) {
            Ok(()) => true,
            Err(TrySendError::Full(_)) | Err(TrySendError::Disconnected(_)) => {
                self.dropped += 1;
                false
            }
        }
    }
}

pub fn bounded<T>(cap: usize) -> (LatestSender<T>, Receiver<T>) {
    let (tx, rx) = sync_channel(cap);
    (LatestSender { tx, dropped: 0 }, rx)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::thread;

    fn ready(now: Instant) -> Session {
        let mut s = Session::new(77);
        s.on_grant(Grant {
            generation: 3,
            nonce: 999,
        });
        s.on_heartbeat(10, now);
        s.on_input(now);
        s
    }

    #[test]
    fn first_command_arms_with_zero_and_nonce() {
        let now = Instant::now();
        let mut s = ready(now);
        let e = s.make(0.1, 0.0, now).expect("arm");
        assert_eq!((e.vx, e.nonce, e.seq, e.generation), (0.0, 999, 1, 3));
        let e2 = s.make(0.1, 0.0, now).expect("drive");
        assert_eq!((e2.vx, e2.nonce, e2.seq), (0.1, 0, 2));
    }

    #[test]
    fn refuses_without_grant_heartbeat_or_fresh_inputs() {
        let now = Instant::now();
        assert_eq!(
            Session::new(1).make(0.1, 0.0, now),
            Err(SessionError::NotGranted)
        );
        let mut s = Session::new(1);
        s.on_grant(Grant {
            generation: 1,
            nonce: 5,
        });
        assert_eq!(s.make(0.1, 0.0, now), Err(SessionError::NoHeartbeat));
        let mut s = ready(now);
        s.make(0.0, 0.0, now).expect("arm");
        let later = now + Duration::from_millis(500);
        s.on_heartbeat(11, later);
        assert!(matches!(
            s.make(0.1, 0.0, later),
            Err(SessionError::InputsStale { .. })
        ));
        s.on_input(later);
        assert!(s
            .make(0.1, 0.0, later + Duration::from_millis(400))
            .is_err()); // 토큰 300 ms 초과
        assert_eq!(s.make(f64::NAN, 0.0, later), Err(SessionError::NonFinite));
    }

    #[test]
    fn invalidate_requires_new_grant_and_resets_seq() {
        let now = Instant::now();
        let mut s = ready(now);
        s.make(0.0, 0.0, now).expect("arm");
        s.make(0.1, 0.0, now).expect("drive");
        s.invalidate();
        assert_eq!(s.make(0.1, 0.0, now), Err(SessionError::NotGranted));
        s.on_grant(Grant {
            generation: 4,
            nonce: 1,
        });
        let e = s.make(0.1, 0.0, now).expect("re-arm");
        assert_eq!((e.seq, e.generation, e.vx), (1, 4, 0.0));
    }

    #[test]
    fn bounded_queue_drops_when_consumer_is_slow_and_crosses_threads() {
        let (mut tx, rx) = bounded::<u64>(1);
        // 소비자 스레드: 느리게 처리. rx는 Send라 다른 스레드로 소유권 이동(move).
        let h = thread::spawn(move || {
            let mut got = Vec::new();
            while let Ok(v) = rx.recv_timeout(Duration::from_millis(300)) {
                got.push(v);
                thread::sleep(Duration::from_millis(5));
            }
            got
        });
        for i in 0..200u64 {
            tx.send(i);
        }
        let dropped = tx.dropped;
        drop(tx); // 송신 끝을 닫아 소비자가 끝나게
        let got = h.join().expect("join");
        assert!(dropped > 0, "slow consumer must cause drops");
        assert_eq!(got.len() as u64 + dropped, 200);
        assert!(
            got.windows(2).all(|w| w[0] < w[1]),
            "order preserved among delivered items"
        );
    }
}
