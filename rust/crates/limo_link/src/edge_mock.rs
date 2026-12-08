//! **시험용** Edge 모의 판정기 — 실제 LIMO Edge Command Gate(C++ `limo_dist_edge`)의 규칙 일부를 흉내 내 Central 링크
//! 클라이언트를 시험하기 위한 것이다. 실차 안전 계층이 아니며, 모터·드라이버에 연결하지 않는다.
//!
//! 흉내 내는 규칙(C++ Gate 문서 EDGE_GATE_SAFETY_ANALYSIS와 같은 의미):
//! - 세션은 Open→Grant로 시작, **세대의 첫 명령은 nonce를 담은 0 명령**(재무장). 그 전의 비영 명령은 거부.
//! - echo token은 Edge가 발급한 것이어야 하고, **Edge 시계 기준** 발급 후 `max_token_age` 이내여야 한다.
//! - TTL은 `max_ttl` 이하. 마지막 유효 명령에서 TTL이 지나면 출력은 0(명령 지연이 쌓여도 오래된 명령으로 움직이지 않음).
//! - seq는 증가만. 마지막 유효 명령 후 `link_lost`가 지나면 **새 세션 필요**(같은 세대 명령은 거부, Open부터 다시).
//!
//! 순수 로직(시간은 인자로 받음) → 시간에 의존하는 규칙을 결정적으로 단위 시험할 수 있다.

use std::collections::VecDeque;
use std::time::{Duration, Instant};

use limo_session::Envelope;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Reject {
    NoSession,
    WrongSession,
    WrongGeneration,
    NotArmed,
    BadNonce,
    UnknownToken,
    TokenStale,
    TtlTooLong,
    SeqNotIncreasing,
    NewSessionRequired,
    NonFinite,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Verdict {
    Armed,
    Accepted { token_age: Duration },
    Rejected(Reject),
}

#[derive(Debug)]
pub struct EdgeGateMock {
    pub max_token_age: Duration,
    pub max_ttl: Duration,
    pub link_lost: Duration,
    /// 이 Edge 인스턴스의 부트 ID(시작마다 다름).
    pub boot: u64,
    session_id: Option<u64>,
    generation: u32,
    nonce: u64,
    armed: bool,
    latched_new_session: bool,
    last_seq: u64,
    next_token: u64,
    issued: VecDeque<(u64, Instant)>,
    last_valid: Option<(Instant, Duration, f64, f64)>,
    nonce_state: u64,
}

impl EdgeGateMock {
    pub fn new(seed: u64) -> Self {
        EdgeGateMock {
            max_token_age: Duration::from_millis(250),
            max_ttl: Duration::from_millis(250),
            link_lost: Duration::from_secs(2),
            boot: seed.rotate_left(17) ^ 0x9E37_79B9_7F4A_7C15,
            session_id: None,
            generation: 0,
            nonce: 0,
            armed: false,
            latched_new_session: false,
            last_seq: 0,
            next_token: 1,
            issued: VecDeque::with_capacity(64),
            last_valid: None,
            nonce_state: seed | 1,
        }
    }

    pub fn generation(&self) -> u32 {
        self.generation
    }

    /// Open 처리: 새 세대·nonce 발급. 래치·seq를 초기화한다.
    pub fn open(&mut self, session_id: u64) -> (u32, u64) {
        // xorshift — 시험용 nonce(보안 난수 아님; 실제 Gate의 nonce 생성과 무관).
        let mut x = self.nonce_state;
        x ^= x << 13;
        x ^= x >> 7;
        x ^= x << 17;
        self.nonce_state = x;
        self.session_id = Some(session_id);
        self.generation = self.generation.wrapping_add(1);
        self.nonce = x;
        self.armed = false;
        self.latched_new_session = false;
        self.last_seq = 0;
        self.last_valid = None;
        (self.generation, self.nonce)
    }

    /// heartbeat token 발급. 최근 64개만 기억(오래된 토큰은 자연히 "모르는 토큰" → 거부).
    pub fn issue_token(&mut self, now: Instant) -> u64 {
        let t = self.next_token;
        self.next_token += 1;
        if self.issued.len() == 64 {
            self.issued.pop_front();
        }
        self.issued.push_back((t, now));
        t
    }

    /// 주기 점검: 마지막 유효 명령 후 link_lost가 지나면 새 세션 필요 래치.
    pub fn tick(&mut self, now: Instant) {
        if let Some((t, ..)) = self.last_valid {
            if self.armed && now.saturating_duration_since(t) > self.link_lost {
                self.latched_new_session = true;
                self.armed = false;
            }
        }
    }

    pub fn on_cmd(&mut self, e: &Envelope, now: Instant) -> Verdict {
        use Reject::*;
        let Some(sid) = self.session_id else {
            return Verdict::Rejected(NoSession);
        };
        if e.session_id != sid {
            return Verdict::Rejected(WrongSession);
        }
        if e.generation != self.generation {
            return Verdict::Rejected(WrongGeneration);
        }
        if self.latched_new_session {
            return Verdict::Rejected(NewSessionRequired);
        }
        if !(e.vx.is_finite() && e.wz.is_finite()) {
            return Verdict::Rejected(NonFinite);
        }
        let Some(&(_, issued_at)) = self.issued.iter().find(|(t, _)| *t == e.echo_token) else {
            return Verdict::Rejected(UnknownToken);
        };
        let token_age = now.saturating_duration_since(issued_at);
        if token_age > self.max_token_age {
            return Verdict::Rejected(TokenStale);
        }
        let ttl = Duration::from_millis(u64::from(e.ttl_ms));
        if ttl > self.max_ttl {
            return Verdict::Rejected(TtlTooLong);
        }
        if e.seq <= self.last_seq {
            return Verdict::Rejected(SeqNotIncreasing);
        }
        if !self.armed {
            // 재무장: 0 명령 + 정확한 nonce만 허용.
            if e.vx != 0.0 || e.wz != 0.0 {
                return Verdict::Rejected(NotArmed);
            }
            if e.nonce != self.nonce {
                return Verdict::Rejected(BadNonce);
            }
            self.armed = true;
            self.last_seq = e.seq;
            self.last_valid = Some((now, ttl, 0.0, 0.0));
            return Verdict::Armed;
        }
        self.last_seq = e.seq;
        self.last_valid = Some((now, ttl, e.vx, e.wz));
        Verdict::Accepted { token_age }
    }

    /// 지금 출력해야 할 속도. 마지막 유효 명령의 TTL이 지났거나 래치 상태면 0.
    pub fn output(&self, now: Instant) -> (f64, f64) {
        match self.last_valid {
            Some((t, ttl, vx, wz)) if self.armed && now.saturating_duration_since(t) <= ttl => {
                (vx, wz)
            }
            _ => (0.0, 0.0),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn env(sid: u64, gen: u32, seq: u64, tok: u64, nonce: u64, vx: f64) -> Envelope {
        Envelope {
            session_id: sid,
            generation: gen,
            seq,
            echo_token: tok,
            nonce,
            ttl_ms: 200,
            vx,
            wz: 0.0,
        }
    }

    #[test]
    fn arm_then_accept_then_ttl_zero_then_latch() {
        let t0 = Instant::now();
        let mut g = EdgeGateMock::new(1);
        let (gen, nonce) = g.open(5);
        let tok = g.issue_token(t0);
        assert_eq!(
            g.on_cmd(&env(5, gen, 1, tok, 0, 0.1), t0),
            Verdict::Rejected(Reject::NotArmed)
        );
        assert_eq!(
            g.on_cmd(&env(5, gen, 1, tok, nonce ^ 1, 0.0), t0),
            Verdict::Rejected(Reject::BadNonce)
        );
        assert_eq!(
            g.on_cmd(&env(5, gen, 1, tok, nonce, 0.0), t0),
            Verdict::Armed
        );
        let t1 = t0 + Duration::from_millis(50);
        assert!(matches!(
            g.on_cmd(&env(5, gen, 2, tok, 0, 0.1), t1),
            Verdict::Accepted { .. }
        ));
        assert_eq!(g.output(t1), (0.1, 0.0));
        assert_eq!(
            g.output(t1 + Duration::from_millis(201)),
            (0.0, 0.0),
            "TTL 경과 → 0"
        );
        assert_eq!(
            g.on_cmd(&env(5, gen, 2, tok, 0, 0.1), t1),
            Verdict::Rejected(Reject::SeqNotIncreasing)
        );
        assert_eq!(
            g.on_cmd(
                &env(5, gen, 3, tok, 0, 0.1),
                t0 + Duration::from_millis(300)
            ),
            Verdict::Rejected(Reject::TokenStale)
        );
        g.tick(t1 + Duration::from_millis(2100));
        let tok2 = g.issue_token(t1 + Duration::from_millis(2100));
        assert_eq!(
            g.on_cmd(
                &env(5, gen, 9, tok2, 0, 0.1),
                t1 + Duration::from_millis(2100)
            ),
            Verdict::Rejected(Reject::NewSessionRequired)
        );
        let (gen2, _) = g.open(6);
        assert_eq!(
            g.on_cmd(
                &env(5, gen, 10, tok2, 0, 0.0),
                t1 + Duration::from_millis(2101)
            ),
            Verdict::Rejected(Reject::WrongSession)
        );
        assert_ne!(gen, gen2);
    }

    #[test]
    fn unknown_token_and_ttl_limit() {
        let t0 = Instant::now();
        let mut g = EdgeGateMock::new(2);
        let (gen, nonce) = g.open(1);
        assert_eq!(
            g.on_cmd(&env(1, gen, 1, 999, nonce, 0.0), t0),
            Verdict::Rejected(Reject::UnknownToken)
        );
        let tok = g.issue_token(t0);
        let mut e = env(1, gen, 1, tok, nonce, 0.0);
        e.ttl_ms = 1000;
        assert_eq!(g.on_cmd(&e, t0), Verdict::Rejected(Reject::TtlTooLong));
    }
}
