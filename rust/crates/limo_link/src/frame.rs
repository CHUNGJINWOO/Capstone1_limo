//! 링크 프레임 형식 `LLK4` — 고정 길이 little-endian 필드 + 끝 4바이트 CRC32.
//!
//! 왜 serde 같은 범용 직렬화를 쓰지 않나: 필드가 몇 개뿐이고, 네트워크에서 받은 바이트를 **길이·CRC·종류를 먼저 검사한 뒤에만**
//! 해석하고 싶다(손상·위조 입력 방어). 의존성도 줄어든다. `limo_wire::crc32`(zlib과 같은 CRC)를 재사용한다.
//!
//! 레이아웃: `"LLK3"`(4) | kind(1) | 0(3) | 본문(kind별 고정 길이) | crc32(앞 전체)(4)

use limo_session::Envelope;

/// 형식 버전 겸용 매직. 버전이 다른 프레임은 서로 해석하지 못하고 매직 불일치로 거부된다(구버전 상대와는 통신하지 않는다).
///  - LLK1 → LLK2: Hb에 Edge 상태(`state`)·정지 원인(`cause`) 추가.
///  - LLK3 → LLK4: Approve에 승인 출처(`issuer`) 추가 — Edge가 "통신 주체"와 "승인 권한"을 구분해 등록된 출처만 받는다.
///  - LLK2 → LLK3: Hb에 정지 세대(`fault_epoch`)·승인 여부(`approved`) 추가, **Approve 프레임(kind 5) 추가** —
///    주행 승인을 Edge 코어가 직접 검증하게 하는 계약 보강(2026-11-26, codex-02 검토 반영).
const MAGIC: &[u8; 4] = b"LLK4";

/// `Hb.state` 값 — C++ `EdgeHeartbeat.state`(= `limo_dist_edge::State`)와 같은 숫자. 바꾸지 말 것.
pub mod edge_state {
    pub const BOOT_STOPPED: u8 = 0;
    pub const SESSION_PENDING: u8 = 1;
    pub const ARMED: u8 = 2;
    pub const DRIVING: u8 = 3;
    pub const TIMEOUT_STOPPED: u8 = 4;
    pub const FAULT_LATCHED: u8 = 5;
}

/// `Hb.cause` 값 — 정지의 원인 분류. Central의 "자동 재무장 허용 여부" 판단 근거다.
pub mod stop_cause {
    /// 정지 상태가 아님.
    pub const NONE: u8 = 0;
    /// 통신 문제(명령이 제때 오지 않음: CMD_TIMEOUT, LINK_LOST). 통신이 복구되면 자동으로 새 세션을 열 수 있다.
    pub const COMMS: u8 = 1;
    /// 안전 정지(로컬 입력 정지, 외부 writer 충돌, 비정상 값 등). 자동 재개 금지 — 새 주행 승인 필요.
    pub const SAFETY: u8 = 2;
}

/// 링크에서 오가는 메시지 4종. 방향: Open·Cmd = Central→Edge, Grant·Hb = Edge→Central.
#[derive(Debug, Clone, PartialEq)]
pub enum Frame {
    /// 세션 요청(새 세션 ID). Edge는 새 세대(generation)와 nonce로 응답한다.
    Open { session_id: u64 },
    /// 세션 승인. 이 세대의 첫 명령은 nonce를 담은 0 명령(재무장)이어야 한다.
    Grant {
        boot: u64,
        session_id: u64,
        generation: u32,
        nonce: u64,
    },
    /// Edge heartbeat. token은 Edge가 발급 시각을 기억하는 일련번호 → Central이 명령에 되돌려 보내면(echo) Edge가
    /// **자기 시계만으로** 왕복 시간을 잰다(두 컴퓨터 시계를 비교하지 않음).
    /// boot: Edge 프로세스 시작마다 바뀌는 값. Grant 직전에 보낸(이전 세대) heartbeat가 Grant 뒤에 도착하는 경우(경쟁)와
    /// Edge 재시작을 구별하는 데 쓴다 — 같은 boot의 더 낮은 세대는 "늦게 도착한 옛 heartbeat", 다른 boot는 "재시작".
    ///
    /// state·cause: Edge 게이트 상태(`edge_state`)와 정지 원인(`stop_cause`). Central은 이 값으로 "통신 복구만 하면 되는
    /// 정지"와 "새 주행 승인이 필요한 안전 정지"를 구별한다.
    Hb {
        boot: u64,
        generation: u32,
        token: u64,
        state: u8,
        cause: u8,
        /// Edge 정지 세대: 정지 이벤트마다 증가. 승인은 이 값에 묶인다.
        fault_epoch: u32,
        /// 지금 유효한 주행 승인이 있는가(Edge 코어의 판단).
        approved: bool,
    },
    /// 주행 승인 요청(Central → Edge). 요청자가 본 `boot`·`fault_epoch`를 그대로 싣는다 — Edge 코어가 지금 값과 대조해
    /// 정지 뒤에 도착한 옛 승인, 다른 부팅 대상 승인, 번호 재사용(`approval_epoch`가 단조 증가가 아님)을 거부한다.
    /// 이 프레임의 **발급 권한**은 Mission Admission에 있고 Central 링크는 전달만 한다.
    Approve {
        /// 승인 출처(Mission Admission 역할 식별자). Edge가 allowlist로 검사한다. 서명이 없는 라벨이라 인증은 아니다(R-8).
        issuer: u64,
        boot: u64,
        fault_epoch: u32,
        approval_epoch: u64,
        valid_ms: u32,
    },
    /// 속도 명령 봉투(limo_session이 만든 값 그대로).
    Cmd(Envelope),
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum FrameError {
    Length(usize),
    Magic,
    Crc,
    Kind(u8),
}

fn body_len(kind: u8) -> Option<usize> {
    match kind {
        1 => Some(8),
        2 => Some(8 + 8 + 4 + 8),
        3 => Some(8 + 4 + 8 + 1 + 1 + 4 + 1),
        5 => Some(8 + 8 + 4 + 8 + 4),
        4 => Some(8 + 4 + 8 + 8 + 8 + 4 + 8 + 8),
        _ => None,
    }
}

/// 프레임을 바이트로 만든다. 출력은 새 Vec(소유권을 호출자에게 넘김).
pub fn encode(f: &Frame) -> Vec<u8> {
    let mut b = Vec::with_capacity(80);
    b.extend_from_slice(MAGIC);
    let kind = match f {
        Frame::Open { .. } => 1u8,
        Frame::Grant { .. } => 2,
        Frame::Hb { .. } => 3,
        Frame::Cmd(_) => 4,
        Frame::Approve { .. } => 5,
    };
    b.extend_from_slice(&[kind, 0, 0, 0]);
    match f {
        Frame::Open { session_id } => b.extend_from_slice(&session_id.to_le_bytes()),
        Frame::Grant {
            boot,
            session_id,
            generation,
            nonce,
        } => {
            b.extend_from_slice(&boot.to_le_bytes());
            b.extend_from_slice(&session_id.to_le_bytes());
            b.extend_from_slice(&generation.to_le_bytes());
            b.extend_from_slice(&nonce.to_le_bytes());
        }
        Frame::Hb {
            boot,
            generation,
            token,
            state,
            cause,
            fault_epoch,
            approved,
        } => {
            b.extend_from_slice(&boot.to_le_bytes());
            b.extend_from_slice(&generation.to_le_bytes());
            b.extend_from_slice(&token.to_le_bytes());
            b.extend_from_slice(&[*state, *cause]);
            b.extend_from_slice(&fault_epoch.to_le_bytes());
            b.push(u8::from(*approved));
        }
        Frame::Approve {
            issuer,
            boot,
            fault_epoch,
            approval_epoch,
            valid_ms,
        } => {
            b.extend_from_slice(&issuer.to_le_bytes());
            b.extend_from_slice(&boot.to_le_bytes());
            b.extend_from_slice(&fault_epoch.to_le_bytes());
            b.extend_from_slice(&approval_epoch.to_le_bytes());
            b.extend_from_slice(&valid_ms.to_le_bytes());
        }
        Frame::Cmd(e) => {
            b.extend_from_slice(&e.session_id.to_le_bytes());
            b.extend_from_slice(&e.generation.to_le_bytes());
            b.extend_from_slice(&e.seq.to_le_bytes());
            b.extend_from_slice(&e.echo_token.to_le_bytes());
            b.extend_from_slice(&e.nonce.to_le_bytes());
            b.extend_from_slice(&e.ttl_ms.to_le_bytes());
            b.extend_from_slice(&e.vx.to_le_bytes());
            b.extend_from_slice(&e.wz.to_le_bytes());
        }
    }
    let c = limo_wire::crc32(&b);
    b.extend_from_slice(&c.to_le_bytes());
    b
}

/// 앞에서부터 순서대로 읽는 작은 커서. 길이는 decode가 미리 확인했으므로 범위 밖 접근은 없다.
struct Rd<'a> {
    b: &'a [u8],
    i: usize,
}

impl Rd<'_> {
    fn take<const N: usize>(&mut self) -> [u8; N] {
        let mut a = [0u8; N];
        a.copy_from_slice(&self.b[self.i..self.i + N]);
        self.i += N;
        a
    }
    fn u32(&mut self) -> u32 {
        u32::from_le_bytes(self.take())
    }
    fn u64(&mut self) -> u64 {
        u64::from_le_bytes(self.take())
    }
    fn f64(&mut self) -> f64 {
        f64::from_le_bytes(self.take())
    }
}

/// 바이트를 검사·해석한다. 검사 순서: 최소 길이 → 매직 → 종류별 정확한 길이 → CRC → 필드 해석.
pub fn decode(b: &[u8]) -> Result<Frame, FrameError> {
    if b.len() < 12 {
        return Err(FrameError::Length(b.len()));
    }
    if &b[0..4] != MAGIC {
        return Err(FrameError::Magic);
    }
    let kind = b[4];
    let need = body_len(kind).ok_or(FrameError::Kind(kind))? + 12;
    if b.len() != need {
        return Err(FrameError::Length(b.len()));
    }
    let crc = u32::from_le_bytes([b[need - 4], b[need - 3], b[need - 2], b[need - 1]]);
    if limo_wire::crc32(&b[..need - 4]) != crc || b[5..8] != [0, 0, 0] {
        return Err(FrameError::Crc);
    }
    let mut r = Rd { b, i: 8 };
    Ok(match kind {
        1 => Frame::Open {
            session_id: r.u64(),
        },
        2 => Frame::Grant {
            boot: r.u64(),
            session_id: r.u64(),
            generation: r.u32(),
            nonce: r.u64(),
        },
        3 => Frame::Hb {
            boot: r.u64(),
            generation: r.u32(),
            token: r.u64(),
            state: r.take::<1>()[0],
            cause: r.take::<1>()[0],
            fault_epoch: r.u32(),
            // 0/1 이외의 값은 손상으로 보고 거부해야 하지만 CRC가 이미 통과했으므로 "0이 아니면 승인"으로 해석하지 않고 1만 true로 본다.
            approved: r.take::<1>()[0] == 1,
        },
        5 => Frame::Approve {
            issuer: r.u64(),
            boot: r.u64(),
            fault_epoch: r.u32(),
            approval_epoch: r.u64(),
            valid_ms: r.u32(),
        },
        _ => Frame::Cmd(Envelope {
            session_id: r.u64(),
            generation: r.u32(),
            seq: r.u64(),
            echo_token: r.u64(),
            nonce: r.u64(),
            ttl_ms: r.u32(),
            vx: r.f64(),
            wz: r.f64(),
        }),
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn samples() -> Vec<Frame> {
        vec![
            Frame::Open { session_id: 7 },
            Frame::Grant {
                boot: 11,
                session_id: 7,
                generation: 3,
                nonce: 0xDEAD_BEEF,
            },
            Frame::Hb {
                boot: 11,
                generation: 3,
                token: 42,
                state: edge_state::DRIVING,
                cause: stop_cause::NONE,
                fault_epoch: 5,
                approved: true,
            },
            Frame::Approve {
                issuer: 77,
                boot: 11,
                fault_epoch: 5,
                approval_epoch: 1 << 33,
                valid_ms: 3000,
            },
            Frame::Cmd(Envelope {
                session_id: 7,
                generation: 3,
                seq: 9,
                echo_token: 42,
                nonce: 0,
                ttl_ms: 200,
                vx: 0.1,
                wz: -0.2,
            }),
        ]
    }

    #[test]
    fn round_trip() {
        for f in samples() {
            assert_eq!(decode(&encode(&f)), Ok(f));
        }
    }

    #[test]
    fn every_bit_flip_and_truncation_rejected() {
        for f in samples() {
            let b = encode(&f);
            for i in 0..b.len() {
                for bit in 0..8 {
                    let mut c = b.clone();
                    c[i] ^= 1 << bit;
                    assert!(decode(&c).is_err(), "{f:?} byte {i} bit {bit}");
                }
            }
            for n in 0..b.len() {
                assert!(decode(&b[..n]).is_err());
            }
        }
    }
}
