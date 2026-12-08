//! 차등 적합성 시험(differential conformance): 같은 시나리오를 **실제 C++ `EdgeGateCore`**(`edge_gate_sys`로 링크한 기준)와
//! Rust 시험용 `EdgeGateMock`에 넣어 판정을 비교한다.
//!
//! ## 왜 필요한가
//! `EdgeGateMock`은 C++ Edge Command Gate를 "흉내" 낸 것이라 규칙이 어긋날 수 있다. 어긋난 채로 Central 쪽 시험이 통과하면
//! "실제 Gate에서도 된다"는 잘못된 안심을 준다. 이 시험은 어긋남을 **숨기지 않고 목록으로 고정**한다.
//!   - 시험이 통과하려면 "관측된 불일치 집합 == KNOWN_DIVERGENCES"여야 한다.
//!   - 모의가 고쳐져 불일치가 사라지거나, C++ 코어가 바뀌어 새 불일치가 생기면 시험이 실패하여 검토를 강제한다.
//!
//! ## 시간
//! 두 구현 모두 가상 시간(기준 시각 + ms)으로 구동한다 → 결정적(재현 가능), 실제 대기 없음.
//!
//! ## 실행
//! `cargo test -p limo_link --test gate_conformance` — 실제 C++ 코어는 `edge_gate_sys` FFI로 같은 프로세스에 링크된다(별도
//! 실행 파일·환경 변수 불필요). 보고서 JSON은 `LIMO_CONFORMANCE_REPORT`가 가리키는 **새** 경로에 쓴다(기존 파일 덮어쓰기 금지).
//!
//! ## 한계
//! 판정 규칙(상태기계) 비교이다. ROS 토픽·Zenoh 전송·실제 모터 경로는 포함하지 않는다. 실차 안전 검증이 아니다.

use std::io::{BufRead, BufReader, Write};
use std::process::{Child, ChildStdin, ChildStdout, Command, Stdio};
use std::time::{Duration, Instant};

use edge_gate_sys::EdgeGateCore;
use limo_link::edge_mock::{EdgeGateMock, Reject, Verdict};
use limo_session::Envelope;

/// 단계 결과: 사람이 읽는 라벨, 수락 여부, 사유 코드(구현마다 이름이 다를 수 있음).
#[derive(Debug, Clone, PartialEq)]
struct Step {
    label: String,
    ok: bool,
    why: String,
}

/// 두 구현이 같은 시나리오 코드로 구동되도록 하는 공통 인터페이스. 시간은 시나리오 기준 0 ms부터의 ms.
trait Gate {
    fn token(&mut self, ms: u64) -> u64;
    /// 세션 열기. 반환: (수락 여부, 세대, 이 세션 무장에 쓸 nonce, 사유).
    fn open(&mut self, ms: u64, sid: u64) -> (bool, u32, u64, String);
    fn cmd(&mut self, ms: u64, e: &Envelope) -> (bool, String);
    /// 출력이 0이 아닌가(가속 제한 때문에 값 자체가 아니라 0/비0만 비교한다).
    fn out_nonzero(&mut self, ms: u64) -> bool;
    /// 로컬 운영자 reset(실제 Gate의 reset_latch). 모의에는 없으므로 false.
    fn reset(&mut self) -> bool;
}

// ------------------------------------------------------------------------------------------------ 실제 코어(FFI) 구동기

/// 원본 C++ `EdgeGateCore`(edge_gate_sys FFI). 시나리오 시각 ms를 나노초 단조 시각으로 그대로 넘긴다.
struct RealCore {
    g: EdgeGateCore,
    approvals: u64,
}

const NS: i64 = 1_000_000; // 1 ms = 1,000,000 ns

impl Gate for RealCore {
    fn token(&mut self, ms: u64) -> u64 {
        self.g.issue_token(ms as i64 * NS)
    }
    fn open(&mut self, ms: u64, sid: u64) -> (bool, u32, u64, String) {
        let nonce = 0xA5A5_0000 + sid; // 시험용 고정 nonce (코어는 호출자가 정한다; 멱등 재전송이면 코어가 돌려준 값이 우선)
        let r = self.g.open_session(sid, nonce, ms as i64 * NS);
        (
            r.accepted,
            r.generation,
            if r.nonce != 0 { r.nonce } else { nonce },
            r.reason,
        )
    }
    fn cmd(&mut self, ms: u64, e: &Envelope) -> (bool, String) {
        let d = self.g.on_command(
            e.session_id,
            e.generation,
            e.seq,
            e.echo_token,
            e.nonce,
            e.ttl_ms,
            e.vx,
            e.wz,
            ms as i64 * NS,
        );
        // 비교 대상은 "판정 규칙"이다. 레거시 모의에는 주행 승인 개념이 없으므로(항상 허용), 무장이 성공한 직후 같은 시각에
        // 승인을 자동으로 넣어 승인 부재가 모든 비영 명령의 차이로 번지지 않게 한다. 승인 계약 자체는 C++ 계약 시험·체인 시험에서 본다.
        if d.accepted && (d.reason == "ARMED" || d.reason == "REARMED") {
            self.approvals += 1;
            let fe = self.g.fault_epoch();
            let _ = self
                .g
                .approve_drive(9, 9, fe, self.approvals, 60_000 * NS, ms as i64 * NS);
        }
        (d.accepted, d.reason)
    }
    fn out_nonzero(&mut self, ms: u64) -> bool {
        let (vx, wz) = self.g.output(ms as i64 * NS);
        vx != 0.0 || wz != 0.0
    }
    fn reset(&mut self) -> bool {
        self.g.reset_latch()
    }
}

// ------------------------------------------------------------------------------------------------ 별도 프로세스 기준(FFI 교차 확인용)

/// 같은 C++ 코어를 **별도 프로세스**(scripts/distributed/interop/edge_gate_oracle)로 구동한다. FFI 래퍼(shim·Rust 경계)가 판정을
/// 왜곡하지 않는지 독립적으로 확인하기 위한 것이다(`ffi_core_equals_process_oracle`, 기본 무시).
struct ProcessOracle {
    child: Child,
    tx: ChildStdin,
    rx: BufReader<ChildStdout>,
    approvals: u64,
}

impl ProcessOracle {
    fn start() -> ProcessOracle {
        let path = std::env::var("LIMO_EDGE_ORACLE")
            .expect("LIMO_EDGE_ORACLE 필요: scripts/distributed/interop/build_oracle.sh <새 폴더>로 빌드한 edge_gate_oracle 경로");
        let mut child = Command::new(path)
            .stdin(Stdio::piped())
            .stdout(Stdio::piped())
            .spawn()
            .expect("oracle 실행");
        let tx = child.stdin.take().expect("stdin");
        let rx = BufReader::new(child.stdout.take().expect("stdout"));
        ProcessOracle {
            child,
            tx,
            rx,
            approvals: 0,
        }
    }
    fn ask(&mut self, line: &str) -> Vec<String> {
        writeln!(self.tx, "{line}").expect("write");
        self.tx.flush().expect("flush");
        let mut resp = String::new();
        self.rx.read_line(&mut resp).expect("read");
        resp.split_whitespace().map(str::to_string).collect()
    }
}

impl Drop for ProcessOracle {
    fn drop(&mut self) {
        let _ = writeln!(self.tx, "quit");
        let _ = self.child.wait();
    }
}

impl Gate for ProcessOracle {
    fn token(&mut self, ms: u64) -> u64 {
        self.ask(&format!("tok {}", ms as i64 * NS))[1]
            .parse()
            .expect("tok")
    }
    fn open(&mut self, ms: u64, sid: u64) -> (bool, u32, u64, String) {
        let nonce = 0xA5A5_0000 + sid;
        let r = self.ask(&format!("open {} {sid} {nonce}", ms as i64 * NS));
        let reply_nonce: u64 = r[3].parse().expect("nonce");
        (
            r[1] == "1",
            r[2].parse().expect("gen"),
            if reply_nonce != 0 { reply_nonce } else { nonce },
            r[4].clone(),
        )
    }
    fn cmd(&mut self, ms: u64, e: &Envelope) -> (bool, String) {
        let r = self.ask(&format!(
            "cmd {} {} {} {} {} {} {} {} {}",
            ms as i64 * NS,
            e.session_id,
            e.generation,
            e.seq,
            e.echo_token,
            e.nonce,
            e.ttl_ms,
            e.vx,
            e.wz
        ));
        let (ok, why) = (r[1] == "1", r[2].clone());
        if ok && (why == "ARMED" || why == "REARMED") {
            // RealCore와 같은 규칙: 무장 직후 같은 시각에 승인(현재 fault_epoch는 oracle의 `epoch` 명령으로 읽는다).
            self.approvals += 1;
            let fe: u32 = self.ask("epoch")[1].parse().expect("epoch");
            let _ = self.ask(&format!(
                "approve {} 9 9 {fe} {} {}",
                ms as i64 * NS,
                self.approvals,
                60_000
            ));
        }
        (ok, why)
    }
    fn out_nonzero(&mut self, ms: u64) -> bool {
        let r = self.ask(&format!("out {}", ms as i64 * NS));
        r[1].parse::<f64>().expect("vx") != 0.0 || r[2].parse::<f64>().expect("wz") != 0.0
    }
    fn reset(&mut self) -> bool {
        self.ask("reset")[1] == "1"
    }
}

// ------------------------------------------------------------------------------------------------ mock 구동기

struct Mock {
    g: EdgeGateMock,
    t0: Instant,
}

impl Mock {
    fn new() -> Mock {
        Mock {
            g: EdgeGateMock::new(7),
            t0: Instant::now(),
        }
    }
    fn at(&self, ms: u64) -> Instant {
        self.t0 + Duration::from_millis(ms)
    }
}

impl Gate for Mock {
    fn token(&mut self, ms: u64) -> u64 {
        let t = self.at(ms);
        self.g.issue_token(t)
    }
    fn open(&mut self, _ms: u64, sid: u64) -> (bool, u32, u64, String) {
        // 모의는 Open을 항상 수락한다(거부 규칙이 없음) — 이것이 실제 Gate와의 차이 중 하나.
        let (gen, nonce) = self.g.open(sid);
        (true, gen, nonce, "SESSION_OPENED".into())
    }
    fn cmd(&mut self, ms: u64, e: &Envelope) -> (bool, String) {
        let now = self.at(ms);
        self.g.tick(now);
        match self.g.on_cmd(e, now) {
            Verdict::Armed => (true, "ARMED".into()),
            Verdict::Accepted { .. } => (true, "ACCEPTED".into()),
            Verdict::Rejected(r) => (false, reject_name(r).into()),
        }
    }
    fn out_nonzero(&mut self, ms: u64) -> bool {
        let now = self.at(ms);
        self.g.tick(now);
        let (vx, wz) = self.g.output(now);
        vx != 0.0 || wz != 0.0
    }
    fn reset(&mut self) -> bool {
        false
    }
}

/// 모의의 거부 사유를 C++ 코어의 사유 이름으로 옮긴다(이름이 갈라지는 경우만 합친다).
fn reject_name(r: Reject) -> &'static str {
    match r {
        Reject::NoSession => "NO_SESSION",
        Reject::WrongSession | Reject::WrongGeneration => "OLD_SESSION",
        Reject::NotArmed | Reject::BadNonce => "ARM_REQUIRES_ZERO_AND_NONCE",
        Reject::UnknownToken => "UNKNOWN_TOKEN",
        Reject::TokenStale => "STALE_TOKEN",
        Reject::TtlTooLong => "TTL_TOO_LONG",
        Reject::SeqNotIncreasing => "STALE_SEQ",
        Reject::NewSessionRequired => "NEW_SESSION_REQUIRED",
        Reject::NonFinite => "NON_FINITE",
    }
}

// ------------------------------------------------------------------------------------------------ 시나리오

fn env(sid: u64, gen: u32, seq: u64, tok: u64, nonce: u64, ttl: u32, vx: f64) -> Envelope {
    Envelope {
        session_id: sid,
        generation: gen,
        seq,
        echo_token: tok,
        nonce,
        ttl_ms: ttl,
        vx,
        wz: 0.0,
    }
}

/// 세션 열기 + 무장(0 명령 + nonce)까지 진행하고 (sid, gen, 다음 seq)를 돌려준다. 시각 0~30 ms 사용.
fn start(g: &mut dyn Gate, steps: &mut Vec<Step>, tag: &str, sid: u64) -> (u32, u64) {
    let _ = g.token(0);
    let (ok, gen, nonce, why) = g.open(10, sid);
    steps.push(Step {
        label: format!("{tag}.open"),
        ok,
        why,
    });
    let tok = g.token(20);
    let (ok, why) = g.cmd(30, &env(sid, gen, 1, tok, nonce, 200, 0.0));
    steps.push(Step {
        label: format!("{tag}.arm"),
        ok,
        why,
    });
    (gen, 2)
}

fn push(steps: &mut Vec<Step>, label: &str, r: (bool, String)) {
    steps.push(Step {
        label: label.into(),
        ok: r.0,
        why: r.1,
    });
}

/// 모든 시나리오를 실행해 단계 결과 목록을 돌려준다. 같은 코드가 oracle과 mock 양쪽에 쓰인다.
fn scenarios(mut mk: impl FnMut() -> Box<dyn Gate>) -> Vec<Step> {
    let mut s = Vec::new();

    // S1 정상: 무장 → 구동 → 출력 비영 → TTL 경과 후 출력 0
    {
        let mut g = mk();
        let (gen, seq) = start(&mut *g, &mut s, "s1", 100);
        let tok = g.token(40);
        push(
            &mut s,
            "s1.drive",
            g.cmd(60, &env(100, gen, seq, tok, 0, 200, 0.1)),
        );
        // 가속 제한 때문에 첫 호출(dt=0)은 0일 수 있어 여러 번 불러 비영을 확인
        let _ = g.out_nonzero(80);
        let _ = g.out_nonzero(120);
        let nz = g.out_nonzero(160);
        s.push(Step {
            label: "s1.out_nonzero_while_valid".into(),
            ok: nz,
            why: String::new(),
        });
        let nz = g.out_nonzero(600);
        s.push(Step {
            label: "s1.out_zero_after_ttl".into(),
            ok: !nz,
            why: String::new(),
        });
    }
    // S2 잘못된 세션·세대
    {
        let mut g = mk();
        let (gen, seq) = start(&mut *g, &mut s, "s2", 100);
        let tok = g.token(40);
        push(
            &mut s,
            "s2.wrong_session",
            g.cmd(60, &env(999, gen, seq, tok, 0, 200, 0.1)),
        );
        push(
            &mut s,
            "s2.wrong_generation",
            g.cmd(60, &env(100, gen + 1, seq, tok, 0, 200, 0.1)),
        );
    }
    // S3 재전송(같은 seq)
    {
        let mut g = mk();
        let (gen, seq) = start(&mut *g, &mut s, "s3", 100);
        let tok = g.token(40);
        push(
            &mut s,
            "s3.first",
            g.cmd(60, &env(100, gen, seq, tok, 0, 200, 0.1)),
        );
        push(
            &mut s,
            "s3.replay_same_seq",
            g.cmd(70, &env(100, gen, seq, tok, 0, 200, 0.1)),
        );
        push(
            &mut s,
            "s3.older_seq",
            g.cmd(80, &env(100, gen, seq - 1, tok, 0, 200, 0.1)),
        );
    }
    // S4 토큰 나이: 310 ms(실제 Gate 상한 400, 모의 상한 250), 450 ms(둘 다 거부)
    {
        let mut g = mk();
        let (gen, seq) = start(&mut *g, &mut s, "s4", 100);
        let tok = g.token(40);
        push(
            &mut s,
            "s4.token_age_310ms",
            g.cmd(350, &env(100, gen, seq, tok, 0, 200, 0.1)),
        );
        push(
            &mut s,
            "s4.token_age_460ms",
            g.cmd(500, &env(100, gen, seq + 1, tok, 0, 200, 0.1)),
        );
    }
    // S5 세션 열기 전에 발급된 토큰으로 무장 시도
    {
        let mut g = mk();
        let old_tok = g.token(5);
        let (ok, gen, nonce, why) = g.open(10, 100);
        s.push(Step {
            label: "s5.open".into(),
            ok,
            why,
        });
        push(
            &mut s,
            "s5.arm_with_pre_session_token",
            g.cmd(30, &env(100, gen, 1, old_tok, nonce, 200, 0.0)),
        );
    }
    // S6 무장 규칙: 비영 먼저, 잘못된 nonce
    {
        let mut g = mk();
        let _ = g.token(0);
        let (_, gen, nonce, _) = g.open(10, 100);
        let tok = g.token(20);
        push(
            &mut s,
            "s6.nonzero_before_arm",
            g.cmd(30, &env(100, gen, 1, tok, nonce, 200, 0.1)),
        );
        push(
            &mut s,
            "s6.wrong_nonce",
            g.cmd(40, &env(100, gen, 2, tok, nonce + 1, 200, 0.0)),
        );
        push(
            &mut s,
            "s6.correct_arm",
            g.cmd(50, &env(100, gen, 3, tok, nonce, 200, 0.0)),
        );
    }
    // S7 속도·TTL 범위
    {
        let mut g = mk();
        let (gen, seq) = start(&mut *g, &mut s, "s7", 100);
        let tok = g.token(40);
        push(
            &mut s,
            "s7.vx_over_limit_0.3",
            g.cmd(60, &env(100, gen, seq, tok, 0, 200, 0.3)),
        );
        push(
            &mut s,
            "s7.vx_negative",
            g.cmd(62, &env(100, gen, seq + 1, tok, 0, 200, -0.05)),
        );
        push(
            &mut s,
            "s7.ttl_280ms",
            g.cmd(64, &env(100, gen, seq + 2, tok, 0, 280, 0.1)),
        );
        push(
            &mut s,
            "s7.ttl_zero",
            g.cmd(66, &env(100, gen, seq + 3, tok, 0, 0, 0.1)),
        );
        push(
            &mut s,
            "s7.ttl_400ms",
            g.cmd(68, &env(100, gen, seq + 4, tok, 0, 400, 0.1)),
        );
    }
    // S8 TTL 만료 직후(같은 세션)에 오는 명령
    {
        let mut g = mk();
        let (gen, seq) = start(&mut *g, &mut s, "s8", 100);
        let tok = g.token(40);
        push(
            &mut s,
            "s8.drive",
            g.cmd(60, &env(100, gen, seq, tok, 0, 200, 0.1)),
        );
        let _ = g.out_nonzero(400); // TTL 만료 → 정지 상태로 전이(두 구현 모두 output/tick 호출 시점에 전이)
        let tok2 = g.token(410);
        push(
            &mut s,
            "s8.cmd_after_timeout_same_session",
            g.cmd(430, &env(100, gen, seq + 1, tok2, 0, 200, 0.1)),
        );
    }
    // S9 정지 후 새 세션: 짧은 정지(≤2 s) 뒤 Open → 무장 → 구동
    {
        let mut g = mk();
        let (gen, seq) = start(&mut *g, &mut s, "s9", 100);
        let tok = g.token(40);
        push(
            &mut s,
            "s9.drive",
            g.cmd(60, &env(100, gen, seq, tok, 0, 200, 0.1)),
        );
        let _ = g.out_nonzero(400);
        let (ok, gen2, nonce2, why) = g.open(500, 101);
        s.push(Step {
            label: "s9.reopen_after_short_timeout".into(),
            ok,
            why,
        });
        let tok3 = g.token(510);
        push(
            &mut s,
            "s9.rearm_new_session",
            g.cmd(520, &env(101, gen2, 1, tok3, nonce2, 200, 0.0)),
        );
        let tok4 = g.token(530);
        push(
            &mut s,
            "s9.drive_new_session",
            g.cmd(540, &env(101, gen2, 2, tok4, 0, 200, 0.1)),
        );
    }
    // S10 긴 단절(3 s) 뒤 새 세션: 실제 Gate는 래치(LINK_LOST) → 로컬 reset 필요
    {
        let mut g = mk();
        let (gen, seq) = start(&mut *g, &mut s, "s10", 100);
        let tok = g.token(40);
        push(
            &mut s,
            "s10.drive",
            g.cmd(60, &env(100, gen, seq, tok, 0, 200, 0.1)),
        );
        let _ = g.out_nonzero(400);
        let _ = g.out_nonzero(3000);
        let (ok, _, _, why) = g.open(3100, 101);
        s.push(Step {
            label: "s10.reopen_after_3s_outage".into(),
            ok,
            why,
        });
        let reset_ok = g.reset();
        s.push(Step {
            label: "s10.local_reset_available".into(),
            ok: reset_ok,
            why: String::new(),
        });
        let (ok, _, _, why) = g.open(3200, 102);
        s.push(Step {
            label: "s10.reopen_after_reset".into(),
            ok,
            why,
        });
    }
    // S11 무장만 하고 명령이 없는 채로 오래 두기(ARMED 유휴) 뒤 새 세션
    {
        let mut g = mk();
        let _ = start(&mut *g, &mut s, "s11", 100);
        let _ = g.out_nonzero(5000);
        let (ok, _, _, why) = g.open(5100, 101);
        s.push(Step {
            label: "s11.reopen_after_armed_idle_5s".into(),
            ok,
            why,
        });
        let reset_ok = g.reset();
        s.push(Step {
            label: "s11.local_reset_possible".into(),
            ok: reset_ok,
            why: String::new(),
        });
    }
    // S12 무장 유휴 2.5 s(래치 전) 뒤 새 세션: 수정 전 코어는 SESSION_ACTIVE로 영구 거부(R-2). 수정 후 코어는 허용한다.
    {
        let mut g = mk();
        let _ = start(&mut *g, &mut s, "s12", 100);
        let _ = g.out_nonzero(2500);
        let (ok, _, _, why) = g.open(2600, 101);
        s.push(Step {
            label: "s12.reopen_after_armed_idle_2.5s".into(),
            ok,
            why,
        });
    }
    s
}

/// 알려진 불일치(라벨 → 방향). 이 목록과 관측된 불일치가 정확히 같아야 시험이 통과한다.
/// 방향: MOCK_LOOSER = 실제 Gate는 거부/막는데 모의는 허용(모의로 통과한 Central 시험을 믿으면 위험),
///       MOCK_STRICTER = 모의가 더 엄격, DIFFERENT_REASON은 수락 여부는 같고 사유만 다름(비교 제외).
const KNOWN_DIVERGENCES: &[(&str, &str)] = &[
    // 모의가 더 엄격: 토큰 나이 상한 250 ms(코어 400 ms), TTL 상한 초과를 거부(코어는 min(ttl, 250 ms)로 잘라 수락).
    ("s4.token_age_310ms", "MOCK_STRICTER"),
    ("s7.ttl_280ms", "MOCK_STRICTER"),
    ("s7.ttl_400ms", "MOCK_STRICTER"),
    // 모의가 더 느슨(위험한 방향): 코어는 막는데 모의는 통과시킨다. 모의로 통과한 Central 시험은 이 항목에서 신뢰할 수 없다.
    ("s5.arm_with_pre_session_token", "MOCK_LOOSER"), // 세션 열기 전 발급 토큰(TOKEN_BEFORE_SESSION)
    ("s7.vx_over_limit_0.3", "MOCK_LOOSER"),          // 속도 상한 0.15 m/s(OUT_OF_RANGE)
    ("s7.vx_negative", "MOCK_LOOSER"),                // 후진 금지
    ("s7.ttl_zero", "MOCK_LOOSER"),                   // ZERO_TTL
    ("s8.cmd_after_timeout_same_session", "MOCK_LOOSER"), // 정지 뒤 같은 세션 재개: 코어는 NEW_SESSION_REQUIRED
    ("s10.reopen_after_3s_outage", "MOCK_LOOSER"), // 2 s 초과 단절은 코어가 래치(LATCHED_RESET_REQUIRED) → 로컬 reset 필요
    // 코어(수정 후): ARMED 유휴 2 s → 정지, 2 s 더 지나(4 s) 래치되어 5 s 시점에는 LATCHED_RESET_REQUIRED.
    // (수정 전에는 영구 SESSION_ACTIVE 교착이었고 로컬 reset도 불가능했다 — 2.5 s 시점 시나리오 s12가 수정 확인: 이제 SAME.)
    ("s11.reopen_after_armed_idle_5s", "MOCK_LOOSER"),
    ("s11.local_reset_possible", "MOCK_STRICTER"), // 수정 후 코어는 래치되므로 로컬 reset이 가능하다(모의에는 reset이 없다)
    // 기능 부재: 모의에는 로컬 reset이 없다.
    ("s10.local_reset_available", "MOCK_STRICTER"),
];

fn direction(oracle_ok: bool, mock_ok: bool) -> &'static str {
    match (oracle_ok, mock_ok) {
        (false, true) => "MOCK_LOOSER",
        (true, false) => "MOCK_STRICTER",
        _ => "SAME",
    }
}

#[test]
fn mock_vs_real_edge_gate_core() {
    let oracle_steps = {
        // 시나리오마다 새 코어 인스턴스를 만들어 상태가 섞이지 않게 한다.
        scenarios(|| {
            Box::new(RealCore {
                g: EdgeGateCore::new(false, 9, &[9]),
                approvals: 0,
            })
        })
    };
    let mock_steps = scenarios(|| Box::new(Mock::new()));
    assert_eq!(
        oracle_steps.len(),
        mock_steps.len(),
        "시나리오 단계 수가 같아야 한다"
    );

    let mut observed = Vec::new();
    let mut rows = Vec::new();
    for (o, m) in oracle_steps.iter().zip(&mock_steps) {
        assert_eq!(o.label, m.label);
        let dir = direction(o.ok, m.ok);
        rows.push(format!(
            "{{\"step\":\"{}\",\"oracle\":[{},\"{}\"],\"mock\":[{},\"{}\"],\"direction\":\"{}\"}}",
            o.label, o.ok, o.why, m.ok, m.why, dir
        ));
        if dir != "SAME" {
            observed.push((o.label.clone(), dir));
        }
    }
    if let Ok(p) = std::env::var("LIMO_CONFORMANCE_REPORT") {
        assert!(
            !std::path::Path::new(&p).exists(),
            "{p} 이미 존재 — 새 경로를 쓰세요"
        );
        std::fs::write(&p, format!("[\n{}\n]\n", rows.join(",\n"))).expect("report");
    }
    for (l, d) in &observed {
        eprintln!("DIVERGENCE {l} {d}");
    }
    // 순서에 의존하지 않도록 정렬해 비교한다(시나리오를 추가·재배열해도 집합만 같으면 된다).
    let mut known: Vec<(String, &str)> = KNOWN_DIVERGENCES
        .iter()
        .map(|(l, d)| ((*l).to_string(), *d))
        .collect();
    known.sort();
    observed.sort();
    assert_eq!(
        observed, known,
        "관측된 불일치가 알려진 목록과 다르다 — 모의 또는 코어가 바뀌었는지 검토"
    );
}

/// FFI 래퍼의 독립 교차 확인: 같은 시나리오(53단계)를 FFI 코어와 별도 프로세스 코어에 넣어 단계별 결과가 완전히 같은지 비교한다.
/// 기본은 무시된다(별도 실행 파일 필요): `LIMO_EDGE_ORACLE=<경로> cargo test -p limo_link --test gate_conformance -- --ignored`.
#[test]
#[ignore = "별도 프로세스 oracle 필요: LIMO_EDGE_ORACLE"]
fn ffi_core_equals_process_oracle() {
    let ffi = scenarios(|| {
        Box::new(RealCore {
            g: EdgeGateCore::new(false, 9, &[9]),
            approvals: 0,
        })
    });
    let proc_ = scenarios(|| Box::new(ProcessOracle::start()));
    assert_eq!(ffi.len(), proc_.len());
    let diffs: Vec<String> = ffi
        .iter()
        .zip(&proc_)
        .filter(|(a, b)| a != b)
        .map(|(a, b)| format!("{a:?} != {b:?}"))
        .collect();
    assert!(
        diffs.is_empty(),
        "FFI와 별도 프로세스 코어의 결과가 다르다 — 래퍼 오류 의심: {diffs:#?}"
    );
}
