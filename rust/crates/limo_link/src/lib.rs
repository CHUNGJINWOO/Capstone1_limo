//! # limo_link — R2 비동기 제어 링크 (Tokio + Zenoh)
//!
//! ## 무엇을 하나
//! Central(노트북)의 **세션 클라이언트**를 비동기로 구현한다: Edge heartbeat 수신 → token 보관 → 최신 입력으로 명령 봉투 생성
//! (`limo_session::Session` 재사용) → Zenoh로 발행. 링크가 끊기면 명령을 멈추고, 복구되면 **새 세션**(Open→Grant→0 명령 재무장)
//! 부터 다시 시작한다. 시험을 위해 Edge 쪽 모의 판정기([`edge_mock`])와 그 비동기 실행기([`run_edge`])도 둔다.
//!
//! ## 하지 않는 것 (안전 경계)
//! - **실차 안전 계층의 대체가 아니다.** 실제 명령 승인·정지는 LIMO의 C++ Edge Command Gate → Motion Watchdog → Safety Gate →
//!   STM32 타임아웃이 맡는다. 이 크레이트의 Edge 모의는 클라이언트 시험용이며 모터에 연결하지 않는다.
//! - ROS 그래프에 직접 참여하지 않는다(rclrs 미사용). ROS↔Zenoh 연결(브리지 또는 rmw_zenoh)은 별도 단계.
//!
//! ## Rust·비동기 학습 포인트
//! - **액터(actor) 패턴**: 세션 상태(`Session`)는 한 태스크만 소유한다 → `Mutex` 없이 seq·토큰이 일관된다. 다른 태스크는
//!   채널(`watch`)로 값을 보낼 뿐이다.
//! - **`tokio::select!`**: 여러 비동기 이벤트(heartbeat 수신, Grant 수신, 주기 타이머, 입력 변경) 중 먼저 준비된 것을 처리한다.
//!   한 루프 안에서 처리하므로 이벤트 처리 순서가 명확하다.
//! - **최신값 채널 `watch`**: 입력이 빨리 들어와도 마지막 값 하나만 남는다 → 오래된 명령이 줄 서지 않는다(백로그 없음).
//! - **Zenoh QoS**: 제어 메시지는 `Priority::RealTime`, `CongestionControl::Drop`(혼잡 시 막히지 않고 버림), `express`(묶지 않고
//!   즉시 전송). 버려진 명령은 Edge TTL이 0으로 처리한다 — 늦게 도착한 명령을 실행하는 것보다 안전한 방향.
//! - Tokio는 실시간 스케줄러가 아니다: 지연 상한은 측정으로만 말한다.

pub mod authority;
pub mod backend;
pub mod edge_mock;
pub mod frame;

use std::collections::BTreeMap;
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use limo_session::{Grant, Session, SessionError};
use tokio::sync::watch;
use zenoh::qos::{CongestionControl, Priority};

use authority::{classify_edge_status, DriveAuthority, EdgeAction, RevokeReason};
use backend::{CmdOutcome, EdgeBackend, MockBackend};
use frame::{decode, encode, Frame};

/// 통계용 벡터의 최대 길이. 장시간 실행에서 표본이 무한히 쌓이지 않게 하는 상한(bounded)이다 —
/// 가득 차면 새 표본은 버린다(요약은 처음 `STAT_CAP`개 기준이 된다). 20 Hz heartbeat 기준 약 83분.
const STAT_CAP: usize = 100_000;

/// Edge에 요청하는 승인 유효기간[ms]과 갱신·재시도 주기. 갱신이 끊기면(Central 정지·링크 단절) Edge 코어가 단조 시계로 스스로 거둔다.
const APPROVE_VALID_MS: u32 = 3_000;
const APPROVE_RENEW: Duration = Duration::from_millis(1_000);
const APPROVE_RETRY: Duration = Duration::from_millis(100);

fn push_capped(v: &mut Vec<f64>, x: f64) {
    if v.len() < STAT_CAP {
        v.push(x);
    }
}

/// 시험·로그용 벽시각[ms]. 같은 호스트의 두 프로세스(netns 달라도 같은 시계) 사이 사건 순서를 맞추는 용도로만 쓴다.
pub fn wall_ms() -> f64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_secs_f64() * 1e3)
        .unwrap_or(0.0)
}

fn keys(robot: &str) -> [String; 5] {
    ["open", "grant", "hb", "cmd", "approve"].map(|k| format!("limo/{robot}/link/{k}"))
}

/// 피어(peer) 모드 Zenoh 설정: 멀티캐스트 탐색을 끄고 지정한 주소로만 연결 → 실제 Wi-Fi·Tailscale로 새지 않는다.
pub fn peer_config(listen: &[String], connect: &[String]) -> Result<zenoh::Config, zenoh::Error> {
    let list = |v: &[String]| {
        format!(
            "[{}]",
            v.iter()
                .map(|s| format!("\"{s}\""))
                .collect::<Vec<_>>()
                .join(",")
        )
    };
    let mut c = zenoh::Config::default();
    c.insert_json5("mode", "\"peer\"")?;
    c.insert_json5("scouting/multicast/enabled", "false")?;
    c.insert_json5("listen/endpoints", &list(listen))?;
    c.insert_json5("connect/endpoints", &list(connect))?;
    Ok(c)
}

/// 백분위 요약(정렬 후 최근접 순위). 비어 있으면 None.
pub fn summary(v: &[f64]) -> Option<[f64; 5]> {
    if v.is_empty() {
        return None;
    }
    let mut s = v.to_vec();
    s.sort_by(|a, b| a.total_cmp(b));
    let p = |q: f64| s[((s.len() - 1) as f64 * q).round() as usize];
    Some([
        p(0.5),
        p(0.95),
        p(0.99),
        s[s.len() - 1],
        s.iter().sum::<f64>() / s.len() as f64,
    ])
}

// ------------------------------------------------------------------------------------------------ Central

#[derive(Debug, Clone)]
pub struct CentralConfig {
    pub robot: String,
    pub cmd_period: Duration,
    /// 이 시간 동안 heartbeat가 없으면 링크 상실로 보고 세션을 버린다(Session의 token 최대 나이 300 ms와 맞춤).
    pub lost_after: Duration,
    pub open_retry: Duration,
    /// 주행 승인. `None`이면 승인 개념 없이 입력을 그대로 내보낸다(레거시 시험 동작).
    /// `Some`이면 승인이 없는 동안 **0 속도만** 보낸다(세션·무장은 유지). 상세 규칙은 [`authority`] 모듈.
    pub authority: Option<Arc<Mutex<DriveAuthority>>>,
}

impl Default for CentralConfig {
    fn default() -> Self {
        CentralConfig {
            robot: "limo1".into(),
            cmd_period: Duration::from_millis(50),
            lost_after: Duration::from_millis(300),
            open_retry: Duration::from_millis(200),
            authority: None,
        }
    }
}

#[derive(Debug, Default, Clone)]
pub struct CentralStats {
    pub hb_rx: u64,
    pub hb_gap_ms: Vec<f64>,
    pub cmds_sent: u64,
    pub opens_sent: u64,
    pub grants: u64,
    pub make_errors: BTreeMap<String, u64>,
    pub lost_events: u64,
    /// 링크 상실 판정 후 heartbeat가 다시 온 순간 → 새 Grant까지 [ms].
    pub regrant_ms: Vec<f64>,
    /// Grant 직후 도착한 이전 세대 heartbeat(무시함) 수.
    pub stale_hb_ignored: u64,
    /// 승인이 없어 0 속도로 바꿔 보낸 명령 수(승인 개념을 쓰는 경우).
    pub gated_zero_cmds: u64,
    /// Edge가 보고한 정지 상태 때문에 새 세션을 연 횟수.
    pub edge_reopens: u64,
    /// 승인 철회 기록(이유 이름).
    pub approval_revocations: Vec<String>,
    /// Edge에 보낸 `Approve` 프레임 수(최초 + 갱신 + 재시도).
    pub approvals_sent: u64,
}

/// 승인이 있으면 철회한다. 새로 철회했으면 true(호출자가 로그를 남긴다). 승인 개념이 없으면 false.
fn revoke_auth(cfg: &CentralConfig, why: RevokeReason, st: &mut CentralStats) -> bool {
    let Some(a) = &cfg.authority else {
        return false;
    };
    // 중독된(poisoned) 뮤텍스여도 값을 꺼내 철회한다: 철회는 안전한 방향이라 실패하면 안 된다.
    let mut g = a.lock().unwrap_or_else(|e| e.into_inner());
    if g.permits() {
        g.revoke(why.clone());
        st.approval_revocations.push(format!("{why:?}"));
        true
    } else {
        false
    }
}

/// 지금 비영 속도를 내보내도 되는가(승인 개념이 없으면 항상 true = 레거시).
fn permitted(cfg: &CentralConfig) -> bool {
    cfg.authority
        .as_ref()
        .is_none_or(|a| a.lock().unwrap_or_else(|e| e.into_inner()).permits())
}

#[derive(Debug, PartialEq, Eq, Clone, Copy)]
enum Link {
    Opening,
    Active,
    Lost,
}

/// Central 세션 클라이언트를 `deadline`까지 실행한다. `input`은 최신 (vx, wz) — 값이 바뀔 때마다 입력 신선도를 갱신한다.
/// `log(kind, detail)`로 사건을 알린다(링크 상실·복구 등).
pub async fn run_central(
    z: &zenoh::Session,
    cfg: &CentralConfig,
    mut input: watch::Receiver<(f64, f64)>,
    deadline: Instant,
    mut log: impl FnMut(&str, String) + Send,
) -> Result<CentralStats, zenoh::Error> {
    let [k_open, k_grant, k_hb, k_cmd, k_approve] = keys(&cfg.robot);
    let open_pub = z
        .declare_publisher(k_open)
        .priority(Priority::RealTime)
        .express(true)
        .await?;
    let cmd_pub = z
        .declare_publisher(k_cmd)
        .priority(Priority::RealTime)
        .congestion_control(CongestionControl::Drop)
        .express(true)
        .await?;
    let approve_pub = z
        .declare_publisher(k_approve.clone())
        .priority(Priority::RealTime)
        .congestion_control(CongestionControl::Drop)
        .express(true)
        .await?;
    let hb_sub = z.declare_subscriber(k_hb).await?;
    let grant_sub = z.declare_subscriber(k_grant).await?;

    let mut st = CentralStats::default();
    let mut sid = (wall_ms() as u64) << 8;
    let mut session = Session::new(sid);
    let mut link = Link::Opening;
    let mut last_hb: Option<Instant> = None;
    let mut last_boot: Option<u64> = None; // 마지막으로 본 Edge boot ID(재시작 감지)
                                           // 승인 결속: 승인(에폭)을 처음 본 순간의 Edge (boot, fault_epoch). 이후 Hb의 값이 달라지면 정지·재시작이 있었다는 뜻이므로
                                           // 승인을 철회한다. 새 승인(에폭이 바뀜)이 오면 그때의 현재 값에 다시 결속한다.
    let mut bind: Option<(u64, u64, u32)> = None; // (승인 에폭, boot, fault_epoch)
    let mut hb_state: Option<(u64, u32, bool)> = None; // 마지막 Hb의 (boot, fault_epoch, approved)
    let mut approve_ctr: u32 = 0; // 같은 승인 에폭 안에서 갱신마다 올리는 번호(Edge는 단조 증가만 받는다)
    let mut last_approve_sent: Option<Instant> = None;
    let mut last_open = Instant::now() - cfg.open_retry;
    let mut hb_resumed_at: Option<Instant> = None;
    // Session은 세대를 공개하지 않으므로(캡슐화 유지) 마지막 Grant 세대를 이 태스크의 지역 변수로 들고 있는다.
    // (thread_local은 쓰지 않는다: 다중 스레드 런타임에서 태스크가 await마다 다른 스레드로 옮겨질 수 있다.)
    let mut active_gen: Option<(u64, u32)> = None; // (Edge boot, 세대)
    let mut granted_at = Instant::now();
    let mut latest = *input.borrow();
    let mut tick = tokio::time::interval(cfg.cmd_period);
    tick.set_missed_tick_behavior(tokio::time::MissedTickBehavior::Skip); // 늦어진 틱을 몰아서 보내지 않음

    loop {
        let now = Instant::now();
        if now >= deadline {
            break;
        }
        tokio::select! {
            s = hb_sub.recv_async() => {
                let Ok(s) = s else { break };
                let now = Instant::now();
                if let Ok(Frame::Hb { boot, generation, token, state, cause, fault_epoch, approved }) = decode(&s.payload().to_bytes()) {
                    st.hb_rx += 1;
                    if let Some(p) = last_hb { push_capped(&mut st.hb_gap_ms, now.duration_since(p).as_secs_f64() * 1e3); }
                    last_hb = Some(now);
                    // (a) Edge 재시작(boot ID 변경)은 통신 복구가 아니라 로봇 쪽 재시작이다 → 승인 철회.
                    if last_boot.is_some_and(|b| b != boot) && revoke_auth(cfg, RevokeReason::EdgeRestarted, &mut st) {
                        log("approval_revoked", "EdgeRestarted".into());
                    }
                    last_boot = Some(boot);
                    hb_state = Some((boot, fault_epoch, approved));
                    // (a2) 승인 결속 검사: 승인을 받은 뒤 Edge의 정지 세대가 바뀌었다 = 그 사이에 정지가 있었다(통신 원인 포함).
                    if let Some(a) = &cfg.authority {
                        let (permit, ep) = {
                            let g = a.lock().unwrap_or_else(|e| e.into_inner());
                            (g.permits(), g.epoch())
                        };
                        if permit {
                            match bind {
                                Some((e, b, f)) if e == ep && (b != boot || f != fault_epoch) => {
                                    let why = if b != boot { RevokeReason::EdgeRestarted } else { RevokeReason::EdgeStopped };
                                    let name = format!("{why:?}");
                                    if revoke_auth(cfg, why, &mut st) { log("approval_revoked", name); }
                                }
                                Some((e, ..)) if e == ep => {}
                                _ => bind = Some((ep, boot, fault_epoch)), // 새 승인: 지금의 Edge 상태에 결속
                            }
                        }
                    }
                    // (b) Edge가 보고한 정지 상태에 따라 승인을 철회한다(링크 상태와 무관하게 항상 적용).
                    let action = classify_edge_status(state, cause);
                    let why = match &action {
                        EdgeAction::Reopen { revoke: Some(r) } => Some(r.clone()),
                        EdgeAction::Latched => Some(RevokeReason::EdgeLatched),
                        _ => None,
                    };
                    if let Some(r) = why {
                        let name = format!("{r:?}");
                        if revoke_auth(cfg, r, &mut st) {
                            log("approval_revoked", name);
                        }
                    }
                    match link {
                        Link::Lost => {
                            // heartbeat 재개 → 새 세션부터(이전 세대로 명령을 이어 보내지 않음). 승인은 건드리지 않는다
                            // (통신 복구는 자동 재무장 허용 범위 — 위 (a)(b)가 안전 원인의 정지는 이미 철회했다).
                            hb_resumed_at = Some(now);
                            link = Link::Opening;
                            sid += 1;
                            session = Session::new(sid);
                            active_gen = None;
                            log("hb_resumed", format!("new session {sid}"));
                        }
                        Link::Active if active_gen.is_some_and(|(b, g)| b == boot && generation < g) => {
                            // 같은 Edge 부트의 이전 세대 heartbeat: Grant 직전에 보내져 Grant 뒤에 도착한 것(경쟁) → 무시.
                            // token도 쓰지 않는다(이전 세대 token으로 명령을 만들지 않게).
                            st.stale_hb_ignored += 1;
                        }
                        Link::Active if active_gen != Some((boot, generation)) => {
                            // Edge가 재시작(boot 다름)했거나 다른 클라이언트가 새 세대를 열었음(같은 boot, 더 높은 세대) → 세션 무효
                            session.invalidate();
                            link = Link::Opening;
                            sid += 1;
                            session = Session::new(sid);
                            active_gen = None;
                            log("generation_mismatch", format!("edge gen {generation}"));
                        }
                        Link::Active => {
                            if action == EdgeAction::Normal {
                                session.on_heartbeat(token, now);
                            } else {
                                // Edge가 이 세션을 더 쓸 수 없다고 보고(타임아웃·래치·세션 없음) → 새 세션을 연다.
                                // 래치 중이면 Edge가 Open을 거부하므로 Opening 상태로 재시도만 한다(로컬 reset 대기).
                                session.invalidate();
                                link = Link::Opening;
                                sid += 1;
                                session = Session::new(sid);
                                active_gen = None;
                                st.edge_reopens += 1;
                                log("edge_stop_reopen", format!("state {state} cause {cause}"));
                            }
                        }
                        Link::Opening => {}
                    }
                }
            }
            s = grant_sub.recv_async() => {
                let Ok(s) = s else { break };
                if let Ok(Frame::Grant { boot, session_id, generation, nonce }) = decode(&s.payload().to_bytes()) {
                    if link == Link::Opening && session_id == sid {
                        session.on_grant(Grant { generation, nonce });
                        active_gen = Some((boot, generation));
                        granted_at = Instant::now();
                        link = Link::Active;
                        st.grants += 1;
                        if let Some(t) = hb_resumed_at.take() {
                            push_capped(&mut st.regrant_ms, Instant::now().duration_since(t).as_secs_f64() * 1e3);
                        }
                        log("granted", format!("session {sid} gen {generation}"));
                    }
                }
            }
            r = input.changed() => {
                if r.is_err() { break; }
                latest = *input.borrow_and_update();
                session.on_input(Instant::now());
            }
            _ = tick.tick() => {
                let now = Instant::now();
                match link {
                    Link::Opening => {
                        if now.duration_since(last_open) >= cfg.open_retry {
                            open_pub.put(encode(&Frame::Open { session_id: sid })).await?;
                            st.opens_sent += 1;
                            last_open = now;
                        }
                    }
                    Link::Active => {
                        // 상실 판정 기준 = 마지막 heartbeat와 Grant 시각 중 늦은 쪽. Grant가 첫 heartbeat보다 먼저 도착해도
                        // (구독 연결 직후 흔함) 곧바로 상실로 오판하지 않게 한다. 기준 이후 lost_after 동안 조용하면 상실.
                        let since = last_hb.map_or(granted_at, |t| t.max(granted_at));
                        let silent = now.duration_since(since) > cfg.lost_after;
                        if silent {
                            session.invalidate();
                            link = Link::Lost;
                            st.lost_events += 1;
                            log("link_lost", format!("no heartbeat for >{} ms", cfg.lost_after.as_millis()));
                            continue;
                        }
                        // 승인 전달: 임무 계층의 승인이 있고 Edge가 아직 승인하지 않았으면(또는 갱신 시점이면) Approve를 보낸다.
                        // 요청에는 승인을 받은 순간 결속한 (boot, fault_epoch)를 싣는다 — 그 사이 정지가 있었다면 Edge가 STALE로 거부한다.
                        if let (Some(a), Some((ep, b, f)), Some((hb_boot, _, hb_ok))) = (&cfg.authority, bind, hb_state) {
                            // 결속이 "지금의" 승인 에폭에 대한 것일 때만 보낸다. 재승인 직후 첫 heartbeat가 오기 전에는 결속이 이전 에폭의
                            // 낡은 (fault_epoch)를 가리키고 있어 그대로 보내면 Edge가 STALE_FAULT_EPOCH로 거부한다(시험 반복에서 발견한 경쟁).
                            let (permit, cur_ep, issuer) = {
                                let g = a.lock().unwrap_or_else(|e| e.into_inner());
                                (g.permits(), g.epoch(), g.issuer())
                            };
                            let permit = permit && ep == cur_ep;
                            let due = !hb_ok || last_approve_sent.is_none_or(|t| now.duration_since(t) >= APPROVE_RENEW);
                            if permit && b == hb_boot && due && last_approve_sent.is_none_or(|t| now.duration_since(t) >= APPROVE_RETRY) {
                                approve_ctr = approve_ctr.wrapping_add(1);
                                let ap = (ep << 32) | u64::from(approve_ctr);
                                approve_pub.put(encode(&Frame::Approve { issuer, boot: b, fault_epoch: f, approval_epoch: ap, valid_ms: APPROVE_VALID_MS })).await?;
                                st.approvals_sent += 1;
                                last_approve_sent = Some(now);
                            }
                        }
                        // 주행 승인이 없으면 0 속도만 보낸다(세션·무장·heartbeat 추종은 유지 → 승인되면 즉시 이어진다).
                        // 비영 속도는 (1) 임무 계층의 승인이 있고 (2) **Edge가 그 승인을 확인했을 때**(Hb.approved)만 내보낸다.
                        // (2)가 없으면 승인 직후 Edge가 아직 모르는 동안 비영 명령만 보내다가 0 속도 keepalive가 끊겨 Edge의 명령 시한이 만료되고
                        // (정지 → fault_epoch 증가 → 방금 한 승인 소멸) 다시 승인해야 하는 경쟁이 생긴다(반복 시험에서 발견).
                        let edge_confirmed = cfg.authority.is_none() || hb_state.is_some_and(|(_, _, ok)| ok);
                        let (cvx, cwz) = if permitted(cfg) && edge_confirmed { latest } else { st.gated_zero_cmds += 1; (0.0, 0.0) };
                        match session.make(cvx, cwz, now) {
                            Ok(e) => {
                                cmd_pub.put(encode(&Frame::Cmd(e))).await?;
                                st.cmds_sent += 1;
                            }
                            Err(e) => *st.make_errors.entry(err_name(&e)).or_default() += 1,
                        }
                    }
                    Link::Lost => {}
                }
            }
        }
    }
    Ok(st)
}

fn err_name(e: &SessionError) -> String {
    match e {
        SessionError::NotGranted => "NotGranted",
        SessionError::NoHeartbeat => "NoHeartbeat",
        SessionError::HeartbeatStale { .. } => "HeartbeatStale",
        SessionError::InputsStale { .. } => "InputsStale",
        SessionError::NonFinite => "NonFinite",
    }
    .to_string()
}

// ------------------------------------------------------------------------------------------------ Edge (시험용 실행기)

#[derive(Debug, Clone)]
pub struct EdgeConfig {
    pub robot: String,
    pub hb_period: Duration,
    pub out_period: Duration,
    /// 실행 시작 후 이 시간이 지나면 백엔드에 안전 정지(비통신 원인 래치)를 주입한다(시험용).
    pub inject_safety_stop_at: Option<Duration>,
    /// 실행 시작 후 이 시간이 지나면 로컬 운영자 reset을 수행한다(시험용; 실제로는 로봇 앞의 사람이 한다).
    pub local_reset_at: Option<Duration>,
    /// (시작, 끝): 이 구간 동안 Edge는 링크가 끊긴 것처럼 행동한다 — heartbeat·Grant를 보내지 않고 받은 Open·Cmd를 버린다.
    /// Edge 프로세스·판정기 상태는 그대로 유지되므로 "순수한 통신 단절"을 재현한다(재시작과 구별되는 시험용 고장 주입).
    pub blackout: Option<(Duration, Duration)>,
}

impl Default for EdgeConfig {
    fn default() -> Self {
        EdgeConfig {
            robot: "limo1".into(),
            hb_period: Duration::from_millis(50),
            out_period: Duration::from_millis(20),
            inject_safety_stop_at: None,
            local_reset_at: None,
            blackout: None,
        }
    }
}

#[derive(Debug, Default, Clone)]
pub struct EdgeStats {
    pub verdicts: BTreeMap<String, u64>,
    /// 받아들인 명령의 token 나이 = Edge 시계로 잰 heartbeat→명령 왕복 + Central 대기 [ms]. (백엔드가 알려 줄 때만)
    pub token_age_ms: Vec<f64>,
    /// 유효 명령 사이 간격[ms] — 끊김·지터.
    pub valid_gap_ms: Vec<f64>,
    pub opens: u64,
    /// 주행 승인 요청 결과(사유별 횟수). 수락은 `APPROVED`/`ALREADY_APPROVED`.
    pub approvals: BTreeMap<String, u64>,
    /// 세션 열기를 거부한 횟수(사유별). 실제 Gate는 래치·ARMED 유지 중에 Open을 거부한다.
    pub open_denied: BTreeMap<String, u64>,
    /// 출력이 비영→0으로 바뀐 횟수(TTL 만료 포함)와 0→비영 횟수.
    pub out_to_zero: u64,
    pub out_to_nonzero: u64,
    /// Open 수신 → 첫 비영 명령 수락까지 [ms].
    pub open_to_motion_ms: Vec<f64>,
}

/// 레거시 모의 판정기로 Edge를 실행한다(앞선 R2 실험과 같은 동작).
pub async fn run_edge(
    z: &zenoh::Session,
    cfg: &EdgeConfig,
    deadline: Instant,
    log: impl FnMut(&str, String) + Send,
) -> Result<EdgeStats, zenoh::Error> {
    run_edge_with(z, cfg, MockBackend::new(wall_ms() as u64), deadline, log).await
}

/// 주어진 판정 백엔드로 Edge 쪽 링크를 `deadline`까지 실행한다.
///
/// 역할: 프레임 수신/송신, heartbeat 발행, 출력 주기, 시험용 사건 주입. **판정은 전부 백엔드가 한다.**
/// 큐 상한: 수신은 Zenoh 구독 채널(내부 상한)을 `select!`로 하나씩 처리하고 이벤트를 쌓아 두지 않는다. 통계 벡터는 `STAT_CAP`.
pub async fn run_edge_with(
    z: &zenoh::Session,
    cfg: &EdgeConfig,
    mut backend: impl EdgeBackend,
    deadline: Instant,
    mut log: impl FnMut(&str, String) + Send,
) -> Result<EdgeStats, zenoh::Error> {
    let [k_open, k_grant, k_hb, k_cmd, k_approve] = keys(&cfg.robot);
    let grant_pub = z
        .declare_publisher(k_grant)
        .priority(Priority::RealTime)
        .express(true)
        .await?;
    let hb_pub = z
        .declare_publisher(k_hb)
        .priority(Priority::RealTime)
        .congestion_control(CongestionControl::Drop)
        .express(true)
        .await?;
    let open_sub = z.declare_subscriber(k_open).await?;
    let cmd_sub = z.declare_subscriber(k_cmd).await?;
    let approve_sub = z.declare_subscriber(k_approve).await?;
    let started = Instant::now();
    let mut st = EdgeStats::default();
    let mut hb = tokio::time::interval(cfg.hb_period);
    let mut out = tokio::time::interval(cfg.out_period);
    hb.set_missed_tick_behavior(tokio::time::MissedTickBehavior::Skip);
    out.set_missed_tick_behavior(tokio::time::MissedTickBehavior::Skip);
    let mut last_valid: Option<Instant> = None;
    let mut opened_at: Option<Instant> = None;
    let mut out_nonzero = false;
    let mut injected = false;
    let mut reset_done = false;
    let mut last_status = backend.status();

    loop {
        if Instant::now() >= deadline {
            break;
        }
        // 링크 단절 시험 구간 여부: 단절 중에는 송신을 막고 수신을 버린다.
        let dark = cfg.blackout.is_some_and(|(a, b)| {
            let e = started.elapsed();
            e >= a && e < b
        });
        tokio::select! {
            _ = hb.tick() => {
                let t = backend.issue_token(Instant::now());
                backend.poll(Instant::now()); // 시간 경과 전이를 먼저 반영 → heartbeat가 낡은 상태를 알리지 않는다
                let sx = backend.status();
                if !dark {
                    hb_pub.put(encode(&Frame::Hb {
                        boot: backend.boot(), generation: backend.generation(), token: t,
                        state: sx.state, cause: sx.cause, fault_epoch: sx.fault_epoch, approved: sx.approved,
                    })).await?;
                }
            }
            s = open_sub.recv_async() => {
                let Ok(s) = s else { break };
                if dark { continue; }
                if let Ok(Frame::Open { session_id }) = decode(&s.payload().to_bytes()) {
                    match backend.open(session_id, Instant::now()) {
                        Ok((generation, nonce)) => {
                            st.opens += 1;
                            opened_at = Some(Instant::now());
                            grant_pub.put(encode(&Frame::Grant { boot: backend.boot(), session_id, generation, nonce })).await?;
                            log("open", format!("session {session_id} gen {generation}"));
                        }
                        Err(reason) => {
                            // 거부하면 Grant를 보내지 않는다 → Central은 Opening 상태로 재시도한다.
                            *st.open_denied.entry(reason.clone()).or_default() += 1;
                            log("open_denied", reason);
                        }
                    }
                }
            }
            s = approve_sub.recv_async() => {
                let Ok(s) = s else { break };
                if dark { continue; }
                if let Ok(Frame::Approve { issuer, boot, fault_epoch, approval_epoch, valid_ms }) = decode(&s.payload().to_bytes()) {
                    // 판정은 백엔드(실제 코어)가 한다 — 링크는 전달만. 사유를 통계·로그에 남긴다.
                    let name = match backend.approve(issuer, boot, fault_epoch, approval_epoch, valid_ms, Instant::now()) {
                        Ok(()) => "APPROVED".to_string(),
                        Err(r) => r,
                    };
                    if !matches!(name.as_str(), "APPROVED") || !st.approvals.contains_key("APPROVED") {
                        log("approve", name.clone());
                    }
                    *st.approvals.entry(name).or_default() += 1;
                }
            }
            s = cmd_sub.recv_async() => {
                let Ok(s) = s else { break };
                if dark { continue; }
                let now = Instant::now();
                match decode(&s.payload().to_bytes()) {
                    Ok(Frame::Cmd(e)) => {
                        let v = backend.on_cmd(&e, now);
                        let (name, accepted) = match &v {
                            CmdOutcome::Armed => ("Armed".to_string(), true),
                            CmdOutcome::Accepted { token_age } => {
                                if let Some(a) = token_age { push_capped(&mut st.token_age_ms, a.as_secs_f64() * 1e3); }
                                if e.vx != 0.0 || e.wz != 0.0 {
                                    if let Some(t) = opened_at.take() {
                                        push_capped(&mut st.open_to_motion_ms, now.duration_since(t).as_secs_f64() * 1e3);
                                    }
                                }
                                ("Accepted".to_string(), true)
                            }
                            CmdOutcome::Rejected(r) => (format!("Rejected::{r}"), false),
                        };
                        if accepted {
                            if let Some(p) = last_valid { push_capped(&mut st.valid_gap_ms, now.duration_since(p).as_secs_f64() * 1e3); }
                            last_valid = Some(now);
                        }
                        *st.verdicts.entry(name).or_default() += 1;
                    }
                    _ => *st.verdicts.entry("Malformed".into()).or_default() += 1,
                }
            }
            _ = out.tick() => {
                let now = Instant::now();
                let elapsed = now.duration_since(started);
                if !injected && cfg.inject_safety_stop_at.is_some_and(|t| elapsed >= t) {
                    injected = true;
                    backend.inject_safety_stop("INJECTED_SAFETY_STOP");
                    log("safety_stop_injected", String::new());
                }
                if !reset_done && cfg.local_reset_at.is_some_and(|t| elapsed >= t) {
                    reset_done = true;
                    let ok = backend.local_reset();
                    log("local_reset", format!("ok={ok}"));
                }
                let (vx, wz) = backend.output(now);
                let nz = vx != 0.0 || wz != 0.0;
                if nz != out_nonzero {
                    if nz { st.out_to_nonzero += 1 } else { st.out_to_zero += 1 }
                    log(if nz { "output_nonzero" } else { "output_zero" }, String::new());
                    out_nonzero = nz;
                }
                backend.poll(now);
                let status = backend.status();
                if status != last_status {
                    log("edge_status", format!("state {} cause {} fault_epoch {} approved {}", status.state, status.cause, status.fault_epoch, status.approved));
                    last_status = status;
                }
            }
        }
    }
    Ok(st)
}
