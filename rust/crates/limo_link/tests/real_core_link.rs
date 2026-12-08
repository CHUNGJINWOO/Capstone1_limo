//! Rust Central 링크(`run_central`) ↔ **실제 C++ `EdgeGateCore`**(`CoreBackend`, FFI) 격리 통합 시험.
//!
//! 같은 프로세스 안의 두 Zenoh 세션을 루프백(127.0.0.1)으로 잇는다(멀티캐스트 탐색 끔 → 실제 NIC·Wi-Fi·Tailscale 무영향).
//! ROS·모터·실차는 사용하지 않는다. 판정은 원본 C++ 코어가 하므로 "모의로만 통과한" 결과가 아니다.
//!
//! ## 확인하는 계약 (후보 계약: 독립 재검증 전 — `docs/design/distributed/REVIEW_DISPOSITION_R1_R13.md`)
//! 1. **통신 복구는 세션 재개설과 0 속도 무장까지만 자동**: 짧은 단절 뒤 새 세션이 열려도 **새 주행 승인 전에는 비영 출력이 없다.**
//! 2. **긴 단절(코어 래치)·안전 정지**: 로컬 reset + 새 세션 + **새 주행 승인**이 모두 필요하다.
//! 3. **Edge가 독립적으로 승인을 검증**: 위조·재사용·정지 전·다른 부팅 대상 승인 요청은 코어가 거부한다.
//! 4. **이전 세션·잘못된 세대·재전송·오래된 토큰 명령 거부**: 위조 프레임을 직접 주입해 코어 사유 코드로 확인한다.
//! 5. **Central 종료 시 Edge 로컬 정지**: Central이 사라지면 명령 유효기간 안에 출력이 0이 되고 이후 래치된다.
//!
//! 시험은 `real_core` 기능이 켜졌을 때만 컴파일된다: `cargo test -p limo_link --features real_core --test real_core_link`.
#![cfg(feature = "real_core")]

use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use limo_link::authority::DriveAuthority;
use limo_link::backend::CoreBackend;
use limo_link::frame::{encode, Frame};
use limo_link::{peer_config, run_central, run_edge_with, wall_ms, CentralConfig, EdgeConfig};
use limo_session::Envelope;

/// 승인 출처(Mission Admission 역할 식별자) — Edge 코어의 allowlist에 등록한 값.
const ISSUER: u64 = 77;

/// 사건 로그: (벽시각 ms, 이름, 상세). 두 태스크가 같은 호스트 시계를 쓰므로 순서 비교가 가능하다.
type Events = Arc<Mutex<Vec<(f64, String, String)>>>;

fn recorder(ev: &Events, who: &'static str) -> impl FnMut(&str, String) + Send {
    let ev = ev.clone();
    move |k: &str, d: String| {
        ev.lock()
            .expect("lock")
            .push((wall_ms(), format!("{who}.{k}"), d));
    }
}

async fn pair(port: u16) -> (zenoh::Session, zenoh::Session) {
    let ep = format!("tcp/127.0.0.1:{port}");
    let e = zenoh::open(peer_config(std::slice::from_ref(&ep), &[]).expect("cfg"))
        .await
        .expect("edge open");
    let c = zenoh::open(peer_config(&[], &[ep]).expect("cfg"))
        .await
        .expect("central open");
    tokio::time::sleep(Duration::from_millis(300)).await; // 연결 수립 대기
    (e, c)
}

/// 일정 속도(0.1 m/s) 입력을 50 ms마다 갱신하는 생산자(Nav2 흉내). 최신값 채널이라 백로그가 쌓이지 않는다.
fn feeder() -> (
    tokio::sync::watch::Receiver<(f64, f64)>,
    tokio::task::JoinHandle<()>,
) {
    let (tx, rx) = tokio::sync::watch::channel((0.1, 0.0));
    let h = tokio::spawn(async move {
        loop {
            tokio::time::sleep(Duration::from_millis(50)).await;
            if tx.send((0.1, 0.0)).is_err() {
                break;
            }
        }
    });
    (rx, h)
}

fn ms_of(ev: &Events, name: &str) -> Vec<f64> {
    ev.lock()
        .expect("lock")
        .iter()
        .filter(|(_, n, _)| n == name)
        .map(|(t, _, _)| *t)
        .collect()
}

fn approved() -> Arc<Mutex<DriveAuthority>> {
    let a = Arc::new(Mutex::new(DriveAuthority::new()));
    a.lock().expect("lock").grant(ISSUER);
    a
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn short_outage_reopens_session_but_never_resumes_motion_without_new_approval() {
    let (ze, zc) = pair(17461).await;
    let auth = approved();
    let cc = CentralConfig {
        robot: "r1".into(),
        authority: Some(auth.clone()),
        ..Default::default()
    };
    let ec = EdgeConfig {
        robot: "r1".into(),
        blackout: Some((Duration::from_millis(1500), Duration::from_millis(2000))), // 0.5 s 단절
        ..Default::default()
    };
    let ev: Events = Arc::default();
    let (rx, f) = feeder();
    let dl = Instant::now() + Duration::from_secs(6);
    let evc = ev.clone();
    let edge = tokio::spawn(async move {
        run_edge_with(
            &ze,
            &ec,
            CoreBackend::new(1, false, &[ISSUER]),
            dl,
            recorder(&evc, "edge"),
        )
        .await
        .expect("edge")
    });
    // 새 주행 승인(임무 계층 흉내): 복구 뒤 충분히 지난 시점
    let a2 = auth.clone();
    let evg = ev.clone();
    let granter = tokio::spawn(async move {
        tokio::time::sleep(Duration::from_millis(4300)).await;
        let e = a2.lock().expect("lock").grant(ISSUER);
        evg.lock()
            .expect("lock")
            .push((wall_ms(), "test.regrant".into(), e.to_string()));
    });
    let cen = run_central(&zc, &cc, rx, dl, recorder(&ev, "central"))
        .await
        .expect("central");
    let es = edge.await.expect("join");
    f.abort();
    granter.await.expect("join");
    let dump = format!("{:#?}\n{cen:?}\n{es:?}", ev.lock().expect("lock"));
    // 단절 중 Central은 링크 상실을 판정하고, 복구 뒤 새 세션을 자동으로 받는다(통신 복구의 자동 부분).
    assert_eq!(cen.lost_events, 1, "{dump}");
    assert!(cen.grants >= 2, "{dump}");
    // 그러나 통신 원인의 정지도 승인을 철회한다 → 새 승인 전에는 비영 출력이 재개되지 않는다.
    assert!(
        cen.approval_revocations.iter().any(|r| r == "EdgeStopped"),
        "{dump}"
    );
    assert_eq!(
        es.out_to_nonzero, 2,
        "처음 + 새 승인 뒤 한 번뿐이어야 한다: {dump}"
    );
    let nz = ms_of(&ev, "edge.output_nonzero");
    let regrant_t = ms_of(&ev, "test.regrant")[0];
    assert!(
        nz[1] > regrant_t,
        "비영 출력 재개는 새 승인 뒤여야 한다: nz {nz:?} regrant {regrant_t}"
    );
    let reopened = ms_of(&ev, "central.granted");
    assert!(
        reopened.iter().any(|g| *g < regrant_t && *g > nz[0]),
        "새 세션은 승인 전에 이미 자동으로 열렸어야 한다: {dump}"
    );
    eprintln!(
        "MEASURE short_outage new_session_before_regrant=true regrant_to_motion_ms={:.0} gated_zero_cmds={}",
        nz[1] - regrant_t,
        cen.gated_zero_cmds
    );
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn long_outage_needs_local_reset_and_new_approval() {
    let (ze, zc) = pair(17462).await;
    let auth = approved();
    let cc = CentralConfig {
        robot: "r2".into(),
        authority: Some(auth.clone()),
        ..Default::default()
    };
    let ec = EdgeConfig {
        robot: "r2".into(),
        // 3 s 단절(코어는 명령 시한 0.25 s 뒤 TIMEOUT_STOPPED, 2 s 더 지나 LINK_LOST 래치), 5.0 s에 로컬 reset(운영자)
        blackout: Some((Duration::from_millis(1500), Duration::from_millis(4500))),
        local_reset_at: Some(Duration::from_millis(5000)),
        ..Default::default()
    };
    let ev: Events = Arc::default();
    let (rx, f) = feeder();
    let dl = Instant::now() + Duration::from_secs(9);
    let evc = ev.clone();
    let edge = tokio::spawn(async move {
        run_edge_with(
            &ze,
            &ec,
            CoreBackend::new(2, false, &[ISSUER]),
            dl,
            recorder(&evc, "edge"),
        )
        .await
        .expect("edge")
    });
    // 7.0 s에 새 주행 승인(운영자·임무 계층 흉내)
    let a2 = auth.clone();
    let evg = ev.clone();
    let granter = tokio::spawn(async move {
        tokio::time::sleep(Duration::from_millis(7300)).await; // 연결 수립·시작 지연 감안
        let e = a2.lock().expect("lock").grant(ISSUER);
        evg.lock()
            .expect("lock")
            .push((wall_ms(), "test.regrant".into(), e.to_string()));
    });
    let cen = run_central(&zc, &cc, rx, dl, recorder(&ev, "central"))
        .await
        .expect("central");
    let es = edge.await.expect("join");
    f.abort();
    granter.await.expect("join");
    let events = ev.lock().expect("lock").clone();
    let dump = format!("{events:#?}\n{cen:?}\n{es:?}");

    // 래치 후 링크가 돌아왔을 때 Central은 승인을 철회하고, Edge는 reset 전까지 Open을 거부한다.
    assert!(
        cen.approval_revocations
            .iter()
            .any(|r| r == "EdgeLatched" || r == "EdgeStopped"),
        "{dump}"
    );
    assert!(
        es.open_denied
            .get("LATCHED_RESET_REQUIRED")
            .copied()
            .unwrap_or(0)
            > 0,
        "{dump}"
    );
    // 출력 변화: 0→비영은 정확히 2번(처음, 새 승인 뒤). reset 후 세션이 열려도 승인 전에는 비영이 없어야 한다.
    assert_eq!(es.out_to_nonzero, 2, "{dump}");
    let nz = ms_of(&ev, "edge.output_nonzero");
    let reset_t = ms_of(&ev, "edge.local_reset")[0];
    let regrant_t = ms_of(&ev, "test.regrant")[0];
    assert!(
        nz[1] > regrant_t,
        "비영 출력 재개는 새 승인 뒤여야 한다: reset {reset_t}, regrant {regrant_t}, nz {nz:?}"
    );
    // 승인 전에 세션은 이미 다시 열렸다(링크·무장은 복구됐지만 움직이지는 않았다).
    let grants = ms_of(&ev, "central.granted");
    assert!(
        grants.iter().any(|g| *g > reset_t && *g < regrant_t),
        "reset 뒤 승인 전에 새 세션이 열려야 한다: {dump}"
    );
    eprintln!("MEASURE long_outage reset_to_new_grant_ms={:.0} regrant_to_motion_ms={:.0} gated_zero_cmds={}",
        grants.iter().find(|g| **g > reset_t).map_or(f64::NAN, |g| g - reset_t), nz[1] - regrant_t, cen.gated_zero_cmds);
    assert!(cen.gated_zero_cmds > 0, "{dump}");
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn safety_stop_needs_new_approval_even_after_reset() {
    let (ze, zc) = pair(17463).await;
    let auth = approved();
    let cc = CentralConfig {
        robot: "r3".into(),
        authority: Some(auth.clone()),
        ..Default::default()
    };
    let ec = EdgeConfig {
        robot: "r3".into(),
        inject_safety_stop_at: Some(Duration::from_millis(1500)),
        local_reset_at: Some(Duration::from_millis(2500)),
        ..Default::default()
    };
    let ev: Events = Arc::default();
    let (rx, f) = feeder();
    let dl = Instant::now() + Duration::from_secs(6);
    let evc = ev.clone();
    let edge = tokio::spawn(async move {
        run_edge_with(
            &ze,
            &ec,
            CoreBackend::new(3, false, &[ISSUER]),
            dl,
            recorder(&evc, "edge"),
        )
        .await
        .expect("edge")
    });
    let a2 = auth.clone();
    let evg = ev.clone();
    let granter = tokio::spawn(async move {
        tokio::time::sleep(Duration::from_millis(4800)).await;
        let e = a2.lock().expect("lock").grant(ISSUER);
        evg.lock()
            .expect("lock")
            .push((wall_ms(), "test.regrant".into(), e.to_string()));
    });
    let cen = run_central(&zc, &cc, rx, dl, recorder(&ev, "central"))
        .await
        .expect("central");
    let es = edge.await.expect("join");
    f.abort();
    granter.await.expect("join");
    let dump = format!("{:#?}\n{cen:?}\n{es:?}", ev.lock().expect("lock"));
    assert!(
        cen.approval_revocations
            .iter()
            .any(|r| r == "EdgeLatched" || r == "EdgeStopped"),
        "{dump}"
    );
    assert_eq!(es.out_to_nonzero, 2, "{dump}");
    let nz = ms_of(&ev, "edge.output_nonzero");
    let regrant_t = ms_of(&ev, "test.regrant")[0];
    assert!(
        nz[1] > regrant_t,
        "안전 정지 뒤 재개는 새 승인 이후여야 한다: {nz:?} regrant {regrant_t}"
    );
    // 안전 정지 때 세션은 닫혔고(Edge 래치), reset 뒤 새 세션이 열렸다 → grants 2회 이상
    assert!(cen.grants >= 2, "{dump}");
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn forged_old_epoch_and_stale_commands_are_rejected_by_real_core() {
    let (ze, zc) = pair(17464).await;
    let auth = approved();
    let cc = CentralConfig {
        robot: "r4".into(),
        authority: Some(auth),
        ..Default::default()
    };
    let ec = EdgeConfig {
        robot: "r4".into(),
        ..Default::default()
    };
    let ev: Events = Arc::default();
    let (rx, f) = feeder();
    let dl = Instant::now() + Duration::from_secs(4);
    let evc = ev.clone();
    let edge = tokio::spawn(async move {
        run_edge_with(
            &ze,
            &ec,
            CoreBackend::new(4, false, &[ISSUER]),
            dl,
            recorder(&evc, "edge"),
        )
        .await
        .expect("edge")
    });
    // 위조 프레임 주입 태스크: 세션이 열린 뒤(1.5 s) 같은 키로 잘못된 명령을 직접 발행한다.
    let zc2 = zc.clone();
    let evi = ev.clone();
    let injector = tokio::spawn(async move {
        tokio::time::sleep(Duration::from_millis(1800)).await;
        let granted = evi
            .lock()
            .expect("lock")
            .iter()
            .find(|(_, n, _)| n == "central.granted")
            .map(|(_, _, d)| d.clone())
            .expect("granted 로그");
        // "session <sid> gen <g>" 해석
        let parts: Vec<&str> = granted.split_whitespace().collect();
        let sid: u64 = parts[1].parse().expect("sid");
        let gen: u32 = parts[3].parse().expect("gen");
        let publ = zc2
            .declare_publisher("limo/r4/link/cmd")
            .await
            .expect("pub");
        let mk = |sid, gen, seq, tok| {
            encode(&Frame::Cmd(Envelope {
                session_id: sid,
                generation: gen,
                seq,
                echo_token: tok,
                nonce: 0,
                ttl_ms: 200,
                vx: 0.1,
                wz: 0.0,
            }))
        };
        // (1) 이전 세션 ID  (2) 잘못된 세대  (3) 재전송(seq=1은 이미 지남)  (4) 오래된 토큰(token 1, 수 초 전)  (5) 발급한 적 없는 토큰
        publ.put(mk(sid - 1, gen, 10_000_000, 1))
            .await
            .expect("put");
        publ.put(mk(sid, gen + 5, 10_000_001, 1))
            .await
            .expect("put");
        publ.put(mk(sid, gen, 1, 1)).await.expect("put");
        publ.put(mk(sid, gen, 10_000_002, 1)).await.expect("put");
        publ.put(mk(sid, gen, 10_000_003, 9_999_999))
            .await
            .expect("put");
    });
    let cen = run_central(&zc, &cc, rx, dl, recorder(&ev, "central"))
        .await
        .expect("central");
    let es = edge.await.expect("join");
    f.abort();
    injector.await.expect("join");
    let v = |k: &str| es.verdicts.get(k).copied().unwrap_or(0);
    let dump = format!("{:?}\n{cen:?}", es.verdicts);
    assert!(
        v("Rejected::OLD_SESSION") >= 2,
        "이전 세션·잘못된 세대 거부: {dump}"
    );
    assert!(v("Rejected::STALE_SEQ") >= 1, "재전송 거부: {dump}");
    assert!(v("Rejected::STALE_TOKEN") >= 1, "오래된 토큰 거부: {dump}");
    assert!(
        v("Rejected::UNKNOWN_TOKEN") >= 1,
        "발급한 적 없는 토큰 거부: {dump}"
    );
    // 위조 명령이 정상 흐름을 깨지 않았다: 거부된 명령은 상태(seq·목표)를 바꾸지 않으므로 출력은 끊기지 않는다.
    assert_eq!(cen.lost_events, 0, "{dump}");
    assert_eq!(es.out_to_nonzero, 1, "{dump}");
    assert_eq!(
        es.out_to_zero, 0,
        "정상 명령은 계속 수락되어 출력이 0으로 떨어지지 않아야 한다: {dump}"
    );
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn central_exit_stops_edge_locally_within_command_validity() {
    let (ze, zc) = pair(17465).await;
    let auth = approved();
    let cc = CentralConfig {
        robot: "r5".into(),
        authority: Some(auth),
        ..Default::default()
    };
    let ec = EdgeConfig {
        robot: "r5".into(),
        ..Default::default()
    };
    let ev: Events = Arc::default();
    let (rx, f) = feeder();
    let central_dl = Instant::now() + Duration::from_millis(2500); // Central이 먼저 사라진다(프로세스 종료 흉내)
    let edge_dl = Instant::now() + Duration::from_secs(6);
    let evc = ev.clone();
    let edge = tokio::spawn(async move {
        run_edge_with(
            &ze,
            &ec,
            CoreBackend::new(5, false, &[ISSUER]),
            edge_dl,
            recorder(&evc, "edge"),
        )
        .await
        .expect("edge")
    });
    let cen = run_central(&zc, &cc, rx, central_dl, recorder(&ev, "central"))
        .await
        .expect("central");
    let central_end = wall_ms();
    drop(zc); // Central 세션 종료 → 더 이상 heartbeat 수신·명령 발행 없음
    let es = edge.await.expect("join");
    f.abort();
    let zero = ms_of(&ev, "edge.output_zero");
    let stop_after = zero
        .iter()
        .find(|t| **t >= central_end - 60.0)
        .copied()
        .expect("출력 0 사건");
    let delay = stop_after - central_end;
    eprintln!("MEASURE central_exit_to_edge_output_zero_ms={delay:.0}");
    // 마지막 명령은 종료 직전(≤50 ms 전)에 나갔고 유효기간 250 ms + 출력 주기 20 ms → 약 350 ms 이내가 정상 범위.
    assert!(
        delay < 450.0,
        "Central 종료 뒤 Edge 출력이 0이 되기까지 {delay} ms\n{cen:?}\n{es:?}"
    );
    // 이후 2 s 더 조용하면 코어가 LINK_LOST로 래치한다(edge_status 사건에 state 5).
    let latched = ev
        .lock()
        .expect("lock")
        .iter()
        .any(|(_, n, d)| n == "edge.edge_status" && d.starts_with("state 5"));
    assert!(latched, "{:?}", ev.lock().expect("lock"));
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn forged_approvals_are_rejected_by_the_real_core() {
    let (ze, zc) = pair(17466).await;
    let auth = approved();
    let cc = CentralConfig {
        robot: "r6".into(),
        authority: Some(auth),
        ..Default::default()
    };
    let ec = EdgeConfig {
        robot: "r6".into(),
        ..Default::default()
    };
    let ev: Events = Arc::default();
    let (rx, f) = feeder();
    let dl = Instant::now() + Duration::from_secs(4);
    let evc = ev.clone();
    let edge = tokio::spawn(async move {
        run_edge_with(
            &ze,
            &ec,
            CoreBackend::new(6, false, &[ISSUER]),
            dl,
            recorder(&evc, "edge"),
        )
        .await
        .expect("edge")
    });
    let zc2 = zc.clone();
    let injector = tokio::spawn(async move {
        // 최신 heartbeat에서 Edge의 boot·fault_epoch를 읽어 위조 승인을 만든다(요청자가 정상 값을 알고 있어도 거부되어야 하는 경우 포함).
        let sub = zc2
            .declare_subscriber("limo/r6/link/hb")
            .await
            .expect("sub");
        let (mut boot, mut fe) = (0u64, 0u32);
        let until = Instant::now() + Duration::from_millis(1500);
        while Instant::now() < until {
            if let Ok(Ok(s)) =
                tokio::time::timeout(Duration::from_millis(200), sub.recv_async()).await
            {
                if let Ok(Frame::Hb {
                    boot: b,
                    fault_epoch: f,
                    ..
                }) = limo_link::frame::decode(&s.payload().to_bytes())
                {
                    boot = b;
                    fe = f;
                }
            }
        }
        let publ = zc2
            .declare_publisher("limo/r6/link/approve")
            .await
            .expect("pub");
        let mk = |boot, fe, ap| {
            encode(&Frame::Approve {
                issuer: ISSUER,
                boot,
                fault_epoch: fe,
                approval_epoch: ap,
                valid_ms: 3000,
            })
        };
        publ.put(mk(boot, fe + 7, u64::MAX / 2)).await.expect("put"); // (1) 다른 정지 세대
        publ.put(mk(boot, fe, 1)).await.expect("put"); //                (2) 이미 지난 승인 번호(재사용)
        publ.put(mk(boot ^ 0xFFFF, fe, u64::MAX / 2))
            .await
            .expect("put"); // (3) 다른 부팅 대상
    });
    let cen = run_central(&zc, &cc, rx, dl, recorder(&ev, "central"))
        .await
        .expect("central");
    let es = edge.await.expect("join");
    f.abort();
    injector.await.expect("join");
    let v = |k: &str| es.approvals.get(k).copied().unwrap_or(0);
    let dump = format!("{:?}\n{cen:?}", es.approvals);
    assert!(v("STALE_FAULT_EPOCH") >= 1, "{dump}");
    assert!(v("APPROVAL_REPLAY") >= 1, "{dump}");
    assert!(v("BOOT_MISMATCH") >= 1, "{dump}");
    // 위조 요청은 정상 승인·출력에 영향이 없다(거부는 상태를 바꾸지 않는다).
    assert_eq!(es.out_to_zero, 0, "{dump}");
    assert_eq!(es.out_to_nonzero, 1, "{dump}");
}

/// 일시적 통신 손실(명령 유효기간 안): 정지 이벤트가 없으므로 같은 세션·같은 승인이 이어지고 재승인·새 세션이 필요 없다.
/// (통신 복구와 새 Open/Grant만으로 권한을 복구하는 것이 아니라, 아직 아무것도 무효화되지 않았다는 뜻이다.)
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn transient_loss_within_validity_keeps_session_and_approval() {
    let (ze, zc) = pair(17467).await;
    let auth = approved();
    let cc = CentralConfig {
        robot: "r7".into(),
        authority: Some(auth.clone()),
        ..Default::default()
    };
    let ec = EdgeConfig {
        robot: "r7".into(),
        blackout: Some((Duration::from_millis(1500), Duration::from_millis(1560))), // 60 ms 손실(명령 유효기간 200 ms 안; 최악 공백 = 손실 60 + 명령 주기 50 + 지터 → 여유 약 90 ms. 100 ms로 두면 병렬 시험 부하에서 간헐적으로 유효기간을 넘겼다)
        ..Default::default()
    };
    let ev: Events = Arc::default();
    let (rx, f) = feeder();
    let dl = Instant::now() + Duration::from_secs(3);
    let evc = ev.clone();
    let edge = tokio::spawn(async move {
        run_edge_with(
            &ze,
            &ec,
            CoreBackend::new(7, false, &[ISSUER]),
            dl,
            recorder(&evc, "edge"),
        )
        .await
        .expect("edge")
    });
    let cen = run_central(&zc, &cc, rx, dl, recorder(&ev, "central"))
        .await
        .expect("central");
    let es = edge.await.expect("join");
    f.abort();
    let dump = format!("{:#?}\n{cen:?}\n{es:?}", ev.lock().expect("lock"));
    assert_eq!(cen.grants, 1, "새 세션 없이 이어져야 한다: {dump}");
    assert_eq!(cen.lost_events, 0, "{dump}");
    assert!(cen.approval_revocations.is_empty(), "{dump}");
    assert!(auth.lock().expect("lock").permits(), "{dump}");
    assert_eq!(es.out_to_nonzero, 1, "{dump}");
    assert_eq!(es.out_to_zero, 0, "출력이 끊기지 않았어야 한다: {dump}");
    assert_eq!(es.opens, 1, "{dump}");
}

/// 인증된 통신 주체(Central 링크)와 실제 주행 승인 권한의 구분: 승인 출처가 Edge의 allowlist에 없으면 링크가 아무리 정상이어도 움직일 수 없다.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn communication_principal_without_approval_authority_cannot_move() {
    let (ze, zc) = pair(17468).await;
    let auth = Arc::new(Mutex::new(DriveAuthority::new()));
    auth.lock().expect("lock").grant(ISSUER + 22); // 등록되지 않은 출처
    let cc = CentralConfig {
        robot: "r8".into(),
        authority: Some(auth),
        ..Default::default()
    };
    let ec = EdgeConfig {
        robot: "r8".into(),
        ..Default::default()
    };
    let ev: Events = Arc::default();
    let (rx, f) = feeder();
    let dl = Instant::now() + Duration::from_secs(3);
    let evc = ev.clone();
    let edge = tokio::spawn(async move {
        run_edge_with(
            &ze,
            &ec,
            CoreBackend::new(8, false, &[ISSUER]),
            dl,
            recorder(&evc, "edge"),
        )
        .await
        .expect("edge")
    });
    let cen = run_central(&zc, &cc, rx, dl, recorder(&ev, "central"))
        .await
        .expect("central");
    let es = edge.await.expect("join");
    f.abort();
    let dump = format!("{cen:?}\n{es:?}");
    assert!(
        es.approvals.get("ISSUER_NOT_ALLOWED").copied().unwrap_or(0) > 3,
        "{dump}"
    );
    assert_eq!(es.approvals.get("APPROVED"), None, "{dump}");
    assert_eq!(
        es.out_to_nonzero, 0,
        "링크는 정상이지만 승인 권한이 없으므로 움직이면 안 된다: {dump}"
    );
    assert!(cen.grants >= 1 && cen.gated_zero_cmds > 10, "{dump}");
}
