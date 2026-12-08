//! 같은 프로세스 안의 두 Zenoh 세션(루프백 TCP)으로 Central 클라이언트와 시험용 Edge 모의를 연결해 시나리오를 확인한다.
//! 루프백(127.0.0.1)만 쓰고 멀티캐스트 탐색을 끄므로 실제 네트워크 인터페이스에 영향이 없다.
use std::time::{Duration, Instant};

use limo_link::{peer_config, run_central, run_edge, CentralConfig, EdgeConfig};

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

fn cfgs(robot: &str) -> (CentralConfig, EdgeConfig) {
    (
        CentralConfig {
            robot: robot.into(),
            ..Default::default()
        },
        EdgeConfig {
            robot: robot.into(),
            ..Default::default()
        },
    )
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn session_arms_and_commands_flow() {
    let (ze, zc) = pair(17451).await;
    let (cc, ec) = cfgs("t1");
    let (tx, rx) = tokio::sync::watch::channel((0.1, 0.0));
    let feeder = tokio::spawn(async move {
        loop {
            tokio::time::sleep(Duration::from_millis(50)).await;
            if tx.send((0.1, 0.0)).is_err() {
                break;
            }
        }
    });
    let dl = Instant::now() + Duration::from_secs(3);
    let edge = tokio::spawn(async move { run_edge(&ze, &ec, dl, |_, _| {}).await.expect("edge") });
    let cen = run_central(&zc, &cc, rx, dl, |_, _| {})
        .await
        .expect("central");
    let es = edge.await.expect("join");
    feeder.abort();
    assert_eq!(cen.grants, 1, "{cen:?} edge {es:?}");
    assert_eq!(es.verdicts.get("Armed"), Some(&1));
    let acc = *es.verdicts.get("Accepted").unwrap_or(&0);
    assert!(acc > 30, "accepted {acc}, verdicts {:?}", es.verdicts);
    assert_eq!(
        es.verdicts
            .keys()
            .filter(|k| k.starts_with("Rejected"))
            .count(),
        0,
        "{:?}",
        es.verdicts
    );
    assert_eq!(cen.lost_events, 0);
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn stale_inputs_stop_commands() {
    // 입력 생산자가 없으면(Nav2 정지 흉내) Central은 명령을 만들지 않는다(InputsStale) — 오래된 목표로 계속 보내지 않음.
    let (ze, zc) = pair(17452).await;
    let (cc, ec) = cfgs("t2");
    let (_tx, rx) = tokio::sync::watch::channel((0.1, 0.0));
    let dl = Instant::now() + Duration::from_secs(2);
    let edge = tokio::spawn(async move { run_edge(&ze, &ec, dl, |_, _| {}).await.expect("edge") });
    let cen = run_central(&zc, &cc, rx, dl, |_, _| {})
        .await
        .expect("central");
    let es = edge.await.expect("join");
    assert!(
        cen.make_errors.get("InputsStale").copied().unwrap_or(0) > 10,
        "{:?}",
        cen.make_errors
    );
    assert_eq!(es.verdicts.get("Accepted"), None, "{:?}", es.verdicts);
    assert_eq!(es.out_to_nonzero, 0);
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn edge_crash_detected_and_new_session_after_restart() {
    let (ze, zc) = pair(17453).await;
    let (cc, ec) = cfgs("t3");
    let (tx, rx) = tokio::sync::watch::channel((0.1, 0.0));
    let feeder = tokio::spawn(async move {
        loop {
            tokio::time::sleep(Duration::from_millis(50)).await;
            if tx.send((0.1, 0.0)).is_err() {
                break;
            }
        }
    });
    let dl = Instant::now() + Duration::from_secs(5);
    let central = tokio::spawn(async move {
        run_central(&zc, &cc, rx, dl, |_, _| {})
            .await
            .expect("central")
    });
    // 첫 Edge: 1.5 s 후 강제 중단(abort = 프로세스 정지 흉내, heartbeat 중단)
    let ec1 = ec.clone();
    let ze = std::sync::Arc::new(ze);
    let ze1 = ze.clone();
    let e1 = tokio::spawn(async move { run_edge(&ze1, &ec1, dl, |_, _| {}).await });
    tokio::time::sleep(Duration::from_millis(1500)).await;
    e1.abort();
    tokio::time::sleep(Duration::from_millis(800)).await; // > lost_after(300 ms)
    let ze2 = ze.clone();
    let e2 = tokio::spawn(async move { run_edge(&ze2, &ec, dl, |_, _| {}).await.expect("edge2") });
    let cen = central.await.expect("join");
    let es2 = e2.await.expect("join");
    feeder.abort();
    assert_eq!(cen.lost_events, 1, "{cen:?}");
    assert_eq!(cen.grants, 2, "새 Edge에서 새 세션을 받아야 함: {cen:?}");
    assert_eq!(cen.regrant_ms.len(), 1);
    assert_eq!(es2.verdicts.get("Armed"), Some(&1), "{:?}", es2.verdicts);
    assert!(
        es2.verdicts.get("Accepted").copied().unwrap_or(0) > 10,
        "{:?}",
        es2.verdicts
    );
}
