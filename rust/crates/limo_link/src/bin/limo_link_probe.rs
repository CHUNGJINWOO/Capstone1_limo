//! 가상망 시험용 실행 파일: `edge`(시험용 모의 판정기) 또는 `central`(세션 클라이언트)을 정해진 시간 동안 실행하고
//! 요약 JSON과 사건 로그(JSONL)를 쓴다. 실차·실제 네트워크용이 아니다(격리 netns 안에서만 실행).
//!
//! 사용:
//!   limo_link_probe edge    --listen tcp/10.77.0.1:7450 --secs 60 --out edge.json
//!   limo_link_probe central --connect tcp/10.77.0.1:7450 --secs 60 --out central.json [--vx 0.1]
//! 외부 인자 파서 크레이트 없이 std만으로 인자를 읽는다(의존성 최소화).
use std::fmt::Write as _;
use std::time::{Duration, Instant};

use limo_link::{peer_config, run_central, run_edge, summary, wall_ms, CentralConfig, EdgeConfig};

fn arg(args: &[String], k: &str) -> Option<String> {
    args.iter()
        .position(|a| a == k)
        .and_then(|i| args.get(i + 1))
        .cloned()
}

fn pct_json(v: &[f64]) -> String {
    match summary(v) {
        Some([p50, p95, p99, max, mean]) => {
            format!("{{\"n\":{},\"p50\":{p50:.2},\"p95\":{p95:.2},\"p99\":{p99:.2},\"max\":{max:.2},\"mean\":{mean:.2}}}", v.len())
        }
        None => "{\"n\":0}".into(),
    }
}

fn map_json(m: &std::collections::BTreeMap<String, u64>) -> String {
    let parts: Vec<String> = m.iter().map(|(k, v)| format!("\"{k}\":{v}")).collect();
    format!("{{{}}}", parts.join(","))
}

#[tokio::main(flavor = "multi_thread", worker_threads = 2)]
async fn main() -> Result<(), Box<dyn std::error::Error + Send + Sync>> {
    let args: Vec<String> = std::env::args().collect();
    let role = args.get(1).cloned().unwrap_or_default();
    let secs: f64 = arg(&args, "--secs")
        .and_then(|s| s.parse().ok())
        .unwrap_or(30.0);
    let out = arg(&args, "--out").unwrap_or_else(|| format!("{role}.json"));
    let listen: Vec<String> = arg(&args, "--listen").into_iter().collect();
    let connect: Vec<String> = arg(&args, "--connect").into_iter().collect();
    let z = zenoh::open(peer_config(&listen, &connect)?).await?;
    let deadline = Instant::now() + Duration::from_secs_f64(secs);
    let mut events = String::new();
    let log = |k: &str, d: String| {
        let _ = writeln!(
            events,
            "{{\"wall_ms\":{:.3},\"kind\":\"{k}\",\"detail\":\"{d}\"}}",
            wall_ms()
        );
    };
    let json = match role.as_str() {
        "edge" => {
            let st = run_edge(&z, &EdgeConfig::default(), deadline, log).await?;
            format!(
                "{{\"role\":\"edge\",\"secs\":{secs},\"opens\":{},\"verdicts\":{},\"token_age_ms\":{},\"valid_gap_ms\":{},\"out_to_zero\":{},\"out_to_nonzero\":{},\"open_to_motion_ms\":{}}}",
                st.opens, map_json(&st.verdicts), pct_json(&st.token_age_ms), pct_json(&st.valid_gap_ms), st.out_to_zero, st.out_to_nonzero,
                pct_json(&st.open_to_motion_ms)
            )
        }
        "central" => {
            let vx: f64 = arg(&args, "--vx")
                .and_then(|s| s.parse().ok())
                .unwrap_or(0.1);
            let (tx, rx) = tokio::sync::watch::channel((vx, 0.0));
            // 입력 생산자: 20 Hz로 같은 명령을 갱신(Nav2 출력 흉내). 값이 같아도 send는 "새 입력"으로 표시된다.
            let feeder = tokio::spawn(async move {
                let mut t = tokio::time::interval(Duration::from_millis(50));
                loop {
                    t.tick().await;
                    if tx.send((vx, 0.0)).is_err() {
                        break;
                    }
                }
            });
            let st = run_central(&z, &CentralConfig::default(), rx, deadline, log).await?;
            feeder.abort();
            format!(
                "{{\"role\":\"central\",\"secs\":{secs},\"hb_rx\":{},\"hb_gap_ms\":{},\"cmds_sent\":{},\"opens_sent\":{},\"grants\":{},\"lost_events\":{},\"regrant_ms\":{},\"make_errors\":{}}}",
                st.hb_rx, pct_json(&st.hb_gap_ms), st.cmds_sent, st.opens_sent, st.grants, st.lost_events, pct_json(&st.regrant_ms),
                map_json(&st.make_errors)
            )
        }
        _ => {
            eprintln!("usage: limo_link_probe edge|central [--listen EP] [--connect EP] [--secs S] [--out F]");
            std::process::exit(3);
        }
    };
    std::fs::write(&out, json + "\n")?;
    std::fs::write(format!("{out}.events.jsonl"), events)?;
    z.close().await?;
    Ok(())
}
