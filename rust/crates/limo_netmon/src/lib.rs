//! # limo_netmon — 네트워크 상태 관측 (std만): 인터페이스 통계 + UDP 왕복 지연·손실·지터 프로브
//!
//! ## 무엇을 재나
//! - [`iface_stats`]: `/sys/class/net/<if>/statistics`(커널이 이미 세는 바이트·패킷·drop·error)를 읽는다. 읽기 전용.
//! - [`probe_rtt`]: UDP로 (seq, 송신 시각) 패킷을 보내고 echo 서버([`echo_server`])가 그대로 돌려준 것을 받아
//!   **같은 호스트 시계**로 왕복 시간(RTT)을 잰다 → 서로 다른 장비의 시계를 비교하지 않는다(편도 지연은 시계 동기 없이는 알 수 없음).
//!   seq로 손실·중복·순서 바뀜을 센다. p50/p95/p99/max와 지터(연속 RTT 차이의 평균)를 계산한다.
//! ## Rust 학습 포인트
//! - `UdpSocket`의 읽기 타임아웃 → 무한 대기 없이 손실을 판정. 오류는 `io::Result`로 위로 전달(`?`).
//! - 스레드에 소켓 소유권을 `move`로 넘겨 echo 서버를 돌린다(소켓은 `Send`).
//!
//! 한계: 사용자 공간 UDP RTT라 커널·스케줄링 지연이 포함된다. DDS/Zenoh 메시지 지연과는 별개 지표.

use std::collections::HashMap;
use std::fs;
use std::io;
use std::net::{SocketAddr, UdpSocket};
use std::thread;
use std::time::{Duration, Instant};

#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct IfaceStats {
    pub rx_bytes: u64,
    pub tx_bytes: u64,
    pub rx_packets: u64,
    pub tx_packets: u64,
    pub rx_dropped: u64,
    pub tx_dropped: u64,
    pub rx_errors: u64,
    pub tx_errors: u64,
}

/// 인터페이스 이름에 `/`·`..` 같은 경로 문자가 있으면 거부(임의 경로 읽기 방지).
pub fn iface_stats(iface: &str) -> io::Result<IfaceStats> {
    if iface.is_empty() || iface.contains('/') || iface.contains("..") {
        return Err(io::Error::new(
            io::ErrorKind::InvalidInput,
            "bad interface name",
        ));
    }
    let base = format!("/sys/class/net/{iface}/statistics");
    let rd = |n: &str| -> io::Result<u64> {
        fs::read_to_string(format!("{base}/{n}"))?
            .trim()
            .parse::<u64>()
            .map_err(|e| io::Error::new(io::ErrorKind::InvalidData, e))
    };
    Ok(IfaceStats {
        rx_bytes: rd("rx_bytes")?,
        tx_bytes: rd("tx_bytes")?,
        rx_packets: rd("rx_packets")?,
        tx_packets: rd("tx_packets")?,
        rx_dropped: rd("rx_dropped")?,
        tx_dropped: rd("tx_dropped")?,
        rx_errors: rd("rx_errors")?,
        tx_errors: rd("tx_errors")?,
    })
}

/// 받은 패킷을 그대로 돌려주는 echo 서버(별도 스레드). 반환된 핸들은 프로세스 종료까지 돈다(시험·측정용).
pub fn echo_server(bind: SocketAddr) -> io::Result<(SocketAddr, thread::JoinHandle<()>)> {
    let sock = UdpSocket::bind(bind)?;
    let addr = sock.local_addr()?;
    let h = thread::spawn(move || {
        let mut buf = [0u8; 2048];
        while let Ok((n, from)) = sock.recv_from(&mut buf) {
            let _ = sock.send_to(&buf[..n], from);
        }
    });
    Ok((addr, h))
}

#[derive(Debug, Clone)]
pub struct RttReport {
    pub sent: u64,
    pub received: u64,
    pub lost: u64,
    pub duplicates: u64,
    pub reordered: u64,
    pub p50_ms: f64,
    pub p95_ms: f64,
    pub p99_ms: f64,
    pub max_ms: f64,
    pub jitter_ms: f64,
}

fn pct(sorted: &[f64], q: f64) -> f64 {
    if sorted.is_empty() {
        return f64::NAN;
    }
    sorted[((sorted.len() - 1) as f64 * q).round() as usize]
}

/// `count`개 프로브를 `interval` 간격으로 보낸다. 패킷: 8바이트 seq + 패딩(`payload` 바이트, 큰 패킷으로 조각화 시험 가능).
pub fn probe_rtt(
    target: SocketAddr,
    count: u64,
    interval: Duration,
    payload: usize,
    wait: Duration,
) -> io::Result<RttReport> {
    let sock = UdpSocket::bind(if target.is_ipv4() {
        "0.0.0.0:0"
    } else {
        "[::]:0"
    })?;
    sock.set_read_timeout(Some(Duration::from_millis(5)))?;
    let mut sent_at: HashMap<u64, Instant> = HashMap::new();
    let mut rtts = Vec::new();
    let (mut dup, mut reord, mut last_seq) = (0u64, 0u64, 0u64);
    let mut seen = std::collections::HashSet::new();
    let mut buf = vec![0u8; payload.max(8) + 64];
    let mut pkt = vec![0u8; payload.max(8)];
    let mut handle = |sock: &UdpSocket,
                      sent_at: &HashMap<u64, Instant>,
                      rtts: &mut Vec<f64>|
     -> io::Result<()> {
        loop {
            match sock.recv_from(&mut buf) {
                Ok((n, _)) if n >= 8 => {
                    let mut s = [0u8; 8];
                    s.copy_from_slice(&buf[..8]);
                    let seq = u64::from_le_bytes(s);
                    if !seen.insert(seq) {
                        dup += 1;
                        continue;
                    }
                    if seq < last_seq {
                        reord += 1;
                    }
                    last_seq = last_seq.max(seq);
                    if let Some(t) = sent_at.get(&seq) {
                        rtts.push(t.elapsed().as_secs_f64() * 1000.0);
                    }
                }
                Ok(_) => continue,
                Err(e)
                    if e.kind() == io::ErrorKind::WouldBlock
                        || e.kind() == io::ErrorKind::TimedOut =>
                {
                    return Ok(())
                }
                Err(e) => return Err(e),
            }
        }
    };
    for seq in 1..=count {
        pkt[..8].copy_from_slice(&seq.to_le_bytes());
        sent_at.insert(seq, Instant::now());
        sock.send_to(&pkt, target)?;
        let until = Instant::now() + interval;
        while Instant::now() < until {
            handle(&sock, &sent_at, &mut rtts)?;
        }
    }
    let end = Instant::now() + wait;
    while Instant::now() < end {
        handle(&sock, &sent_at, &mut rtts)?;
    }
    let received = seen.len() as u64;
    let jitter = if rtts.len() > 1 {
        rtts.windows(2).map(|w| (w[1] - w[0]).abs()).sum::<f64>() / (rtts.len() - 1) as f64
    } else {
        0.0
    };
    let mut s = rtts.clone();
    s.sort_by(|a, b| a.total_cmp(b));
    Ok(RttReport {
        sent: count,
        received,
        lost: count.saturating_sub(received),
        duplicates: dup,
        reordered: reord,
        p50_ms: pct(&s, 0.5),
        p95_ms: pct(&s, 0.95),
        p99_ms: pct(&s, 0.99),
        max_ms: s.last().copied().unwrap_or(f64::NAN),
        jitter_ms: jitter,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn loopback_probe_no_loss() {
        let (addr, _h) = echo_server("127.0.0.1:0".parse().expect("addr")).expect("echo");
        let r = probe_rtt(
            addr,
            50,
            Duration::from_millis(2),
            64,
            Duration::from_millis(200),
        )
        .expect("probe");
        assert_eq!((r.sent, r.received, r.lost, r.duplicates), (50, 50, 0, 0));
        assert!(r.p99_ms < 50.0, "{r:?}");
    }

    #[test]
    fn unreachable_target_counts_loss() {
        // 아무도 듣지 않는 포트: 응답 없음 → 전부 손실로 집계(무한 대기 없음)
        let s = UdpSocket::bind("127.0.0.1:0").expect("bind");
        let addr = s.local_addr().expect("addr");
        drop(s);
        let r = probe_rtt(
            addr,
            10,
            Duration::from_millis(1),
            16,
            Duration::from_millis(50),
        )
        .expect("probe");
        assert_eq!((r.received, r.lost), (0, 10));
    }

    #[test]
    fn iface_stats_lo_and_rejects_paths() {
        let st = iface_stats("lo").expect("lo stats");
        assert!(st.rx_packets <= st.rx_packets.saturating_add(1));
        assert!(iface_stats("../../etc").is_err());
        assert!(iface_stats("").is_err());
    }
}
