//! 교차 검증: C++/Python이 만든 LDC1 파일을 Rust 파서로 검사한다. raw 코덱이면 payload CRC까지 대조.
//! 사용: cargo run -p limo_wire --example ldc_check -- <file.ldc>
use limo_wire::{crc32, parse_ldc1, Codec, Limits};

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let path = std::env::args().nth(1).ok_or("usage: ldc_check <file>")?;
    let bytes = std::fs::read(path)?; // 파일 전체를 소유한 Vec; 아래 뷰는 이를 빌린다
    let v = parse_ldc1(&bytes, &Limits::default())?;
    let crc_ok = v.codec != Codec::Raw || crc32(v.payload) == v.raw_crc32;
    println!(
        "RUST_LDC_OK codec={:?} enc={:?} {}x{} step={} payload={} raw_crc_ok={}",
        v.codec,
        v.encoding,
        v.width,
        v.height,
        v.step,
        v.payload.len(),
        crc_ok
    );
    if crc_ok {
        Ok(())
    } else {
        Err("payload crc mismatch".into())
    }
}
