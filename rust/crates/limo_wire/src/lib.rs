//! # limo_wire — 바이너리 메시지 파싱·검증 (Safe Rust, std만 사용)
//!
//! ## 무엇을 하나
//! Depth 압축 컨테이너 **LDC1**의 헤더를 해석하고 무결성(CRC32)과 크기 상한을 검사한다. 같은 형식을 C++
//! (`limo_depth_codec/container.cpp`)과 Python(`depthcodec.py`)으로도 구현했으므로, 세 언어가 같은 바이트를 같은 뜻으로
//! 읽는지 교차 검증하는 기준이 된다. 앞으로 Zenoh 게이트웨이(Rust)가 네트워크에서 받은 바이트를 ROS로 넘기기 **전에**
//! 이 검사를 통과시키는 용도다(손상·위조된 크기 값으로 큰 메모리를 잡지 않게).
//!
//! ## Rust 학습 포인트
//! - **빌림(borrowing)과 수명(lifetime)**: [`LdcView<'a>`]는 입력 `&'a [u8]`를 복사하지 않고 빌려서 payload 슬라이스를
//!   가리킨다. `'a`는 "뷰가 원본 버퍼보다 오래 살 수 없다"는 약속이고, 컴파일러가 이를 강제하므로 C에서 흔한
//!   해제된 버퍼 참조(dangling pointer)가 생기지 않는다.
//! - **Result와 오류 열거형**: 실패 이유를 [`WireError`] enum으로 돌려준다. 예외 대신 타입으로 실패를 표현하므로 호출자가
//!   `?`나 `match`로 반드시 처리하게 된다.
//! - **정수 넘침(overflow)**: 크기 곱셈은 `checked_mul`로 해서, 손상된 헤더의 거대한 값이 넘쳐 작은 수가 되는 버그를 막는다.
//! - `unsafe` 없음(워크스페이스 lint가 금지).

use std::fmt;

/// 헤더 길이 [byte]. C++/Python 구현과 동일.
pub const HEADER_LEN: usize = 40;

/// 압축 방식 번호(Python CODECS 목록 순서와 동일).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Codec {
    Raw = 0,
    Rvl = 1,
    Png1 = 2,
    Png3 = 3,
    Lz4 = 4,
    Zstd1 = 5,
    Zstd3 = 6,
    ShufZstd1 = 7,
}

impl Codec {
    fn from_u8(v: u8) -> Option<Codec> {
        // 열거형 변환을 명시적으로 나열: 정의되지 않은 숫자가 enum 값이 되는 일이 없게(안전한 변환).
        Some(match v {
            0 => Codec::Raw,
            1 => Codec::Rvl,
            2 => Codec::Png1,
            3 => Codec::Png3,
            4 => Codec::Lz4,
            5 => Codec::Zstd1,
            6 => Codec::Zstd3,
            7 => Codec::ShufZstd1,
            _ => return None,
        })
    }
}

/// 픽셀 형식. 바이트/픽셀을 함께 가진다.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Encoding {
    U16C1,
    Mono16,
    F32C1,
}

impl Encoding {
    fn from_u8(v: u8) -> Option<Encoding> {
        match v {
            1 => Some(Encoding::U16C1),
            2 => Some(Encoding::Mono16),
            3 => Some(Encoding::F32C1),
            _ => None,
        }
    }
    /// 픽셀당 바이트 수.
    pub fn bytes_per_pixel(self) -> u32 {
        match self {
            Encoding::U16C1 | Encoding::Mono16 => 2,
            Encoding::F32C1 => 4,
        }
    }
}

/// 수신 측 상한. 기본값은 C++ `Limits`와 같게.
#[derive(Debug, Clone, Copy)]
pub struct Limits {
    pub max_width: u32,
    pub max_height: u32,
    pub max_step: u32,
    pub max_raw_bytes: usize,
}

impl Default for Limits {
    fn default() -> Self {
        Limits {
            max_width: 4096,
            max_height: 4096,
            max_step: 1 << 20,
            max_raw_bytes: 32 << 20,
        }
    }
}

/// 실패 이유. 상위(게이트웨이)는 이 값으로 집계하고 프레임을 버린다.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum WireError {
    Truncated,
    BadMagic,
    BadVersion(u8),
    HeaderCrc,
    UnknownFlags(u8),
    UnknownCodec(u8),
    UnknownEncoding(u8),
    Geometry(&'static str),
    RawLenInconsistent,
    PayloadLen { declared: u32, actual: usize },
}

impl fmt::Display for WireError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{self:?}")
    }
}

impl std::error::Error for WireError {}

/// 검증을 통과한 LDC1 프레임의 "빌린 뷰". payload를 복사하지 않는다.
#[derive(Debug)]
pub struct LdcView<'a> {
    pub codec: Codec,
    pub encoding: Encoding,
    pub big_endian: bool,
    pub width: u32,
    pub height: u32,
    pub step: u32,
    pub raw_len: u32,
    /// 복원된 픽셀의 CRC32 — 압축을 푼 뒤 [`crc32`]로 대조해야 한다(이 크레이트는 압축을 풀지 않는다).
    pub raw_crc32: u32,
    pub payload: &'a [u8],
}

fn le_u32(b: &[u8], off: usize) -> u32 {
    // 길이는 호출 전에 확인했으므로 고정 크기 배열로 바꿀 수 있다. try_into 실패는 없지만 unwrap 대신 패턴으로 처리.
    let mut a = [0u8; 4];
    a.copy_from_slice(&b[off..off + 4]);
    u32::from_le_bytes(a)
}

/// zlib/Python `zlib.crc32`와 같은 CRC-32(IEEE 802.3, 반사 다항식 0xEDB88320).
/// 표(table) 없이 비트 단위로 계산한다 — 헤더 36 byte 검사에는 충분히 빠르고, 의존성이 없다.
pub fn crc32(data: &[u8]) -> u32 {
    let mut crc: u32 = 0xFFFF_FFFF;
    for &byte in data {
        crc ^= u32::from(byte);
        for _ in 0..8 {
            let mask = (crc & 1).wrapping_neg(); // 최하위 비트가 1이면 0xFFFFFFFF, 0이면 0
            crc = (crc >> 1) ^ (0xEDB8_8320 & mask);
        }
    }
    !crc
}

/// LDC1 바이트열을 검사해 뷰를 만든다. 검사 순서는 C++ `decode`와 같다(헤더 CRC를 먼저 확인한 뒤에야 다른 필드를 믿는다).
pub fn parse_ldc1<'a>(blob: &'a [u8], lim: &Limits) -> Result<LdcView<'a>, WireError> {
    if blob.len() < HEADER_LEN {
        return Err(WireError::Truncated);
    }
    if &blob[0..4] != b"LDC1" {
        return Err(WireError::BadMagic);
    }
    if blob[4] != 1 {
        return Err(WireError::BadVersion(blob[4]));
    }
    if crc32(&blob[..36]) != le_u32(blob, 36) || le_u32(blob, 32) != 0 {
        return Err(WireError::HeaderCrc);
    }
    if blob[7] & !1 != 0 {
        return Err(WireError::UnknownFlags(blob[7]));
    }
    let codec = Codec::from_u8(blob[5]).ok_or(WireError::UnknownCodec(blob[5]))?;
    let encoding = Encoding::from_u8(blob[6]).ok_or(WireError::UnknownEncoding(blob[6]))?;
    let (w, h, step) = (le_u32(blob, 8), le_u32(blob, 12), le_u32(blob, 16));
    let (raw_len, plen, raw_crc32) = (le_u32(blob, 20), le_u32(blob, 24), le_u32(blob, 28));
    let bpp = encoding.bytes_per_pixel();
    if w == 0 || h == 0 || w > lim.max_width || h > lim.max_height {
        return Err(WireError::Geometry("width/height"));
    }
    let row = w
        .checked_mul(bpp)
        .ok_or(WireError::Geometry("row overflow"))?;
    if step < row || step > lim.max_step {
        return Err(WireError::Geometry("step"));
    }
    let expected = (row as usize)
        .checked_mul(h as usize)
        .ok_or(WireError::Geometry("size overflow"))?;
    if expected > lim.max_raw_bytes {
        return Err(WireError::Geometry("max_raw_bytes"));
    }
    if raw_len as usize != expected {
        return Err(WireError::RawLenInconsistent);
    }
    let payload = &blob[HEADER_LEN..];
    if payload.len() != plen as usize {
        return Err(WireError::PayloadLen {
            declared: plen,
            actual: payload.len(),
        });
    }
    Ok(LdcView {
        codec,
        encoding,
        big_endian: blob[7] & 1 == 1,
        width: w,
        height: h,
        step,
        raw_len,
        raw_crc32,
        payload,
    })
}

/// 시험용: 올바른 헤더를 만든다(raw 코덱 payload). 다른 크레이트 시험과 교차 검증에 쓴다.
pub fn build_raw_ldc1(
    encoding_id: u8,
    width: u32,
    height: u32,
    step: u32,
    pixels_packed: &[u8],
) -> Vec<u8> {
    let mut h = Vec::with_capacity(HEADER_LEN + pixels_packed.len());
    h.extend_from_slice(b"LDC1");
    h.extend_from_slice(&[1, 0, encoding_id, 0]);
    for v in [
        width,
        height,
        step,
        pixels_packed.len() as u32,
        pixels_packed.len() as u32,
        crc32(pixels_packed),
        0,
    ] {
        h.extend_from_slice(&v.to_le_bytes());
    }
    let hc = crc32(&h[..36]);
    h.extend_from_slice(&hc.to_le_bytes());
    h.extend_from_slice(pixels_packed);
    h
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample() -> Vec<u8> {
        let px: Vec<u8> = (0..(8 * 4 * 2)).map(|i| (i * 7 % 251) as u8).collect();
        build_raw_ldc1(1, 8, 4, 16, &px)
    }

    #[test]
    fn crc32_matches_zlib_reference() {
        // zlib.crc32(b"123456789") == 0xCBF43926 (표준 검증 값)
        assert_eq!(crc32(b"123456789"), 0xCBF4_3926);
    }

    #[test]
    fn valid_frame_parses_without_copy() {
        let b = sample();
        let v = parse_ldc1(&b, &Limits::default()).expect("valid");
        assert_eq!(
            (v.codec, v.encoding, v.width, v.height, v.step),
            (Codec::Raw, Encoding::U16C1, 8, 4, 16)
        );
        assert_eq!(crc32(v.payload), v.raw_crc32);
        assert!(std::ptr::eq(v.payload.as_ptr(), b[HEADER_LEN..].as_ptr())); // 복사 없음
    }

    #[test]
    fn every_single_bit_flip_in_header_is_rejected() {
        let b = sample();
        for i in 0..HEADER_LEN {
            for bit in 0..8 {
                let mut c = b.clone();
                c[i] ^= 1 << bit;
                assert!(
                    parse_ldc1(&c, &Limits::default()).is_err(),
                    "byte {i} bit {bit}"
                );
            }
        }
    }

    #[test]
    fn truncation_and_limits() {
        let b = sample();
        for n in 0..b.len() {
            assert!(parse_ldc1(&b[..n], &Limits::default()).is_err());
        }
        let small = Limits {
            max_width: 4,
            ..Limits::default()
        };
        assert_eq!(
            parse_ldc1(&b, &small).err(),
            Some(WireError::Geometry("width/height"))
        );
        // 헤더 CRC는 맞지만 4096×4096×2 > 32 MiB 상한을 넘게 꾸민 헤더
        let huge = build_raw_ldc1(1, 4096, 4096, 8192, &[]);
        assert!(parse_ldc1(
            &huge,
            &Limits {
                max_raw_bytes: 1 << 20,
                ..Limits::default()
            }
        )
        .is_err());
    }
}
