//! # rvl_sys — 검증된 C RVL 코덱의 FFI와 안전한 Rust 래퍼
//!
//! ## 왜 FFI인가
//! RVL은 C로 이미 검증(ASan/UBSan 퍼징·cppcheck·clang-tidy, Python·C++ 교차 검증)됐다. Rust로 다시 쓰면 같은 검증을
//! 처음부터 반복해야 하므로, C 함수를 그대로 부르고 **경계에서만** 안전성을 보장한다(언어 원칙: 검증된 구현 재사용).
//!
//! ## unsafe 범위와 안전 조건 (이 크레이트만 unsafe 허용)
//! `extern "C"` 함수 호출은 컴파일러가 메모리 안전을 증명할 수 없어 `unsafe` 블록이 필요하다. 각 호출의 안전 조건:
//! - 포인터는 살아 있는 Rust 슬라이스/Vec에서 얻고, 함께 넘기는 길이는 그 슬라이스의 실제 길이다.
//! - 출력 버퍼는 C 함수가 요구하는 최대 크기(`rvl_max_compressed_size`)로 미리 할당한다.
//! - C 디코더는 입력 길이를 넘어 읽지 않고 출력 개수를 넘어 쓰지 않는다(rvl.c 주석·퍼징으로 확인된 계약).
//! - C 함수는 포인터를 저장하지 않는다(호출이 끝나면 빌림도 끝난다) → Rust의 소유권 규칙과 충돌 없음.
//!
//! 공개 API(`encode`, `decode`)는 모두 safe 함수다. 호출자는 unsafe를 쓸 필요가 없다.
#![allow(unsafe_code)] // 위 안전 조건을 지키는 FFI 경계 한 곳에서만 허용(워크스페이스 기본은 deny)

use std::fmt;

extern "C" {
    fn rvl_max_compressed_size(num_pixels: usize) -> usize;
    fn rvl_encode(
        input: *const u16,
        num_pixels: usize,
        out: *mut u8,
        out_cap: usize,
    ) -> std::os::raw::c_long;
    fn rvl_decode(
        input: *const u8,
        in_len: usize,
        out: *mut u16,
        num_pixels: usize,
    ) -> std::os::raw::c_int;
}

/// C 디코더의 오류 코드(rvl.c 주석과 동일한 의미).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RvlError {
    Truncated,
    MalformedVle,
    RunExceedsImage,
    ValueOutOfRange,
    EncodeOverflow,
    Other(i32),
}

impl fmt::Display for RvlError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{self:?}")
    }
}

impl std::error::Error for RvlError {}

/// 16-bit Depth 픽셀(0 = 무효)을 RVL로 압축한다. 입력은 빌리기만 하고(`&[u16]`) 결과는 새 Vec(소유권 이전)으로 돌려준다.
pub fn encode(pixels: &[u16]) -> Result<Vec<u8>, RvlError> {
    // SAFETY: 순수 계산 함수, 포인터 없음.
    let cap = unsafe { rvl_max_compressed_size(pixels.len()) };
    let mut out = vec![0u8; cap];
    // SAFETY: pixels.as_ptr()는 pixels.len()개 u16에 유효, out은 cap 바이트로 할당됨, C 함수는 포인터를 보관하지 않음.
    let n = unsafe { rvl_encode(pixels.as_ptr(), pixels.len(), out.as_mut_ptr(), cap) };
    if n < 0 {
        return Err(RvlError::EncodeOverflow);
    }
    out.truncate(n as usize);
    Ok(out)
}

/// RVL 바이트열을 `num_pixels`개 픽셀로 복원한다. 신뢰할 수 없는 입력(네트워크)을 가정한다.
pub fn decode(data: &[u8], num_pixels: usize) -> Result<Vec<u16>, RvlError> {
    let mut out = vec![0u16; num_pixels];
    // SAFETY: data는 data.len() 바이트 유효, out은 num_pixels개 u16, C 디코더는 두 경계를 넘지 않는다(퍼징 검증된 계약).
    let rc = unsafe { rvl_decode(data.as_ptr(), data.len(), out.as_mut_ptr(), num_pixels) };
    match rc {
        0 => Ok(out),
        -1 => Err(RvlError::Truncated),
        -2 => Err(RvlError::MalformedVle),
        -3 => Err(RvlError::RunExceedsImage),
        -4 => Err(RvlError::ValueOutOfRange),
        e => Err(RvlError::Other(e)),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn lcg(seed: &mut u64) -> u64 {
        *seed = seed
            .wrapping_mul(6364136223846793005)
            .wrapping_add(1442695040888963407);
        *seed >> 33
    }

    #[test]
    fn round_trip_patterns() {
        let mut s = 42u64;
        let cases: Vec<Vec<u16>> = vec![
            vec![],
            vec![0; 100],
            vec![65535; 37],
            (0..1000)
                .map(|i| if i % 5 == 0 { 0 } else { 800 + (i % 13) as u16 })
                .collect(),
            (0..5000).map(|_| lcg(&mut s) as u16).collect(),
        ];
        for px in cases {
            let enc = encode(&px).expect("encode");
            assert_eq!(decode(&enc, px.len()).expect("decode"), px);
        }
    }

    #[test]
    fn garbage_and_truncation_never_panic() {
        let px: Vec<u16> = (0..2000).map(|i| (i % 700) as u16 + 1).collect();
        let enc = encode(&px).expect("encode");
        let mut s = 7u64;
        for _ in 0..2000 {
            let mut b = enc.clone();
            let cut = (lcg(&mut s) as usize) % (b.len() + 1);
            b.truncate(cut);
            if !b.is_empty() {
                let i = (lcg(&mut s) as usize) % b.len();
                b[i] ^= 1 << (lcg(&mut s) % 8);
            }
            // 결과는 Ok(어떤 값) 또는 Err — 중요한 것은 범위 밖 접근·panic이 없다는 것(ASan 빌드는 C 쪽 시험에서 확인).
            let _ = decode(&b, px.len());
        }
        assert_eq!(decode(&[], 10), Err(RvlError::Truncated));
    }
}
