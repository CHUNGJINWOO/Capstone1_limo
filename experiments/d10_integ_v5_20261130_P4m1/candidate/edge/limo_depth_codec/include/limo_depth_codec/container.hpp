/**
 * @file container.hpp
 * @brief Depth 영상 무손실 압축 컨테이너 "LDC1"의 C++ 구현 (Python `scripts/depthcodec.py`와 같은 바이트 형식).
 *
 * ## 왜 C++로 다시 만들었나 (재작성 범위)
 * 압축 알고리즘(RVL)은 검증된 C 코드 `rvl.c`를 그대로 쓰고, 여기서는 **컨테이너(헤더·CRC·크기 검사)만** C++로 옮겼다.
 * ROS 2 노드(rclcpp)가 메시지 버퍼를 Python을 거치지 않고 한 번의 복사로 다루기 위함이다. Python 판은 지우지 않고
 * 교차 검증 기준(C++ 인코딩 → Python 디코딩, 반대 방향)으로 남겨 두었다(`scripts/interop_check.py`).
 *
 * ## 바이트 형식 (little endian, 헤더 40 byte)
 *   0  magic "LDC1" | 4 ver u8 | 5 codec u8 | 6 enc u8 | 7 flags u8 | 8 width u32 | 12 height u32 | 16 orig_step u32
 *   20 raw_len u32 | 24 payload_len u32 | 28 crc32(raw pixels) u32 | 32 reserved u32(0) | 36 crc32(header 0..35) u32
 * - 픽셀은 행 사이 padding 없이(step = width × bpp) little-endian으로 싣는다. 원래 step·endianness는 복원한다.
 * - codec 번호는 Python CODECS 목록 순서와 같다: raw 0, rvl 1, png1 2, png3 3, lz4 4, zstd1 5, zstd3 6, shuf_zstd1 7.
 *   이 C++ 판은 raw·rvl·zstd1·zstd3·shuf_zstd1만 지원하고 png/lz4는 `UNSUPPORTED_CODEC`으로 거부한다.
 * - encoding: 16UC1=1, mono16=2, 32FC1=3. 32FC1은 RVL 불가 → shuf_zstd1(바이트 평면 재배치 + zstd)로 NaN/Inf 비트까지 보존.
 *
 * ## 안전 (네트워크 입력은 신뢰하지 않는다)
 * 디코더는 모든 길이·크기를 헤더 CRC 확인 뒤 다시 상한과 대조하고, 출력 버퍼는 헤더가 말한 크기가 상한 이내일 때만
 * std::vector로 할당한다(raw new/delete 없음 → 예외가 나도 누수 없음, RAII). 실패는 예외(CodecError)로만 알리고
 * 부분 결과를 돌려주지 않는다. CRC32는 우연한 손상 검출용이며 위조 방지(인증)가 아니다.
 */
#pragma once

#include <cstddef>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <vector>

namespace limo_depth_codec
{

enum class Codec : uint8_t { RAW = 0, RVL = 1, PNG1 = 2, PNG3 = 3, LZ4 = 4, ZSTD1 = 5, ZSTD3 = 6, SHUF_ZSTD1 = 7 };

const char * codec_name(Codec c);
Codec codec_from_name(const std::string & name);  ///< "rvl" 등 → Codec, 모르면 CodecError

/// sensor_msgs/Image의 픽셀 관련 필드만 가진 값 타입(ROS와 분리해 단위 시험 가능하게).
struct DepthImage
{
  std::string encoding;     ///< "16UC1" | "mono16" | "32FC1"
  uint32_t width{0};
  uint32_t height{0};
  uint32_t step{0};         ///< 행 길이 [byte], width × bpp 이상(행 끝 padding 허용)
  uint8_t is_bigendian{0};
  std::vector<uint8_t> data;  ///< step × height byte
};

/// 상한. 기본값은 Astra 640×400보다 넉넉하되 손상된 헤더로 수 GB를 할당하지 않도록 고른 값.
struct Limits
{
  uint32_t max_width{4096};
  uint32_t max_height{4096};
  uint32_t max_step{1u << 20};
  std::size_t max_raw_bytes{32u << 20};  ///< 32 MiB
};

class CodecError : public std::runtime_error
{
public:
  using std::runtime_error::runtime_error;
};

/// 압축: DepthImage → LDC1 바이트열. 지원하지 않는 encoding/codec 조합이면 CodecError.
std::vector<uint8_t> encode(const DepthImage & img, Codec codec, const Limits & lim = Limits{});

/// 복원: LDC1 바이트열 → DepthImage. 손상·상한 초과·형식 오류는 CodecError(부분 결과 없음).
DepthImage decode(const uint8_t * blob, std::size_t len, const Limits & lim = Limits{});

/// 두 영상의 픽셀이 비트 단위로 같은지(행 padding은 비교하지 않음, NaN도 비트로 비교).
bool pixels_equal(const DepthImage & a, const DepthImage & b);

}  // namespace limo_depth_codec
