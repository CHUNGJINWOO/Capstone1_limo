/**
 * @file container.cpp
 * @brief LDC1 컨테이너 구현. 형식·안전 설명은 container.hpp 참조.
 *
 * 메모리 흐름(복사 횟수): 입력 Image.data → (padding 제거·endian 정렬) packed 버퍼 1회 → 코덱 출력 버퍼 → 헤더와 합친 결과 1회.
 * 640×400×2 byte(≈0.5 MB) 기준 복사 2~3회. 더 줄이려면 rvl_encode가 step을 직접 다루게 해야 하는데, 검증된 rvl.c를 바꾸지 않기
 * 위해 지금은 복사를 택했다(성능 측정 후 필요하면 개선).
 */
#include "limo_depth_codec/container.hpp"

#include <zlib.h>
#include <zstd.h>

#include <cstring>

extern "C" {
// rvl.c (검증된 C 구현, 변경 없음)의 함수 선언
std::size_t rvl_max_compressed_size(std::size_t num_pixels);
long rvl_encode(const uint16_t * in, std::size_t num_pixels, uint8_t * out, std::size_t out_cap);
int rvl_decode(const uint8_t * in, std::size_t in_len, uint16_t * out, std::size_t num_pixels);
}

namespace limo_depth_codec
{
namespace
{
constexpr std::size_t HDR = 40;
constexpr uint8_t VERSION = 1;
constexpr uint8_t FLAG_BIGENDIAN = 0x1;

struct EncInfo
{
  uint8_t id;
  uint32_t bpp;
};

EncInfo enc_info(const std::string & e)
{
  if (e == "16UC1") {return {1, 2};}
  if (e == "mono16") {return {2, 2};}
  if (e == "32FC1") {return {3, 4};}
  throw CodecError("unsupported encoding " + e);
}

const char * enc_name(uint8_t id)
{
  switch (id) {
    case 1: return "16UC1";
    case 2: return "mono16";
    case 3: return "32FC1";
  }
  throw CodecError("unknown encoding id");
}

void put32(uint8_t * p, uint32_t v)
{
  p[0] = static_cast<uint8_t>(v); p[1] = static_cast<uint8_t>(v >> 8);
  p[2] = static_cast<uint8_t>(v >> 16); p[3] = static_cast<uint8_t>(v >> 24);
}

uint32_t get32(const uint8_t * p)
{
  return static_cast<uint32_t>(p[0]) | (static_cast<uint32_t>(p[1]) << 8) |
         (static_cast<uint32_t>(p[2]) << 16) | (static_cast<uint32_t>(p[3]) << 24);
}

uint32_t crc32_of(const uint8_t * p, std::size_t n)
{
  // zlib crc32: Python zlib.crc32와 같은 다항식·초기값 → 두 구현이 같은 값을 낸다(교차 검증으로 확인).
  return static_cast<uint32_t>(::crc32(0L, p, static_cast<uInt>(n)));
}

void check_geometry(uint32_t w, uint32_t h, uint32_t step, uint32_t bpp, const Limits & lim)
{
  if (w == 0 || h == 0 || w > lim.max_width || h > lim.max_height) {throw CodecError("width/height out of range");}
  if (step < w * bpp || step > lim.max_step) {throw CodecError("step out of range");}
  if (static_cast<std::size_t>(w) * h * bpp > lim.max_raw_bytes) {throw CodecError("image exceeds max_raw_bytes");}
}

/// 원본 Image.data에서 행 padding을 빼고 little-endian으로 정렬한 "packed" 픽셀 바이트를 만든다.
std::vector<uint8_t> pack(const DepthImage & img, uint32_t bpp)
{
  const std::size_t row = static_cast<std::size_t>(img.width) * bpp;
  if (img.data.size() < static_cast<std::size_t>(img.step) * img.height) {throw CodecError("data shorter than step*height");}
  std::vector<uint8_t> out(row * img.height);
  for (uint32_t y = 0; y < img.height; ++y) {
    const uint8_t * src = img.data.data() + static_cast<std::size_t>(y) * img.step;
    uint8_t * dst = out.data() + y * row;
    if (!img.is_bigendian) {
      std::memcpy(dst, src, row);
    } else {
      for (std::size_t i = 0; i < row; i += bpp) {  // 픽셀 단위 바이트 순서 뒤집기
        for (uint32_t b = 0; b < bpp; ++b) {dst[i + b] = src[i + bpp - 1 - b];}
      }
    }
  }
  return out;
}

/// byte-plane shuffle: 픽셀의 k번째 바이트들을 모은다. float의 지수부·가수부 상위 바이트가 모여 zstd가 더 잘 압축한다.
std::vector<uint8_t> shuffle(const std::vector<uint8_t> & in, uint32_t bpp)
{
  const std::size_t n = in.size() / bpp;
  std::vector<uint8_t> out(in.size());
  for (std::size_t i = 0; i < n; ++i) {
    for (uint32_t b = 0; b < bpp; ++b) {out[b * n + i] = in[i * bpp + b];}
  }
  return out;
}

std::vector<uint8_t> unshuffle(const std::vector<uint8_t> & in, uint32_t bpp)
{
  const std::size_t n = in.size() / bpp;
  std::vector<uint8_t> out(in.size());
  for (std::size_t i = 0; i < n; ++i) {
    for (uint32_t b = 0; b < bpp; ++b) {out[i * bpp + b] = in[b * n + i];}
  }
  return out;
}

std::vector<uint8_t> zstd_compress(const std::vector<uint8_t> & raw, int level)
{
  std::vector<uint8_t> out(ZSTD_compressBound(raw.size()));
  const std::size_t k = ZSTD_compress(out.data(), out.size(), raw.data(), raw.size(), level);
  if (ZSTD_isError(k)) {throw CodecError("zstd compress error");}
  out.resize(k);
  return out;
}

std::vector<uint8_t> zstd_decompress(const uint8_t * p, std::size_t n, std::size_t raw_len)
{
  // 출력 크기를 헤더의 raw_len으로 고정 → 압축 폭탄(작은 입력이 거대하게 풀리는 것)을 막는다.
  std::vector<uint8_t> out(raw_len);
  const std::size_t k = ZSTD_decompress(out.data(), out.size(), p, n);
  if (ZSTD_isError(k) || k != raw_len) {throw CodecError("zstd decompress error/size mismatch");}
  return out;
}
}  // namespace

const char * codec_name(Codec c)
{
  switch (c) {
    case Codec::RAW: return "raw";
    case Codec::RVL: return "rvl";
    case Codec::PNG1: return "png1";
    case Codec::PNG3: return "png3";
    case Codec::LZ4: return "lz4";
    case Codec::ZSTD1: return "zstd1";
    case Codec::ZSTD3: return "zstd3";
    case Codec::SHUF_ZSTD1: return "shuf_zstd1";
  }
  return "?";
}

Codec codec_from_name(const std::string & n)
{
  for (uint8_t i = 0; i <= 7; ++i) {
    if (n == codec_name(static_cast<Codec>(i))) {return static_cast<Codec>(i);}
  }
  throw CodecError("unknown codec " + n);
}

std::vector<uint8_t> encode(const DepthImage & img, Codec codec, const Limits & lim)
{
  const EncInfo ei = enc_info(img.encoding);
  check_geometry(img.width, img.height, img.step, ei.bpp, lim);
  const std::vector<uint8_t> raw = pack(img, ei.bpp);
  std::vector<uint8_t> payload;
  switch (codec) {
    case Codec::RAW:
      payload = raw;
      break;
    case Codec::RVL: {
        if (ei.bpp != 2) {throw CodecError("rvl supports 16-bit depth only");}
        const std::size_t n = raw.size() / 2;
        std::vector<uint16_t> px(n);
        std::memcpy(px.data(), raw.data(), raw.size());  // 정렬된 uint16 버퍼(host little-endian 가정, x86/ARM64 모두 LE)
        payload.resize(rvl_max_compressed_size(n));
        const long k = rvl_encode(px.data(), n, payload.data(), payload.size());
        if (k < 0) {throw CodecError("rvl buffer overflow");}
        payload.resize(static_cast<std::size_t>(k));
        break;
      }
    case Codec::ZSTD1: payload = zstd_compress(raw, 1); break;
    case Codec::ZSTD3: payload = zstd_compress(raw, 3); break;
    case Codec::SHUF_ZSTD1: payload = zstd_compress(shuffle(raw, ei.bpp), 1); break;
    default: throw CodecError(std::string("UNSUPPORTED_CODEC ") + codec_name(codec));
  }
  std::vector<uint8_t> out(HDR + payload.size());
  uint8_t * h = out.data();
  std::memcpy(h, "LDC1", 4);
  h[4] = VERSION; h[5] = static_cast<uint8_t>(codec); h[6] = ei.id; h[7] = img.is_bigendian ? FLAG_BIGENDIAN : 0;
  put32(h + 8, img.width); put32(h + 12, img.height); put32(h + 16, img.step);
  put32(h + 20, static_cast<uint32_t>(raw.size())); put32(h + 24, static_cast<uint32_t>(payload.size()));
  put32(h + 28, crc32_of(raw.data(), raw.size())); put32(h + 32, 0);
  put32(h + 36, crc32_of(h, 36));
  std::memcpy(out.data() + HDR, payload.data(), payload.size());
  return out;
}

DepthImage decode(const uint8_t * blob, std::size_t len, const Limits & lim)
{
  if (blob == nullptr || len < HDR) {throw CodecError("truncated header");}
  if (std::memcmp(blob, "LDC1", 4) != 0 || blob[4] != VERSION) {throw CodecError("bad magic/version");}
  if (crc32_of(blob, 36) != get32(blob + 36) || get32(blob + 32) != 0) {throw CodecError("header integrity check failed");}
  if (blob[7] & ~FLAG_BIGENDIAN) {throw CodecError("unknown flags");}
  if (blob[5] > 7) {throw CodecError("unknown codec id");}
  const Codec codec = static_cast<Codec>(blob[5]);
  const std::string encoding = enc_name(blob[6]);
  const uint32_t bpp = enc_info(encoding).bpp;
  const uint32_t w = get32(blob + 8), h = get32(blob + 12), step = get32(blob + 16);
  const uint32_t raw_len = get32(blob + 20), plen = get32(blob + 24), crc = get32(blob + 28);
  check_geometry(w, h, step, bpp, lim);
  if (static_cast<std::size_t>(raw_len) != static_cast<std::size_t>(w) * h * bpp) {throw CodecError("raw_len inconsistent");}
  if (static_cast<std::size_t>(plen) != len - HDR) {throw CodecError("payload length mismatch");}
  const uint8_t * pl = blob + HDR;
  std::vector<uint8_t> raw;
  switch (codec) {
    case Codec::RAW:
      raw.assign(pl, pl + plen);
      break;
    case Codec::RVL: {
        if (bpp != 2) {throw CodecError("rvl with non-16-bit encoding");}
        std::vector<uint16_t> px(raw_len / 2);
        const int rc = rvl_decode(pl, plen, px.data(), px.size());
        if (rc != 0) {throw CodecError("rvl decode error " + std::to_string(rc));}
        raw.resize(raw_len);
        std::memcpy(raw.data(), px.data(), raw_len);
        break;
      }
    case Codec::ZSTD1:
    case Codec::ZSTD3:
      raw = zstd_decompress(pl, plen, raw_len);
      break;
    case Codec::SHUF_ZSTD1:
      raw = unshuffle(zstd_decompress(pl, plen, raw_len), bpp);
      break;
    default:
      throw CodecError(std::string("UNSUPPORTED_CODEC ") + codec_name(codec));
  }
  if (raw.size() != raw_len || crc32_of(raw.data(), raw.size()) != crc) {throw CodecError("integrity check failed (crc32)");}
  DepthImage out;
  out.encoding = encoding; out.width = w; out.height = h; out.step = step;
  out.is_bigendian = (blob[7] & FLAG_BIGENDIAN) ? 1 : 0;
  out.data.assign(static_cast<std::size_t>(step) * h, 0);  // padding은 0으로 복원(영상 내용이 아님)
  const std::size_t row = static_cast<std::size_t>(w) * bpp;
  for (uint32_t y = 0; y < h; ++y) {
    const uint8_t * src = raw.data() + y * row;
    uint8_t * dst = out.data.data() + static_cast<std::size_t>(y) * step;
    if (!out.is_bigendian) {
      std::memcpy(dst, src, row);
    } else {
      for (std::size_t i = 0; i < row; i += bpp) {
        for (uint32_t b = 0; b < bpp; ++b) {dst[i + b] = src[i + bpp - 1 - b];}
      }
    }
  }
  return out;
}

bool pixels_equal(const DepthImage & a, const DepthImage & b)
{
  if (a.encoding != b.encoding || a.width != b.width || a.height != b.height || a.step != b.step ||
    a.is_bigendian != b.is_bigendian)
  {
    return false;
  }
  const uint32_t bpp = enc_info(a.encoding).bpp;
  const std::size_t row = static_cast<std::size_t>(a.width) * bpp;
  for (uint32_t y = 0; y < a.height; ++y) {
    if (std::memcmp(a.data.data() + static_cast<std::size_t>(y) * a.step, b.data.data() + static_cast<std::size_t>(y) * b.step, row) != 0) {
      return false;
    }
  }
  return true;
}

}  // namespace limo_depth_codec
