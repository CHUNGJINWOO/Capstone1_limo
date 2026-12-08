// LDC1 C++ 컨테이너 단위 시험: 비트 정확 왕복, step·padding·endianness, NaN/Inf 비트, 손상 입력 퍼징, 크기 상한.
#include <gtest/gtest.h>

#include <cmath>
#include <cstring>
#include <limits>
#include <random>

#include "limo_depth_codec/container.hpp"

using namespace limo_depth_codec;  // NOLINT

namespace
{
// 합성 Depth: 평면 + 잡음 + 무효(0) 덩어리. 실제 Astra 데이터가 아니다(압축률 수치는 참고용이 아님).
DepthImage synth16(uint32_t w, uint32_t h, uint32_t pad = 0, bool big = false, uint32_t seed = 1)
{
  std::mt19937 rng(seed);
  std::normal_distribution<double> noise(0, 3);
  DepthImage d{"16UC1", w, h, w * 2 + pad, static_cast<uint8_t>(big), {}};
  d.data.assign(static_cast<std::size_t>(d.step) * h, 0xAB);  // padding에 쓰레기 값 → 비교에서 무시돼야 함
  for (uint32_t y = 0; y < h; ++y) {
    for (uint32_t x = 0; x < w; ++x) {
      double z = 800 + 3 * y + 0.5 * x + noise(rng);
      uint16_t v = ((x / 37 + y / 23) % 7 == 0) ? 0 : static_cast<uint16_t>(z);
      uint8_t * p = d.data.data() + static_cast<std::size_t>(y) * d.step + x * 2;
      if (big) {p[0] = static_cast<uint8_t>(v >> 8); p[1] = static_cast<uint8_t>(v);} else {std::memcpy(p, &v, 2);}
    }
  }
  return d;
}

DepthImage synth32f(uint32_t w, uint32_t h, uint32_t pad = 0)
{
  DepthImage d{"32FC1", w, h, w * 4 + pad, 0, {}};
  d.data.assign(static_cast<std::size_t>(d.step) * h, 0x5A);
  const float specials[] = {std::numeric_limits<float>::quiet_NaN(), std::numeric_limits<float>::infinity(),
    -std::numeric_limits<float>::infinity(), 0.0f, -0.0f};
  for (uint32_t y = 0; y < h; ++y) {
    for (uint32_t x = 0; x < w; ++x) {
      float v = (x % 11 == 0) ? specials[(x + y) % 5] : 0.5f + 0.001f * static_cast<float>(x + y);
      std::memcpy(d.data.data() + static_cast<std::size_t>(y) * d.step + x * 4, &v, 4);
    }
  }
  uint32_t payload_nan = 0x7FC12345;  // NaN payload 비트도 보존돼야 한다
  std::memcpy(d.data.data(), &payload_nan, 4);
  return d;
}
}  // namespace

TEST(Ldc, RoundTrip16AllCodecs)
{
  for (bool big : {false, true}) {
    for (uint32_t pad : {0u, 6u}) {
      auto img = synth16(101, 37, pad, big);
      for (Codec c : {Codec::RAW, Codec::RVL, Codec::ZSTD1, Codec::ZSTD3, Codec::SHUF_ZSTD1}) {
        auto blob = encode(img, c);
        auto out = decode(blob.data(), blob.size());
        EXPECT_TRUE(pixels_equal(img, out)) << codec_name(c) << " big=" << big << " pad=" << pad;
        EXPECT_EQ(out.step, img.step);
        EXPECT_EQ(out.is_bigendian, img.is_bigendian);
      }
    }
  }
}

TEST(Ldc, Float32NaNInfBitsPreserved)
{
  auto img = synth32f(64, 20, 8);
  EXPECT_THROW(encode(img, Codec::RVL), CodecError);
  for (Codec c : {Codec::RAW, Codec::ZSTD1, Codec::SHUF_ZSTD1}) {
    auto blob = encode(img, c);
    EXPECT_TRUE(pixels_equal(img, decode(blob.data(), blob.size()))) << codec_name(c);
  }
}

TEST(Ldc, EdgeImages)
{
  DepthImage z{"16UC1", 5, 4, 10, 0, std::vector<uint8_t>(40, 0)};            // 전부 무효(0)
  DepthImage m{"mono16", 3, 3, 6, 0, std::vector<uint8_t>(18, 0xFF)};         // 최대값
  for (auto * img : {&z, &m}) {
    auto blob = encode(*img, Codec::RVL);
    EXPECT_TRUE(pixels_equal(*img, decode(blob.data(), blob.size())));
  }
}

TEST(Ldc, CorruptionNeverYieldsWrongPixels)
{
  auto img = synth16(64, 40);
  std::mt19937 rng(7);
  for (Codec c : {Codec::RAW, Codec::RVL, Codec::ZSTD1, Codec::SHUF_ZSTD1}) {
    const auto good = encode(img, c);
    int rejected = 0;
    for (int i = 0; i < 400; ++i) {
      auto b = good;
      switch (rng() % 3) {
        case 0: b[rng() % b.size()] ^= static_cast<uint8_t>(1u << (rng() % 8)); break;
        case 1: b.resize(rng() % b.size()); break;
        default: b[rng() % 40] ^= 0xFF; break;
      }
      try {
        auto out = decode(b.data(), b.size());
        EXPECT_TRUE(pixels_equal(img, out)) << "decoded a corrupted blob into different pixels";
      } catch (const CodecError &) {
        ++rejected;
      }
    }
    EXPECT_GT(rejected, 300) << codec_name(c);
  }
}

TEST(Ldc, LimitsEnforced)
{
  auto img = synth16(64, 40);
  Limits small;
  small.max_width = 32;
  EXPECT_THROW(encode(img, Codec::RVL, small), CodecError);
  auto blob = encode(img, Codec::RVL);
  EXPECT_THROW(decode(blob.data(), blob.size(), small), CodecError);  // 수신 측 상한이 더 작으면 거부
  Limits bytes;
  bytes.max_raw_bytes = 1000;
  EXPECT_THROW(decode(blob.data(), blob.size(), bytes), CodecError);
  EXPECT_THROW(decode(nullptr, 0), CodecError);
  DepthImage bad{"16UC1", 10, 10, 10, 0, std::vector<uint8_t>(100, 0)};  // step < width*2
  EXPECT_THROW(encode(bad, Codec::RAW), CodecError);
  DepthImage shortd{"16UC1", 10, 10, 20, 0, std::vector<uint8_t>(50, 0)};  // data 부족
  EXPECT_THROW(encode(shortd, Codec::RAW), CodecError);
  DepthImage rgb{"rgb8", 4, 4, 12, 0, std::vector<uint8_t>(48, 0)};
  EXPECT_THROW(encode(rgb, Codec::RAW), CodecError);
}

TEST(Ldc, UnsupportedCodecsRejected)
{
  auto img = synth16(8, 8);
  EXPECT_THROW(encode(img, Codec::PNG1), CodecError);
  EXPECT_THROW(encode(img, Codec::LZ4), CodecError);
  EXPECT_THROW(codec_from_name("jpeg"), CodecError);
  EXPECT_EQ(codec_from_name("shuf_zstd1"), Codec::SHUF_ZSTD1);
}
