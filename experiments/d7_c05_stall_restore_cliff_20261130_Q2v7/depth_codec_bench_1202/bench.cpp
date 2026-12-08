// [Claude-05 12-02] 현장 depth_codec의 압축 코드(container.cpp·rvl.c, 수정 없음)를 그대로 연결해 프레임당 CPU 시간을 잰다(단일 스레드).
// 입력: 프레임 파일(uint32 width,height,step + step*height byte, 16UC1). 시간은 CLOCK_THREAD_CPUTIME_ID. 반복 5회의 중앙값.
// 노트북 수치이며 LIMO(Jetson Nano) 수치로 환산하지 않는다. ROS 직렬화·복사·DDS 비용은 포함하지 않는다.
#include <zlib.h>
#include <zstd.h>
#include <algorithm>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <vector>
#include <ctime>
#include "limo_depth_codec/container.hpp"
using namespace limo_depth_codec;
static double now_ms() { timespec t; clock_gettime(CLOCK_THREAD_CPUTIME_ID, &t); return t.tv_sec * 1e3 + t.tv_nsec * 1e-6; }
static double med(std::vector<double> v) { std::sort(v.begin(), v.end()); return v[v.size() / 2]; }
static double pct(std::vector<double> v, double p) { std::sort(v.begin(), v.end()); return v[std::min(v.size() - 1, size_t(p * v.size()))]; }
int main(int argc, char ** argv) {
  std::vector<DepthImage> frames;
  for (int i = 1; i < argc; ++i) {
    std::ifstream f(argv[i], std::ios::binary); uint32_t h[3];
    if (!f.read(reinterpret_cast<char *>(h), 12)) { std::fprintf(stderr, "bad %s\n", argv[i]); return 2; }
    DepthImage im; im.encoding = "16UC1"; im.width = h[0]; im.height = h[1]; im.step = h[2]; im.data.resize(size_t(h[2]) * h[1]);
    if (!f.read(reinterpret_cast<char *>(im.data.data()), im.data.size())) return 2;
    frames.push_back(std::move(im));
  }
  const double raw = double(frames[0].width) * frames[0].height * 2;
  std::printf("frames %zu %ux%u raw %.0f bytes | zstd %s zlib %s\n", frames.size(), frames[0].width, frames[0].height, raw, ZSTD_versionString(), zlibVersion());
  { // 참고: 컨테이너가 모든 codec에서 하는 원본 CRC32
    std::vector<double> t; volatile unsigned long sink = 0;
    for (auto & im : frames) { double a = now_ms(); for (int r = 0; r < 5; ++r) sink += crc32(0L, im.data.data(), im.data.size()); t.push_back((now_ms() - a) / 5); }
    std::printf("crc32(raw) median %.3f ms\n", med(t));
  }
  for (const char * name : {"raw", "rvl", "zstd1", "zstd3", "shuf_zstd1"}) {
    Codec c = codec_from_name(name); std::vector<double> enc, dec, size; bool exact = true;
    for (auto & im : frames) {
      std::vector<double> e, d; std::vector<uint8_t> blob;
      for (int r = 0; r < 5; ++r) { double a = now_ms(); blob = encode(im, c); e.push_back(now_ms() - a); }
      for (int r = 0; r < 5; ++r) { double a = now_ms(); DepthImage out = decode(blob.data(), blob.size()); d.push_back(now_ms() - a); if (r == 0) exact = exact && pixels_equal(im, out); }
      enc.push_back(med(e)); dec.push_back(med(d)); size.push_back(double(blob.size()));
    }
    std::printf("%-10s encode ms p50 %.2f p90 %.2f max %.2f | decode p50 %.2f | bytes p50 %.0f p90 %.0f ratio %.2f | encode CPU at 29 Hz %.1f %% of one core | bit-exact %s\n",
      name, med(enc), pct(enc, 0.9), pct(enc, 1.0), med(dec), med(size), pct(size, 0.9), raw / med(size), med(enc) * 29 / 10, exact ? "yes" : "NO");
  }
}
