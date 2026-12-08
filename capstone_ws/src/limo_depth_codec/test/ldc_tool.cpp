// 교차 검증용 CLI: Python depthcodec.py와 같은 LDC1 형식인지 파일로 주고받아 확인한다(scripts/interop_check.py가 호출).
//   ldc_tool encode <encoding> <width> <height> <step> <is_bigendian> <codec> <in.raw> <out.ldc>
//   ldc_tool decode <in.ldc> <out.raw>          (out.raw = step*height 바이트, 표준출력에 "encoding w h step big")
#include <cstdio>
#include <fstream>
#include <iostream>
#include <iterator>
#include <string>
#include <vector>

#include "limo_depth_codec/container.hpp"

using namespace limo_depth_codec;  // NOLINT

static std::vector<uint8_t> read_all(const std::string & p)
{
  std::ifstream f(p, std::ios::binary);
  return std::vector<uint8_t>(std::istreambuf_iterator<char>(f), {});
}

static void write_all(const std::string & p, const std::vector<uint8_t> & d)
{
  std::ofstream f(p, std::ios::binary);
  f.write(reinterpret_cast<const char *>(d.data()), static_cast<std::streamsize>(d.size()));
}

int main(int argc, char ** argv)
{
  try {
    const std::string cmd = argc > 1 ? argv[1] : "";
    if (cmd == "encode" && argc == 10) {
      DepthImage d{argv[2], static_cast<uint32_t>(std::stoul(argv[3])), static_cast<uint32_t>(std::stoul(argv[4])),
        static_cast<uint32_t>(std::stoul(argv[5])), static_cast<uint8_t>(std::stoul(argv[6])), read_all(argv[8])};
      write_all(argv[9], encode(d, codec_from_name(argv[7])));
      return 0;
    }
    if (cmd == "decode" && argc == 4) {
      auto b = read_all(argv[2]);
      auto d = decode(b.data(), b.size());
      write_all(argv[3], d.data);
      std::cout << d.encoding << " " << d.width << " " << d.height << " " << d.step << " " << int(d.is_bigendian) << "\n";
      return 0;
    }
    std::cerr << "usage: see source header\n";
    return 2;
  } catch (const std::exception & e) {
    std::cerr << "ERROR " << e.what() << "\n";
    return 1;
  }
}
