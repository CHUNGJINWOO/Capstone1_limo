// ROS 노드를 만들지 않고 Nav2의 지도 저장·로드 라이브러리를 직접 검증한다.
#include <cmath>
#include <filesystem>
#include <iostream>
#include <string>
#include <vector>
#include <nav2_map_server/map_io.hpp>

int main(int argc, char ** argv)
{
  if (argc != 2 || !std::filesystem::is_directory(argv[1]) ||
    !std::filesystem::is_empty(argv[1])) {
    std::cerr << "빈 결과 디렉터리가 필요합니다.\n";
    return 2;
  }
  nav_msgs::msg::OccupancyGrid 원본;
  원본.info.width = 3;
  원본.info.height = 2;
  원본.info.resolution = 0.05f;
  원본.info.origin.position.x = -1.25;
  원본.info.origin.position.y = 2.5;
  constexpr double yaw = 0.3;
  원본.info.origin.orientation.z = std::sin(yaw / 2.0);
  원본.info.origin.orientation.w = std::cos(yaw / 2.0);
  원본.data = {-1, 0, 100, 0, -1, 100};
  // 저장 임계값에 따른 unknown 변환을 같은 입력으로 비교한다.
  for (const auto & 시험 : std::vector<std::pair<std::string, double>>{{"free_0196", 0.196}, {"free_025", 0.25}}) {
    nav2_map_server::SaveParameters 저장;
    저장.map_file_name = std::string(argv[1]) + "/" + 시험.first;
    저장.image_format = "pgm";
    저장.free_thresh = 시험.second;
    저장.occupied_thresh = 0.65;
    저장.mode = nav2_map_server::MapMode::Trinary;
    if (!nav2_map_server::saveMapToFile(원본, 저장)) return 3;
    nav_msgs::msg::OccupancyGrid 재로드;
    if (nav2_map_server::loadMapFromYaml(저장.map_file_name + ".yaml", 재로드) != nav2_map_server::LOAD_MAP_SUCCESS) return 4;
    unsigned unknown = 0, free = 0, occupied = 0, other = 0;
    for (auto 셀 : 재로드.data) {
      if (셀 == -1) ++unknown;
      else if (셀 == 0) ++free;
      else if (셀 == 100) ++occupied;
      else ++other;
    }
    bool 메타일치 = 재로드.info.width == 원본.info.width && 재로드.info.height == 원본.info.height &&
      std::abs(재로드.info.resolution - 원본.info.resolution) < 1e-7 &&
      std::abs(재로드.info.origin.position.x - 원본.info.origin.position.x) < 1e-7 &&
      std::abs(재로드.info.origin.position.y - 원본.info.origin.position.y) < 1e-7 &&
      std::abs(재로드.info.origin.orientation.z - 원본.info.origin.orientation.z) < 1e-6 &&
      std::abs(재로드.info.origin.orientation.w - 원본.info.origin.orientation.w) < 1e-6;
    bool 셀동일 = 원본.data == 재로드.data;
    std::cout << 시험.first << " unknown=" << unknown << " free=" << free << " occupied=" << occupied
              << " other=" << other << " metadata=" << 메타일치 << " cells=" << 셀동일 << '\n';
    if (!메타일치 || (시험.second == 0.196 && !셀동일) ||
      (시험.second == 0.25 && !(unknown == 0 && free == 4 && occupied == 2))) return 5;
  }
  return 0;
}
