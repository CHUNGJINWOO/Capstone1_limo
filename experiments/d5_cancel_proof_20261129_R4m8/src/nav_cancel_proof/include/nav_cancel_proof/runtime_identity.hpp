// 출처: d5_integ_v2_20261129_M6c4/clock_ingest(4C 수신부)의 같은 파일. 이름만 바꿨다. 승인 대상 표를 바꾸면 양쪽을 함께 검토한다.
#ifndef NAV_CANCEL_PROOF__RUNTIME_IDENTITY_HPP_
#define NAV_CANCEL_PROOF__RUNTIME_IDENTITY_HPP_

#include <string>
#include <vector>

namespace nav_proof
{
struct LoadedLibrary
{
  std::string loader_path;
  std::string canonical_path;
  std::string build_id;
};

// dl_iterate_phdr는 이 프로세스가 매핑한 ELF를 본다. 설치 메타데이터는 이 검사의 입력이 아니다.
std::vector<LoadedLibrary> loaded_libraries();
std::string runtime_identity_problem(const char * rmw, const std::vector<LoadedLibrary> & loaded);
}  // namespace nav_proof

#endif  // NAV_CANCEL_PROOF__RUNTIME_IDENTITY_HPP_
