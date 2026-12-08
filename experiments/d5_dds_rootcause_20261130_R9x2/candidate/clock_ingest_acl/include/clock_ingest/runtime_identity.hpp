#ifndef CLOCK_INGEST__RUNTIME_IDENTITY_HPP_
#define CLOCK_INGEST__RUNTIME_IDENTITY_HPP_

#include <string>
#include <vector>

namespace clock_ingest
{
struct LoadedLibrary
{
  std::string loader_path;
  std::string canonical_path;
  std::string build_id;
};

// dl_iterate_phdr는 이 프로세스가 매핑한 ELF를 본다. 설치 메타데이터는 이 검사의 입력이 아니다.
std::vector<LoadedLibrary> loaded_clock_libraries();
std::string runtime_identity_problem(const char * rmw, const std::vector<LoadedLibrary> & loaded);
// 통과한 승인 묶음의 이름("stock" | "acl-pr697" | "none"). 로그에 어떤 조합으로 도는지 남기기 위함.
std::string approved_set_name(const std::vector<LoadedLibrary> & loaded);
}  // namespace clock_ingest

#endif  // CLOCK_INGEST__RUNTIME_IDENTITY_HPP_
