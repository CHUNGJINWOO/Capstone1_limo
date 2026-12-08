#include "clock_ingest/runtime_identity.hpp"

#include <array>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <elf.h>
#include <exception>
#include <link.h>
#include <memory>
#include <string_view>

namespace clock_ingest
{
namespace
{
struct ApprovedLibrary
{
  std::string_view name;
  std::string_view path;
  std::string_view version;
  std::string_view build_id;
};

// G-4 노트북의 승인 대상. 새 아키텍처나 업데이트는 별도 검증 후 표를 갱신한다.
// [R9x2 후보 2026-11-30] 승인 조합을 '묶음' 단위로 둔다. 한 묶음의 세 라이브러리가 **모두** 맞아야 통과한다(묶음 사이의 혼용은 거부).
//   묶음 0 = 배포판 그대로. 묶음 1 = rmw_fastrtps 6.2.11 + PR #697(권한 거부된 구독 생성 시 NULL 참조 수정)을 격리 빌드한 것.
//   묶음 1은 빌드 때 경로와 Build ID를 정의로 넘긴 경우에만 존재한다(소스에 작업 폴더 경로를 고정하지 않는다). Fast DDS는 두 묶음 모두 배포판이다.
//   검사는 끄지 않는다: 파일명·경로·메모리에 매핑된 Build ID가 표와 같아야 한다.
constexpr std::array<ApprovedLibrary, 3> approved_stock{{
  {"libfastrtps.so", "/opt/ros/humble/lib/libfastrtps.so.2.6.12", "2.6.12",
    "18245fae3e6f5b30e6fc1e33df0be541c3ad92c4"},
  {"librmw_fastrtps_cpp.so", "/opt/ros/humble/lib/librmw_fastrtps_cpp.so", "6.2.11",
    "5f81652e7de543c627225c5bc9b0cafa2e2a6e2f"},
  {"librmw_fastrtps_shared_cpp.so", "/opt/ros/humble/lib/librmw_fastrtps_shared_cpp.so", "6.2.11",
    "701900353810931f779b894c60a04344498f2f73"},
}};
#ifdef CLOCK_INGEST_ACL_RMW_PREFIX
constexpr std::array<ApprovedLibrary, 3> approved_acl{{
  {"libfastrtps.so", "/opt/ros/humble/lib/libfastrtps.so.2.6.12", "2.6.12",
    "18245fae3e6f5b30e6fc1e33df0be541c3ad92c4"},
  {"librmw_fastrtps_cpp.so", CLOCK_INGEST_ACL_RMW_PREFIX "/lib/librmw_fastrtps_cpp.so", "6.2.11+pr697",
    CLOCK_INGEST_ACL_RMW_CPP_BUILD_ID},
  {"librmw_fastrtps_shared_cpp.so", CLOCK_INGEST_ACL_RMW_PREFIX "/lib/librmw_fastrtps_shared_cpp.so", "6.2.11+pr697",
    CLOCK_INGEST_ACL_RMW_SHARED_BUILD_ID},
}};
#endif

bool matches_name(std::string_view path, std::string_view library)
{
  const auto name = path.substr(path.find_last_of('/') + 1);
  return name == library || (name.size() > library.size() && name[library.size()] == '.' &&
         name.substr(0, library.size()) == library);
}

bool mapped_note(const dl_phdr_info & object, const ElfW(Phdr) & note)
{
  // PT_NOTE는 PT_LOAD로 읽을 수 있는 범위에 전부 포함된 경우에만 해석한다.
  for (ElfW(Half) i = 0; i < object.dlpi_phnum; ++i) {
    const auto & load = object.dlpi_phdr[i];
    if (load.p_type != PT_LOAD || !(load.p_flags & PF_R) || note.p_vaddr < load.p_vaddr) {
      continue;
    }
    const auto delta = note.p_vaddr - load.p_vaddr;
    if (delta <= load.p_filesz && note.p_filesz <= load.p_filesz - delta &&
      delta <= load.p_memsz && note.p_filesz <= load.p_memsz - delta)
    {
      return true;
    }
  }
  return false;
}

std::string build_id(const dl_phdr_info & object)
{
  auto rounded = [](std::size_t n) {return (n + 3) & ~std::size_t{3};};
  std::string result;
  for (ElfW(Half) i = 0; i < object.dlpi_phnum; ++i) {
    const auto & ph = object.dlpi_phdr[i];
    if (ph.p_type != PT_NOTE || !mapped_note(object, ph)) {
      continue;
    }
    const auto * next = reinterpret_cast<const unsigned char *>(object.dlpi_addr + ph.p_vaddr);
    std::size_t left = ph.p_filesz;
    while (left >= sizeof(ElfW(Nhdr))) {
      ElfW(Nhdr) header{};
      std::memcpy(&header, next, sizeof(header));
      next += sizeof(header);
      left -= sizeof(header);
      if (header.n_namesz > left || rounded(header.n_namesz) > left ||
        header.n_descsz > left - rounded(header.n_namesz) ||
        rounded(header.n_descsz) > left - rounded(header.n_namesz))
      {
        return {};
      }
      const auto name_bytes = rounded(header.n_namesz);
      if (header.n_type == NT_GNU_BUILD_ID && header.n_namesz == 4 &&
        std::memcmp(next, "GNU", 4) == 0)
      {
        if (!result.empty() || header.n_descsz == 0 || header.n_descsz > 64) {
          return {};
        }
        constexpr char digits[] = "0123456789abcdef";
        for (std::size_t k = 0; k < header.n_descsz; ++k) {
          const auto byte = next[name_bytes + k];
          result += digits[byte >> 4];
          result += digits[byte & 15];
        }
      }
      const auto size = name_bytes + rounded(header.n_descsz);
      next += size;
      left -= size;
    }
  }
  return result;
}

struct Scan
{
  std::vector<LoadedLibrary> libraries;
  std::exception_ptr error;
};

int collect(dl_phdr_info * object, std::size_t, void * context)
{
  auto & scan = *static_cast<Scan *>(context);
  try {
    const std::string path = object->dlpi_name ? object->dlpi_name : "";
    // 이름 목록은 모든 묶음에서 같다(배포판 표의 이름으로 훑는다).
    for (const auto & item : approved_stock) {
      if (matches_name(path, item.name)) {
        const std::unique_ptr<char, decltype(&std::free)> resolved(realpath(path.c_str(), nullptr),
          &std::free);
        scan.libraries.push_back({path, resolved ? resolved.get() : "", build_id(*object)});
        break;
      }
    }
  } catch (...) {
    scan.error = std::current_exception();
    return 1;
  }
  return 0;
}
}  // namespace

std::vector<LoadedLibrary> loaded_clock_libraries()
{
  Scan scan;
  dl_iterate_phdr(collect, &scan);
  if (scan.error) {
    std::rethrow_exception(scan.error);
  }
  return scan.libraries;
}

namespace
{
std::string set_problem(const std::array<ApprovedLibrary, 3> & approved, const std::vector<LoadedLibrary> & loaded)
{
  for (const auto & item : approved) {
    const LoadedLibrary * found = nullptr;
    const auto label = std::string(item.name) + "@" + std::string(item.version);
    for (const auto & lib : loaded) {
      if (matches_name(lib.loader_path, item.name)) {
        if (found) {
          return "DUPLICATE:" + label;
        }
        found = &lib;
      }
    }
    if (!found) {
      return "MISSING:" + label;
    }
    if (found->canonical_path != item.path) {
      return "PATH:" + label;
    }
    // 파일이 교체되어도 메모리에 매핑된 PT_NOTE의 ID를 비교한다. 파일명·헤더만 같아도 통과하지 않는다.
    if (found->build_id != item.build_id) {
      return "BUILD_ID:" + label;
    }
  }
  return {};
}
}  // namespace

std::string runtime_identity_problem(const char * rmw, const std::vector<LoadedLibrary> & loaded)
{
  if (!rmw || std::strcmp(rmw, "rmw_fastrtps_cpp") != 0) {
    return "RMW_IDENTIFIER";
  }
  const auto stock = set_problem(approved_stock, loaded);
#ifdef CLOCK_INGEST_ACL_RMW_PREFIX
  if (!stock.empty() && set_problem(approved_acl, loaded).empty()) {
    return {};
  }
#endif
  return stock;   // 어느 묶음도 맞지 않으면 배포판 묶음 기준의 사유를 보고한다
}

std::string approved_set_name(const std::vector<LoadedLibrary> & loaded)
{
  if (set_problem(approved_stock, loaded).empty()) {
    return "stock";
  }
#ifdef CLOCK_INGEST_ACL_RMW_PREFIX
  if (set_problem(approved_acl, loaded).empty()) {
    return "acl-pr697";
  }
#endif
  return "none";
}
}  // namespace clock_ingest
