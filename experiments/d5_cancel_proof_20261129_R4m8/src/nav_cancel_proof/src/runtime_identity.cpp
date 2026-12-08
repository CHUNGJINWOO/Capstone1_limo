// 출처: d5_integ_v2_20261129_M6c4/clock_ingest(4C 수신부)의 같은 파일. 이름만 바꿨다. 승인 대상 표를 바꾸면 양쪽을 함께 검토한다.
#include "nav_cancel_proof/runtime_identity.hpp"

#include <array>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <elf.h>
#include <exception>
#include <link.h>
#include <memory>
#include <string_view>

namespace nav_proof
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
constexpr std::array<ApprovedLibrary, 3> approved{{
  {"libfastrtps.so", "/opt/ros/humble/lib/libfastrtps.so.2.6.12", "2.6.12",
    "18245fae3e6f5b30e6fc1e33df0be541c3ad92c4"},
  {"librmw_fastrtps_cpp.so", "/opt/ros/humble/lib/librmw_fastrtps_cpp.so", "6.2.11",
    "5f81652e7de543c627225c5bc9b0cafa2e2a6e2f"},
  {"librmw_fastrtps_shared_cpp.so", "/opt/ros/humble/lib/librmw_fastrtps_shared_cpp.so", "6.2.11",
    "701900353810931f779b894c60a04344498f2f73"},
}};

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
    for (const auto & item : approved) {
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

std::vector<LoadedLibrary> loaded_libraries()
{
  Scan scan;
  dl_iterate_phdr(collect, &scan);
  if (scan.error) {
    std::rethrow_exception(scan.error);
  }
  return scan.libraries;
}

std::string runtime_identity_problem(const char * rmw, const std::vector<LoadedLibrary> & loaded)
{
  if (!rmw || std::strcmp(rmw, "rmw_fastrtps_cpp") != 0) {
    return "RMW_IDENTIFIER";
  }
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
}  // namespace nav_proof
