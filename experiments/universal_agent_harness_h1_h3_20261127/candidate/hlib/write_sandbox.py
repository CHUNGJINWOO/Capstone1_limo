"""Linux Landlock으로 테스트 프로세스와 자식의 파일 쓰기 영역을 한정한다."""
import ctypes
import os
import platform


class Ruleset(ctypes.Structure):
    _fields_ = [("handled_access_fs", ctypes.c_uint64)]


class PathRule(ctypes.Structure):
    _pack_ = 1
    _fields_ = [("allowed_access", ctypes.c_uint64), ("parent_fd", ctypes.c_int32)]


def restrict(paths):
    # Linux x86-64/aarch64 ABI 3 이상은 truncate도 통제한다. 실패 시 명령을 실행하지 않는다.
    if platform.system() != "Linux" or platform.machine() not in {"x86_64", "aarch64"}:
        raise OSError("지원하는 Linux 아키텍처가 아닙니다")
    libc = ctypes.CDLL(None, use_errno=True)
    libc.syscall.restype = ctypes.c_long

    def checked(result):
        if result < 0:
            code = ctypes.get_errno()
            raise OSError(code, os.strerror(code))
        return result

    if checked(libc.syscall(444, 0, 0, 1)) < 3:
        raise OSError("Landlock ABI 3 이상이 필요합니다")
    # write/remove/create/refer/truncate만 통제한다. 기존 읽기 권한과 네트워크는 상위 격리가 담당한다.
    rights = sum(1 << bit for bit in (1, *range(4, 15)))
    attr = Ruleset(rights)
    fd = checked(libc.syscall(444, ctypes.byref(attr), ctypes.sizeof(attr), 0))
    try:
        for path, mask, flags in [
            *((p, rights, os.O_DIRECTORY) for p in paths),
            ("/dev/null", 1 << 1, 0),  # Git가 표준 입출력 정리에 사용하는 장치만 허용한다.
        ]:
            at = os.open(path, os.O_PATH | flags | os.O_NOFOLLOW)
            try:
                rule = PathRule(mask, at)
                checked(libc.syscall(445, fd, 1, ctypes.byref(rule), 0))
            finally:
                os.close(at)
        checked(libc.prctl(38, 1, 0, 0, 0))
        checked(libc.syscall(446, fd, 0))
    finally:
        os.close(fd)
