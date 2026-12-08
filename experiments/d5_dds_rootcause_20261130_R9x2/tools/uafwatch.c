// uafwatch — 해제 후 쓰기(write-after-free) 감시용 LD_PRELOAD shim (진단 전용, 제품에 넣지 않는다).
//
// 왜: ASan은 계측된 코드의 접근만 잡는다. 사전 빌드된 Fast DDS·rmw·rclcpp·rclpy 안에서 일어나는 해제 후 쓰기는
//     ASan 빌드 수신부에서도 보고되지 않는다(할당기만 바뀌어 증상이 사라진다). 이 shim은 계측 없이,
//     "해제된 조각을 독(0xD5)으로 채워 격리해 두었다가 나중에 독이 깨졌는지" 를 검사해 어떤 라이브러리의 쓰기든 잡는다.
// 동작: free(p) → 크기 ≤ UAFWATCH_MAX(기본 4096 B)이면 독 채움 + 해제 역추적 기록 + 격리(FIFO). 격리가 차면 가장 오래된
//       조각의 독을 검사한 뒤 실제 free. 프로세스 종료(atexit, 가장 늦게) 때 남은 조각을 모두 검사한다.
// 보고: 깨진 조각마다 주소·크기·처음 바뀐 위치·바뀐 바이트·해제한 스레드·해제 역추적(주소)을 UAFWATCH_LOG(없으면 stderr)에 쓴다.
//       주소 해석용으로 첫 보고 때 /proc/self/maps도 같이 쓴다. → tools/uafwatch_symbolize.py
// 한계: (1) 쓴 쪽의 위치는 알 수 없다(해제 위치와 바뀐 값으로 객체 종류를 좁힌다). (2) 해제 후 "읽기"는 못 잡는다(독 값이 읽혀
//       다른 곳에서 충돌하면 0xd5d5… 주소로 드러난다). (3) 격리에서 나간 뒤의 쓰기는 못 잡는다. (4) 실행 시점이 달라진다.
// 환경변수: UAFWATCH_LOG=경로, UAFWATCH_MAX=바이트, UAFWATCH_N=격리 개수(기본 131072), UAFWATCH_BT=0(역추적 끔)
// 빌드: gcc -O1 -g -fPIC -shared -o libuafwatch.so uafwatch.c -ldl -lpthread
#define _GNU_SOURCE
#include <dlfcn.h>
#include <execinfo.h>
#include <fcntl.h>
#include <malloc.h>
#include <pthread.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/syscall.h>
#include <unistd.h>

#define POISON 0xD5
#define FRAMES 14

typedef struct {
  void *p;
  uint32_t size;
  int32_t tid;
  int32_t nframes;
  void *frames[FRAMES];
} entry_t;

static void *(*real_malloc)(size_t);
static void (*real_free)(void *);
static void *(*real_calloc)(size_t, size_t);

static entry_t *ring;
static size_t ring_n = 131072, ring_head, ring_count;
static size_t max_size = 4096;
static int use_bt = 1, log_fd = 2, ready, finished, maps_dumped;
static unsigned long n_quarantined, n_corrupt, n_double;
static pthread_mutex_t lock = PTHREAD_MUTEX_INITIALIZER;
static __thread int inside;

// dlsym이 초기화 중 calloc을 부르므로 그동안 쓸 작은 고정 버퍼
static char boot[8192];
static size_t boot_used;
static int in_boot(void *p) { return (char *)p >= boot && (char *)p < boot + sizeof(boot); }

static void out(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
static void out(const char *fmt, ...)
{
  char buf[512];
  va_list ap;
  __builtin_va_start(ap, fmt);
  int n = vsnprintf(buf, sizeof(buf), fmt, ap);
  __builtin_va_end(ap);
  if (n > (int)sizeof(buf)) n = sizeof(buf);
  if (n > 0) { ssize_t r = write(log_fd, buf, n); (void)r; }
}

static void dump_maps(void)
{
  if (maps_dumped) return;
  maps_dumped = 1;
  out("UAFWATCH MAPS BEGIN pid=%d\n", getpid());
  int fd = open("/proc/self/maps", O_RDONLY);
  if (fd >= 0) {
    char buf[4096];
    ssize_t n;
    while ((n = read(fd, buf, sizeof(buf))) > 0) { ssize_t r = write(log_fd, buf, n); (void)r; }
    close(fd);
  }
  out("UAFWATCH MAPS END\n");
}

// 독이 깨졌으면 보고한다. 반환: 깨졌으면 1
static int check(const entry_t *e, const char *when)
{
  const unsigned char *b = e->p;
  uint32_t first = e->size, last = 0, changed = 0;
  for (uint32_t i = 0; i < e->size; ++i) {
    if (b[i] != POISON) {
      if (first == e->size) first = i;
      last = i;
      ++changed;
    }
  }
  if (!changed) return 0;
  ++n_corrupt;
  dump_maps();
  out("UAFWATCH WRITE_AFTER_FREE when=%s chunk=%p size=%u first_off=%u last_off=%u changed=%u freed_by_tid=%d\n",
    when, e->p, e->size, first, last, changed, e->tid);
  char hex[3 * 32 + 1];
  uint32_t shown = e->size - first < 32 ? e->size - first : 32;
  for (uint32_t i = 0; i < shown; ++i) snprintf(hex + 3 * i, 4, "%02x ", b[first + i]);
  out("UAFWATCH   bytes@first_off: %s\n", hex);
  for (int i = 0; i < e->nframes; ++i) out("UAFWATCH   free_bt[%d]=%p\n", i, e->frames[i]);
  return 1;
}

static void final_check(void)
{
  pthread_mutex_lock(&lock);
  finished = 1;                                   // 이후의 free는 그대로 통과시킨다
  for (size_t i = 0; i < ring_count; ++i) {
    check(&ring[(ring_head + ring_n - ring_count + i) % ring_n], "exit");
  }
  out("UAFWATCH SUMMARY pid=%d quarantined=%lu write_after_free=%lu double_free_suspect=%lu held_at_exit=%zu\n",
    getpid(), n_quarantined, n_corrupt, n_double, ring_count);
  pthread_mutex_unlock(&lock);                    // 격리된 조각은 풀지 않는다(종료 중이라 누수가 문제 되지 않는다)
}

static void init(void)
{
  static int started;
  if (started) return;
  started = 1;
  real_calloc = dlsym(RTLD_NEXT, "calloc");
  real_malloc = dlsym(RTLD_NEXT, "malloc");
  real_free = dlsym(RTLD_NEXT, "free");
  inside = 1;
  const char *s;
  if ((s = getenv("UAFWATCH_MAX"))) max_size = strtoul(s, NULL, 10);
  if ((s = getenv("UAFWATCH_N"))) ring_n = strtoul(s, NULL, 10);
  if ((s = getenv("UAFWATCH_BT"))) use_bt = atoi(s);
  if ((s = getenv("UAFWATCH_LOG"))) {
    // 프로세스마다 파일을 나눈다(자식이 환경변수를 물려받는다).
    char path[512];
    snprintf(path, sizeof(path), "%s.%d", s, getpid());
    int fd = open(path, O_WRONLY | O_CREAT | O_APPEND | O_CLOEXEC, 0600);
    if (fd >= 0) log_fd = fd;
  }
  if (ring_n < 16) ring_n = 16;
  ring = real_calloc(ring_n, sizeof(entry_t));
  if (use_bt) { void *warm[4]; backtrace(warm, 4); }     // 첫 호출의 내부 할당(libgcc 적재)을 미리 치른다
  atexit(final_check);                                  // 가장 먼저 등록 → 가장 늦게 실행
  inside = 0;
  ready = ring != NULL;
}

__attribute__((constructor)) static void ctor(void) { init(); }

void *malloc(size_t n)
{
  if (!real_malloc) {
    if (inside || !dlsym) return NULL;
    init();
  }
  return real_malloc(n);
}

void *calloc(size_t a, size_t b)
{
  if (!real_calloc) {                             // dlsym 초기화 중
    size_t n = (a * b + 15) & ~(size_t)15;
    if (boot_used + n > sizeof(boot)) return NULL;
    void *p = boot + boot_used;
    boot_used += n;
    return p;                                     // 정적 버퍼는 이미 0
  }
  return real_calloc(a, b);
}

void free(void *p)
{
  if (!p || in_boot(p)) return;
  if (!real_free) init();
  if (!ready || finished || inside) { real_free(p); return; }
  size_t n = malloc_usable_size(p);
  if (n == 0 || n > max_size) { real_free(p); return; }
  inside = 1;
  // 이미 독으로 가득한 조각의 재해제 = 이중 해제 의심(격리에 두 번 넣으면 나중에 실제 이중 해제가 된다)
  if (n >= 16) {
    const unsigned char *b = p;
    size_t i = 0;
    while (i < n && b[i] == POISON) ++i;
    if (i == n) {
      ++n_double;
      void *bt[FRAMES];
      int k = use_bt ? backtrace(bt, FRAMES) : 0;
      pthread_mutex_lock(&lock);
      dump_maps();
      out("UAFWATCH DOUBLE_FREE_SUSPECT chunk=%p size=%zu tid=%ld\n", p, n, (long)syscall(SYS_gettid));
      for (int j = 0; j < k; ++j) out("UAFWATCH   second_free_bt[%d]=%p\n", j, bt[j]);
      pthread_mutex_unlock(&lock);
      inside = 0;
      return;
    }
  }
  entry_t e;
  e.p = p;
  e.size = (uint32_t)n;
  e.tid = (int32_t)syscall(SYS_gettid);
  e.nframes = use_bt ? backtrace(e.frames, FRAMES) : 0;
  memset(p, POISON, n);
  void *evict = NULL;
  pthread_mutex_lock(&lock);
  if (finished) {
    pthread_mutex_unlock(&lock);
    inside = 0;
    return;                                       // 종료 검사 뒤: 독만 채우고 풀지 않는다
  }
  if (ring_count == ring_n) {
    entry_t *old = &ring[ring_head];
    check(old, "evict");
    evict = old->p;
    --ring_count;
  }
  ring[ring_head] = e;
  ring_head = (ring_head + 1) % ring_n;
  ++ring_count;
  ++n_quarantined;
  pthread_mutex_unlock(&lock);
  if (evict) real_free(evict);
  inside = 0;
}
