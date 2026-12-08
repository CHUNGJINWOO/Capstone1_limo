// uafwatch 자체 시험용: 일부러 결함을 만든다. ROS·DDS를 쓰지 않는다.
//   uaf_toy clean   : 결함 없음 → 보고 0
//   uaf_toy uaf     : 작업 스레드가 해제한 32 B 객체의 첫 8바이트에 주 스레드가 NULL을 쓴다(D2에서 의심하는 형태)
//   uaf_toy double  : 같은 조각을 두 번 해제
// 빌드: gcc -O0 -g -o uaf_toy uaf_toy.c -lpthread
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

struct handle { void *impl; long a, b, c; };
static struct handle *shared;

static void *worker(void *arg)
{
  (void)arg;
  free(shared);                                  // 작업 스레드가 해제
  return NULL;
}

int main(int argc, char **argv)
{
  const char *mode = argc > 1 ? argv[1] : "clean";
  for (int i = 0; i < 1000; ++i) free(malloc(24 + i % 200));   // 정상 할당·해제
  shared = malloc(sizeof(*shared));
  memset(shared, 1, sizeof(*shared));
  if (!strcmp(mode, "clean")) {
    free(shared);
  } else if (!strcmp(mode, "uaf")) {
    pthread_t t;
    pthread_create(&t, NULL, worker, NULL);
    pthread_join(t, NULL);
    shared->impl = NULL;                         // 해제 후 쓰기
  } else if (!strcmp(mode, "double")) {
    void *p = shared;
    free(p);
    free(p);
  }
  puts("toy done");
  return 0;
}
