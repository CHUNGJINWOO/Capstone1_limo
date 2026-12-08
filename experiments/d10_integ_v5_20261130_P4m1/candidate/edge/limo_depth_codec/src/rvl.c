/**
 * @file rvl.c
 * @brief 16-bit Depth 영상용 무손실 압축 코덱 RVL (Run-length + Variable-Length) 구현.
 *
 * ## 왜 필요한가
 * LIMO의 Astra(DaBai) Depth 영상은 640×400 픽셀 × 2 byte = 약 512 KB/프레임이다. 15 FPS면 약 61 Mbit/s로,
 * 학교 Wi-Fi + Tailscale 경로에서 LiDAR·제어 통신과 대역폭을 다툰다. Depth 값은 장애물까지의 거리이므로
 * 손실 압축(JPEG 등)을 쓰면 거리 자체가 바뀐다 → **무손실(lossless)** 이어야 한다.
 * ROS 2 Humble의 compressed_depth_image_transport는 PNG만 지원하고 RVL은 Iron부터 들어갔기 때문에 직접 구현했다.
 *
 * ## 전체 시스템에서의 위치 (설계안, docs/PHASE1_DESIGN.md §6)
 *   LIMO: 카메라 드라이버 → [rvl_encode] → 네트워크(Sensor Plane P2) → 노트북: [rvl_decode] → PointCloud 생성 → 장애물 필터
 * 현재는 오프라인 벤치마크·단위 시험 단계이며 ROS 노드에 연결되지 않았다(실차 미검증).
 *
 * ## 알고리즘 (A. D. Wilson, "Fast Lossless Depth Image Compression", ACM ISS 2017의 설명을 보고 독립 구현)
 * Depth 영상의 두 가지 성질을 이용한다.
 *  1) 무효 픽셀(0)이 덩어리로 나타난다(그림자, 측정 범위 밖) → 0의 개수만 적는 run-length 부호화.
 *  2) 이웃한 유효 픽셀의 거리는 비슷하다 → 값 대신 "이전 값과의 차이(delta)"를 적으면 작은 수가 된다.
 * 스트림 구조:  { VLE(0의 개수), VLE(유효 픽셀 개수), VLE(zigzag(delta)) × 유효 픽셀 개수 } 를 끝까지 반복.
 *
 * VLE(Variable-Length Encoding): 정수를 3 bit씩 잘라 nibble(4 bit) 하나에 담고, 남은 bit가 있으면
 * nibble의 최상위 bit(0x8, continuation bit)를 1로 둔다. 작은 값(0~7)은 4 bit 하나로 끝난다.
 * nibble 8개를 32-bit word 하나에 모아 little-endian으로 저장한다(먼저 쓴 nibble이 word의 상위 bit).
 *
 * ## 성능·메모리
 * 픽셀당 분기 몇 개와 시프트 연산뿐이라 PNG(deflate)보다 빠르다(노트북 x86 합성 데이터에서 enc/dec p95 약 2 ms,
 * results/depth_bench_*). 반면 유효 픽셀마다 최소 nibble 1개(4 bit)를 쓰므로 매우 매끈한 영상에서는
 * 압축률이 zstd/PNG보다 낮다. 어느 쪽이 유리한지는 실 카메라 데이터로 판단해야 한다(미측정).
 * 동적 메모리 할당이 없다: 호출자가 입출력 버퍼를 준비한다(실시간 경로에서 malloc 지연을 피하기 위함).
 *
 * ## 안전 주의 (네트워크 입력은 신뢰하지 않는다)
 * 디코더는 손상·악의적 입력에 대해 입력 길이(in_len)를 넘어 읽거나 출력(num_pixels)을 넘어 쓰지 않고 음수 오류 코드를
 * 돌려준다. run_c_checks.sh가 ASan/UBSan 퍼징, cppcheck, clang-tidy로 이를 검사한다.
 * 상류 ROS 2 Iron RVL 플러그인과의 bitstream 호환성은 검증하지 않았다(프로젝트 자체 컨테이너 depthcodec.py 안에서만 사용).
 */
#include <stdint.h>
#include <stddef.h>
#include <string.h>

/** 인코더의 출력 상태. 비트를 32-bit word에 모았다가 가득 차면 바이트 버퍼에 내보낸다. */
typedef struct {
    uint8_t *out;     /**< 출력 버퍼 시작 주소 (호출자 소유, 이 코드는 할당/해제하지 않음) */
    size_t cap;       /**< 출력 버퍼 크기 [byte] */
    size_t pos;       /**< 지금까지 쓴 바이트 수 */
    uint32_t word;    /**< 채우는 중인 32-bit word */
    int nibbles;      /**< word에 들어간 nibble 개수 (0~7) */
    int overflow;     /**< 버퍼가 부족했으면 1: 즉시 중단하지 않고 끝에서 -1을 돌려준다 */
} rvl_writer;

/* word 하나를 little-endian 순서로 기록한다. 호스트 CPU의 byte order와 무관하게 같은 스트림이 나오도록
 * 정수를 직접 바이트로 쪼갠다(memcpy를 쓰면 big-endian 장비에서 결과가 달라진다). */
static void put_word(rvl_writer *w, uint32_t word) {
    if (w->pos + 4 > w->cap) { w->overflow = 1; return; }
    w->out[w->pos + 0] = (uint8_t)(word);
    w->out[w->pos + 1] = (uint8_t)(word >> 8);
    w->out[w->pos + 2] = (uint8_t)(word >> 16);
    w->out[w->pos + 3] = (uint8_t)(word >> 24);
    w->pos += 4;
}

/* VLE: value를 하위 3 bit씩 nibble로 내보낸다. 예) value=13(0b1101) → nibble1 = 0b101|0x8, nibble2 = 0b001.
 * do-while이므로 value=0도 nibble 하나(0)를 쓴다 — "0개"라는 정보 자체가 필요하기 때문이다. */
static void encode_vle(rvl_writer *w, uint32_t value) {
    do {
        uint32_t nibble = value & 0x7u;
        value >>= 3;
        if (value) nibble |= 0x8u;   /* continuation bit: 다음 nibble이 같은 값의 상위 bit임 */
        w->word = (w->word << 4) | nibble;
        if (++w->nibbles == 8) {
            put_word(w, w->word);
            w->nibbles = 0;
            w->word = 0;
        }
    } while (value);
}

/**
 * @brief 최악의 경우 압축 결과 크기 [byte].
 * 근거: 유효 픽셀 하나의 delta는 -65535..65535, zigzag 후 최대 131071(17 bit) → nibble 6개(3 byte).
 * 0과 유효값이 번갈아 나오면 픽셀 2개당 run-length nibble 2개 + 값 nibble 최대 6개 = 4 byte(픽셀당 2 byte).
 * 따라서 픽셀당 4 byte + 여유 16 byte는 항상 충분하다(fuzz_rvl.c의 "no overflow report" 검사로 확인).
 */
size_t rvl_max_compressed_size(size_t num_pixels) {
    return num_pixels * 4u + 16u;
}

/**
 * @brief 16-bit Depth 픽셀 배열을 RVL로 압축한다.
 * @param in        행 우선(row-major)으로 빈틈없이 놓인 픽셀 (단위는 드라이버 기준, 보통 mm; 0 = 무효 측정)
 * @param num_pixels 픽셀 수 (width × height)
 * @param out       출력 버퍼, @param out_cap 그 크기 [byte]
 * @return 쓴 바이트 수, 버퍼가 작으면 -1 (부분 결과는 사용하면 안 됨)
 */
long rvl_encode(const uint16_t *in, size_t num_pixels, uint8_t *out, size_t out_cap) {
    rvl_writer w = {out, out_cap, 0, 0, 0, 0};
    const uint16_t *end = in + num_pixels;
    int32_t previous = 0;   /* 직전 "유효" 픽셀 값. 0 구간을 건너뛰어도 유지되어 delta 기준이 된다 */
    while (in != end) {
        uint32_t zeros = 0, nonzeros = 0;
        while (in != end && *in == 0) { in++; zeros++; }
        encode_vle(&w, zeros);
        for (const uint16_t *p = in; p != end && *p != 0; p++) nonzeros++;
        encode_vle(&w, nonzeros);
        for (uint32_t i = 0; i < nonzeros; i++) {
            int32_t current = (int32_t)*in++;
            int32_t delta = current - previous;   /* 이웃 거리 차이: 평평한 벽·바닥이면 0 근처 */
            /* zigzag 부호화: 음수/양수 delta를 작은 음이 아닌 정수로 바꾼다.
             *   0→0, -1→1, 1→2, -2→3, 2→4 ...  (|delta|가 작을수록 VLE nibble 수가 적다)
             * 흔한 구현 (delta<<1) ^ (delta>>31)은 음수의 오른쪽 시프트가 C11에서 구현 정의(implementation-defined)
             * 동작이라 cppcheck가 지적했다 → 부호로 분기하는 이식성 있는 형태로 작성. int64_t로 바꾸는 이유는
             * -INT32_MIN 오버플로를 피하기 위함(실제 delta 범위는 ±65535라 발생하진 않지만 UB 여지를 없앤다). */
            uint32_t zz = delta < 0 ? ((uint32_t)(-(int64_t)delta) << 1) - 1u : (uint32_t)delta << 1;
            encode_vle(&w, zz);
            previous = current;
        }
        if (w.overflow) return -1;
    }
    /* 남은 nibble을 word의 상위 쪽으로 밀어 넣어 기록한다(하위 빈 nibble은 0으로 패딩). */
    if (w.nibbles) put_word(&w, w.word << (4 * (8 - w.nibbles)));
    if (w.overflow) return -1;
    return (long)w.pos;
}

/** 디코더 상태: 입력에서 word를 하나씩 꺼내 상위 nibble부터 소비한다. */
typedef struct {
    const uint8_t *in;
    size_t len;        /**< 입력 길이 [byte] — 이 값을 넘어 읽지 않는 것이 핵심 안전 조건 */
    size_t pos;
    uint32_t word;
    int nibbles;       /**< word에 남은 nibble 수 */
    int error;         /**< 1: 입력 부족(truncated), 2: VLE 형식 오류 */
} rvl_reader;

static int get_nibble(rvl_reader *r, uint32_t *nib) {
    if (r->nibbles == 0) {
        if (r->pos + 4 > r->len) { r->error = 1; return 0; }   /* 경계 검사: 4 byte가 남아 있을 때만 읽는다 */
        r->word = (uint32_t)r->in[r->pos] | ((uint32_t)r->in[r->pos + 1] << 8) |
                  ((uint32_t)r->in[r->pos + 2] << 16) | ((uint32_t)r->in[r->pos + 3] << 24);
        r->pos += 4;
        r->nibbles = 8;
    }
    *nib = r->word >> 28;
    r->word <<= 4;
    r->nibbles--;
    return 1;
}

/* VLE 역변환. 손상된 입력이 continuation bit를 계속 1로 두면 값이 32 bit를 넘을 수 있으므로
 * shift가 30을 넘으면 형식 오류로 처리한다(정의되지 않은 시프트 방지). */
static int decode_vle(rvl_reader *r, uint32_t *value) {
    uint32_t v = 0, nib;
    int shift = 0;
    do {
        if (!get_nibble(r, &nib)) return 0;
        if (shift > 30) { r->error = 2; return 0; }
        v |= (nib & 0x7u) << shift;
        shift += 3;
    } while (nib & 0x8u);
    *value = v;
    return 1;
}

/**
 * @brief RVL 스트림을 16-bit 픽셀 배열로 복원한다.
 * @param in, in_len   압축 데이터와 길이 [byte] (네트워크에서 온 신뢰할 수 없는 데이터로 가정)
 * @param out          num_pixels개를 담을 출력 버퍼 (영상 크기는 컨테이너 헤더에서 온다)
 * @return 0 성공; 음수 오류:
 *   -1 입력이 중간에 끊김, -2 VLE 형식 오류, -3 run 길이가 영상 크기를 넘음, -4 복원 값이 1..65535 범위를 벗어남.
 * 오류 시 out의 내용은 부분적으로만 채워져 있으므로 사용하면 안 된다(상위 depthcodec.py가 CRC로 한 번 더 검사).
 */
int rvl_decode(const uint8_t *in, size_t in_len, uint16_t *out, size_t num_pixels) {
    rvl_reader r = {in, in_len, 0, 0, 0, 0};
    uint16_t *p = out, *end = out + num_pixels;
    int32_t previous = 0;
    while (p != end) {
        uint32_t zeros, nonzeros;
        if (!decode_vle(&r, &zeros)) return r.error == 2 ? -2 : -1;
        if (zeros > (size_t)(end - p)) return -3;   /* 출력 범위 검사: 남은 칸보다 긴 run은 거부 */
        memset(p, 0, zeros * sizeof(uint16_t));
        p += zeros;
        if (!decode_vle(&r, &nonzeros)) return r.error == 2 ? -2 : -1;
        if (nonzeros > (size_t)(end - p)) return -3;
        for (uint32_t i = 0; i < nonzeros; i++) {
            uint32_t zz;
            if (!decode_vle(&r, &zz)) return r.error == 2 ? -2 : -1;
            /* zigzag 역변환: 짝수 → 양수(zz/2), 홀수 → 음수(-(zz+1)/2) */
            int32_t delta = (int32_t)(zz >> 1) ^ -(int32_t)(zz & 1u);
            int32_t current = previous + delta;
            /* "유효 픽셀" 구간이므로 값은 1..65535여야 한다. 0이면 run 구조와 모순, 범위 밖이면 손상 */
            if (current <= 0 || current > 0xFFFF) return -4;
            *p++ = (uint16_t)current;
            previous = current;
        }
    }
    return 0;
}
