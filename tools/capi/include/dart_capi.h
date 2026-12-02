#ifndef DART_CAPI_H
#define DART_CAPI_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 工具侧 C ABI。
 *
 * 本头文件属于 tools/capi，不属于业务 include/；业务工程不引用本目录。
 *
 * 职责只有一件事：把 include/firmware/src 的业务实现翻译成 C 可调用的形状，
 * 不做策略、不加 sleep、不复制业务逻辑。相机几何与格式仍是编译期固定的
 * （RGB565、1080x1280），行跨度以实际返回值为准。
 *
 * 错误约定：函数返回 0 成功，非 0 为业务 status.h 的状态码；厂商原生码通过
 * dart_capi_last_native() 读取，与业务层的 Status{native} 一致。
 */

#define DART_CAPI_VERSION 2  /* 2: 曝光单位由"行"改为微秒 */

/* 借出的一帧。pixels 的有效期到 dart_capi_release() 为止；
 * 同一时刻只允许一帧在外面，未归还会让相机停流报忙。 */
typedef struct dart_capi_frame {
    const void* pixels;
    uint32_t width;
    uint32_t height;
    uint32_t stride; /* 字节，含对齐填充；不得假设等于 width * 2 */
    uint64_t sequence;
    uint64_t received_us;
} dart_capi_frame;

typedef struct dart_capi_stats {
    uint64_t frames;
    uint64_t timeouts;
    uint64_t exhausted;
    uint64_t dropped;
    uint64_t errors;
} dart_capi_stats;

int dart_capi_version(void);

/* 打开相机并应用初始曝光/增益（lines == 0 表示保留驱动初始化值）。
 * 进程内只允许一次成功打开；重复调用返回 DART_E_BUSY 或 DART_E_STATE。 */
int dart_capi_open(uint32_t exposure_us, uint32_t gain_milli, uint32_t acquire_timeout_ms);

/* 启动/停止采集线程。stop 之前必须先归还在外的一帧。 */
int dart_capi_start(void);
int dart_capi_stop(void);

/* 释放相机与硬件。可重复调用。 */
void dart_capi_close(void);

/* 拉取一帧（pull 语义，对应业务层的 push 端口）。timeout_ms == 0 表示不等待。
 * 返回 0 时 out 被填写，调用方必须随后 dart_capi_release()。 */
int dart_capi_acquire(dart_capi_frame* out, uint32_t timeout_ms);

/* 归还当前借出的帧。没有借出帧时返回 0。 */
int dart_capi_release(void);

/* 曝光/增益请求：只写请求槽，由采集线程在下一帧前生效，
 * 因此回读值可能滞后一帧。 */
int dart_capi_set_exposure(uint32_t exposure_us, uint32_t gain_milli);
uint32_t dart_capi_exposure_us(void);
uint32_t dart_capi_gain_milli(void);

void dart_capi_stats_get(dart_capi_stats* out);

/* 最近一次失败携带的厂商原生码；没有失败时为 0。 */
int dart_capi_last_native(void);

/* 状态码的稳定文本；未知码返回 "unknown"。 */
const char* dart_capi_error_text(int status);

#ifdef __cplusplus
}
#endif
#endif
