#ifndef DART_CORE_STATUS_H
#define DART_CORE_STATUS_H

#include <stdint.h>

/* 全仓唯一的 C 状态词汇。C 与 C++ 共用同一套数值；C++ 侧把它包成
 * { code, native } 两字段的值类型，不另立一套分类枚举。
 *
 * 约定：0 成功，负数失败。-1..-99 是本仓站点码；其余负值由后端自行解释
 * （例如厂商返回码），具体值放在伴生的 native 字段里。
 *
 * 这里刻意不记录操作名、不携带调用上下文、不做 ABI 版本握手：
 * 操作由调用点的函数名表达，上下文由上层在需要时组装。
 */
typedef int32_t dart_status_t;

enum {
    DART_OK = 0,

    DART_E_ARGUMENT = -1,    /* 调用参数非法，含输出缓冲容量不足 */
    DART_E_STATE = -2,       /* 当前状态不允许该操作 */
    DART_E_TIMEOUT = -3,     /* 有界等待超时：正常负结果，不是故障 */
    DART_E_UNSUPPORTED = -4, /* 这个后端或这颗传感器没有这项能力 */
    DART_E_BUSY = -5,        /* 资源被占：租约、通道或缓冲池 */
    DART_E_HARDWARE = -6,    /* 厂商返回码，具体值在 native */
    DART_E_NO_MEMORY = -7,   /* 启动期分配失败 */
};

#endif
