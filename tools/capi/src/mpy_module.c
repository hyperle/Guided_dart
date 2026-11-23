/*
 * dart —— 工具侧 C 封装的 MicroPython 模块。
 *
 * 只做一件翻译工作：把 libdart_capi（业务相机层的 C ABI）暴露成 Python 函数，
 * 并把借出的帧包装成零拷贝的 buffer 对象。脚本侧据此构造 CanMV 的 image.Image：
 *
 *     import dart, image
 *     w, h, stride, buf = dart.acquire(200)
 *     img = image.Image(stride // 2, h, image.RGB565,
 *                       alloc=image.ALLOC_REF, data=buf)
 *
 * 注意 image.Image 没有 stride 字段，必须按 stride//2 传宽度（1080 可见宽度
 * 在 16 像素对齐后是 1088 列），行尾填充当作 8 个像素，与旧脚本的画布处理一致。
 *
 * 本文件由固件构建编译（放进 SDK 的 src/canmv/port/modules/ 即可被
 * CANMV_SRC_C 的 wildcard 收进来），链接 libdart_capi.a。
 */

#include "py/obj.h"
#include "py/objarray.h"
#include "py/runtime.h"

#include <stdint.h>

/* 与 tools/capi/include/dart_capi.h 对应；这里只重复声明，不包含业务头，
 * 避免把业务 include/ 拉进固件编译单元。 */
typedef struct dart_capi_frame {
    const void *pixels;
    uint32_t width;
    uint32_t height;
    uint32_t stride;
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

extern int dart_capi_version(void);
extern int dart_capi_open(uint32_t exposure_lines, uint32_t gain_milli, uint32_t acquire_timeout_ms);
extern int dart_capi_start(void);
extern int dart_capi_stop(void);
extern void dart_capi_close(void);
extern int dart_capi_acquire(dart_capi_frame *out, uint32_t timeout_ms);
extern int dart_capi_release(void);
extern int dart_capi_set_exposure(uint32_t lines, uint32_t gain_milli);
extern uint32_t dart_capi_exposure_lines(void);
extern uint32_t dart_capi_gain_milli(void);
extern void dart_capi_stats_get(dart_capi_stats *out);
extern int dart_capi_last_native(void);
extern const char *dart_capi_error_text(int status);

/* 失败统一抛 OSError(负数状态码)，文本取自 C ABI，原生码另经 last_native()。
 * dart_capi_error_text 返回静态存储，生命周期覆盖异常对象。 */
static void dart_check(int status) {
    if (status != 0)
        mp_raise_msg(&mp_type_OSError, dart_capi_error_text(status));
}

static mp_obj_t dart_version(void) {
    return mp_obj_new_int(dart_capi_version());
}
static MP_DEFINE_CONST_FUN_OBJ_0(dart_version_obj, dart_version);

static mp_obj_t dart_open(size_t n_args, const mp_obj_t *pos_args, mp_map_t *kw_args) {
    enum { ARG_exposure_lines, ARG_gain_milli, ARG_acquire_timeout_ms };
    static const mp_arg_t allowed_args[] = {
        { MP_QSTR_exposure_lines, MP_ARG_INT, { .u_int = 0 } },
        { MP_QSTR_gain_milli, MP_ARG_INT, { .u_int = 0 } },
        { MP_QSTR_acquire_timeout_ms, MP_ARG_INT, { .u_int = 200 } },
    };
    mp_arg_val_t args[MP_ARRAY_SIZE(allowed_args)];
    mp_arg_parse_all_kw_array(n_args, pos_args, kw_args, MP_ARRAY_SIZE(allowed_args), allowed_args, args);
    dart_check(dart_capi_open((uint32_t)args[ARG_exposure_lines].u_int,
                              (uint32_t)args[ARG_gain_milli].u_int,
                              (uint32_t)args[ARG_acquire_timeout_ms].u_int));
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_KW(dart_open_obj, 0, dart_open);

static mp_obj_t dart_start(void) {
    dart_check(dart_capi_start());
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_0(dart_start_obj, dart_start);

static mp_obj_t dart_stop(void) {
    dart_check(dart_capi_stop());
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_0(dart_stop_obj, dart_stop);

static mp_obj_t dart_close(void) {
    dart_capi_close();
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_0(dart_close_obj, dart_close);

/* 返回 (width, height, stride, buffer)；buffer 是零拷贝的外部内存视图，
 * 有效期到 dart.release() 为止，脚本不得跨 release 继续使用。 */
static mp_obj_t dart_acquire(size_t n_args, const mp_obj_t *pos_args, mp_map_t *kw_args) {
    enum { ARG_timeout_ms };
    static const mp_arg_t allowed_args[] = {
        { MP_QSTR_timeout_ms, MP_ARG_INT, { .u_int = 200 } },
    };
    mp_arg_val_t args[MP_ARRAY_SIZE(allowed_args)];
    mp_arg_parse_all_kw_array(n_args, pos_args, kw_args, MP_ARRAY_SIZE(allowed_args), allowed_args, args);

    dart_capi_frame frame;
    dart_check(dart_capi_acquire(&frame, (uint32_t)args[ARG_timeout_ms].u_int));

    const size_t bytes = (size_t)frame.stride * frame.height;
    mp_obj_t buffer = mp_obj_new_bytearray_by_ref(bytes, (void *)frame.pixels);
    mp_obj_t items[4] = {
        mp_obj_new_int(frame.width),
        mp_obj_new_int(frame.height),
        mp_obj_new_int(frame.stride),
        buffer,
    };
    return mp_obj_new_tuple(4, items);
}
static MP_DEFINE_CONST_FUN_OBJ_KW(dart_acquire_obj, 0, dart_acquire);

static mp_obj_t dart_release(void) {
    dart_check(dart_capi_release());
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_0(dart_release_obj, dart_release);

static mp_obj_t dart_set_exposure(mp_obj_t lines_obj, mp_obj_t gain_obj) {
    const uint32_t lines = (uint32_t)mp_obj_get_int(lines_obj);
    const uint32_t gain = mp_obj_is_int(gain_obj) ? (uint32_t)mp_obj_get_int(gain_obj) : 0U;
    dart_check(dart_capi_set_exposure(lines, gain));
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_2(dart_set_exposure_obj, dart_set_exposure);

static mp_obj_t dart_exposure_lines(void) {
    return mp_obj_new_int_from_uint(dart_capi_exposure_lines());
}
static MP_DEFINE_CONST_FUN_OBJ_0(dart_exposure_lines_obj, dart_exposure_lines);

static mp_obj_t dart_gain_milli(void) {
    return mp_obj_new_int_from_uint(dart_capi_gain_milli());
}
static MP_DEFINE_CONST_FUN_OBJ_0(dart_gain_milli_obj, dart_gain_milli);

static mp_obj_t dart_stats(void) {
    dart_capi_stats stats;
    dart_capi_stats_get(&stats);
    mp_obj_t items[5] = {
        mp_obj_new_int_from_ull(stats.frames),
        mp_obj_new_int_from_ull(stats.timeouts),
        mp_obj_new_int_from_ull(stats.exhausted),
        mp_obj_new_int_from_ull(stats.dropped),
        mp_obj_new_int_from_ull(stats.errors),
    };
    return mp_obj_new_tuple(5, items);
}
static MP_DEFINE_CONST_FUN_OBJ_0(dart_stats_obj, dart_stats);

static mp_obj_t dart_last_native(void) {
    return mp_obj_new_int(dart_capi_last_native());
}
static MP_DEFINE_CONST_FUN_OBJ_0(dart_last_native_obj, dart_last_native);

static const mp_rom_map_elem_t dart_module_globals_table[] = {
    { MP_ROM_QSTR(MP_QSTR___name__), MP_ROM_QSTR(MP_QSTR_dart) },
    { MP_ROM_QSTR(MP_QSTR_version), MP_ROM_PTR(&dart_version_obj) },
    { MP_ROM_QSTR(MP_QSTR_open), MP_ROM_PTR(&dart_open_obj) },
    { MP_ROM_QSTR(MP_QSTR_start), MP_ROM_PTR(&dart_start_obj) },
    { MP_ROM_QSTR(MP_QSTR_stop), MP_ROM_PTR(&dart_stop_obj) },
    { MP_ROM_QSTR(MP_QSTR_close), MP_ROM_PTR(&dart_close_obj) },
    { MP_ROM_QSTR(MP_QSTR_acquire), MP_ROM_PTR(&dart_acquire_obj) },
    { MP_ROM_QSTR(MP_QSTR_release), MP_ROM_PTR(&dart_release_obj) },
    { MP_ROM_QSTR(MP_QSTR_set_exposure), MP_ROM_PTR(&dart_set_exposure_obj) },
    { MP_ROM_QSTR(MP_QSTR_exposure_lines), MP_ROM_PTR(&dart_exposure_lines_obj) },
    { MP_ROM_QSTR(MP_QSTR_gain_milli), MP_ROM_PTR(&dart_gain_milli_obj) },
    { MP_ROM_QSTR(MP_QSTR_stats), MP_ROM_PTR(&dart_stats_obj) },
    { MP_ROM_QSTR(MP_QSTR_last_native), MP_ROM_PTR(&dart_last_native_obj) },
};
static MP_DEFINE_CONST_DICT(dart_module_globals, dart_module_globals_table);

const mp_obj_module_t dart_module = {
    .base = { &mp_type_module },
    .globals = (mp_obj_dict_t *)&dart_module_globals,
};

MP_REGISTER_MODULE(MP_QSTR_dart, dart_module);
