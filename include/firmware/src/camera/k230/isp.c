/* VICAP ISP pipeline for color Bayer sensors. The channel DMA writes RGB888
 * (RGB565 output) or YUV420SP (Y8 output, luma plane) into a VICAP-created VB
 * pool; frame.c adopts that pool from the first frame, maps the plane the
 * sensor ops read from each block, and they convert it into the lease slot.
 * Settings mirror the board-verified CanMV setup.
 */
#include "camera/k230/internal.h"

#include <stdint.h>

#include "k_vb_comm.h"
#include "mpi_vicap_api.h"

static int rgb_output(const dart_camera_t* camera) {
    return camera->config.output_format == DART_CAMERA_FORMAT_RGB565;
}

/* raw_stride is the DMA row pitch in bytes of the plane that is read: RGB888
 * rows, or YUV420SP luma rows. */
static uint64_t read_plane_bytes(const dart_camera_t* camera) {
    return (uint64_t)camera->raw_stride * camera->config.output_height;
}

uint32_t dart_camera_isp_read_bytes(const dart_camera_t* camera) {
    return (uint32_t)VB_ALIGN_UP(read_plane_bytes(camera), 4096u);
}

/* Whole channel buffer at the DMA pitch. CanMV once sized RGB888 buffers from
 * the width instead of the 16-pixel pitch and the ISP overran them. */
static uint64_t channel_buffer_bytes(const dart_camera_t* camera) {
    const uint64_t plane = read_plane_bytes(camera);
    return rgb_output(camera) ? plane : plane * 3u / 2u;
}

int dart_camera_initialize_isp(dart_camera_t* camera, const k_vicap_sensor_info* sensor) {
    const dart_camera_config_t* config = &camera->config;
    if (camera->raw_pool_id >= 0 || camera->output_pool.block_bytes < read_plane_bytes(camera)
        || (config->output_format != DART_CAMERA_FORMAT_RGB565
            && config->output_format != DART_CAMERA_FORMAT_Y8))
        return DART_CAMERA_E_INVALID_STATE;

    k_vicap_dev_attr dev = {0};
    dev.acq_win.width = sensor->width;
    dev.acq_win.height = sensor->height;
    /* Online: MIPI streams straight into the ISP, so RAW never touches DDR.
     * Offline mode (CanMV's choice for this mode) wrote and re-read every
     * 1080x1280 RAW frame, about 5.5 MB per frame. Board-measured 2026-11-16
     * on DDR 2667: native RGB888 output plus the CPU conversion then lost
     * about 1 in 12 frames in the ISP; online delivered all 120 fps at both
     * 480x640 and native 1080x1280. */
    dev.mode = VICAP_WORK_ONLINE_MODE;
    dev.input_type = VICAP_INPUT_TYPE_SENSOR;
    dev.dev_enable = K_TRUE;
    dev.buffer_num = 0;
    dev.buffer_size = 0;
    dev.buffer_pool_id = VB_INVALID_POOLID;
    /* Every ISP block except those that move the picture between frames:
     * AE would override the fixed exposure, AWB/WB tint follows the scene, and
     * 3DNR blends past frames into moving targets. AF/HDR are absent. */
    dev.pipe_ctrl.data = 0xffffffffu;
    dev.pipe_ctrl.bits.ae_enable = 0;
    dev.pipe_ctrl.bits.af_enable = 0;
    dev.pipe_ctrl.bits.ahdr_enable = 0;
    dev.pipe_ctrl.bits.awb_enable = 0;
    dev.pipe_ctrl.bits.wb_enable = 0;
    dev.pipe_ctrl.bits.dnr3_enable = 0;
    dev.dw_enable = K_FALSE;
    dev.cpature_frame = 0;
    dev.mirror = VICAP_MIRROR_NONE;
    dev.sensor_info = *sensor;
    int rc = kd_mpi_vicap_set_dev_attr(VICAP_DEV_ID_0, dev);
    if (rc != 0)
        return rc;

    /* No crop window: the channel scales the whole acquisition window. */
    k_vicap_chn_attr channel = {0};
    channel.out_win.width = config->output_width;
    channel.out_win.height = config->output_height;
    channel.crop_enable = K_FALSE;
    channel.scale_enable = K_FALSE;
    channel.chn_enable = K_TRUE;
    channel.pix_format = rgb_output(camera) ? PIXEL_FORMAT_RGB_888 : PIXEL_FORMAT_YUV_SEMIPLANAR_420;
    channel.buffer_num = dart_camera_buffer_count(camera);
    channel.buffer_size = (k_u32)VB_ALIGN_UP(channel_buffer_bytes(camera), 4096u);
    channel.buffer_pool_id = VB_INVALID_POOLID;
    channel.alignment = 12;
    rc = kd_mpi_vicap_set_chn_attr(VICAP_DEV_ID_0, VICAP_CHN_ID_0, channel);
    if (rc != 0)
        return rc;

    /* Even a failed SDK init may require deinit. */
    camera->vicap_initialized = 1;
    return kd_mpi_vicap_init(VICAP_DEV_ID_0);
}
