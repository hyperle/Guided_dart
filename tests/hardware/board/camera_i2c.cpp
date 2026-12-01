/* camera_i2c —— 板端相机 I2C 链路探针（不启动 VICAP）
 *
 * 目的：把"相机不通"拆成可判定的几层，全部走 HAL 的 i2c/gpio 接口，
 * 不经过 VICAP 驱动（所以不会留下 VB/驱动坏状态，可以在一次开机里反复跑）：
 *
 *   power   把适配器 EN（GPIO2，高有效）拉高——注意：本探针不启动 VICAP，
 *           因此这里操作 EN 不会与驱动的引脚校验冲突；生产代码一律不动 EN。
 *   scan    在 0x08..0x77 做写探测，列出有 ACK 的地址（判断地址是否对得上）。
 *   id      读 SC132GS 的芯片 ID（寄存器 0x3107，期望 0x0132）与几个关键寄存器。
 *   reset   写 0x0103=0x01 软复位，等 10 ms，再读 0x0100 / ID（判断能否复位后重连）。
 *   cycles  --cycles N 重复 power/reset/id，观察是否时通时不通。
 *
 * 用法（板端 msh）：
 *   /sdcard/app/board_camera_i2c
 *   /sdcard/app/board_camera_i2c --cycles 5
 *   /sdcard/app/board_camera_i2c --no-power    不碰 EN，只看当前总线
 *   /sdcard/app/board_camera_i2c --freq 400000
 */

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string_view>

#include <unistd.h>

#include "drv_fpioa.h"
#include "drv_gpio.h"
#include "drv_i2c.h"

namespace {

/* 板级事实（SDK boards/k230d_rtos_dart_v1/SC132GS.md）：
 * IIC1_SCL/SDA = GPIO34/GPIO35，经 TXS0102 电平转换；EN = GPIO2（高有效）。 */
constexpr int kSclPin = 34;
constexpr int kSdaPin = 35;
constexpr int kEnablePin = 2;
constexpr std::uint16_t kSensorAddress = 0x30;
constexpr std::uint16_t kChipIdRegister = 0x3107;
constexpr std::uint16_t kExpectedChipId = 0x0132;

long write16(drv_i2c_inst_t* bus, std::uint16_t address, std::uint16_t reg,
             std::uint8_t value) noexcept {
    std::uint8_t buffer[3] = {static_cast<std::uint8_t>(reg >> 8U),
                              static_cast<std::uint8_t>(reg & 0xFFU), value};
    i2c_msg_t message{address, DRV_I2C_WR, 3, buffer};
    return drv_i2c_transfer(bus, &message, 1);
}

/* 16 位寄存器地址 + 8 位数据（SC132GS 的寄存器表就是这种格式）。 */
long read8(drv_i2c_inst_t* bus, std::uint16_t address, std::uint16_t reg,
           std::uint8_t& value) noexcept {
    std::uint8_t reg_buffer[2] = {static_cast<std::uint8_t>(reg >> 8U),
                                  static_cast<std::uint8_t>(reg & 0xFFU)};
    std::uint8_t data = 0;
    i2c_msg_t messages[2] = {{address, DRV_I2C_WR, 2, reg_buffer},
                             {address, DRV_I2C_RD, 1, &data}};
    const long rc = drv_i2c_transfer(bus, messages, 2);
    if (rc == 0)
        value = data;
    return rc;
}

long read16(drv_i2c_inst_t* bus, std::uint16_t address, std::uint16_t reg,
            std::uint16_t& value) noexcept {
    std::uint8_t reg_buffer[2] = {static_cast<std::uint8_t>(reg >> 8U),
                                  static_cast<std::uint8_t>(reg & 0xFFU)};
    std::uint8_t data[2] = {0, 0};
    i2c_msg_t messages[2] = {{address, DRV_I2C_WR, 2, reg_buffer},
                             {address, DRV_I2C_RD, 2, data}};
    const long rc = drv_i2c_transfer(bus, messages, 2);
    if (rc == 0)
        value = static_cast<std::uint16_t>((data[0] << 8U) | data[1]);
    return rc;
}

bool enable_power() noexcept {
    if (drv_fpioa_set_pin_func(kEnablePin, GPIO2) != 0) {
        std::printf("STEP power fpioa_failed pin=%d\n", kEnablePin);
        return false;
    }
    drv_gpio_inst_t* gpio = nullptr;
    if (drv_gpio_inst_create(kEnablePin, &gpio) != 0 || gpio == nullptr) {
        std::printf("STEP power gpio_create_failed\n");
        return false;
    }
    if (drv_gpio_mode_set(gpio, GPIO_DM_OUTPUT) != 0) {
        std::printf("STEP power gpio_mode_failed\n");
        return false;
    }
    /* 先释放成输入：EN 上的 10k 下拉应当把引脚读成 0。这能证明 EN 网络
     * 确实连到了适配器（而不是 SoC 内部悬空的假象）。 */
    (void)drv_gpio_mode_set(gpio, GPIO_DM_INPUT_PULLDOWN);
    ::usleep(2 * 1000);
    std::printf("RESULT stage=en op=released_level level=%d expect_low=1\n",
                static_cast<int>(drv_gpio_value_get(gpio)));
    (void)drv_gpio_mode_set(gpio, GPIO_DM_OUTPUT);
    const int rc = drv_gpio_value_set(gpio, GPIO_PV_HIGH);
    std::printf("RESULT stage=en op=drive_high rc=%d level=%d\n", rc,
                static_cast<int>(drv_gpio_value_get(gpio)));
    ::usleep(400 * 1000); /* 等适配器 LDO 与外置 24 MHz 振荡器稳定 */
    return rc == 0;
}

void scan(drv_i2c_inst_t* bus) noexcept {
    int found = 0;
    for (std::uint16_t address = 0x08; address <= 0x77; ++address) {
        std::uint8_t value = 0;
        /* 用单字节读探测：有 ACK 且返回 0 也算"总线上有设备"。 */
        if (read8(bus, address, 0x0000, value) == 0 || value != 0) {
            std::printf("RESULT stage=scan address=0x%02x ack=1 value=0x%02x\n", address, value);
            ++found;
        }
    }
    std::printf("RESULT stage=scan found=%d\n", found);
}

void probe_sensor(drv_i2c_inst_t* bus, const char* tag) noexcept {
    std::uint16_t id = 0;
    const long id_rc = read16(bus, kSensorAddress, kChipIdRegister, id);
    std::uint8_t status = 0, reset = 0, pll = 0;
    const long status_rc = read8(bus, kSensorAddress, 0x0100, status);
    const long reset_rc = read8(bus, kSensorAddress, 0x0103, reset);
    const long pll_rc = read8(bus, kSensorAddress, 0x3E03, pll);
    std::printf(
        "RESULT stage=id tag=%s id_rc=%ld id=0x%04x expect=0x%04x id_ok=%d "
        "r0100_rc=%ld r0100=0x%02x r0103_rc=%ld r0103=0x%02x r3e03_rc=%ld r3e03=0x%02x\n",
        tag, id_rc, id, kExpectedChipId, id == kExpectedChipId ? 1 : 0, status_rc, status,
        reset_rc, reset, pll_rc, pll);
}

void soft_reset(drv_i2c_inst_t* bus) noexcept {
    const long rc = write16(bus, kSensorAddress, 0x0103, 0x01);
    std::printf("RESULT stage=reset write_0103_rc=%ld\n", rc);
    ::usleep(10 * 1000);
}

} // namespace

int main(int argc, char** argv) {
    int cycles = 1;
    std::uint32_t frequency = 100000;
    bool power = true;
    bool power_cycle = false;
    for (int i = 1; i < argc; ++i) {
        const std::string_view arg{argv[i]};
        if (arg == "--cycles" && i + 1 < argc) cycles = std::atoi(argv[++i]);
        else if (arg == "--freq" && i + 1 < argc) frequency = static_cast<std::uint32_t>(std::atoi(argv[++i]));
        else if (arg == "--no-power") power = false;
        else if (arg == "--power-cycle") power_cycle = true;
        else if (arg == "-h" || arg == "--help") {
            std::printf(
                "usage: board_camera_i2c [--cycles N] [--freq HZ] [--no-power]\n");
            return 0;
        } else {
            std::printf("LEVEL=ERROR op=parse arg=%s\n", argv[i]);
            return 2;
        }
    }
    if (cycles <= 0 || cycles > 50 || frequency < 10000 || frequency > 1000000) {
        std::printf("LEVEL=ERROR op=args\n");
        return 2;
    }
    std::printf("INFO stage=start i2c=1 freq=%u scl=%d sda=%d addr=0x%02x cycles=%d power=%d\n",
                frequency, kSclPin, kSdaPin, kSensorAddress, cycles, power ? 1 : 0);

    if (power_cycle) {
        /* 用 EN 做一次配电重启：拉低 500 ms、再拉高 400 ms。若适配器 LDO 处于
         * 过流/锁死状态，这等价于"把相机拔掉再插回"。 */
        fpioa_func_t ignored{};
        (void)drv_fpioa_get_pin_func(kEnablePin, &ignored);
        (void)drv_fpioa_set_pin_func(kEnablePin, GPIO2);
        drv_gpio_inst_t* gpio = nullptr;
        if (drv_gpio_inst_create(kEnablePin, &gpio) == 0 && gpio != nullptr) {
            (void)drv_gpio_mode_set(gpio, GPIO_DM_OUTPUT);
            (void)drv_gpio_value_set(gpio, GPIO_PV_LOW);
            ::usleep(500 * 1000);
            std::printf("RESULT stage=power_cycle op=low level=%d\n",
                        static_cast<int>(drv_gpio_value_get(gpio)));
            (void)drv_gpio_value_set(gpio, GPIO_PV_HIGH);
            ::usleep(400 * 1000);
            std::printf("RESULT stage=power_cycle op=high level=%d\n",
                        static_cast<int>(drv_gpio_value_get(gpio)));
        }
    }
    if (power && !enable_power()) {
        std::printf("RESULT stage=failed_power\n");
        return 1;
    }

    /* 线路级测试：区分"总线被外部拉死"与"我们自己的上拉没生效"。 */
    {
        fpioa_func_t scl_func{}, sda_func{};
        (void)drv_fpioa_get_pin_func(kSclPin, &scl_func);
        (void)drv_fpioa_get_pin_func(kSdaPin, &sda_func);
        std::printf("RESULT stage=fpioa scl_pin=%d func=%d sda_pin=%d func=%d iic1_scl=%d iic1_sda=%d\n",
                    kSclPin, static_cast<int>(scl_func), kSdaPin, static_cast<int>(sda_func),
                    static_cast<int>(IIC1_SCL), static_cast<int>(IIC1_SDA));
        (void)drv_fpioa_set_pin_func(kSclPin, GPIO34);
        (void)drv_fpioa_set_pin_func(kSdaPin, GPIO35);
        drv_gpio_inst_t* scl = nullptr;
        drv_gpio_inst_t* sda = nullptr;
        if (drv_gpio_inst_create(kSclPin, &scl) == 0 && drv_gpio_inst_create(kSdaPin, &sda) == 0
            && scl != nullptr && sda != nullptr) {
            /* 1) 输入 + 内部上拉 */
            (void)drv_gpio_mode_set(scl, GPIO_DM_INPUT_PULLUP);
            (void)drv_gpio_mode_set(sda, GPIO_DM_INPUT_PULLUP);
            ::usleep(2 * 1000);
            std::printf("RESULT stage=line op=input_pullup scl=%d sda=%d\n",
                        static_cast<int>(drv_gpio_value_get(scl)),
                        static_cast<int>(drv_gpio_value_get(sda)));
            /* 2) 输出拉高：若外部强下拉，读回仍然为 0 */
            (void)drv_gpio_mode_set(scl, GPIO_DM_OUTPUT);
            (void)drv_gpio_mode_set(sda, GPIO_DM_OUTPUT);
            (void)drv_gpio_value_set(scl, GPIO_PV_HIGH);
            (void)drv_gpio_value_set(sda, GPIO_PV_HIGH);
            ::usleep(2 * 1000);
            std::printf("RESULT stage=line op=drive_high scl=%d sda=%d\n",
                        static_cast<int>(drv_gpio_value_get(scl)),
                        static_cast<int>(drv_gpio_value_get(sda)));
            /* 3) SCL 拉低、SDA 输出高：读 SDA 看是否被 SCL 带低（短路） */
            (void)drv_gpio_value_set(scl, GPIO_PV_LOW);
            ::usleep(2 * 1000);
            std::printf("RESULT stage=line op=scl_low scl=%d sda=%d\n",
                        static_cast<int>(drv_gpio_value_get(scl)),
                        static_cast<int>(drv_gpio_value_get(sda)));
            (void)drv_gpio_value_set(scl, GPIO_PV_HIGH);
        } else {
            std::printf("RESULT stage=line unavailable=1\n");
        }
        if (scl != nullptr) drv_gpio_inst_destroy(&scl);
        if (sda != nullptr) drv_gpio_inst_destroy(&sda);
        (void)drv_fpioa_set_pin_func(kSclPin, IIC1_SCL);
        (void)drv_fpioa_set_pin_func(kSdaPin, IIC1_SDA);
    }

    drv_i2c_inst_t* bus = nullptr;
    const int rc = drv_i2c_inst_create(1, frequency, 100, kSclPin, kSdaPin, &bus);
    std::printf("STEP i2c_open rc=%d bus=%p\n", rc, static_cast<void*>(bus));
    if (rc != 0 || bus == nullptr) {
        std::printf("RESULT stage=failed_i2c_open\n");
        return 1;
    }

    /* 复用与空闲电平：I2C 空闲时 SCL/SDA 必须被上拉为高电平。
     * 若两者读到 0，说明上拉所在的那一侧（模块 1.8V）没有供电。 */
    {
        fpioa_func_t scl_func{}, sda_func{};
        (void)drv_fpioa_get_pin_func(kSclPin, &scl_func);
        (void)drv_fpioa_get_pin_func(kSdaPin, &sda_func);
        std::printf("RESULT stage=fpioa scl_pin=%d scl_func=%d sda_pin=%d sda_func=%d iic1_scl=%d iic1_sda=%d\n",
                    kSclPin, static_cast<int>(scl_func), kSdaPin, static_cast<int>(sda_func),
                    static_cast<int>(IIC1_SCL), static_cast<int>(IIC1_SDA));
    }

    scan(bus);
    probe_sensor(bus, "initial");
    for (int cycle = 0; cycle < cycles; ++cycle) {
        std::printf("INFO cycle=%d\n", cycle);
        soft_reset(bus);
        probe_sensor(bus, "after_reset");
    }

    drv_i2c_inst_destroy(&bus);

    /* 1 号总线没有应答时，再确认一次不是"总线号/引脚组合"的问题：
     * 用同样的引脚、10 kHz（更慢、更抗信号完整性）重扫一次。 */
    drv_i2c_inst_t* slow = nullptr;
    if (drv_i2c_inst_create(1, 10000, 200, kSclPin, kSdaPin, &slow) == 0 && slow != nullptr) {
        std::printf("INFO retry freq=10000\n");
        scan(slow);
        probe_sensor(slow, "slow_bus");
        drv_i2c_inst_destroy(&slow);
    } else {
        std::printf("RESULT stage=slow_bus open_failed=1\n");
    }

    /* 另一个连接器（FPC2）在文档里走 I2C2 / GPIO11-12：如果有设备应答，
     * 说明模组插在了另一个座子上，而不是"传感器坏了"。 */
    struct Candidate {
        int scl, sda;
        const char* name;
    };
    const Candidate candidates[] = {{34, 35, "i2c1_gpio34_35"}, {11, 12, "i2c2_gpio11_12"}};
    for (const auto& candidate : candidates) {
        for (int bus_id = 1; bus_id <= 3; ++bus_id) {
            drv_i2c_inst_t* other = nullptr;
            if (drv_i2c_inst_create(bus_id, 100000, 100, static_cast<uint8_t>(candidate.scl),
                                    static_cast<uint8_t>(candidate.sda), &other) != 0
                || other == nullptr)
                continue;
            /* 只探已知的两个候选地址，避免 112 个地址 × 超时把时间用光。 */
            int found = 0;
            int first = -1;
            for (const std::uint16_t address : {std::uint16_t{0x30}, std::uint16_t{0x36}}) {
                std::uint8_t value = 0;
                if (read8(other, address, 0x3107, value) == 0) {
                    if (first < 0) first = address;
                    ++found;
                }
            }
            std::printf("RESULT stage=cross_scan bus=%d pins=%s found=%d first=0x%02x\n", bus_id,
                        candidate.name, found, first < 0 ? 0 : first);
            if (first >= 0) {
                std::uint16_t id = 0;
                const long rc = read16(other, static_cast<std::uint16_t>(first), kChipIdRegister, id);
                std::printf("RESULT stage=cross_id bus=%d addr=0x%02x rc=%ld id=0x%04x\n", bus_id,
                            first, rc, id);
            }
            drv_i2c_inst_destroy(&other);
        }
    }

    std::printf("RESULT stage=done\n");
    return 0;
}
