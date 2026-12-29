#pragma once

#include <cmath>
#include <cstdint>
#include <driver/gpio.h>
#include <driver/i2c_master.h>
#include <esp_log.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include "bio_robot_core.hpp"

namespace bio_robot {

// GY-BMI160 零依赖 I2C 驱动（适配 ESP-IDF 5.3+ 原生 i2c_master，支持共享 I2C 总线）
// 优化：支持外部共享总线句柄（owns_bus_ 防误删）、设备级独立时钟、软复位哑读锁 I2C
class Bmi160ImuProvider : public IImuProvider {
public:
    ~Bmi160ImuProvider() override {
        Cleanup();
    }

    // 【推荐】共享 I2C 总线初始化入口：与胸口 VL53L5X V2 共用同一个 bus_handle
    // 注：ESP-IDF i2c_master 支持同总线不同设备独立速率，BMI160 默认保持 100kHz 抗干扰
    bool InitWithSharedBus(i2c_master_bus_handle_t shared_bus, uint32_t scl_hz = 100000) {
        Cleanup();
        if (shared_bus == nullptr) {
            ESP_LOGW(kTag, "Shared I2C bus handle is null, BMI160 disabled");
            return false;
        }

        bus_ = shared_bus;
        owns_bus_ = false;
        if (!ProbeAndConfigure(scl_hz)) {
            Cleanup();
            return false;
        }

        ESP_LOGI(kTag, "BMI160 ready on shared I2C 0x%02X (%luHz)",
                 detected_addr_, static_cast<unsigned long>(scl_hz));
        return true;
    }

    // 【兼容保留】独立总线初始化入口（自行创建并管理 I2C 总线生命周期）
    bool Init(gpio_num_t sda_pin, gpio_num_t scl_pin,
              i2c_port_num_t port = I2C_NUM_0, uint32_t scl_hz = 100000) {
        Cleanup();
        if (sda_pin == GPIO_NUM_NC || scl_pin == GPIO_NUM_NC || sda_pin == scl_pin) {
            ESP_LOGI(kTag, "BMI160 disabled by pin config");
            return false;
        }

        // 先复位引脚复用状态（如清除 GPIO 39 的 MTCK JTAG 默认功能）
        gpio_reset_pin(sda_pin);
        gpio_reset_pin(scl_pin);

        i2c_master_bus_config_t bus_cfg = {};
        bus_cfg.i2c_port = port;
        bus_cfg.sda_io_num = sda_pin;
        bus_cfg.scl_io_num = scl_pin;
        bus_cfg.clk_source = I2C_CLK_SRC_DEFAULT;
        bus_cfg.glitch_ignore_cnt = 7;
        bus_cfg.flags.enable_internal_pullup = true;

        if (i2c_new_master_bus(&bus_cfg, &bus_) != ESP_OK) {
            ESP_LOGW(kTag, "I2C bus init failed on SDA=%d SCL=%d", sda_pin, scl_pin);
            Cleanup();
            return false;
        }
        owns_bus_ = true;

        if (!ProbeAndConfigure(scl_hz)) {
            Cleanup();
            return false;
        }

        ESP_LOGI(kTag, "BMI160 ready at I2C 0x%02X (SDA=%d, SCL=%d, %luHz)",
                 detected_addr_, sda_pin, scl_pin, static_cast<unsigned long>(scl_hz));
        return true;
    }

    bool IsReady() const { return ready_; }
    uint16_t GetAddress() const { return detected_addr_; }

    ImuGesture PollGesture(int64_t now_ms) override {
        if (!ready_) return ImuGesture::NONE;

        // 一次连读 12 字节：0x0C~0x11 为陀螺仪 XYZ，0x12~0x17 为加速度 XYZ
        uint8_t raw[12] = {};
        if (!ReadRegs(0x0C, raw, sizeof(raw))) {
            return ImuGesture::NONE;
        }

        auto to_i16 = [](uint8_t lo, uint8_t hi) -> int16_t {
            return static_cast<int16_t>((static_cast<uint16_t>(hi) << 8) | lo);
        };

        const float gx = static_cast<float>(to_i16(raw[0],  raw[1]))  / 65.6f;
        const float gy = static_cast<float>(to_i16(raw[2],  raw[3]))  / 65.6f;
        const float gz = static_cast<float>(to_i16(raw[4],  raw[5]))  / 65.6f;
        const float ax = static_cast<float>(to_i16(raw[6],  raw[7]))  / 8192.0f;
        const float ay = static_cast<float>(to_i16(raw[8],  raw[9]))  / 8192.0f;
        const float az = static_cast<float>(to_i16(raw[10], raw[11])) / 8192.0f;

        // 低通滤波估计重力分量，剥离出瞬态动态加速度
        if (!lp_inited_) {
            lp_ax_ = ax; lp_ay_ = ay; lp_az_ = az;
            lp_inited_ = true;
            return ImuGesture::NONE;
        }
        constexpr float kAlpha = 0.15f;
        lp_ax_ += (ax - lp_ax_) * kAlpha;
        lp_ay_ += (ay - lp_ay_) * kAlpha;
        lp_az_ += (az - lp_az_) * kAlpha;

        const float dyn_x = ax - lp_ax_;
        const float dyn_y = ay - lp_ay_;
        const float dyn_z = az - lp_az_;
        const float acc_mag  = sqrtf(ax * ax + ay * ay + az * az);
        const float gyro_mag = sqrtf(gx * gx + gy * gy + gz * gz);

        // 1. 侧翻倒地检测（需水平安装模块，倾斜超 ~65° 且持续 1.2 秒）
        if (fabsf(lp_az_) < 0.42f && acc_mag > 0.72f && acc_mag < 1.28f) {
            if (tip_start_ms_ == 0) tip_start_ms_ = now_ms;
            if ((now_ms - tip_start_ms_) >= 1200 && now_ms >= tip_cooldown_ms_) {
                tip_cooldown_ms_ = now_ms + 3000;
                return ImuGesture::TIP_OVER;
            }
        } else {
            tip_start_ms_ = 0;
        }

        if (now_ms < gesture_cooldown_ms_) {
            return ImuGesture::NONE;
        }

        // 2. 剧烈摇晃晕眩检测（1.2 秒内累计 4 次高幅冲击或高速甩动）
        const bool shake_peak = (fabsf(dyn_x) > 1.25f || fabsf(dyn_y) > 1.25f || gyro_mag > 280.0f);
        if (shake_peak && (now_ms - last_shake_peak_ms_) > 120) {
            if ((now_ms - shake_window_ms_) > 1200) {
                shake_window_ms_ = now_ms;
                shake_count_ = 0;
            }
            last_shake_peak_ms_ = now_ms;
            shake_count_++;
            if (shake_count_ >= 4) {
                shake_count_ = 0;
                gesture_cooldown_ms_ = now_ms + 3500;
                return ImuGesture::SHAKE_DIZZY;
            }
        }

        // 3. 悬空抱起检测（Z 轴失重/超重波动 + 伴随机身姿态转动）
        if (fabsf(dyn_z) > 0.32f && gyro_mag > 65.0f && fabsf(lp_az_) > 0.45f) {
            if (pickup_hits_ == 0) pickup_window_ms_ = now_ms;
            pickup_hits_++;
            if (pickup_hits_ >= 3 && (now_ms - pickup_window_ms_) <= 400) {
                pickup_hits_ = 0;
                gesture_cooldown_ms_ = now_ms + 3000;
                return ImuGesture::PICK_UP;
            }
        } else if (pickup_hits_ > 0 && (now_ms - pickup_window_ms_) > 450) {
            pickup_hits_ = 0;
        }

        // 4. 轻敲桌面唤醒（机身水平静止，仅 Z 轴出现干脆的短促敲击尖峰）
        if (fabsf(lp_az_) > 0.90f && gyro_mag < 35.0f &&
            fabsf(dyn_z) > 0.28f && fabsf(dyn_x) < 0.25f && fabsf(dyn_y) < 0.25f) {
            gesture_cooldown_ms_ = now_ms + 1500;
            return ImuGesture::DESK_TAP;
        }

        return ImuGesture::NONE;
    }

private:
    static constexpr const char* kTag = "BMI160";

    bool ProbeAndConfigure(uint32_t scl_hz) {
        // 自动探测 0x68 (SA0=GND) 与 0x69 (SA0=VCC)
        uint16_t found_addr = 0;
        const uint16_t candidates[2] = {0x68, 0x69};
        for (uint16_t addr : candidates) {
            if (i2c_master_probe(bus_, addr, 50) == ESP_OK) {
                found_addr = addr;
                break;
            }
        }
        if (found_addr == 0) {
            ESP_LOGW(kTag, "BMI160 not detected on I2C (0x68/0x69), IMU disabled");
            return false;
        }

        i2c_device_config_t dev_cfg = {};
        dev_cfg.dev_addr_length = I2C_ADDR_BIT_LEN_7;
        dev_cfg.device_address = found_addr;
        dev_cfg.scl_speed_hz = scl_hz;
        if (i2c_master_bus_add_device(bus_, &dev_cfg, &dev_) != ESP_OK) {
            ESP_LOGE(kTag, "BMI160 add device failed");
            return false;
        }

        uint8_t chip_id = 0;
        if (!ReadRegs(0x00, &chip_id, 1) || chip_id != 0xD1) {
            ESP_LOGW(kTag, "Unexpected BMI160 CHIP_ID=0x%02X (expect 0xD1)", chip_id);
            return false;
        }

        // 软复位后哑读 0x7F 锁定 I2C，并切入加速度计(±4g, 100Hz)与陀螺仪(±500dps, 100Hz)正常模式
        if (!WriteReg(0x7E, 0xB6)) {  // Soft Reset
            return false;
        }
        vTaskDelay(pdMS_TO_TICKS(50));

        uint8_t dummy = 0;
        ReadRegs(0x7F, &dummy, 1);

        bool cfg_ok = true;
        cfg_ok = cfg_ok && WriteReg(0x7E, 0x11);  // ACC Normal Mode
        vTaskDelay(pdMS_TO_TICKS(10));
        cfg_ok = cfg_ok && WriteReg(0x7E, 0x15);  // GYR Normal Mode
        vTaskDelay(pdMS_TO_TICKS(80));

        cfg_ok = cfg_ok && WriteReg(0x40, 0x28);  // ACC_CONF: 100Hz, normal filter
        cfg_ok = cfg_ok && WriteReg(0x41, 0x05);  // ACC_RANGE: ±4g (8192 LSB/g)
        cfg_ok = cfg_ok && WriteReg(0x42, 0x28);  // GYR_CONF: 100Hz, normal filter
        cfg_ok = cfg_ok && WriteReg(0x43, 0x02);  // GYR_RANGE: ±500 dps (65.6 LSB/dps)
        if (!cfg_ok) {
            ESP_LOGE(kTag, "BMI160 register config failed");
            return false;
        }

        detected_addr_ = found_addr;
        ready_ = true;
        return true;
    }

    void Cleanup() {
        ready_ = false;
        lp_inited_ = false;
        detected_addr_ = 0;
        if (dev_) {
            i2c_master_bus_rm_device(dev_);
            dev_ = nullptr;
        }
        if (owns_bus_ && bus_) {
            i2c_del_master_bus(bus_);
        }
        bus_ = nullptr;
        owns_bus_ = false;
    }

    bool WriteReg(uint8_t reg, uint8_t val) {
        uint8_t buf[2] = {reg, val};
        return i2c_master_transmit(dev_, buf, sizeof(buf), 50) == ESP_OK;
    }

    bool ReadRegs(uint8_t reg, uint8_t* out, size_t len) {
        return i2c_master_transmit_receive(dev_, &reg, 1, out, len, 50) == ESP_OK;
    }

    i2c_master_bus_handle_t bus_ = nullptr;
    i2c_master_dev_handle_t dev_ = nullptr;
    bool     owns_bus_      = false;
    bool     ready_         = false;
    uint16_t detected_addr_ = 0;

    bool  lp_inited_ = false;
    float lp_ax_ = 0.0f;
    float lp_ay_ = 0.0f;
    float lp_az_ = 1.0f;

    int64_t tip_start_ms_        = 0;
    int64_t tip_cooldown_ms_     = 0;
    int64_t gesture_cooldown_ms_ = 0;
    int64_t shake_window_ms_     = 0;
    int64_t last_shake_peak_ms_  = 0;
    int     shake_count_         = 0;
    int64_t pickup_window_ms_    = 0;
    int     pickup_hits_         = 0;
};

}  // namespace bio_robot
