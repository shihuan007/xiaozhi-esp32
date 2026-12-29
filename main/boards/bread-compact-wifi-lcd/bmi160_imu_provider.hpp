#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <memory>
#include <driver/i2c_master.h>
#include <esp_log.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include "bio_robot_core.hpp"

extern "C" {
#include "vl53l5cx/vl53l5cx_api.h"
}

namespace bio_robot {

// 胸口绿色 VL53L5X V2 (VL53L5CX) 多区 ToF 驱动（共享 ESP-IDF v5 i2c_master 总线）
// 特性：堆上分配防栈溢出、8192B 独立轮询任务、4x4@15Hz、屏蔽最底行防桌面反射、离线自动降级
class Vl53l5cxVisionProvider : public IVisionProvider {
public:
    struct TunableParams {
        int  hand_min_mm       = 105;   // 凑近停止距离（<=10.5cm 软停抬头蹭手）
        int  hand_max_mm       = 420;   // 伸手有效吸引上限
        int  hand_drop_mm      = 70;    // 较背景骤减 >70mm 判定为动态伸手
        int  obstacle_stop_mm  = 175;   // 静止障碍触发避障绕行距离
        int  obstacle_panic_mm = 125;   // 极近障碍触发紧急后退避撞距离
        int  confirm_frames    = 3;     // 连续 3 帧 (~200ms) 消抖防误触
        bool mask_bottom_row   = true;  // 屏蔽最底行，防胸口 10cm 高度误照桌面
        bool flip_horizontal   = false; // 实测左右追手反向时改为 true
    };

    Vl53l5cxVisionProvider() = default;
    ~Vl53l5cxVisionProvider() override {
        Cleanup();
    }

    bool InitWithSharedBus(i2c_master_bus_handle_t shared_bus,
                           uint8_t i2c_addr_7bit = 0x29,
                           uint32_t scl_hz = 400000,
                           const TunableParams& params = TunableParams{}) {
        Cleanup();
        if (shared_bus == nullptr) {
            ESP_LOGW(kTag, "Shared I2C bus handle is null, VL53L5CX disabled");
            return false;
        }
        params_ = params;

        // 先轻量探测 0x29：未焊接或接触不良时秒级降级，不拖慢开机
        if (i2c_master_probe(shared_bus, i2c_addr_7bit, 50) != ESP_OK) {
            ESP_LOGW(kTag, "VL53L5CX not detected at I2C 0x%02X -> offline fallback", i2c_addr_7bit);
            return false;
        }

        i2c_device_config_t dev_cfg = {};
        dev_cfg.dev_addr_length = I2C_ADDR_BIT_LEN_7;
        dev_cfg.device_address  = i2c_addr_7bit;
        dev_cfg.scl_speed_hz    = scl_hz;
        if (i2c_master_bus_add_device(shared_bus, &dev_cfg, &dev_handle_) != ESP_OK) {
            ESP_LOGE(kTag, "Failed to attach VL53L5CX (0x%02X) to shared I2C", i2c_addr_7bit);
            Cleanup();
            return false;
        }

        // 大结构体强制放堆上，绝不放栈上
        dev_     = std::make_unique<VL53L5CX_Configuration>();
        results_ = std::make_unique<VL53L5CX_ResultsData>();
        dev_->platform.address = static_cast<uint16_t>(i2c_addr_7bit << 1);
        dev_->platform.i2c_dev = dev_handle_;

        uint8_t is_alive = 0;
        uint8_t status = vl53l5cx_is_alive(dev_.get(), &is_alive);
        if (status != 0 || !is_alive) {
            ESP_LOGW(kTag, "VL53L5CX alive check failed (status=%u, alive=%u)", status, is_alive);
            Cleanup();
            return false;
        }

        ESP_LOGI(kTag, "VL53L5CX alive at 0x%02X, downloading 84KB ULD firmware (%luHz)...",
                 i2c_addr_7bit, static_cast<unsigned long>(scl_hz));
        status = vl53l5cx_init(dev_.get());
        if (status != 0) {
            ESP_LOGE(kTag, "vl53l5cx_init failed (status=%u)", status);
            Cleanup();
            return false;
        }

        vl53l5cx_set_resolution(dev_.get(), VL53L5CX_RESOLUTION_4X4);
        vl53l5cx_set_ranging_frequency_hz(dev_.get(), 15);
        vl53l5cx_set_ranging_mode(dev_.get(), VL53L5CX_RANGING_MODE_CONTINUOUS);
        status = vl53l5cx_start_ranging(dev_.get());
        if (status != 0) {
            ESP_LOGE(kTag, "vl53l5cx_start_ranging failed (status=%u)", status);
            Cleanup();
            return false;
        }

        ready_   = true;
        running_ = true;
        // VL53L5CX ULD 任务栈需 >= 7168 字节，这里分配 8192 防溢出现象
        if (xTaskCreatePinnedToCore(TaskEntry, "tof_vl53l5cx", 8192, this, 3, &task_handle_, 0) != pdPASS) {
            ESP_LOGE(kTag, "Failed to create VL53L5CX polling task");
            Cleanup();
            return false;
        }

        ESP_LOGI(kTag, "VL53L5CX 4x4@15Hz online on shared I2C 0x%02X", i2c_addr_7bit);
        return true;
    }

    bool IsReady() const { return ready_; }
    void SetDebugPrint(bool enable) { debug_print_ = enable; }

    // 供 BioRobotController 50Hz 主循环无阻塞调用 (<5us)
    // 无有效事件时返回 false，自动放行原有头部双红外
    bool PollVision(LookTarget& out_target, VisionGesture& out_gesture, int64_t now_ms) override {
        if (!ready_) {
            out_gesture = VisionGesture::NONE;
            return false;
        }

        Snapshot snap{};
        portENTER_CRITICAL(&mux_);
        snap = latest_;
        portEXIT_CRITICAL(&mux_);

        // 超过 600ms 未刷新或当前无目标/障碍事件 -> 交还双红外处理
        if (!snap.valid || (now_ms - snap.timestamp_ms) > 600 || snap.gesture == VisionGesture::NONE) {
            out_gesture = VisionGesture::NONE;
            return false;
        }

        out_gesture = snap.gesture;
        out_target.dy = 0.0f;
        out_target.active = true;
        out_target.timestamp_ms = snap.timestamp_ms;

        if (snap.gesture == VisionGesture::TOF_OBSTACLE_AVOID ||
            snap.gesture == VisionGesture::TOF_OBSTACLE_PANIC) {
            // 避障事件：dx 传递推荐转向方向 (-1.0 左更空旷, +1.0 右更空旷)
            out_target.dx = static_cast<float>(snap.avoid_dir);
        } else {
            // 跟手事件：dx 传递手掌横向重心 (-1.0 最左 ~ +1.0 最右)
            out_target.dx = snap.target_x;
        }
        return true;
    }

private:
    static constexpr const char* kTag = "VL53L5CX";

    struct Snapshot {
        bool          valid        = false;
        int64_t       timestamp_ms = 0;
        VisionGesture gesture      = VisionGesture::NONE;
        int           min_dist_mm  = 2500;
        float         target_x     = 0.0f;
        int8_t        avoid_dir    = 1;
    };

    void Cleanup() {
        running_ = false;
        // 等待后台轮询任务安全退出，防止释放堆内存时仍在进行 I2C 通信
        for (int i = 0; i < 20 && task_handle_ != nullptr; ++i) {
            vTaskDelay(pdMS_TO_TICKS(20));
        }
        if (ready_ && dev_) {
            vl53l5cx_stop_ranging(dev_.get());
        }
        ready_ = false;
        bg_inited_ = false;
        hand_locked_ = false;
        hand_lock_frames_ = 0;
        hand_lost_frames_ = 0;
        obs_frames_ = 0;
        dev_.reset();
        results_.reset();
        if (dev_handle_) {
            i2c_master_bus_rm_device(dev_handle_);
            dev_handle_ = nullptr;
        }
    }

    static void TaskEntry(void* arg) {
        auto* self = static_cast<Vl53l5cxVisionProvider*>(arg);
        self->PollLoop();
        self->task_handle_ = nullptr;
        vTaskDelete(nullptr);
    }

    void PollLoop() {
        uint32_t frame_cnt = 0;
        while (running_) {
            uint8_t data_ready = 0;
            if (vl53l5cx_check_data_ready(dev_.get(), &data_ready) == 0 && data_ready) {
                if (vl53l5cx_get_ranging_data(dev_.get(), results_.get()) == 0) {
                    ProcessFrame4x4(++frame_cnt);
                }
            }
            vTaskDelay(pdMS_TO_TICKS(50));  // ~15Hz 节拍，给共享总线留出充分空隙给 BMI160
        }
    }

    void ProcessFrame4x4(uint32_t frame_cnt) {
        constexpr int kInvalidDist = 2500;
        int col_min[4] = {kInvalidDist, kInvalidDist, kInvalidDist, kInvalidDist};
        const int max_row = params_.mask_bottom_row ? 3 : 4;

        for (int r = 0; r < max_row; ++r) {
            for (int c = 0; c < 4; ++c) {
                const int idx = r * 4 + c;
                const uint8_t nb = results_->nb_target_detected[idx];
                const uint8_t st = results_->target_status[idx];
                const int d = static_cast<int>(results_->distance_mm[idx]);
                // ST ULD 有效测距状态码: 5 (100% valid), 9 (valid), 6 (marginal/wrap)
                if (nb > 0 && (st == 5 || st == 9 || st == 6) && d > 20 && d < 2000) {
                    const int col = params_.flip_horizontal ? (3 - c) : c;
                    if (d < col_min[col]) col_min[col] = d;
                }
            }
        }

        // 1. 初始化/慢速更新 4 列背景基线（锁定人手期间冻结背景，防手停久被吸收）
        if (!bg_inited_) {
            for (int c = 0; c < 4; ++c) col_bg_[c] = static_cast<float>(col_min[c]);
            bg_inited_ = true;
        } else if (!hand_locked_) {
            for (int c = 0; c < 4; ++c) {
                col_bg_[c] = col_bg_[c] * 0.94f + static_cast<float>(col_min[c]) * 0.06f;
            }
        }

        // 2. 区分“动态伸过来的手”（宽度 1~2 列且深度骤减）与“静止宽大障碍物”
        int drop_cols = 0;
        int near_cols = 0;
        int min_dist  = kInvalidDist;
        float weighted_x = 0.0f;
        float weight_sum = 0.0f;
        static constexpr float kColX[4] = {-0.75f, -0.25f, 0.25f, 0.75f};

        for (int c = 0; c < 4; ++c) {
            if (col_min[c] < min_dist) min_dist = col_min[c];
            if (col_min[c] < params_.obstacle_stop_mm + 45) near_cols++;

            bool is_hand_col = false;
            if (col_min[c] >= 55 && col_min[c] <= params_.hand_max_mm) {
                if (hand_locked_) {
                    is_hand_col = true;
                } else if ((col_bg_[c] - static_cast<float>(col_min[c])) >=
                           static_cast<float>(params_.hand_drop_mm)) {
                    is_hand_col = true;
                }
            }
            if (is_hand_col) {
                drop_cols++;
                const float w = 1000.0f / static_cast<float>(std::max(col_min[c], 55));
                weighted_x += kColX[c] * w;
                weight_sum += w;
            }
        }

        // 3. 消抖状态判定
        const bool hand_candidate = (drop_cols >= 1 && drop_cols <= 2 && min_dist <= params_.hand_max_mm);
        if (hand_candidate) {
            hand_lost_frames_ = 0;
            if (++hand_lock_frames_ >= params_.confirm_frames) {
                hand_locked_ = true;
            }
        } else {
            hand_lock_frames_ = 0;
            if (hand_locked_ && ++hand_lost_frames_ >= 6) {
                hand_locked_ = false;
                hand_lost_frames_ = 0;
            }
        }

        const bool obs_candidate = (!hand_locked_) &&
                                   ((min_dist <= params_.obstacle_stop_mm) ||
                                    (near_cols >= 3 && min_dist <= params_.obstacle_stop_mm + 45));
        if (obs_candidate) {
            if (obs_frames_ < 10) obs_frames_++;
        } else {
            obs_frames_ = 0;
        }

        const int left_clearance  = (col_min[0] + col_min[1]) / 2;
        const int right_clearance = (col_min[2] + col_min[3]) / 2;

        Snapshot snap{};
        snap.valid        = true;
        snap.timestamp_ms = esp_timer_get_time() / 1000LL;
        snap.min_dist_mm  = min_dist;
        snap.target_x     = (weight_sum > 0.0f) ? (weighted_x / weight_sum) : 0.0f;
        snap.avoid_dir    = (left_clearance >= right_clearance) ? -1 : 1;

        if (hand_locked_) {
            snap.gesture = (min_dist <= params_.hand_min_mm)
                               ? VisionGesture::TOF_HAND_ARRIVED
                               : VisionGesture::TOF_HAND_FOLLOW;
        } else if (obs_frames_ >= params_.confirm_frames) {
            snap.gesture = (min_dist <= params_.obstacle_panic_mm)
                               ? VisionGesture::TOF_OBSTACLE_PANIC
                               : VisionGesture::TOF_OBSTACLE_AVOID;
        } else {
            snap.gesture = VisionGesture::NONE;
        }

        portENTER_CRITICAL(&mux_);
        latest_ = snap;
        portEXIT_CRITICAL(&mux_);

        if (debug_print_ && (frame_cnt % 5 == 0)) {
            ESP_LOGI(kTag, "cols=[%4d,%4d,%4d,%4d] min=%d g=%d x=%.2f",
                     col_min[0], col_min[1], col_min[2], col_min[3],
                     snap.min_dist_mm, static_cast<int>(snap.gesture), snap.target_x);
        }
    }

    i2c_master_dev_handle_t dev_handle_ = nullptr;
    std::unique_ptr<VL53L5CX_Configuration> dev_;
    std::unique_ptr<VL53L5CX_ResultsData> results_;
    TaskHandle_t volatile task_handle_ = nullptr;
    portMUX_TYPE mux_ = portMUX_INITIALIZER_UNLOCKED;

    TunableParams params_{};
    Snapshot latest_{};
    bool ready_ = false;
    volatile bool running_ = false;
    bool debug_print_ = false;

    float col_bg_[4] = {1200.0f, 1200.0f, 1200.0f, 1200.0f};
    bool bg_inited_ = false;
    int hand_lock_frames_ = 0;
    int hand_lost_frames_ = 0;
    int obs_frames_ = 0;
    bool hand_locked_ = false;
};

}  // namespace bio_robot
