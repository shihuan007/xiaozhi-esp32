#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <memory>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/i2c_master.h"
#include "esp_log.h"
#include "esp_timer.h"

#include "bio_robot_core.hpp"
#include "vl53l5cx/vl53l5cx_api.h"

class Vl53l5cxVisionProvider : public IVisionProvider {
public:
    struct TunableParams {
        int hand_min_mm       = 105;  // 凑近停止下限（到 10.5cm 软停蹭手）
        int hand_max_mm       = 420;  // 伸手有效吸引上限
        int hand_drop_mm      = 70;   // 较背景骤减 >70mm 判定为动态伸手
        int obstacle_stop_mm  = 175;  // 静止障碍触发避障距离
        int obstacle_panic_mm = 125;  // 极近障碍触发后退掉头距离
        int confirm_frames    = 3;    // 连续 3 帧 (~200ms) 消抖防抽搐
        bool mask_bottom_row  = true; // 屏蔽第 4 行（防 10cm 胸口高度照到桌面）
        bool flip_horizontal  = false;// 左右反向时置 true
    };

    Vl53l5cxVisionProvider() = default;
    ~Vl53l5cxVisionProvider() override { Deinit(); }

    bool InitWithSharedBus(i2c_master_bus_handle_t shared_bus,
                           uint8_t i2c_addr_7bit = 0x29,
                           uint32_t scl_hz = 400000,
                           const TunableParams& params = TunableParams{}) {
        Deinit();
        if (!shared_bus) return false;
        params_ = params;

        i2c_device_config_t dev_cfg = {};
        dev_cfg.dev_addr_length = I2C_ADDR_BIT_LEN_7;
        dev_cfg.device_address = i2c_addr_7bit;
        dev_cfg.scl_speed_hz = scl_hz;

        if (i2c_master_bus_add_device(shared_bus, &dev_cfg, &dev_handle_) != ESP_OK) {
            ESP_LOGW(TAG, "Failed to attach VL53L5CX (0x%02X) to shared I2C", i2c_addr_7bit);
            return false;
        }

        // 结构体放堆上，绝不放栈上
        dev_ = std::make_unique<VL53L5CX_Configuration>();
        results_ = std::make_unique<VL53L5CX_ResultsData>();
        dev_->platform.address = (uint16_t)(i2c_addr_7bit << 1);
        dev_->platform.i2c_dev = dev_handle_;

        uint8_t is_alive = 0;
        uint8_t status = vl53l5cx_is_alive(dev_.get(), &is_alive);
        if (status != 0 || !is_alive) {
            ESP_LOGW(TAG, "VL53L5CX not detected at 0x%02X (status=%u, alive=%u) -> offline fallback",
                     i2c_addr_7bit, status, is_alive);
            Deinit();
            return false;
        }

        ESP_LOGI(TAG, "VL53L5CX alive at 0x%02X, downloading 84KB ULD firmware...", i2c_addr_7bit);
        status = vl53l5cx_init(dev_.get());
        if (status != 0) {
            ESP_LOGE(TAG, "vl53l5cx_init failed (status=%u)", status);
            Deinit();
            return false;
        }

        vl53l5cx_set_resolution(dev_.get(), VL53L5CX_RESOLUTION_4X4);
        vl53l5cx_set_ranging_frequency_hz(dev_.get(), 15);
        vl53l5cx_set_ranging_mode(dev_.get(), VL53L5CX_RANGING_MODE_CONTINUOUS);
        status = vl53l5cx_start_ranging(dev_.get());
        if (status != 0) {
            ESP_LOGE(TAG, "vl53l5cx_start_ranging failed (status=%u)", status);
            Deinit();
            return false;
        }

        online_ = true;
        running_ = true;
        xTaskCreatePinnedToCore(TaskEntry, "tof_vl53l5cx", 8192, this, 3, &task_handle_, 0);
        ESP_LOGI(TAG, "VL53L5CX 4x4@15Hz started successfully!");
        return true;
    }

    void Deinit() {
        running_ = false;
        if (task_handle_) {
            vTaskDelay(pdMS_TO_TICKS(100));
            task_handle_ = nullptr;
        }
        if (online_ && dev_) {
            vl53l5cx_stop_ranging(dev_.get());
        }
        online_ = false;
        dev_.reset();
        results_.reset();
        if (dev_handle_) {
            i2c_master_bus_rm_device(dev_handle_);
            dev_handle_ = nullptr;
        }
    }

    bool IsOnline() const override { return online_; }

    bool GetLatestSnapshot(VisionSnapshot& out) override {
        if (!online_) return false;
        portENTER_CRITICAL(&mux_);
        out = latest_;
        portEXIT_CRITICAL(&mux_);
        return out.valid;
    }

    void SetDebugPrint(bool enable) { debug_print_ = enable; }

private:
    static constexpr const char* TAG = "VL53L5CX";

    i2c_master_dev_handle_t dev_handle_ = nullptr;
    std::unique_ptr<VL53L5CX_Configuration> dev_;
    std::unique_ptr<VL53L5CX_ResultsData> results_;
    TaskHandle_t task_handle_ = nullptr;
    portMUX_TYPE mux_ = portMUX_INITIALIZER_UNLOCKED;

    TunableParams params_;
    VisionSnapshot latest_{};
    bool online_ = false;
    volatile bool running_ = false;
    bool debug_print_ = false;

    float col_bg_[4] = {1200.0f, 1200.0f, 1200.0f, 1200.0f};
    bool bg_inited_ = false;
    int hand_lock_frames_ = 0;
    int hand_lost_frames_ = 0;
    int obs_frames_ = 0;
    bool hand_locked_ = false;

    static void TaskEntry(void* arg) {
        static_cast<Vl53l5cxVisionProvider*>(arg)->PollLoop();
        vTaskDelete(nullptr);
    }

    void PollLoop() {
        uint32_t frame_cnt = 0;
        while (running_) {
            uint8_t ready = 0;
            if (vl53l5cx_check_data_ready(dev_.get(), &ready) == 0 && ready) {
                if (vl53l5cx_get_ranging_data(dev_.get(), results_.get()) == 0) {
                    ProcessFrame4x4(++frame_cnt);
                }
            }
            vTaskDelay(pdMS_TO_TICKS(50));
        }
    }

    void ProcessFrame4x4(uint32_t frame_cnt) {
        constexpr int kInvalidDist = 2500;
        int col_min[4] = {kInvalidDist, kInvalidDist, kInvalidDist, kInvalidDist};
        const int max_row = params_.mask_bottom_row ? 3 : 4;

        for (int r = 0; r < max_row; ++r) {
            for (int c = 0; c < 4; ++c) {
                int idx = r * 4 + c;
                uint8_t nb = results_->nb_target_detected[idx];
                uint8_t st = results_->target_status[idx];
                int d = results_->distance_mm[idx];
                if (nb > 0 && (st == 5 || st == 9 || st == 6) && d > 20 && d < 2000) {
                    int col = params_.flip_horizontal ? (3 - c) : c;
                    if (d < col_min[col]) col_min[col] = d;
                }
            }
        }

        if (!bg_inited_) {
            for (int c = 0; c < 4; ++c) col_bg_[c] = (float)col_min[c];
            bg_inited_ = true;
        } else if (!hand_locked_) {
            for (int c = 0; c < 4; ++c) {
                col_bg_[c] = col_bg_[c] * 0.94f + (float)col_min[c] * 0.06f;
            }
        }

        int drop_cols = 0;
        int near_cols = 0;
        int min_dist = kInvalidDist;
        float weighted_x = 0.0f;
        float weight_sum = 0.0f;
        static constexpr float kColX[4] = {-0.75f, -0.25f, 0.25f, 0.75f};

        for (int c = 0; c < 4; ++c) {
            if (col_min[c] < min_dist) min_dist = col_min[c];
            if (col_min[c] < params_.obstacle_stop_mm + 45) near_cols++;

            bool is_hand_col = false;
            if (col_min[c] >= 60 && col_min[c] <= params_.hand_max_mm) {
                if (hand_locked_) {
                    is_hand_col = true;
                } else if ((col_bg_[c] - (float)col_min[c]) >= (float)params_.hand_drop_mm) {
                    is_hand_col = true;
                }
            }
            if (is_hand_col) {
                drop_cols++;
                float w = 1000.0f / (float)std::max(col_min[c], 60);
                weighted_x += kColX[c] * w;
                weight_sum += w;
            }
        }

        bool hand_candidate = (drop_cols >= 1 && drop_cols <= 2 && min_dist <= params_.hand_max_mm);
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

        bool obs_candidate = (!hand_locked_) &&
                             ((min_dist <= params_.obstacle_stop_mm) ||
                              (near_cols >= 3 && min_dist <= params_.obstacle_stop_mm + 45));
        if (obs_candidate) {
            if (obs_frames_ < 10) obs_frames_++;
        } else {
            obs_frames_ = 0;
        }

        int left_clearance  = (col_min[0] + col_min[1]) / 2;
        int right_clearance = (col_min[2] + col_min[3]) / 2;

        VisionSnapshot snap{};
        snap.valid = true;
        snap.timestamp_ms = (uint32_t)(esp_timer_get_time() / 1000ULL);
        snap.min_dist_mm = min_dist;
        snap.left_dist_mm = left_clearance;
        snap.right_dist_mm = right_clearance;
        snap.target_x = (weight_sum > 0.0f) ? (weighted_x / weight_sum) : 0.0f;
        snap.avoid_dir = (left_clearance >= right_clearance) ? -1 : 1;

        if (hand_locked_) {
            snap.event = (min_dist <= params_.hand_min_mm)
                             ? VisionEventType::HAND_ARRIVED
                             : VisionEventType::HAND_FOLLOW;
        } else if (obs_frames_ >= params_.confirm_frames) {
            snap.event = (min_dist <= params_.obstacle_panic_mm)
                             ? VisionEventType::OBSTACLE_PANIC
                             : VisionEventType::OBSTACLE_AVOID;
        } else {
            snap.event = VisionEventType::NONE;
        }

        portENTER_CRITICAL(&mux_);
        latest_ = snap;
        portEXIT_CRITICAL(&mux_);

        if (debug_print_ && (frame_cnt % 5 == 0)) {
            ESP_LOGI(TAG, "cols=[%4d,%4d,%4d,%4d] min=%d ev=%d x=%.2f",
                     col_min[0], col_min[1], col_min[2], col_min[3],
                     snap.min_dist_mm, (int)snap.event, snap.target_x);
        }
    }
};
