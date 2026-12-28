#include <esp_timer.h>
#include <esp_heap_caps.h>
#include <esp_random.h>
#include <driver/gpio.h>
#include <driver/ledc.h>
#include <driver/i2c_master.h>
#include <driver/spi_common.h>
#include <esp_log.h>
#include <esp_lcd_panel_vendor.h>
#include <esp_lcd_panel_io.h>
#include <esp_lcd_panel_ops.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/queue.h>
#include <lvgl.h>
#include <atomic>
#include <cmath>
#include <cstring>
#include <string>

#include "wifi_board.h"
#include "codecs/no_audio_codec.h"
#include "display/lcd_display.h"
#include "system_reset.h"
#include "application.h"
#include "button.h"
#include "config.h"
#include "mcp_server.h"
#include "lamp_controller.h"
#include "led/single_led.h"
#include "bio_robot_core.hpp"
#include "bmi160_imu_provider.hpp"

#define TAG "CompactWifiBoardLCD"

// 实拍已验证颜色正常，保持 0 即可
#define MATRIX_SWAP_RGB565             0
// 200x150 画布垂直偏移（像素）：-4 表示顶部留 41px 给状态栏，底部留 49px 给字幕
#define MATRIX_OFFSET_Y                -4
// 画布圆角半径（像素）
#define MATRIX_CORNER_RADIUS           12

// 1 = 开机联网后自动保持常驻聆听不休眠；0 = 恢复默认待机（可通过语音随时切换）
#define KEEP_ALWAYS_LISTENING          1

// 1 = 由本文件接管 6 路舵机的错峰初始化与 MCP 动作，并向 bio_robot 传 GPIO_NUM_NC 避免撞脚
//     (前提：bio_robot_core.cc 的 Init() 遇到 servo_* 为 GPIO_NUM_NC 时需跳过 ledc_channel_config)
// 0 = 退回由 bio_robot_core.cc 原样控制舵机
#define COMPACT_BOARD_TAKEOVER_SERVOS  1

// ==================== 6 路舵机防掉电错峰驱动与动作引擎 ====================
namespace staggered_servo {

constexpr const char*      kTag           = "StaggeredServo";
// 独立使用 LEDC_TIMER_1 与 CHANNEL_1~6，避开屏幕背光常用的 TIMER_0 / CHANNEL_0
constexpr ledc_mode_t      kSpeedMode     = LEDC_LOW_SPEED_MODE;
constexpr ledc_timer_t     kTimer         = LEDC_TIMER_1;
constexpr ledc_timer_bit_t kDutyRes       = LEDC_TIMER_13_BIT;  // 8192 级精度
constexpr uint32_t         kFreqHz        = 50;                 // 50Hz (20ms 周期)
constexpr uint32_t         kMaxDuty       = (1U << 13);         // 8192

// 左右履带通常呈镜像安装：如果喊“前进”时某侧倒转，把对应项取反即可
constexpr bool kLeftTrackInvert           = false;
constexpr bool kRightTrackInvert          = true;

// 履带默认速度（45~65 兼顾扭力与防压降）
constexpr int kTrackCruiseSpeed           = 55;
constexpr int kTrackTurnSpeed             = 50;

enum ServoIndex : int {
    kHeadLr = 0,     // 1号：头部左右摇头 (180°, 35~145)
    kHeadUd,         // 2号：头部上下点头 (180°, 70~110)
    kLeftHand,       // 3号：左手挥臂     (180°, 20~160)
    kRightHand,      // 4号：右手挥臂     (180°, 20~160)
    kLeftGear,       // 5号：左侧履带     (360° 连续旋转)
    kRightGear,      // 6号：右侧履带     (360° 连续旋转)
    kServoCount
};

struct ServoConfig {
    gpio_num_t     gpio;
    ledc_channel_t channel;
    bool           is_360;
    int            min_angle;
    int            max_angle;
    int            init_angle;
};

constexpr ServoConfig kConfigs[kServoCount] = {
    {static_cast<gpio_num_t>(SERVO_HEAD_YAW_GPIO),   LEDC_CHANNEL_1, false, 35, 145, 90},
    {static_cast<gpio_num_t>(SERVO_HEAD_PITCH_GPIO), LEDC_CHANNEL_2, false, 70, 110, 90},
    {static_cast<gpio_num_t>(SERVO_ARM_L_GPIO),      LEDC_CHANNEL_3, false, 20, 160, 90},
    {static_cast<gpio_num_t>(SERVO_ARM_R_GPIO),      LEDC_CHANNEL_4, false, 20, 160, 90},
    {static_cast<gpio_num_t>(SERVO_WHEEL_L_GPIO),    LEDC_CHANNEL_5, true,   0, 180, 90},
    {static_cast<gpio_num_t>(SERVO_WHEEL_R_GPIO),    LEDC_CHANNEL_6, true,   0, 180, 90},
};

enum class CmdKind : uint8_t {
    kAction = 0,
    kSetAngles,
    kMoveChassis,
};

struct ServoCommand {
    CmdKind kind;
    int     arg0;  // action_type / head_lr / direction
    int     arg1;  // head_ud / duration_ms
    int     arg2;  // left_hand
    int     arg3;  // right_hand
};

int               g_current_angles[kServoCount] = {90, 90, 90, 90, 90, 90};
bool              g_attached[kServoCount]       = {false, false, false, false, false, false};
std::atomic<bool> g_ready{false};
std::atomic<bool> g_cancel{false};
QueueHandle_t     g_queue                       = nullptr;

inline int ClampInt(int v, int lo, int hi) {
    return v < lo ? lo : (v > hi ? hi : v);
}

inline uint32_t AngleToDuty(int angle) {
    angle = ClampInt(angle, 0, 180);
    float pulse_us = 500.0f + (static_cast<float>(angle) / 180.0f) * 2000.0f;
    return static_cast<uint32_t>((pulse_us / 20000.0f) * kMaxDuty);
}

void ReleaseServo(int idx) {
    if (idx < 0 || idx >= kServoCount || !g_attached[idx]) return;
    ledc_set_duty(kSpeedMode, kConfigs[idx].channel, 0);
    ledc_update_duty(kSpeedMode, kConfigs[idx].channel);
}

void ReleaseAllServos() {
    for (int i = 0; i < kServoCount; ++i) {
        ReleaseServo(i);
    }
}

bool DelayInterruptible(int total_ms) {
    constexpr int kSliceMs = 20;
    int elapsed = 0;
    while (elapsed < total_ms) {
        if (g_cancel.load()) return false;
        int wait_ms = (total_ms - elapsed > kSliceMs) ? kSliceMs : (total_ms - elapsed);
        vTaskDelay(pdMS_TO_TICKS(wait_ms));
        elapsed += wait_ms;
    }
    return !g_cancel.load();
}

void MoveServo180Smooth(int idx, int target_angle, int step_deg = 4, int step_delay_ms = 18,
                        bool auto_release = true) {
    if (!g_ready.load() || idx < 0 || idx >= kServoCount || !g_attached[idx] || kConfigs[idx].is_360) {
        return;
    }
    const auto& cfg = kConfigs[idx];
    target_angle = ClampInt(target_angle, cfg.min_angle, cfg.max_angle);
    if (step_deg < 1) step_deg = 1;

    int cur = g_current_angles[idx];
    if (cur == target_angle) {
        ledc_set_duty(kSpeedMode, cfg.channel, AngleToDuty(target_angle));
        ledc_update_duty(kSpeedMode, cfg.channel);
        DelayInterruptible(80);
    } else {
        int dir = (target_angle > cur) ? 1 : -1;
        while (cur != target_angle) {
            if (g_cancel.load()) break;
            cur += dir * step_deg;
            if ((dir > 0 && cur > target_angle) || (dir < 0 && cur < target_angle)) {
                cur = target_angle;
            }
            ledc_set_duty(kSpeedMode, cfg.channel, AngleToDuty(cur));
            ledc_update_duty(kSpeedMode, cfg.channel);
            g_current_angles[idx] = cur;
            vTaskDelay(pdMS_TO_TICKS(step_delay_ms));
        }
        DelayInterruptible(60);
    }

    if (auto_release) {
        ReleaseServo(idx);
    }
}

void SetTrack360(int idx, int speed_percent) {
    if (!g_ready.load() || idx < 0 || idx >= kServoCount || !g_attached[idx] || !kConfigs[idx].is_360) {
        return;
    }
    if (speed_percent == 0) {
        ReleaseServo(idx);
        return;
    }
    speed_percent = ClampInt(speed_percent, -100, 100);
    int mapped_angle = 90 + (speed_percent * 90) / 100;
    ledc_set_duty(kSpeedMode, kConfigs[idx].channel, AngleToDuty(mapped_angle));
    ledc_update_duty(kSpeedMode, kConfigs[idx].channel);
}

void DriveTracksSoft(int left_speed, int right_speed, int duration_ms) {
    if (!g_ready.load()) return;

    if (left_speed == 0 && right_speed == 0) {
        SetTrack360(kLeftGear, 0);
        SetTrack360(kRightGear, 0);
        return;
    }

    // 履带启动前先让上半身 4 路舵机卸力，把电流留给双履带
    for (int i = 0; i < 4; ++i) {
        ReleaseServo(i);
    }
    vTaskDelay(pdMS_TO_TICKS(20));

    int l_target = kLeftTrackInvert  ? -left_speed  : left_speed;
    int r_target = kRightTrackInvert ? -right_speed : right_speed;

    // 三段软启动（40% -> 70% -> 100%），左右轮错开 35ms
    constexpr float kRampStages[3] = {0.40f, 0.70f, 1.00f};
    for (float ratio : kRampStages) {
        if (g_cancel.load()) break;
        SetTrack360(kLeftGear, static_cast<int>(l_target * ratio));
        if (!DelayInterruptible(35)) break;
        SetTrack360(kRightGear, static_cast<int>(r_target * ratio));
        if (!DelayInterruptible(45)) break;
    }

    if (!g_cancel.load() && duration_ms > 0) {
        DelayInterruptible(duration_ms);
    }

    // 软减速后停脉冲
    SetTrack360(kLeftGear, l_target / 3);
    vTaskDelay(pdMS_TO_TICKS(25));
    SetTrack360(kRightGear, r_target / 3);
    vTaskDelay(pdMS_TO_TICKS(45));
    SetTrack360(kLeftGear, 0);
    SetTrack360(kRightGear, 0);
}

void ActionCenterAll() {
    SetTrack360(kLeftGear, 0);
    SetTrack360(kRightGear, 0);
    for (int i = 0; i < 4; ++i) {
        if (g_cancel.load()) break;
        MoveServo180Smooth(i, kConfigs[i].init_angle, 4, 18, true);
        DelayInterruptible(80);
    }
}

void ActionNod() {
    for (int i = 0; i < 2; ++i) {
        if (g_cancel.load()) break;
        MoveServo180Smooth(kHeadUd, 108, 4, 16, false);
        if (!DelayInterruptible(60)) break;
        MoveServo180Smooth(kHeadUd, 74, 4, 16, false);
        if (!DelayInterruptible(60)) break;
    }
    MoveServo180Smooth(kHeadUd, 90, 4, 18, true);
}

void ActionShake() {
    for (int i = 0; i < 2; ++i) {
        if (g_cancel.load()) break;
        MoveServo180Smooth(kHeadLr, 55, 5, 16, false);
        if (!DelayInterruptible(60)) break;
        MoveServo180Smooth(kHeadLr, 125, 5, 16, false);
        if (!DelayInterruptible(60)) break;
    }
    MoveServo180Smooth(kHeadLr, 90, 5, 18, true);
}

void ActionWaveSingle(int hand_idx) {
    int high_angle = (hand_idx == kLeftHand) ? 145 : 35;
    int mid_angle  = (hand_idx == kLeftHand) ? 115 : 65;

    for (int i = 0; i < 2; ++i) {
        if (g_cancel.load()) break;
        MoveServo180Smooth(hand_idx, high_angle, 5, 16, false);
        if (!DelayInterruptible(80)) break;
        MoveServo180Smooth(hand_idx, mid_angle, 5, 16, false);
        if (!DelayInterruptible(60)) break;
    }
    MoveServo180Smooth(hand_idx, 90, 5, 18, true);
}

void ActionWaveBothStaggered() {
    for (int i = 0; i < 2; ++i) {
        if (g_cancel.load()) break;
        MoveServo180Smooth(kLeftHand, 145, 5, 15, true);
        if (!DelayInterruptible(40)) break;
        MoveServo180Smooth(kRightHand, 35, 5, 15, true);
        if (!DelayInterruptible(40)) break;
        MoveServo180Smooth(kLeftHand, 105, 5, 15, true);
        if (!DelayInterruptible(40)) break;
        MoveServo180Smooth(kRightHand, 75, 5, 15, true);
        if (!DelayInterruptible(40)) break;
    }
    MoveServo180Smooth(kLeftHand, 90, 5, 18, true);
    DelayInterruptible(40);
    MoveServo180Smooth(kRightHand, 90, 5, 18, true);
}

void ExecuteMoveChassis(int direction, int duration_ms) {
    duration_ms = ClampInt(duration_ms, 300, 4000);
    switch (direction) {
        case 0:
            SetTrack360(kLeftGear, 0);
            SetTrack360(kRightGear, 0);
            break;
        case 1:
            DriveTracksSoft(kTrackCruiseSpeed, kTrackCruiseSpeed, duration_ms);
            break;
        case 2:
            DriveTracksSoft(-kTrackCruiseSpeed, -kTrackCruiseSpeed, duration_ms);
            break;
        case 3:
            DriveTracksSoft(-kTrackTurnSpeed, kTrackTurnSpeed, duration_ms);
            break;
        case 4:
            DriveTracksSoft(kTrackTurnSpeed, -kTrackTurnSpeed, duration_ms);
            break;
        default:
            ESP_LOGW(kTag, "Unknown chassis direction: %d", direction);
            break;
    }
}

void ExecuteAction(int action_type) {
    // 严格对应 self.servo.do_action 描述：
    // 0=全部立正并立即停车, 1=点头, 2=摇头, 3=举左手, 4=举右手,
    // 5=双手欢呼, 6=前进(1.2秒), 7=后退(1.2秒), 8=原地左转(0.6秒), 9=原地右转(0.6秒)
    switch (action_type) {
        case 0:  ActionCenterAll();                                             break;
        case 1:  ActionNod();                                                   break;
        case 2:  ActionShake();                                                 break;
        case 3:  ActionWaveSingle(kLeftHand);                                   break;
        case 4:  ActionWaveSingle(kRightHand);                                  break;
        case 5:  ActionWaveBothStaggered();                                     break;
        case 6:  DriveTracksSoft(kTrackCruiseSpeed, kTrackCruiseSpeed, 1200);   break;
        case 7:  DriveTracksSoft(-kTrackCruiseSpeed, -kTrackCruiseSpeed, 1200); break;
        case 8:  DriveTracksSoft(-kTrackTurnSpeed, kTrackTurnSpeed, 600);       break;
        case 9:  DriveTracksSoft(kTrackTurnSpeed, -kTrackTurnSpeed, 600);       break;
        default: ESP_LOGW(kTag, "Unknown action_type: %d", action_type);        break;
    }
}

void ExecuteCommand(const ServoCommand& cmd) {
    if (!g_ready.load()) return;

    switch (cmd.kind) {
        case CmdKind::kAction:
            ExecuteAction(cmd.arg0);
            break;
        case CmdKind::kSetAngles: {
            // 4 路 180° 舵机逐台错峰转动，每台到位后卸力，避开电流叠加
            const int targets[4] = {cmd.arg0, cmd.arg1, cmd.arg2, cmd.arg3};
            for (int i = 0; i < 4; ++i) {
                if (g_cancel.load()) break;
                MoveServo180Smooth(i, targets[i], 4, 18, true);
                DelayInterruptible(40);
            }
            break;
        }
        case CmdKind::kMoveChassis:
            ExecuteMoveChassis(cmd.arg0, cmd.arg1);
            break;
    }

    ReleaseAllServos();
}

void InitStaggered() {
    ledc_timer_config_t timer_conf = {};
    timer_conf.speed_mode      = kSpeedMode;
    timer_conf.duty_resolution = kDutyRes;
    timer_conf.timer_num       = kTimer;
    timer_conf.freq_hz         = kFreqHz;
    timer_conf.clk_cfg         = LEDC_AUTO_CLK;
    esp_err_t err = ledc_timer_config(&timer_conf);
    if (err != ESP_OK) {
        ESP_LOGE(kTag, "ledc_timer_config failed: %s", esp_err_to_name(err));
        return;
    }

    // 延时 600ms，错开 ESP32-S3 / 屏幕 / Wi-Fi 启动峰值电流
    vTaskDelay(pdMS_TO_TICKS(600));

    for (int i = 0; i < kServoCount; ++i) {
        const auto& cfg = kConfigs[i];
        if (cfg.gpio == GPIO_NUM_NC) continue;

        gpio_reset_pin(cfg.gpio);

        ledc_channel_config_t ch_conf = {};
        ch_conf.gpio_num   = cfg.gpio;
        ch_conf.speed_mode = kSpeedMode;
        ch_conf.channel    = cfg.channel;
        ch_conf.intr_type  = LEDC_INTR_DISABLE;
        ch_conf.timer_sel  = kTimer;
        ch_conf.duty       = cfg.is_360 ? 0 : AngleToDuty(cfg.init_angle);
        ch_conf.hpoint     = 0;

        err = ledc_channel_config(&ch_conf);
        if (err != ESP_OK) {
            ESP_LOGE(kTag, "servo %d (GPIO %d) ledc_channel_config failed: %s",
                     i, static_cast<int>(cfg.gpio), esp_err_to_name(err));
            continue;
        }
        g_attached[i] = true;

        if (!cfg.is_360) {
            g_current_angles[i] = cfg.init_angle;
            // 等单台归中完毕电流回落，再卸力启动下一台
            vTaskDelay(pdMS_TO_TICKS(280));
            ReleaseServo(i);
            vTaskDelay(pdMS_TO_TICKS(40));
        } else {
            // 360° 履带保持 0 占空比，零浪涌初始化
            vTaskDelay(pdMS_TO_TICKS(30));
        }
    }

    g_ready.store(true);
    ESP_LOGI(kTag, "6 路舵机错峰初始化与归中完成");
}

void WorkerTask(void*) {
    InitStaggered();

    ServoCommand cmd;
    while (true) {
        if (xQueueReceive(g_queue, &cmd, portMAX_DELAY) == pdTRUE) {
            g_cancel.store(false);
            if (uxQueueMessagesWaiting(g_queue) > 0) {
                continue;  // 已有更新指令覆盖，跳过过期指令
            }
            ExecuteCommand(cmd);
        }
    }
}

void StartServoSystemTask() {
    if (g_queue == nullptr) {
        g_queue = xQueueCreate(4, sizeof(ServoCommand));
    }
    xTaskCreate(WorkerTask, "servo_action_worker", 4096, nullptr, 4, nullptr);
}

inline bool IsReady() {
    return g_ready.load();
}

bool EnqueueCommand(const ServoCommand& cmd) {
    if (g_queue == nullptr || !g_ready.load()) return false;
    g_cancel.store(true);
    xQueueReset(g_queue);
    return xQueueSend(g_queue, &cmd, 0) == pdTRUE;
}

bool EnqueueAction(int action_type) {
    if (action_type < 0 || action_type > 9) return false;
    return EnqueueCommand(ServoCommand{CmdKind::kAction, action_type, 0, 0, 0});
}

bool EnqueueSetAngles(int head_lr, int head_ud, int left_hand, int right_hand) {
    return EnqueueCommand(ServoCommand{CmdKind::kSetAngles, head_lr, head_ud, left_hand, right_hand});
}

bool EnqueueMoveChassis(int direction, int duration_ms) {
    if (direction < 0 || direction > 4) return false;
    return EnqueueCommand(ServoCommand{CmdKind::kMoveChassis, direction, duration_ms, 0, 0});
}

}  // namespace staggered_servo

// ==================== 100% 原创 200x150 (40x30灯珠) 宽屏发光点阵表情引擎 ====================
namespace matrix_face {

enum Emotion : int {
    kNeutral = 0,
    kHappy,
    kSurprised,
    kThinking,
    kCool,
    kSad,
    kAngry,
    kSleepy,
    kLoving,
    kWinking
};

// 8色发光调色板: 0青蓝, 1暖白, 2樱花粉, 3薄荷绿, 4琥珀金, 5珊瑚红, 6柔紫, 7冰天蓝
constexpr uint8_t kPalette[8][3] = {
    { 65, 215, 255},
    {255, 240, 215},
    {255, 105, 165},
    { 90, 240, 145},
    {255, 195,  55},
    {255,  75,  65},
    {185, 125, 255},
    {135, 235, 255}
};

class DotMatrixEngine {
public:
    static constexpr int kCols   = 40;
    static constexpr int kRows   = 30;
    static constexpr int kCell   = 5;
    static constexpr int kWidth  = kCols * kCell;  // 200px
    static constexpr int kHeight = kRows * kCell;  // 150px
    static constexpr int kCells  = kCols * kRows;  // 1200颗灯珠

    ~DotMatrixEngine() {
        if (fb_) free(fb_);
        if (bloom_) free(bloom_);
    }

    bool Init() {
        fb_ = static_cast<uint16_t*>(
            heap_caps_malloc(kWidth * kHeight * sizeof(uint16_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
        if (!fb_) {
            fb_ = static_cast<uint16_t*>(malloc(kWidth * kHeight * sizeof(uint16_t)));
        }
        bloom_ = static_cast<uint8_t*>(
            heap_caps_malloc(kCells * 3, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
        if (!bloom_) {
            bloom_ = static_cast<uint8_t*>(
                heap_caps_malloc(kCells * 3, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
        }
        if (!bloom_) {
            bloom_ = static_cast<uint8_t*>(malloc(kCells * 3));
        }
        if (!fb_ || !bloom_) {
            ESP_LOGE(TAG, "DotMatrixEngine buffer alloc failed");
            return false;
        }

        PrecomputeMasks();
        memset(grid_, 0, sizeof(grid_));
        memset(fb_, 0, kWidth * kHeight * sizeof(uint16_t));
        next_blink_t_ = 2.6f;
        next_saccade_t_ = 1.8f;
        return true;
    }

    uint16_t* Framebuffer() const { return fb_; }

    void StepAndRender(float dt, Emotion emotion, DeviceState state, float gaze_hint_x, int theme_color_idx) {
        if (!fb_ || !bloom_) return;
        if (dt < 0.001f) dt = 0.001f;
        if (dt > 0.12f) dt = 0.12f;
        time_s_ += dt;

        UpdateMotion(dt, emotion, state, gaze_hint_x);
        memset(grid_, 0, sizeof(grid_));

        uint8_t eye_color = PickEyeColor(emotion, state, theme_color_idx);
        DrawExpression(emotion, state, eye_color);
        DrawStateOverlay(emotion, state, eye_color);
        RenderGlowFrame();
    }

private:
    static inline float ClampF(float v, float lo, float hi) {
        return v < lo ? lo : (v > hi ? hi : v);
    }

    static inline uint16_t PackRgb565(uint8_t r, uint8_t g, uint8_t b) {
        uint16_t c = static_cast<uint16_t>(((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3));
#if MATRIX_SWAP_RGB565
        c = static_cast<uint16_t>((c >> 8) | (c << 8));
#endif
        return c;
    }

    static float Rand01() {
        return static_cast<float>(esp_random() & 0xFFFF) / 65535.0f;
    }

    void PrecomputeMasks() {
        for (int val = 0; val < 256; ++val) {
            int lvl = val & 31;
            int cid = val >> 5;
            float b = static_cast<float>(lvl) / 31.0f;
            color_lut_[val][0] = static_cast<uint8_t>(kPalette[cid][0] * b + 0.5f);
            color_lut_[val][1] = static_cast<uint8_t>(kPalette[cid][1] * b + 0.5f);
            color_lut_[val][2] = static_cast<uint8_t>(kPalette[cid][2] * b + 0.5f);
            bright_lut_[val]   = static_cast<uint8_t>(b * 255.0f + 0.5f);
            hot_lut_[val]      = static_cast<uint16_t>(b * b * 0.42f * 256.0f + 0.5f);
        }

        const float center = (kCell - 1) * 0.5f;
        for (int sy = 0; sy < kCell; ++sy) {
            for (int sx = 0; sx < kCell; ++sx) {
                float dx = sx - center;
                float dy = sy - center;
                float dist = sqrtf(dx * dx + dy * dy);

                float dot_f   = ClampF((2.25f - dist) / 0.85f, 0.0f, 1.0f);
                float core_f  = ClampF((1.15f - dist) / 0.80f, 0.0f, 1.0f);
                float unlit_f = ClampF((1.65f - dist) / 0.85f, 0.0f, 1.0f);
                float halo_f  = 0.80f * (1.0f - 0.55f * dot_f);

                dot_w_[sy][sx]   = static_cast<uint16_t>(dot_f * 256.0f + 0.5f);
                core_w_[sy][sx]  = static_cast<uint16_t>(core_f * 256.0f + 0.5f);
                unlit_w_[sy][sx] = static_cast<uint16_t>(unlit_f * 256.0f + 0.5f);
                halo_w_[sy][sx]  = static_cast<uint16_t>(halo_f * 256.0f + 0.5f);

                uint8_t ur = static_cast<uint8_t>(16 * unlit_f);
                uint8_t ug = static_cast<uint8_t>(18 * unlit_f);
                uint8_t ub = static_cast<uint8_t>(22 * unlit_f);
                unlit_tile_[sy][sx] = PackRgb565(ur, ug, ub);
            }
        }
    }

    void PlotCell(int x, int y, uint8_t color_idx, float intensity) {
        if (x < 0 || x >= kCols || y < 0 || y >= kRows) return;
        if (intensity <= 0.01f) return;
        int lvl = static_cast<int>(ClampF(intensity, 0.0f, 1.0f) * 31.0f + 0.5f);
        if (lvl <= 0) return;
        if (lvl > 31) lvl = 31;
        uint8_t& dst = grid_[y * kCols + x];
        if (lvl >= (dst & 31)) {
            dst = static_cast<uint8_t>(((color_idx & 7) << 5) | lvl);
        }
    }

    static float SdRoundBox(float px, float py, float hw, float hh, float r) {
        float qx = fabsf(px) - (hw - r);
        float qy = fabsf(py) - (hh - r);
        float ox = qx > 0.0f ? qx : 0.0f;
        float oy = qy > 0.0f ? qy : 0.0f;
        float inside = (qx > qy ? qx : qy);
        if (inside > 0.0f) inside = 0.0f;
        return sqrtf(ox * ox + oy * oy) + inside - r;
    }

    void DrawStyledEye(float cx, float cy, float hw, float hh, float radius,
                       float lid_cut_y, float lid_slope, uint8_t color_idx, float gain) {
        float r = fminf(radius, fminf(hw, hh));
        if (r < 0.0f) r = 0.0f;

        int x0 = static_cast<int>(floorf(cx - hw - 2.0f));
        int x1 = static_cast<int>(ceilf(cx + hw + 2.0f));
        int y0 = static_cast<int>(floorf(cy - hh - 2.0f));
        int y1 = static_cast<int>(ceilf(cy + hh + 2.0f));

        for (int y = y0; y <= y1; ++y) {
            for (int x = x0; x <= x1; ++x) {
                float px = static_cast<float>(x) - cx;
                float py = static_cast<float>(y) - cy;
                float d = SdRoundBox(px, py, hw, hh, r);
                if (lid_cut_y > -20.0f) {
                    float d_lid = (lid_cut_y + lid_slope * px) - py;
                    if (d_lid > d) d = d_lid;
                }
                float cov = ClampF(0.85f - d, 0.0f, 1.0f);
                if (cov > 0.02f) {
                    float shade = 0.88f + 0.12f * ClampF(-py / (hh + 1.0f), 0.0f, 1.0f);
                    PlotCell(x, y, color_idx, cov * gain * shade);
                }
            }
        }
    }

    void DrawHappyArcEye(float cx, float cy, float span_x, float arch_h, float thickness, uint8_t color_idx, float gain) {
        int x0 = static_cast<int>(floorf(cx - span_x - 2.0f));
        int x1 = static_cast<int>(ceilf(cx + span_x + 2.0f));
        int y0 = static_cast<int>(floorf(cy - arch_h - 3.0f));
        int y1 = static_cast<int>(ceilf(cy + 4.0f));
        float inv_span = 1.0f / span_x;

        for (int y = y0; y <= y1; ++y) {
            for (int x = x0; x <= x1; ++x) {
                float dx = static_cast<float>(x) - cx;
                float nx = ClampF(dx * inv_span, -1.0f, 1.0f);
                float curve_x = cx + nx * span_x;
                float curve_y = cy - arch_h * (1.0f - nx * nx);
                float dist = sqrtf((x - curve_x) * (x - curve_x) + (y - curve_y) * (y - curve_y));
                float cov = ClampF(thickness + 0.55f - dist, 0.0f, 1.0f);
                if (cov > 0.02f) {
                    PlotCell(x, y, color_idx, cov * gain);
                }
            }
        }
    }

    void DrawRingEye(float cx, float cy, float outer_r, float ring_thick, uint8_t color_idx, float gain) {
        int r_lim = static_cast<int>(ceilf(outer_r + 2.0f));
        int icx = static_cast<int>(cx + 0.5f);
        int icy = static_cast<int>(cy + 0.5f);
        for (int y = icy - r_lim; y <= icy + r_lim; ++y) {
            for (int x = icx - r_lim; x <= icx + r_lim; ++x) {
                float dx = x - cx;
                float dy = y - cy;
                float dist = sqrtf(dx * dx + dy * dy);
                float d_ring = fabsf(dist - (outer_r - ring_thick * 0.5f)) - ring_thick * 0.5f;
                float cov = ClampF(0.75f - d_ring, 0.0f, 1.0f);
                float d_pupil = dist - 1.2f;
                float cov_p = ClampF(0.75f - d_pupil, 0.0f, 1.0f) * 0.85f;
                float m = cov > cov_p ? cov : cov_p;
                if (m > 0.02f) {
                    PlotCell(x, y, color_idx, m * gain);
                }
            }
        }
    }

    void DrawSoftOval(float cx, float cy, float rx, float ry, uint8_t color_idx, float gain) {
        int x0 = static_cast<int>(floorf(cx - rx - 1.5f));
        int x1 = static_cast<int>(ceilf(cx + rx + 1.5f));
        int y0 = static_cast<int>(floorf(cy - ry - 1.5f));
        int y1 = static_cast<int>(ceilf(cy + ry + 1.5f));
        for (int y = y0; y <= y1; ++y) {
            for (int x = x0; x <= x1; ++x) {
                float nx = (x - cx) / rx;
                float ny = (y - cy) / ry;
                float d = sqrtf(nx * nx + ny * ny);
                float cov = ClampF((1.15f - d) * 1.6f, 0.0f, 1.0f);
                if (cov > 0.02f) {
                    PlotCell(x, y, color_idx, cov * gain);
                }
            }
        }
    }

    void UpdateMotion(float dt, Emotion emotion, DeviceState state, float gaze_hint_x) {
        bool can_blink = (emotion == kNeutral || emotion == kThinking || emotion == kCool ||
                          emotion == kSad || emotion == kAngry || emotion == kLoving);
        if (can_blink) {
            if (blink_phase_ > 0.0f) {
                blink_phase_ += dt * 7.2f;
                if (blink_phase_ >= 2.0f) {
                    blink_phase_ = 0.0f;
                    next_blink_t_ = time_s_ + 2.4f + Rand01() * 3.4f;
                }
            } else if (time_s_ >= next_blink_t_) {
                blink_phase_ = 0.01f;
            }
        } else {
            blink_phase_ = 0.0f;
        }

        if (fabsf(gaze_hint_x) > 0.1f) {
            target_gaze_x_ = ClampF(gaze_hint_x, -3.2f, 3.2f);
            target_gaze_y_ = -0.3f;
        } else if (state == kDeviceStateListening) {
            if (time_s_ >= next_saccade_t_) {
                float r = Rand01();
                if (r < 0.55f) {
                    target_gaze_x_ = 0.0f;
                    target_gaze_y_ = -0.3f;
                } else {
                    target_gaze_x_ = (Rand01() - 0.5f) * 4.4f;
                    target_gaze_y_ = -0.3f + (Rand01() - 0.5f) * 1.2f;
                }
                next_saccade_t_ = time_s_ + 1.8f + Rand01() * 2.8f;
            }
        } else if (emotion == kThinking) {
            target_gaze_x_ = -2.8f;
            target_gaze_y_ = -0.9f;
        } else if (emotion == kCool) {
            target_gaze_x_ = 2.6f;
            target_gaze_y_ = 0.0f;
        } else if (emotion == kSad) {
            target_gaze_x_ = 0.0f;
            target_gaze_y_ = 1.4f;
        } else if (time_s_ >= next_saccade_t_) {
            float r = Rand01();
            if (r < 0.45f) {
                target_gaze_x_ = 0.0f;
                target_gaze_y_ = 0.0f;
            } else {
                target_gaze_x_ = (Rand01() - 0.5f) * 4.6f;
                target_gaze_y_ = (Rand01() - 0.5f) * 1.5f;
            }
            next_saccade_t_ = time_s_ + 1.6f + Rand01() * 2.6f;
        }

        float smooth = ClampF(dt * 9.0f, 0.0f, 1.0f);
        gaze_x_ += (target_gaze_x_ - gaze_x_) * smooth;
        gaze_y_ += (target_gaze_y_ - gaze_y_) * smooth;
    }

    uint8_t PickEyeColor(Emotion emotion, DeviceState state, int theme_color_idx) const {
        if (emotion == kAngry)     return 5;
        if (emotion == kLoving)    return 2;
        if (emotion == kSurprised) return 4;
        if (emotion == kThinking)  return 6;
        if (emotion == kSad)       return 7;
        if (emotion == kHappy)     return 1;
        if (state == kDeviceStateListening) return 3;
        if (state == kDeviceStateSpeaking)  return 0;
        return static_cast<uint8_t>(theme_color_idx & 7);
    }

    void DrawExpression(Emotion emotion, DeviceState state, uint8_t eye_color) {
        float breath = 0.90f + 0.10f * sinf(time_s_ * 2.3f);
        float open_ratio = 1.0f;
        if (blink_phase_ > 0.0f) {
            float t = blink_phase_ <= 1.0f ? blink_phase_ : (2.0f - blink_phase_);
            open_ratio = 1.0f - 0.92f * t;
        }

        float shake_x = 0.0f;
        float bounce_y = 0.0f;
        if (emotion == kSurprised || emotion == kAngry) {
            shake_x = sinf(time_s_ * 34.0f) * 0.6f;
        }
        if (state == kDeviceStateSpeaking) {
            bounce_y = -fabsf(sinf(time_s_ * 7.5f)) * 0.7f;
        } else if (emotion == kHappy) {
            bounce_y = -fabsf(sinf(time_s_ * 5.0f)) * 0.8f;
        }

        const float lx = 11.5f + gaze_x_ + shake_x;
        const float rx = 27.5f + gaze_x_ + shake_x;
        const float cy = 11.8f + gaze_y_ + bounce_y;

        switch (emotion) {
            case kHappy:
                DrawHappyArcEye(lx, cy + 0.8f, 4.5f, 3.2f, 1.15f, eye_color, 1.0f);
                DrawHappyArcEye(rx, cy + 0.8f, 4.5f, 3.2f, 1.15f, eye_color, 1.0f);
                DrawSoftOval(6.2f  + gaze_x_ * 0.35f, 18.0f + bounce_y * 0.5f, 2.4f, 1.2f, 2, 0.78f);
                DrawSoftOval(32.8f + gaze_x_ * 0.35f, 18.0f + bounce_y * 0.5f, 2.4f, 1.2f, 2, 0.78f);
                break;

            case kLoving:
                DrawHappyArcEye(lx, cy + 0.6f, 4.6f, 3.5f, 1.20f, 2, 1.0f);
                DrawHappyArcEye(rx, cy + 0.6f, 4.6f, 3.5f, 1.20f, 2, 1.0f);
                DrawSoftOval(6.8f,  18.2f, 2.6f, 1.3f, 2, 0.85f * breath);
                DrawSoftOval(32.2f, 18.2f, 2.6f, 1.3f, 2, 0.85f * breath);
                break;

            case kWinking:
                DrawStyledEye(lx, cy, 4.6f, 5.4f * open_ratio, 2.2f, -30.0f, 0.0f, eye_color, breath);
                DrawHappyArcEye(rx, cy + 0.7f, 4.5f, 3.0f, 1.15f, eye_color, 1.0f);
                DrawSoftOval(32.5f, 18.0f, 2.1f, 1.1f, 2, 0.7f);
                break;

            case kSurprised:
                DrawRingEye(lx, cy - 0.3f, 4.8f, 1.8f, eye_color, 1.0f);
                DrawRingEye(rx, cy - 0.3f, 4.8f, 1.8f, eye_color, 1.0f);
                break;

            case kThinking:
                DrawStyledEye(lx, cy - 0.5f, 4.6f, 5.3f * open_ratio, 2.2f, -30.0f, 0.0f, eye_color, breath);
                DrawStyledEye(rx, cy + 0.6f, 4.0f, 3.4f * open_ratio, 1.7f, -30.0f, 0.0f, eye_color, breath);
                break;

            case kCool:
                DrawStyledEye(lx, cy + 0.3f, 5.2f, 3.9f * open_ratio, 1.6f, -1.6f,  0.16f, eye_color, 1.0f);
                DrawStyledEye(rx, cy + 0.3f, 5.2f, 3.9f * open_ratio, 1.6f, -1.6f, -0.16f, eye_color, 1.0f);
                break;

            case kAngry:
                DrawStyledEye(lx, cy, 4.8f, 4.8f * open_ratio, 1.7f, -1.3f,  0.50f, eye_color, 1.0f);
                DrawStyledEye(rx, cy, 4.8f, 4.8f * open_ratio, 1.7f, -1.3f, -0.50f, eye_color, 1.0f);
                break;

            case kSad: {
                DrawStyledEye(lx, cy + 0.6f, 4.6f, 4.5f * open_ratio, 1.9f, -1.1f, -0.45f, eye_color, 0.9f);
                DrawStyledEye(rx, cy + 0.6f, 4.6f, 4.5f * open_ratio, 1.9f, -1.1f,  0.45f, eye_color, 0.9f);
                float tear_y = 17.4f + fmodf(time_s_ * 3.8f, 5.2f);
                DrawSoftOval(lx - 1.6f, tear_y, 0.95f, 1.2f, 0, 0.85f);
                break;
            }

            case kSleepy:
                DrawStyledEye(lx, cy + 1.4f, 4.8f, 1.3f, 0.8f, -30.0f, 0.0f, 6, 0.55f + 0.25f * sinf(time_s_ * 1.4f));
                DrawStyledEye(rx, cy + 1.4f, 4.8f, 1.3f, 0.8f, -30.0f, 0.0f, 6, 0.55f + 0.25f * sinf(time_s_ * 1.4f));
                break;

            case kNeutral:
            default: {
                float hh = (state == kDeviceStateListening) ? 5.8f : 5.3f;
                float hw = (state == kDeviceStateListening) ? 4.9f : 4.6f;
                DrawStyledEye(lx, cy, hw, hh * open_ratio, 2.2f, -30.0f, 0.0f, eye_color, breath);
                DrawStyledEye(rx, cy, hw, hh * open_ratio, 2.2f, -30.0f, 0.0f, eye_color, breath);
                break;
            }
        }
    }

    void DrawStateOverlay(Emotion emotion, DeviceState state, uint8_t eye_color) {
        if (state == kDeviceStateSpeaking) {
            for (int i = -4; i <= 4; ++i) {
                float env = 1.0f - fabsf(static_cast<float>(i)) * 0.16f;
                float wave = 0.5f + 0.5f * sinf(time_s_ * 14.0f + i * 0.95f) * cosf(time_s_ * 5.5f - i * 0.4f);
                int half_h = static_cast<int>(0.6f + env * wave * 2.1f);
                int x = 20 + i * 2;
                for (int dy = -half_h; dy <= half_h; ++dy) {
                    PlotCell(x, 24 + dy, eye_color, 0.95f);
                }
            }
        } else if (state == kDeviceStateListening) {
            for (int i = -3; i <= 3; ++i) {
                float wave = 0.35f + 0.65f * (0.5f + 0.5f * sinf(time_s_ * 8.0f + i * 0.85f));
                int h = static_cast<int>(1.0f + wave * 2.3f);
                int x = 20 + i * 3;
                for (int k = 0; k < h; ++k) {
                    PlotCell(x, 26 - k, 3, 0.92f);
                }
            }
        } else if (state == kDeviceStateConnecting) {
            int active_dot = static_cast<int>(time_s_ * 5.5f) % 5;
            for (int i = 0; i < 5; ++i) {
                float lvl = (i == active_dot) ? 1.0f : 0.25f;
                DrawSoftOval(11.5f + i * 4.0f, 24.5f, 1.0f, 1.0f, 0, lvl);
            }
        } else if (emotion == kHappy || emotion == kLoving) {
            for (int x = 16; x <= 23; ++x) {
                float nx = (static_cast<float>(x) - 19.5f) / 3.5f;
                float y = 24.2f - 1.3f * nx * nx;
                PlotCell(x, static_cast<int>(y + 0.5f), 2, 0.92f);
            }
        } else if (emotion == kSurprised) {
            DrawRingEye(19.5f, 23.8f, 2.0f, 0.9f, 4, 0.9f);
        }
    }

    void RenderGlowFrame() {
        static constexpr uint8_t kK[5] = {1, 4, 6, 4, 1};

        for (int r = 0; r < kRows + 2; ++r) {
            if (r < kRows) {
                const uint8_t* row_in = grid_ + r * kCols;
                uint16_t* row_dst = row_ring_[r % 5];
                for (int c = 0; c < kCols; ++c) {
                    uint16_t sr = 0, sg = 0, sb = 0;
                    for (int k = -2; k <= 2; ++k) {
                        int cc = c + k;
                        if (cc < 0 || cc >= kCols) continue;
                        uint8_t v = row_in[cc];
                        if (v == 0) continue;
                        uint8_t w = kK[k + 2];
                        sr += w * color_lut_[v][0];
                        sg += w * color_lut_[v][1];
                        sb += w * color_lut_[v][2];
                    }
                    row_dst[c * 3 + 0] = sr;
                    row_dst[c * 3 + 1] = sg;
                    row_dst[c * 3 + 2] = sb;
                }
            }
            const int out_r = r - 2;
            if (out_r < 0) continue;
            uint8_t* row_out = bloom_ + out_r * kCols * 3;
            for (int c = 0; c < kCols; ++c) {
                uint32_t sr = 0, sg = 0, sb = 0;
                for (int k = -2; k <= 2; ++k) {
                    int rr = out_r + k;
                    if (rr < 0 || rr >= kRows) continue;
                    const uint16_t* src = row_ring_[rr % 5] + c * 3;
                    uint8_t w = kK[k + 2];
                    sr += w * src[0];
                    sg += w * src[1];
                    sb += w * src[2];
                }
                row_out[c * 3 + 0] = static_cast<uint8_t>(sr >> 8);
                row_out[c * 3 + 1] = static_cast<uint8_t>(sg >> 8);
                row_out[c * 3 + 2] = static_cast<uint8_t>(sb >> 8);
            }
        }

        for (int r = 0; r < kRows; ++r) {
            const int base_y = r * kCell;
            for (int c = 0; c < kCols; ++c) {
                const int idx = r * kCols + c;
                const uint8_t val = grid_[idx];
                const uint8_t br = bloom_[idx * 3 + 0];
                const uint8_t bg = bloom_[idx * 3 + 1];
                const uint8_t bb = bloom_[idx * 3 + 2];
                const int base_x = c * kCell;

                if (val == 0 && (br | bg | bb) < 3) {
                    for (int sy = 0; sy < kCell; ++sy) {
                        uint16_t* dst = fb_ + (base_y + sy) * kWidth + base_x;
                        memcpy(dst, unlit_tile_[sy], kCell * sizeof(uint16_t));
                    }
                    continue;
                }

                const uint8_t lr = color_lut_[val][0];
                const uint8_t lg = color_lut_[val][1];
                const uint8_t lb = color_lut_[val][2];
                const uint16_t hot_gain = hot_lut_[val];
                const uint16_t dark_gain = 255 - bright_lut_[val];

                for (int sy = 0; sy < kCell; ++sy) {
                    uint16_t* dst = fb_ + (base_y + sy) * kWidth + base_x;
                    for (int sx = 0; sx < kCell; ++sx) {
                        const uint16_t dw = dot_w_[sy][sx];
                        const uint16_t hw = halo_w_[sy][sx];
                        const uint16_t cw = static_cast<uint16_t>((core_w_[sy][sx] * hot_gain) >> 8);
                        const uint16_t uw = static_cast<uint16_t>((unlit_w_[sy][sx] * dark_gain) >> 8);

                        uint32_t pr = ((lr * dw) >> 8) + ((255 * cw) >> 8) + ((br * hw) >> 8) + ((16 * uw) >> 8);
                        uint32_t pg = ((lg * dw) >> 8) + ((250 * cw) >> 8) + ((bg * hw) >> 8) + ((18 * uw) >> 8);
                        uint32_t pb = ((lb * dw) >> 8) + ((240 * cw) >> 8) + ((bb * hw) >> 8) + ((22 * uw) >> 8);

                        if (pr > 255) pr = 255;
                        if (pg > 255) pg = 255;
                        if (pb > 255) pb = 255;
                        dst[sx] = PackRgb565(static_cast<uint8_t>(pr), static_cast<uint8_t>(pg), static_cast<uint8_t>(pb));
                    }
                }
            }
        }
    }

    uint16_t* fb_ = nullptr;
    uint8_t*  bloom_ = nullptr;
    uint8_t   grid_[kCells];
    uint16_t  row_ring_[5][kCols * 3];

    uint8_t  color_lut_[256][3];
    uint8_t  bright_lut_[256];
    uint16_t hot_lut_[256];
    uint16_t dot_w_[kCell][kCell];
    uint16_t core_w_[kCell][kCell];
    uint16_t unlit_w_[kCell][kCell];
    uint16_t halo_w_[kCell][kCell];
    uint16_t unlit_tile_[kCell][kCell];

    float time_s_ = 0.0f;
    float blink_phase_ = 0.0f;
    float next_blink_t_ = 2.5f;
    float next_saccade_t_ = 2.0f;
    float gaze_x_ = 0.0f;
    float gaze_y_ = 0.0f;
    float target_gaze_x_ = 0.0f;
    float target_gaze_y_ = 0.0f;
};

}  // namespace matrix_face

// 继承 SpiLcdDisplay：保留 200x150 发光点阵 + 零递归桥接 BioRobot 状态机
class GlowMatrixLcdDisplay : public SpiLcdDisplay {
public:
    GlowMatrixLcdDisplay(esp_lcd_panel_io_handle_t panel_io, esp_lcd_panel_handle_t panel,
                         int width, int height, int offset_x, int offset_y,
                         bool mirror_x, bool mirror_y, bool swap_xy)
        : SpiLcdDisplay(panel_io, panel, width, height, offset_x, offset_y, mirror_x, mirror_y, swap_xy) {
        if (!engine_.Init()) {
            return;
        }
#if LVGL_VERSION_MAJOR >= 9
        memset(&img_dsc_, 0, sizeof(img_dsc_));
        img_dsc_.header.magic  = LV_IMAGE_HEADER_MAGIC;
        img_dsc_.header.cf     = LV_COLOR_FORMAT_RGB565;
        img_dsc_.header.flags  = 0;
        img_dsc_.header.w      = matrix_face::DotMatrixEngine::kWidth;
        img_dsc_.header.h      = matrix_face::DotMatrixEngine::kHeight;
        img_dsc_.header.stride = matrix_face::DotMatrixEngine::kWidth * sizeof(uint16_t);
        img_dsc_.data_size     = matrix_face::DotMatrixEngine::kWidth *
                                 matrix_face::DotMatrixEngine::kHeight * sizeof(uint16_t);
        img_dsc_.data          = reinterpret_cast<const uint8_t*>(engine_.Framebuffer());

        DisplayLockGuard lock(this);
        CreateFaceWidgetLocked();
        ApplyDarkThemeRootLocked(lv_screen_active());
        last_tick_us_ = esp_timer_get_time();
        anim_timer_ = lv_timer_create(OnAnimTimer, 66, this);  // ~15 FPS
#endif
    }

    ~GlowMatrixLcdDisplay() override {
#if LVGL_VERSION_MAJOR >= 9
        DisplayLockGuard lock(this);
        if (anim_timer_) {
            lv_timer_delete(anim_timer_);
            anim_timer_ = nullptr;
        }
        if (face_img_) {
            lv_obj_remove_event_cb(face_img_, OnFaceDeleted);
            lv_obj_delete(face_img_);
            face_img_ = nullptr;
        }
#endif
    }

    void AttachBioController(bio_robot::BioRobotController* bio) {
        bio_controller_ = bio;
    }

    // 拦截云端情绪回调 -> 更新点阵表情 + 通知 V1 状态机联动
    bool SetEmotion(const char* emotion) override {
        bool ok = SpiLcdDisplay::SetEmotion(emotion);
        if (!emotion) return ok;

        matrix_face::Emotion mapped = matrix_face::kNeutral;
        if (strcmp(emotion, "happy") == 0 || strcmp(emotion, "laughing") == 0 || strcmp(emotion, "funny") == 0) {
            mapped = matrix_face::kHappy;
        } else if (strcmp(emotion, "loving") == 0 || strcmp(emotion, "kissy") == 0) {
            mapped = matrix_face::kLoving;
        } else if (strcmp(emotion, "winking") == 0) {
            mapped = matrix_face::kWinking;
        } else if (strcmp(emotion, "surprised") == 0 || strcmp(emotion, "shocked") == 0) {
            mapped = matrix_face::kSurprised;
        } else if (strcmp(emotion, "thinking") == 0 || strcmp(emotion, "confused") == 0) {
            mapped = matrix_face::kThinking;
        } else if (strcmp(emotion, "cool") == 0 || strcmp(emotion, "confident") == 0) {
            mapped = matrix_face::kCool;
        } else if (strcmp(emotion, "sad") == 0 || strcmp(emotion, "crying") == 0) {
            mapped = matrix_face::kSad;
        } else if (strcmp(emotion, "angry") == 0 || strcmp(emotion, "embarrassed") == 0) {
            mapped = matrix_face::kAngry;
        } else if (strcmp(emotion, "sleepy") == 0) {
            mapped = matrix_face::kSleepy;
        }
        current_emotion_.store(static_cast<int>(mapped));
        need_bring_front_.store(true);

        if (bio_controller_) {
            bio_controller_->NotifyCloudMoodTag(emotion);
        }
        return ok;
    }

    // 专供 BioRobot 本地状态机调用：原子切换点阵表情，不反向递归触发状态机
    void SetLocalEmotion(matrix_face::Emotion emo) {
        current_emotion_.store(static_cast<int>(emo));
        need_bring_front_.store(true);
    }

    void SetGazeHint(float gaze_x) {
        gaze_hint_milli_.store(static_cast<int>(gaze_x * 1000.0f));
    }

    void SetMatrixEnabled(bool enabled) {
        enabled_.store(enabled);
        need_bring_front_.store(true);
    }

    void SetThemeColor(int color_idx) {
        theme_color_.store(color_idx & 7);
    }

private:
#if LVGL_VERSION_MAJOR >= 9
    static void OnFaceDeleted(lv_event_t* e) {
        auto* self = static_cast<GlowMatrixLcdDisplay*>(lv_event_get_user_data(e));
        if (self) {
            self->face_img_ = nullptr;
            self->is_visible_ = false;
        }
    }

    static bool IsBrightBg(lv_obj_t* obj) {
        if (!obj) return false;
        lv_color_t c = lv_obj_get_style_bg_color(obj, LV_PART_MAIN);
        return (c.red > 20 || c.green > 20 || c.blue > 20);
    }

    void ApplyDarkThemeRecursiveLocked(lv_obj_t* obj) {
        if (!obj || obj == face_img_) return;
        const lv_color_t black = lv_color_hex(0x000000);
        const lv_color_t white = lv_color_hex(0xFFFFFF);
        lv_obj_set_style_bg_color(obj, black, LV_PART_MAIN);
        lv_obj_set_style_border_color(obj, black, LV_PART_MAIN);
        lv_obj_set_style_text_color(obj, white, LV_PART_MAIN);

        uint32_t cnt = lv_obj_get_child_count(obj);
        for (uint32_t i = 0; i < cnt; ++i) {
            ApplyDarkThemeRecursiveLocked(lv_obj_get_child(obj, static_cast<int32_t>(i)));
        }
    }

    void ApplyDarkThemeRootLocked(lv_obj_t* scr) {
        if (!scr) return;
        lv_obj_set_style_bg_opa(scr, LV_OPA_COVER, LV_PART_MAIN);
        ApplyDarkThemeRecursiveLocked(scr);
        last_child_count_ = lv_obj_get_child_count(scr);
    }

    void CreateFaceWidgetLocked() {
        lv_obj_t* scr = lv_screen_active();
        if (!scr) return;
        face_img_ = lv_image_create(scr);
        lv_image_set_src(face_img_, &img_dsc_);
        lv_obj_set_size(face_img_, matrix_face::DotMatrixEngine::kWidth,
                        matrix_face::DotMatrixEngine::kHeight);
        lv_obj_align(face_img_, LV_ALIGN_CENTER, 0, MATRIX_OFFSET_Y);
        lv_obj_remove_flag(face_img_, LV_OBJ_FLAG_SCROLLABLE);
        lv_obj_set_style_border_width(face_img_, 0, LV_PART_MAIN);
        lv_obj_set_style_pad_all(face_img_, 0, LV_PART_MAIN);
        lv_obj_set_style_radius(face_img_, MATRIX_CORNER_RADIUS, LV_PART_MAIN);
        lv_obj_set_style_clip_corner(face_img_, true, LV_PART_MAIN);
        lv_obj_add_flag(face_img_, LV_OBJ_FLAG_HIDDEN);
        lv_obj_add_event_cb(face_img_, OnFaceDeleted, LV_EVENT_DELETE, this);
        is_visible_ = false;
    }
#endif

    static void OnAnimTimer(lv_timer_t* timer) {
        auto* self = static_cast<GlowMatrixLcdDisplay*>(lv_timer_get_user_data(timer));
        if (self) self->UpdateFrame();
    }

    void UpdateFrame() {
#if LVGL_VERSION_MAJOR >= 9
        lv_obj_t* scr = lv_screen_active();
        if (!scr) return;

        bool recreated = false;
        if (!face_img_ || lv_obj_get_parent(face_img_) != scr) {
            if (face_img_) {
                lv_obj_remove_event_cb(face_img_, OnFaceDeleted);
                lv_obj_delete(face_img_);
                face_img_ = nullptr;
            }
            CreateFaceWidgetLocked();
            recreated = true;
        }
        if (!face_img_) return;

        lv_obj_t* first_child = lv_obj_get_child(scr, 0);
        if (first_child == face_img_) first_child = lv_obj_get_child(scr, 1);
        uint32_t cur_children = lv_obj_get_child_count(scr);
        DeviceState state = Application::GetInstance().GetDeviceState();

        if (recreated || cur_children != last_child_count_ || state != last_state_ ||
            IsBrightBg(scr) || IsBrightBg(first_child)) {
            ApplyDarkThemeRootLocked(scr);
            last_state_ = state;
        }

        bool should_show = enabled_.load() && (
            state == kDeviceStateIdle ||
            state == kDeviceStateListening ||
            state == kDeviceStateSpeaking ||
            state == kDeviceStateConnecting
        );

        if (!should_show) {
            if (is_visible_) {
                lv_obj_add_flag(face_img_, LV_OBJ_FLAG_HIDDEN);
                is_visible_ = false;
            }
            last_tick_us_ = esp_timer_get_time();
            return;
        }

        if (!is_visible_ || need_bring_front_.exchange(false)) {
            lv_obj_remove_flag(face_img_, LV_OBJ_FLAG_HIDDEN);
            lv_obj_move_foreground(face_img_);
            is_visible_ = true;
        }

        int64_t now_us = esp_timer_get_time();
        float dt = static_cast<float>(now_us - last_tick_us_) * 1e-6f;
        last_tick_us_ = now_us;

        auto emo = static_cast<matrix_face::Emotion>(current_emotion_.load());
        float gaze_hint = static_cast<float>(gaze_hint_milli_.load()) * 0.001f;
        engine_.StepAndRender(dt, emo, state, gaze_hint, theme_color_.load());
        lv_obj_invalidate(face_img_);
#endif
    }

    matrix_face::DotMatrixEngine engine_;
#if LVGL_VERSION_MAJOR >= 9
    lv_image_dsc_t img_dsc_;
#endif
    lv_obj_t*   face_img_ = nullptr;
    lv_timer_t* anim_timer_ = nullptr;
    int64_t     last_tick_us_ = 0;
    uint32_t    last_child_count_ = 0;
    DeviceState last_state_ = kDeviceStateUnknown;
    bool        is_visible_ = false;

    bio_robot::BioRobotController* bio_controller_ = nullptr;
    std::atomic<int>  current_emotion_{static_cast<int>(matrix_face::kNeutral)};
    std::atomic<int>  gaze_hint_milli_{0};
    std::atomic<bool> enabled_{true};
    std::atomic<bool> need_bring_front_{true};
    std::atomic<int>  theme_color_{0};
};

// ==================== 板级与 BioRobot / BMI160 桥接实现 ====================
class CompactWifiBoardLCD;
static CompactWifiBoardLCD* g_board_instance = nullptr;
static GlowMatrixLcdDisplay* g_matrix_display = nullptr;
static bio_robot::BioRobotController g_bio_robot;
static bio_robot::Bmi160ImuProvider g_bmi160_imu;
static std::atomic<bool> g_keep_listening{KEEP_ALWAYS_LISTENING != 0};
static void TriggerBoardWifiConfig();

class BoardBioBridge : public bio_robot::IBioSystemBridge {
public:
    bio_robot::SysState GetSysState() override {
        switch (Application::GetInstance().GetDeviceState()) {
            case kDeviceStateStarting:        return bio_robot::SysState::STARTING;
            case kDeviceStateWifiConfiguring: return bio_robot::SysState::WIFI_CONFIG;
            case kDeviceStateIdle:            return bio_robot::SysState::IDLE;
            case kDeviceStateConnecting:      return bio_robot::SysState::CONNECTING;
            case kDeviceStateListening:       return bio_robot::SysState::LISTENING;
            case kDeviceStateSpeaking:        return bio_robot::SysState::SPEAKING;
            default:                          return bio_robot::SysState::OTHER;
        }
    }

    bool IsAlwaysListenEnabled() override {
        return g_keep_listening.load();
    }

    void OnEmotionChanged(bio_robot::EmotionExpr expr) override {
        if (!g_matrix_display) return;
        matrix_face::Emotion m = matrix_face::kNeutral;
        switch (expr) {
            case bio_robot::EmotionExpr::HAPPY:     m = matrix_face::kHappy;     break;
            case bio_robot::EmotionExpr::LOVING:    m = matrix_face::kLoving;    break;
            case bio_robot::EmotionExpr::WINKING:   m = matrix_face::kWinking;   break;
            case bio_robot::EmotionExpr::SURPRISED: m = matrix_face::kSurprised; break;
            case bio_robot::EmotionExpr::THINKING:  m = matrix_face::kThinking;  break;
            case bio_robot::EmotionExpr::COOL:      m = matrix_face::kCool;      break;
            case bio_robot::EmotionExpr::SAD:       m = matrix_face::kSad;       break;
            case bio_robot::EmotionExpr::ANGRY:     m = matrix_face::kAngry;     break;
            case bio_robot::EmotionExpr::SLEEPY:    m = matrix_face::kSleepy;    break;
            case bio_robot::EmotionExpr::NEUTRAL:
            default:                                m = matrix_face::kNeutral;   break;
        }
        g_matrix_display->SetLocalEmotion(m);
    }

    void OnGazeHintChanged(float gaze_x) override {
        if (g_matrix_display) {
            g_matrix_display->SetGazeHint(gaze_x);
        }
    }

    void OnChatMessage(const char* text) override {
        if (!text) return;
        std::string msg(text);
        Application::GetInstance().Schedule([msg]() {
            auto display = Board::GetInstance().GetDisplay();
            if (display) {
                display->SetChatMessage("system", msg.c_str());
            }
        });
    }

    void OnRequestToggleChat() override {
        Application::GetInstance().Schedule([]() {
            auto& app = Application::GetInstance();
            if (app.GetDeviceState() == kDeviceStateIdle) {
                app.ToggleChatState();
            }
        });
    }

    void OnRequestWifiConfig() override {
        Application::GetInstance().Schedule([]() {
            TriggerBoardWifiConfig();
        });
    }
};

static BoardBioBridge g_bio_bridge;

#if defined(LCD_TYPE_ILI9341_SERIAL)
#include "esp_lcd_ili9341.h"
#endif

#if defined(LCD_TYPE_GC9A01_SERIAL)
#include "esp_lcd_gc9a01.h"
static const gc9a01_lcd_init_cmd_t gc9107_lcd_init_cmds[] = {
    {0xfe, (uint8_t[]){0x00}, 0, 0},
    {0xef, (uint8_t[]){0x00}, 0, 0},
    {0xb0, (uint8_t[]){0xc0}, 1, 0},
    {0xb1, (uint8_t[]){0x80}, 1, 0},
    {0xb2, (uint8_t[]){0x27}, 1, 0},
    {0xb3, (uint8_t[]){0x13}, 1, 0},
    {0xb6, (uint8_t[]){0x19}, 1, 0},
    {0xb7, (uint8_t[]){0x05}, 1, 0},
    {0xac, (uint8_t[]){0xc8}, 1, 0},
    {0xab, (uint8_t[]){0x0f}, 1, 0},
    {0x3a, (uint8_t[]){0x05}, 1, 0},
    {0xb4, (uint8_t[]){0x04}, 1, 0},
    {0xa8, (uint8_t[]){0x08}, 1, 0},
    {0xb8, (uint8_t[]){0x08}, 1, 0},
    {0xea, (uint8_t[]){0x02}, 1, 0},
    {0xe8, (uint8_t[]){0x2A}, 1, 0},
    {0xe9, (uint8_t[]){0x47}, 1, 0},
    {0xe7, (uint8_t[]){0x5f}, 1, 0},
    {0xc6, (uint8_t[]){0x21}, 1, 0},
    {0xc7, (uint8_t[]){0x15}, 1, 0},
    {0xf0,
    (uint8_t[]){0x1D, 0x38, 0x09, 0x4D, 0x92, 0x2F, 0x35, 0x52, 0x1E, 0x0C,
                0x04, 0x12, 0x14, 0x1f},
    14, 0},
    {0xf1,
    (uint8_t[]){0x16, 0x40, 0x1C, 0x54, 0xA9, 0x2D, 0x2E, 0x56, 0x10, 0x0D,
                0x0C, 0x1A, 0x14, 0x1E},
    14, 0},
    {0xf4, (uint8_t[]){0x00, 0x00, 0xFF}, 3, 0},
    {0xba, (uint8_t[]){0xFF, 0xFF}, 2, 0},
};
#endif

class CompactWifiBoardLCD : public WifiBoard {
private:
    Button boot_button_;
    LcdDisplay* display_;

    static constexpr bool IsPinConflict(int a, int b) {
        return (a != static_cast<int>(GPIO_NUM_NC)) &&
               (b != static_cast<int>(GPIO_NUM_NC)) &&
               (a == b);
    }

    static constexpr bool IsEsp32S3FlashPin(int pin) {
        return (pin >= 26 && pin <= 32);
    }

    static constexpr bool IsPinInSystemBus(int pin) {
        if (pin == static_cast<int>(GPIO_NUM_NC)) return false;
        constexpr int kSysPins[] = {
            static_cast<int>(DISPLAY_MOSI_PIN),
            static_cast<int>(DISPLAY_CLK_PIN),
            static_cast<int>(DISPLAY_CS_PIN),
            static_cast<int>(DISPLAY_DC_PIN),
            static_cast<int>(DISPLAY_RST_PIN),
            static_cast<int>(DISPLAY_BACKLIGHT_PIN),
            static_cast<int>(BOOT_BUTTON_GPIO),
            static_cast<int>(BUILTIN_LED_GPIO),
#ifdef AUDIO_I2S_METHOD_SIMPLEX
            static_cast<int>(AUDIO_I2S_SPK_GPIO_BCLK),
            static_cast<int>(AUDIO_I2S_SPK_GPIO_LRCK),
            static_cast<int>(AUDIO_I2S_SPK_GPIO_DOUT),
            static_cast<int>(AUDIO_I2S_MIC_GPIO_SCK),
            static_cast<int>(AUDIO_I2S_MIC_GPIO_WS),
            static_cast<int>(AUDIO_I2S_MIC_GPIO_DIN),
#else
            static_cast<int>(AUDIO_I2S_GPIO_BCLK),
            static_cast<int>(AUDIO_I2S_GPIO_WS),
            static_cast<int>(AUDIO_I2S_GPIO_DOUT),
            static_cast<int>(AUDIO_I2S_GPIO_DIN),
#endif
        };
        for (size_t i = 0; i < sizeof(kSysPins) / sizeof(kSysPins[0]); ++i) {
            if (IsPinConflict(pin, kSysPins[i])) return true;
        }
        return false;
    }

    static constexpr bool HasI2cConflict(int i2c_pin) {
        if (i2c_pin == static_cast<int>(GPIO_NUM_NC)) return false;
        if (IsPinInSystemBus(i2c_pin)) return true;
        constexpr int kBioPins[] = {
            static_cast<int>(SERVO_HEAD_YAW_GPIO),
            static_cast<int>(SERVO_HEAD_PITCH_GPIO),
            static_cast<int>(SERVO_ARM_L_GPIO),
            static_cast<int>(SERVO_ARM_R_GPIO),
            static_cast<int>(SERVO_WHEEL_L_GPIO),
            static_cast<int>(SERVO_WHEEL_R_GPIO),
            static_cast<int>(BIO_TOUCH_TTP223_GPIO),
            static_cast<int>(BIO_IR_LEFT_GPIO),
            static_cast<int>(BIO_IR_RIGHT_GPIO),
#ifdef BIO_BATTERY_ADC_GPIO
            static_cast<int>(BIO_BATTERY_ADC_GPIO),
#endif
        };
        for (size_t i = 0; i < sizeof(kBioPins) / sizeof(kBioPins[0]); ++i) {
            if (IsPinConflict(i2c_pin, kBioPins[i])) return true;
        }
        return false;
    }

    static constexpr bool HasBioPinConflict() {
        constexpr int kBioPins[] = {
            static_cast<int>(SERVO_HEAD_YAW_GPIO),
            static_cast<int>(SERVO_HEAD_PITCH_GPIO),
            static_cast<int>(SERVO_ARM_L_GPIO),
            static_cast<int>(SERVO_ARM_R_GPIO),
            static_cast<int>(SERVO_WHEEL_L_GPIO),
            static_cast<int>(SERVO_WHEEL_R_GPIO),
            static_cast<int>(BIO_TOUCH_TTP223_GPIO),
            static_cast<int>(BIO_IR_LEFT_GPIO),
            static_cast<int>(BIO_IR_RIGHT_GPIO),
#ifdef BIO_BATTERY_ADC_GPIO
            static_cast<int>(BIO_BATTERY_ADC_GPIO),
#endif
        };
        constexpr size_t n = sizeof(kBioPins) / sizeof(kBioPins[0]);
        for (size_t i = 0; i < n; ++i) {
            if (IsEsp32S3FlashPin(kBioPins[i]) || IsPinInSystemBus(kBioPins[i])) return true;
            for (size_t j = i + 1; j < n; ++j) {
                if (IsPinConflict(kBioPins[i], kBioPins[j])) return true;
            }
        }
        return false;
    }

    void InitializeSpi() {
        spi_bus_config_t buscfg = {};
        buscfg.mosi_io_num = DISPLAY_MOSI_PIN;
        buscfg.miso_io_num = GPIO_NUM_NC;
        buscfg.sclk_io_num = DISPLAY_CLK_PIN;
        buscfg.quadwp_io_num = GPIO_NUM_NC;
        buscfg.quadhd_io_num = GPIO_NUM_NC;
        buscfg.max_transfer_sz = DISPLAY_WIDTH * DISPLAY_HEIGHT * sizeof(uint16_t);
        ESP_ERROR_CHECK(spi_bus_initialize(SPI3_HOST, &buscfg, SPI_DMA_CH_AUTO));
    }

    void InitializeLcdDisplay() {
        esp_lcd_panel_io_handle_t panel_io = nullptr;
        esp_lcd_panel_handle_t panel = nullptr;
        ESP_LOGD(TAG, "Install panel IO");
        esp_lcd_panel_io_spi_config_t io_config = {};
        io_config.cs_gpio_num = DISPLAY_CS_PIN;
        io_config.dc_gpio_num = DISPLAY_DC_PIN;
        io_config.spi_mode = DISPLAY_SPI_MODE;
        io_config.pclk_hz = 40 * 1000 * 1000;
        io_config.trans_queue_depth = 10;
        io_config.lcd_cmd_bits = 8;
        io_config.lcd_param_bits = 8;
        ESP_ERROR_CHECK(esp_lcd_new_panel_io_spi(SPI3_HOST, &io_config, &panel_io));

        ESP_LOGD(TAG, "Install LCD driver");
        esp_lcd_panel_dev_config_t panel_config = {};
        panel_config.reset_gpio_num = DISPLAY_RST_PIN;
        panel_config.rgb_ele_order = DISPLAY_RGB_ORDER;
        panel_config.bits_per_pixel = 16;
#if defined(LCD_TYPE_ILI9341_SERIAL)
        ESP_ERROR_CHECK(esp_lcd_new_panel_ili9341(panel_io, &panel_config, &panel));
#elif defined(LCD_TYPE_GC9A01_SERIAL)
        ESP_ERROR_CHECK(esp_lcd_new_panel_gc9a01(panel_io, &panel_config, &panel));
        gc9a01_vendor_config_t gc9107_vendor_config = {
            .init_cmds = gc9107_lcd_init_cmds,
            .init_cmds_size = sizeof(gc9107_lcd_init_cmds) / sizeof(gc9a01_lcd_init_cmd_t),
        };
#else
        ESP_ERROR_CHECK(esp_lcd_new_panel_st7789(panel_io, &panel_config, &panel));
#endif

        esp_lcd_panel_reset(panel);
        esp_lcd_panel_init(panel);
        esp_lcd_panel_invert_color(panel, DISPLAY_INVERT_COLOR);
        esp_lcd_panel_swap_xy(panel, DISPLAY_SWAP_XY);
        esp_lcd_panel_mirror(panel, DISPLAY_MIRROR_X, DISPLAY_MIRROR_Y);
#ifdef LCD_TYPE_GC9A01_SERIAL
        panel_config.vendor_config = &gc9107_vendor_config;
#endif
        auto* matrix_disp = new GlowMatrixLcdDisplay(
            panel_io, panel,
            DISPLAY_WIDTH, DISPLAY_HEIGHT, DISPLAY_OFFSET_X, DISPLAY_OFFSET_Y,
            DISPLAY_MIRROR_X, DISPLAY_MIRROR_Y, DISPLAY_SWAP_XY);
        g_matrix_display = matrix_disp;
        display_ = matrix_disp;
    }

    void InitializeButtons() {
        boot_button_.OnClick([this]() {
            auto& app = Application::GetInstance();
            if (app.GetDeviceState() == kDeviceStateStarting) {
                EnterWifiConfigMode();
                return;
            }
            app.ToggleChatState();
        });
    }

    void InitializeBioRobotAndMcp() {
        // 编译期全引脚冲突校验：杜绝 6 路舵机 / 3 路传感器 / BMI160 I2C 与屏幕、音频、按键、Flash 撞脚
        static_assert(!HasBioPinConflict(),
            "Pin conflict among 6 servos / touch / dual IR / ADC / system pins in config.h!");
        static_assert(!IsPinConflict(static_cast<int>(BIO_EXT_I2C_SDA_GPIO),
                                     static_cast<int>(BIO_EXT_I2C_SCL_GPIO)),
            "BIO_EXT_I2C_SDA_GPIO and BIO_EXT_I2C_SCL_GPIO cannot be the same pin!");
        static_assert(!HasI2cConflict(static_cast<int>(BIO_EXT_I2C_SDA_GPIO)),
            "BIO_EXT_I2C_SDA_GPIO conflicts with servo/sensor/LCD/audio/button pin in config.h!");
        static_assert(!HasI2cConflict(static_cast<int>(BIO_EXT_I2C_SCL_GPIO)),
            "BIO_EXT_I2C_SCL_GPIO conflicts with servo/sensor/LCD/audio/button pin in config.h!");
        static_assert(!IsEsp32S3FlashPin(static_cast<int>(BIO_EXT_I2C_SDA_GPIO)) &&
                      !IsEsp32S3FlashPin(static_cast<int>(BIO_EXT_I2C_SCL_GPIO)),
            "BIO_EXT_I2C pins cannot use ESP32-S3 SPI Flash pins (GPIO 26~32)!");

        bio_robot::RobotPinConfig pins;
#if COMPACT_BOARD_TAKEOVER_SERVOS
        // 舵机交由本文件 staggered_servo 错峰驱动，向 bio_robot 传 GPIO_NUM_NC 避免重复占脚
        pins.servo_head_yaw   = GPIO_NUM_NC;
        pins.servo_head_pitch = GPIO_NUM_NC;
        pins.servo_arm_l      = GPIO_NUM_NC;
        pins.servo_arm_r      = GPIO_NUM_NC;
        pins.servo_wheel_l    = GPIO_NUM_NC;
        pins.servo_wheel_r    = GPIO_NUM_NC;
#else
        pins.servo_head_yaw   = SERVO_HEAD_YAW_GPIO;
        pins.servo_head_pitch = SERVO_HEAD_PITCH_GPIO;
        pins.servo_arm_l      = SERVO_ARM_L_GPIO;
        pins.servo_arm_r      = SERVO_ARM_R_GPIO;
        pins.servo_wheel_l    = SERVO_WHEEL_L_GPIO;
        pins.servo_wheel_r    = SERVO_WHEEL_R_GPIO;
#endif
        pins.touch_ttp223     = BIO_TOUCH_TTP223_GPIO;
        pins.ir_left          = BIO_IR_LEFT_GPIO;
        pins.ir_right         = BIO_IR_RIGHT_GPIO;

        g_bio_robot.AttachBridge(&g_bio_bridge);

        // 运行期安全挂载 GY-BMI160（支持未焊接时自动降级，不阻塞启动）
        const int sda = static_cast<int>(BIO_EXT_I2C_SDA_GPIO);
        const int scl = static_cast<int>(BIO_EXT_I2C_SCL_GPIO);
        if (sda != static_cast<int>(GPIO_NUM_NC) && scl != static_cast<int>(GPIO_NUM_NC)) {
            if ((sda >= 33 && sda <= 37) || (scl >= 33 && scl <= 37)) {
                ESP_LOGW(TAG, "GY-BMI160 uses GPIO 33~37 (reserved for Octal PSRAM on N16R8): SDA=%d SCL=%d", sda, scl);
            }
            if (sda == 19 || sda == 20 || scl == 19 || scl == 20) {
                ESP_LOGW(TAG, "GY-BMI160 uses GPIO 19/20 (native USB D-/D+): SDA=%d SCL=%d", sda, scl);
            }
            if (g_bmi160_imu.Init(BIO_EXT_I2C_SDA_GPIO, BIO_EXT_I2C_SCL_GPIO)) {
                g_bio_robot.AttachImuProvider(&g_bmi160_imu);
                ESP_LOGI(TAG, "GY-BMI160 IMU online on SDA=GPIO%d, SCL=GPIO%d", sda, scl);
            } else {
                ESP_LOGW(TAG, "GY-BMI160 IMU not detected on SDA=GPIO%d, SCL=GPIO%d (shake/fall disabled)", sda, scl);
            }
        } else {
            ESP_LOGI(TAG, "GY-BMI160 IMU disabled (I2C pins are GPIO_NUM_NC)");
        }
        // 后续接入 V2 4 线视觉模块时，仅需在此挂载：
        // g_bio_robot.AttachVisionProvider(&g_vision_provider);

        if (g_bio_robot.Init(pins)) {
            if (g_matrix_display) {
                g_matrix_display->AttachBioController(&g_bio_robot);
            }
            g_bio_robot.StartTask(0, 3);
        }

#if COMPACT_BOARD_TAKEOVER_SERVOS
        staggered_servo::StartServoSystemTask();
#endif

        auto& mcp = McpServer::GetInstance();

        mcp.AddTool("self.servo.set_angles",
            "控制机器人上半身四路180度定位舵机平滑转动。"
            "head_lr为头左右(35~145, 90居中)；head_ud为头上下(70~110, 90居中)；"
            "left_hand为左手(20~160, 90自然下垂)；right_hand为右手(20~160, 90自然下垂)。",
            PropertyList({
                Property("head_lr", kPropertyTypeInteger, 90, 35, 145),
                Property("head_ud", kPropertyTypeInteger, 90, 70, 110),
                Property("left_hand", kPropertyTypeInteger, 90, 20, 160),
                Property("right_hand", kPropertyTypeInteger, 90, 20, 160)
            }),
            [](const PropertyList& properties) -> ReturnValue {
#if COMPACT_BOARD_TAKEOVER_SERVOS
                if (!staggered_servo::IsReady()) {
                    return false;
                }
                return staggered_servo::EnqueueSetAngles(
                    properties["head_lr"].value<int>(),
                    properties["head_ud"].value<int>(),
                    properties["left_hand"].value<int>(),
                    properties["right_hand"].value<int>());
#else
                g_bio_robot.McpSetAngles(
                    properties["head_lr"].value<int>(),
                    properties["head_ud"].value<int>(),
                    properties["left_hand"].value<int>(),
                    properties["right_hand"].value<int>());
                return true;
#endif
            });

        mcp.AddTool("self.chassis.move",
            "控制底盘5号和6号360度连续旋转履带定时移动。"
            "direction取值: 0=立即停止, 1=前进, 2=后退, 3=原地左转, 4=原地右转；"
            "duration_ms为持续运行毫秒数(300~4000, 默认1200)。",
            PropertyList({
                Property("direction", kPropertyTypeInteger, 1, 0, 4),
                Property("duration_ms", kPropertyTypeInteger, 1200, 300, 4000)
            }),
            [](const PropertyList& properties) -> ReturnValue {
#if COMPACT_BOARD_TAKEOVER_SERVOS
                if (!staggered_servo::IsReady()) {
                    return false;
                }
                return staggered_servo::EnqueueMoveChassis(
                    properties["direction"].value<int>(),
                    properties["duration_ms"].value<int>());
#else
                g_bio_robot.McpMoveChassis(
                    properties["direction"].value<int>(),
                    properties["duration_ms"].value<int>());
                return true;
#endif
            });

        mcp.AddTool("self.servo.do_action",
            "控制机器人做出连贯肢体与360度履带底盘定时动作。action_type取值："
            "1=点头, 2=摇头, 3=举左手, 4=举右手, 5=双手欢呼, "
            "6=底盘前进(1.2秒), 7=底盘后退(1.2秒), 8=原地左转(0.6秒), 9=原地右转(0.6秒), 0=全部立正并立即停车。",
            PropertyList({
                Property("action_type", kPropertyTypeInteger, 0, 9)
            }),
            [](const PropertyList& properties) -> ReturnValue {
#if COMPACT_BOARD_TAKEOVER_SERVOS
                if (!staggered_servo::IsReady()) {
                    return false;
                }
                return staggered_servo::EnqueueAction(properties["action_type"].value<int>());
#else
                g_bio_robot.McpDoAction(properties["action_type"].value<int>());
                return true;
#endif
            });

        mcp.AddTool("self.face.set_mode",
            "控制200x150宽屏发光点阵表情开关与待机配色。enabled(1=开启点阵表情, 0=显示原生界面)；"
            "color_theme(0=青蓝, 1=暖白, 2=樱花粉, 3=薄荷绿, 4=琥珀金, 5=珊瑚红, 6=柔紫, 7=冰蓝)。",
            PropertyList({
                Property("enabled", kPropertyTypeInteger, 1, 0, 1),
                Property("color_theme", kPropertyTypeInteger, 0, 0, 7)
            }),
            [](const PropertyList& properties) -> ReturnValue {
                if (g_matrix_display) {
                    g_matrix_display->SetMatrixEnabled(properties["enabled"].value<int>() != 0);
                    g_matrix_display->SetThemeColor(properties["color_theme"].value<int>());
                }
                return true;
            });

        mcp.AddTool("self.system.set_always_listen",
            "控制机器人是否保持常驻聆听不休眠。enabled(1=保持常驻聆听不休眠, 0=允许休眠待机)。",
            PropertyList({
                Property("enabled", kPropertyTypeInteger, 1, 0, 1)
            }),
            [](const PropertyList& properties) -> ReturnValue {
                g_keep_listening.store(properties["enabled"].value<int>() != 0);
                return true;
            });

        mcp.AddTool("self.bio.get_state",
            "读取机器人当前的亲密度(bond_level)、心情值(mood_score)与办公免打扰状态(focus_mode)，用于带记忆感对话。",
            PropertyList(),
            [](const PropertyList&) -> ReturnValue {
                char buf[128];
                g_bio_robot.BuildStateJson(buf, sizeof(buf));
                return std::string(buf);
            });
    }

public:
    CompactWifiBoardLCD() :
        boot_button_(BOOT_BUTTON_GPIO) {
        g_board_instance = this;
        InitializeSpi();
        InitializeLcdDisplay();
        InitializeButtons();

        if (DISPLAY_BACKLIGHT_PIN != GPIO_NUM_NC) {
            GetBacklight()->RestoreBrightness();
        }

        InitializeBioRobotAndMcp();
    }

    void TriggerWifiConfig() {
        EnterWifiConfigMode();
    }

    virtual Led* GetLed() override {
        static SingleLed led(BUILTIN_LED_GPIO);
        return &led;
    }

    virtual AudioCodec* GetAudioCodec() override {
#ifdef AUDIO_I2S_METHOD_SIMPLEX
        static NoAudioCodecSimplex audio_codec(AUDIO_INPUT_SAMPLE_RATE, AUDIO_OUTPUT_SAMPLE_RATE,
            AUDIO_I2S_SPK_GPIO_BCLK, AUDIO_I2S_SPK_GPIO_LRCK, AUDIO_I2S_SPK_GPIO_DOUT, AUDIO_I2S_MIC_GPIO_SCK, AUDIO_I2S_MIC_GPIO_WS, AUDIO_I2S_MIC_GPIO_DIN);
#else
        static NoAudioCodecDuplex audio_codec(AUDIO_INPUT_SAMPLE_RATE, AUDIO_OUTPUT_SAMPLE_RATE,
            AUDIO_I2S_GPIO_BCLK, AUDIO_I2S_GPIO_WS, AUDIO_I2S_GPIO_DOUT, AUDIO_I2S_GPIO_DIN);
#endif
        return &audio_codec;
    }

    virtual Display* GetDisplay() override {
        return display_;
    }

    virtual Backlight* GetBacklight() override {
        if (DISPLAY_BACKLIGHT_PIN != GPIO_NUM_NC) {
            static PwmBacklight backlight(DISPLAY_BACKLIGHT_PIN, DISPLAY_BACKLIGHT_OUTPUT_INVERT);
            return &backlight;
        }
        return nullptr;
    }
};

static void TriggerBoardWifiConfig() {
    if (g_board_instance) {
        g_board_instance->TriggerWifiConfig();
    }
}

DECLARE_BOARD(CompactWifiBoardLCD);
