#include "bio_robot_core.hpp"

#include <cmath>
#include <cstdio>
#include <cstring>
#include <esp_log.h>
#include <esp_random.h>
#include <esp_timer.h>
#include <nvs.h>
#include <nvs_flash.h>

namespace bio_robot {

static const char* TAG = "BioRobot";
static constexpr uint32_t kPwmMaxDuty = 16383U;  // 14-bit @ 50Hz

// 触摸防粘连武装 + 10秒长按配网 + 红外抗干扰消抖辅助状态（不改动 bio_robot_core.hpp 类结构）
static bool    s_touch_armed             = false;
static int64_t s_touch_low_start_ms      = 0;
static bool    s_touch_hint_8s_fired     = false;
static int64_t s_touch_cooldown_until_ms = 0;
static int     s_ir_l_stable_ticks       = 0;
static int     s_ir_r_stable_ticks       = 0;

// 单机串行防掉电仲裁与 MCP 非阻塞动作宏状态（不改动 bio_robot_core.hpp 类结构）
static bool    s_servo_pin_valid[6]      = {false, false, false, false, false, false};
static bool    s_servo_started[4]        = {false, false, false, false};
static int64_t s_servo_release_at_ms[4]  = {0, 0, 0, 0};
static int     s_servo_req_order[4]      = {0, 0, 0, 0};
static int     s_servo_seq_counter       = 0;
static int     s_active_upper_idx        = -1;     // 当前唯一通电中的上半身舵机(0~3)，-1=空闲
static int64_t s_upper_next_allowed_ms   = 0;      // 上一台卸力后的冷却时间窗
static bool    s_upper_any_busy          = false;  // 供动作宏与 ToF 判断上半身是否空闲
static bool    s_track_busy              = false;  // 供 ToF 判断履带当前是否正在运转
static int8_t  s_single_joint_mask       = -1;     // -1=正常模式；0~3=动作宏单关节放行掩码

// 胸口 VL53L5X V2 多区 ToF 主动凑近手边 & 动态避障状态（不改动 bio_robot_core.hpp 类结构）
static bool    s_tof_interact_enabled      = true;   // 支持 MCP_ACTION 10(开) / 11(关) 实时切换
static bool    s_tof_micro_step            = false;  // 标记下一次 StartTrack 为 ToF 专用短微步(160~300ms，不自动倒车回位)
static float   s_tof_last_dx               = 0.0f;   // 最近一次跟手目标横向偏移 (-1左 ~ +1右)
static float   s_tof_last_head_yaw         = 90.0f;  // 避免跟手时微抖重复驱动头部舵机
static int     s_tof_follow_steps          = 0;      // 单轮跟手累计前进微步数（防掉桌保护）
static int64_t s_tof_step_cooldown_ms      = 0;      // 微步之间的防掉电冷却窗
static int8_t  s_tof_avoid_dir             = 1;      // 避障推荐转向: -1左转, +1右转
static bool    s_tof_avoid_is_panic        = false;  // true=极近障碍先微退, false=转向绕开
static int64_t s_tof_avoid_cooldown_ms     = 0;      // 防杂乱桌面原地反复打转冷却
static int64_t s_tof_suppress_ir_until_ms  = 0;      // ToF 激活期间短暂屏蔽头部双红外防抢舵机
static int64_t s_tof_chat_cooldown_ms      = 0;      // 避免频繁刷屏字幕提示

struct MacroStep {
    int8_t   idx;       // 0=头左右, 1=头上下, 2=左手, 3=右手
    float    deg;
    uint16_t dur_ms;
    uint16_t pause_ms;
};

static constexpr int kMaxMacroSteps = 12;
static MacroStep s_macro_steps[kMaxMacroSteps] = {};
static int       s_macro_step_count   = 0;
static int       s_macro_step_idx     = 0;
static bool      s_macro_active       = false;
static bool      s_macro_waiting_move = false;
static int64_t   s_macro_next_ms      = 0;

static inline float ClampF(float v, float lo, float hi) {
    return (v < lo) ? lo : ((v > hi) ? hi : v);
}

static inline float Smoothstep(float t) {
    t = ClampF(t, 0.0f, 1.0f);
    return t * t * (3.0f - 2.0f * t);
}

static inline int64_t NowMs() {
    return esp_timer_get_time() / 1000LL;
}

static bool IsChannelValid(ledc_channel_t ch) {
    switch (ch) {
        case LEDC_CHANNEL_1: return s_servo_pin_valid[0];
        case LEDC_CHANNEL_2: return s_servo_pin_valid[1];
        case LEDC_CHANNEL_3: return s_servo_pin_valid[2];
        case LEDC_CHANNEL_4: return s_servo_pin_valid[3];
        case LEDC_CHANNEL_5: return s_servo_pin_valid[4];
        case LEDC_CHANNEL_6: return s_servo_pin_valid[5];
        default:             return false;
    }
}

static void ResetMotionPowerState() {
    for (int i = 0; i < 4; ++i) {
        s_servo_started[i]       = false;
        s_servo_release_at_ms[i] = 0;
        s_servo_req_order[i]     = 0;
    }
    s_servo_seq_counter     = 0;
    s_active_upper_idx      = -1;
    s_upper_next_allowed_ms = 0;
    s_upper_any_busy        = false;
    s_track_busy            = false;
    s_single_joint_mask     = -1;
    s_tof_micro_step        = false;
}

static void ClearMacro() {
    s_macro_active       = false;
    s_macro_step_count   = 0;
    s_macro_step_idx     = 0;
    s_macro_waiting_move = false;
    s_macro_next_ms      = 0;
}

static void BeginMacro(const MacroStep* steps, int count, int64_t now_ms) {
    if (!steps || count <= 0) {
        ClearMacro();
        return;
    }
    if (count > kMaxMacroSteps) count = kMaxMacroSteps;
    for (int i = 0; i < count; ++i) {
        s_macro_steps[i] = steps[i];
    }
    s_macro_step_count   = count;
    s_macro_step_idx     = 0;
    s_macro_waiting_move = false;
    s_macro_next_ms      = now_ms;
    s_macro_active       = true;
}

// ============================================================================
// MotionEngine 实现（严格使用 LEDC_TIMER_1 与 CH1~CH6，避开背光 CH0）
// ============================================================================
bool MotionEngine::Init(const RobotPinConfig& pins) {
    ResetMotionPowerState();
    ClearMacro();

    pos_[0] = {LEDC_CHANNEL_1, kHeadYawMinDeg,   kHeadYawMaxDeg,   90.0f, 90.0f, 90.0f, 0, 0, 0, false, false};
    pos_[1] = {LEDC_CHANNEL_2, kHeadPitchMinDeg, kHeadPitchMaxDeg, 90.0f, 90.0f, 90.0f, 0, 0, 0, false, false};
    pos_[2] = {LEDC_CHANNEL_3, kArmMinDeg,       kArmMaxDeg,       90.0f, 90.0f, 90.0f, 0, 0, 0, false, false};
    pos_[3] = {LEDC_CHANNEL_4, kArmMinDeg,       kArmMaxDeg,       90.0f, 90.0f, 90.0f, 0, 0, 0, false, false};
    wheel_l_ch_ = LEDC_CHANNEL_5;
    wheel_r_ch_ = LEDC_CHANNEL_6;

    const gpio_num_t gpios[6] = {
        pins.servo_head_yaw, pins.servo_head_pitch,
        pins.servo_arm_l,    pins.servo_arm_r,
        pins.servo_wheel_l,  pins.servo_wheel_r
    };
    const ledc_channel_t channels[6] = {
        LEDC_CHANNEL_1, LEDC_CHANNEL_2, LEDC_CHANNEL_3,
        LEDC_CHANNEL_4, LEDC_CHANNEL_5, LEDC_CHANNEL_6
    };

    bool any_valid = false;
    for (int i = 0; i < 6; ++i) {
        s_servo_pin_valid[i] = (gpios[i] != GPIO_NUM_NC);
        if (s_servo_pin_valid[i]) any_valid = true;
    }

    if (!any_valid) {
        ESP_LOGW(TAG, "All 6 servo pins are GPIO_NUM_NC; MotionEngine bypassed");
        return true;
    }

    ledc_timer_config_t timer_cfg = {};
    timer_cfg.speed_mode      = LEDC_LOW_SPEED_MODE;
    timer_cfg.duty_resolution = LEDC_TIMER_14_BIT;
    timer_cfg.timer_num       = LEDC_TIMER_1;
    timer_cfg.freq_hz         = 50;
    timer_cfg.clk_cfg         = LEDC_AUTO_CLK;
    if (ledc_timer_config(&timer_cfg) != ESP_OK) {
        ESP_LOGE(TAG, "LEDC_TIMER_1 init failed");
        return false;
    }

    for (int i = 0; i < 6; ++i) {
        if (!s_servo_pin_valid[i]) {
            ESP_LOGW(TAG, "Servo %d pin is GPIO_NUM_NC, skipped", i + 1);
            continue;
        }
        // 先复位引脚复用功能（清除 GPIO 3 默认 JTAG），再绑定 LEDC PWM
        gpio_reset_pin(gpios[i]);
        ledc_channel_config_t ch_cfg = {};
        ch_cfg.gpio_num   = gpios[i];
        ch_cfg.speed_mode = LEDC_LOW_SPEED_MODE;
        ch_cfg.channel    = channels[i];
        ch_cfg.timer_sel  = LEDC_TIMER_1;
        ch_cfg.duty       = 0;
        ch_cfg.hpoint     = 0;
        if (ledc_channel_config(&ch_cfg) != ESP_OK) {
            ESP_LOGE(TAG, "LEDC channel %d init failed", i + 1);
            return false;
        }
    }

    DetachChannel(wheel_l_ch_);
    DetachChannel(wheel_r_ch_);
    return true;
}

void MotionEngine::BootCenterStaggered() {
    ResetMotionPowerState();
    // 加强开机防浪涌策略：1~4号逐个归中 90°（留足到位时间）后立即卸力并冷却，5/6号保持断电静默
    for (int i = 0; i < 4; ++i) {
        if (!s_servo_pin_valid[i]) continue;
        WriteAngle(pos_[i].ch, 90.0f);
        pos_[i].cur_deg    = 90.0f;
        pos_[i].target_deg = 90.0f;
        pos_[i].moving     = false;
        pos_[i].attached   = false;
        vTaskDelay(pdMS_TO_TICKS(280));
        DetachChannel(pos_[i].ch);
        vTaskDelay(pdMS_TO_TICKS(100));
    }
    DetachChannel(wheel_l_ch_);
    DetachChannel(wheel_r_ch_);
    s_tof_last_head_yaw     = 90.0f;
    s_upper_next_allowed_ms = NowMs() + 100;
}

void MotionEngine::WriteAngle(ledc_channel_t ch, float deg) {
    if (!IsChannelValid(ch)) return;
    deg = ClampF(deg, 0.0f, 180.0f);
    uint32_t pulse_us = static_cast<uint32_t>(500.0f + (deg / 180.0f) * 2000.0f);
    uint32_t duty = (pulse_us * kPwmMaxDuty) / 20000U;
    ledc_set_duty(LEDC_LOW_SPEED_MODE, ch, duty);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, ch);
}

void MotionEngine::DetachChannel(ledc_channel_t ch) {
    if (!IsChannelValid(ch)) return;
    ledc_set_duty(LEDC_LOW_SPEED_MODE, ch, 0);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, ch);
}

void MotionEngine::SetTarget(int idx, float deg, uint32_t duration_ms, uint32_t stagger_ms, int64_t now_ms) {
    if (s_single_joint_mask >= 0 && idx != s_single_joint_mask) return;
    if (idx < 0 || idx >= 4 || !s_servo_pin_valid[idx]) return;
    auto& p = pos_[idx];
    float clamped = ClampF(deg, p.min_deg, p.max_deg);
    if (fabsf(clamped - p.cur_deg) < 0.8f && !p.moving) {
        return;
    }

    // 若重新指令的正是当前通电中的舵机，先卸力留 20ms 缓冲再重规划，避免反向急刹尖峰
    if (s_active_upper_idx == idx) {
        DetachChannel(p.ch);
        p.attached                 = false;
        s_servo_release_at_ms[idx] = 0;
        s_active_upper_idx         = -1;
        s_upper_next_allowed_ms    = now_ms + 20;
    }

    p.start_deg                = p.cur_deg;
    p.target_deg               = clamped;
    p.start_ms                 = now_ms + static_cast<int64_t>(stagger_ms);
    p.duration_ms              = (duration_ms < 80U) ? 80U : duration_ms;
    p.moving                   = true;
    p.attached                 = false;
    s_servo_started[idx]       = false;
    s_servo_release_at_ms[idx] = 0;
    s_servo_req_order[idx]     = ++s_servo_seq_counter;
    s_upper_any_busy           = true;
}

void MotionEngine::MoveHead(float yaw_deg, float pitch_deg, uint32_t duration_ms, int64_t now_ms) {
    // Tick() 内单槽仲裁会强制同一时刻仅 1 台通电；stagger_ms 用于保证先后顺序
    SetTarget(0, yaw_deg,   duration_ms, 0, now_ms);
    SetTarget(1, pitch_deg, duration_ms, (s_single_joint_mask == 1) ? 0 : 10, now_ms);
}

void MotionEngine::MoveArms(float left_deg, float right_deg, uint32_t duration_ms, int64_t now_ms) {
    SetTarget(2, left_deg,  duration_ms, (s_single_joint_mask == 2) ? 0 : 20, now_ms);
    SetTarget(3, right_deg, duration_ms, (s_single_joint_mask == 3) ? 0 : 30, now_ms);
}

void MotionEngine::MoveAllUpper(float yaw, float pitch, float arm_l, float arm_r,
                                uint32_t duration_ms, int64_t now_ms) {
    // 4 路串行执行，适当收紧单关节时长防止整套动作拖太久
    uint32_t per_joint_ms = (duration_ms > 320U) ? 300U : duration_ms;
    MoveHead(yaw, pitch, per_joint_ms, now_ms);
    MoveArms(arm_l, arm_r, per_joint_ms, now_ms);
}

int MotionEngine::CalcTrack360Angle(bool is_left, int dir_sign, int speed_offset) const {
    int stop_angle = is_left ? kGearLeftStopAngle : kGearRightStopAngle;
    if (dir_sign == 0 || speed_offset <= 0) return stop_angle;
    bool invert = is_left ? kGearLeftInvert : kGearRightInvert;
    int actual_dir = invert ? -dir_sign : dir_sign;
    int val = stop_angle + actual_dir * speed_offset;
    if (val < 0) val = 0;
    if (val > 180) val = 180;
    return val;
}

void MotionEngine::StartTrack(TrackMode mode, uint32_t duration_ms, int speed_offset, bool auto_return) {
    const bool is_tof_micro = s_tof_micro_step;
    s_tof_micro_step = false;

    StopTrack();
    if (mode == TrackMode::STOP || duration_ms == 0U) {
        if (!auto_return) net_forward_ms_ = 0;
        return;
    }

    if (is_tof_micro) {
        // 胸口 ToF 凑近手/避障专用短微步（160~300ms），不写入原点回位补偿
        net_forward_ms_ = 0;
        if (duration_ms < 160U) duration_ms = 160U;
        if (duration_ms > 300U) duration_ms = 300U;
    } else if (auto_return) {
        // Bio-FSM 桌面微步强制单次限幅 <= 250ms，杜绝掉桌风险
        if (duration_ms > 250U) duration_ms = 250U;
        if (duration_ms < 120U) duration_ms = 120U;
        if (mode == TrackMode::FORWARD) {
            net_forward_ms_ += static_cast<int32_t>(duration_ms);
        } else if (mode == TrackMode::BACKWARD) {
            net_forward_ms_ -= static_cast<int32_t>(duration_ms);
        }
    } else {
        // MCP 主动语音指令移动：清除微步原点记忆，允许 300~4000ms
        net_forward_ms_ = 0;
        if (duration_ms < 300U) duration_ms = 300U;
        if (duration_ms > 4000U) duration_ms = 4000U;
    }

    track_mode_         = mode;
    track_speed_target_ = speed_offset;
    track_total_ticks_  = static_cast<int>(duration_ms / 20U);
    if (track_total_ticks_ < 6) track_total_ticks_ = 6;
    track_stagger_ticks_ = track_total_ticks_ / 3;
    if (track_stagger_ticks_ > kGearMaxStaggerTick) {
        track_stagger_ticks_ = kGearMaxStaggerTick;
    }
    // 至少错开 3 个周期(60ms)，避免左右履带同时在起振瞬间叠加电流
    if (track_stagger_ticks_ < 3 && track_total_ticks_ >= 9) {
        track_stagger_ticks_ = 3;
    }
    track_tick_    = 0;
    left_cur_spd_  = 0;
    right_cur_spd_ = 0;
    track_active_  = true;
    s_track_busy   = true;
}

void MotionEngine::ReturnWheelOrigin() {
    if (net_forward_ms_ > 40) {
        uint32_t comp = static_cast<uint32_t>(net_forward_ms_);
        net_forward_ms_ = 0;
        StartTrack(TrackMode::BACKWARD, comp, kGearMicroSpeed, true);
        net_forward_ms_ = 0;  // 补偿后归零
    } else if (net_forward_ms_ < -40) {
        uint32_t comp = static_cast<uint32_t>(-net_forward_ms_);
        net_forward_ms_ = 0;
        StartTrack(TrackMode::FORWARD, comp, kGearMicroSpeed, true);
        net_forward_ms_ = 0;
    }
}

void MotionEngine::StopTrack() {
    track_active_  = false;
    s_track_busy   = false;
    track_mode_    = TrackMode::STOP;
    left_cur_spd_  = 0;
    right_cur_spd_ = 0;
    DetachChannel(wheel_l_ch_);
    DetachChannel(wheel_r_ch_);
}

void MotionEngine::EmergencyStopAll() {
    ClearMacro();
    for (int i = 0; i < 4; ++i) {
        pos_[i].moving   = false;
        pos_[i].attached = false;
        DetachChannel(pos_[i].ch);
    }
    StopTrack();
    net_forward_ms_ = 0;
    ResetMotionPowerState();
    s_upper_next_allowed_ms = NowMs() + 40;
}

void MotionEngine::Tick(int64_t now_ms) {
    // 1. 上半身 1~4 号严格单机串行调度（同一时刻最多仅 1 台舵机通电）
    bool any_upper_pending = false;
    for (int i = 0; i < 4; ++i) {
        if (pos_[i].moving) {
            any_upper_pending = true;
            break;
        }
    }

    if (s_active_upper_idx >= 0) {
        int idx = s_active_upper_idx;
        auto& p = pos_[idx];
        if (p.moving) {
            float t = static_cast<float>(now_ms - p.start_ms) / static_cast<float>(p.duration_ms);
            float e = Smoothstep(t);
            p.cur_deg = p.start_deg + (p.target_deg - p.start_deg) * e;
            WriteAngle(p.ch, p.cur_deg);
            p.last_active_ms = now_ms;
            if (t >= 1.0f) {
                p.cur_deg                  = p.target_deg;
                p.moving                   = false;
                s_servo_started[idx]       = false;
                s_servo_release_at_ms[idx] = now_ms + 60;  // 到位稳 60ms 后立刻卸力
            }
        } else if (s_servo_release_at_ms[idx] == 0 || now_ms >= s_servo_release_at_ms[idx]) {
            // 立刻断 PWM 卸力，再冷却 50ms 才允许下一台启动
            DetachChannel(p.ch);
            p.attached                 = false;
            s_servo_release_at_ms[idx] = 0;
            s_active_upper_idx         = -1;
            s_upper_next_allowed_ms    = now_ms + 50;
        }
    } else if (any_upper_pending && now_ms >= s_upper_next_allowed_ms &&
               (!track_active_ || track_tick_ == 0)) {
        // 挑出最早排队的那 1 台舵机授予通电权限
        int best = -1;
        for (int i = 0; i < 4; ++i) {
            if (!pos_[i].moving || s_servo_started[i] || now_ms < pos_[i].start_ms) continue;
            if (best < 0 ||
                pos_[i].start_ms < pos_[best].start_ms ||
                (pos_[i].start_ms == pos_[best].start_ms &&
                 s_servo_req_order[i] < s_servo_req_order[best])) {
                best = i;
            }
        }
        if (best >= 0) {
            auto& p = pos_[best];
            p.start_ms            = now_ms;
            p.start_deg           = p.cur_deg;
            p.attached            = true;
            s_servo_started[best] = true;
            s_active_upper_idx    = best;
            WriteAngle(p.ch, p.cur_deg);
            p.last_active_ms      = now_ms;
        }
    }

    s_upper_any_busy = (s_active_upper_idx >= 0 || any_upper_pending);

    // 2. 底盘 5/6 号 360° 错峰软启动 + 软减速停机（未起步前等待上半身卸力冷却）
    if (track_active_) {
        if (track_tick_ == 0 &&
            (s_active_upper_idx >= 0 || any_upper_pending || now_ms < s_upper_next_allowed_ms)) {
            return;
        }

        int dirL = 0, dirR = 0;
        switch (track_mode_) {
            case TrackMode::FORWARD:    dirL =  1; dirR =  1; break;
            case TrackMode::BACKWARD:   dirL = -1; dirR = -1; break;
            case TrackMode::TURN_LEFT:  dirL = -1; dirR =  1; break;
            case TrackMode::TURN_RIGHT: dirL =  1; dirR = -1; break;
            default: break;
        }

        const int ramp_step     = (static_cast<int>(kGearRampStep) > 0) ? static_cast<int>(kGearRampStep) : 5;
        const int left_end_tick = track_total_ticks_ - track_stagger_ticks_;

        if (track_tick_ < left_end_tick && s_servo_pin_valid[4]) {
            int ticks_left = left_end_tick - track_tick_;
            int cap = (ticks_left <= 3) ? ((track_speed_target_ * ticks_left) / 4) : track_speed_target_;
            if (cap < ramp_step) cap = ramp_step;
            if (left_cur_spd_ < cap) {
                left_cur_spd_ += ramp_step;
                if (left_cur_spd_ > cap) left_cur_spd_ = cap;
            } else if (left_cur_spd_ > cap) {
                left_cur_spd_ = cap;
            }
            WriteAngle(wheel_l_ch_, static_cast<float>(CalcTrack360Angle(true, dirL, left_cur_spd_)));
        } else if (left_cur_spd_ > 0) {
            DetachChannel(wheel_l_ch_);
            left_cur_spd_ = 0;
        }

        if (track_tick_ >= track_stagger_ticks_ && track_tick_ < track_total_ticks_ && s_servo_pin_valid[5]) {
            int ticks_left = track_total_ticks_ - track_tick_;
            int cap = (ticks_left <= 3) ? ((track_speed_target_ * ticks_left) / 4) : track_speed_target_;
            if (cap < ramp_step) cap = ramp_step;
            if (right_cur_spd_ < cap) {
                right_cur_spd_ += ramp_step;
                if (right_cur_spd_ > cap) right_cur_spd_ = cap;
            } else if (right_cur_spd_ > cap) {
                right_cur_spd_ = cap;
            }
            WriteAngle(wheel_r_ch_, static_cast<float>(CalcTrack360Angle(false, dirR, right_cur_spd_)));
        } else if (right_cur_spd_ > 0) {
            DetachChannel(wheel_r_ch_);
            right_cur_spd_ = 0;
        }

        track_tick_++;
        if (track_tick_ >= track_total_ticks_) {
            StopTrack();
            s_upper_next_allowed_ms = now_ms + 60;
        }
    }
    s_track_busy = track_active_;
}

// ============================================================================
// BioRobotController 核心状态机实现
// ============================================================================
bool BioRobotController::Init(const RobotPinConfig& pins) {
    pins_ = pins;
    if (!motion_.Init(pins_)) return false;

    // 头顶 TTP223：高电平触发，内部下拉
    gpio_config_t io = {};
    io.intr_type    = GPIO_INTR_DISABLE;
    io.mode         = GPIO_MODE_INPUT;
    io.pin_bit_mask = (1ULL << pins_.touch_ttp223);
    io.pull_down_en = GPIO_PULLDOWN_ENABLE;
    io.pull_up_en   = GPIO_PULLUP_DISABLE;
    gpio_config(&io);

    // 左右双红外：低电平触发，内部上拉
    io.pin_bit_mask = (1ULL << pins_.ir_left) | (1ULL << pins_.ir_right);
    io.pull_down_en = GPIO_PULLDOWN_DISABLE;
    io.pull_up_en   = GPIO_PULLUP_ENABLE;
    gpio_config(&io);

    // 初始化防粘连触摸、红外消抖与 ToF 互动状态
    s_touch_armed              = false;
    s_touch_low_start_ms       = 0;
    s_touch_hint_8s_fired      = false;
    s_touch_cooldown_until_ms  = 0;
    s_ir_l_stable_ticks        = 0;
    s_ir_r_stable_ticks        = 0;
    s_tof_interact_enabled     = true;
    s_tof_micro_step           = false;
    s_tof_last_dx              = 0.0f;
    s_tof_last_head_yaw        = 90.0f;
    s_tof_follow_steps         = 0;
    s_tof_step_cooldown_ms     = 0;
    s_tof_avoid_dir            = 1;
    s_tof_avoid_is_panic       = false;
    s_tof_avoid_cooldown_ms    = 0;
    s_tof_suppress_ir_until_ms = 0;
    s_tof_chat_cooldown_ms     = 0;

    cmd_queue_ = xQueueCreate(16, sizeof(ExtCmd));
    LoadMemoryFromNvs();

    int64_t now = NowMs();
    last_interact_ms_ = now;
    next_curious_ms_  = now + 180000;  // 首次无声张望 3 分钟后
    ESP_LOGI(TAG, "V1+ToF BioRobot Core ready (bond=%ld, mood=%ld, focus=%ld)",
             static_cast<long>(mem_.bond_level),
             static_cast<long>(mem_.mood_score),
             static_cast<long>(mem_.focus_mode));
    return (cmd_queue_ != nullptr);
}

bool BioRobotController::StartTask(BaseType_t core_id, UBaseType_t priority) {
    return xTaskCreatePinnedToCore(TaskEntry, "bio_fsm_50hz", 4096, this, priority,
                                   &task_handle_, core_id) == pdPASS;
}

void BioRobotController::TaskEntry(void* arg) {
    static_cast<BioRobotController*>(arg)->Loop50Hz();
}

void BioRobotController::Loop50Hz() {
    // 等待系统 Wi-Fi 与屏幕启动稳定后再错峰归中，避开上电电流峰值
    vTaskDelay(pdMS_TO_TICKS(2800));
    motion_.BootCenterStaggered();

    while (true) {
        int64_t now = NowMs();
        SysState sys_state = bridge_ ? bridge_->GetSysState() : SysState::IDLE;

        // 启动或配网态下重置触摸武装与红外消抖，防止退出配网瞬间误触发
        if (sys_state == SysState::STARTING || sys_state == SysState::WIFI_CONFIG) {
            idle_listen_start_    = 0;
            s_touch_armed         = false;
            s_touch_low_start_ms  = 0;
            s_touch_hint_8s_fired = false;
            touch_prev_           = false;
            touch_purr_fired_     = false;
            touch_hint_fired_     = false;
            touch_wifi_fired_     = false;
            s_ir_l_stable_ticks   = 0;
            s_ir_r_stable_ticks   = 0;
            motion_.Tick(now);
            vTaskDelay(pdMS_TO_TICKS(20));
            continue;
        }

        // 0. 防粘连触摸检测（含短拍/双击免打扰/揉摸呼噜/长按 10 秒进入 Wi-Fi 配网）
        PollTouchWithWifiConfig(now, sys_state);

        // 监测从 Idle 切入 Connecting/Listening 时的瞬时反射
        if (last_sys_state_ != sys_state) {
            if (sys_state == SysState::CONNECTING && !safety_locked_) {
                TryPreempt(Priority::P3_CLOUD_EMOTE, BehaviorId::THINK_MASK, 4000, now);
            } else if (sys_state == SysState::LISTENING && last_sys_state_ == SysState::IDLE && !safety_locked_) {
                if (mem_.focus_mode == 0) {
                    TryPreempt(Priority::P2_VOICE_REFLEX, BehaviorId::REFLEX_WAKE, 900, now);
                }
            }
            last_sys_state_ = sys_state;
        }

        // 1. 消费外部队列指令（云端情绪、电量、MCP 主动控制）
        PollExternalCommands(now);

        // 2. 六轴 IMU 全程 50Hz 采样（保证说话/行走时重力滤波连续，侧翻立即停机）+ ToF/红外视觉轮询
        if (!safety_locked_) {
            bool imu_preempted = false;
            if (imu_) {
                ImuGesture g = imu_->PollGesture(now);
                if (g == ImuGesture::TIP_OVER) {
                    motion_.EmergencyStopAll();
                    TryPreempt(Priority::P0_SAFETY, BehaviorId::SAFETY_LOCK, 2200, now);
                    EmitEmotion(EmotionExpr::SURPRISED, 0.0f);
                    if (bridge_) bridge_->OnChatMessage("哎呀我倒啦，扶我起来~");
                    imu_preempted = true;
                } else if (sys_state == SysState::IDLE || sys_state == SysState::LISTENING) {
                    if (g == ImuGesture::PICK_UP) {
                        last_interact_ms_ = now;
                        TryPreempt(Priority::P1_PHYSICAL, BehaviorId::IMU_PICKUP, 1800, now);
                        if (bridge_) bridge_->OnChatMessage("哇，被抱起来啦~");
                        imu_preempted = true;
                    } else if (g == ImuGesture::SHAKE_DIZZY) {
                        last_interact_ms_ = now;
                        mem_.mood_score = (mem_.mood_score > -50) ? (mem_.mood_score - 3) : -50;
                        TryPreempt(Priority::P1_PHYSICAL, BehaviorId::IMU_DIZZY, 2800, now);
                        if (bridge_) bridge_->OnChatMessage("别晃啦，头好晕呀~");
                        imu_preempted = true;
                    } else if (g == ImuGesture::DESK_TAP) {
                        last_interact_ms_ = now;
                        TryPreempt(Priority::P2_VOICE_REFLEX, BehaviorId::REFLEX_WAKE, 1200, now);
                        imu_preempted = true;
                    }
                }
            }

            if (!imu_preempted && (sys_state == SysState::IDLE || sys_state == SysState::LISTENING)) {
                PollSensorsAndVision(now);
            } else if (sys_state != SysState::IDLE && sys_state != SysState::LISTENING) {
                s_ir_l_stable_ticks = 0;
                s_ir_r_stable_ticks = 0;
            }
            UpdateBehaviorPlayback(now);
            UpdateAmbientAndCare(now, sys_state);
        }

        // 3. 50Hz 舵机单机串行调度与履带软启动步进
        motion_.Tick(now);

        // 4. 每 60 秒低频落盘 NVS 长期记忆
        if ((now - last_nvs_save_ms_) > 60000) {
            SaveMemoryToNvs();
            last_nvs_save_ms_ = now;
        }

        vTaskDelay(pdMS_TO_TICKS(20));  // 50Hz
    }
}

void BioRobotController::NotifyCloudMoodTag(const char* mood_tag) {
    if (!mood_tag || !cmd_queue_) return;
    int16_t code = 0;
    if (std::strstr(mood_tag, "happy") || std::strstr(mood_tag, "laugh") || std::strstr(mood_tag, "funny")) {
        code = 1;
    } else if (std::strstr(mood_tag, "sad") || std::strstr(mood_tag, "cry")) {
        code = 2;
    } else if (std::strstr(mood_tag, "lov") || std::strstr(mood_tag, "kiss") || std::strstr(mood_tag, "shy")) {
        code = 3;
    } else if (std::strstr(mood_tag, "think") || std::strstr(mood_tag, "confus")) {
        code = 4;
    } else if (std::strstr(mood_tag, "surpris") || std::strstr(mood_tag, "shock")) {
        code = 5;
    }
    if (code == 0) return;
    ExtCmd cmd{ExtCmd::CLOUD_MOOD, code, 0, 0, 0};
    xQueueSend(cmd_queue_, &cmd, 0);
}

void BioRobotController::NotifyBatteryVoltage(float volts) {
    if (!cmd_queue_) return;
    ExtCmd cmd{ExtCmd::BATTERY_V, static_cast<int16_t>(volts * 100.0f), 0, 0, 0};
    xQueueSend(cmd_queue_, &cmd, 0);
}

void BioRobotController::McpSetAngles(int head_lr, int head_ud, int left_hand, int right_hand) {
    if (!cmd_queue_) return;
    ExtCmd cmd{ExtCmd::MCP_ANGLES,
               static_cast<int16_t>(head_lr), static_cast<int16_t>(head_ud),
               static_cast<int16_t>(left_hand), static_cast<int16_t>(right_hand)};
    xQueueSend(cmd_queue_, &cmd, 0);
}

void BioRobotController::McpMoveChassis(int direction, int duration_ms) {
    if (!cmd_queue_) return;
    ExtCmd cmd{ExtCmd::MCP_CHASSIS, static_cast<int16_t>(direction), static_cast<int16_t>(duration_ms), 0, 0};
    xQueueSend(cmd_queue_, &cmd, 0);
}

void BioRobotController::McpDoAction(int action_type) {
    if (!cmd_queue_) return;
    ExtCmd cmd{ExtCmd::MCP_ACTION, static_cast<int16_t>(action_type), 0, 0, 0};
    xQueueSend(cmd_queue_, &cmd, 0);
}

void BioRobotController::PollExternalCommands(int64_t now_ms) {
    ExtCmd cmd;
    while (xQueueReceive(cmd_queue_, &cmd, 0) == pdTRUE) {
        if (cmd.type == ExtCmd::BATTERY_V) {
            if (cmd.a < 710) {  // < 7.10V 触发 P0 锁舵机保护
                safety_locked_ = true;
                motion_.EmergencyStopAll();
                cur_prio_ = Priority::P0_SAFETY;
                cur_behavior_ = BehaviorId::SAFETY_LOCK;
                EmitEmotion(EmotionExpr::SLEEPY, 0.0f);
                if (bridge_) bridge_->OnChatMessage("电量偏低，请充电~");
            }
            continue;
        }
        if (safety_locked_) continue;

        switch (cmd.type) {
            case ExtCmd::CLOUD_MOOD:
                last_interact_ms_ = now_ms;
                mem_.bond_level = (mem_.bond_level < 100) ? (mem_.bond_level + 1) : 100;
                if (cmd.a == 1)      TryPreempt(Priority::P3_CLOUD_EMOTE, BehaviorId::MOOD_HAPPY,     2400, now_ms);
                else if (cmd.a == 2) TryPreempt(Priority::P3_CLOUD_EMOTE, BehaviorId::MOOD_SAD,       2600, now_ms);
                else if (cmd.a == 3) TryPreempt(Priority::P3_CLOUD_EMOTE, BehaviorId::GESTURE_SHY,    2200, now_ms);
                else if (cmd.a == 4) TryPreempt(Priority::P3_CLOUD_EMOTE, BehaviorId::THINK_MASK,     3200, now_ms);
                else if (cmd.a == 5) TryPreempt(Priority::P3_CLOUD_EMOTE, BehaviorId::MOOD_SURPRISED, 2000, now_ms);
                break;

            case ExtCmd::MCP_ANGLES:
                last_interact_ms_ = now_ms;
                if (TryPreempt(Priority::P3_CLOUD_EMOTE, BehaviorId::MCP_MANUAL, 3200, now_ms)) {
                    motion_.MoveAllUpper(cmd.a, cmd.b, cmd.c, cmd.d, 300, now_ms);
                }
                break;

            case ExtCmd::MCP_CHASSIS:
                last_interact_ms_ = now_ms;
                if (cmd.a == 0 || cmd.b <= 0) {
                    motion_.EmergencyStopAll();
                } else if (TryPreempt(Priority::P3_CLOUD_EMOTE, BehaviorId::MCP_MANUAL,
                                      static_cast<uint32_t>(cmd.b + 500), now_ms)) {
                    motion_.EmergencyStopAll();
                    motion_.StartTrack(static_cast<TrackMode>(cmd.a),
                                       static_cast<uint32_t>(cmd.b), kGearManualSpeed, false);
                }
                break;

            case ExtCmd::MCP_ACTION: {
                // 10 = 开启胸口 ToF 跟手与避障，11 = 关闭胸口 ToF 跟手与避障（不打断其他非 ToF 动作）
                if (cmd.a == 10) {
                    s_tof_interact_enabled = true;
                    s_tof_follow_steps     = 0;
                    if (bridge_) bridge_->OnChatMessage("已开启胸口跟手与避障~");
                    break;
                }
                if (cmd.a == 11) {
                    s_tof_interact_enabled = false;
                    s_tof_follow_steps     = 0;
                    if (cur_behavior_ == BehaviorId::TOF_HAND_FOLLOW ||
                        cur_behavior_ == BehaviorId::TOF_HAND_ARRIVED ||
                        cur_behavior_ == BehaviorId::TOF_OBSTACLE_AVOID) {
                        motion_.StopTrack();
                        cur_prio_ = Priority::P4_AMBIENT_CARE;
                        EnterBehavior(BehaviorId::IDLE_BREATHE, now_ms);
                    }
                    if (bridge_) bridge_->OnChatMessage("已关闭胸口跟手与避障");
                    break;
                }

                last_interact_ms_ = now_ms;
                uint32_t hold_ms = (cmd.a == 5) ? 5000U : 3000U;
                if (TryPreempt(Priority::P3_CLOUD_EMOTE, BehaviorId::MCP_MANUAL, hold_ms, now_ms)) {
                    motion_.EmergencyStopAll();
                    switch (cmd.a) {
                        case 1: {  // 点头（两次并回正卸力）
                            const MacroStep steps[] = {
                                {1, ClampF(108.0f, kHeadPitchMinDeg, kHeadPitchMaxDeg), 240, 30},
                                {1, ClampF(74.0f,  kHeadPitchMinDeg, kHeadPitchMaxDeg), 260, 30},
                                {1, ClampF(108.0f, kHeadPitchMinDeg, kHeadPitchMaxDeg), 260, 30},
                                {1, ClampF(74.0f,  kHeadPitchMinDeg, kHeadPitchMaxDeg), 260, 30},
                                {1, 90.0f, 240, 0},
                            };
                            BeginMacro(steps, 5, now_ms);
                            break;
                        }
                        case 2: {  // 摇头（左右摆动并回正卸力）
                            const MacroStep steps[] = {
                                {0, ClampF(55.0f,  kHeadYawMinDeg, kHeadYawMaxDeg), 260, 30},
                                {0, ClampF(125.0f, kHeadYawMinDeg, kHeadYawMaxDeg), 300, 30},
                                {0, ClampF(55.0f,  kHeadYawMinDeg, kHeadYawMaxDeg), 300, 30},
                                {0, ClampF(125.0f, kHeadYawMinDeg, kHeadYawMaxDeg), 300, 30},
                                {0, 90.0f, 260, 0},
                            };
                            BeginMacro(steps, 5, now_ms);
                            break;
                        }
                        case 3: {  // 举左手挥动并回正
                            const MacroStep steps[] = {
                                {2, ClampF(148.0f, kArmMinDeg, kArmMaxDeg), 260, 40},
                                {2, ClampF(112.0f, kArmMinDeg, kArmMaxDeg), 220, 30},
                                {2, ClampF(148.0f, kArmMinDeg, kArmMaxDeg), 220, 60},
                                {2, 90.0f, 260, 0},
                            };
                            BeginMacro(steps, 4, now_ms);
                            break;
                        }
                        case 4: {  // 举右手挥动并回正
                            const MacroStep steps[] = {
                                {3, ClampF(32.0f, kArmMinDeg, kArmMaxDeg), 260, 40},
                                {3, ClampF(68.0f, kArmMinDeg, kArmMaxDeg), 220, 30},
                                {3, ClampF(32.0f, kArmMinDeg, kArmMaxDeg), 220, 60},
                                {3, 90.0f, 260, 0},
                            };
                            BeginMacro(steps, 4, now_ms);
                            break;
                        }
                        case 5: {  // 双手欢呼（严格单机交替错峰，电流不叠加）
                            const MacroStep steps[] = {
                                {1, ClampF(74.0f,  kHeadPitchMinDeg, kHeadPitchMaxDeg), 220, 20},
                                {2, ClampF(148.0f, kArmMinDeg, kArmMaxDeg), 240, 20},
                                {3, ClampF(32.0f,  kArmMinDeg, kArmMaxDeg), 240, 20},
                                {2, ClampF(112.0f, kArmMinDeg, kArmMaxDeg), 180, 15},
                                {3, ClampF(68.0f,  kArmMinDeg, kArmMaxDeg), 180, 15},
                                {2, ClampF(148.0f, kArmMinDeg, kArmMaxDeg), 180, 15},
                                {3, ClampF(32.0f,  kArmMinDeg, kArmMaxDeg), 180, 40},
                                {1, 90.0f, 220, 15},
                                {2, 90.0f, 240, 15},
                                {3, 90.0f, 240, 0},
                            };
                            BeginMacro(steps, 10, now_ms);
                            break;
                        }
                        case 6: motion_.StartTrack(TrackMode::FORWARD,    1200, kGearManualSpeed, false); break;
                        case 7: motion_.StartTrack(TrackMode::BACKWARD,   1200, kGearManualSpeed, false); break;
                        case 8: motion_.StartTrack(TrackMode::TURN_LEFT,   600, kGearManualSpeed, false); break;
                        case 9: motion_.StartTrack(TrackMode::TURN_RIGHT,  600, kGearManualSpeed, false); break;
                        case 0:
                        default:
                            motion_.MoveAllUpper(90.0f, 90.0f, 90.0f, 90.0f, 300, now_ms);
                            break;
                    }
                }
                break;
            }

            default:
                break;
        }
    }
}

void BioRobotController::PollTouchWithWifiConfig(int64_t now_ms, SysState sys_state) {
    bool touch_now = (gpio_get_level(pins_.touch_ttp223) == 1);

    // 防粘连武装：开机或配网退出后，必须连续检测到 200ms 低电平才武装
    // 若 TTP223 上电卡高电平或误焊自锁，不会触发 10 秒配网也不会屏蔽红外与舵机
    if (!s_touch_armed) {
        if (!touch_now) {
            if (s_touch_low_start_ms == 0) s_touch_low_start_ms = now_ms;
            if ((now_ms - s_touch_low_start_ms) >= 200) {
                s_touch_armed = true;
            }
        } else {
            s_touch_low_start_ms = 0;
        }
        touch_prev_ = false;
        return;
    }

    if (touch_now) {
        s_touch_low_start_ms = 0;
        if (!touch_prev_) {
            touch_down_ms_        = now_ms;
            touch_purr_fired_     = false;
            touch_hint_fired_     = false;
            s_touch_hint_8s_fired = false;
            touch_wifi_fired_     = false;
        }
        int64_t held_ms = now_ms - touch_down_ms_;

        // 1. 持续揉摸区间（0.65s ~ 2.8s）：触发治愈眯眼呼噜
        if (held_ms >= 650 && held_ms < 2800 && !touch_purr_fired_ &&
            now_ms >= s_touch_cooldown_until_ms && !safety_locked_) {
            touch_purr_fired_ = true;
            s_touch_cooldown_until_ms = now_ms + 2000;
            last_interact_ms_ = now_ms;
            mem_.bond_level = (mem_.bond_level < 100) ? (mem_.bond_level + 2) : 100;
            mem_.mood_score = (mem_.mood_score < 50)  ? (mem_.mood_score + 4) : 50;
            TryPreempt(Priority::P1_PHYSICAL, BehaviorId::TOUCH_PURR, 2200, now_ms);
            if (bridge_) bridge_->OnChatMessage("好舒服呀，继续摸摸~");
        }

        // 2. 长按满 5.0 秒：首段倒计时提示
        if (held_ms >= 5000 && !touch_hint_fired_) {
            touch_hint_fired_ = true;
            if (bridge_) bridge_->OnChatMessage("继续按住5秒进入WiFi配网...");
        }

        // 3. 长按满 8.0 秒：末段倒计时提示
        if (held_ms >= 8000 && !s_touch_hint_8s_fired) {
            s_touch_hint_8s_fired = true;
            if (bridge_) bridge_->OnChatMessage("再按2秒进入WiFi配网...");
        }

        // 4. 长按满 10.0 秒：全机回中并触发 Wi-Fi 配网，同时立即解除武装防重入
        if (held_ms >= 10000 && !touch_wifi_fired_) {
            touch_wifi_fired_ = true;
            s_touch_armed = false;
            s_touch_low_start_ms = 0;
            ClearMacro();
            motion_.StopTrack();
            motion_.MoveAllUpper(90.0f, 90.0f, 90.0f, 90.0f, 300, now_ms);
            if (bridge_) {
                bridge_->OnChatMessage("正在进入WiFi配网模式...");
                bridge_->OnRequestWifiConfig();
            }
        }
    } else if (touch_prev_) {
        int64_t held_ms = now_ms - touch_down_ms_;
        // 100ms 消抖过滤杂波毛刺；0.1s ~ 0.6s 释放识别为单击摸头或双击免打扰
        if (!touch_wifi_fired_ && !touch_hint_fired_ && !s_touch_hint_8s_fired && !touch_purr_fired_ &&
            held_ms >= 100 && held_ms <= 600 && !safety_locked_) {
            last_interact_ms_ = now_ms;
            if (touch_last_tap_ms_ > 0 && (now_ms - touch_last_tap_ms_) <= 550) {
                // 双击头顶：一键切换办公免打扰模式
                touch_last_tap_ms_ = 0;
                s_touch_cooldown_until_ms = now_ms + 1500;
                mem_.focus_mode = mem_.focus_mode ? 0 : 1;
                SaveMemoryToNvs();
                EmitEmotion(mem_.focus_mode ? EmotionExpr::SLEEPY : EmotionExpr::WINKING, 0.0f);
                if (bridge_) {
                    bridge_->OnChatMessage(mem_.focus_mode ? "已开启办公免打扰" : "已恢复日常陪伴");
                }
            } else if (now_ms >= s_touch_cooldown_until_ms) {
                // 单击轻拍：开心摸头 + 待机时拉起对话
                touch_last_tap_ms_ = now_ms;
                s_touch_cooldown_until_ms = now_ms + 1200;
                mem_.mood_score = (mem_.mood_score < 50) ? (mem_.mood_score + 2) : 50;
                TryPreempt(Priority::P1_PHYSICAL, BehaviorId::TOUCH_PAT, 1800, now_ms);
                if (bridge_) {
                    bridge_->OnChatMessage("感受到摸头啦~");
                    if (sys_state == SysState::IDLE && mem_.focus_mode == 0) {
                        bridge_->OnRequestToggleChat();
                    }
                }
            }
        }
        touch_purr_fired_     = false;
        touch_hint_fired_     = false;
        s_touch_hint_8s_fired = false;
        touch_wifi_fired_     = false;
    }

    touch_prev_ = touch_now;
}

void BioRobotController::PollSensorsAndVision(int64_t now_ms) {
    // 仅在有效按住触摸（已武装）期间屏蔽视觉跟手与红外，防摸头时乱跑
    if (touch_prev_) {
        s_ir_l_stable_ticks = 0;
        s_ir_r_stable_ticks = 0;
        return;
    }

    // 1. 胸口 VL53L5X V2 多区 ToF / 4 线视觉模块优先通道
    if (vision_) {
        VisionGesture vg = VisionGesture::NONE;
        if (vision_->PollVision(look_target_, vg, now_ms)) {
            // 1A. 极近障碍物急停避让（<=12.5cm）：P1 优先级，即使在手动移动中也防撞水杯
            if (vg == VisionGesture::TOF_OBSTACLE_PANIC) {
                if ((s_tof_interact_enabled && mem_.focus_mode == 0) || s_track_busy) {
                    if (s_track_busy || now_ms >= s_tof_avoid_cooldown_ms) {
                        s_tof_avoid_dir         = (look_target_.dx < 0.0f) ? -1 : 1;
                        s_tof_avoid_is_panic    = true;
                        s_tof_avoid_cooldown_ms = now_ms + 1600;
                        s_tof_follow_steps      = 0;
                        if (TryPreempt(Priority::P1_PHYSICAL, BehaviorId::TOF_OBSTACLE_AVOID, 1200, now_ms)) {
                            if (bridge_ && now_ms >= s_tof_chat_cooldown_ms) {
                                s_tof_chat_cooldown_ms = now_ms + 6000;
                                bridge_->OnChatMessage("前面有东西，先退一下~");
                            }
                        }
                    }
                }
                s_tof_suppress_ir_until_ms = now_ms + 600;
                return;
            }

            // 1B. 普通障碍物动态绕行（12.5~17.5cm）：向空旷侧差速微步绕开，带冷却防原地打转
            if (vg == VisionGesture::TOF_OBSTACLE_AVOID) {
                if (s_tof_interact_enabled && mem_.focus_mode == 0 &&
                    !s_track_busy && !s_upper_any_busy && now_ms >= s_tof_avoid_cooldown_ms) {
                    s_tof_avoid_dir         = (look_target_.dx < 0.0f) ? -1 : 1;
                    s_tof_avoid_is_panic    = false;
                    s_tof_avoid_cooldown_ms = now_ms + 2200;
                    s_tof_follow_steps      = 0;
                    TryPreempt(Priority::P2_VOICE_REFLEX, BehaviorId::TOF_OBSTACLE_AVOID, 1100, now_ms);
                }
                s_tof_suppress_ir_until_ms = now_ms + 500;
                return;
            }

            // 1C. 胸口 ToF 主动凑近手边（10.5~42cm 发现动态伸手）
            if (vg == VisionGesture::TOF_HAND_FOLLOW) {
                if (s_tof_interact_enabled && mem_.focus_mode == 0) {
                    last_interact_ms_ = now_ms;
                    if (sitting_start_ms_ == 0) sitting_start_ms_ = now_ms;
                    s_tof_last_dx = look_target_.dx;

                    if (cur_behavior_ != BehaviorId::TOF_HAND_FOLLOW) {
                        if (TryPreempt(Priority::P2_VOICE_REFLEX, BehaviorId::TOF_HAND_FOLLOW, 1100, now_ms)) {
                            s_tof_follow_steps     = 0;
                            s_tof_step_cooldown_ms = now_ms + 120;
                        }
                    } else {
                        // 持续跟手时延长状态保持窗，避免中途回中打断
                        behavior_end_ms_ = now_ms + 900;
                    }

                    // 严格等上一微步与上半身舵机卸力冷却后再发下一步，保护单机防掉电架构
                    if (cur_behavior_ == BehaviorId::TOF_HAND_FOLLOW &&
                        !s_track_busy && !s_upper_any_busy && now_ms >= s_tof_step_cooldown_ms) {
                        const float target_yaw = ClampF(90.0f - look_target_.dx * 30.0f, 55.0f, 125.0f);
                        if (fabsf(look_target_.dx) > 0.24f) {
                            // 手在左/右侧：先眼神看向手心 + 履带差速微转对准
                            if (fabsf(target_yaw - s_tof_last_head_yaw) > 10.0f) {
                                motion_.MoveHead(target_yaw, 82.0f, 200, now_ms);
                                s_tof_last_head_yaw = target_yaw;
                            }
                            s_tof_micro_step = true;
                            motion_.StartTrack((look_target_.dx < 0.0f) ? TrackMode::TURN_LEFT : TrackMode::TURN_RIGHT,
                                               180, kGearMicroSpeed, false);
                            s_tof_step_cooldown_ms = now_ms + 240;
                        } else if (s_tof_follow_steps < 8) {
                            // 手在正前方且未达连续前进上限：缓步微前进凑近
                            if (fabsf(90.0f - s_tof_last_head_yaw) > 10.0f) {
                                motion_.MoveHead(90.0f, 80.0f, 180, now_ms);
                                s_tof_last_head_yaw = 90.0f;
                            }
                            s_tof_micro_step = true;
                            motion_.StartTrack(TrackMode::FORWARD, 220, kGearMicroSpeed, false);
                            s_tof_follow_steps++;
                            s_tof_step_cooldown_ms = now_ms + 260;
                        } else {
                            // 达连续前进保护步数（防掉桌）：原地开心仰视等待手靠近
                            if (fabsf(target_yaw - s_tof_last_head_yaw) > 8.0f) {
                                motion_.MoveHead(target_yaw, 78.0f, 220, now_ms);
                                s_tof_last_head_yaw = target_yaw;
                            }
                            s_tof_step_cooldown_ms = now_ms + 500;
                        }
                        if (bridge_) bridge_->OnGazeHintChanged(look_target_.dx * 2.5f);
                    }
                }
                s_tof_suppress_ir_until_ms = now_ms + 500;
                return;
            }

            // 1D. 已凑近手边（<=10.5cm）：立刻软停并抬头蹭手撒娇
            if (vg == VisionGesture::TOF_HAND_ARRIVED) {
                if (s_tof_interact_enabled && mem_.focus_mode == 0) {
                    if (s_track_busy) motion_.StopTrack();
                    s_tof_follow_steps = 0;
                    last_interact_ms_  = now_ms;
                    if (cur_behavior_ != BehaviorId::TOF_HAND_ARRIVED) {
                        if (TryPreempt(Priority::P2_VOICE_REFLEX, BehaviorId::TOF_HAND_ARRIVED, 1800, now_ms)) {
                            if (bridge_ && now_ms >= s_tof_chat_cooldown_ms) {
                                s_tof_chat_cooldown_ms = now_ms + 6000;
                                bridge_->OnChatMessage("蹭蹭你的手~");
                            }
                        }
                    } else {
                        behavior_end_ms_ = now_ms + 800;
                    }
                }
                s_tof_suppress_ir_until_ms = now_ms + 600;
                return;
            }

            // 1E. 兼容未来视觉摄像头手势与连续人脸追视
            if (vg == VisionGesture::HEART || vg == VisionGesture::THUMB_UP) {
                last_interact_ms_ = now_ms;
                TryPreempt(Priority::P1_PHYSICAL, BehaviorId::MOOD_HAPPY, 2400, now_ms);
                return;
            }
            if (look_target_.active && cur_prio_ >= Priority::P4_AMBIENT_CARE) {
                float yaw   = 90.0f - look_target_.dx * 38.0f;
                float pitch = 90.0f - look_target_.dy * 15.0f;
                motion_.MoveHead(yaw, pitch, 240, now_ms);
                if (bridge_) bridge_->OnGazeHintChanged(look_target_.dx * 3.0f);
                return;
            }
            // 若 ToF/视觉当前无有效事件 (NONE 且 !active)，不提前 return，继续放行下方双红外！
        }
    }

    if (now_ms < s_tof_suppress_ir_until_ms) {
        s_ir_l_stable_ticks = 0;
        s_ir_r_stable_ticks = 0;
        return;
    }

    // 2. V1 左右双红外近场雷达（加 40ms 消抖过滤电源毛刺，支持挥手追视、双手害羞与单侧逗弄）
    bool ir_l_raw = (gpio_get_level(pins_.ir_left) == 0);
    bool ir_r_raw = (gpio_get_level(pins_.ir_right) == 0);
    s_ir_l_stable_ticks = ir_l_raw ? (s_ir_l_stable_ticks < 2 ? s_ir_l_stable_ticks + 1 : 2) : 0;
    s_ir_r_stable_ticks = ir_r_raw ? (s_ir_r_stable_ticks < 2 ? s_ir_r_stable_ticks + 1 : 2) : 0;
    bool ir_l = (s_ir_l_stable_ticks >= 2);
    bool ir_r = (s_ir_r_stable_ticks >= 2);

    if (ir_l || ir_r) {
        if (sitting_start_ms_ == 0) sitting_start_ms_ = now_ms;
    }

    if (now_ms < ir_cooldown_ms_) return;

    if (ir_l && ir_r) {
        ir_l_hold_start_ = 0;
        ir_r_hold_start_ = 0;
        if (ir_both_start_ms_ == 0) ir_both_start_ms_ = now_ms;
        if ((now_ms - ir_both_start_ms_) >= 200) {
            ir_both_start_ms_ = 0;
            ir_cooldown_ms_   = now_ms + 2800;
            last_interact_ms_ = now_ms;
            TryPreempt(Priority::P1_PHYSICAL, BehaviorId::GESTURE_SHY, 2200, now_ms);
            if (bridge_) bridge_->OnChatMessage("哇！离我太近啦~");
        }
        return;
    }
    ir_both_start_ms_ = 0;

    if (ir_l) {
        ir_r_hold_start_ = 0;
        if ((now_ms - ir_r_ts_) >= 100 && (now_ms - ir_r_ts_) <= 600) {
            // 右→左 隔空挥手追视
            look_target_     = {-1.0f, 0.0f, true, now_ms};
            ir_cooldown_ms_  = now_ms + 2400;
            ir_l_hold_start_ = 0;
            last_interact_ms_ = now_ms;
            TryPreempt(Priority::P1_PHYSICAL, BehaviorId::GESTURE_SWIPE, 1600, now_ms);
            return;
        }
        ir_l_ts_ = now_ms;
        if (ir_l_hold_start_ == 0) ir_l_hold_start_ = now_ms;
        if ((now_ms - ir_l_hold_start_) >= 180) {
            look_target_      = {-1.0f, 0.0f, true, now_ms};
            ir_cooldown_ms_   = now_ms + 2400;
            ir_l_hold_start_  = 0;
            last_interact_ms_ = now_ms;
            TryPreempt(Priority::P1_PHYSICAL, BehaviorId::GESTURE_LOOK_SIDE, 1700, now_ms);
            if (bridge_) bridge_->OnChatMessage("左边有动静");
        }
    } else if (ir_r) {
        ir_l_hold_start_ = 0;
        if ((now_ms - ir_l_ts_) >= 100 && (now_ms - ir_l_ts_) <= 600) {
            // 左→右 隔空挥手追视
            look_target_     = {+1.0f, 0.0f, true, now_ms};
            ir_cooldown_ms_  = now_ms + 2400;
            ir_r_hold_start_ = 0;
            last_interact_ms_ = now_ms;
            TryPreempt(Priority::P1_PHYSICAL, BehaviorId::GESTURE_SWIPE, 1600, now_ms);
            return;
        }
        ir_r_ts_ = now_ms;
        if (ir_r_hold_start_ == 0) ir_r_hold_start_ = now_ms;
        if ((now_ms - ir_r_hold_start_) >= 180) {
            look_target_      = {+1.0f, 0.0f, true, now_ms};
            ir_cooldown_ms_   = now_ms + 2400;
            ir_r_hold_start_  = 0;
            last_interact_ms_ = now_ms;
            TryPreempt(Priority::P1_PHYSICAL, BehaviorId::GESTURE_LOOK_SIDE, 1700, now_ms);
            if (bridge_) bridge_->OnChatMessage("右边有动静");
        }
    } else {
        ir_l_hold_start_ = 0;
        ir_r_hold_start_ = 0;
    }
}

bool BioRobotController::TryPreempt(Priority prio, BehaviorId behavior, uint32_t hold_ms, int64_t now_ms) {
    if (static_cast<uint8_t>(prio) > static_cast<uint8_t>(cur_prio_)) {
        return false;
    }
    cur_prio_          = prio;
    behavior_start_ms_ = now_ms;
    behavior_end_ms_   = now_ms + static_cast<int64_t>(hold_ms);
    EnterBehavior(behavior, now_ms);
    return true;
}

void BioRobotController::EnterBehavior(BehaviorId behavior, int64_t now_ms) {
    ClearMacro();
    cur_behavior_ = behavior;
    switch (behavior) {
        case BehaviorId::IDLE_BREATHE:
            s_tof_last_head_yaw = 90.0f;
            motion_.MoveAllUpper(90.0f, 90.0f, 90.0f, 90.0f, 300, now_ms);
            EmitEmotion(mem_.focus_mode ? EmotionExpr::SLEEPY : EmotionExpr::NEUTRAL, 0.0f);
            break;

        case BehaviorId::IDLE_CURIOUS: {
            float dir = (esp_random() & 1U) ? 1.0f : -1.0f;
            motion_.MoveHead(90.0f - dir * 24.0f, 84.0f, 300, now_ms);
            motion_.MoveArms(dir < 0 ? 112.0f : 90.0f, dir > 0 ? 68.0f : 90.0f, 300, now_ms);
            EmitEmotion(EmotionExpr::THINKING, dir * 2.4f);
            break;
        }

        case BehaviorId::REFLEX_WAKE:
            motion_.MoveHead(90.0f, 78.0f, 220, now_ms);
            motion_.MoveArms(110.0f, 70.0f, 220, now_ms);
            EmitEmotion(EmotionExpr::WINKING, 0.0f);
            break;

        case BehaviorId::GESTURE_LOOK_SIDE: {
            float yaw = (look_target_.dx < 0.0f) ? 132.0f : 48.0f;
            motion_.MoveHead(yaw, 86.0f, 260, now_ms);
            motion_.StartTrack(look_target_.dx < 0.0f ? TrackMode::TURN_LEFT : TrackMode::TURN_RIGHT,
                               180, kGearMicroSpeed, true);
            EmitEmotion(look_target_.dx < 0.0f ? EmotionExpr::THINKING : EmotionExpr::COOL,
                        look_target_.dx * 3.0f);
            break;
        }

        case BehaviorId::GESTURE_SWIPE: {
            float yaw = (look_target_.dx < 0.0f) ? 138.0f : 42.0f;
            motion_.MoveHead(yaw, 82.0f, 250, now_ms);
            motion_.MoveArms(look_target_.dx < 0.0f ? 140.0f : 90.0f,
                             look_target_.dx > 0.0f ? 40.0f  : 90.0f, 260, now_ms);
            EmitEmotion(EmotionExpr::HAPPY, look_target_.dx * 3.0f);
            break;
        }

        case BehaviorId::GESTURE_SHY:
            motion_.MoveAllUpper(90.0f, 105.0f, 138.0f, 42.0f, 280, now_ms);
            motion_.StartTrack(TrackMode::BACKWARD, 180, kGearMicroSpeed, true);  // 上半身完成后微退并自动回位
            EmitEmotion(EmotionExpr::SURPRISED, 0.0f);
            break;

        case BehaviorId::TOUCH_PAT:
            motion_.MoveAllUpper(90.0f, 74.0f, 145.0f, 35.0f, 280, now_ms);
            EmitEmotion(EmotionExpr::HAPPY, 0.0f);
            break;

        case BehaviorId::TOUCH_PURR:
            motion_.MoveAllUpper(106.0f, 78.0f, 118.0f, 62.0f, 300, now_ms);
            EmitEmotion(EmotionExpr::LOVING, -1.2f);
            break;

        case BehaviorId::THINK_MASK:
            motion_.MoveAllUpper(74.0f, 80.0f, 90.0f, 48.0f, 300, now_ms);
            EmitEmotion(EmotionExpr::THINKING, 2.2f);
            break;

        case BehaviorId::MOOD_HAPPY:
            motion_.MoveAllUpper(90.0f, 74.0f, 150.0f, 30.0f, 260, now_ms);
            motion_.StartTrack(TrackMode::TURN_LEFT, 160, kGearMicroSpeed, true);
            EmitEmotion(EmotionExpr::HAPPY, 0.0f);
            break;

        case BehaviorId::MOOD_SAD:
            motion_.MoveAllUpper(105.0f, 108.0f, 82.0f, 98.0f, 300, now_ms);
            EmitEmotion(EmotionExpr::SAD, 0.0f);
            break;

        case BehaviorId::MOOD_SURPRISED:
            motion_.MoveAllUpper(90.0f, 74.0f, 135.0f, 45.0f, 240, now_ms);
            EmitEmotion(EmotionExpr::SURPRISED, 0.0f);
            break;

        case BehaviorId::CARE_STRETCH:
            // 久坐 90 分钟克制提醒：逐台错峰慢举双臂伸懒腰，不发声打断工作
            motion_.MoveAllUpper(90.0f, 72.0f, 152.0f, 28.0f, 320, now_ms);
            EmitEmotion(EmotionExpr::WINKING, 0.0f);
            if (bridge_) bridge_->OnChatMessage("久坐啦，起来伸个懒腰喝口水~");
            break;

        case BehaviorId::IMU_PICKUP:
            motion_.MoveAllUpper(122.0f, 82.0f, 145.0f, 35.0f, 220, now_ms);
            EmitEmotion(EmotionExpr::SURPRISED, -2.5f);
            break;

        case BehaviorId::IMU_DIZZY:
            motion_.MoveAllUpper(60.0f, 102.0f, 125.0f, 55.0f, 300, now_ms);
            EmitEmotion(EmotionExpr::ANGRY, 2.5f);
            break;

        case BehaviorId::TOF_HAND_FOLLOW: {
            float yaw = ClampF(90.0f - s_tof_last_dx * 28.0f, 55.0f, 125.0f);
            s_tof_last_head_yaw = yaw;
            motion_.MoveHead(yaw, 82.0f, 220, now_ms);
            EmitEmotion(EmotionExpr::HAPPY, s_tof_last_dx * 2.5f);
            break;
        }

        case BehaviorId::TOF_HAND_ARRIVED:
            motion_.StopTrack();
            s_tof_last_head_yaw = 90.0f;
            // 对齐实机极性：pitch=76° 抬头蹭手，双臂微张 122°/58°
            motion_.MoveAllUpper(90.0f, 76.0f, 122.0f, 58.0f, 260, now_ms);
            EmitEmotion(EmotionExpr::LOVING, 0.0f);
            break;

        case BehaviorId::TOF_OBSTACLE_AVOID: {
            motion_.StopTrack();
            float yaw = (s_tof_avoid_dir < 0) ? 114.0f : 66.0f;
            s_tof_last_head_yaw = yaw;
            motion_.MoveHead(yaw, 96.0f, 200, now_ms);
            s_tof_micro_step = true;
            if (s_tof_avoid_is_panic) {
                motion_.StartTrack(TrackMode::BACKWARD, 220, kGearMicroSpeed, false);
                EmitEmotion(EmotionExpr::SURPRISED, 0.0f);
            } else {
                motion_.StartTrack((s_tof_avoid_dir < 0) ? TrackMode::TURN_LEFT : TrackMode::TURN_RIGHT,
                                   240, kGearMicroSpeed, false);
                EmitEmotion(EmotionExpr::THINKING, static_cast<float>(s_tof_avoid_dir) * 2.4f);
            }
            break;
        }

        case BehaviorId::MCP_MANUAL:
            break;

        case BehaviorId::SAFETY_LOCK:
            motion_.EmergencyStopAll();
            EmitEmotion(EmotionExpr::SLEEPY, 0.0f);
            break;
    }
}

void BioRobotController::UpdateBehaviorPlayback(int64_t now_ms) {
    // 非阻塞推进 MCP 分步动作宏（每一步都等上一台舵机卸力冷却后再通过公有接口启动）
    if (s_macro_active) {
        if (s_macro_waiting_move) {
            if (!s_upper_any_busy && now_ms >= s_upper_next_allowed_ms) {
                s_macro_waiting_move = false;
                s_macro_next_ms      = now_ms + s_macro_steps[s_macro_step_idx].pause_ms;
                s_macro_step_idx++;
            }
        } else if (now_ms >= s_macro_next_ms) {
            if (s_macro_step_idx < s_macro_step_count) {
                const auto& st = s_macro_steps[s_macro_step_idx];
                s_single_joint_mask = st.idx;
                if (st.idx == 0) {
                    motion_.MoveHead(st.deg, 90.0f, st.dur_ms, now_ms);
                } else if (st.idx == 1) {
                    motion_.MoveHead(90.0f, st.deg, st.dur_ms, now_ms);
                } else if (st.idx == 2) {
                    motion_.MoveArms(st.deg, 90.0f, st.dur_ms, now_ms);
                } else if (st.idx == 3) {
                    motion_.MoveArms(90.0f, st.deg, st.dur_ms, now_ms);
                }
                s_single_joint_mask = -1;
                s_macro_waiting_move = true;
            } else {
                ClearMacro();
                behavior_end_ms_ = now_ms + 80;
            }
        }
        return;
    }

    if (cur_behavior_ != BehaviorId::IDLE_BREATHE && now_ms >= behavior_end_ms_) {
        motion_.ReturnWheelOrigin();
        cur_prio_ = Priority::P4_AMBIENT_CARE;
        EnterBehavior(BehaviorId::IDLE_BREATHE, now_ms);
    }
}

void BioRobotController::UpdateAmbientAndCare(int64_t now_ms, SysState sys_state) {
    // 1. 常驻聆听守卫（非免打扰模式下，退回 Idle 满 2 秒自动拉起聆听）
    if (bridge_ && bridge_->IsAlwaysListenEnabled() && mem_.focus_mode == 0 && sys_state == SysState::IDLE) {
        if (idle_listen_start_ == 0) idle_listen_start_ = now_ms;
        if ((now_ms - idle_listen_start_) >= 2000) {
            idle_listen_start_ = 0;
            bridge_->OnRequestToggleChat();
        }
    } else {
        idle_listen_start_ = 0;
    }

    if (cur_behavior_ != BehaviorId::IDLE_BREATHE) return;

    // 2. 久坐 90 分钟无声关怀（无语音打扰）
    if (sitting_start_ms_ > 0 && (now_ms - sitting_start_ms_) > 5400000LL &&
        (now_ms - last_care_ms_) > 5400000LL) {
        last_care_ms_ = now_ms;
        TryPreempt(Priority::P4_AMBIENT_CARE, BehaviorId::CARE_STRETCH, 3000, now_ms);
        return;
    }

    // 3. 克制的主动存在感：每 3.5 分钟一次无声张望（免打扰模式自动暂停）
    if (mem_.focus_mode == 0 && (now_ms - last_interact_ms_) > 30000 && now_ms >= next_curious_ms_) {
        next_curious_ms_ = now_ms + 210000;
        TryPreempt(Priority::P4_AMBIENT_CARE, BehaviorId::IDLE_CURIOUS, 2200, now_ms);
    }
}

void BioRobotController::EmitEmotion(EmotionExpr expr, float gaze_x) {
    if (!bridge_) return;
    bridge_->OnEmotionChanged(expr);
    bridge_->OnGazeHintChanged(gaze_x);
}

void BioRobotController::BuildStateJson(char* out_buf, size_t buf_len) const {
    if (!out_buf || buf_len == 0) return;
    std::snprintf(out_buf, buf_len,
                  "{\"bond_level\":%ld,\"mood_score\":%ld,\"focus_mode\":%s,\"tof_enabled\":%s}",
                  static_cast<long>(mem_.bond_level),
                  static_cast<long>(mem_.mood_score),
                  mem_.focus_mode ? "true" : "false",
                  s_tof_interact_enabled ? "true" : "false");
}

void BioRobotController::LoadMemoryFromNvs() {
    nvs_handle_t h;
    if (nvs_open("bio_mem", NVS_READONLY, &h) == ESP_OK) {
        nvs_get_i32(h, "bond",  &mem_.bond_level);
        nvs_get_i32(h, "mood",  &mem_.mood_score);
        nvs_get_i32(h, "focus", &mem_.focus_mode);
        nvs_close(h);
    }
}

void BioRobotController::SaveMemoryToNvs() {
    nvs_handle_t h;
    if (nvs_open("bio_mem", NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_i32(h, "bond",  mem_.bond_level);
        nvs_set_i32(h, "mood",  mem_.mood_score);
        nvs_set_i32(h, "focus", mem_.focus_mode);
        nvs_commit(h);
        nvs_close(h);
    }
}

}  // namespace bio_robot
