#pragma once

#include <cstddef>
#include <cstdint>
#include <driver/gpio.h>
#include <driver/ledc.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/task.h>

namespace bio_robot {

// ============================================================================
// 机械安全限位与 360° 履带实测校准参数（若旧外壳颈部行程更大可自行放宽俯仰范围）
// ============================================================================
constexpr float kHeadYawMinDeg      = 35.0f;   // 1号头左右下限（向右极限）
constexpr float kHeadYawMaxDeg      = 145.0f;  // 1号头左右上限（向左极限）
constexpr float kHeadPitchMinDeg    = 70.0f;   // 2号头上下下限（±20° 纤细颈部防撞壳）
constexpr float kHeadPitchMaxDeg    = 110.0f;  // 2号头上下上限
constexpr float kArmMinDeg          = 20.0f;   // 3/4号双臂通用安全下限
constexpr float kArmMaxDeg          = 160.0f;  // 3/4号双臂通用安全上限

constexpr bool  kGearLeftInvert     = false;   // 实测校准：左履带不反向
constexpr bool  kGearRightInvert    = true;    // 实测校准：右履带反向
constexpr int   kGearLeftStopAngle  = 90;      // 左履带停转中值
constexpr int   kGearRightStopAngle = 90;      // 右履带停转中值
constexpr int   kGearManualSpeed    = 60;      // 独立 5V/5A 供电下 MCP 巡航油门
constexpr int   kGearMicroSpeed     = 42;      // 桌面微步动作柔和油门
constexpr int   kGearRampStep       = 8;       // 每 20ms 加速步进
constexpr int   kGearMaxStaggerTick = 9;       // 最大左右错峰启动间隔（180ms）

// ============================================================================
// 1. 硬件引脚配置结构体
// ============================================================================
struct RobotPinConfig {
    gpio_num_t servo_head_yaw   = GPIO_NUM_14;  // 1号：头左右
    gpio_num_t servo_head_pitch = GPIO_NUM_12;  // 2号：头上下
    gpio_num_t servo_arm_l      = GPIO_NUM_10;  // 3号：左手
    gpio_num_t servo_arm_r      = GPIO_NUM_3;   // 4号：右手
    gpio_num_t servo_wheel_l    = GPIO_NUM_1;   // 5号：左履带 (360°)
    gpio_num_t servo_wheel_r    = GPIO_NUM_2;   // 6号：右履带 (360°)

    gpio_num_t touch_ttp223     = GPIO_NUM_8;   // 头顶触摸（高电平触发，内部下拉）
    gpio_num_t ir_left          = GPIO_NUM_17;  // 左侧红外（低电平触发，内部上拉）
    gpio_num_t ir_right         = GPIO_NUM_18;  // 右侧红外（低电平触发，内部上拉）
};

// ============================================================================
// 2. 感知抽象层 (PAL) 与 V1 IMU / V2 胸口 ToF 视觉接口
// ============================================================================
// 统一注视目标：V1 由双红外写入 {-1, 0, +1}；V2 胸口 ToF/视觉写入连续 [-1.0, +1.0]
struct LookTarget {
    float dx = 0.0f;       // 负向左看/左空旷，正向右看/右空旷
    float dy = 0.0f;       // 负向下看，正向上看
    bool active = false;
    int64_t timestamp_ms = 0;
};

enum class ImuGesture : uint8_t {
    NONE = 0,
    DESK_TAP,      // 轻敲桌面唤醒
    PICK_UP,       // 悬空抱起
    SHAKE_DIZZY,   // 剧烈摇晃晕眩
    TIP_OVER       // 侧翻倒地
};

enum class VisionGesture : uint8_t {
    NONE = 0,
    WAVE,
    THUMB_UP,
    HEART,
    USER_SMILE,
    TOF_HAND_FOLLOW,      // 胸口 VL53L5CX 发现伸手 -> 主动转向并微步凑近
    TOF_HAND_ARRIVED,     // 胸口 VL53L5CX 已凑近手边 (<=10.5cm) -> 软停抬头蹭手
    TOF_OBSTACLE_AVOID,   // 胸口 VL53L5CX 发现前方障碍 -> 向空旷侧差速绕开
    TOF_OBSTACLE_PANIC    // 胸口 VL53L5CX 极近障碍 (<=12.5cm) -> 紧急后退避撞
};

// V1 可选 6 轴 IMU 插件接口（未焊接时传 nullptr）
class IImuProvider {
public:
    virtual ~IImuProvider() = default;
    virtual ImuGesture PollGesture(int64_t now_ms) = 0;
};

// V2 胸口 4 线多区 ToF / 视觉模块插件接口
class IVisionProvider {
public:
    virtual ~IVisionProvider() = default;
    virtual bool PollVision(LookTarget& out_target, VisionGesture& out_gesture, int64_t now_ms) = 0;
};

enum class SysState : uint8_t {
    STARTING = 0,
    WIFI_CONFIG,
    IDLE,
    CONNECTING,
    LISTENING,
    SPEAKING,
    OTHER
};

enum class EmotionExpr : uint8_t {
    NEUTRAL = 0,
    HAPPY,
    LOVING,
    WINKING,
    SURPRISED,
    THINKING,
    COOL,
    SAD,
    ANGRY,
    SLEEPY
};

// 板级桥接接口（解耦小智 AI 内部头文件，零侵入对接屏幕、语音与 Wi-Fi 配网）
class IBioSystemBridge {
public:
    virtual ~IBioSystemBridge() = default;
    virtual SysState GetSysState() = 0;
    virtual bool IsAlwaysListenEnabled() = 0;
    virtual void OnEmotionChanged(EmotionExpr expr) = 0;
    virtual void OnGazeHintChanged(float gaze_x) = 0;  // 范围约 -3.0 ~ +3.0
    virtual void OnChatMessage(const char* text) = 0;
    virtual void OnRequestToggleChat() = 0;
    virtual void OnRequestWifiConfig() = 0;
};

// ============================================================================
// 3. 5 级优先级、履带模式与长期记忆结构
// ============================================================================
enum class Priority : uint8_t {
    P0_SAFETY       = 0,  // 低压锁舵机 / 侧翻停轮 / 10秒配网复位
    P1_PHYSICAL     = 1,  // 触摸 / 抱起 / 摇晃 / 双红外手势 / ToF 极近防撞
    P2_VOICE_REFLEX = 2,  // 语音唤醒 / 敲桌瞬时抬头 / ToF 跟手与避障
    P3_CLOUD_EMOTE  = 3,  // 思考遮罩 / 云端情绪动作 / MCP 指令
    P4_AMBIENT_CARE = 4   // 静默呼吸 / 无聊张望 / 久坐无声伸懒腰
};

enum class TrackMode : int {
    STOP = 0,
    FORWARD,
    BACKWARD,
    TURN_LEFT,
    TURN_RIGHT
};

enum class BehaviorId : uint8_t {
    IDLE_BREATHE = 0,
    IDLE_CURIOUS,
    REFLEX_WAKE,
    GESTURE_LOOK_SIDE,
    GESTURE_SWIPE,
    GESTURE_SHY,
    TOUCH_PAT,
    TOUCH_PURR,
    THINK_MASK,
    MOOD_HAPPY,
    MOOD_SAD,
    MOOD_SURPRISED,
    CARE_STRETCH,
    IMU_PICKUP,
    IMU_DIZZY,
    TOF_HAND_FOLLOW,      // 胸口 ToF 主动凑近手边
    TOF_HAND_ARRIVED,     // 胸口 ToF 到手边软停蹭手
    TOF_OBSTACLE_AVOID,   // 胸口 ToF 动态避障绕行
    MCP_MANUAL,
    SAFETY_LOCK
};

struct BioMemory {
    int32_t bond_level  = 15;   // 亲密度 0~100
    int32_t mood_score  = 10;   // 心情基线 -50~+50
    int32_t focus_mode  = 0;    // 0=正常陪伴, 1=办公免打扰
};

// ============================================================================
// 4. 6 舵机底层安全运动引擎（LEDC_TIMER_1 / CH1~6，避开背光）
// ============================================================================
class MotionEngine {
public:
    bool Init(const RobotPinConfig& pins);
    void BootCenterStaggered();
    void Tick(int64_t now_ms);

    void MoveHead(float yaw_deg, float pitch_deg, uint32_t duration_ms, int64_t now_ms);
    void MoveArms(float left_deg, float right_deg, uint32_t duration_ms, int64_t now_ms);
    void MoveAllUpper(float yaw, float pitch, float arm_l, float arm_r, uint32_t duration_ms, int64_t now_ms);

    // 履带驱动：auto_return=true 时限幅 <=250ms 并在收尾自动回原点防掉桌
    void StartTrack(TrackMode mode, uint32_t duration_ms, int speed_offset, bool auto_return);
    void ReturnWheelOrigin();
    void StopTrack();
    void EmergencyStopAll();

private:
    struct PosChannel {
        ledc_channel_t ch;
        float min_deg;
        float max_deg;
        float cur_deg;
        float start_deg;
        float target_deg;
        int64_t start_ms;
        uint32_t duration_ms;
        int64_t last_active_ms;
        bool moving;
        bool attached;
    };

    void WriteAngle(ledc_channel_t ch, float deg);
    void DetachChannel(ledc_channel_t ch);
    void SetTarget(int idx, float deg, uint32_t duration_ms, uint32_t stagger_ms, int64_t now_ms);
    int  CalcTrack360Angle(bool is_left, int dir_sign, int speed_offset) const;

    PosChannel pos_[4]{};
    ledc_channel_t wheel_l_ch_ = LEDC_CHANNEL_5;
    ledc_channel_t wheel_r_ch_ = LEDC_CHANNEL_6;

    bool track_active_       = false;
    TrackMode track_mode_    = TrackMode::STOP;
    int track_speed_target_  = kGearManualSpeed;
    int track_total_ticks_   = 0;
    int track_tick_          = 0;
    int track_stagger_ticks_ = 0;
    int left_cur_spd_        = 0;
    int right_cur_spd_       = 0;
    int32_t net_forward_ms_  = 0;  // 仅统计 Bio-FSM 微步前后偏移
};

// ============================================================================
// 5. 核心本地生物状态机控制器
// ============================================================================
class BioRobotController {
public:
    bool Init(const RobotPinConfig& pins);
    bool StartTask(BaseType_t core_id = 0, UBaseType_t priority = 3);

    void AttachBridge(IBioSystemBridge* bridge) { bridge_ = bridge; }
    void AttachImuProvider(IImuProvider* imu) { imu_ = imu; }
    void AttachVisionProvider(IVisionProvider* vision) { vision_ = vision; }

    // 线程安全外部入口（供 Display / Application / MCP 调用）
    void NotifyCloudMoodTag(const char* mood_tag);
    void NotifyBatteryVoltage(float volts);
    void McpSetAngles(int head_lr, int head_ud, int left_hand, int right_hand);
    void McpMoveChassis(int direction, int duration_ms);
    void McpDoAction(int action_type);

    void BuildStateJson(char* out_buf, size_t buf_len) const;
    BioMemory GetMemorySnapshot() const { return mem_; }

private:
    struct ExtCmd {
        enum Type : uint8_t {
            CLOUD_MOOD = 0,
            BATTERY_V,
            MCP_ANGLES,
            MCP_CHASSIS,
            MCP_ACTION
        } type;
        int16_t a;
        int16_t b;
        int16_t c;
        int16_t d;
    };

    static void TaskEntry(void* arg);
    void Loop50Hz();
    void PollExternalCommands(int64_t now_ms);
    void PollTouchWithWifiConfig(int64_t now_ms, SysState sys_state);
    void PollSensorsAndVision(int64_t now_ms);
    void UpdateBehaviorPlayback(int64_t now_ms);
    void UpdateAmbientAndCare(int64_t now_ms, SysState sys_state);

    bool TryPreempt(Priority prio, BehaviorId behavior, uint32_t hold_ms, int64_t now_ms);
    void EnterBehavior(BehaviorId behavior, int64_t now_ms);
    void EmitEmotion(EmotionExpr expr, float gaze_x = 0.0f);

    void LoadMemoryFromNvs();
    void SaveMemoryToNvs();

    RobotPinConfig pins_{};
    MotionEngine motion_{};
    QueueHandle_t cmd_queue_  = nullptr;
    TaskHandle_t task_handle_ = nullptr;

    IBioSystemBridge* bridge_ = nullptr;
    IImuProvider* imu_        = nullptr;
    IVisionProvider* vision_  = nullptr;

    Priority cur_prio_         = Priority::P4_AMBIENT_CARE;
    BehaviorId cur_behavior_   = BehaviorId::IDLE_BREATHE;
    int64_t behavior_start_ms_ = 0;
    int64_t behavior_end_ms_   = 0;
    bool safety_locked_        = false;
    SysState last_sys_state_   = SysState::STARTING;
    LookTarget look_target_{};

    // 触摸多态 + 10 秒配网状态
    bool touch_prev_            = false;
    int64_t touch_down_ms_      = 0;
    int64_t touch_last_tap_ms_  = 0;
    bool touch_purr_fired_      = false;
    bool touch_hint_fired_      = false;
    bool touch_wifi_fired_      = false;

    // 双红外近场手势窗口
    int64_t ir_l_ts_            = 0;
    int64_t ir_r_ts_            = 0;
    int64_t ir_l_hold_start_    = 0;
    int64_t ir_r_hold_start_    = 0;
    int64_t ir_both_start_ms_   = 0;
    int64_t ir_cooldown_ms_     = 0;

    // 常驻聆听、自治张望与久坐关怀计时
    int64_t idle_listen_start_  = 0;
    int64_t last_interact_ms_   = 0;
    int64_t next_curious_ms_    = 0;
    int64_t sitting_start_ms_   = 0;
    int64_t last_care_ms_       = 0;

    BioMemory mem_{};
    int64_t last_nvs_save_ms_   = 0;
};

}  // namespace bio_robot
