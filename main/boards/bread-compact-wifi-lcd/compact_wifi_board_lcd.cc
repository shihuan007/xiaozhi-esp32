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
#include <lvgl.h>
#include <atomic>
#include <cmath>
#include <cstring>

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

#define TAG "CompactWifiBoardLCD"

// 实拍已验证颜色正常，保持 0 即可
#define MATRIX_SWAP_RGB565     0
// 200x150 画布垂直偏移（像素）：-4 表示顶部留 41px 给状态栏，底部留 49px 给字幕
#define MATRIX_OFFSET_Y        -4
// 画布圆角半径（像素）
#define MATRIX_CORNER_RADIUS   12

// 1 = 开机联网后自动保持常驻聆听不休眠；0 = 恢复默认待机（外出便携更省电，可通过语音随时切换）
#define KEEP_ALWAYS_LISTENING  1
// 退回待机后自动重连聆听的等待时间（毫秒）
#define AUTO_LISTEN_RETRY_MS   2000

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

// 继承 SpiLcdDisplay：强制全局黑底白字 + 居中 200x150 宽屏点阵，上下文字完全零遮挡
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
        return ok;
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

    std::atomic<int>  current_emotion_{static_cast<int>(matrix_face::kNeutral)};
    std::atomic<int>  gaze_hint_milli_{0};
    std::atomic<bool> enabled_{true};
    std::atomic<bool> need_bring_front_{true};
    std::atomic<int>  theme_color_{0};
};

class CompactWifiBoardLCD;
static CompactWifiBoardLCD* g_board_instance = nullptr;
static void TriggerBoardWifiConfig();
static GlowMatrixLcdDisplay* g_matrix_display = nullptr;
static std::atomic<bool> g_keep_listening{KEEP_ALWAYS_LISTENING != 0};

// ==================== 1~4号180°舵机错峰 + 5/6号360°履带(油门60) + 长按触摸5秒配网 ====================
// 严格匹配最终焊接图引脚: GPIO 14 / 12 / 10 / 3 / 1 / 2
#define SERVO_PAN_GPIO           GPIO_NUM_14   // 1号舵机(180°): 头部左右摇头 (head_lr)
#define SERVO_TILT_GPIO          GPIO_NUM_12   // 2号舵机(180°): 头部上下点头 (head_ud)
#define SERVO_LEFT_ARM_GPIO      GPIO_NUM_10   // 3号舵机(180°): 左手挥臂 (left_hand)
#define SERVO_RIGHT_ARM_GPIO     GPIO_NUM_3    // 4号舵机(180°): 右手挥臂 (right_hand)
#define SERVO_LEFT_GEAR_GPIO     GPIO_NUM_1    // 5号舵机(360°): 左侧履带连续旋转
#define SERVO_RIGHT_GEAR_GPIO    GPIO_NUM_2    // 6号舵机(360°): 右侧履带连续旋转

#define SENSOR_TOUCH_GPIO        GPIO_NUM_8    // 头顶 TTP223 触摸模块 (高电平触发，长按5秒进入WiFi配网)
#define SENSOR_IR_LEFT_GPIO      GPIO_NUM_17   // 头部左侧红外避障模块 (低电平触发)
#define SENSOR_IR_RIGHT_GPIO     GPIO_NUM_18   // 头部右侧红外避障模块 (低电平触发)

#define SERVO_UPPER_NUM          4
#define SERVO_TOTAL_NUM          6
#define GEAR_LEFT_IDX            4
#define GEAR_RIGHT_IDX           5

#define SERVO_STEP_MS            20
#define SERVO_MAX_STEP_DEG       2
#define SERVO_HOLD_TICKS         6
#define SERVO_COOLDOWN_TICKS     3

// 头顶触摸长按时间阈值（基于 20ms 循环）
#define TOUCH_WIFI_CONFIG_TICKS  (5000 / SERVO_STEP_MS)   // 250 ticks = 5.0 秒进入 WiFi 配网
#define TOUCH_HINT_TICKS         (3000 / SERVO_STEP_MS)   // 150 ticks = 3.0 秒显示提示
#define TOUCH_PAT_MAX_TICKS      (1500 / SERVO_STEP_MS)   // 75 ticks  = 1.5 秒内松手算轻摸头

// ---------- 5/6号 360° 履带舵机独立供电大推力参数 ----------
// 0 = 错峰软启动双驱（独立 5V/5A Mini560 供电下走直线最稳）
// 1 = 严格单轮交替脉冲（极弱电源兜底）
#define GEAR_360_STRICT_SINGLE_POWER  0

// 方向校准：如果说“向前走”时哪一侧履带往后转，把对应的 0 改成 1（或 1 改成 0）即可
#define GEAR_LEFT_INVERT         0
#define GEAR_RIGHT_INVERT        1

// 停转中位值（一般为 90，若微调速度为 0 时仍慢转可微调 88~92）
#define GEAR_LEFT_STOP_ANGLE     90
#define GEAR_RIGHT_STOP_ANGLE    90

// 360° 巡航油门已按独立 5V/5A 电源调大至 60（对应 90±60，推力充足）
#define GEAR_360_SPEED_OFFSET    60  // 目标速度偏移（范围 20~85，默认 60）
#define GEAR_360_RAMP_STEP       8   // 每 20ms 加速步进（约 160ms 平顺加速至 60 档位）
#define GEAR_360_STAGGER_TICKS   9   // 左右错峰启动间隔（9 * 20ms = 180ms）

// 模式 1（严格单轮交替）专用参数
#define GEAR_360_ALT_ON_MS       240
#define GEAR_360_ALT_DEAD_MS     60

enum Track360Mode : int {
    kTrackStop = 0,
    kTrackForward,
    kTrackBackward,
    kTrackTurnLeft,
    kTrackTurnRight
};

struct EspIdfStaggeredServo {
    gpio_num_t pin;
    ledc_channel_t channel;
    int current_angle;
    int target_angle;
    int min_angle;
    int max_angle;
    int hold_counter;
    bool is_attached;
};

static EspIdfStaggeredServo g_servos[SERVO_TOTAL_NUM] = {
    {SERVO_PAN_GPIO,        LEDC_CHANNEL_1, 90, 90, 30, 150, 0, false},
    {SERVO_TILT_GPIO,       LEDC_CHANNEL_2, 90, 90, 55, 125, 0, false},
    {SERVO_LEFT_ARM_GPIO,   LEDC_CHANNEL_3, 90, 90, 20, 160, 0, false},
    {SERVO_RIGHT_ARM_GPIO,  LEDC_CHANNEL_4, 90, 90, 20, 160, 0, false},
    {SERVO_LEFT_GEAR_GPIO,  LEDC_CHANNEL_5, 90, 90,  0, 180, 0, false},
    {SERVO_RIGHT_GEAR_GPIO, LEDC_CHANNEL_6, 90, 90,  0, 180, 0, false}
};

static std::atomic<int> g_track_req_mode{kTrackStop};
static std::atomic<int> g_track_req_ms{0};
static std::atomic<int> g_track_req_seq{0};

static uint32_t ServoAngleToDuty(int angle) {
    if (angle < 0) angle = 0;
    if (angle > 180) angle = 180;
    uint32_t pulse_us = 500 + (angle * 2000) / 180;
    return (pulse_us * 16383) / 20000;
}

static void ServoWriteAngle(int idx, int angle) {
    uint32_t duty = ServoAngleToDuty(angle);
    ledc_set_duty(LEDC_LOW_SPEED_MODE, g_servos[idx].channel, duty);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, g_servos[idx].channel);
    g_servos[idx].is_attached = true;
}

static void ServoDetach(int idx) {
    ledc_set_duty(LEDC_LOW_SPEED_MODE, g_servos[idx].channel, 0);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, g_servos[idx].channel);
    g_servos[idx].is_attached = false;
}

static void SetServoTargetSafe(int idx, int target) {
    if (idx < 0 || idx >= SERVO_UPPER_NUM) return;
    if (target < g_servos[idx].min_angle) target = g_servos[idx].min_angle;
    if (target > g_servos[idx].max_angle) target = g_servos[idx].max_angle;
    g_servos[idx].target_angle = target;
    g_servos[idx].hold_counter = 0;
}

static int CalcTrack360Angle(int idx, int dir_sign, int speed_offset) {
    int stop_angle = (idx == GEAR_LEFT_IDX) ? GEAR_LEFT_STOP_ANGLE : GEAR_RIGHT_STOP_ANGLE;
    if (dir_sign == 0 || speed_offset <= 0) return stop_angle;

    bool invert = (idx == GEAR_LEFT_IDX) ? (GEAR_LEFT_INVERT != 0) : (GEAR_RIGHT_INVERT != 0);
    int actual_dir = invert ? -dir_sign : dir_sign;
    int val = stop_angle + actual_dir * speed_offset;
    if (val < 0) val = 0;
    if (val > 180) val = 180;
    return val;
}

static void StartTrack360Move(int mode, int duration_ms) {
    if (mode <= kTrackStop || mode > kTrackTurnRight || duration_ms <= 0) {
        g_track_req_mode.store(kTrackStop);
        g_track_req_ms.store(0);
    } else {
        if (duration_ms < 300) duration_ms = 300;
        if (duration_ms > 4000) duration_ms = 4000;
        g_track_req_mode.store(mode);
        g_track_req_ms.store(duration_ms);
    }
    g_track_req_seq.fetch_add(1);
}

static void StaggeredServoTask(void* arg) {
    vTaskDelay(pdMS_TO_TICKS(3000));

    // 开机仅对 1~4 号 180° 定位舵机错峰归中；5/6 号 360° 舵机直接保持断电静默
    for (int i = 0; i < SERVO_UPPER_NUM; i++) {
        ServoWriteAngle(i, 90);
        vTaskDelay(pdMS_TO_TICKS(200));
        ServoDetach(i);
        vTaskDelay(pdMS_TO_TICKS(60));
    }
    ServoDetach(GEAR_LEFT_IDX);
    ServoDetach(GEAR_RIGHT_IDX);

    int active_upper_idx = -1;
    bool track_active = false;
    int track_mode = kTrackStop;
    int track_total_ticks = 0;
    int track_tick = 0;
    int track_stagger_ticks = 0;
    int left_cur_spd = 0;
    int right_cur_spd = 0;
    int last_track_seq = g_track_req_seq.load();

    int cooldown_ticks = 0;
    int auto_reset_ticks = 0;
    int idle_listen_ticks = 0;
    int touch_hold_ticks = 0;
    bool touch_long_triggered = false;

    constexpr int kAutoListenTicks = AUTO_LISTEN_RETRY_MS / SERVO_STEP_MS;
    constexpr bool kStrictSinglePower = (GEAR_360_STRICT_SINGLE_POWER != 0);

    while (true) {
        vTaskDelay(pdMS_TO_TICKS(SERVO_STEP_MS));

        DeviceState cur_state = Application::GetInstance().GetDeviceState();
        if (cur_state == kDeviceStateStarting) {
            idle_listen_ticks = 0;
            touch_hold_ticks = 0;
            touch_long_triggered = false;
            vTaskDelay(pdMS_TO_TICKS(200));
            continue;
        }

        // 0. 头顶触摸传感器长按 5 秒检测（任何联网/对话状态下均随时响应，方便外出换连 WiFi）
        bool touch_now = (gpio_get_level(SENSOR_TOUCH_GPIO) == 1);
        bool touch_short_released = false;
        if (touch_now) {
            touch_hold_ticks++;
            if (touch_hold_ticks == TOUCH_HINT_TICKS && !touch_long_triggered &&
                cur_state != kDeviceStateWifiConfiguring) {
                Application::GetInstance().Schedule([]() {
                    auto display = Board::GetInstance().GetDisplay();
                    if (display) {
                        display->SetChatMessage("system", "再按2秒进入WiFi配网...");
                    }
                });
            } else if (touch_hold_ticks >= TOUCH_WIFI_CONFIG_TICKS && !touch_long_triggered) {
                touch_long_triggered = true;
                StartTrack360Move(kTrackStop, 0);
                for (int i = 0; i < SERVO_UPPER_NUM; i++) {
                    SetServoTargetSafe(i, 90);
                }
                if (cur_state != kDeviceStateWifiConfiguring) {
                    Application::GetInstance().Schedule([]() {
                        auto display = Board::GetInstance().GetDisplay();
                        if (display) {
                            display->SetChatMessage("system", "正在进入WiFi配网模式...");
                        }
                        TriggerBoardWifiConfig();
                    });
                }
            }
        } else {
            if (!touch_long_triggered && touch_hold_ticks >= 2 && touch_hold_ticks < TOUCH_PAT_MAX_TICKS) {
                touch_short_released = true;
            }
            touch_hold_ticks = 0;
            touch_long_triggered = false;
        }

        if (cur_state == kDeviceStateWifiConfiguring) {
            idle_listen_ticks = 0;
            vTaskDelay(pdMS_TO_TICKS(200));
            continue;
        }

        // 开机常驻聆听守卫：回到 Idle 待机态满 2 秒自动拉起聆听
        if (g_keep_listening.load() && cur_state == kDeviceStateIdle) {
            idle_listen_ticks++;
            if (idle_listen_ticks >= kAutoListenTicks) {
                idle_listen_ticks = 0;
                Application::GetInstance().Schedule([]() {
                    auto& app = Application::GetInstance();
                    if (app.GetDeviceState() == kDeviceStateIdle) {
                        app.ToggleChatState();
                    }
                });
            }
        } else {
            idle_listen_ticks = 0;
        }

        // 1. 接收新的 360° 底盘定时运动指令
        int cur_seq = g_track_req_seq.load();
        if (cur_seq != last_track_seq) {
            last_track_seq = cur_seq;
            int req_mode = g_track_req_mode.load();
            int req_ms   = g_track_req_ms.load();

            ServoDetach(GEAR_LEFT_IDX);
            ServoDetach(GEAR_RIGHT_IDX);
            track_active = false;
            left_cur_spd = 0;
            right_cur_spd = 0;

            if (req_mode == kTrackStop || req_ms <= 0) {
                track_mode = kTrackStop;
                track_total_ticks = 0;
                track_tick = 0;
            } else {
                track_mode = req_mode;
                track_total_ticks = req_ms / SERVO_STEP_MS;
                if (track_total_ticks < 15) track_total_ticks = 15;
                track_tick = 0;
                track_stagger_ticks = track_total_ticks / 3;
                if (track_stagger_ticks > GEAR_360_STAGGER_TICKS) {
                    track_stagger_ticks = GEAR_360_STAGGER_TICKS;
                }
                cooldown_ticks = SERVO_COOLDOWN_TICKS;
            }
        }

        // 2. 空闲调度：优先执行 1~4 号上半身动作，完成后再启动 5/6 号 360° 履带
        if (active_upper_idx == -1 && !track_active) {
            if (cooldown_ticks > 0) {
                cooldown_ticks--;
                continue;
            }
            for (int i = 0; i < SERVO_UPPER_NUM; i++) {
                if (g_servos[i].current_angle != g_servos[i].target_angle) {
                    active_upper_idx = i;
                    g_servos[i].hold_counter = 0;
                    break;
                }
            }
            if (active_upper_idx == -1 && track_mode != kTrackStop) {
                track_active = true;
                track_tick = 0;
                left_cur_spd = 0;
                right_cur_spd = 0;
            }
        }

        // 3. 上半身 1~4 号 180° 舵机错峰驱动
        if (active_upper_idx != -1) {
            EspIdfStaggeredServo &s = g_servos[active_upper_idx];
            if (s.current_angle != s.target_angle) {
                int diff = s.target_angle - s.current_angle;
                s.current_angle += (std::abs(diff) <= SERVO_MAX_STEP_DEG) ? diff : ((diff > 0) ? SERVO_MAX_STEP_DEG : -SERVO_MAX_STEP_DEG);
                ServoWriteAngle(active_upper_idx, s.current_angle);
            } else {
                s.hold_counter++;
                if (s.hold_counter >= SERVO_HOLD_TICKS) {
                    ServoDetach(active_upper_idx);
                    active_upper_idx = -1;
                    cooldown_ticks = SERVO_COOLDOWN_TICKS;
                }
            }
            continue;
        }

        // 4. 5/6 号 360° 连续旋转履带定时驱动（油门 60 + 错峰软启动）
        if (track_active) {
            int dirL = 0;
            int dirR = 0;
            switch (track_mode) {
                case kTrackForward:   dirL =  1; dirR =  1; break;
                case kTrackBackward:  dirL = -1; dirR = -1; break;
                case kTrackTurnLeft:  dirL = -1; dirR =  1; break;
                case kTrackTurnRight: dirL =  1; dirR = -1; break;
                default:              dirL =  0; dirR =  0; break;
            }

            if (kStrictSinglePower) {
                constexpr int kAltOnTicks   = GEAR_360_ALT_ON_MS / SERVO_STEP_MS;
                constexpr int kAltDeadTicks = GEAR_360_ALT_DEAD_MS / SERVO_STEP_MS;
                constexpr int kHalfPeriod   = kAltOnTicks + kAltDeadTicks;
                constexpr int kFullPeriod   = kHalfPeriod * 2;
                int phase = track_tick % kFullPeriod;

                if (phase < kAltOnTicks) {
                    if (g_servos[GEAR_RIGHT_IDX].is_attached) ServoDetach(GEAR_RIGHT_IDX);
                    right_cur_spd = 0;
                    left_cur_spd += GEAR_360_RAMP_STEP;
                    if (left_cur_spd > GEAR_360_SPEED_OFFSET) left_cur_spd = GEAR_360_SPEED_OFFSET;
                    ServoWriteAngle(GEAR_LEFT_IDX, CalcTrack360Angle(GEAR_LEFT_IDX, dirL, left_cur_spd));
                } else if (phase < kHalfPeriod) {
                    if (g_servos[GEAR_LEFT_IDX].is_attached) ServoDetach(GEAR_LEFT_IDX);
                    if (g_servos[GEAR_RIGHT_IDX].is_attached) ServoDetach(GEAR_RIGHT_IDX);
                    left_cur_spd = 0;
                    right_cur_spd = 0;
                } else if (phase < kHalfPeriod + kAltOnTicks) {
                    if (g_servos[GEAR_LEFT_IDX].is_attached) ServoDetach(GEAR_LEFT_IDX);
                    left_cur_spd = 0;
                    right_cur_spd += GEAR_360_RAMP_STEP;
                    if (right_cur_spd > GEAR_360_SPEED_OFFSET) right_cur_spd = GEAR_360_SPEED_OFFSET;
                    ServoWriteAngle(GEAR_RIGHT_IDX, CalcTrack360Angle(GEAR_RIGHT_IDX, dirR, right_cur_spd));
                } else {
                    if (g_servos[GEAR_LEFT_IDX].is_attached) ServoDetach(GEAR_LEFT_IDX);
                    if (g_servos[GEAR_RIGHT_IDX].is_attached) ServoDetach(GEAR_RIGHT_IDX);
                    left_cur_spd = 0;
                    right_cur_spd = 0;
                }

                track_tick++;
                if (track_tick >= track_total_ticks && (phase == kFullPeriod - 1 || track_tick >= track_total_ticks + kFullPeriod)) {
                    ServoDetach(GEAR_LEFT_IDX);
                    ServoDetach(GEAR_RIGHT_IDX);
                    track_active = false;
                    track_mode = kTrackStop;
                    left_cur_spd = 0;
                    right_cur_spd = 0;
                    cooldown_ticks = SERVO_COOLDOWN_TICKS;
                }
            } else {
                int left_end_tick = track_total_ticks - track_stagger_ticks;

                if (track_tick < left_end_tick) {
                    left_cur_spd += GEAR_360_RAMP_STEP;
                    if (left_cur_spd > GEAR_360_SPEED_OFFSET) left_cur_spd = GEAR_360_SPEED_OFFSET;
                    ServoWriteAngle(GEAR_LEFT_IDX, CalcTrack360Angle(GEAR_LEFT_IDX, dirL, left_cur_spd));
                } else if (g_servos[GEAR_LEFT_IDX].is_attached) {
                    ServoDetach(GEAR_LEFT_IDX);
                    left_cur_spd = 0;
                }

                if (track_tick >= track_stagger_ticks && track_tick < track_total_ticks) {
                    right_cur_spd += GEAR_360_RAMP_STEP;
                    if (right_cur_spd > GEAR_360_SPEED_OFFSET) right_cur_spd = GEAR_360_SPEED_OFFSET;
                    ServoWriteAngle(GEAR_RIGHT_IDX, CalcTrack360Angle(GEAR_RIGHT_IDX, dirR, right_cur_spd));
                } else if (g_servos[GEAR_RIGHT_IDX].is_attached) {
                    ServoDetach(GEAR_RIGHT_IDX);
                    right_cur_spd = 0;
                }

                track_tick++;
                if (track_tick >= track_total_ticks) {
                    ServoDetach(GEAR_LEFT_IDX);
                    ServoDetach(GEAR_RIGHT_IDX);
                    track_active = false;
                    track_mode = kTrackStop;
                    left_cur_spd = 0;
                    right_cur_spd = 0;
                    cooldown_ticks = SERVO_COOLDOWN_TICKS;
                }
            }
            continue;
        }

        if (cur_state != kDeviceStateIdle && cur_state != kDeviceStateListening) {
            continue;
        }

        if (auto_reset_ticks > 0) {
            auto_reset_ticks--;
            if (auto_reset_ticks == 0) {
                for (int i = 0; i < SERVO_UPPER_NUM; i++) {
                    SetServoTargetSafe(i, 90);
                }
                if (g_matrix_display) {
                    g_matrix_display->SetGazeHint(0.0f);
                }
                Application::GetInstance().Schedule([]() {
                    auto display = Board::GetInstance().GetDisplay();
                    if (display) {
                        display->SetEmotion("neutral");
                    }
                });
            }
        } else if (!touch_now) {
            // 仅在未按住触摸键时触发短摸头与红外避障，避免长按 5 秒配网期间误触发动作
            bool left_ir_active = (gpio_get_level(SENSOR_IR_LEFT_GPIO) == 0);
            bool right_ir_active = (gpio_get_level(SENSOR_IR_RIGHT_GPIO) == 0);

            if (touch_short_released) {
                SetServoTargetSafe(0, 90);
                SetServoTargetSafe(1, 65);
                SetServoTargetSafe(2, 145);
                SetServoTargetSafe(3, 35);
                StartTrack360Move(kTrackForward, 700);
                auto_reset_ticks = 75;
                if (g_matrix_display) g_matrix_display->SetGazeHint(0.0f);

                Application::GetInstance().Schedule([]() {
                    auto& app = Application::GetInstance();
                    auto display = Board::GetInstance().GetDisplay();
                    if (display) {
                        display->SetEmotion("happy");
                        display->SetChatMessage("system", "感受到摸头啦~");
                    }
                    if (app.GetDeviceState() == kDeviceStateIdle) {
                        app.ToggleChatState();
                    }
                });
            } else if (left_ir_active && right_ir_active) {
                SetServoTargetSafe(0, 90);
                StartTrack360Move(kTrackBackward, 800);
                auto_reset_ticks = 75;
                if (g_matrix_display) g_matrix_display->SetGazeHint(0.0f);

                Application::GetInstance().Schedule([]() {
                    auto display = Board::GetInstance().GetDisplay();
                    if (display) {
                        display->SetEmotion("surprised");
                        display->SetChatMessage("system", "哇！离我太近啦！");
                    }
                });
            } else if (left_ir_active) {
                SetServoTargetSafe(0, 135);
                StartTrack360Move(kTrackTurnLeft, 550);
                auto_reset_ticks = 75;
                if (g_matrix_display) g_matrix_display->SetGazeHint(-3.0f);

                Application::GetInstance().Schedule([]() {
                    auto display = Board::GetInstance().GetDisplay();
                    if (display) {
                        display->SetEmotion("thinking");
                        display->SetChatMessage("system", "左边有动静 👀");
                    }
                });
            } else if (right_ir_active) {
                SetServoTargetSafe(0, 45);
                StartTrack360Move(kTrackTurnRight, 550);
                auto_reset_ticks = 75;
                if (g_matrix_display) g_matrix_display->SetGazeHint(3.0f);

                Application::GetInstance().Schedule([]() {
                    auto display = Board::GetInstance().GetDisplay();
                    if (display) {
                        display->SetEmotion("cool");
                        display->SetChatMessage("system", "右边有动静 👀");
                    }
                });
            }
        }
    }
}

static void InitStaggeredServosAndSensors() {
    gpio_config_t io_conf = {};
    io_conf.intr_type = GPIO_INTR_DISABLE;
    io_conf.mode = GPIO_MODE_INPUT;
    io_conf.pin_bit_mask = (1ULL << SENSOR_TOUCH_GPIO);
    io_conf.pull_down_en = GPIO_PULLDOWN_ENABLE;
    io_conf.pull_up_en = GPIO_PULLUP_DISABLE;
    gpio_config(&io_conf);

    io_conf.pin_bit_mask = (1ULL << SENSOR_IR_LEFT_GPIO) | (1ULL << SENSOR_IR_RIGHT_GPIO);
    io_conf.pull_down_en = GPIO_PULLDOWN_DISABLE;
    io_conf.pull_up_en = GPIO_PULLUP_ENABLE;
    gpio_config(&io_conf);

    ledc_timer_config_t timer_conf = {};
    timer_conf.speed_mode = LEDC_LOW_SPEED_MODE;
    timer_conf.duty_resolution = LEDC_TIMER_14_BIT;
    timer_conf.timer_num = LEDC_TIMER_1;
    timer_conf.freq_hz = 50;
    timer_conf.clk_cfg = LEDC_AUTO_CLK;
    ledc_timer_config(&timer_conf);

    for (int i = 0; i < SERVO_TOTAL_NUM; i++) {
        // 先复位引脚功能（清除 GPIO 3 默认 JTAG 等复用），再绑定 LEDC PWM 通道
        gpio_reset_pin(g_servos[i].pin);
        ledc_channel_config_t ch_conf = {};
        ch_conf.gpio_num = g_servos[i].pin;
        ch_conf.speed_mode = LEDC_LOW_SPEED_MODE;
        ch_conf.channel = g_servos[i].channel;
        ch_conf.timer_sel = LEDC_TIMER_1;
        ch_conf.duty = 0;
        ch_conf.hpoint = 0;
        ledc_channel_config(&ch_conf);
    }

    McpServer::GetInstance().AddTool("self.servo.set_angles",
        "控制机器人上半身四路180度定位舵机错峰转动。"
        "参数说明: head_lr为头左右(30~150, 90居中)；head_ud为头上下(55~125, 90居中)；"
        "left_hand为左手(20~160, 90自然下垂)；right_hand为右手(20~160, 90自然下垂)。",
        PropertyList({
            Property("head_lr", kPropertyTypeInteger, 90, 30, 150),
            Property("head_ud", kPropertyTypeInteger, 90, 55, 125),
            Property("left_hand", kPropertyTypeInteger, 90, 20, 160),
            Property("right_hand", kPropertyTypeInteger, 90, 20, 160)
        }),
        [](const PropertyList& properties) -> ReturnValue {
            SetServoTargetSafe(0, properties["head_lr"].value<int>());
            SetServoTargetSafe(1, properties["head_ud"].value<int>());
            SetServoTargetSafe(2, properties["left_hand"].value<int>());
            SetServoTargetSafe(3, properties["right_hand"].value<int>());
            return true;
        });

    McpServer::GetInstance().AddTool("self.chassis.move",
        "控制底盘5号和6号360度连续旋转履带定时移动。"
        "direction取值: 0=立即停止, 1=前进, 2=后退, 3=原地左转, 4=原地右转；"
        "duration_ms为持续运行毫秒数(300~4000, 默认1200)。",
        PropertyList({
            Property("direction", kPropertyTypeInteger, 1, 0, 4),
            Property("duration_ms", kPropertyTypeInteger, 1200, 300, 4000)
        }),
        [](const PropertyList& properties) -> ReturnValue {
            int dir = properties["direction"].value<int>();
            int dur = properties["duration_ms"].value<int>();
            StartTrack360Move(dir, dur);
            return true;
        });

    McpServer::GetInstance().AddTool("self.face.set_mode",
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

    McpServer::GetInstance().AddTool("self.system.set_always_listen",
        "控制机器人是否保持常驻聆听不休眠。enabled(1=保持常驻聆听不休眠, 0=允许休眠待机)。",
        PropertyList({
            Property("enabled", kPropertyTypeInteger, 1, 0, 1)
        }),
        [](const PropertyList& properties) -> ReturnValue {
            g_keep_listening.store(properties["enabled"].value<int>() != 0);
            return true;
        });

    xTaskCreate(StaggeredServoTask, "servo_stagger", 4096, nullptr, 2, nullptr);
}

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

    void InitializeTools() {
        // static LampController lamp(LAMP_GPIO); // 释放 GPIO 18 给右侧红外避障模块
    }

public:
    CompactWifiBoardLCD() :
        boot_button_(BOOT_BUTTON_GPIO) {
        g_board_instance = this;
        InitializeSpi();
        InitializeLcdDisplay();
        InitializeButtons();
        InitializeTools();

        if (DISPLAY_BACKLIGHT_PIN != GPIO_NUM_NC) {
            GetBacklight()->RestoreBrightness();
        }

        InitStaggeredServosAndSensors();

        McpServer::GetInstance().AddTool("self.servo.do_action",
            "控制机器人做出连贯肢体与360度履带底盘定时动作。action_type取值："
            "1=点头, 2=摇头, 3=举左手, 4=举右手, 5=双手欢呼, "
            "6=底盘前进(1.2秒), 7=底盘后退(1.2秒), 8=原地左转(0.6秒), 9=原地右转(0.6秒), 0=全部立正并立即停车。",
            PropertyList({
                Property("action_type", kPropertyTypeInteger, 0, 9)
            }),
            [](const PropertyList& properties) -> ReturnValue {
                int action_type = properties["action_type"].value<int>();
                switch (action_type) {
                    case 1: SetServoTargetSafe(1, 60); break;
                    case 2: SetServoTargetSafe(0, 135); break;
                    case 3: SetServoTargetSafe(2, 150); break;
                    case 4: SetServoTargetSafe(3, 30); break;
                    case 5:
                        SetServoTargetSafe(1, 65);
                        SetServoTargetSafe(2, 150);
                        SetServoTargetSafe(3, 30);
                        break;
                    case 6:
                        StartTrack360Move(kTrackForward, 1200);
                        break;
                    case 7:
                        StartTrack360Move(kTrackBackward, 1200);
                        break;
                    case 8:
                        StartTrack360Move(kTrackTurnLeft, 600);
                        break;
                    case 9:
                        StartTrack360Move(kTrackTurnRight, 600);
                        break;
                    case 0:
                    default:
                        for (int i = 0; i < SERVO_UPPER_NUM; i++) SetServoTargetSafe(i, 90);
                        StartTrack360Move(kTrackStop, 0);
                        break;
                }
                return true;
            });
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
