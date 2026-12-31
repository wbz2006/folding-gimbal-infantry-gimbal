/**
 * @file vision_controller.c
 * @brief 独立无全局耦合的 SP 视觉自瞄目标映射、边界前馈保护与火控解算状态机
 */
#include "vision_controller.h"
#include "general_def.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

static float VisionClamp(float value, float min_value, float max_value)
{
    if (value < min_value)
        return min_value;
    if (value > max_value)
        return max_value;
    return value;
}

static float VisionWrapDeg180(float angle_deg)
{
    if (!isfinite(angle_deg))
        return 0.0f;
    angle_deg -= 360.0f * roundf(angle_deg / 360.0f);
    if (angle_deg > 180.0f)
        angle_deg -= 360.0f;
    else if (angle_deg < -180.0f)
        angle_deg += 360.0f;
    return angle_deg;
}

static uint8_t VisionTickFresh(uint32_t now_ms, uint32_t rx_tick_ms, float timeout_ms)
{
    if (!isfinite(timeout_ms) || timeout_ms < 0.0f)
        return 0u;
    int32_t delta = (int32_t)(now_ms - rx_tick_ms);
    /* 允许 ISR 在主任务刚读取 now_ms 后 1~2ms 内写入更晚时间戳，不误判超时。 */
    if (delta < 0)
        return (delta >= -10) ? 1u : 0u;
    return ((float)delta <= timeout_ms) ? 1u : 0u;
}

static void VisionZeroOutwardFF(float target, float feedback, float min_limit, float max_limit,
                                float *speed_ff, float *acc_ff)
{
    if (target >= max_limit || feedback >= max_limit)
    {
        if (*speed_ff > 0.0f)
            *speed_ff = 0.0f;
        if (*acc_ff > 0.0f)
            *acc_ff = 0.0f;
    }
    if (target <= min_limit || feedback <= min_limit)
    {
        if (*speed_ff < 0.0f)
            *speed_ff = 0.0f;
        if (*acc_ff < 0.0f)
            *acc_ff = 0.0f;
    }
}

Vision_Controller_Config_s VisionControllerDefaultConfig(void)
{
    Vision_Controller_Config_s cfg = {
        .yaw_dir = 1.0f,
        .pitch_dir = 1.0f,
        .control_timeout_ms = 50.0f,
        .yaw_max_step_deg = 90.0f,
        .yaw_deadband_deg = 0.0f,
        .pitch_min_deg = -15.0f,
        .pitch_max_deg = 15.0f,
        .yaw_speed_ff_gain = 1.0f,
        .pitch_speed_ff_gain = 1.0f,
        .yaw_acc_ff_gain = 1.0f,
        .pitch_acc_ff_gain = 1.0f,
        .yaw_fire_inhibit_deg = 0.0f,
        .yaw_fire_resume_deg = 0.0f,
        .fire_policy = VISION_FIRE_POLICY_MODE2_LEVEL,
    };
    return cfg;
}

void VisionControllerInit(VisionControllerInstance *inst, const Vision_Controller_Config_s *cfg)
{
    if (inst == NULL)
        return;
    memset(inst, 0, sizeof(*inst));
    inst->cfg = (cfg != NULL) ? *cfg : VisionControllerDefaultConfig();
}

void VisionControllerReset(VisionControllerInstance *inst, float current_yaw_total_deg, float current_pitch_deg)
{
    if (inst == NULL)
        return;
    inst->active = 0u;
    inst->frame_seen = 0u;
    inst->had_tracking = 0u;
    inst->fire_seq_ready = 0u;
    inst->yaw_fire_inhibited = 0u;
    inst->hold_yaw_deg = isfinite(current_yaw_total_deg) ? current_yaw_total_deg : 0.0f;
    inst->hold_pitch_deg = isfinite(current_pitch_deg)
                               ? VisionClamp(current_pitch_deg, inst->cfg.pitch_min_deg, inst->cfg.pitch_max_deg)
                               : 0.0f;
}

void VisionControllerStep(VisionControllerInstance *inst,
                          const Vision_Gimbal_Feedback_s *fb,
                          const Vision_Recv_Data_s *frame,
                          uint32_t frame_id,
                          uint32_t rx_tick_ms,
                          const Vision_Fire_Event_s *fire_event,
                          Vision_Ctrl_Output_s *out)
{
    if (out == NULL)
        return;
    memset(out, 0, sizeof(*out));
    if (inst == NULL || fb == NULL)
        return;

    float cur_yaw_total = isfinite(fb->current_yaw_total_deg) ? fb->current_yaw_total_deg : inst->hold_yaw_deg;
    float cur_yaw_single = isfinite(fb->current_yaw_single_deg) ? fb->current_yaw_single_deg : 0.0f;
    float cur_pitch = isfinite(fb->current_pitch_deg)
                          ? VisionClamp(fb->current_pitch_deg, inst->cfg.pitch_min_deg, inst->cfg.pitch_max_deg)
                          : inst->hold_pitch_deg;

    /* 1. 未放行控制权限（如折叠态、过渡态、急停或手动模式）：清空状态并同步基线，防止恢复时跳变或补射。 */
    if (!fb->allow_control)
    {
        inst->active = 0u;
        inst->frame_seen = 0u;
        inst->had_tracking = 0u;
        inst->fire_seq_ready = 0u;
        inst->yaw_fire_inhibited = 0u;
        inst->last_frame_id = frame_id;
        if (fire_event != NULL)
            inst->seen_fire_seq = fire_event->sequence;
        inst->hold_yaw_deg = cur_yaw_total;
        inst->hold_pitch_deg = cur_pitch;
        out->yaw_target_deg = cur_yaw_total;
        out->pitch_target_deg = cur_pitch;
        return;
    }

    /* 2. 首次切入自瞄：先锁定当前姿态并建立 frame_id 与 fire_event 基线，等待一帧新视觉数据到达。 */
    uint8_t entering = (inst->active == 0u);
    if (entering)
    {
        inst->active = 1u;
        inst->frame_seen = 0u;
        inst->had_tracking = 0u;
        inst->yaw_fire_inhibited = 0u;
        inst->last_frame_id = frame_id;
        inst->hold_yaw_deg = cur_yaw_total;
        inst->hold_pitch_deg = cur_pitch;
        if (fire_event != NULL)
            inst->seen_fire_seq = fire_event->sequence;
        inst->fire_seq_ready = 1u;
    }
    else if (frame != NULL && frame_id != inst->last_frame_id)
    {
        inst->last_frame_id = frame_id;
        inst->frame_seen = 1u;
    }

    /* 自瞄放行态允许摩擦轮独立预转，实际拨弹仍受 fire_active / fire_edge_trigger 与上层热量门控约束。 */
    out->friction_on = 1u;

    uint8_t fb_finite = isfinite(fb->current_yaw_total_deg) &&
                        isfinite(fb->current_yaw_single_deg) &&
                        isfinite(fb->current_pitch_deg);
    uint8_t mode_active = (frame != NULL) &&
                          (frame->mode == VISION_RX_MODE_CONTROL ||
                           frame->mode == VISION_RX_MODE_CONTROL_AND_FIRE);
    uint8_t values_finite = (frame != NULL) && isfinite(frame->yaw) && isfinite(frame->pitch);
    uint8_t tracking_valid = !entering && fb->vision_online && inst->frame_seen &&
                             fb_finite && mode_active && values_finite &&
                             VisionTickFresh(fb->now_ms, rx_tick_ms, inst->cfg.control_timeout_ms);

    if (inst->had_tracking && !tracking_valid)
    {
        /* 目标丢失或超时的瞬间捕获当前实际姿态保持，禁止回跳 0 度或沿用过期目标。 */
        inst->hold_yaw_deg = cur_yaw_total;
        inst->hold_pitch_deg = cur_pitch;
    }
    inst->had_tracking = tracking_valid;

    if (!tracking_valid)
    {
        inst->yaw_fire_inhibited = 0u;
        if (fire_event != NULL)
            inst->seen_fire_seq = fire_event->sequence;
        out->tracking_valid = 0u;
        out->yaw_target_deg = inst->hold_yaw_deg;
        out->pitch_target_deg = inst->hold_pitch_deg;
        return;
    }

    /* 3. 世界系绝对 Yaw 按最短路径差映射到多圈 YawTotalAngle，带死区与单帧限幅防坏帧。 */
    float target_yaw_abs = frame->yaw * inst->cfg.yaw_dir;
    float yaw_error_raw = VisionWrapDeg180(target_yaw_abs - cur_yaw_single);
    float yaw_error = yaw_error_raw;
    if (inst->cfg.yaw_deadband_deg > 0.0f && fabsf(yaw_error) <= inst->cfg.yaw_deadband_deg)
        yaw_error = 0.0f;
    float max_step = (inst->cfg.yaw_max_step_deg > 0.0f) ? inst->cfg.yaw_max_step_deg : 90.0f;
    yaw_error = VisionClamp(yaw_error, -max_step, max_step);

    float yaw_target = cur_yaw_total + yaw_error;
    float pitch_target = VisionClamp(frame->pitch * inst->cfg.pitch_dir,
                                     inst->cfg.pitch_min_deg, inst->cfg.pitch_max_deg);

    float yaw_speed_ff = isfinite(frame->yaw_vel)
                             ? (frame->yaw_vel * inst->cfg.yaw_dir * inst->cfg.yaw_speed_ff_gain * DEGREE_2_RAD)
                             : 0.0f;
    float yaw_acc_ff = isfinite(frame->yaw_acc)
                           ? (frame->yaw_acc * inst->cfg.yaw_dir * inst->cfg.yaw_acc_ff_gain * DEGREE_2_RAD)
                           : 0.0f;
    float pitch_speed_ff = isfinite(frame->pitch_vel)
                               ? (frame->pitch_vel * inst->cfg.pitch_dir * inst->cfg.pitch_speed_ff_gain * DEGREE_2_RAD)
                               : 0.0f;
    float pitch_acc_ff = isfinite(frame->pitch_acc)
                             ? (frame->pitch_acc * inst->cfg.pitch_dir * inst->cfg.pitch_acc_ff_gain * DEGREE_2_RAD)
                             : 0.0f;

    /* 4. 软件边界钳位与越界向外前馈切除（向内返回前馈保留）。 */
    if (fb->yaw_limit_enable && fb->yaw_min_deg < fb->yaw_max_deg)
    {
        yaw_target = VisionClamp(yaw_target, fb->yaw_min_deg, fb->yaw_max_deg);
        VisionZeroOutwardFF(yaw_target, cur_yaw_total, fb->yaw_min_deg, fb->yaw_max_deg,
                            &yaw_speed_ff, &yaw_acc_ff);
    }
    VisionZeroOutwardFF(pitch_target, cur_pitch, inst->cfg.pitch_min_deg, inst->cfg.pitch_max_deg,
                        &pitch_speed_ff, &pitch_acc_ff);

    out->tracking_valid = 1u;
    out->yaw_target_deg = yaw_target;
    out->pitch_target_deg = pitch_target;
    out->yaw_speed_ff_rad_s = yaw_speed_ff;
    out->pitch_speed_ff_rad_s = pitch_speed_ff;
    out->yaw_acc_ff_rad_s2 = yaw_acc_ff;
    out->pitch_acc_ff_rad_s2 = pitch_acc_ff;

    /* 5. Yaw 跟踪误差迟滞禁火门控（> inhibit 禁火，回落 <= resume 恢复；<= 0 关闭）。 */
    const float inhibit_deg = inst->cfg.yaw_fire_inhibit_deg;
    if (isfinite(inhibit_deg) && inhibit_deg > 0.0f)
    {
        float resume_deg = inst->cfg.yaw_fire_resume_deg;
        if (!isfinite(resume_deg) || resume_deg < 0.0f)
            resume_deg = 0.0f;
        else if (resume_deg > inhibit_deg)
            resume_deg = inhibit_deg;

        const float abs_yaw_err = fabsf(yaw_error_raw);
        if (abs_yaw_err > inhibit_deg)
            inst->yaw_fire_inhibited = 1u;
        else if (abs_yaw_err <= resume_deg)
            inst->yaw_fire_inhibited = 0u;
    }
    else
    {
        inst->yaw_fire_inhibited = 0u;
    }

    /* 6. 开火策略输出与上升沿去重（不积压、不补射过期事件，受 Yaw 误差门控约束）。 */
    const uint8_t fire_allowed = (inst->yaw_fire_inhibited == 0u) ? 1u : 0u;
    if (fire_allowed)
    {
        if (inst->cfg.fire_policy == VISION_FIRE_POLICY_MODE12_BURST)
            out->fire_active = 1u;
        else
            out->fire_active = (frame->mode == VISION_RX_MODE_CONTROL_AND_FIRE) ? 1u : 0u;
    }
    else
    {
        out->fire_active = 0u;
    }

    if (fire_event != NULL && inst->fire_seq_ready &&
        fire_event->sequence != 0u && fire_event->sequence != inst->seen_fire_seq)
    {
        inst->seen_fire_seq = fire_event->sequence;
        if (fire_allowed && VisionTickFresh(fb->now_ms, fire_event->rx_tick_ms, inst->cfg.control_timeout_ms))
            out->fire_edge_trigger = 1u;
    }
}

void VisionControllerUpdateFromMaster(VisionControllerInstance *inst,
                                      const Vision_Gimbal_Feedback_s *fb,
                                      Vision_Ctrl_Output_s *out)
{
    if (fb == NULL || out == NULL)
        return;

    Vision_Recv_Data_s snap;
    uint32_t frame_id = 0u;
    uint32_t rx_tick_ms = 0u;
    Vision_Fire_Event_s fire_event = {0};
    uint8_t ok = VisionGetFireSnapshot(&snap, &frame_id, &rx_tick_ms, &fire_event);

    Vision_Gimbal_Feedback_s local_fb = *fb;
    local_fb.vision_online = VisionIsOnline();

    VisionControllerStep(inst, &local_fb, ok ? &snap : NULL, frame_id, rx_tick_ms, &fire_event, out);
}
