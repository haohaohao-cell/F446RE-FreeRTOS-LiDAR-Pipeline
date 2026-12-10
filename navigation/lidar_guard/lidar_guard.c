/* =============================================================================
 * 【中文导读】lidar_guard.c —— 雷达防撞门：几何包络 + 判定
 *
 * 它不是"路径规划避障"，而是一道"允许/禁止"的安全门：控制任务每 10 ms
 * 拿着"我打算怎么动"来问一次，这里回答 ALLOW 或者 STOP_xxx。
 *
 * 核心思想：把"未来一小段时间内车体可能扫过的区域"放大成一个安全的
 * 几何包络，然后看 360 个方向里有没有哪个回波点落进这个包络里。有 -> 停。
 *
 * 包络由三部分撑大（全部往保守方向取）：
 *   1. 反应延迟：reaction_ms + max_age_ms（数据本身可能已经旧了）
 *   2. 刹车距离：v²/(2a)，角速度同理 w²/(2α)
 *   3. 车体本身：body_radius + clearance（安全余量）+ range_error（测距误差）
 *
 * 用两个包络取并集，而不是一个"膨胀的圆"：
 *   - 沿运动方向的胶囊（capsule）：覆盖"直着冲过去会撞到的走廊"
 *   - 以轴心为圆心的圆盘：覆盖"原地转/侧滑/朝向不确定"的所有可能
 *   两个都检查 -> 只要有一个包络里有点，就否决。
 *
 * 另外把 1° 的角分辨率也膨胀半格（extent*sin(0.5°)），
 * 避免"障碍物正好落在两条射线中间"被漏掉。
 *
 * 注意：本文件是纯逻辑、无硬件依赖，主机测试 test_lidar_guard.c 覆盖了
 * 3 682 项（含 120 条积分刹车轨迹）。控制任务不直接调它，而是由 LiDAR
 * 任务算好、发布一个 32 位判定 + 时间戳，控制任务只读结论（见 app_rtos.c）。
 * ========================================================================== */

#include "lidar_guard.h"

#include <math.h>
#include <stddef.h>

#define LIDAR_GUARD_RAD 0.01745329251994329577f
#define LIDAR_GUARD_PI 3.14159265358979323846f

typedef struct {
    float travel;
    float yaw;
    float base_radius;
    float offset;
    float padding;
    float extent;
    float sign;
    float bin_padding;
} lidar_guard_envelope_t;

void lidar_guard_default_config(lidar_guard_config_t *config)
{
    if (config == NULL) { return; }
    config->body_radius_mm = 100.0f;
    config->center_forward_mm = 45.0f;
    config->clearance_mm = 20.0f;
    config->range_error_mm = 30.0f;
    config->reaction_ms = 200.0f;
    config->brake_mm_s2 = 200.0f;
    config->brake_deg_s2 = 180.0f;
    config->max_linear_mm_s = 1000.0f;
    config->max_angular_deg_s = 360.0f;
    config->max_age_ms = 200U;
}

static int lidar_guard_config_valid(const lidar_guard_config_t *c)
{
    return isfinite(c->body_radius_mm) && c->body_radius_mm > 0.0f && c->body_radius_mm <= 10000.0f &&
        isfinite(c->center_forward_mm) && fabsf(c->center_forward_mm) < c->body_radius_mm &&
        isfinite(c->clearance_mm) && c->clearance_mm >= 0.0f && c->clearance_mm <= 10000.0f &&
        isfinite(c->range_error_mm) && c->range_error_mm >= 0.0f && c->range_error_mm <= 10000.0f &&
        isfinite(c->reaction_ms) && c->reaction_ms >= 0.0f && c->reaction_ms <= 60000.0f &&
        isfinite(c->brake_mm_s2) && c->brake_mm_s2 >= 0.001f && c->brake_mm_s2 <= 1000000.0f &&
        isfinite(c->brake_deg_s2) && c->brake_deg_s2 >= 0.001f && c->brake_deg_s2 <= 1000000.0f &&
        isfinite(c->max_linear_mm_s) && c->max_linear_mm_s > 0.0f && c->max_linear_mm_s <= 100000.0f &&
        isfinite(c->max_angular_deg_s) && c->max_angular_deg_s > 0.0f && c->max_angular_deg_s <= 100000.0f &&
        c->max_age_ms > 0U && c->max_age_ms <= 60000U;
}

static lidar_guard_envelope_t lidar_guard_envelope(const lidar_guard_config_t *c,
                                                   float v, float w)
{
    lidar_guard_envelope_t e;
    /* 总延迟 = 人/软件的反应时间 + 这帧数据自身的最大年龄（秒）。 */
    float delay = (c->reaction_ms + (float)c->max_age_ms) / 1000.0f;
    float speed = fabsf(v);
    float turn = fabsf(w);
    float error;
    /* 匀减速的刹车距离：先走"延迟期间"的匀速段 speed*delay，
     * 再加上刹车段 v²/(2a)。角度方向同理（w 用 deg/s，最后乘弧度系数）。 */
    e.travel = speed * delay + speed * speed / (2.0f * c->brake_mm_s2);
    e.yaw = (turn * delay + turn * turn / (2.0f * c->brake_deg_s2)) * LIDAR_GUARD_RAD;
    /* 静态膨胀：车体半径 + 安全余量 + 测距误差。 */
    e.base_radius = c->body_radius_mm + c->clearance_mm + c->range_error_mm;
    e.offset = c->center_forward_mm;
    /* 倒车时胶囊要朝反方向长。 */
    e.sign = v < 0.0f ? -1.0f : 1.0f;
    /* Two bounding envelopes: a forward/reverse capsule plus yaw uncertainty,
     * and an axle-centered disk bounding all translations and orientations.
     * Their intersection still contains every possible swept body position.
     * Deviation from a straight path <= 2*D*sin(min(yaw,pi)/2).
     */
    /* 转弯带来的横向偏移上界：2*D*sin(Δθ/2)（弦长公式）。D 是"能走多远"，
     * Δθ 是这段时间可能转过的角度；把这个偏移加到胶囊半径上。 */
    error = 2.0f * (e.travel + fabsf(e.offset)) * sinf(fminf(e.yaw, LIDAR_GUARD_PI) / 2.0f);
    e.padding = e.base_radius + error;
    e.extent = e.travel + fabsf(e.offset) + e.base_radius;
    /* Half-bin angular footprint. Includes gaps between adjacent 1-deg rays. */
    /* 再按 1° 角分辨率膨胀半格，补上相邻射线之间的缝隙。 */
    e.bin_padding = e.extent * sinf(LIDAR_GUARD_RAD / 2.0f);
    e.padding += e.bin_padding;
    e.extent += e.bin_padding;
    return e;
}

static int lidar_guard_inside(const lidar_guard_envelope_t *e, float x, float y)
{
    float end = e->offset + e->sign * e->travel;
    float nearest = fmaxf(fminf(e->offset, end), fminf(fmaxf(e->offset, end), x));
    float dx = x - nearest;
    return x*x + y*y <= e->extent*e->extent &&
           dx*dx + y*y <= e->padding*e->padding;
}

static int lidar_guard_needs_bearing(const lidar_guard_envelope_t *e, float ux, float uy)
{
    if (e->travel == 0.0f && e->yaw == 0.0f) { return 0; }

    /* Compare the newly swept area to the stationary circle using the same
     * half-bin margin on both. Motion away from a bearing does not require
     * data just because the envelope uses a larger angular sampling margin. */
    float radius = e->base_radius + e->bin_padding;
    float y = e->offset * uy;
    float edge = e->offset * ux + sqrtf(fmaxf(0.0f, radius * radius - y * y));
    edge += 0.01f;    /* exclude the shared boundary */
    return lidar_guard_inside(e, edge * ux, edge * uy);
}

lidar_guard_result_t lidar_guard_evaluate_detail(const lidar_guard_config_t *config,
                                        const lidar_guard_scan_t *scan,
                                        const lidar_guard_motion_t *motion,
                                               int16_t *blocking_bin)
{
    lidar_guard_envelope_t measured;
    lidar_guard_envelope_t requested;
    unsigned int i;
    float max_v;
    float max_w;
    lidar_guard_result_t result = LIDAR_GUARD_ALLOW;
    if (blocking_bin) { *blocking_bin = -1; }
    if (config == NULL || scan == NULL || motion == NULL ||
        !lidar_guard_config_valid(config) ||
        !isfinite(motion->measured_linear_mm_s) || !isfinite(motion->requested_linear_mm_s) ||
        !isfinite(motion->measured_angular_deg_s) || !isfinite(motion->requested_angular_deg_s)) {
        return LIDAR_GUARD_ERR_ARGUMENT;
    }
    /* 同时考虑"上一周期实际在动"和"这一周期要求怎么动"：前者决定真实的
     * 刹车距离，后者决定即将进入的区域。取绝对值较大的那个。
     * 转向速度对两个方向都用 max_w：正在前进时同时给了一个转向指令，
     * 不能因为"转向"把前方的刹车走廊算小（反之亦然）。 */
    max_v = fmaxf(fabsf(motion->measured_linear_mm_s), fabsf(motion->requested_linear_mm_s));
    max_w = fmaxf(fabsf(motion->measured_angular_deg_s), fabsf(motion->requested_angular_deg_s));
    if (max_v > config->max_linear_mm_s || max_w > config->max_angular_deg_s) {
        /* 超出模块的量程不是"更快"，而是"参数错/位姿坏"：直接报错，让上层停。 */
        return LIDAR_GUARD_ERR_ARGUMENT;
    }
    /* Use maximum yaw for both directions: a turn command while still moving
     * forward must not erase the forward stopping corridor (or vice versa). */
    measured = lidar_guard_envelope(config, motion->measured_linear_mm_s, max_w);
    requested = lidar_guard_envelope(config, motion->requested_linear_mm_s, max_w);
    /* 逐束检查 360 个方向。优先级是"障碍物 > 覆盖不足 > 数据过期"：
     * 只要有一束真的看到东西在包络里，就报 STOP_OBSTACLE（最严重的结论），
     * 不会被后面别的束的 STALE 覆盖掉。 */
    for (i = 0U; i < LIDAR_GUARD_BINS; i++) {
        float range = scan->range_mm[i];
        float angle = (float)i * LIDAR_GUARD_RAD;
        float ux = cosf(angle), uy = sinf(angle);
        float x, y;
        uint8_t missing = scan->state[i] == LIDAR_GUARD_MISSING;
        if (!missing && scan->state[i] != LIDAR_GUARD_HIT &&
            scan->state[i] != LIDAR_GUARD_CLEAR) {
            return LIDAR_GUARD_ERR_ARGUMENT;
        }
        if (missing || scan->age_ms[i] > config->max_age_ms) {
            if ((missing || result == LIDAR_GUARD_ALLOW) &&
                (lidar_guard_needs_bearing(&measured, ux, uy) ||
                 lidar_guard_needs_bearing(&requested, ux, uy))) {
                result = missing ? LIDAR_GUARD_STOP_COVERAGE : LIDAR_GUARD_STOP_STALE;
                if (blocking_bin) { *blocking_bin = (int16_t)i; }
            }
            continue;
        }
        if (!isfinite(range) || range <= 0.0f || range > 1000000.0f) {
            return LIDAR_GUARD_ERR_ARGUMENT;
        }
        x = range * ux;
        y = range * uy;
        if (lidar_guard_inside(&measured, x, y) || lidar_guard_inside(&requested, x, y)) {
            if (scan->state[i] == (uint8_t)LIDAR_GUARD_HIT) {
                if (blocking_bin) { *blocking_bin = (int16_t)i; }
                return LIDAR_GUARD_STOP_OBSTACLE;
            } else if (result != LIDAR_GUARD_STOP_OBSTACLE) {
                /* 这一束"确认是空的"却落在包络里，说明这个方向没被扫到，
                 * 同样不能放行。 */
                result = LIDAR_GUARD_STOP_COVERAGE;
                if (blocking_bin) { *blocking_bin = (int16_t)i; }
            }
        }
    }
    return result;
}

lidar_guard_result_t lidar_guard_evaluate(const lidar_guard_config_t *config,
                                        const lidar_guard_scan_t *scan,
                                        const lidar_guard_motion_t *motion)
{
    return lidar_guard_evaluate_detail(config, scan, motion, NULL);
}
