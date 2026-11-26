/**
 * @file speed.h
 * @brief Tính tốc độ, gia tốc dọc và quãng đường từ xung Hall (lớp Service) — C thuần.
 *
 * Gọi speed_update() định kỳ (mặc định mỗi 100 ms) với snapshot Hall và thời điểm hiện tại (µs).
 */
#ifndef SPEED_H
#define SPEED_H

#include <stdbool.h>
#include <stdint.h>

#include "hall.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    float    wheel_circumference_m;  /* mặc định 0.204 m (bánh Ø65 mm) */
    uint16_t pulses_per_rev;         /* số nam châm trên bánh; mặc định 1 */
    uint32_t timeout_us;             /* không có xung quá lâu → tốc độ 0; mặc định 2 000 000 */
    float    ema_alpha;              /* hệ số lọc EMA (0,1]; 1 = không lọc; mặc định 0.5 */
} speed_config_t;

typedef struct {
    speed_config_t cfg;
    bool     has_prev;
    uint32_t prev_count;
    uint32_t prev_time_us;
    float    speed_mps;      /* tốc độ đã lọc */
    float    accel_mps2;     /* (speed_mps mới - speed_mps cũ) / dt */
    float    distance_m;     /* tổng quãng đường */
} speed_t;

void speed_default_config(speed_config_t *cfg);

/** Lưu cấu hình (ppr==0 coi như 1; alpha ngoài (0,1] coi như 1) và reset trạng thái về 0. */
void speed_init(speed_t *s, const speed_config_t *cfg);

/**
 * Cập nhật một chu kỳ.
 * - Lần gọi đầu: chỉ ghi nhận prev_count/prev_time_us, speed = accel = 0.
 * - distance_m += (pulse_count - prev_count) * circumference / ppr.
 * - Tốc độ thô:
 *     + pulse_count == 0, hoặc (now_us - last_pulse_us) >= timeout_us  → 0
 *     + last_period_us == 0 (mới 1 xung)                                → 0
 *     + ngược lại v = (circumference/ppr) / (last_period_us·1e-6);
 *       nếu (now_us - last_pulse_us) > last_period_us (xe đang chậm lại, chưa có xung mới)
 *       thì dùng chu kỳ (now_us - last_pulse_us) thay cho last_period_us.
 * - Lọc: speed = alpha·v + (1-alpha)·speed; nếu v == 0 thì speed = 0 ngay (dừng hẳn).
 * - accel = (speed_mới - speed_cũ) / dt với dt = (now_us - prev_time_us)·1e-6; dt == 0 → giữ accel cũ.
 * s hoặc snap NULL → không làm gì.
 */
void speed_update(speed_t *s, const hall_snapshot_t *snap, uint32_t now_us);

float speed_get_mps(const speed_t *s);
float speed_get_kmh(const speed_t *s);         /* mps * 3.6 */
float speed_get_accel_mps2(const speed_t *s);
float speed_get_distance_m(const speed_t *s);

#ifdef __cplusplus
}
#endif

#endif /* SPEED_H */
