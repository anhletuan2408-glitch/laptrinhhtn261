/**
 * @file hall.h
 * @brief Driver cảm biến Hall đo vòng quay bánh xe (lớp Driver) — lõi C thuần.
 *
 * hall_on_pulse() được gọi từ ISR (cạnh tích cực) với thời điểm tính bằng micro giây.
 * Mọi phép trừ thời gian dùng số học uint32_t không dấu nên đúng cả khi bộ đếm µs tràn.
 * Port STM32F411 (port/hall_port_stm32.h) lo EXTI, timer µs và critical section khi lấy snapshot.
 */
#ifndef HALL_H
#define HALL_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint32_t pulse_count;     /* tổng số xung hợp lệ từ lúc init */
    uint32_t last_pulse_us;   /* thời điểm xung hợp lệ gần nhất (chỉ có nghĩa khi pulse_count > 0) */
    uint32_t last_period_us;  /* khoảng cách giữa 2 xung hợp lệ gần nhất; 0 nếu mới có < 2 xung */
} hall_snapshot_t;

typedef struct {
    volatile uint32_t pulse_count;
    volatile uint32_t last_pulse_us;
    volatile uint32_t last_period_us;
    uint32_t debounce_us;     /* xung đến sớm hơn debounce_us kể từ xung hợp lệ trước bị bỏ */
} hall_t;

/** Reset bộ đếm, lưu debounce_us. */
void hall_init(hall_t *h, uint32_t debounce_us);

/**
 * Gọi trong ISR. Xung đầu tiên: count=1, last_pulse_us=now_us, last_period_us=0.
 * Xung sau: nếu (now_us - last_pulse_us) < debounce_us thì bỏ qua; ngược lại
 * last_period_us = now_us - last_pulse_us, last_pulse_us = now_us, count++.
 * h == NULL → không làm gì.
 */
void hall_on_pulse(hall_t *h, uint32_t now_us);

/**
 * Chép trạng thái sang out. KHÔNG tự khoá — trên STM32 dùng hall_port_stm32_snapshot().
 * h hoặc out NULL → không làm gì.
 */
void hall_get_snapshot(const hall_t *h, hall_snapshot_t *out);

#ifdef __cplusplus
}
#endif

#endif /* HALL_H */
