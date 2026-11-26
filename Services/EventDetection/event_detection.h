/**
 * @file event_detection.h
 * @brief Phát hiện phanh gấp / va chạm từ gia tốc (lớp Service) — C thuần.
 *
 * Đầu vào là gia tốc đã hiệu chuẩn (đứng yên: ax≈0, ay≈0, az≈+1 g), +X = phía trước xe.
 * Gia tốc động (bỏ trọng lực): a_dyn = sqrt(ax² + ay² + (az - 1)²).
 */
#ifndef EVENT_DETECTION_H
#define EVENT_DETECTION_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    EVT_NONE       = 0,
    EVT_HARD_BRAKE = 1,  /* phanh gấp */
    EVT_CRASH      = 2,  /* va chạm */
    EVT_USER_MARK  = 3   /* người dùng nhấn nút đánh dấu (do nhánh HMI tạo, khai báo chung ở đây) */
} event_type_t;

typedef struct {
    event_type_t type;
    uint32_t     timestamp_ms;  /* thời điểm phát hiện (bằng timestamp_ms của mẫu kích hoạt) */
    float        peak_g;        /* HARD_BRAKE: |ax| lớn nhất trong đợt phanh; CRASH: a_dyn của mẫu kích hoạt */
    float        speed_kmh;     /* HARD_BRAKE: tốc độ lúc bắt đầu đợt phanh; CRASH: tốc độ của mẫu kích hoạt */
} event_t;

typedef struct {
    float    brake_threshold_g;     /* ax <= -brake_threshold_g là đang phanh mạnh; mặc định 0.45 */
    uint32_t brake_min_duration_ms; /* phải kéo dài tối thiểu; mặc định 200 */
    float    brake_min_speed_kmh;   /* tốc độ lúc bắt đầu phanh phải >= giá trị này; mặc định 2.0 */
    float    crash_threshold_g;     /* a_dyn >= ngưỡng → va chạm ngay; mặc định 2.5 */
    uint32_t cooldown_ms;           /* sau MỖI sự kiện, không phát sự kiện nào trong khoảng này; mặc định 2000 */
} event_config_t;

typedef struct {
    uint32_t timestamp_ms;
    float    ax_g, ay_g, az_g;
    float    speed_kmh;
} event_input_t;

typedef struct {
    event_config_t cfg;
    bool     braking;             /* đang trong đợt ax <= -brake_threshold_g */
    bool     brake_reported;      /* đợt phanh hiện tại đã phát sự kiện */
    uint32_t brake_start_ms;
    float    brake_start_speed_kmh;
    float    brake_peak_g;
    bool     has_last_event;
    uint32_t last_event_ms;
} event_detector_t;

void event_default_config(event_config_t *cfg);
void event_detector_init(event_detector_t *d, const event_config_t *cfg);

/**
 * Xử lý một mẫu; trả true và ghi *out nếu phát hiện sự kiện mới.
 * Quy tắc (theo thứ tự):
 * 1. Đang trong cooldown (has_last_event && now - last_event_ms < cooldown_ms) → vẫn cập nhật
 *    trạng thái phanh nhưng không phát sự kiện.
 * 2. a_dyn >= crash_threshold_g → EVT_CRASH (ưu tiên hơn phanh); đợt phanh hiện tại coi như đã báo.
 * 3. Phanh: khi ax <= -brake_threshold_g bắt đầu đợt (lưu start_ms, start_speed, peak=|ax|), các mẫu
 *    sau cập nhật peak. Khi (now - brake_start_ms) >= brake_min_duration_ms, đợt chưa báo và
 *    brake_start_speed_kmh >= brake_min_speed_kmh → EVT_HARD_BRAKE, đánh dấu đã báo.
 *    ax > -brake_threshold_g → kết thúc đợt (reset braking/brake_reported).
 * Mọi phép trừ thời gian dùng uint32_t không dấu. d/in/out NULL → false.
 */
bool event_detector_update(event_detector_t *d, const event_input_t *in, event_t *out);

/** "NONE", "HARD_BRAKE", "CRASH", "USER_MARK"; giá trị khác → "UNKNOWN". Dùng cho cột CSV. */
const char *event_type_to_string(event_type_t type);

#ifdef __cplusplus
}
#endif

#endif /* EVENT_DETECTION_H */
