#include "event_detection.h"
#include "test_common.h"

#include <stddef.h>
#include <string.h>

static bool sample(event_detector_t *d, event_t *out, uint32_t ms,
                   float ax, float ay, float az, float speed)
{
    event_input_t in = {ms, ax, ay, az, speed};
    return event_detector_update(d, &in, out);
}

TEST(defaults_and_init)
{
    event_config_t cfg;
    event_detector_t d;
    event_t out;

    event_default_config(&cfg);
    CHECK_NEAR(cfg.brake_threshold_g, 0.45, 1e-6);
    CHECK(cfg.brake_min_duration_ms == 200);
    CHECK_NEAR(cfg.brake_min_speed_kmh, 2.0, 1e-6);
    CHECK_NEAR(cfg.crash_threshold_g, 2.5, 1e-6);
    CHECK(cfg.cooldown_ms == 2000);
    event_detector_init(&d, NULL);
    CHECK(!d.braking && !d.brake_reported && !d.has_last_event);
    CHECK(d.brake_start_ms == 0 && d.last_event_ms == 0);
    CHECK_NEAR(d.brake_start_speed_kmh, 0, 0);
    CHECK_NEAR(d.brake_peak_g, 0, 0);
    CHECK_NEAR(d.cfg.crash_threshold_g, cfg.crash_threshold_g, 0);
    CHECK(sample(&d, &out, 0, 3, 0, 1, 10));
    cfg = (event_config_t){0.7f, 300, 5.0f, 4.0f, 500};
    event_detector_init(&d, &cfg);
    CHECK(!d.braking && !d.brake_reported && !d.has_last_event);
    CHECK_NEAR(d.cfg.brake_threshold_g, 0.7, 1e-6);
    CHECK(d.cfg.brake_min_duration_ms == 300);
    CHECK_NEAR(d.cfg.brake_min_speed_kmh, 5, 0);
    CHECK_NEAR(d.cfg.crash_threshold_g, 4, 0);
    CHECK(d.cfg.cooldown_ms == 500);
    event_detector_init(&d, &d.cfg);
    CHECK(d.cfg.brake_min_duration_ms == 300);
}

TEST(steady_and_lateral_vibration)
{
    event_detector_t d;
    event_t out = {EVT_USER_MARK, 123, 4, 5};
    uint32_t ms;

    event_detector_init(&d, NULL);
    for (ms = 0; ms <= 3000; ms += 100) {
        CHECK(!sample(&d, &out, ms, 0, 0, 1, 30));
    }
    for (ms = 3100; ms <= 6100; ms += 100) {
        CHECK(!sample(&d, &out, ms, -0.1f, 2.0f, 1, 30));
    }
    CHECK(!d.braking && !d.has_last_event);
    CHECK(out.type == EVT_USER_MARK && out.timestamp_ms == 123);
    CHECK_NEAR(out.peak_g, 4, 0);
    CHECK_NEAR(out.speed_kmh, 5, 0);
}

TEST(short_brakes_reset)
{
    event_detector_t d;
    event_t out;

    event_detector_init(&d, NULL);
    CHECK(!sample(&d, &out, 0, -0.6f, 0, 1, 20));
    CHECK(!sample(&d, &out, 100, -0.9f, 0, 1, 18));
    CHECK(!sample(&d, &out, 200, 0, 0, 1, 16));
    CHECK(!d.braking && !d.brake_reported);
    CHECK(!sample(&d, &out, 300, -0.5f, 0, 1, 15));
    CHECK(!sample(&d, &out, 400, -0.5f, 0, 1, 14));
    CHECK(sample(&d, &out, 500, -0.5f, 0, 1, 13));
    CHECK(out.type == EVT_HARD_BRAKE && out.timestamp_ms == 500);
    CHECK_NEAR(out.peak_g, 0.5, 1e-6);
    CHECK_NEAR(out.speed_kmh, 15, 0);
}

TEST(brake_once_with_peak_and_start_speed)
{
    event_detector_t d;
    event_t out;
    uint32_t ms;

    event_detector_init(&d, NULL);
    CHECK(!sample(&d, &out, 100, -0.45f, 0, 1, 20));
    CHECK(!sample(&d, &out, 200, -0.9f, 0, 1, 10));
    CHECK(sample(&d, &out, 300, -0.6f, 0, 1, 1));
    CHECK(out.type == EVT_HARD_BRAKE && out.timestamp_ms == 300);
    CHECK_NEAR(out.peak_g, 0.9, 1e-6);
    CHECK_NEAR(out.speed_kmh, 20, 0);
    for (ms = 400; ms <= 3000; ms += 100) {
        CHECK(!sample(&d, &out, ms, -0.7f, 0, 1, 0));
    }
    CHECK(d.braking && d.brake_reported);
    CHECK(!sample(&d, &out, 3100, 0, 0, 1, 8));
    CHECK(!sample(&d, &out, 3200, -0.5f, 0, 1, 8));
    CHECK(!sample(&d, &out, 3300, -0.5f, 0, 1, 7));
    CHECK(sample(&d, &out, 3400, -0.5f, 0, 1, 6));
    CHECK(out.timestamp_ms == 3400);
}

TEST(brake_start_speed_boundary)
{
    event_detector_t d;
    event_t out;
    uint32_t ms;

    event_detector_init(&d, NULL);
    CHECK(!sample(&d, &out, 0, -0.6f, 0, 1, 1.9f));
    for (ms = 100; ms <= 500; ms += 100) {
        CHECK(!sample(&d, &out, ms, -0.6f, 0, 1, 20));
    }
    CHECK(!sample(&d, &out, 600, 0, 0, 1, 2));
    CHECK(!sample(&d, &out, 700, -0.45f, 0, 1, 2));
    CHECK(!sample(&d, &out, 800, -0.45f, 0, 1, 1));
    CHECK(sample(&d, &out, 900, -0.45f, 0, 1, 0));
    CHECK(out.type == EVT_HARD_BRAKE);
    CHECK_NEAR(out.speed_kmh, 2, 0);
}

TEST(crash_magnitude_and_threshold)
{
    event_detector_t d;
    event_t out;

    event_detector_init(&d, NULL);
    CHECK(!sample(&d, &out, 0, 0, 0, 1, 0));
    CHECK(!sample(&d, &out, 100, 0, 2.49f, 1, 0));
    CHECK(sample(&d, &out, 200, 0, 1.5f, 3, 7));
    CHECK(out.type == EVT_CRASH && out.timestamp_ms == 200);
    CHECK_NEAR(out.peak_g, 2.5, 1e-6);
    CHECK_NEAR(out.speed_kmh, 7, 0);
    event_detector_init(&d, NULL);
    CHECK(sample(&d, &out, 0, 0, 0, -1.5f, 0));
    CHECK_NEAR(out.peak_g, 2.5, 1e-6);
}

TEST(crash_priority_and_marks_brake)
{
    event_detector_t d;
    event_t out;
    uint32_t ms;

    event_detector_init(&d, NULL);
    CHECK(!sample(&d, &out, 0, -0.6f, 0, 1, 30));
    CHECK(!sample(&d, &out, 100, -0.6f, 0, 1, 25));
    CHECK(sample(&d, &out, 200, -3, 0, 1, 20));
    CHECK(out.type == EVT_CRASH && out.timestamp_ms == 200);
    CHECK_NEAR(out.peak_g, 3, 0);
    CHECK_NEAR(out.speed_kmh, 20, 0);
    CHECK(d.brake_reported);
    for (ms = 300; ms <= 2300; ms += 100) {
        CHECK(!sample(&d, &out, ms, -0.6f, 0, 1, 15));
    }
    /* Va chạm ngay mẫu đầu cũng phải đánh dấu đợt phanh. */
    event_detector_init(&d, NULL);
    CHECK(sample(&d, &out, 0, -3, 0, 1, 30));
    CHECK(d.braking && d.brake_reported);
    CHECK(!sample(&d, &out, 2000, -0.6f, 0, 1, 20));
}

TEST(cooldown_crash_boundary)
{
    event_detector_t d;
    event_t out;
    uint32_t ms;

    event_detector_init(&d, NULL);
    CHECK(sample(&d, &out, 0, 3, 0, 1, 10));
    for (ms = 100; ms < 2000; ms += 100) {
        CHECK(!sample(&d, &out, ms, 3, 0, 1, 9));
        CHECK(d.last_event_ms == 0);
    }
    CHECK(!sample(&d, &out, 1999, 3, 0, 1, 9));
    CHECK(sample(&d, &out, 2000, 3, 0, 1, 8));
    CHECK(out.type == EVT_CRASH && out.timestamp_ms == 2000);
    CHECK_NEAR(out.speed_kmh, 8, 0);
}

TEST(cooldown_tracks_brake)
{
    event_detector_t d;
    event_t out;

    event_detector_init(&d, NULL);
    CHECK(sample(&d, &out, 0, 3, 0, 1, 30));
    CHECK(!sample(&d, &out, 1700, -0.6f, 0, 1, 20));
    CHECK(!sample(&d, &out, 1800, -1.2f, 0, 1, 18));
    /* Va chạm bị cooldown chặn không được đánh dấu đợt đã báo. */
    CHECK(!sample(&d, &out, 1900, -3, 0, 1, 15));
    CHECK(d.braking && !d.brake_reported);
    CHECK(d.brake_start_ms == 1700);
    CHECK(sample(&d, &out, 2000, -0.5f, 0, 1, 10));
    CHECK(out.type == EVT_HARD_BRAKE && out.timestamp_ms == 2000);
    CHECK_NEAR(out.peak_g, 3, 0);
    CHECK_NEAR(out.speed_kmh, 20, 0);
    CHECK(!sample(&d, &out, 2100, 0, 0, 1, 10));
    CHECK(!d.braking && !d.brake_reported);
    CHECK(!sample(&d, &out, 2200, -0.8f, 0, 1, 10));
    CHECK(!sample(&d, &out, 2300, 0, 0, 1, 9));
    CHECK(!sample(&d, &out, 4000, 0, 0, 1, 9));
    CHECK(!d.braking && !d.brake_reported);
}

TEST(brake_event_also_blocks_crash)
{
    event_detector_t d;
    event_t out;

    event_detector_init(&d, NULL);
    CHECK(!sample(&d, &out, 0, -0.5f, 0, 1, 20));
    CHECK(!sample(&d, &out, 100, -0.5f, 0, 1, 18));
    CHECK(sample(&d, &out, 200, -0.5f, 0, 1, 16));
    CHECK(!sample(&d, &out, 300, 3, 0, 1, 15));
    CHECK(sample(&d, &out, 2200, 3, 0, 1, 14));
    CHECK(out.type == EVT_CRASH);
}

TEST(custom_config_and_zero_duration)
{
    event_config_t cfg = {0.8f, 300, 5, 4, 0};
    event_detector_t d;
    event_t out;

    event_detector_init(&d, &cfg);
    CHECK(!sample(&d, &out, 0, -0.7f, 0, 1, 10));
    CHECK(!sample(&d, &out, 100, -0.8f, 0, 1, 5));
    CHECK(!sample(&d, &out, 200, -0.8f, 0, 1, 4));
    CHECK(!sample(&d, &out, 300, -0.8f, 0, 1, 3));
    CHECK(sample(&d, &out, 400, -0.8f, 0, 1, 2));
    CHECK(out.type == EVT_HARD_BRAKE);
    CHECK(!sample(&d, &out, 500, 3, 0, 1, 2));
    CHECK(sample(&d, &out, 600, 4, 0, 1, 2));
    CHECK(sample(&d, &out, 700, 4, 0, 1, 2));
    cfg.brake_min_duration_ms = 0;
    event_detector_init(&d, &cfg);
    CHECK(sample(&d, &out, 0, -0.8f, 0, 1, 5));
    CHECK(out.type == EVT_HARD_BRAKE && out.timestamp_ms == 0);
}

TEST(timestamp_wraparound)
{
    event_detector_t d;
    event_t out;
    uint32_t start = UINT32_MAX - 99u;

    event_detector_init(&d, NULL);
    CHECK(!sample(&d, &out, start, -0.5f, 0, 1, 20));
    CHECK(!sample(&d, &out, start + 100u, -0.8f, 0, 1, 18));
    CHECK(sample(&d, &out, start + 200u, -0.6f, 0, 1, 16));
    CHECK(out.type == EVT_HARD_BRAKE && out.timestamp_ms == 100);
    CHECK_NEAR(out.peak_g, 0.8, 1e-6);
    event_detector_init(&d, NULL);
    CHECK(sample(&d, &out, start, 3, 0, 1, 20));
    CHECK(!sample(&d, &out, start + 100u, 3, 0, 1, 19));
    CHECK(!sample(&d, &out, start + 1999u, 3, 0, 1, 18));
    CHECK(sample(&d, &out, start + 2000u, 3, 0, 1, 17));
    CHECK(out.timestamp_ms == 1900);
}

TEST(strings_and_null_arguments)
{
    event_detector_t d;
    event_input_t in = {0, -3, 0, 1, 20};
    event_t out = {EVT_USER_MARK, 123, 4, 5};

    CHECK(strcmp(event_type_to_string(EVT_NONE), "NONE") == 0);
    CHECK(strcmp(event_type_to_string(EVT_HARD_BRAKE), "HARD_BRAKE") == 0);
    CHECK(strcmp(event_type_to_string(EVT_CRASH), "CRASH") == 0);
    CHECK(strcmp(event_type_to_string(EVT_USER_MARK), "USER_MARK") == 0);
    CHECK(strcmp(event_type_to_string((event_type_t)99), "UNKNOWN") == 0);
    CHECK(strcmp(event_type_to_string((event_type_t)-1), "UNKNOWN") == 0);
    event_default_config(NULL);
    event_detector_init(NULL, NULL);
    event_detector_init(&d, NULL);
    event_detector_init(NULL, &d.cfg);
    CHECK(!event_detector_update(NULL, &in, &out));
    CHECK(!event_detector_update(&d, NULL, &out));
    CHECK(!event_detector_update(&d, &in, NULL));
    CHECK(!d.braking && !d.has_last_event);
    CHECK(out.type == EVT_USER_MARK && out.timestamp_ms == 123);
    CHECK_NEAR(out.peak_g, 4, 0);
    CHECK_NEAR(out.speed_kmh, 5, 0);
}

int main(void)
{
    RUN(defaults_and_init);
    RUN(steady_and_lateral_vibration);
    RUN(short_brakes_reset);
    RUN(brake_once_with_peak_and_start_speed);
    RUN(brake_start_speed_boundary);
    RUN(crash_magnitude_and_threshold);
    RUN(crash_priority_and_marks_brake);
    RUN(cooldown_crash_boundary);
    RUN(cooldown_tracks_brake);
    RUN(brake_event_also_blocks_crash);
    RUN(custom_config_and_zero_duration);
    RUN(timestamp_wraparound);
    RUN(strings_and_null_arguments);
    return TEST_REPORT();
}
