#include "test_common.h"
#include "speed.h"
#include <stddef.h>

static void init_unfiltered(speed_t *s, uint16_t ppr)
{
    speed_config_t cfg;
    speed_default_config(&cfg);
    cfg.ema_alpha = 1.0f;
    cfg.pulses_per_rev = ppr;
    speed_init(s, &cfg);
}

TEST(defaults_and_normalization)
{
    speed_t s;
    speed_config_t cfg;
    const float bad_alpha[] = {0.0f, -0.1f, 1.01f, NAN, INFINITY};
    size_t i;
    speed_default_config(&cfg);
    CHECK_NEAR(cfg.wheel_circumference_m, 0.204, 1e-6);
    CHECK(cfg.pulses_per_rev == 1 && cfg.timeout_us == 2000000);
    CHECK_NEAR(cfg.ema_alpha, 0.5, 1e-6);
    for (i = 0; i < sizeof(bad_alpha) / sizeof(bad_alpha[0]); ++i) {
        cfg.pulses_per_rev = 0;
        cfg.ema_alpha = bad_alpha[i];
        speed_init(&s, &cfg);
        CHECK(s.cfg.pulses_per_rev == 1);
        CHECK_NEAR(s.cfg.ema_alpha, 1.0, 1e-6);
        CHECK(!s.has_prev && s.prev_count == 0 && s.prev_time_us == 0);
        CHECK(s.speed_mps == 0 && s.accel_mps2 == 0 && s.distance_m == 0);
    }
    s.distance_m = 10.0f;
    speed_init(&s, NULL);
    CHECK_NEAR(s.cfg.ema_alpha, 0.5, 1e-6);
    CHECK(s.distance_m == 0);
    /* Cấu hình nằm trong chính đối tượng vẫn được giữ khi reset. */
    speed_init(&s, &s.cfg);
    CHECK_NEAR(s.cfg.wheel_circumference_m, 0.204, 1e-6);
}

TEST(first_update_baseline)
{
    speed_t s;
    hall_snapshot_t snap = {10, 100000, 100000};
    init_unfiltered(&s, 1);
    speed_update(&s, &snap, 100000);
    CHECK(s.has_prev && s.prev_count == 10 && s.prev_time_us == 100000);
    CHECK(speed_get_mps(&s) == 0 && speed_get_accel_mps2(&s) == 0);
    CHECK(speed_get_distance_m(&s) == 0);
}

TEST(period_speed_distance_and_accel)
{
    speed_t s;
    hall_t h;
    hall_snapshot_t snap;
    init_unfiltered(&s, 1);
    hall_init(&h, 100);
    hall_on_pulse(&h, 100000);
    hall_get_snapshot(&h, &snap);
    speed_update(&s, &snap, 100000);
    hall_on_pulse(&h, 200000);
    hall_get_snapshot(&h, &snap);
    speed_update(&s, &snap, 200000);
    CHECK_NEAR(speed_get_mps(&s), 2.04, 1e-5);
    CHECK_NEAR(speed_get_kmh(&s), 7.344, 1e-5);
    CHECK_NEAR(speed_get_accel_mps2(&s), 20.4, 1e-4);
    CHECK_NEAR(speed_get_distance_m(&s), 0.204, 1e-6);
    hall_on_pulse(&h, 300000);
    hall_on_pulse(&h, 400000);
    hall_get_snapshot(&h, &snap);
    speed_update(&s, &snap, 400000);
    CHECK_NEAR(speed_get_distance_m(&s), 0.612, 1e-6);
    CHECK_NEAR(speed_get_accel_mps2(&s), 0, 1e-6);
}

TEST(multiple_pulses_per_rev)
{
    speed_t s;
    hall_snapshot_t snap = {0, 0, 0};
    init_unfiltered(&s, 4);
    speed_update(&s, &snap, 0);
    snap = (hall_snapshot_t){4, 400000, 100000};
    speed_update(&s, &snap, 400000);
    CHECK_NEAR(speed_get_mps(&s), 0.51, 1e-6);
    CHECK_NEAR(speed_get_distance_m(&s), 0.204, 1e-6);
}

TEST(no_pulses_and_single_pulse)
{
    speed_t s;
    hall_snapshot_t snap = {0, 0, 100000};
    init_unfiltered(&s, 1);
    speed_update(&s, &snap, 0);
    speed_update(&s, &snap, 100000);
    CHECK(speed_get_mps(&s) == 0);
    snap = (hall_snapshot_t){1, 200000, 0};
    speed_update(&s, &snap, 200000);
    CHECK(speed_get_mps(&s) == 0);
    CHECK_NEAR(speed_get_distance_m(&s), 0.204, 1e-6);
}

TEST(slowdown_and_timeout)
{
    speed_t s;
    hall_snapshot_t snap = {1, 100000, 0};
    init_unfiltered(&s, 1);
    speed_update(&s, &snap, 100000);
    snap = (hall_snapshot_t){2, 200000, 100000};
    speed_update(&s, &snap, 200000);
    speed_update(&s, &snap, 300000);
    CHECK_NEAR(speed_get_mps(&s), 2.04, 1e-5);
    speed_update(&s, &snap, 400000);
    CHECK_NEAR(speed_get_mps(&s), 1.02, 1e-5);
    CHECK_NEAR(speed_get_accel_mps2(&s), -10.2, 1e-4);
    speed_update(&s, &snap, 2199999);
    CHECK(speed_get_mps(&s) > 0);
    speed_update(&s, &snap, 2200000);
    CHECK(speed_get_mps(&s) == 0);
    CHECK(speed_get_accel_mps2(&s) < 0);
    CHECK_NEAR(speed_get_distance_m(&s), 0.204, 1e-6);
}

TEST(ema_and_immediate_stop)
{
    speed_t s;
    hall_snapshot_t snap = {1, 100000, 0};
    speed_init(&s, NULL);
    speed_update(&s, &snap, 100000);
    snap = (hall_snapshot_t){2, 200000, 100000};
    speed_update(&s, &snap, 200000);
    CHECK_NEAR(speed_get_mps(&s), 1.02, 1e-5);
    snap = (hall_snapshot_t){3, 300000, 100000};
    speed_update(&s, &snap, 300000);
    CHECK_NEAR(speed_get_mps(&s), 1.53, 1e-5);
    CHECK_NEAR(speed_get_accel_mps2(&s), 5.1, 1e-4);
    speed_update(&s, &snap, 2300000);
    CHECK(speed_get_mps(&s) == 0);
    CHECK_NEAR(speed_get_accel_mps2(&s), -0.765, 1e-5);
}

TEST(zero_dt)
{
    speed_t s;
    hall_snapshot_t snap = {1, 100000, 0};
    init_unfiltered(&s, 1);
    speed_update(&s, &snap, 100000);
    snap = (hall_snapshot_t){2, 200000, 100000};
    speed_update(&s, &snap, 200000);
    snap = (hall_snapshot_t){3, 200000, 50000};
    speed_update(&s, &snap, 200000);
    CHECK_NEAR(speed_get_mps(&s), 4.08, 1e-5);
    CHECK_NEAR(speed_get_accel_mps2(&s), 20.4, 1e-4);
    CHECK_NEAR(speed_get_distance_m(&s), 0.408, 1e-6);
}

TEST(time_and_count_wrap)
{
    speed_t s;
    hall_snapshot_t snap = {UINT32_MAX, UINT32_MAX - 49999, 100000};
    init_unfiltered(&s, 1);
    speed_update(&s, &snap, UINT32_MAX - 49999);
    snap = (hall_snapshot_t){1, 50000, 100000};
    speed_update(&s, &snap, 50000);
    CHECK_NEAR(speed_get_mps(&s), 2.04, 1e-5);
    CHECK_NEAR(speed_get_accel_mps2(&s), 20.4, 1e-4);
    CHECK_NEAR(speed_get_distance_m(&s), 0.408, 1e-6);
    CHECK(s.prev_count == 1 && s.prev_time_us == 50000);
    /* Tuổi xung cũng phải đúng khi last_pulse nằm trước điểm tràn. */
    speed_init(&s, NULL);
    snap = (hall_snapshot_t){2, UINT32_MAX - 49999, 100000};
    speed_update(&s, &snap, UINT32_MAX - 49999);
    speed_update(&s, &snap, 150000);
    CHECK_NEAR(speed_get_mps(&s), 0.51, 1e-5);
}

TEST(null_arguments)
{
    speed_t s;
    hall_snapshot_t snap = {0, 0, 0};
    speed_default_config(NULL);
    speed_init(NULL, NULL);
    init_unfiltered(&s, 1);
    speed_update(NULL, &snap, 10);
    speed_update(&s, NULL, 10);
    CHECK(!s.has_prev && s.prev_time_us == 0);
    CHECK(speed_get_mps(NULL) == 0 && speed_get_kmh(NULL) == 0);
    CHECK(speed_get_accel_mps2(NULL) == 0 && speed_get_distance_m(NULL) == 0);
}

int main(void)
{
    RUN(defaults_and_normalization);
    RUN(first_update_baseline);
    RUN(period_speed_distance_and_accel);
    RUN(multiple_pulses_per_rev);
    RUN(no_pulses_and_single_pulse);
    RUN(slowdown_and_timeout);
    RUN(ema_and_immediate_stop);
    RUN(zero_dt);
    RUN(time_and_count_wrap);
    RUN(null_arguments);
    return TEST_REPORT();
}
