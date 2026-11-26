#include "sensor_core.h"
#include "test_common.h"

#include <stddef.h>

static void init_core(sensor_core_t *core)
{
    speed_config_t speed;
    event_config_t event;
    speed_default_config(&speed);
    event_default_config(&event);
    speed.ema_alpha = 1.0f;
    sensor_core_init(core, &speed, &event);
}

TEST(missing_imu)
{
    sensor_core_t core;
    hall_snapshot_t snap = {0};
    sensor_record_t rec;
    event_t evt = {EVT_USER_MARK, 123, 4.0f, 5.0f};
    init_core(&core);
    CHECK(!sensor_core_step(&core, NULL, &snap, 100000, 100, &rec, &evt));
    CHECK(!rec.imu_ok);
    CHECK(rec.timestamp_ms == 100);
    CHECK(rec.event == EVT_NONE);
    CHECK_NEAR(rec.ax_g, 0, 1e-6);
    CHECK_NEAR(rec.ay_g, 0, 1e-6);
    CHECK_NEAR(rec.az_g, 1, 1e-6);
    CHECK_NEAR(rec.gx_dps, 0, 1e-6);
    CHECK_NEAR(rec.gy_dps, 0, 1e-6);
    CHECK_NEAR(rec.gz_dps, 0, 1e-6);
    CHECK_NEAR(rec.temp_c, 0, 1e-6);
    CHECK(evt.type == EVT_USER_MARK);
}

TEST(copy_imu_and_clear_stale_record)
{
    sensor_core_t core;
    hall_snapshot_t snap = {0};
    mpu6050_data_t imu = {0.1f, -0.2f, 1.1f, 12.5f, -25.0f, 50.0f, 37.2f};
    sensor_record_t rec;
    init_core(&core);
    CHECK(!sensor_core_step(&core, &imu, &snap, 100000, 42, &rec, NULL));
    CHECK(rec.imu_ok);
    CHECK(rec.timestamp_ms == 42);
    CHECK_NEAR(rec.ax_g, imu.ax_g, 1e-6);
    CHECK_NEAR(rec.ay_g, imu.ay_g, 1e-6);
    CHECK_NEAR(rec.az_g, imu.az_g, 1e-6);
    CHECK_NEAR(rec.gx_dps, imu.gx_dps, 1e-6);
    CHECK_NEAR(rec.gy_dps, imu.gy_dps, 1e-6);
    CHECK_NEAR(rec.gz_dps, imu.gz_dps, 1e-6);
    CHECK_NEAR(rec.temp_c, imu.temp_c, 1e-6);
    CHECK(!sensor_core_step(&core, NULL, &snap, 200000, 43, &rec, NULL));
    CHECK(!rec.imu_ok);
    CHECK(rec.event == EVT_NONE);
    CHECK_NEAR(rec.ax_g, 0, 1e-6);
    CHECK_NEAR(rec.ay_g, 0, 1e-6);
    CHECK_NEAR(rec.az_g, 1, 1e-6);
    CHECK_NEAR(rec.gx_dps, 0, 1e-6);
    CHECK_NEAR(rec.gy_dps, 0, 1e-6);
    CHECK_NEAR(rec.gz_dps, 0, 1e-6);
    CHECK_NEAR(rec.temp_c, 0, 1e-6);
}

TEST(regular_hall_pulses)
{
    sensor_core_t core;
    hall_t hall;
    hall_snapshot_t snap;
    sensor_record_t rec;
    unsigned i;
    init_core(&core);
    hall_init(&hall, 2000);
    hall_get_snapshot(&hall, &snap);
    CHECK(!sensor_core_step(&core, NULL, &snap, 0, 0, &rec, NULL));
    for (i = 1; i <= 4; ++i) {
        hall_on_pulse(&hall, i * 100000u);
        hall_get_snapshot(&hall, &snap);
        CHECK(!sensor_core_step(&core, NULL, &snap, i * 100000u,
                                 i * 100u, &rec, NULL));
        CHECK(!rec.imu_ok);
        CHECK_NEAR(rec.speed_kmh, i == 1 ? 0.0f : 7.344f, 1e-4);
        CHECK_NEAR(rec.accel_mps2, i == 2 ? 20.4f : 0.0f, 1e-3);
        CHECK_NEAR(rec.distance_m, i * 0.204f, 1e-5);
    }
}

TEST(hard_brake)
{
    sensor_core_t core;
    hall_snapshot_t snap = {2, 100000, 100000};
    mpu6050_data_t imu = {0, 0, 1, 0, 0, 0, 25};
    sensor_record_t rec;
    event_t evt;
    init_core(&core);
    CHECK(!sensor_core_step(&core, &imu, &snap, 100000, 100, &rec, &evt));
    snap.pulse_count++;
    snap.last_pulse_us = 200000;
    imu.ax_g = -0.5f;
    CHECK(!sensor_core_step(&core, &imu, &snap, 200000, 200, &rec, &evt));
    CHECK(rec.event == EVT_NONE);
    CHECK_NEAR(rec.speed_kmh, 7.344f, 1e-4);
    snap.pulse_count++;
    snap.last_pulse_us = 300000;
    imu.ax_g = -0.8f;
    CHECK(!sensor_core_step(&core, &imu, &snap, 300000, 300, &rec, &evt));
    CHECK(rec.event == EVT_NONE);
    snap.pulse_count++;
    snap.last_pulse_us = 400000;
    imu.ax_g = -0.6f;
    CHECK(sensor_core_step(&core, &imu, &snap, 400000, 400, &rec, &evt));
    CHECK(rec.event == EVT_HARD_BRAKE);
    CHECK(evt.type == EVT_HARD_BRAKE);
    CHECK(evt.timestamp_ms == 400);
    CHECK_NEAR(evt.peak_g, 0.8f, 1e-6);
    CHECK_NEAR(evt.speed_kmh, 7.344f, 1e-4);
    snap.pulse_count++;
    snap.last_pulse_us = 500000;
    CHECK(!sensor_core_step(&core, &imu, &snap, 500000, 500, &rec, &evt));
    CHECK(rec.event == EVT_NONE);
}

TEST(crash_and_optional_event_output)
{
    sensor_core_t core;
    hall_snapshot_t snap = {2, 100000, 100000};
    mpu6050_data_t imu = {0, 0, 1, 0, 0, 0, 25};
    sensor_record_t rec;
    event_t evt;
    init_core(&core);
    CHECK(!sensor_core_step(&core, &imu, &snap, 100000, 100, &rec, &evt));
    snap.pulse_count++;
    snap.last_pulse_us = 200000;
    imu.ay_g = 3.0f;
    CHECK(sensor_core_step(&core, &imu, &snap, 200000, 9876, &rec, &evt));
    CHECK(rec.imu_ok);
    CHECK(rec.event == EVT_CRASH);
    CHECK(evt.type == EVT_CRASH);
    CHECK(evt.timestamp_ms == 9876);
    CHECK(rec.timestamp_ms == evt.timestamp_ms);
    CHECK_NEAR(evt.peak_g, 3.0f, 1e-6);
    CHECK_NEAR(evt.speed_kmh, 7.344f, 1e-4);
    init_core(&core);
    CHECK(sensor_core_step(&core, &imu, &snap, 200000, 9876, &rec, NULL));
    CHECK(rec.event == EVT_CRASH);
}

TEST(imu_failure_interrupts_brake)
{
    sensor_core_t core;
    hall_snapshot_t snap = {2, 100000, 100000};
    mpu6050_data_t imu = {-0.6f, 0, 1, 0, 0, 0, 25};
    sensor_record_t rec;
    init_core(&core);
    CHECK(!sensor_core_step(&core, NULL, &snap, 100000, 100, &rec, NULL));
    snap.pulse_count++;
    snap.last_pulse_us = 200000;
    CHECK(!sensor_core_step(&core, &imu, &snap, 200000, 200, &rec, NULL));
    snap.pulse_count++;
    snap.last_pulse_us = 300000;
    CHECK(!sensor_core_step(&core, NULL, &snap, 300000, 300, &rec, NULL));
    CHECK(!rec.imu_ok);
    CHECK(!core.detector.braking);
    snap.pulse_count++;
    snap.last_pulse_us = 400000;
    CHECK(!sensor_core_step(&core, &imu, &snap, 400000, 400, &rec, NULL));
    CHECK(rec.event == EVT_NONE);
}

TEST(null_arguments_and_defaults)
{
    sensor_core_t core;
    hall_snapshot_t snap = {0};
    sensor_record_t rec = {0};
    sensor_core_init(NULL, NULL, NULL);
    sensor_core_init(&core, NULL, NULL);
    CHECK_NEAR(core.speed.cfg.wheel_circumference_m, 0.204f, 1e-6);
    CHECK_NEAR(core.detector.cfg.crash_threshold_g, 2.5f, 1e-6);
    rec.timestamp_ms = 123;
    CHECK(!sensor_core_step(NULL, NULL, &snap, 0, 0, &rec, NULL));
    CHECK(!sensor_core_step(&core, NULL, NULL, 0, 0, &rec, NULL));
    CHECK(!sensor_core_step(&core, NULL, &snap, 0, 0, NULL, NULL));
    CHECK(rec.timestamp_ms == 123);
    CHECK(!core.speed.has_prev);
}

int main(void)
{
    RUN(missing_imu);
    RUN(copy_imu_and_clear_stale_record);
    RUN(regular_hall_pulses);
    RUN(hard_brake);
    RUN(crash_and_optional_event_output);
    RUN(imu_failure_interrupts_brake);
    RUN(null_arguments_and_defaults);
    return TEST_REPORT();
}
