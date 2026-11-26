#include "test_common.h"
#include "hall.h"
#include <stddef.h>

TEST(init_and_first_pulse)
{
    hall_t h;
    hall_snapshot_t snap;
    hall_init(&h, 1000);
    hall_get_snapshot(&h, &snap);
    CHECK(h.debounce_us == 1000);
    CHECK(snap.pulse_count == 0);
    CHECK(snap.last_pulse_us == 0);
    CHECK(snap.last_period_us == 0);
    /* Xung đầu ở thời điểm 0 vẫn phải được nhận. */
    hall_on_pulse(&h, 0);
    hall_get_snapshot(&h, &snap);
    CHECK(snap.pulse_count == 1);
    CHECK(snap.last_pulse_us == 0);
    CHECK(snap.last_period_us == 0);
    hall_init(&h, 7);
    CHECK(h.pulse_count == 0 && h.last_period_us == 0);
    CHECK(h.debounce_us == 7);
    hall_on_pulse(&h, 3);
    CHECK(h.pulse_count == 1 && h.last_pulse_us == 3);
}

TEST(debounce_and_period)
{
    hall_t h;
    hall_snapshot_t snap;
    hall_init(&h, 1000);
    hall_on_pulse(&h, 100);
    hall_on_pulse(&h, 1099);
    hall_get_snapshot(&h, &snap);
    CHECK(snap.pulse_count == 1 && snap.last_pulse_us == 100);
    CHECK(snap.last_period_us == 0);
    hall_on_pulse(&h, 1100);
    CHECK(h.pulse_count == 2 && h.last_period_us == 1000);
    hall_on_pulse(&h, 1150);
    hall_on_pulse(&h, 3600);
    hall_get_snapshot(&h, &snap);
    CHECK(snap.pulse_count == 3);
    CHECK(snap.last_pulse_us == 3600);
    CHECK(snap.last_period_us == 2500);
}

TEST(time_wrap)
{
    hall_t h;
    hall_init(&h, 100);
    hall_on_pulse(&h, UINT32_MAX - 49);
    hall_on_pulse(&h, 49);
    CHECK(h.pulse_count == 1);
    hall_on_pulse(&h, 50);
    CHECK(h.pulse_count == 2);
    CHECK(h.last_pulse_us == 50 && h.last_period_us == 100);
}

TEST(zero_debounce)
{
    hall_t h;
    hall_init(&h, 0);
    hall_on_pulse(&h, 42);
    hall_on_pulse(&h, 42);
    CHECK(h.pulse_count == 2 && h.last_period_us == 0);
}

TEST(null_arguments)
{
    hall_t h;
    hall_snapshot_t snap = {7, 8, 9};
    hall_init(NULL, 1);
    hall_on_pulse(NULL, 1);
    hall_get_snapshot(NULL, &snap);
    CHECK(snap.pulse_count == 7 && snap.last_pulse_us == 8);
    CHECK(snap.last_period_us == 9);
    hall_init(&h, 1);
    hall_get_snapshot(&h, NULL);
    hall_get_snapshot(NULL, NULL);
    CHECK(h.pulse_count == 0);
}

int main(void)
{
    RUN(init_and_first_pulse);
    RUN(debounce_and_period);
    RUN(time_wrap);
    RUN(zero_debounce);
    RUN(null_arguments);
    return TEST_REPORT();
}
