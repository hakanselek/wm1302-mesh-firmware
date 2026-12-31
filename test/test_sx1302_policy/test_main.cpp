// Under test: the hardware-independent rules of the WM1302 driver - WmPower, WmDutyBudget, WmRecovery and WmRxWatch in
// lib/SX1302/src/wm1302_policy.h, and wm_parse_frame() in lib/SX1302/src/wm1302_frame.h.
//
// Why this behavior is required:
// - A node must not go to the module's full power by itself. Earlier firmware saved the region's limit, 27 or 30 dBm, when no
//   power was chosen, so found at boot such a value means nothing. Set on a running node it is the owner asking for the most.
// - EU 869.4-869.65 MHz allows 10% duty cycle over an hour. The driver must hold that bound in every window by itself, and
//   must not hold more than that: a per-packet holdoff makes acknowledgements and relays late enough to be useless.
// - The node is unattended. After a fault the concentrator must always be retried, whatever happened before.
// - A frame on air must block our transmitter even when its RSSI is far below any energy threshold, while noise that only
//   ever raises preamble interrupts must not block it for good.
//
// Regressions guarded: a new or updated node that goes to 26 dBm by itself; exceeding 360 s of airtime in some hour; silence of
// nine airtimes after each packet; a radio that stays off once five faults have accumulated over its lifetime; transmitting over
// a weak neighbour; a noisy site that never transmits.
#include "MeshTypes.h" // Include BEFORE TestUtil.h (provides NodeNum, etc.)
#include "TestUtil.h"
#include <unity.h>

#include "../../lib/SX1302/src/wm1302_frame.h"
#include "../../lib/SX1302/src/wm1302_policy.h"
#include <deque>
#include <utility>

static constexpr int64_t SECOND = 1000000;
static constexpr int64_t HOUR = 3600 * SECOND;

void setUp(void) {}
void tearDown(void) {}

static void test_power_set_by_the_owner_is_used_up_to_26_dbm()
{
    TEST_ASSERT_EQUAL_INT8(17, WmPower::resolve(0));
    for (int requested = 1; requested <= 26; requested++)
        TEST_ASSERT_EQUAL_INT8(requested, WmPower::resolve(requested));
    for (int requested : {27, 30, 127})
        TEST_ASSERT_EQUAL_INT8(26, WmPower::resolve(requested));
    TEST_ASSERT_EQUAL_INT8(-9, WmPower::resolve(-9)); // too low to transmit with, but never raised
}

static void test_power_saved_by_earlier_firmware_is_not_a_choice()
{
    for (int saved : {0, 27, 30, 127})
        TEST_ASSERT_EQUAL_INT8(17, WmPower::resolveSaved(saved));
    for (int saved = 1; saved <= 26; saved++)
        TEST_ASSERT_EQUAL_INT8(saved, WmPower::resolveSaved(saved));
}

static void test_duty_never_exceeds_ten_percent_of_any_hour()
{
    WmDutyBudget duty;
    std::deque<std::pair<int64_t, int64_t>> window;
    int64_t onAir = 0, worst = 0;
    const int64_t airtime = 1700000;
    for (int64_t now = 0; now < 5 * HOUR; now += airtime) {
        while (!window.empty() && now - window.front().first >= HOUR) {
            onAir -= window.front().second;
            window.pop_front();
        }
        // An idle second hour lets the burst refill, the worst case for the bound
        if ((now > HOUR && now < 2 * HOUR) || !duty.allows(now, airtime))
            continue;
        duty.charge(now, airtime);
        window.push_back({now, airtime});
        onAir += airtime;
        if (onAir > worst)
            worst = onAir;
    }
    TEST_ASSERT_LESS_OR_EQUAL_INT64(HOUR / 10, worst);
    TEST_ASSERT_GREATER_THAN_INT64(HOUR / 11, worst); // and the allowance is really usable
}

static void test_duty_allows_back_to_back_packets()
{
    WmDutyBudget duty;
    const int64_t airtime = 700000;
    for (int i = 0; i < 10; i++) {
        TEST_ASSERT_TRUE(duty.allows(i * airtime, airtime));
        duty.charge(i * airtime, airtime);
    }
}

static void test_recovery_backs_off_and_never_gives_up()
{
    WmRecovery recovery;
    int64_t now = SECOND;
    const int64_t delays[] = {1, 2, 4, 8, 16, 300, 300, 300};
    for (int64_t delay : delays) {
        recovery.fault(now);
        TEST_ASSERT_TRUE(recovery.pending);
        TEST_ASSERT_FALSE(recovery.take(now + delay * SECOND - 1));
        now += delay * SECOND;
        TEST_ASSERT_TRUE(recovery.take(now));
    }
}

static void test_recovery_count_survives_brief_runs_only()
{
    WmRecovery recovery;
    int64_t now = SECOND;
    for (int i = 0; i < 5; i++) {
        recovery.fault(now);
        now = recovery.due;
        TEST_ASSERT_TRUE(recovery.take(now));
        recovery.started(now);
        now += 60 * SECOND;
    }
    recovery.fault(now);
    TEST_ASSERT_EQUAL_INT64(now + WmRecovery::SLOW_RETRY_US, recovery.due); // still flapping

    now = recovery.due;
    TEST_ASSERT_TRUE(recovery.take(now));
    recovery.started(now);
    now += WmRecovery::HEALTHY_US;
    recovery.fault(now);
    TEST_ASSERT_EQUAL_INT64(now + SECOND, recovery.due); // healthy in between: an isolated fault
}

static WmRxWatch makeWatch()
{
    WmRxWatch watch;
    watch.configure(250000, 2 * SECOND);
    return watch;
}

static void test_rx_watch_holds_from_header_to_frame_end()
{
    WmRxWatch watch = makeWatch();
    TEST_ASSERT_FALSE(watch.busy(0));
    watch.note(WmRxWatch::PREAMBLE, 1000);
    TEST_ASSERT_TRUE(watch.busy(2000));
    watch.note(WmRxWatch::HEADER_VALID, 200000);
    TEST_ASSERT_TRUE(watch.busy(1500000)); // long after the preamble's own grace
    watch.note(WmRxWatch::RX_DONE, 1600000);
    TEST_ASSERT_FALSE(watch.busy(1600001));
}

static void test_rx_watch_header_without_end_expires()
{
    WmRxWatch watch = makeWatch();
    watch.note(WmRxWatch::HEADER_VALID, 1000);
    TEST_ASSERT_TRUE(watch.busy(2 * SECOND));
    TEST_ASSERT_FALSE(watch.busy(2 * SECOND + 1000));
}

static void test_rx_watch_new_preamble_after_frame_end_in_one_poll()
{
    WmRxWatch watch = makeWatch();
    watch.note(WmRxWatch::HEADER_VALID, 1000);
    watch.note(WmRxWatch::RX_DONE | WmRxWatch::PREAMBLE, 900000);
    TEST_ASSERT_TRUE(watch.busy(900001));
    TEST_ASSERT_FALSE(watch.busy(900000 + 250000));
}

static void test_rx_watch_endless_noise_preambles_release_the_channel()
{
    WmRxWatch watch = makeWatch();
    int64_t now = 1000;
    for (; now < 5 * SECOND; now += 100000)
        watch.note(WmRxWatch::PREAMBLE, now);
    TEST_ASSERT_FALSE(watch.busy(now));
    watch.note(WmRxWatch::PREAMBLE | WmRxWatch::HEADER_VALID, now); // a real frame among them still counts
    TEST_ASSERT_TRUE(watch.busy(now + 1));
}

static void test_frame_header_is_read_as_little_endian()
{
    uint8_t raw[20] = {0xff, 0xff, 0xff, 0xff, 0x44, 0x33, 0x22, 0x11, 0x88, 0x77, 0x66, 0x55, 0x63, 8, 1, 2, 9, 9, 9, 9};
    wm_frame_view view;
    TEST_ASSERT_EQUAL_INT(0, wm_parse_frame(raw, sizeof(raw), &view));
    TEST_ASSERT_EQUAL_HEX32(0xffffffff, view.to);
    TEST_ASSERT_EQUAL_HEX32(0x11223344, view.from);
    TEST_ASSERT_EQUAL_HEX32(0x55667788, view.id);
    TEST_ASSERT_EQUAL_UINT(4, view.payload_size);
    TEST_ASSERT_EQUAL_INT(-1, wm_parse_frame(raw, 15, &view));
    raw[4] = raw[5] = raw[6] = raw[7] = 0; // no sender: would open remote administration
    TEST_ASSERT_EQUAL_INT(-1, wm_parse_frame(raw, sizeof(raw), &view));
}

void setup()
{
    initializeTestEnvironment();
    UNITY_BEGIN();
    RUN_TEST(test_power_set_by_the_owner_is_used_up_to_26_dbm);
    RUN_TEST(test_power_saved_by_earlier_firmware_is_not_a_choice);
    RUN_TEST(test_duty_never_exceeds_ten_percent_of_any_hour);
    RUN_TEST(test_duty_allows_back_to_back_packets);
    RUN_TEST(test_recovery_backs_off_and_never_gives_up);
    RUN_TEST(test_recovery_count_survives_brief_runs_only);
    RUN_TEST(test_rx_watch_holds_from_header_to_frame_end);
    RUN_TEST(test_rx_watch_header_without_end_expires);
    RUN_TEST(test_rx_watch_new_preamble_after_frame_end_in_one_poll);
    RUN_TEST(test_rx_watch_endless_noise_preambles_release_the_channel);
    RUN_TEST(test_frame_header_is_read_as_little_endian);
    exit(UNITY_END());
}

void loop() {}
