/*
 * test_touch_smooth_host.c - Host ASan+UBSan regression & smoothness suite for
 * NanosicTouchSmooth.h v2.8 (WN8030 8x logical-resolution adaptive filter +
 * 288 Hz monotone cubic Hermite & bounded velocity-confidence 20ms-gap resampler).
 */
#include <assert.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "../src/NanosicTouchSmooth.h"

static void make_contact_ex(
    uint8_t r[21],
    unsigned slot,
    uint8_t id,
    uint8_t conf,
    uint16_t x,
    uint16_t y)
{
    uint8_t *p = r + 2 + 6 * slot;
    p[0] = (uint8_t)(3u | (conf ? 4u : 0u));
    p[1] = id;
    nts_put(p + 2, x);
    nts_put(p + 4, y);
    ++r[20];
}

static void make_contact(
    uint8_t r[21],
    unsigned slot,
    uint8_t id,
    uint16_t x,
    uint16_t y)
{
    make_contact_ex(r, slot, id, 1u, x, y);
}

static void drain_fifo(NtsState *s, uint8_t last_out[23], int *got_any)
{
    while (nts_front(s)) {
        const uint8_t *p = nts_front(s);
        assert(p[0] == 0x19 && p[21] <= 3);
        for (unsigned k = 0; k < p[21]; ++k) {
            assert(nts_le(p + 3 + 6 * k) <= NTS_XMAX);
            assert(nts_le(p + 5 + 6 * k) <= NTS_YMAX);
        }
        if (last_out) memcpy(last_out, p, 23);
        if (got_any) *got_any = 1;
        nts_ack(s);
    }
}

static void test_slow_diagonal_288hz_resampling(void)
{
    NtsState s;
    nts_init(&s);

    unsigned stationary = 0, ticks = 0;
    uint16_t last_x = 0, last_y = 0;
    uint16_t prev_stamp = 0;
    int have_stamp = 0;

    for (unsigned i = 0; i <= 160; ++i) {
        uint8_t r[21] = { 0x19 };
        uint16_t x = (uint16_t)(200 + (i * 2 + 4) / 8);
        uint16_t y = (uint16_t)(400 + (i + 4) / 8);
        make_contact(r, 0, 7, x, y);

        uint64_t t = 1000u + (uint64_t)i * 100u; /* 10 ms hardware cadence */
        int rc = nts_push(&s, r, 3, t);
        assert(rc >= 0);

        /* Run 3 resampler ticks per 10 ms (~288 Hz = 3.47 ms) */
        for (unsigned k = 0; k < 3; ++k) {
            if (k > 0) (void)nts_tick(&s, t + (uint64_t)k * 35u);
            while (nts_front(&s)) {
                const uint8_t *p = nts_front(&s);
                assert(p[0] == 0x19 && p[21] == 1 && p[1] == 3 && p[2] == 7);
                uint16_t st = nts_le(p + 19);
                if (have_stamp) assert((uint16_t)(st - prev_stamp) > 0);
                prev_stamp = st;
                have_stamp = 1;

                uint16_t ox = nts_le(p + 3);
                uint16_t oy = nts_le(p + 5);
                if (i > 12) {
                    assert(ox >= last_x);
                    assert(oy >= last_y);
                    if (ox == last_x && oy == last_y) ++stationary;
                    ++ticks;
                }
                last_x = ox;
                last_y = oy;
                nts_ack(&s);
            }
        }
    }

    assert(ticks > 120);
    assert(stationary == 0);
    printf("[PASS] test_slow_diagonal_288hz_resampling (emitted=%u stationary=%u)\n", ticks, stationary);
}

static void test_multifinger_scroll_and_20ms_gap_bridge(void)
{
    for (int m = 1; m <= 3; ++m) {
        NtsState s;
        nts_init(&s);
        uint64_t t = 65200u; /* cross 16-bit ScanTime rollover! */
        uint16_t prev_st = 0;
        int count = 0;
        int gap_emits = 0;

        for (int j = 0; j < 60; ++j) {
            /* Inject real 21 ms WN8030 MCU heartbeat gaps every 15 frames! */
            int step_dt = (j > 5 && (j % 15) == 0) ? 210 : 100;
            if (j > 0) {
                for (int sub = 35; sub < step_dt; sub += 35) {
                    int trc = nts_tick(&s, t + (uint64_t)sub);
                    if (step_dt == 210 && trc > 0) ++gap_emits;
                    while (nts_front(&s)) {
                        const uint8_t *p = nts_front(&s);
                        if (count++) assert((uint16_t)(nts_le(p + 19) - prev_st) > 0);
                        prev_st = nts_le(p + 19);
                        assert(p[21] == (uint8_t)m);
                        for (int i = 0; i < m; ++i) {
                            assert(p[2 + 6 * i] == (uint8_t)(i + 1));
                            assert(nts_le(p + 5 + 6 * i) == (uint16_t)(nts_le(p + 5) + 800 * i));
                        }
                        nts_ack(&s);
                    }
                }
                t += (uint64_t)step_dt;
            }

            uint8_t r[21] = { 0x19 };
            int dy_step = (j < 35) ? 16 : (j < 45 ? 0 : -16);
            static int cur_y = 0;
            if (j == 0) cur_y = 300;
            else cur_y += (step_dt == 210 ? dy_step * 2 : dy_step);

            for (int i = 0; i < m; ++i) {
                make_contact(r, (unsigned)((i + j) % m), (uint8_t)(i + 1),
                             (uint16_t)(800 + 200 * i), (uint16_t)(cur_y + 100 * i));
            }
            assert(nts_push(&s, r, 3, t) >= 0);
            while (nts_front(&s)) {
                const uint8_t *p = nts_front(&s);
                if (count++) assert((uint16_t)(nts_le(p + 19) - prev_st) > 0);
                prev_st = nts_le(p + 19);
                nts_ack(&s);
            }
        }
        assert(count > 100);
        assert(gap_emits >= 6); /* Must actively bridge 21 ms MCU heartbeat gaps! */

        /* Button click preserves exact last delivered coords */
        uint8_t click[21] = { 0x19, 1 };
        for (int i = 0; i < m; ++i)
            make_contact(click, (unsigned)i, (uint8_t)(i + 1), (uint16_t)(800 + 200 * i), (uint16_t)(600 + 100 * i));
        assert(nts_push(&s, click, 3, t + 50) == 1);
        assert(nts_front(&s) != NULL);
        assert(memcmp(s.sent + 1, nts_front(&s) + 1, (size_t)m * 6) == 0);
        nts_ack(&s);

        /* Liftoff emits exact last delivered coordinates and stops live timer */
        uint8_t up[21] = { 0x19 };
        assert(nts_push(&s, up, 3, t + 100) == 1);
        const uint8_t *p = nts_front(&s);
        assert(p != NULL && p[21] == (uint8_t)m);
        for (int i = 0; i < m; ++i) {
            assert(p[1 + 6 * i] == 1); /* Conf=1, Tip=0 */
            assert(memcmp(s.sent + 2 + 6 * i, p + 2 + 6 * i, 5) == 0);
        }
        assert(!nts_live(&s, t + 100));
        nts_ack(&s);
    }
    printf("[PASS] test_multifinger_scroll_and_20ms_gap_bridge (1/2/3 fingers)\n");
}

static void test_fast_flick_stop_and_reversal_zero_overshoot(void)
{
    NtsState s;
    nts_init(&s);
    uint64_t t = 1000u;
    uint16_t max_x = 0;

    for (unsigned i = 0; i < 30; ++i, t += 100u) {
        uint8_t r[21] = { 0x19 };
        uint16_t x = (uint16_t)(200 + i * 32);
        make_contact(r, 0, 1, x, 500);
        assert(nts_push(&s, r, 3, t) >= 0);
        for (unsigned k = 0; k < 3; ++k) {
            if (k > 0) (void)nts_tick(&s, t + k * 35u);
            while (nts_front(&s)) {
                uint16_t ox = nts_le(nts_front(&s) + 3);
                if (ox > max_x) max_x = ox;
                nts_ack(&s);
            }
        }
    }
    /* Abrupt stop at peak = (200 + 29*32)*8 = 9024; bounded bridge <= 48 sub-units (0.18 mm) */
    uint16_t peak_raw = (uint16_t)((200 + 29 * 32) * 8);
    assert(max_x <= peak_raw + 48u);

    /* Reverse immediately: must never jump past peak_raw + 48 */
    for (unsigned i = 1; i <= 20; ++i, t += 100u) {
        uint8_t r[21] = { 0x19 };
        uint16_t x = (uint16_t)(200 + 29 * 32 - i * 32);
        make_contact(r, 0, 1, x, 500);
        assert(nts_push(&s, r, 3, t) >= 0);
        for (unsigned k = 0; k < 3; ++k) {
            if (k > 0) (void)nts_tick(&s, t + k * 35u);
            while (nts_front(&s)) {
                uint16_t ox = nts_le(nts_front(&s) + 3);
                assert(ox <= peak_raw + 48u);
                nts_ack(&s);
            }
        }
    }
    printf("[PASS] test_fast_flick_stop_and_reversal_zero_overshoot (max_x=%u peak=%u)\n", max_x, peak_raw);
}

static void test_three_contact_replacement_and_overflow_quarantine(void)
{
    NtsState s;
    nts_init(&s);

    uint8_t down[21] = { 0x19 };
    make_contact(down, 0, 1, 100, 200);
    make_contact(down, 1, 2, 400, 500);
    make_contact(down, 2, 3, 700, 800);
    assert(nts_push(&s, down, 3, 1000) == 1);
    drain_fifo(&s, NULL, NULL);

    uint8_t repl[21] = { 0x19 };
    make_contact(repl, 0, 10, 1100, 1200);
    make_contact(repl, 1, 11, 1400, 1500);
    make_contact(repl, 2, 12, 1700, 1800);
    assert(nts_push(&s, repl, 3, 1100) == 1);
    const uint8_t *p = nts_front(&s);
    assert(p != NULL && p[21] == 3);
    for (unsigned k = 0; k < 3; ++k) {
        assert(p[1 + 6 * k] == 1);
        assert(p[2 + 6 * k] == (uint8_t)(k + 1));
    }
    assert(s.deferred == 3);
    nts_ack(&s);

    /* Overflow on 17th unacknowledged edge packet triggers clean release + quarantine */
    nts_init(&s);
    uint8_t r[21] = { 0x19 };
    make_contact(r, 0, 1, 500, 500);
    assert(nts_push(&s, r, 3, 100) == 1);
    nts_ack(&s);
    for (int k = 0; k < 16; ++k) {
        r[1] ^= 1u;
        assert(nts_push(&s, r, 3, (uint64_t)(200 + k * 100)) == 1);
    }
    assert(s.used == 16);
    r[1] ^= 1u;
    assert(nts_push(&s, r, 3, 2000) == -1 && s.used == 1 && s.quarantine == 1);
    assert(nts_front(&s)[1] == 1);
    nts_ack(&s);
    printf("[PASS] test_three_contact_replacement_and_overflow_quarantine\n");
}

static void test_randomized_fuzz_300k(void)
{
    NtsState s;
    nts_init(&s);
    uint64_t rng = 0x9E3779B97F4A7C15ULL;
    uint64_t t = 1000;
    for (unsigned iter = 0; iter < 300000; ++iter) {
        rng ^= rng << 13; rng ^= rng >> 7; rng ^= rng << 17;
        if ((rng & 1u) && nts_live(&s, t + 35u)) {
            t += 35u;
            (void)nts_tick(&s, t);
        } else {
            uint8_t pkt[21] = { 0x19 };
            pkt[1] = (uint8_t)((rng >> 1) & 1u);
            unsigned cnt = (unsigned)((rng >> 2) & 3u);
            for (unsigned k = 0; k < cnt; ++k) {
                rng ^= rng << 13; rng ^= rng >> 7; rng ^= rng << 17;
                uint16_t x = (uint16_t)((rng >> 8) % (NTS_X + 10));
                uint16_t y = (uint16_t)((rng >> 24) % (NTS_Y + 10));
                uint8_t id = (uint8_t)((rng >> 40) & 7u);
                uint8_t conf = (uint8_t)((rng >> 48) & 1u);
                make_contact_ex(pkt, k, id, conf, x, y);
            }
            t += (rng & 0xFFu);
            (void)nts_push(&s, pkt, (uint8_t)((rng >> 50) & 3u), t);
        }
        if ((rng & 3u) != 0u) drain_fifo(&s, NULL, NULL);
    }
    printf("[PASS] test_randomized_fuzz_300k\n");
}

int main(void)
{
    test_slow_diagonal_288hz_resampling();
    test_multifinger_scroll_and_20ms_gap_bridge();
    test_fast_flick_stop_and_reversal_zero_overshoot();
    test_three_contact_replacement_and_overflow_quarantine();
    test_randomized_fuzz_300k();
    printf("ALL 5 touch_smooth v2.8 HOST SUITES PASSED!\n");
    return 0;
}
