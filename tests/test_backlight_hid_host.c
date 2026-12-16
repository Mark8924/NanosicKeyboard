/*
 * test_backlight_hid_host.c - Host ASan+UBSan regression suite for
 * NanosicKeyboard bridge ABI, dual descriptors and vendor HID features.
 */
#include <assert.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

/* Minimal Windows/WDM stubs so NanosicBridge.h can be compiled standalone on host. */
#define NANOSIC_BRIDGE_HOST_TEST 1
#define DLLIMPORT
#define NTAPI
typedef uint32_t ULONG;
typedef uint16_t USHORT;
typedef uint8_t  UCHAR;
typedef uint8_t  BOOLEAN;
typedef int32_t  NTSTATUS;
typedef intptr_t LONG_PTR;
typedef void     VOID;
typedef void    *PVOID;
typedef void    *PDEVICE_OBJECT;
typedef void    *PIRP;
typedef void    *PKEVENT;
typedef void    *PIO_STATUS_BLOCK;
typedef int64_t *PLARGE_INTEGER;
typedef uint16_t *PWCHAR;
typedef struct _HID_READ_SLOT { int dummy; } HID_READ_SLOT;

#include "../src/NanosicBridge.h"

/* Mirror of HID Feature 0x1F validation/clamp contract in NanosicKeyboardHid.c / NanosicKeyboard.c */
#define STATUS_SUCCESS_HOST           ((NTSTATUS)0x00000000L)
#define STATUS_INVALID_PARAMETER_HOST ((NTSTATUS)0xC000000DL)
#define STATUS_BUFFER_TOO_SMALL_HOST  ((NTSTATUS)0xC0000023L)
#define STATUS_DEVICE_NOT_READY_HOST  ((NTSTATUS)0xC00000A3L)

#define NT_SUCCESS(st) ((st) >= 0)
#define STATUS_INVALID_PARAMETER STATUS_INVALID_PARAMETER_HOST
#define STATUS_BUFFER_TOO_SMALL STATUS_BUFFER_TOO_SMALL_HOST
#define STATUS_DEVICE_NOT_READY STATUS_DEVICE_NOT_READY_HOST
#include "../src/NanosicKeyboardHid.c"
#include "../src/NanosicTouchMode.h"
#include "../src/NanosicTouchSmooth.h"

typedef struct {
    BOOLEAN desired;
    unsigned mode_events;
    uint8_t  backlight_level;
    uint32_t hw_writes;
    uint8_t  last_hw_level;
} MOCK_PARENT;

static NTSTATUS mock_set_backlight(PVOID ctx, uint8_t level) {
    MOCK_PARENT *p = (MOCK_PARENT *)ctx;
    if (!p) return STATUS_INVALID_PARAMETER_HOST;
    if (level > 100U) level = 100U;
    p->backlight_level = level;
    p->hw_writes++;
    p->last_hw_level = level;
    return STATUS_SUCCESS_HOST;
}

static NTSTATUS mock_get_backlight(PVOID ctx, uint8_t *level) {
    MOCK_PARENT *p = (MOCK_PARENT *)ctx;
    if (!p || !level) return STATUS_INVALID_PARAMETER_HOST;
    *level = p->backlight_level;
    return STATUS_SUCCESS_HOST;
}

static NTSTATUS sim_hid_set_feature_backlight(
    const NANOSIC_HID_BRIDGE *bridge,
    const uint8_t *buf,
    size_t len)
{
    if (!buf || len < 2U) return STATUS_BUFFER_TOO_SMALL_HOST;
    if (buf[0] != REPORT_ID_BACKLIGHT) return STATUS_INVALID_PARAMETER_HOST;
    if (buf[1] > 100U) return STATUS_INVALID_PARAMETER_HOST;
    if (!bridge || !bridge->set_backlight) return STATUS_DEVICE_NOT_READY_HOST;
    return bridge->set_backlight(bridge->parent_ctx, buf[1]);
}

static NTSTATUS sim_hid_get_feature_backlight(
    const NANOSIC_HID_BRIDGE *bridge,
    uint8_t *buf,
    size_t len)
{
    if (!buf || len < 2U) return STATUS_BUFFER_TOO_SMALL_HOST;
    if (buf[0] != REPORT_ID_BACKLIGHT) return STATUS_INVALID_PARAMETER_HOST;
    if (!bridge || !bridge->get_backlight) return STATUS_DEVICE_NOT_READY_HOST;
    uint8_t level = 0U;
    NTSTATUS st = bridge->get_backlight(bridge->parent_ctx, &level);
    if (st == STATUS_SUCCESS_HOST) {
        buf[1] = (level > 100U) ? 100U : level;
    }
    return st;
}

static void test_bridge_abi(void) {
    assert(NANOSIC_BRIDGE_VERSION_V1 == 1U);
    assert(NANOSIC_BRIDGE_VERSION_V2 == 2U);
    assert(NANOSIC_BRIDGE_VERSION_V3 == 3U);
    assert(NANOSIC_BRIDGE_VERSION == 4U);
    assert(NANOSIC_VENDOR_ID == 0x15D9U);
    assert(NANOSIC_PRODUCT_ID == 0x00A3U);
    assert(REPORT_ID_BACKLIGHT == 0x1FU);
    assert(NANOSIC_BRIDGE_V1_SIZE > 0U);
    assert(NANOSIC_BRIDGE_V1_SIZE < sizeof(NANOSIC_HID_BRIDGE));
    assert(REPORT_ID_TP_SMOOTH == 0x20U);
    assert(NANOSIC_BRIDGE_V1_SIZE == 88U);
    assert(NANOSIC_BRIDGE_V2_SIZE == 96U);
    assert(NANOSIC_BRIDGE_V3_SIZE == 104U);
    assert(offsetof(NANOSIC_HID_BRIDGE, set_tp_smooth) == 112U);
    assert(offsetof(NANOSIC_HID_BRIDGE, get_tp_smooth) == 120U);
    assert(sizeof(NANOSIC_HID_BRIDGE) == 128U);
    assert(!nanosic_bridge_version(87, 0));
    assert(nanosic_bridge_version(88, 0) == 1);
    assert(nanosic_bridge_version(96, 0) == 2);
    assert(!nanosic_bridge_version(88, 1));
    assert(!nanosic_bridge_version(96, 1));
    assert(nanosic_bridge_version(104, 1) == 3);
    assert(!nanosic_bridge_version(104, 0));
    assert(nanosic_bridge_version(128, 0) == 4);
    assert(nanosic_bridge_version(128, 1) == 4);

    /* Simulated v1 parent response (only copies NANOSIC_BRIDGE_V1_SIZE bytes) */
    NANOSIC_HID_BRIDGE child_buf;
    memset(&child_buf, 0xA5, sizeof(child_buf));
    NANOSIC_HID_BRIDGE v1_parent;
    memset(&v1_parent, 0, sizeof(v1_parent));
    v1_parent.magic = NANOSIC_BRIDGE_MAGIC;
    v1_parent.version = NANOSIC_BRIDGE_VERSION_V1;
    v1_parent.set_backlight = mock_set_backlight;

    /* Child clears struct before v1 copy so get_backlight stays NULL */
    memset(&child_buf, 0, sizeof(child_buf));
    memcpy(&child_buf, &v1_parent, NANOSIC_BRIDGE_V1_SIZE);
    assert(child_buf.version == NANOSIC_BRIDGE_VERSION_V1);
    assert(child_buf.set_backlight == mock_set_backlight);
    assert(child_buf.get_backlight == NULL);

    uint8_t pkt[2] = { REPORT_ID_BACKLIGHT, 0U };
    assert(sim_hid_get_feature_backlight(&child_buf, pkt, sizeof(pkt)) == STATUS_DEVICE_NOT_READY_HOST);
    printf("[PASS] test_bridge_abi\n");
}

static void test_backlight_feature_roundtrip_and_bounds(void) {
    MOCK_PARENT parent = { .backlight_level = 40U, .hw_writes = 0U, .last_hw_level = 40U };
    NANOSIC_HID_BRIDGE bridge;
    memset(&bridge, 0, sizeof(bridge));
    bridge.magic = NANOSIC_BRIDGE_MAGIC;
    bridge.version = NANOSIC_BRIDGE_VERSION;
    bridge.parent_ctx = &parent;
    bridge.set_backlight = mock_set_backlight;
    bridge.get_backlight = mock_get_backlight;

    /* Initial readback matches driver cold-boot default (40%) */
    uint8_t pkt[2] = { REPORT_ID_BACKLIGHT, 0U };
    assert(sim_hid_get_feature_backlight(&bridge, pkt, sizeof(pkt)) == STATUS_SUCCESS_HOST);
    assert(pkt[1] == 40U);

    /* Valid levels: 0, 20, 70, 100 */
    const uint8_t levels[] = { 0U, 20U, 70U, 100U, 40U };
    for (size_t i = 0; i < sizeof(levels); i++) {
        pkt[0] = REPORT_ID_BACKLIGHT;
        pkt[1] = levels[i];
        assert(sim_hid_set_feature_backlight(&bridge, pkt, sizeof(pkt)) == STATUS_SUCCESS_HOST);
        pkt[1] = 0xFFU;
        assert(sim_hid_get_feature_backlight(&bridge, pkt, sizeof(pkt)) == STATUS_SUCCESS_HOST);
        assert(pkt[1] == levels[i]);
        assert(parent.last_hw_level == levels[i]);
    }
    assert(parent.hw_writes == 5U);

    /* Out-of-range (>100) MUST be rejected without mutating hardware state */
    pkt[0] = REPORT_ID_BACKLIGHT;
    pkt[1] = 101U;
    assert(sim_hid_set_feature_backlight(&bridge, pkt, sizeof(pkt)) == STATUS_INVALID_PARAMETER_HOST);
    pkt[1] = 255U;
    assert(sim_hid_set_feature_backlight(&bridge, pkt, sizeof(pkt)) == STATUS_INVALID_PARAMETER_HOST);
    assert(parent.hw_writes == 5U);
    assert(parent.backlight_level == 40U);

    /* Truncated buffer (<2 bytes) MUST be rejected */
    assert(sim_hid_set_feature_backlight(&bridge, pkt, 1U) == STATUS_BUFFER_TOO_SMALL_HOST);
    assert(sim_hid_get_feature_backlight(&bridge, pkt, 1U) == STATUS_BUFFER_TOO_SMALL_HOST);

    /* Direct parent set_backlight still clamps >100 defensively */
    assert(mock_set_backlight(&parent, 200U) == STATUS_SUCCESS_HOST);
    assert(parent.backlight_level == 100U);
    printf("[PASS] test_backlight_feature_roundtrip_and_bounds\n");
}

static NTSTATUS mock_set_smooth(PVOID ctx, uint8_t enabled) {
    MOCK_PARENT *p = ctx;
    if (enabled > 1) return STATUS_INVALID_PARAMETER;
    if (nanosic_request_smooth(&p->desired, enabled)) ++p->mode_events;
    return STATUS_SUCCESS_HOST;
}

static NTSTATUS mock_get_smooth(PVOID ctx, uint8_t *enabled) {
    *enabled = ((MOCK_PARENT *)ctx)->desired;
    return STATUS_SUCCESS_HOST;
}

static void test_smooth_feature(void) {
    MOCK_PARENT parent = {0};
    NANOSIC_HID_BRIDGE b = { .parent_ctx = &parent, .set_tp_smooth = mock_set_smooth,
                              .get_tp_smooth = mock_get_smooth };
    uint8_t pkt[3] = { 0x20, 0, 0xAC };
    for (BOOLEAN set = 0; set <= 1; ++set) {
        assert(nanosic_smooth_feature(NULL, set, pkt, 2) == STATUS_DEVICE_NOT_READY);
        assert(nanosic_smooth_feature(&b, set, NULL, 2) == STATUS_BUFFER_TOO_SMALL);
        uint8_t truncated[] = {0x20};
        for (unsigned n = 0; n < 2; ++n)
            assert(nanosic_smooth_feature(&b, set, truncated, n) == STATUS_BUFFER_TOO_SMALL);
        for (unsigned bad = 2; bad <= 255; ++bad) {
            pkt[1] = (uint8_t)bad;
            assert(nanosic_smooth_feature(&b, set, pkt, 2) == STATUS_INVALID_PARAMETER);
            assert(pkt[1] == bad);
        }
        pkt[1] = 0;
    }
    assert(!parent.desired && !parent.mode_events);
    const uint8_t sequence[] = {0, 1, 1, 0, 1, 0, 0};
    const unsigned events[] = {0, 1, 1, 2, 3, 4, 4};
    for (unsigned i = 0; i < sizeof(sequence); ++i) {
        pkt[1] = sequence[i];
        assert(nanosic_smooth_feature(&b, 1, pkt, 2) == STATUS_SUCCESS_HOST);
        pkt[1] ^= 1;
        assert(nanosic_smooth_feature(&b, 0, pkt, 3) == STATUS_SUCCESS_HOST);
        assert(pkt[0] == 0x20 && pkt[1] == sequence[i] && pkt[2] == 0xAC);
        assert(parent.mode_events == events[i] && !parent.hw_writes);
        assert(!b.tp_smooth_active); /* No mutation of the bound descriptor. */
    }
    puts("[PASS] test_smooth_feature");
}

/* Parse the actual HID short items. Verify every finger's logical and
 * physical range and account separately for each Collection 6 report. */
static void inspect_descriptor(const uint8_t *desc, size_t len, unsigned scale) {
    unsigned depth = 0, collection = 0, page = 0, usage = 0, id = 0;
    unsigned min = 0, max = 0, physical = 0, unit = 0, exponent = 0, size = 0, count = 0;
    unsigned axes[2] = {0}, features = 0, ptp_bits = 0;
    for (size_t i = 0; i < len;) {
        uint8_t tag = desc[i++];
        unsigned bytes = tag & 3U;
        if (bytes == 3) bytes = 4;
        assert(tag != 0xFE && i + bytes <= len);
        unsigned v = 0;
        for (unsigned j = 0; j < bytes; ++j) v |= (unsigned)desc[i++] << (8 * j);
        switch (tag & 0xFCU) {
        case 0x04: page = v; break;
        case 0x08: usage = v; break;
        case 0x14: min = v; break;
        case 0x24: max = v; break;
        case 0x44: physical = v; break;
        case 0x54: exponent = v; break;
        case 0x64: unit = v; break;
        case 0x74: size = v; break;
        case 0x84: id = v; break;
        case 0x94: count = v; break;
        case 0xA0:
            if (depth++ == 0 && ++collection == 6)
                assert(v == 1 && page == 0xFF56 && usage == 1);
            break;
        case 0xC0:
            assert(depth);
            --depth;
            break;
        case 0x80:
            if (id == REPORT_ID_TOUCHPAD) {
                ptp_bits += size * count;
                if (page == 1 && (usage == 0x30 || usage == 0x31)) {
                    unsigned y = usage - 0x30;
                    assert(collection == 3 && depth == 2 && size == 16 && count == 1);
                    assert(min == 0 && max == (y ? NTS_Y : NTS_X) * scale);
                    assert(physical == (y ? 2185U : 3681U) && exponent == 13 && unit == 0x13);
                    ++axes[y];
                }
            }
            break;
        case 0xB0:
            if (id == 0x1F || id == 0x20 || collection == 6) {
                assert(depth == 1 && collection == 6 && page == 0xFF56);
                assert(features < 2 && id == 0x1F + features && usage == 2 + features);
                assert(min == 0 && max == (features ? 1U : 100U));
                assert(v == 2 && size == 8 && count == 1);
                ++features;
            }
            break;
        }
    }
    assert(!depth && collection == 6 && features == 2 && ptp_bits == 8 * (NTS_BYTES - 1));
    assert(axes[0] == 3 && axes[1] == 3);
}

static void test_descriptors(void) {
    size_t len = sizeof(g_NanosicReportDesc);
    assert(len == sizeof(g_NanosicSmoothReportDesc));
    inspect_descriptor(g_NanosicReportDesc, len, 1);
    inspect_descriptor(g_NanosicSmoothReportDesc, len, NTS_SCALE);
    unsigned differences = 0;
    for (size_t i = 0; i < len; ++i)
        differences += g_NanosicReportDesc[i] != g_NanosicSmoothReportDesc[i];
    assert(differences == 3 * 2 * 2);
    printf("[PASS] test_descriptors (%zu bytes each)\n", len);
}

static void test_switch_invariants(void) {
    NANOSIC_HID_BINDING binding = {0};
    HID_READ_SLOT slots[2] = {{0}, {0}};
    assert(!nanosic_touch_slot(&binding, 0, 0, 0));
    for (ULONG gen = 1; gen <= 10000; ++gen) {
        BOOLEAN mode = (gen - 1) & 1U;
        HID_READ_SLOT *slot = &slots[mode];
        nanosic_bind_slot(&binding, slot, gen, mode);
        ULONG epoch = binding.tp_epoch;
        assert(nanosic_touch_slot(&binding, epoch, gen, mode) == slot);
        assert(!nanosic_touch_slot(&binding, epoch, gen, !mode));
        assert(!nanosic_touch_slot(&binding, epoch, gen + 1, mode));
        assert(!nanosic_touch_slot(&binding, epoch - 1, gen, mode));
        assert(!nanosic_unbind_slot(&binding, gen + 1, slot));
        assert(!nanosic_unbind_slot(&binding, gen, &slots[!mode]));
        assert(nanosic_touch_slot(&binding, epoch, gen, mode) == slot);
        /* A STOP/START can reuse the very same slot and generation. */
        assert(nanosic_unbind_slot(&binding, gen, slot));
        nanosic_bind_slot(&binding, slot, gen, mode);
        assert(!nanosic_touch_slot(&binding, epoch, gen, mode));
        assert(nanosic_can_reuse(0, 0, mode, mode));
        assert(!nanosic_can_reuse(1, 0, mode, mode));
        assert(!nanosic_can_reuse(0, 0, mode, !mode));
        /* Even a rapid ON/OFF returning to the original scale must retire the old PDO. */
        assert(!nanosic_can_reuse(0, 1, mode, mode));
        assert(!nanosic_can_reuse(0, 1, mode, !mode));
        nanosic_bind_slot(&binding, NULL, 0, 0);
        assert(!nanosic_touch_slot(&binding, binding.tp_epoch, gen, mode));
    }
    puts("[PASS] test_switch_invariants");
}

int main(void) {
    test_bridge_abi();
    test_backlight_feature_roundtrip_and_bounds();
    test_smooth_feature();
    test_descriptors();
    test_switch_invariants();
    puts("ALL 5 backlight_hid HOST SUITES PASSED!");
    return 0;
}
