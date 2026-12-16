#pragma once
#include "NanosicBridge.h"

/* Callers hold the cancel spin lock through slot selection and IRP dequeue.
 * A worker takes a snapshot before processing a frame. Rebinding even the
 * same PDO invalidates any queued contacts from the previous attachment. */
typedef struct {
    HID_READ_SLOT *active_hid_slot;
    ULONG active_hid_gen;
    BOOLEAN active_hid_smooth;
    ULONG tp_epoch;
} NANOSIC_HID_BINDING;

static inline void nanosic_bind_slot(NANOSIC_HID_BINDING *b, HID_READ_SLOT *slot,
                                     ULONG gen, BOOLEAN smooth) {
    b->active_hid_slot = slot;
    b->active_hid_gen = gen;
    b->active_hid_smooth = smooth;
    ++b->tp_epoch;
}

static inline BOOLEAN nanosic_unbind_slot(NANOSIC_HID_BINDING *b, ULONG gen, HID_READ_SLOT *slot) {
    if (!b->active_hid_slot || (gen && b->active_hid_gen != gen) ||
        (slot && b->active_hid_slot != slot)) return 0;
    nanosic_bind_slot(b, NULL, 0, 0);
    return 1;
}

static inline HID_READ_SLOT *nanosic_touch_slot(const NANOSIC_HID_BINDING *b, ULONG epoch,
                                              ULONG gen, BOOLEAN smooth) {
    if (!gen || gen != b->active_hid_gen || epoch != b->tp_epoch ||
        smooth != b->active_hid_smooth) return NULL;
    return b->active_hid_slot;
}

static inline BOOLEAN nanosic_can_reuse(BOOLEAN surprise_removed, BOOLEAN force_recreate,
                                        BOOLEAN descriptor_smooth, BOOLEAN active) {
    return !surprise_removed && !force_recreate && descriptor_smooth == active;
}

static inline BOOLEAN nanosic_request_smooth(BOOLEAN *desired, BOOLEAN enabled) {
    return __atomic_exchange_n(desired, enabled, __ATOMIC_SEQ_CST) != enabled;
}
