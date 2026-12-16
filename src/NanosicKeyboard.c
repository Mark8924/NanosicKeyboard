/*
 * NanosicKeyboard.c - Mainline-grade Interrupt-Driven Nanosic WN8030
 * Magnetic POGO Keyboard, Consumer Keys, Precision Touchpad & Backlight
 * WDM Bus Controller (ACPI\NANO8030) for Xiaomi Pad 6S Pro (sheng, Windows 11 ARM64).
 *
 * v2.6.0.0 Architecture:
 *   - Permanent WDM Bus FDO on ACPI\NANO8030: owns I2C9, RPMh rails, QUP2 clocks,
 *     GPIO 62 IRQ, GIC-240 self-heal, MiAuth QTEE/RPMB, Hall state subscription,
 *     and ADSP charging IPC (\Callback\WinShengKbdPlugin -> QcomAudio).
 *   - Dynamically enumerates child PDO "NANO8030\HIDKBD" (driven by
 *     NanosicKeyboardHid.sys) ONLY while the magnetic keyboard is physically
 *     attached AND not folded behind the tablet (0 ms attach/unfold latency,
 *     300 ms detach/fold-back debounce). Detaching or folding behind removes the
 *     child HID stack cleanly so Windows 11 natively displays the touch keyboard
 *     icon and enters tablet-optimized taskbar posture without affecting charging.
 */
#if defined(__clang__) && defined(__aarch64__) && defined(_MSC_VER)
#pragma clang attribute push (__attribute__((target("nofp,nosimd"))), apply_to = function)
#endif
#include <string.h>
#include "NanosicBridge.h"
#ifndef NANOSIC_BRIDGE_HOST_TEST
#include "sm8550_mmio.h"
#include "sm8550_tlmm.h"
#include "sm8550_qup_clocks.h"
#include "win_file_log.h"
#include "GeniI2c.h"
#include "QcomRpmh.h"
#include "TouchBoard.h"
#endif

#include "Wn8030.h"
#include "NanosicTouchSmooth.h"
#include "NanosicTouchMode.h"
#ifndef NANOSIC_BRIDGE_HOST_TEST
#include "QcomDevAuth.h"
#include "NanosicSlatePosture.h"

#ifndef NANOSIC_VERBOSE_LOG
#define NANOSIC_VERBOSE_LOG 0
#endif

typedef struct _EX_TIMER *PEX_TIMER;
typedef VOID (NTAPI *PEXT_CALLBACK)(PEX_TIMER,PVOID);
DLLIMPORT PEX_TIMER NTAPI ExAllocateTimer(PEXT_CALLBACK,PVOID,ULONG);
DLLIMPORT BOOLEAN NTAPI ExSetTimer(PEX_TIMER,LONGLONG,LONGLONG,PVOID);
DLLIMPORT BOOLEAN NTAPI ExCancelTimer(PEX_TIMER,PVOID);
DLLIMPORT BOOLEAN NTAPI ExDeleteTimer(PEX_TIMER,BOOLEAN,BOOLEAN,PVOID);
DLLIMPORT PVOID NTAPI KeGetCurrentThread(VOID);
DLLIMPORT KPRIORITY NTAPI KeSetPriorityThread(PVOID,KPRIORITY);
DLLIMPORT NTSTATUS NTAPI ZwWaitForSingleObject(HANDLE,BOOLEAN,PLARGE_INTEGER);
#endif

#define EX_TIMER_HIGH_RESOLUTION 4U
#define LOW_REALTIME_PRIORITY 16
#define CFG 0x800U
#define PUB 0x1000U
#define FIX 0x2000U
#define CMD 0x4000U
#define PROBE 0x8000U
#define RESET_SLATE 0x10000U
#define NANOSIC_EVENT_TP_MODE    0x20000U /* input thread */
#define NANOSIC_EVENT_TP_REFRESH 0x40000U /* maintenance thread */
#define NANOSIC_EVENT_TP_SAVE    0x80000U
#define RD(x) __atomic_load_n(&(x),__ATOMIC_ACQUIRE)
#define WR(x,y) __atomic_store_n(&(x),(y),__ATOMIC_RELEASE)
#define ADD(x,y) __atomic_fetch_or(&(x),(y),__ATOMIC_SEQ_CST)
#define TAKE(x) __atomic_exchange_n(&(x),0U,__ATOMIC_SEQ_CST)

#define NANOSIC_CMD_DB_BASE     0x81C60000ULL
#define NANOSIC_CMD_DB_SIZE     0x20000U
#define NANOSIC_RSC_SIZE        0x10000U
#define NANOSIC_TCS_BASE        0xD00U
#define NANOSIC_TCS_INDEX       2U
#define NANOSIC_QUP2_SE1_RCG    0x1E148U
#define NANOSIC_FIRMWARE_TAG    0x464B4E57U
#define NANOSIC_BUS_TAG         0x424B4E57U
#define NANOSIC_MAGIC_FDO       0x4E534644U /* 'NSFD' */
#define NANOSIC_MAGIC_PDO       0x4E535044U /* 'NSPD' */
#define NANOSIC_EVENT_INPUT     0x01U
#define NANOSIC_EVENT_LED       0x02U
#define NANOSIC_EVENT_BACKLIGHT 0x04U
#define NANOSIC_EVENT_HALL      0x08U
#define NANOSIC_EVENT_KEEPALIVE 0x10U
#define NANOSIC_EVENT_RESUME    0x20U
#define NANOSIC_EVENT_SYNC      0x40U
#define NANOSIC_EVENT_WATCHDOG  0x80U
#define NANOSIC_EVENT_AUTH_TOKEN 0x100U
#define NANOSIC_EVENT_BUS       0x200U
#define NANOSIC_EVENT_TOUCH     0x400U
#define NANOSIC_DETACH_DEBOUNCE_MS 300LL

#ifndef NANOSIC_BRIDGE_HOST_TEST
/* GUID_CONSOLE_DISPLAY_STATE = {6fe69556-704a-47a0-8f24-c28d936fda47} (0=all displays off / Modern Standby, 1=on, 2=dim) */
static const uint8_t kGuidConsoleDisplayState[16] = {
    0x56, 0x95, 0xE6, 0x6F, 0x4A, 0x70, 0xA0, 0x47,
    0x8F, 0x24, 0xC2, 0x8D, 0x93, 0x6F, 0xDA, 0x47
};

/* GUID_BUS_TYPE_NANOSIC = {9d6d66a6-0b0c-4563-9077-a0e9a7955ae4} */
static const uint8_t kGuidNanosicBus[16] = {
    0xA6, 0x66, 0x6D, 0x9D, 0x0C, 0x0B, 0x63, 0x45,
    0x90, 0x77, 0xA0, 0xE9, 0xA7, 0x95, 0x5A, 0xE4
};

/* GUID_GPIOBUTTONS_LAPTOPSLATE_INTERFACE = {317fc439-3f77-41c8-b09e-08ad63272aa3} */
static const uint8_t kGuidLaptopSlateInterface[16] = {
    0x39, 0xC4, 0x7F, 0x31, 0x77, 0x3F, 0xC8, 0x41,
    0xB0, 0x9E, 0x08, 0xAD, 0x63, 0x27, 0x2A, 0xA3
};

#define NANOSIC_PDO_KIND_HID    1U
#define NANOSIC_PDO_KIND_SLATE  2U

#define REPORT_ID_VENDOR_PKT    0x22U
#endif

#pragma pack(push, 1)
typedef struct _NANOSIC_PTP_FINGER {
    uint8_t  flags;         /* bit 0 = confidence, bit 1 = tip switch */
    uint8_t  contact_id;
    uint16_t x;             /* 0 .. 3047 native, 24376 smoothed */
    uint16_t y;             /* 0 .. 2031 native, 16248 smoothed */
} NANOSIC_PTP_FINGER;

typedef struct _NANOSIC_PTP_REPORT {
    uint8_t            report_id;     /* 0x19 */
    NANOSIC_PTP_FINGER fingers[WN8030_TOUCHPAD_FINGERS];
    uint16_t           scan_time;     /* 100 us units */
    uint8_t            contact_count; /* 0 .. 3 */
    uint8_t            buttons;       /* bit 0 = clickpad button 1 */
} NANOSIC_PTP_REPORT;
#pragma pack(pop)

_Static_assert(sizeof(NANOSIC_PTP_REPORT) == 23U, "NANOSIC_PTP_REPORT size mismatch");
_Static_assert(NTS_X == WN8030_TOUCHPAD_X_MAX, "WN8030 X range mismatch");
_Static_assert(NTS_Y == WN8030_TOUCHPAD_Y_MAX, "WN8030 Y range mismatch");
_Static_assert(NTS_N == WN8030_TOUCHPAD_FINGERS, "WN8030 finger count mismatch");
_Static_assert(NTS_BYTES == sizeof(NANOSIC_PTP_REPORT), "PTP report size mismatch");
_Static_assert(NTS_XMAX <= 32767 && NTS_YMAX <= 32767, "PTP logical range exceeds descriptor encoding");

typedef struct _NANOSIC_EXT {
    ULONG          magic;
    PDEVICE_OBJECT self_dev;
    PDEVICE_OBJECT pdo;                   /* Underlying ACPI\NANO8030 PDO */
    PDEVICE_OBJECT lower_dev;             /* Next device in ACPI\NANO8030 stack */
    KSPIN_LOCK     bus_lock;
    PDEVICE_OBJECT child_pdo;             /* Dynamic NANO8030\HIDKBD child PDO */
    PDEVICE_OBJECT slate_pdo;             /* Permanent PNP0C60 Laptop/Slate Indicator child PDO */
    ULONG          child_gen_seq;
    BOOLEAN        child_present;
    BOOLEAN        child_recreate_pending;
    BOOLEAN        child_deleting; /* Keep instance ID reserved until IoDeleteDevice returns */
    BOOLEAN        skip_ptp_sync;  /* First PTP negotiation after descriptor-only recreation */
    BOOLEAN        pogo_confirmed;        /* Confirmed physical POGO keyboard presence for child PDO */
    NANOSIC_SLATE_STATE slate;            /* PNP0C60 Laptop/Slate posture reconciler */
    NANOSIC_HID_BINDING binding;          /* Protected by IoAcquireCancelSpinLock */
    BOOLEAN        tp_smooth_desired;      /* Atomic, immediately visible to GET_FEATURE */
    BOOLEAN        tp_smooth_active;       /* Written under bus + slot locks by input thread */
    KEVENT         bus_ev;                /* Wakes keepalive thread for 300 ms detach/fold debounce */
    volatile LONGLONG bus_debounce_deadline;
    volatile LONGLONG boot_grace_deadline; /* 1000 ms post-boot POGO confirm window before declaring Tablet */
    LONGLONG       qpc_freq;
    volatile void *gcc_va;
    volatile void *tlmm_va;
    volatile void *gicd_va;
    volatile void *i2c_va;
    GeniI2c        bus;
    PKINTERRUPT    irq_obj;
    KDPC           irq_dpc;

    HANDLE input_thread;
    KEVENT input_ev;
    PEX_TIMER timer;
    volatile ULONG jobs,probe_seq;
    ULONG wd_seq;
    volatile LONG gate;
    BOOLEAN initialized;
    uint64_t last_touch;
    uint8_t cmd[1+WN8030_COMMAND_BYTES];
    ULONG cmdlen;
    EX_RUNDOWN_REF work_rundown;
    volatile ULONG work_events;
    volatile ULONG pending_irqs;
    volatile LONG  started;

    volatile LONG  in_d3;
    volatile LONG  in_s0ix;
    volatile LONG  stopping;
    KEVENT         stop_ev;
    PVOID          keepalive_thread;
    PVOID          lpe_reg;
    volatile ULONG irq_count;
    volatile ULONG kbd_frames;
    volatile ULONG tp_frames;
    volatile ULONG dropped_no_irp;
    volatile ULONG keepalive_count;
    volatile ULONG unstuck_count;
    volatile ULONG recover_count;
    volatile ULONG stray_isr_count;
    volatile ULONG gic_heal_count;
    volatile uint32_t last_stray_pin;
    uint32_t       saved_gic_prio;
    ULONG          last_ka_irq_count;
    ULONG          ka_log_count;
    ULONG          unstuck_log_count;
    ULONG          consec_i2c_err;
    ULONG          i2c_err_logs;
    BOOLEAN        keyboard_attached;     /* Charging IPC state (identical to v2.5.4.0) */
    uint8_t        backlight_level;
    BOOLEAN        capslock_on;
    volatile LONG  lid_closed;
    volatile LONG  tablet_mode;
    volatile LONG  input_enabled;         /* Linux hid-nanosic-wn8030: !lid_closed && !tablet_mode */
    PCALLBACK_OBJECT hall_cb_obj;
    PVOID          hall_cb_reg;
    PCALLBACK_OBJECT kbd_pub_cb;          /* \\Callback\\WinShengKbdPlugin -> QcomAudio XM_BATT_KEYBOARD_PLUGIN */
    PCALLBACK_OBJECT kbd_req_cb;          /* \\Callback\\WinShengKbdReq resync query from QcomAudio */
    PVOID          kbd_req_reg;
    volatile uint8_t input_mode;          /* 0 = Mouse (0x1A), 3 = Windows PTP (0x19) */
    volatile uint8_t selective_reporting; /* bit 0 = surface, bit 1 = button */
    struct wn8030_pointer pointer;
    NtsState       smooth;
    NANOSIC_PTP_REPORT raw_sent;          /* Active tips and button accepted by HIDClass */
    NANOSIC_PTP_REPORT raw_retry;         /* Only contacts already seen by HIDClass */
    uint8_t        raw_up;
    LONGLONG       tp_switch_deadline;    /* 0 idle, >0 held timeout (QPC), -1 draining */
    BOOLEAN        tp_swapping;           /* Awaiting PTP and a read on the new PDO */
    ULONG          tp_gen;                /* Worker snapshot of active_hid_gen */
    ULONG          tp_seen;               /* Worker-owned binding generation */
    volatile LONG  tp_wait;               /* Set when HID read unavailable for TP delivery */
    uint8_t        tp_mode;
    uint8_t        tp_sel;
    uint8_t        tp_held;
    uint8_t        tp_block;
    uint8_t        mouse_up;
    uint8_t        mouse_buttons;
    LONGLONG       irq_qpc[64];           /* ISR QPC ring indexed by irq_count & 63 */
    ULONG          irq_next;              /* Next IRQ sequence consumed by worker */
    BOOLEAN        irq_uncertain;         /* Fallback to read-done QPC until drained */
    /* Xiaomi MiAuth offline authentication (WN8012 <-> QTEE devauth.mbn + UFS RPMB) */
    KEVENT         auth_wake_ev;
    PVOID          auth_thread;
    uint8_t        auth_uid[WN8030_AUTH_UID_BYTES];
    BOOLEAN        auth_uid_valid;
    uint8_t        auth_req_uid[WN8030_AUTH_UID_BYTES];
    uint8_t        auth_req_challenge[WN8030_AUTH_CHALLENGE_BYTES];
    uint8_t        auth_token[WN8030_AUTH_TOKEN_BYTES];
    volatile ULONG auth_req_gen;
    volatile LONG  auth_busy;
    volatile ULONG auth_token_ready;
    ULONG          auth_req_epoch;
    ULONG          auth_epoch;
    volatile ULONG auth_req_count;
    volatile ULONG auth_ok_count;
    volatile ULONG auth_err_count;
    ULONG auth_log_count;
} NANOSIC_EXT;

static void tp_wake(PVOID);

static int asleep(NANOSIC_EXT *e) { return RD(e->stopping) || RD(e->in_d3) || RD(e->in_s0ix); }

static void maint(NANOSIC_EXT *e, ULONG bits) {
    if (!RD(e->started)) return;
    ADD(e->jobs, bits);
    KeSetEvent(&e->bus_ev, 0, FALSE);
}

#ifndef NANOSIC_BRIDGE_HOST_TEST
static int claim(NANOSIC_EXT *e, LONG who) {
    LONG z = 0;
    return __atomic_compare_exchange_n(&e->gate, &z, who, FALSE, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE);
}

typedef struct _NANOSIC_PDO_EXT {
    ULONG        magic;
    ULONG        pdo_kind;
    NANOSIC_EXT *parent;
    ULONG        pdo_gen;
    BOOLEAN      present;
    BOOLEAN      reported_to_pnp;
    BOOLEAN      surprise_removed;
    BOOLEAN      force_recreate;
    BOOLEAN      tp_smooth_active; /* Immutable after publication */
} NANOSIC_PDO_EXT;

static inline BOOLEAN is_pdo(PDEVICE_OBJECT Dev) {
    return Dev && Dev->DeviceExtension && (*(const ULONG *)Dev->DeviceExtension == NANOSIC_MAGIC_PDO);
}

static inline NANOSIC_EXT *get_ext(PDEVICE_OBJECT Dev) {
    return (NANOSIC_EXT *)Dev->DeviceExtension;
}

static inline NANOSIC_PDO_EXT *get_pdo_ext(PDEVICE_OBJECT Dev) {
    return (NANOSIC_PDO_EXT *)Dev->DeviceExtension;
}

static volatile void *nanosic_map(uint64_t address, size_t size) {
    PHYSICAL_ADDRESS physical = { .QuadPart = (LONGLONG)address };
    return MmMapIoSpace(physical, size, MmNonCached);
}

static uint32_t nanosic_reg_read(void *ctx, uint32_t offset) {
    return mmio_read32(ctx, offset);
}

static void nanosic_reg_write(void *ctx, uint32_t offset, uint32_t value) {
    mmio_write32(ctx, offset, value);
}

static void nanosic_delay_us(unsigned us) {
    KeStallExecutionProcessor(us);
}

static void nanosic_ensure_bus_idle(NANOSIC_EXT *ext) {
    if (!ext || !ext->i2c_va) return;
    if (ext->bus.phase != GeniIdle || (mmio_read32(ext->i2c_va, GENI_STATUS) & GENI_M_CMD_ACTIVE)) {
        geni_i2c_recover(&ext->bus, nanosic_delay_us);
    }
}

static BOOLEAN nanosic_wait_transfer(GeniI2c *bus) {
    for (unsigned phase = 0; phase < 3; ++phase) {
        for (unsigned i = 0; i < (phase == 0 ? 10000U : 100U); ++i) {
            int result = geni_i2c_poll(bus);
            if (result != GeniPending) {
                if (result == GeniDone)
                    return TRUE;
                geni_i2c_recover(bus, nanosic_delay_us);
                return FALSE;
            }
            KeStallExecutionProcessor(5);
        }
        if (geni_i2c_timeout(bus) != GeniPending)
            break;
    }
    geni_i2c_recover(bus, nanosic_delay_us);
    return FALSE;
}

static BOOLEAN nanosic_write_buffer(NANOSIC_EXT *ext, const uint8_t *data, uint32_t length) {
    nanosic_ensure_bus_idle(ext);
    return geni_i2c_start_write_buffer(&ext->bus, data, length) == 0 && nanosic_wait_transfer(&ext->bus);
}

static BOOLEAN nanosic_rom_write(NANOSIC_EXT *ext, uint8_t value) {
    nanosic_ensure_bus_idle(ext);
    return geni_i2c_start_write(&ext->bus, WN8030_REG_WRITE, value) == 0 && nanosic_wait_transfer(&ext->bus);
}

static int nanosic_rom_query(NANOSIC_EXT *ext, uint8_t command) {
    if (!nanosic_rom_write(ext, command))
        return -1;
    nanosic_ensure_bus_idle(ext);
    if (geni_i2c_start_read(&ext->bus, WN8030_REG_WRITE) || !nanosic_wait_transfer(&ext->bus))
        return -1;
    return ext->bus.data;
}

static BOOLEAN nanosic_write_cmd(NANOSIC_EXT *ext, uint8_t command, uint8_t value) {
    uint8_t frame[1 + WN8030_COMMAND_BYTES];
    uint32_t size = wn8030_control(frame, command, &value, 1);
    return size ? nanosic_write_buffer(ext, frame, size) : FALSE;
}

static void nanosic_set_indicator_led(NANOSIC_EXT *ext, uint8_t state) {
    nanosic_write_cmd(ext, 0x2EU, state);
}

static void nanosic_set_backlight(NANOSIC_EXT *ext, uint8_t brightness) {
    if (brightness > 100U) brightness = 100U;
    nanosic_write_cmd(ext, 0x23U, brightness);
}

static void nanosic_set_touchpad(NANOSIC_EXT *ext, BOOLEAN enable) {
    nanosic_write_cmd(ext, 0x21U, enable ? 1U : 0U);
}
#endif

static ULONG nanosic_read_queue_count(NANOSIC_EXT *ext);

static BOOLEAN nanosic_complete_hid_report(NANOSIC_EXT *ext, const uint8_t *src, size_t len) {
    KIRQL irql;
    PIRP irp = NULL;
    BOOLEAN tp = (len > 0U) && (src[0] == REPORT_ID_TOUCHPAD || src[0] == REPORT_ID_MOUSE);
    IoAcquireCancelSpinLock(&irql);
    HID_READ_SLOT *slot = tp
        ? nanosic_touch_slot(&ext->binding, ext->tp_seen, ext->tp_gen, ext->tp_smooth_active)
        : ext->binding.active_hid_slot;
    if (slot && slot->Active && slot->Count > 0) {
        irp = slot->Irps[0];
        for (ULONG j = 1; j < slot->Count; ++j)
            slot->Irps[j - 1] = slot->Irps[j];
        slot->Count--;
        slot->Irps[slot->Count] = NULL;
        irp->CancelRoutine = NULL;
    }
    if (tp && !irp && slot) {
        __atomic_store_n(&ext->tp_wait, 1, __ATOMIC_SEQ_CST);
    }
    IoReleaseCancelSpinLock(irql);
    if (!irp) {
        __atomic_fetch_add(&ext->dropped_no_irp, 1U, __ATOMIC_RELAXED);
        return FALSE;
    }
    PIO_STACK_LOCATION sl = IoGetCurrentIrpStackLocation(irp);
    ULONG out_len = sl->Parameters.DeviceIoControl.OutputBufferLength;
    if (irp->UserBuffer && out_len >= len) {
        uint8_t *dst = (uint8_t *)irp->UserBuffer;
        for (size_t i = 0; i < len; i++) dst[i] = src[i];
        irp->IoStatus.Status = STATUS_SUCCESS;
        irp->IoStatus.Information = len;
    } else {
        irp->IoStatus.Status = STATUS_BUFFER_TOO_SMALL;
        irp->IoStatus.Information = 0;
    }
    BOOLEAN ok = (irp->IoStatus.Status == STATUS_SUCCESS);
    if (!ok && tp) {
        __atomic_store_n(&ext->tp_wait, 1, __ATOMIC_SEQ_CST);
    }
    IoCompleteRequest(irp, IO_NO_INCREMENT);
    if (!ok && tp && nanosic_read_queue_count(ext)) {
        __atomic_fetch_or(&ext->work_events, NANOSIC_EVENT_TOUCH, __ATOMIC_SEQ_CST);
    }
    return ok;
}

static ULONG nanosic_read_queue_count(NANOSIC_EXT *ext) {
    KIRQL irql;
    ULONG cnt = 0;
    IoAcquireCancelSpinLock(&irql);
    if (ext->binding.active_hid_slot)
        cnt = ext->binding.active_hid_slot->Count;
    IoReleaseCancelSpinLock(irql);
    return cnt;
}

#ifndef NANOSIC_BRIDGE_HOST_TEST
static VOID nanosic_clear_active_slot(NANOSIC_EXT *ext, ULONG gen) {
    KIRQL irql;
    IoAcquireCancelSpinLock(&irql);
    if (nanosic_unbind_slot(&ext->binding, gen, NULL))
        WR(ext->input_mode, PTP_INPUT_MODE_MOUSE);
    IoReleaseCancelSpinLock(irql);
    tp_wake(ext);
}

/* Called at PASSIVE_LEVEL by maintenance or the retiring PDO after deletion.
 * Never triggers 0xCA duplicate PDO: if an old NANO8030\HIDKBD\0 PDO is still
 * finishing IRP_MN_REMOVE_DEVICE, sets child_recreate_pending so the PDO's
 * IRP_MN_REMOVE_DEVICE immediately recreates it after IoDeleteDevice(). */
static VOID nanosic_bus_set_child(NANOSIC_EXT *ext, BOOLEAN online) {
    if (!ext || !ext->self_dev || !ext->pdo)
        return;

    if (online) {
        KIRQL irql = KeAcquireSpinLockRaiseToDpc(&ext->bus_lock);
        if (ext->child_deleting) {
            ext->child_recreate_pending = TRUE;
            KeReleaseSpinLock(&ext->bus_lock, irql);
            return;
        }
        if (ext->child_present) {
            ext->child_recreate_pending = FALSE;
            KeReleaseSpinLock(&ext->bus_lock, irql);
            return;
        }
        if (ext->child_pdo != NULL) {
            NANOSIC_PDO_EXT *pext = get_pdo_ext(ext->child_pdo);
            if (nanosic_can_reuse(pext->surprise_removed, pext->force_recreate,
                                  pext->tp_smooth_active, ext->tp_smooth_active)) {
                /* PnP hasn't torn down the old PDO yet — reuse it in-place cleanly */
                pext->present = TRUE;
                ext->child_present = TRUE;
                ext->child_recreate_pending = FALSE;
                KeReleaseSpinLock(&ext->bus_lock, irql);
                IoInvalidateDeviceRelations(ext->pdo, BusRelations);
#if NANOSIC_VERBOSE_LOG
                ws_log_write(L"\\??\\C:\\Users\\Public\\winsheng_kbd.log", "Bus: child PDO ONLINE (reused)\r\n");
#endif
                return;
            }
            /* Old PDO is mid-teardown; defer recreation until its IRP_MN_REMOVE_DEVICE finishes */
            ext->child_recreate_pending = TRUE;
            KeReleaseSpinLock(&ext->bus_lock, irql);
#if NANOSIC_VERBOSE_LOG
            ws_log_write(L"\\??\\C:\\Users\\Public\\winsheng_kbd.log", "Bus: child PDO recreate deferred until old remove\r\n");
#endif
            return;
        }
        KeReleaseSpinLock(&ext->bus_lock, irql);

        PDEVICE_OBJECT pdo = NULL;
        NTSTATUS st = IoCreateDevice(
            ext->self_dev->DriverObject,
            sizeof(NANOSIC_PDO_EXT),
            NULL,
            FILE_DEVICE_UNKNOWN,
            FILE_AUTOGENERATED_DEVICE_NAME | FILE_DEVICE_SECURE_OPEN,
            FALSE,
            &pdo);
        if (!NT_SUCCESS(st) || !pdo) {
            ws_log_write(L"\\??\\C:\\Users\\Public\\winsheng_kbd.log", "Bus: IoCreateDevice PDO FAIL\r\n");
            return;
        }
        NANOSIC_PDO_EXT *pext = get_pdo_ext(pdo);
        for (size_t i = 0; i < sizeof(*pext); i++) ((uint8_t *)pext)[i] = 0;
        pext->magic = NANOSIC_MAGIC_PDO;
        pext->pdo_kind = NANOSIC_PDO_KIND_HID;
        pext->parent = ext;
        pext->present = TRUE;
        pdo->Flags |= DO_POWER_PAGABLE;
        pdo->Flags &= ~DO_DEVICE_INITIALIZING;

        irql = KeAcquireSpinLockRaiseToDpc(&ext->bus_lock);
        /* PnP and maintenance can race to publish. Recheck physical presence
         * and the instance reservation after allocating outside the lock. */
        if (ext->child_pdo || ext->child_deleting || !RD(ext->started) ||
            !RD(ext->pogo_confirmed) || RD(ext->tablet_mode)) {
            KeReleaseSpinLock(&ext->bus_lock, irql);
            IoDeleteDevice(pdo);
            return;
        }
        ext->child_gen_seq++;
        if (ext->child_gen_seq == 0U) ext->child_gen_seq = 1U;
        pext->pdo_gen = ext->child_gen_seq;
        pext->tp_smooth_active = ext->tp_smooth_active;
        ext->child_pdo = pdo;
        ext->child_present = TRUE;
        ext->child_recreate_pending = FALSE;
        KeReleaseSpinLock(&ext->bus_lock, irql);

        IoInvalidateDeviceRelations(ext->pdo, BusRelations);
#if NANOSIC_VERBOSE_LOG
        ws_log_write(L"\\??\\C:\\Users\\Public\\winsheng_kbd.log", "Bus: child PDO ONLINE (NANO8030\\HIDKBD)\r\n");
#endif
    } else {
        PDEVICE_OBJECT unrep_pdo = NULL;
        ULONG old_gen = 0U;
        BOOLEAN changed = FALSE;

        KIRQL irql = KeAcquireSpinLockRaiseToDpc(&ext->bus_lock);
        ext->child_recreate_pending = FALSE;
        if (ext->child_present) {
            ext->child_present = FALSE;
            changed = TRUE;
            if (ext->child_pdo != NULL) {
                NANOSIC_PDO_EXT *pext = get_pdo_ext(ext->child_pdo);
                old_gen = pext->pdo_gen;
                WR(ext->skip_ptp_sync, pext->force_recreate);
                pext->present = FALSE;
                if (!pext->reported_to_pnp) {
                    /* PnP never saw this PDO, so delete it immediately */
                    unrep_pdo = ext->child_pdo;
                    ext->child_pdo = NULL;
                }
            }
        }
        KeReleaseSpinLock(&ext->bus_lock, irql);

        if (changed) {
            nanosic_clear_active_slot(ext, old_gen);
            if (unrep_pdo) {
                IoDeleteDevice(unrep_pdo);
            } else {
                IoInvalidateDeviceRelations(ext->pdo, BusRelations);
            }
#if NANOSIC_VERBOSE_LOG
            ws_log_write(L"\\??\\C:\\Users\\Public\\winsheng_kbd.log", "Bus: child PDO OFFLINE (tablet posture)\r\n");
#endif
        }
    }
}

/* A descriptor change does not represent a hinge or POGO transition.
 * Keep normal bus policy and the permanent slate PDO out of this path. */
static void nanosic_refresh_hid_child(NANOSIC_EXT *ext) {
    KIRQL irql = KeAcquireSpinLockRaiseToDpc(&ext->bus_lock);
    BOOLEAN cycle = ext->child_present && ext->child_pdo &&
                    get_pdo_ext(ext->child_pdo)->force_recreate;
    KeReleaseSpinLock(&ext->bus_lock, irql);

    if (!cycle) return;
    nanosic_bus_set_child(ext, FALSE);
    if (RD(ext->started) && RD(ext->pogo_confirmed) && !RD(ext->tablet_mode))
        nanosic_bus_set_child(ext, TRUE);
}

static void nanosic_append_str(char *dst, size_t *pos, size_t cap, const char *s);
static void nanosic_append_hex32(char *dst, size_t *pos, size_t cap, uint32_t v);

/* Registry declarations needed by the freestanding WDM build. */
#define SLATE_KEY_QUERY_VALUE               1U
#define SLATE_KEY_VALUE_PARTIAL_INFORMATION 2U
#define SLATE_REG_DWORD                     4U
#define SLATE_STATUS_OBJECT_NAME_NOT_FOUND  ((NTSTATUS)0xC0000034L)
DLLIMPORT NTSTATUS NTAPI ZwOpenKey(PHANDLE KeyHandle, ULONG DesiredAccess, POBJECT_ATTRIBUTES ObjectAttributes);
DLLIMPORT NTSTATUS NTAPI ZwQueryValueKey(HANDLE KeyHandle, PUNICODE_STRING ValueName, ULONG InformationClass,
                                         PVOID Information, ULONG Length, PULONG ResultLength);

static int8_t nanosic_read_slate_mode(void) {
    static const WCHAR key_path[] = L"\\Registry\\Machine\\System\\CurrentControlSet\\Control\\PriorityControl";
    static const WCHAR value_name[] = L"ConvertibleSlateMode";
    UNICODE_STRING key, value;
    OBJECT_ATTRIBUTES oa;
    HANDLE h = NULL;
    RtlInitUnicodeString(&key, key_path);
    InitializeObjectAttributes(&oa, &key, OBJ_CASE_INSENSITIVE | OBJ_KERNEL_HANDLE, NULL, NULL);
    if (!NT_SUCCESS(ZwOpenKey(&h, SLATE_KEY_QUERY_VALUE, &oa)))
        return -1;

    /* KEY_VALUE_PARTIAL_INFORMATION with room for exactly one DWORD. */
    struct { ULONG title_index, type, data_length, data; } info = {0};
    ULONG returned = 0;
    RtlInitUnicodeString(&value, value_name);
    NTSTATUS st = ZwQueryValueKey(h, &value, SLATE_KEY_VALUE_PARTIAL_INFORMATION,
                                  &info, sizeof(info), &returned);
    ZwClose(h);
    if (st == SLATE_STATUS_OBJECT_NAME_NOT_FOUND)
        return 0; /* msgpiowin32.sys loads in Slate (0) when no static value exists yet */
    if (!NT_SUCCESS(st) || returned < sizeof(info) || info.type != SLATE_REG_DWORD ||
        info.data_length != sizeof(info.data) || info.data > 1U)
        return -1;
    return (int8_t)info.data;
}

static const WCHAR kParametersKey[] = L"\\Registry\\Machine\\System\\CurrentControlSet\\Services\\NanosicKeyboard\\Parameters";
static const WCHAR kTouchpadSmooth[] = L"TouchpadSmooth";
#define NANOSIC_KEY_SET_VALUE 2U
DLLIMPORT NTSTATUS NTAPI ZwCreateKey(PHANDLE, ULONG, POBJECT_ATTRIBUTES, ULONG,
                                     PUNICODE_STRING, ULONG, PULONG);
DLLIMPORT NTSTATUS NTAPI ZwSetValueKey(HANDLE, PUNICODE_STRING, ULONG, ULONG, PVOID, ULONG);

static ULONG nanosic_read_parameter(const WCHAR *value_name) {
    UNICODE_STRING key, value;
    OBJECT_ATTRIBUTES oa;
    HANDLE h = NULL;
    RtlInitUnicodeString(&key, kParametersKey);
    InitializeObjectAttributes(&oa, &key, OBJ_CASE_INSENSITIVE | OBJ_KERNEL_HANDLE, NULL, NULL);
    if (!NT_SUCCESS(ZwOpenKey(&h, SLATE_KEY_QUERY_VALUE, &oa)))
        return 0;

    struct { ULONG title_index, type, data_length, data; } info = {0};
    ULONG returned = 0;
    RtlInitUnicodeString(&value, value_name);
    NTSTATUS st = ZwQueryValueKey(h, &value, SLATE_KEY_VALUE_PARTIAL_INFORMATION,
                                  &info, sizeof(info), &returned);
    ZwClose(h);
    if (!NT_SUCCESS(st) || returned < sizeof(info) || info.type != SLATE_REG_DWORD ||
        info.data_length != sizeof(info.data))
        return 0;
    return info.data;
}

static int8_t nanosic_read_slate_policy(void) {
    ULONG policy = nanosic_read_parameter(L"SlatePolicy");
    return policy <= 2U ? (int8_t)policy : 0;
}

/* Never perform registry I/O in a HID callback or on the RT input path. */
static void nanosic_save_touchpad_smooth(NANOSIC_EXT *ext) {
    UNICODE_STRING key, value;
    OBJECT_ATTRIBUTES oa;
    HANDLE h = NULL;
    ULONG enabled = RD(ext->tp_smooth_desired);
    RtlInitUnicodeString(&key, kParametersKey);
    InitializeObjectAttributes(&oa, &key, OBJ_CASE_INSENSITIVE | OBJ_KERNEL_HANDLE, NULL, NULL);
    NTSTATUS st = ZwCreateKey(&h, NANOSIC_KEY_SET_VALUE, &oa, 0, NULL, 0, NULL);
    if (NT_SUCCESS(st)) {
        RtlInitUnicodeString(&value, kTouchpadSmooth);
        st = ZwSetValueKey(h, &value, 0, SLATE_REG_DWORD, &enabled, sizeof(enabled));
        ZwClose(h);
    }
    if (!NT_SUCCESS(st))
        ws_log_write(L"\\??\\C:\\Users\\Public\\winsheng_kbd.log", "TouchpadSmooth: registry write failed\r\n");
}

/* PNP0C60 (msgpiowin32.sys) toggles on any 1-byte write. Always read Windows's live
 * ConvertibleSlateMode first (cheap registry query, zero file/PnP handles when already
 * in sync) and only open the PNP0C60 interface + send a single toggle when states differ. */
static VOID nanosic_sync_slate_mode(NANOSIC_EXT *ext) {
    if (!ext || !ext->slate_pdo || !__atomic_load_n(&ext->started, __ATOMIC_ACQUIRE))
        return;
    int8_t pol = nanosic_read_slate_policy();
    if (pol == 1) {
        ext->slate.desired = 1;
    } else if (pol == 2) {
        ext->slate.desired = 0;
    } else if (ext->slate.desired >= 0) {
        BOOLEAN hw_want = RD(ext->pogo_confirmed) &&
                          (__atomic_load_n(&ext->tablet_mode, __ATOMIC_ACQUIRE) == 0);
        ext->slate.desired = hw_want ? 1 : 0;
    }
    if (ext->slate.desired < 0)
        return;

    int8_t reported = nanosic_read_slate_mode();
    LONGLONG now = KeQueryPerformanceCounter(NULL).QuadPart;
    int act = nanosic_slate_decide(&ext->slate, reported, now, ext->qpc_freq);
    if (act != NANOSIC_SLATE_ACT_TOGGLE)
        return;

    PWCHAR sym_list = NULL;
    NTSTATUS st = IoGetDeviceInterfaces(kGuidLaptopSlateInterface, ext->slate_pdo, 0U, &sym_list);
    if (!NT_SUCCESS(st) || !sym_list)
        return;
    if (sym_list[0] == 0) {
        ExFreePoolWithTag(sym_list, 0U);
        return;
    }

    UNICODE_STRING u;
    OBJECT_ATTRIBUTES oa;
    IO_STATUS_BLOCK iosb = {0};
    HANDLE h = NULL;
    RtlInitUnicodeString(&u, sym_list);
    InitializeObjectAttributes(&oa, &u, OBJ_CASE_INSENSITIVE | OBJ_KERNEL_HANDLE, NULL, NULL);
    st = ZwCreateFile(&h, FILE_WRITE_DATA | SYNCHRONIZE, &oa, &iosb, NULL,
                      0U, 0U, FILE_OPEN, FILE_SYNCHRONOUS_IO_NONALERT, NULL, 0U);
    ExFreePoolWithTag(sym_list, 0U);
    if (!NT_SUCCESS(st) || !h)
        return;

    uint8_t toggle = 0U;
    st = ZwWriteFile(h, NULL, NULL, NULL, &iosb, &toggle, sizeof(toggle), NULL, NULL);
    ZwClose(h);
    if (NT_SUCCESS(st)) {
        nanosic_slate_on_toggle_sent(&ext->slate, now, ext->qpc_freq);
#if NANOSIC_VERBOSE_LOG
        ws_log_write(L"\\??\\C:\\Users\\Public\\winsheng_kbd.log",
                     ext->slate.desired ? "Slate: toggled to LAPTOP (1) via PNP0C60\r\n"
                                        : "Slate: toggled to TABLET/SLATE (0) via PNP0C60\r\n");
#endif
    } else {
        char line[96];
        size_t pos = 0;
        nanosic_append_str(line, &pos, sizeof(line), "Slate: ZwWriteFile FAIL st=");
        nanosic_append_hex32(line, &pos, sizeof(line), (uint32_t)st);
        nanosic_append_str(line, &pos, sizeof(line), "\r\n");
        line[pos] = 0;
        ws_log_write(L"\\??\\C:\\Users\\Public\\winsheng_kbd.log", line);
    }
}

/* Reconciles dynamic child HID PDO presence AND PNP0C60 Laptop/Slate posture
 * with (pogo_confirmed && !tablet_mode). 0 ms on attach/unfold; 300 ms debounce on detach/fold-back;
 * 1000 ms post-boot POGO confirm grace prevents spurious Laptop->Tablet->Laptop flashes at boot. */
static VOID nanosic_update_child_state(NANOSIC_EXT *ext) {
    if (!ext || !__atomic_load_n(&ext->started, __ATOMIC_ACQUIRE))
        return;

    BOOLEAN tab = (__atomic_load_n(&ext->tablet_mode, __ATOMIC_ACQUIRE) != 0);
    BOOLEAN lid = (__atomic_load_n(&ext->lid_closed, __ATOMIC_ACQUIRE) != 0);
    BOOLEAN want = RD(ext->pogo_confirmed) && !tab;
    if (want) {
        __atomic_store_n(&ext->bus_debounce_deadline, 0LL, __ATOMIC_RELEASE);
        __atomic_store_n(&ext->boot_grace_deadline, 0LL, __ATOMIC_RELEASE);

        nanosic_bus_set_child(ext, TRUE);
        ext->slate.desired = 1;
        nanosic_sync_slate_mode(ext);
    } else {

        KIRQL ck=KeAcquireSpinLockRaiseToDpc(&ext->bus_lock);
        BOOLEAN present=ext->child_present;
        KeReleaseSpinLock(&ext->bus_lock,ck);
        if(!present){
            __atomic_store_n(&ext->bus_debounce_deadline, 0LL, __ATOMIC_RELEASE);
            KIRQL irql = KeAcquireSpinLockRaiseToDpc(&ext->bus_lock);
            ext->child_recreate_pending = FALSE;
            KeReleaseSpinLock(&ext->bus_lock, irql);
            LONGLONG grace_dl = __atomic_load_n(&ext->boot_grace_deadline, __ATOMIC_ACQUIRE);
            if (!tab && !lid && grace_dl > 0LL && ext->qpc_freq > 0LL) {
                LONGLONG now = KeQueryPerformanceCounter(NULL).QuadPart;
                if (now < grace_dl) {
                    KeSetEvent(&ext->bus_ev, IO_NO_INCREMENT, FALSE);
                    return;
                }
            }
            __atomic_store_n(&ext->boot_grace_deadline, 0LL, __ATOMIC_RELEASE);
            ext->slate.desired = 0;
            nanosic_sync_slate_mode(ext);
            return;
        }
        LONGLONG now = KeQueryPerformanceCounter(NULL).QuadPart;
        LONGLONG deadline = __atomic_load_n(&ext->bus_debounce_deadline, __ATOMIC_ACQUIRE);
        if (ext->qpc_freq <= 0LL) {
            __atomic_store_n(&ext->bus_debounce_deadline, 0LL, __ATOMIC_RELEASE);
            __atomic_store_n(&ext->boot_grace_deadline, 0LL, __ATOMIC_RELEASE);
            nanosic_bus_set_child(ext, FALSE);
            ext->slate.desired = 0;
            nanosic_sync_slate_mode(ext);
        } else if (deadline == 0LL) {
            LONGLONG target = now + (ext->qpc_freq * NANOSIC_DETACH_DEBOUNCE_MS) / 1000LL;
            if (target <= 0LL) target = 1LL;
            __atomic_store_n(&ext->bus_debounce_deadline, target, __ATOMIC_RELEASE);
            KeSetEvent(&ext->bus_ev, IO_NO_INCREMENT, FALSE);
        } else if (now >= deadline) {
            __atomic_store_n(&ext->bus_debounce_deadline, 0LL, __ATOMIC_RELEASE);
            __atomic_store_n(&ext->boot_grace_deadline, 0LL, __ATOMIC_RELEASE);
            nanosic_bus_set_child(ext, FALSE);
            ext->slate.desired = 0;
            nanosic_sync_slate_mode(ext);
        }
    }
}

static void nanosic_append_str(char *dst, size_t *pos, size_t cap, const char *s) {
    while (*s && *pos + 1 < cap) dst[(*pos)++] = *s++;
}

static void tp_wake(PVOID ctx) {
    NANOSIC_EXT *e = (NANOSIC_EXT *)ctx;
    if (__atomic_load_n(&e->started, __ATOMIC_ACQUIRE) &&
        ExAcquireRundownProtection(&e->work_rundown)) {
        __atomic_fetch_or(&e->work_events, NANOSIC_EVENT_TOUCH, __ATOMIC_SEQ_CST);
        KeInsertQueueDpc(&e->irq_dpc, NULL, NULL);
        ExReleaseRundownProtection(&e->work_rundown);
    }
}
#endif

static void tp_ready(PVOID ctx) {
    NANOSIC_EXT *e = (NANOSIC_EXT *)ctx;
    if (__atomic_load_n(&e->tp_wait, __ATOMIC_SEQ_CST))
        tp_wake(ctx);
}

static uint64_t tp_time(NANOSIC_EXT *e, LONGLONG q) {
    uint64_t t = 0;
    (void)nts_clock(q, e->qpc_freq, &t);
    return t;
}

/* Both descriptors use the same report layout. Only movement and releases
 * of already visible contacts are safe to retain across a read outage. */
static BOOLEAN tp_new_press(const uint8_t *before, const uint8_t *after) {
    if (after[22] && !before[22]) return TRUE;
    for (unsigned i = 0; i < after[21]; ++i) {
        const uint8_t *finger = after + 1 + 6 * i;
        if ((finger[0] & 2U) && !nts_find(before, finger[1])) return TRUE;
    }
    return FALSE;
}

static BOOLEAN tp_send_raw(NANOSIC_EXT *e, const NANOSIC_PTP_REPORT *p) {
    if (!nanosic_complete_hid_report(e, (const uint8_t *)p, sizeof(*p))) return FALSE;
    e->raw_sent.contact_count = 0;
    for (uint8_t i = 0; i < p->contact_count; ++i)
        if (p->fingers[i].flags & 2U)
            e->raw_sent.fingers[e->raw_sent.contact_count++] = p->fingers[i];
    e->raw_sent.buttons = p->buttons;
    return TRUE;
}

/* Native v2.8.1 PTP conversion. Emit the hardware frame immediately, with
 * explicit lifts based on the last frame actually accepted by HIDClass. */
static void nanosic_emit_raw_ptp(NANOSIC_EXT *ext, const uint8_t tp[WN8030_TOUCHPAD_REPORT]) {
    uint8_t sel = ext->tp_sel;
    NANOSIC_PTP_REPORT ptp;
    for (size_t i = 0; i < sizeof(ptp); i++) ((uint8_t *)&ptp)[i] = 0;
    ptp.report_id = REPORT_ID_TOUCHPAD;
    ptp.scan_time = hid_scan_time_100us();
    ptp.buttons = (sel & 0x02U) ? ((tp[1] & 0x01U) ? 1U : 0U) : 0U;

    uint8_t active_n = 0;
    uint8_t out_n = 0;
    if (sel & 0x01U) {
        for (uint32_t f = 0; f < WN8030_TOUCHPAD_FINGERS && active_n < WN8030_TOUCHPAD_FINGERS; ++f) {
            const uint8_t *p = tp + 2U + 6U * f;
            if (!(p[0] & 0x01U))
                continue;
            uint16_t x = (uint16_t)((uint16_t)p[2] | ((uint16_t)p[3] << 8));
            uint16_t y_flip = (uint16_t)((uint16_t)p[4] | ((uint16_t)p[5] << 8));
            if (x > WN8030_TOUCHPAD_X_MAX) x = WN8030_TOUCHPAD_X_MAX;
            /* Restore top-left origin (0 at hinge/top, Y_MAX at user/bottom) for Windows PTP */
            uint16_t y = (y_flip <= WN8030_TOUCHPAD_Y_MAX) ? (uint16_t)(WN8030_TOUCHPAD_Y_MAX - y_flip) : 0U;
            ptp.fingers[out_n].flags = (uint8_t)(((p[0] & 0x04U) ? 0x01U : 0x00U) | 0x02U); /* Conf | Tip */
            ptp.fingers[out_n].contact_id = p[1];
            ptp.fingers[out_n].x = x;
            ptp.fingers[out_n].y = y;
            out_n++;
            active_n++;
        }
    }
    /* Append explicit lift-off (Confidence=1, Tip=0) for any previously active contact now gone */
    for (uint8_t p = 0; p < ext->raw_sent.contact_count && out_n < WN8030_TOUCHPAD_FINGERS; ++p) {
        uint8_t pid = ext->raw_sent.fingers[p].contact_id;
        BOOLEAN still_down = FALSE;
        for (uint8_t i = 0; i < active_n; ++i) {
            if (ptp.fingers[i].contact_id == pid) { still_down = TRUE; break; }
        }
        if (!still_down) {
            ptp.fingers[out_n] = ext->raw_sent.fingers[p];
            ptp.fingers[out_n].flags = 0x01U; /* Confidence=1, Tip=0 = clean lift */
            out_n++;
        }
    }

    if (out_n == 0 && ptp.buttons == ext->raw_sent.buttons)
        return;
    ptp.contact_count = out_n;
    /* If a partial lift/button-up is outstanding, don't overwrite it with
     * another press, even if the controller has reused the same ID. */
    BOOLEAN retry = ext->raw_retry.report_id != 0;
    if (!retry && tp_send_raw(ext, &ptp)) return;
    const NANOSIC_PTP_REPORT *prev = retry ? &ext->raw_retry : &ext->raw_sent;
    if (tp_new_press((const uint8_t *)prev, (const uint8_t *)&ptp)) {
        ext->raw_up = ext->raw_sent.contact_count || ext->raw_sent.buttons;
        ext->tp_block = ext->tp_held;
    } else if (!active_n && !ptp.buttons) {
        ext->raw_up = 1;
    } else {
        ext->raw_retry = ptp;
    }
}

static BOOLEAN tp_pending(const NANOSIC_EXT *e) {
    return e->mouse_up || e->raw_up || e->raw_retry.report_id || (e->tp_smooth_active && e->smooth.used);
}

static void tp_pump(NANOSIC_EXT *e) {
    static const uint8_t up[WN8030_POINTER_REPORT] = { REPORT_ID_MOUSE };
    while (tp_pending(e)) {
        if (e->mouse_up) {
            if (!nanosic_complete_hid_report(e, up, sizeof(up)))
                return;
            e->mouse_up = 0;
            e->mouse_buttons = 0;
        } else if (e->raw_retry.report_id) {
            if (!tp_send_raw(e, &e->raw_retry)) return;
            e->raw_retry.report_id = 0;
        } else if (e->raw_up) {
            static const uint8_t empty[WN8030_TOUCHPAD_REPORT] = { REPORT_ID_TOUCHPAD };
            e->raw_up = 0;
            nanosic_emit_raw_ptp(e, empty);
            if (e->raw_up) return;
        } else {
            const uint8_t *p = nts_front(&e->smooth);
            if (!nanosic_complete_hid_report(e, p, NTS_BYTES)) {
                /* A read can be cancelled after the readiness snapshot. Never
                 * retain a new press for delayed replay as a stationary tap. */
                const NtsState *s = &e->smooth;
                const uint8_t *prev = s->used == 1 ? s->sent : s->fifo[(s->head + s->used - 2) % NTS_CAP].b;
                if (tp_new_press(prev, nts_tail(s))) {
                    nts_release(&e->smooth, s->stamp);
                    e->tp_block = e->tp_held;
                }
                return;
            }
            nts_ack(&e->smooth);
        }
    }
    __atomic_store_n(&e->tp_wait, 0, __ATOMIC_SEQ_CST);
}

static void tp_end(NANOSIC_EXT *e) {
    if (e->tp_smooth_active) {
        nts_release(&e->smooth, tp_time(e, KeQueryPerformanceCounter(NULL).QuadPart));
    } else if (e->raw_sent.contact_count || e->raw_sent.buttons) {
        e->raw_up = 1;
    }
    if (e->mouse_buttons)
        e->mouse_up = 1;
    memset(&e->pointer, 0, sizeof(e->pointer));
    tp_pump(e);
}

static BOOLEAN tp_sync(NANOSIC_EXT *e) {
    KIRQL k;
    IoAcquireCancelSpinLock(&k);
    ULONG epoch = e->binding.tp_epoch;
    e->tp_gen = e->binding.active_hid_gen;
    uint8_t mode = __atomic_load_n(&e->input_mode, __ATOMIC_ACQUIRE);
    uint8_t sel = __atomic_load_n(&e->selective_reporting, __ATOMIC_ACQUIRE);
    HID_READ_SLOT *slot = nanosic_touch_slot(&e->binding, epoch, e->tp_gen, e->tp_smooth_active);
    BOOLEAN ready = slot && slot->Active && slot->Count;
    IoReleaseCancelSpinLock(k);

    if (epoch != e->tp_seen) {
        e->tp_seen = epoch;
        if (e->tp_smooth_active) nts_init(&e->smooth);
        e->raw_sent.contact_count = e->raw_sent.buttons = 0;
        e->raw_retry.report_id = e->raw_up = 0;
        WR(e->tp_wait, 0);
        memset(&e->pointer, 0, sizeof(e->pointer));
        if (!e->tp_swapping) e->tp_held = 0;
        e->tp_block = e->tp_held;
        e->mouse_up = 0;
        e->mouse_buttons = 0;
        e->tp_mode = mode;
        e->tp_sel = sel;
    }

    if (mode != e->tp_mode) {
        tp_end(e);
        e->tp_block = e->tp_held;
        e->tp_mode = mode;
    } else if (e->tp_smooth_active && mode == PTP_INPUT_MODE_PTP && (e->tp_sel & ~sel)) {
        uint8_t keep=sel;
        nts_barrier(&e->smooth, tp_time(e, KeQueryPerformanceCounter(NULL).QuadPart), keep);
    }

    e->tp_sel = sel;
    /* Check the previous physical sample. A first down arriving on an
     * already idle, ready pad belongs to the new stream. */
    if (e->tp_swapping && mode == PTP_INPUT_MODE_PTP && ready && !e->tp_held)
        e->tp_swapping = FALSE;
    return ready;
}

static void nanosic_emit_touchpad(NANOSIC_EXT *e, const uint8_t raw[WN8030_TOUCHPAD_REPORT], LONGLONG sample_qpc) {
    BOOLEAN ready = tp_sync(e);
    if (tp_pending(e)) tp_pump(e);
    __atomic_fetch_add(&e->tp_frames, 1U, __ATOMIC_RELAXED);

    BOOLEAN was_held = e->tp_held;
    e->tp_held = (uint8_t)((((raw[2] | raw[8] | raw[14]) & 1U) != 0U) || ((raw[1] & 3U) != 0U));
    e->last_touch=e->tp_held?tp_time(e,KeQueryPerformanceCounter(NULL).QuadPart):0;
    if (e->tp_swapping || e->tp_block || e->mouse_up || e->raw_up ||
        (!was_held && e->tp_held && (!ready || tp_pending(e)))) {
        e->tp_block = e->tp_held;
        return;
    }

    if (e->tp_mode == PTP_INPUT_MODE_PTP) {
        if (!e->tp_smooth_active) {
            uint8_t tp[WN8030_TOUCHPAD_REPORT];
            wn8030_touchpad_report(raw, tp);
            nanosic_emit_raw_ptp(e, tp);
            return;
        }
        wn8030_touchpad_census(&native_keyboard_census, raw);
        /* Promote lone unconfident contact (WN8030 init quirk) without stripping multi-finger tips */
        uint8_t cooked[WN8030_TOUCHPAD_REPORT];
        for (unsigned i = 0; i < WN8030_TOUCHPAD_REPORT; ++i)
            cooked[i] = raw[i];
        if (wn8030_keep_lone_contact) {
            unsigned touching = 0, idx = 0;
            for (unsigned f = 0; f < WN8030_TOUCHPAD_FINGERS; ++f) {
                if (cooked[2U + 6U * f] & 1U) {
                    ++touching;
                    idx = f;
                }
            }
            if (touching == 1U && !(cooked[2U + 6U * idx] & 4U))
                cooked[2U + 6U * idx] |= 4U;
        }
        /* A read may come back between coalesced samples, before a timer
         * tick has had a chance to publish the movement. */
        if (!ready) e->smooth.starved = 1;
        if (!e->tp_held && (e->smooth.starved || e->smooth.used)) nts_finish_motion(&e->smooth);
        (void)nts_push(&e->smooth, cooked, e->tp_sel, tp_time(e, sample_qpc));
        tp_pump(e);
    } else if (!e->tp_smooth_active || !e->smooth.used) {
        uint8_t tp[WN8030_TOUCHPAD_REPORT];
        uint8_t ptr[WN8030_POINTER_REPORT];
        wn8030_touchpad_report(raw, tp);
        struct wn8030_pointer next = e->pointer;
        unsigned n = wn8030_pointer_report(&next, tp, ptr);
        if (!n || nanosic_complete_hid_report(e, ptr, n)) {
            e->pointer = next;
            if (n)
                e->mouse_buttons = ptr[1];
        } else if (!ptr[1] && e->mouse_buttons) {
            e->mouse_up = 1;
            memset(&e->pointer, 0, sizeof(e->pointer));
            tp_pump(e);
        }
    }
}

static void nanosic_release_all_inputs(NANOSIC_EXT *ext) {
    uint8_t kbd_rel[WN8030_KEYBOARD_REPORT];
    uint8_t cons_rel[WN8030_CONSUMER_REPORT];
    uint8_t tp_rel[WN8030_TOUCHPAD_REPORT];
    wn8030_release_reports(kbd_rel, cons_rel, tp_rel);
    nanosic_complete_hid_report(ext, kbd_rel, sizeof(kbd_rel));
    nanosic_complete_hid_report(ext, cons_rel, sizeof(cons_rel));

    tp_end(ext);
    ext->tp_held = 0;
    ext->tp_block = 0;
}

#ifndef NANOSIC_BRIDGE_HOST_TEST
static void nanosic_apply_input_state(NANOSIC_EXT *ext) {
    BOOLEAN lid = (__atomic_load_n(&ext->lid_closed, __ATOMIC_ACQUIRE) != 0);
    BOOLEAN tab = (__atomic_load_n(&ext->tablet_mode, __ATOMIC_ACQUIRE) != 0);
    BOOLEAN enable = (!lid && !tab);
    BOOLEAN prev = (__atomic_load_n(&ext->input_enabled, __ATOMIC_ACQUIRE) != 0);

    if (enable != prev) {
        __atomic_store_n(&ext->input_enabled, enable ? 1 : 0, __ATOMIC_RELEASE);
        if (!enable)
            nanosic_release_all_inputs(ext);
    }
    if(RD(ext->started)){maint(ext,CFG|NANOSIC_EVENT_BUS);return;}
    nanosic_set_touchpad(ext, enable);
    if (enable) {
        nanosic_set_indicator_led(ext, __atomic_load_n(&ext->capslock_on, __ATOMIC_RELAXED) ? WN8030_LED_CAPS_ON : WN8030_LED_CAPS_OFF);
        nanosic_set_indicator_led(ext, WN8030_LED_MIC_OFF);
        nanosic_set_backlight(ext, __atomic_load_n(&ext->backlight_level, __ATOMIC_RELAXED));
    } else {
        nanosic_set_indicator_led(ext, WN8030_LED_CAPS_OFF);
        nanosic_set_indicator_led(ext, WN8030_LED_MIC_OFF);
        nanosic_set_backlight(ext, 0U);
    }
}

static void configure(NANOSIC_EXT *ext) {
    BOOLEAN enable = RD(ext->input_enabled) != 0;
    nanosic_set_touchpad(ext, enable);
    if (enable) {
        nanosic_set_indicator_led(ext, __atomic_load_n(&ext->capslock_on, __ATOMIC_RELAXED) ? WN8030_LED_CAPS_ON
                                                                                            : WN8030_LED_CAPS_OFF);
        nanosic_set_indicator_led(ext, WN8030_LED_MIC_OFF);
        nanosic_set_backlight(ext, __atomic_load_n(&ext->backlight_level, __ATOMIC_RELAXED));
    } else {
        nanosic_set_indicator_led(ext, WN8030_LED_CAPS_OFF);
        nanosic_set_indicator_led(ext, WN8030_LED_MIC_OFF);
        nanosic_set_backlight(ext, 0U);
    }
}

static VOID NanosicHallCallback(PVOID CallbackContext, PVOID Argument1, PVOID Argument2) {
    (void)Argument2;
    NANOSIC_EXT *ext = (NANOSIC_EXT *)CallbackContext;
    if (!ext || !__atomic_load_n(&ext->started, __ATOMIC_ACQUIRE))
        return;
    ULONG mask = (ULONG)(uintptr_t)Argument1;
    __atomic_store_n(&ext->lid_closed,  (mask & 1U) ? 1 : 0, __ATOMIC_RELEASE);
    __atomic_store_n(&ext->tablet_mode, (mask & 2U) ? 1 : 0, __ATOMIC_RELEASE);
    __atomic_fetch_or(&ext->work_events, NANOSIC_EVENT_HALL, __ATOMIC_RELEASE);
    KeInsertQueueDpc(&ext->irq_dpc, NULL, NULL);
}

static VOID nanosic_notify_kbd_plugin(NANOSIC_EXT *ext) {
    if (!ext || !ext->kbd_pub_cb) return;
    BOOLEAN att = RD(ext->keyboard_attached);
    ExNotifyCallback(ext->kbd_pub_cb, (PVOID)(uintptr_t)(att ? 1U : 0U), NULL);
}

static VOID NanosicKbdReqCb(PVOID CallbackContext, PVOID Argument1, PVOID Argument2) {
    (void)Argument1;
    (void)Argument2;
    NANOSIC_EXT *ext = (NANOSIC_EXT *)CallbackContext;
    if (!ext || !__atomic_load_n(&ext->started, __ATOMIC_ACQUIRE))
        return;
    nanosic_notify_kbd_plugin(ext);
}

static BOOLEAN nanosic_vote_qup2_clocks(NANOSIC_EXT *ext);
static BOOLEAN nanosic_init_i2c_regs(NANOSIC_EXT *ext);
static BOOLEAN nanosic_setup_rails(void);
static NTSTATUS nanosic_load_firmware(NANOSIC_EXT *ext);

static void nanosic_append_u32(char *dst, size_t *pos, size_t cap, uint32_t v) {
    char tmp[16];
    size_t n = 0;
    if (v == 0U) tmp[n++] = '0';
    else while (v > 0U && n < sizeof(tmp)) { tmp[n++] = (char)('0' + (v % 10U)); v /= 10U; }
    while (n > 0 && *pos + 1 < cap) dst[(*pos)++] = tmp[--n];
}

static void nanosic_append_hex32(char *dst, size_t *pos, size_t cap, uint32_t v) {
    static const char hex[] = "0123456789ABCDEF";
    nanosic_append_str(dst, pos, cap, "0x");
    for (int sh = 28; sh >= 0; sh -= 4) {
        if (*pos + 1 < cap) dst[(*pos)++] = hex[(v >> sh) & 0xFU];
    }
}

static void nanosic_log_state(NANOSIC_EXT *ext, const char *tag) {
    char line[320];
    size_t pos = 0;
    nanosic_append_str(line, &pos, sizeof(line), tag);
    nanosic_append_str(line, &pos, sizeof(line), ": irq=");
    nanosic_append_u32(line, &pos, sizeof(line), __atomic_load_n(&ext->irq_count, __ATOMIC_RELAXED));
    nanosic_append_str(line, &pos, sizeof(line), " kbd=");
    nanosic_append_u32(line, &pos, sizeof(line), __atomic_load_n(&ext->kbd_frames, __ATOMIC_RELAXED));
    nanosic_append_str(line, &pos, sizeof(line), " tp=");
    nanosic_append_u32(line, &pos, sizeof(line), __atomic_load_n(&ext->tp_frames, __ATOMIC_RELAXED));
    nanosic_append_str(line, &pos, sizeof(line), " ka=");
    nanosic_append_u32(line, &pos, sizeof(line), __atomic_load_n(&ext->keepalive_count, __ATOMIC_RELAXED));
    nanosic_append_str(line, &pos, sizeof(line), " fail=");
    nanosic_append_u32(line, &pos, sizeof(line), ext->bus.failed);
    nanosic_append_str(line, &pos, sizeof(line), " to=");
    nanosic_append_u32(line, &pos, sizeof(line), ext->bus.timeouts);
    nanosic_append_str(line, &pos, sizeof(line), " g62=");
    nanosic_append_u32(line, &pos, sizeof(line), ext->tlmm_va && sm8550_gpio_read(ext->tlmm_va, SHENG_GPIO_KBD_IRQ) ? 1U : 0U);
    nanosic_append_str(line, &pos, sizeof(line), " g56=");
    nanosic_append_u32(line, &pos, sizeof(line), ext->tlmm_va && sm8550_gpio_read(ext->tlmm_va, SHENG_GPIO_KBD_STATUS) ? 1U : 0U);
    nanosic_append_str(line, &pos, sizeof(line), " att=");
    nanosic_append_u32(line, &pos, sizeof(line), RD(ext->keyboard_attached) ? 1U : 0U);
    nanosic_append_str(line, &pos, sizeof(line), " pogo=");
    nanosic_append_u32(line, &pos, sizeof(line), RD(ext->pogo_confirmed) ? 1U : 0U);
    nanosic_append_str(line, &pos, sizeof(line), " ch=");
    nanosic_append_u32(line, &pos, sizeof(line), ext->child_present ? 1U : 0U);
    nanosic_append_str(line, &pos, sizeof(line), " en=");
    nanosic_append_u32(line, &pos, sizeof(line), __atomic_load_n(&ext->input_enabled, __ATOMIC_RELAXED) ? 1U : 0U);
    nanosic_append_str(line, &pos, sizeof(line), " sl=");
    nanosic_append_u32(line, &pos, sizeof(line), ext->slate.desired >= 0 ? (uint32_t)ext->slate.desired : 9U);
    nanosic_append_str(line, &pos, sizeof(line), "/");
    nanosic_append_u32(line, &pos, sizeof(line), ext->slate.synced >= 0 ? (uint32_t)ext->slate.synced : 9U);
    nanosic_append_str(line, &pos, sizeof(line), " d3=");
    nanosic_append_u32(line, &pos, sizeof(line), __atomic_load_n(&ext->in_d3, __ATOMIC_RELAXED) ? 1U : 0U);
    nanosic_append_str(line, &pos, sizeof(line), " rq=");
    nanosic_append_u32(line, &pos, sizeof(line), nanosic_read_queue_count(ext));
    nanosic_append_str(line, &pos, sizeof(line), " drop=");
    nanosic_append_u32(line, &pos, sizeof(line), __atomic_load_n(&ext->dropped_no_irp, __ATOMIC_RELAXED));
    nanosic_append_str(line, &pos, sizeof(line), " unst=");
    nanosic_append_u32(line, &pos, sizeof(line), __atomic_load_n(&ext->unstuck_count, __ATOMIC_RELAXED));
    nanosic_append_str(line, &pos, sizeof(line), " rec=");
    nanosic_append_u32(line, &pos, sizeof(line), __atomic_load_n(&ext->recover_count, __ATOMIC_RELAXED));
    nanosic_append_str(line, &pos, sizeof(line), " areq=");
    nanosic_append_u32(line, &pos, sizeof(line), __atomic_load_n(&ext->auth_req_count, __ATOMIC_RELAXED));
    nanosic_append_str(line, &pos, sizeof(line), " aok=");
    nanosic_append_u32(line, &pos, sizeof(line), __atomic_load_n(&ext->auth_ok_count, __ATOMIC_RELAXED));
    nanosic_append_str(line, &pos, sizeof(line), " aerr=");
    nanosic_append_u32(line, &pos, sizeof(line), __atomic_load_n(&ext->auth_err_count, __ATOMIC_RELAXED));
    if (ext->tlmm_va) {
        nanosic_append_str(line, &pos, sizeof(line), " icfg=");
        nanosic_append_hex32(line, &pos, sizeof(line), mmio_read32(ext->tlmm_va, TLMM_GPIO_INTR_CFG(SHENG_GPIO_KBD_IRQ)));
        nanosic_append_str(line, &pos, sizeof(line), " istat=");
        nanosic_append_u32(line, &pos, sizeof(line), sm8550_gpio_intr_pending(ext->tlmm_va, SHENG_GPIO_KBD_IRQ) ? 1U : 0U);
    }
    if (ext->gicd_va) {
        SM8550_GIC_SPI_INFO gi;
        (void)sm8550_gic_spi_info(ext->gicd_va, SM8550_GSIV_TLMM_SUMMARY, &gi);
        nanosic_append_str(line, &pos, sizeof(line), " gic=");
        nanosic_append_u32(line, &pos, sizeof(line), gi.en);
        nanosic_append_str(line, &pos, sizeof(line), "/");
        nanosic_append_u32(line, &pos, sizeof(line), gi.pend);
        nanosic_append_str(line, &pos, sizeof(line), "/");
        nanosic_append_u32(line, &pos, sizeof(line), gi.act);
        nanosic_append_str(line, &pos, sizeof(line), " pr=");
        nanosic_append_hex32(line, &pos, sizeof(line), gi.prio);
        nanosic_append_str(line, &pos, sizeof(line), " gr=");
        nanosic_append_u32(line, &pos, sizeof(line), gi.grp);
        nanosic_append_str(line, &pos, sizeof(line), " cf=");
        nanosic_append_u32(line, &pos, sizeof(line), gi.cfg);
        nanosic_append_str(line, &pos, sizeof(line), " rt=");
        nanosic_append_hex32(line, &pos, sizeof(line), (uint32_t)(gi.irouter & 0xFFFFFFFFULL));
        nanosic_append_str(line, &pos, sizeof(line), " gh=");
        nanosic_append_u32(line, &pos, sizeof(line), __atomic_load_n(&ext->gic_heal_count, __ATOMIC_RELAXED));
        nanosic_append_str(line, &pos, sizeof(line), " str=");
        nanosic_append_u32(line, &pos, sizeof(line), __atomic_load_n(&ext->stray_isr_count, __ATOMIC_RELAXED));
    }
    nanosic_append_str(line, &pos, sizeof(line), "\r\n");
    line[pos] = 0;
    ws_log_write(L"\\??\\C:\\Users\\Public\\winsheng_kbd.log", line);
}

static BOOLEAN nanosic_recover_mcu(NANOSIC_EXT *ext, const char *reason, BOOLEAN force_fw_reload) {
    nanosic_log_state(ext, reason);
    __atomic_fetch_add(&ext->recover_count, 1U, __ATOMIC_RELAXED);

    /* Step 1: Re-vote QUP2 SE1 GCC clocks, restore I2C pinctrl, abort/reset GENI SE1 */
    (void)nanosic_vote_qup2_clocks(ext);
    if (ext->tlmm_va) {
        sm8550_gpio_cfg(ext->tlmm_va, 60, 1, 0, TLMM_PULL_NONE, FALSE);
        sm8550_gpio_cfg(ext->tlmm_va, 61, 1, 0, TLMM_PULL_NONE, FALSE);
    }
    geni_i2c_recover(&ext->bus, nanosic_delay_us);
    (void)nanosic_init_i2c_regs(ext);

    if (!force_fw_reload && nanosic_write_cmd(ext, WN8030_CMD_KEYBOARD_POWER, 1U)) {
        ext->consec_i2c_err = 0U;
        if (ext->tlmm_va) {
            (void)sm8550_tlmm_mask_stray_irqs(ext->tlmm_va, NULL, NULL);
            sm8550_gpio_intr_arm(ext->tlmm_va, SHENG_GPIO_KBD_IRQ, 1, TRUE);
        }
        ws_log_write(L"\\??\\C:\\Users\\Public\\winsheng_kbd.log", "Recover: bus_ok\r\n");
        return TRUE;
    }

    /* Step 2: Mainline hid-nanosic-wn8030.c:1597-1603 full MCU reset + RAM firmware reload */
    nanosic_release_all_inputs(ext);
    ext->irq_uncertain = TRUE;
    ext->auth_uid_valid = FALSE;
    ext->auth_epoch++;
    if (!ext->auth_epoch) ext->auth_epoch = 1U;
    __atomic_fetch_and(&ext->jobs,~CMD,__ATOMIC_SEQ_CST);
    __atomic_store_n(&ext->auth_token_ready, 0U, __ATOMIC_RELEASE);
    if (ext->tlmm_va) {
        sm8550_gpio_intr_arm(ext->tlmm_va, SHENG_GPIO_KBD_IRQ, 1, FALSE);
        sm8550_gpio_write(ext->tlmm_va, SHENG_GPIO_KBD_RESET, FALSE);
        sm8550_gpio_write(ext->tlmm_va, SHENG_GPIO_KBD_SLEEP, FALSE);
    }
    (void)nanosic_setup_rails();
    NTSTATUS fw_st = nanosic_load_firmware(ext);
    if (NT_SUCCESS(fw_st)) {
        ext->consec_i2c_err = 0U;
        ws_sleep_ms(20);
        (void)nanosic_write_cmd(ext, WN8030_CMD_KEYBOARD_POWER, 1U);
        ws_sleep_ms(10);
        nanosic_apply_input_state(ext);
        if (ext->tlmm_va) {
            (void)sm8550_tlmm_mask_stray_irqs(ext->tlmm_va, NULL, NULL);
            sm8550_gpio_intr_arm(ext->tlmm_va, SHENG_GPIO_KBD_IRQ, 1, TRUE);
        }
        ws_log_write(L"\\??\\C:\\Users\\Public\\winsheng_kbd.log", "Recover: fw_reload_ok\r\n");
        return TRUE;
    }

    if (ext->tlmm_va) {
        sm8550_gpio_intr_arm(ext->tlmm_va, SHENG_GPIO_KBD_IRQ, 1, TRUE);
    }
    ws_log_write(L"\\??\\C:\\Users\\Public\\winsheng_kbd.log", "Recover: FAIL\r\n");
    return FALSE;
}

static int fast_read(NANOSIC_EXT *e, const uint8_t *reg, uint8_t *buf) {
    GeniI2c *g = &e->bus;
    if (g->phase != GeniIdle || (mmio_read32(e->i2c_va, GENI_STATUS) & GENI_M_CMD_ACTIVE) ||
        geni_i2c_start_read_buffer(g, reg, 1, buf, WN8030_FRAME_BYTES))
        return 0;
    for (unsigned i = 0; i < 800; i++) {
        int rc = geni_i2c_poll(g);
        if (rc != GeniPending) return rc == GeniDone;
        KeStallExecutionProcessor(5);
    }
    g->rx_buffer = NULL;
    g->tx_buffer = NULL;
    ++g->timeouts;
    return 0;
}
static BOOLEAN NanosicReadFrame(NANOSIC_EXT *ext, LONGLONG edge_qpc) {
    static const uint8_t reg = WN8030_REG_READ;
    uint8_t buf[WN8030_FRAME_BYTES];
    if (!edge_qpc)
        ext->irq_uncertain = TRUE;
    if(!fast_read(ext,&reg,buf)){
        ++ext->consec_i2c_err;
        maint(ext,FIX);
        return FALSE;
    }
    LONGLONG done = KeQueryPerformanceCounter(NULL).QuadPart;
    if (edge_qpc <= 0 || edge_qpc > done || (ext->qpc_freq > 0 && (done - edge_qpc) > (ext->qpc_freq / 20))) {
        edge_qpc = done;
    }
    ext->consec_i2c_err = 0U;
    if (buf[0] != 0x57U || buf[2] == 0)
        return FALSE;

    BOOLEAN enabled = (__atomic_load_n(&ext->input_enabled, __ATOMIC_ACQUIRE) != 0);
    if (ext->tlmm_va) {
        /* Symmetric Hall sync: both suppress on close/fold AND auto-recover on reopen if callback missed */
        BOOLEAN hw_lid = !sm8550_gpio_read(ext->tlmm_va, SHENG_GPIO_HALL_LID);
        BOOLEAN hw_tab = !sm8550_gpio_read(ext->tlmm_va, SHENG_GPIO_HALL_TABLET);
        BOOLEAN prev_lid = (__atomic_load_n(&ext->lid_closed, __ATOMIC_ACQUIRE) != 0);
        BOOLEAN prev_tab = (__atomic_load_n(&ext->tablet_mode, __ATOMIC_ACQUIRE) != 0);
        BOOLEAN hw_en = (!hw_lid && !hw_tab);
        if (hw_en != enabled || hw_lid != prev_lid || hw_tab != prev_tab) {
            __atomic_store_n(&ext->lid_closed, hw_lid ? 1 : 0, __ATOMIC_RELEASE);
            __atomic_store_n(&ext->tablet_mode, hw_tab ? 1 : 0, __ATOMIC_RELEASE);
            nanosic_apply_input_state(ext);
            enabled = hw_en;
        }
    }

    Wn8030Frame f;
    int kind = wn8030_parse(buf, &f);
    switch (kind) {
    case Wn8030Keyboard:
        if (!RD(ext->keyboard_attached)) {
            WR(ext->keyboard_attached,TRUE);
            maint(ext,PUB);
        }
        if (!RD(ext->pogo_confirmed)) {
            WR(ext->pogo_confirmed,TRUE);
            maint(ext,NANOSIC_EVENT_BUS);
        }
        __atomic_fetch_add(&ext->kbd_frames, 1U, __ATOMIC_RELAXED);
        if (enabled) (void)nanosic_complete_hid_report(ext, f.report, f.length);
        break;
    case Wn8030Consumer:
        if (!RD(ext->keyboard_attached)) {
            WR(ext->keyboard_attached,TRUE);
            maint(ext,PUB);
        }
        if (!RD(ext->pogo_confirmed)) {
            WR(ext->pogo_confirmed,TRUE);
            maint(ext,NANOSIC_EVENT_BUS);
        }
        __atomic_fetch_add(&ext->kbd_frames, 1U, __ATOMIC_RELAXED);
        if (enabled) (void)nanosic_complete_hid_report(ext, f.report, f.length);
        break;
    case Wn8030Touchpad:
        if (!RD(ext->keyboard_attached)) {
            WR(ext->keyboard_attached,TRUE);
            maint(ext,PUB);
        }
        if (!RD(ext->pogo_confirmed)) {
            WR(ext->pogo_confirmed,TRUE);
            maint(ext,NANOSIC_EVENT_BUS);
        }
        if (enabled) nanosic_emit_touchpad(ext, f.report, edge_qpc);
        break;
    case Wn8030Attach:
        /* POGO keyboard attach / detach notification from WN8012 */
        if (f.attached == 1) {
            WR(ext->keyboard_attached,TRUE);
            WR(ext->pogo_confirmed,TRUE);
            /* Match mainline hid-nanosic-wn8030.c:693: Caps LED state saved between reconnects by WN8030 */
            __atomic_store_n(&ext->capslock_on, FALSE, __ATOMIC_RELAXED);
            maint(ext,NANOSIC_EVENT_SYNC);
            nanosic_apply_input_state(ext);
            maint(ext,PUB);
        } else if (f.attached == 0) {
            WR(ext->pogo_confirmed,FALSE);
            if (RD(ext->keyboard_attached)) {
                WR(ext->keyboard_attached,FALSE);
                ext->auth_uid_valid = FALSE;
                __atomic_fetch_and(&ext->jobs,~CMD,__ATOMIC_SEQ_CST);
                ext->auth_epoch++;
                if (!ext->auth_epoch) ext->auth_epoch = 1U;
                __atomic_store_n(&ext->auth_token_ready, 0U, __ATOMIC_RELEASE);
                nanosic_release_all_inputs(ext);
                maint(ext,PUB);
            }
            maint(ext,NANOSIC_EVENT_BUS);
        }
        break;
    case Wn8030AuthRequest:
        if (!RD(ext->pogo_confirmed)) {
            WR(ext->pogo_confirmed,TRUE);
            maint(ext,NANOSIC_EVENT_BUS);
        }
        __atomic_fetch_add(&ext->auth_req_count, 1U, __ATOMIC_RELAXED);
        if ((f.auth_state == 0x00U || f.auth_state == 0x01U || f.auth_state == 0x64U) &&
            !__atomic_load_n(&ext->auth_busy, __ATOMIC_ACQUIRE)) {
            uint8_t out[1 + WN8030_COMMAND_BYTES];
            uint32_t n = wn8030_auth_init(out);
            if(n){memcpy(ext->cmd,out,n);ext->cmdlen=n;maint(ext,CMD);}
        }
        break;
    case Wn8030AuthInit:
        if (!RD(ext->pogo_confirmed)) {
            WR(ext->pogo_confirmed,TRUE);
            maint(ext,NANOSIC_EVENT_BUS);
        }
        if (f.auth_uid && !__atomic_load_n(&ext->auth_busy, __ATOMIC_ACQUIRE)) {
            static const uint8_t kKeyMeta[WN8030_AUTH_KEY_META_BYTES] = { 0x00, 0x00, 0x00, 0x02 };
            static const uint8_t kChallenge[WN8030_AUTH_CHALLENGE_BYTES] = {
                0x80, 0x3D, 0x84, 0x36, 0x29, 0x82, 0xDE, 0x6A,
                0x0E, 0x68, 0x1D, 0x3D, 0x6B, 0x32, 0xA5, 0xA6
            };
            memcpy(ext->auth_uid, f.auth_uid, WN8030_AUTH_UID_BYTES);
            ext->auth_uid_valid = TRUE;
            uint8_t out[1 + WN8030_COMMAND_BYTES];
            uint32_t n = wn8030_auth_s3t1(out, kKeyMeta, kChallenge);
            if(n){memcpy(ext->cmd,out,n);ext->cmdlen=n;maint(ext,CMD);}
        }
        break;
    case Wn8030AuthChallenge:
        if (ext->auth_uid_valid && f.auth_challenge && ext->auth_thread &&
            __atomic_exchange_n(&ext->auth_busy, 1, __ATOMIC_SEQ_CST) == 0) {
            memcpy(ext->auth_req_uid, ext->auth_uid, WN8030_AUTH_UID_BYTES);
            memcpy(ext->auth_req_challenge, f.auth_challenge, WN8030_AUTH_CHALLENGE_BYTES);
            ext->auth_req_epoch = ext->auth_epoch;
            __atomic_fetch_add(&ext->auth_req_gen, 1U, __ATOMIC_RELEASE);
            KeSetEvent(&ext->auth_wake_ev, IO_NO_INCREMENT, FALSE);
        }
        break;
    default:
        break;
    }
    return TRUE;
}


static BOOLEAN nanosic_ensure_irq_armed(NANOSIC_EXT *ext,ULONG seq,int verified){
    if (!ext->tlmm_va) return FALSE;
    BOOLEAN changed = FALSE;
    uint32_t icfg = mmio_read32(ext->tlmm_va, TLMM_GPIO_INTR_CFG(SHENG_GPIO_KBD_IRQ));
    if ((icfg & 0xFFU) != 0x77U) {
        (void)sm8550_tlmm_mask_stray_irqs(ext->tlmm_va, NULL, NULL);
        sm8550_gpio_intr_arm(ext->tlmm_va, SHENG_GPIO_KBD_IRQ, 1, TRUE);
        changed = TRUE;
    }
    if (ext->gicd_va && ext->irq_obj && !__atomic_load_n(&ext->in_s0ix, __ATOMIC_ACQUIRE)) {
        SM8550_GIC_SPI_INFO gi;
        if (sm8550_gic_spi_info(ext->gicd_va, SM8550_GSIV_TLMM_SUMMARY, &gi)) {
            if (ext->saved_gic_prio == 0U && gi.en == 1U && gi.prio > 0U && gi.prio < 0xF0U)
                ext->saved_gic_prio = gi.prio;
            BOOLEAN need_heal = (gi.en == 0U);
            /* GSIV 240 is shared with NovatekTouch (GPIO 25 @ 240 Hz) and Hall sensors!
             * Only treat (en=1, pend=1, act=0) as wedged when OUR OWN GPIO 62 is actually
             * latched pending before AND after 25 ms with zero keyboard ISR progress. */

            if(verified && gi.en && gi.pend && !gi.act &&
               sm8550_gpio_intr_pending(ext->tlmm_va,SHENG_GPIO_KBD_IRQ)) need_heal=TRUE;
            if(need_heal && !asleep(ext) && !RD(ext->pending_irqs) && RD(ext->irq_count)==seq){
                uint32_t spin = 0xFFFFFFFFU, scfg = 0U;
                uint32_t scnt = sm8550_tlmm_mask_stray_irqs(ext->tlmm_va, &spin, &scfg);
                if (scnt > 0U && spin < 211U)
                    __atomic_store_n(&ext->last_stray_pin, spin, __ATOMIC_RELAXED);
                sm8550_gpio_intr_clear(ext->tlmm_va, SHENG_GPIO_KBD_IRQ);
                sm8550_gic_spi_heal_stuck(ext->gicd_va, SM8550_GSIV_TLMM_SUMMARY, ext->saved_gic_prio);
                __atomic_fetch_add(&ext->gic_heal_count, 1U, __ATOMIC_RELAXED);

                return TRUE;
            }
        }
    }

    return changed;
}
#endif

static int busy(NANOSIC_EXT *e) {
    uint64_t t = tp_time(e, KeQueryPerformanceCounter(NULL).QuadPart);
    return RD(e->pending_irqs) || (e->last_touch && t - e->last_touch < 800);
}

/* A held pad gets 500 ms to lift. Read starvation has no timeout: the
 * old slot must accept the final lift/button-up before we retire it. */
static BOOLEAN tp_switch_ready(NANOSIC_EXT *e) {
    if (RD(e->tp_smooth_desired) == e->tp_smooth_active) {
        e->tp_switch_deadline = 0;
        return FALSE;
    }
    if (RD(e->pending_irqs) || (RD(e->jobs) & FIX)) return FALSE;
    if (!e->tp_held) {
        e->tp_switch_deadline = 0;
    } else if (e->tp_switch_deadline >= 0) {
        LONGLONG now = KeQueryPerformanceCounter(NULL).QuadPart;
        if (!e->tp_switch_deadline) e->tp_switch_deadline = now + e->qpc_freq / 2;
        if (now < e->tp_switch_deadline) return FALSE;
        e->tp_switch_deadline = -1;
    }
    if (tp_pending(e)) return FALSE;
    tp_end(e);
    e->tp_block = e->tp_held;
    return !tp_pending(e) && !RD(e->pending_irqs);
}

/* Only InputThread changes the timer, and only between waits. */
static void nanosic_switch_touch_mode(NANOSIC_EXT *e, LONGLONG *due) {
    BOOLEAN enabled = RD(e->tp_smooth_desired);
    if (enabled == e->tp_smooth_active) return;

    PEX_TIMER next = NULL;
    if (enabled) {
        next = ExAllocateTimer(NULL, NULL, EX_TIMER_HIGH_RESOLUTION);
        if (!next) {
            /* Keep the native PDO usable. Permit the next SET to retry. */
            BOOLEAN requested = TRUE;
            if (__atomic_compare_exchange_n(&e->tp_smooth_desired, &requested, FALSE, FALSE, __ATOMIC_SEQ_CST,
                                            __ATOMIC_ACQUIRE))
                maint(e, NANOSIC_EVENT_TP_SAVE);
            return;
        }
    }
    KIRQL bus = KeAcquireSpinLockRaiseToDpc(&e->bus_lock);
    KIRQL irql;
    IoAcquireCancelSpinLock(&irql);
    /* Timer allocation and HID completion can both race another IRQ/SET. */
    if (RD(e->pending_irqs) || RD(e->tp_smooth_desired) != enabled) {
        IoReleaseCancelSpinLock(irql);
        KeReleaseSpinLock(&e->bus_lock, bus);
        if (next) (void)ExDeleteTimer(next, TRUE, TRUE, NULL);
        return;
    }
    if (e->child_pdo) get_pdo_ext(e->child_pdo)->force_recreate = TRUE;
    nanosic_bind_slot(&e->binding, NULL, 0, FALSE);
    WR(e->input_mode, PTP_INPUT_MODE_MOUSE);
    e->tp_smooth_active = enabled;
    IoReleaseCancelSpinLock(irql);
    KeReleaseSpinLock(&e->bus_lock, bus);
    if (e->timer) {
        (void)ExCancelTimer(e->timer, NULL);
        (void)ExDeleteTimer(e->timer, TRUE, TRUE, NULL);
    }
    e->timer = next;
    *due = 0;
    e->last_touch = 0;
    e->tp_switch_deadline = 0;
    e->tp_swapping = TRUE;
    nts_init(&e->smooth);
    tp_sync(e);
    maint(e, NANOSIC_EVENT_TP_REFRESH);
}

static void input_pass(NANOSIC_EXT *ext, LONGLONG *due) {
    ULONG events = TAKE(ext->work_events);
    tp_sync(ext);
    if (events & NANOSIC_EVENT_RESUME) {
        if (ext->tlmm_va) {
            WR(ext->lid_closed, !sm8550_gpio_read(ext->tlmm_va, SHENG_GPIO_HALL_LID));
            WR(ext->tablet_mode, !sm8550_gpio_read(ext->tlmm_va, SHENG_GPIO_HALL_TABLET));
            events |= NANOSIC_EVENT_HALL;
        }
        nanosic_release_all_inputs(ext);
        ext->last_touch = 0;
        ext->irq_uncertain = TRUE;
        maint(ext, NANOSIC_EVENT_SYNC | RESET_SLATE | CFG);
    }
    if (events & NANOSIC_EVENT_HALL) nanosic_apply_input_state(ext);
    ULONG jobs = events & (NANOSIC_EVENT_BUS | NANOSIC_EVENT_SYNC | NANOSIC_EVENT_LED | NANOSIC_EVENT_BACKLIGHT |
                           NANOSIC_EVENT_AUTH_TOKEN);
    if (jobs) maint(ext, jobs);
    ULONG pending = TAKE(ext->pending_irqs);
    if (pending || ((events & PROBE) && RD(ext->probe_seq) == RD(ext->irq_count) && !busy(ext))) {
        /* Drain every coalesced rising-edge IRQ (capped at 2/pass; remainder stays queued) */
        ULONG to_read = pending;
        if (to_read > 2U) {
            __atomic_fetch_add(&ext->pending_irqs, to_read - 2U, __ATOMIC_SEQ_CST);
            to_read = 2U;
        }
        for (ULONG i = 0; i < to_read; ++i) {
            ULONG seq = ext->irq_next++;
            LONGLONG edge = __atomic_load_n(&ext->irq_qpc[seq & 63U], __ATOMIC_SEQ_CST);
            ULONG published = __atomic_load_n(&ext->irq_count, __ATOMIC_SEQ_CST);
            if (ext->irq_uncertain || (published - seq) > 64U) edge = 0;
            if (!NanosicReadFrame(ext, edge)) {
                ext->irq_uncertain = TRUE;
                if (to_read > i + 1U) __atomic_fetch_add(&ext->pending_irqs, to_read - i - 1U, __ATOMIC_SEQ_CST);
                break;
            }
        }
        if (!pending && (events & PROBE) && RD(ext->irq_count) == RD(ext->probe_seq) && !RD(ext->pending_irqs)) {
            (void)NanosicReadFrame(ext, 0);
        }
        /* If GPIO 62 is still held LOW by WN8030 waiting for host read, drain up to 2 extra frames */
        if (!(RD(ext->jobs) & FIX) && !RD(ext->pending_irqs) && ext->tlmm_va &&
            !sm8550_gpio_read(ext->tlmm_va, SHENG_GPIO_KBD_IRQ)) {
            KeStallExecutionProcessor(20);
            for (ULONG e = 0;
                 e < 1U && !RD(ext->pending_irqs) && !sm8550_gpio_read(ext->tlmm_va, SHENG_GPIO_KBD_IRQ); ++e) {
                if (!NanosicReadFrame(ext, 0)) break;
            }
        }
        /* Restore IRQ-to-frame timestamp confidence once queue is drained and GPIO 62 is idle high */
        if (__atomic_load_n(&ext->irq_count, __ATOMIC_SEQ_CST) == ext->irq_next && ext->tlmm_va &&
            sm8550_gpio_read(ext->tlmm_va, SHENG_GPIO_KBD_IRQ)) {
            ext->irq_uncertain = FALSE;
        }
    }

    if (tp_pending(ext) || RD(ext->tp_wait)) tp_pump(ext);
    /* Desired != active latches NANOSIC_EVENT_TP_MODE across capped IRQ
     * batches, the held-pad timeout and read-ready wakes without polling. */
    if (tp_switch_ready(ext)) nanosic_switch_touch_mode(ext, due);
}

static void tp_update_timer(NANOSIC_EXT *e, uint64_t before, LONGLONG *deadline, LONGLONG *remainder) {
    LONGLONG now = KeQueryPerformanceCounter(NULL).QuadPart;
    uint64_t t = tp_time(e, now);
    if (asleep(e) || !RD(e->input_enabled) || e->tp_mode != PTP_INPUT_MODE_PTP || e->tp_block ||
        !nts_live(&e->smooth, t)) {
        if (*deadline) (void)ExCancelTimer(e->timer, NULL);
        *deadline = 0;
        return;
    }
    LONGLONG due = *deadline, f = e->qpc_freq, rem = *remainder;
    if (e->smooth.sample != before && e->smooth.nh == 1) due = 0;
    if (!due) {
        due = now;
        rem = 0;
    } else if (now >= due && !RD(e->pending_irqs)) {
        nts_tick(&e->smooth, t);
        tp_pump(e);
    }
    now = KeQueryPerformanceCounter(NULL).QuadPart;
    if (now - due > f / 10) {
        due = now;
        rem = 0;
    }
    while (due <= now) {
        rem += f;
        due += rem / 288;
        rem %= 288;
    }
    LONGLONG ns = (due - now) * 10000000 / f;
    (void)ExSetTimer(e->timer, ns > 0 ? -ns : -1, 0, NULL);
    *deadline = due;
    *remainder = rem;
}

#ifndef NANOSIC_BRIDGE_HOST_TEST
static VOID NTAPI InputThread(PVOID arg) {
    NANOSIC_EXT *e = arg;
    (void)KeSetPriorityThread(KeGetCurrentThread(), LOW_REALTIME_PRIORITY);
    LONGLONG due = 0, rem = 0;
    unsigned batch = 0;
    for (;;) {
        PVOID wait[2] = {&e->input_ev, e->timer};
        LARGE_INTEGER timeout;
        PLARGE_INTEGER limit = NULL;
        if (e->tp_switch_deadline > 0 && !asleep(e)) {
            LONGLONG left = e->tp_switch_deadline - KeQueryPerformanceCounter(NULL).QuadPart;
            timeout.QuadPart = left > 0 ? -(left * 10000000 / e->qpc_freq) : -1;
            limit = &timeout;
        }
        (void)KeWaitForMultipleObjects(due ? 2 : 1, wait, WaitAny, Executive, KernelMode, FALSE, limit, NULL);
        if (RD(e->stopping)) break;
        if (!RD(e->started)) continue;
        if (asleep(e)) {
            if (due) (void)ExCancelTimer(e->timer, NULL);
            due = 0;
            if (claim(e, 1)) {
                if (e->smooth.n || e->smooth.button || e->raw_sent.contact_count || e->raw_sent.buttons ||
                    e->mouse_buttons)
                    tp_end(e);
                e->last_touch = 0;
                WR(e->gate, 0);
            }
            continue;
        }
        if (!claim(e, 1)) continue; /* maintenance always signals on unlock */
        if (RD(e->jobs) & FIX) {
            WR(e->gate, 0);
            KeSetEvent(&e->bus_ev, 0, FALSE);
            continue;
        }
        uint64_t before = e->smooth.sample;
        input_pass(e, &due);
        if (e->tp_smooth_active) tp_update_timer(e, before, &due, &rem);
        int idle = !busy(e);
        WR(e->gate, 0);
        if ((idle && RD(e->jobs)) || (RD(e->jobs) & FIX)) KeSetEvent(&e->bus_ev, 0, FALSE);
        if (RD(e->pending_irqs) || RD(e->work_events)) {
            if (e->tp_smooth_active && ++batch >= 4) {
                LARGE_INTEGER d;
                d.QuadPart = -10000;
                KeDelayExecutionThread(KernelMode, FALSE, &d);
                batch = 0;
            }
            KeSetEvent(&e->input_ev, 0, FALSE);
        } else
            batch = 0;
    }
    if (due) (void)ExCancelTimer(e->timer, NULL);
    PsTerminateSystemThread(STATUS_SUCCESS);
}

static void probe(NANOSIC_EXT *e, ULONG seq) {
    WR(e->probe_seq, seq);
    ADD(e->work_events, PROBE);
    KeSetEvent(&e->input_ev, 0, FALSE);
}

static void watchdog(NANOSIC_EXT *e) {
    ULONG seq = RD(e->irq_count), prev = e->wd_seq;
    e->wd_seq = seq;
    if (!e->tlmm_va || asleep(e)) return;
    BOOLEAN lid = !sm8550_gpio_read(e->tlmm_va, SHENG_GPIO_HALL_LID);
    BOOLEAN tab = !sm8550_gpio_read(e->tlmm_va, SHENG_GPIO_HALL_TABLET);
    if (lid != RD(e->lid_closed) || tab != RD(e->tablet_mode)) {
        WR(e->lid_closed, lid);
        WR(e->tablet_mode, tab);
        ADD(e->work_events, NANOSIC_EVENT_HALL);
        KeSetEvent(&e->input_ev, 0, FALSE);
    }
    if (prev != seq || RD(e->pending_irqs)) return;
    int low = !sm8550_gpio_read(e->tlmm_va, SHENG_GPIO_KBD_IRQ);
    int latched = sm8550_gpio_intr_pending(e->tlmm_va, SHENG_GPIO_KBD_IRQ);
    SM8550_GIC_SPI_INFO gi;
    int suspect = latched && e->gicd_va && sm8550_gic_spi_info(e->gicd_va, SM8550_GSIV_TLMM_SUMMARY, &gi) &&
                  gi.en && gi.pend && !gi.act;
    if (low || latched) ws_sleep_ms(25);
    if (asleep(e) || RD(e->irq_count) != seq || RD(e->pending_irqs)) return;
    low = low && !sm8550_gpio_read(e->tlmm_va, SHENG_GPIO_KBD_IRQ);
    latched = latched && sm8550_gpio_intr_pending(e->tlmm_va, SHENG_GPIO_KBD_IRQ);
    (void)nanosic_ensure_irq_armed(e, seq, suspect && latched);
    if ((low || latched) && !asleep(e) && RD(e->irq_count) == seq && !RD(e->pending_irqs)) {
        __atomic_fetch_add(&e->unstuck_count, 1, __ATOMIC_RELAXED);
        probe(e, seq);
    }
}

static void service(NANOSIC_EXT *ext, ULONG ev) {
    const ULONG meta = PUB | NANOSIC_EVENT_BUS | RESET_SLATE | NANOSIC_EVENT_WATCHDOG | NANOSIC_EVENT_TP_REFRESH |
                       NANOSIC_EVENT_TP_SAVE;
    ev |= __atomic_fetch_and(&ext->jobs, ~meta, __ATOMIC_SEQ_CST) & meta;
    if (ev & NANOSIC_EVENT_TP_REFRESH) nanosic_refresh_hid_child(ext);
    if (ev & NANOSIC_EVENT_TP_SAVE) nanosic_save_touchpad_smooth(ext);
    if (ev & RESET_SLATE) nanosic_slate_reset_for_resume(&ext->slate);
    if (ev & PUB) nanosic_notify_kbd_plugin(ext);
    if (ev & (NANOSIC_EVENT_WATCHDOG | RESET_SLATE)) watchdog(ext);
    if (ev & (NANOSIC_EVENT_BUS | NANOSIC_EVENT_WATCHDOG | RESET_SLATE)) nanosic_update_child_state(ext);
    if (ev & NANOSIC_EVENT_KEEPALIVE) ADD(ext->jobs, NANOSIC_EVENT_KEEPALIVE);
    if (asleep(ext) || !(RD(ext->jobs) & ~meta) || !claim(ext, 2)) return;
    if (!asleep(ext) && (!busy(ext) || (RD(ext->jobs) & FIX))) {
        ULONG todo = __atomic_fetch_and(&ext->jobs, meta, __ATOMIC_SEQ_CST) & ~meta;
        ULONG events = todo & (~todo + 1U);
        if (todo & FIX) events = FIX;
        ADD(ext->jobs, todo & ~events);
        if (events == FIX) {
            geni_i2c_recover(&ext->bus, nanosic_delay_us);
            ext->irq_uncertain = TRUE;
            if (ext->consec_i2c_err >= 3) {
                nanosic_release_all_inputs(ext);
                ext->last_touch = 0;
                (void)nanosic_recover_mcu(ext, "ReadRecover", FALSE);
            }
        } else if (busy(ext) || asleep(ext))
            ADD(ext->jobs, events);
        else if (events == CFG)
            configure(ext);
        else if (events == CMD) {
            if (!nanosic_write_buffer(ext, ext->cmd, ext->cmdlen))
                __atomic_fetch_add(&ext->auth_err_count, 1U, __ATOMIC_RELAXED);
        } else if (events == NANOSIC_EVENT_SYNC || events == NANOSIC_EVENT_KEEPALIVE) {
            ULONG seq = RD(ext->irq_count);
            if (events == NANOSIC_EVENT_SYNC || RD(ext->input_enabled)) {
                (void)nanosic_vote_qup2_clocks(ext);
                if (!nanosic_write_cmd(ext, WN8030_CMD_KEYBOARD_POWER, 1)) {
                    if (++ext->consec_i2c_err >= 3 || events == NANOSIC_EVENT_SYNC)
                        (void)nanosic_recover_mcu(ext, "PowerRecover", FALSE);
                } else {
                    ext->consec_i2c_err = 0;
                    if (events == NANOSIC_EVENT_KEEPALIVE)
                        __atomic_fetch_add(&ext->keepalive_count, 1U, __ATOMIC_RELAXED);
                    if (!sm8550_gpio_read(ext->tlmm_va, SHENG_GPIO_KBD_IRQ) ||
                        sm8550_gpio_intr_pending(ext->tlmm_va, SHENG_GPIO_KBD_IRQ) ||
                        (events == NANOSIC_EVENT_KEEPALIVE && seq == ext->last_ka_irq_count))
                        probe(ext, seq);
                    ext->last_ka_irq_count = seq;
                }
            }
        } else {
            if (events & NANOSIC_EVENT_AUTH_TOKEN) {
                ULONG ready_epoch = __atomic_exchange_n(&ext->auth_token_ready, 0U, __ATOMIC_SEQ_CST);
                if (ready_epoch && ready_epoch == ext->auth_epoch) {
                    uint8_t out[1 + WN8030_COMMAND_BYTES];
                    uint32_t n = wn8030_auth_s5t1(out, ext->auth_token);
                    BOOLEAN ok = n && nanosic_write_buffer(ext, out, n);
                    if (!ok) {
                        ws_log_write(L"\\??\\C:\\Users\\Public\\winsheng_kbd.log",
                                     "MiAuth: s5t1 token I2C FAIL\r\n");
                    }
                    if (ok) {
                        nanosic_apply_input_state(ext);
                    }
                }

                WR(ext->auth_busy, 0);
            }
            if ((events & NANOSIC_EVENT_LED) && __atomic_load_n(&ext->input_enabled, __ATOMIC_ACQUIRE))
                nanosic_set_indicator_led(ext, __atomic_load_n(&ext->capslock_on, __ATOMIC_RELAXED)
                                                   ? WN8030_LED_CAPS_ON
                                                   : WN8030_LED_CAPS_OFF);
            if ((events & NANOSIC_EVENT_BACKLIGHT) && __atomic_load_n(&ext->input_enabled, __ATOMIC_ACQUIRE))
                nanosic_set_backlight(ext, __atomic_load_n(&ext->backlight_level, __ATOMIC_RELAXED));
        }
    }
    WR(ext->gate, 0);
    KeSetEvent(&ext->input_ev, 0, FALSE);
}

static NTSTATUS spawn(NANOSIC_EXT *e, HANDLE *h, PKSTART_ROUTINE fn) {
    OBJECT_ATTRIBUTES oa;
    InitializeObjectAttributes(&oa, NULL, OBJ_KERNEL_HANDLE, NULL, NULL);
    return PsCreateSystemThread(h, SYNCHRONIZE, &oa, NULL, NULL, fn, e);
}

static void join_thread(HANDLE *h) {
    if (*h) {
        (void)ZwWaitForSingleObject(*h, FALSE, NULL);
        ZwClose(*h);
        *h = NULL;
    }
}

static VOID NTAPI NanosicAuthThread(PVOID Context) {
    NANOSIC_EXT *ext = (NANOSIC_EXT *)Context;
    ULONG seen = 0U;
    while (__atomic_load_n(&ext->stopping, __ATOMIC_ACQUIRE) == 0) {
        (void)KeWaitForSingleObject(&ext->auth_wake_ev, Executive, KernelMode, FALSE, NULL);
        if (__atomic_load_n(&ext->stopping, __ATOMIC_ACQUIRE) != 0)
            break;
        ULONG gen = __atomic_load_n(&ext->auth_req_gen, __ATOMIC_ACQUIRE);
        if (gen == seen)
            continue;
        seen = gen;

        uint8_t uid[WN8030_AUTH_UID_BYTES];
        uint8_t challenge[WN8030_AUTH_CHALLENGE_BYTES];
        uint8_t token[WN8030_AUTH_TOKEN_BYTES];
        memcpy(uid, ext->auth_req_uid, sizeof(uid));
        memcpy(challenge, ext->auth_req_challenge, sizeof(challenge));
        ULONG epoch = ext->auth_req_epoch;

        int rc = qcom_devauth_offline_token(uid, challenge, token);
        if (rc == 0 && __atomic_load_n(&ext->stopping, __ATOMIC_ACQUIRE) == 0) {
            memcpy(ext->auth_token, token, sizeof(token));
            __atomic_store_n(&ext->auth_token_ready, epoch, __ATOMIC_RELEASE);
            __atomic_fetch_add(&ext->auth_ok_count, 1U, __ATOMIC_RELAXED);
            __atomic_fetch_or(&ext->work_events, NANOSIC_EVENT_AUTH_TOKEN, __ATOMIC_SEQ_CST);
            KeInsertQueueDpc(&ext->irq_dpc, NULL, NULL);
            continue;
        } else if (rc != 0) {
            __atomic_fetch_add(&ext->auth_err_count, 1U, __ATOMIC_RELAXED);
        }
        __atomic_store_n(&ext->auth_busy, 0, __ATOMIC_RELEASE);
    }
    PsTerminateSystemThread(STATUS_SUCCESS);
}

static VOID NTAPI NanosicKeepaliveThread(PVOID Context) {
    NANOSIC_EXT *ext = (NANOSIC_EXT *)Context;
    PVOID objs[2] = { &ext->stop_ev, &ext->bus_ev };
    LONGLONG freq = ext->qpc_freq;
    LONGLONG wd_ticks = (freq > 0LL) ? (freq * 2LL) : 0LL;
    LONGLONG next_wd = (freq > 0LL) ? (KeQueryPerformanceCounter(NULL).QuadPart + wd_ticks) : 0LL;
    ULONG tick = 0U;

    while (__atomic_load_n(&ext->stopping, __ATOMIC_ACQUIRE) == 0) {
        BOOLEAN in_s0ix=asleep(ext);
        LONGLONG bus_dl_pre = __atomic_load_n(&ext->bus_debounce_deadline, __ATOMIC_ACQUIRE);
        LONGLONG grace_dl_pre = __atomic_load_n(&ext->boot_grace_deadline, __ATOMIC_ACQUIRE);
        LARGE_INTEGER timeout;
        LARGE_INTEGER *p_timeout = &timeout;
        if(in_s0ix){
            /* True 0 Hz idle during S0ix Modern Standby until LPE exit or hotplug wakes bus_ev */
            p_timeout = NULL;
        } else {
            LONGLONG wait_100ns = 20000000LL; /* 2,000 ms default watchdog tick */
            if (freq > 0LL) {
                LONGLONG now = KeQueryPerformanceCounter(NULL).QuadPart;
                LONGLONG rem_wd = next_wd - now;
                if (rem_wd < 0LL) rem_wd = 0LL;
                LONGLONG best = rem_wd;
                if (bus_dl_pre > 0LL) {
                    LONGLONG rem_bus = bus_dl_pre - now;
                    if (rem_bus < 0LL) rem_bus = 0LL;
                    if (rem_bus < best) best = rem_bus;
                }
                if (grace_dl_pre > 0LL) {
                    LONGLONG rem_grace = grace_dl_pre - now;
                    if (rem_grace < 0LL) rem_grace = 0LL;
                    if (rem_grace < best) best = rem_grace;
                }
                wait_100ns = (best * 10000000LL) / freq;
                if (wait_100ns < 10000LL) wait_100ns = 10000LL;         /* >= 1 ms */
                if (wait_100ns > 20000000LL) wait_100ns = 20000000LL;   /* <= 2,000 ms */
            }
            timeout.QuadPart = -wait_100ns;
        }
        NTSTATUS wt = KeWaitForMultipleObjects(2U, objs, WaitAny, Executive, KernelMode, FALSE, p_timeout, NULL);
        if (wt == STATUS_SUCCESS || __atomic_load_n(&ext->stopping, __ATOMIC_ACQUIRE) != 0)
            break;

        ULONG ev = 0U;
        LONGLONG now = (freq > 0LL) ? KeQueryPerformanceCounter(NULL).QuadPart : 0LL;
        LONGLONG bus_dl = __atomic_load_n(&ext->bus_debounce_deadline, __ATOMIC_ACQUIRE);
        if (bus_dl > 0LL && (freq <= 0LL || now >= bus_dl)) {
            ev |= NANOSIC_EVENT_BUS;
        }
        LONGLONG grace_dl = __atomic_load_n(&ext->boot_grace_deadline, __ATOMIC_ACQUIRE);
        if (grace_dl > 0LL && (freq <= 0LL || now >= grace_dl)) {
            ev |= NANOSIC_EVENT_BUS;
        }
        if (freq <= 0LL || now >= next_wd) {
            if (freq > 0LL)
                next_wd = now + wd_ticks;
            /* Only pause watchdog/keepalive during real system S0ix standby */
            if (__atomic_load_n(&ext->started, __ATOMIC_ACQUIRE) &&
                !__atomic_load_n(&ext->in_s0ix, __ATOMIC_ACQUIRE)) {
                tick++;
                ev |= NANOSIC_EVENT_WATCHDOG;
                if ((tick % 6U) == 0U)
                    ev |= NANOSIC_EVENT_KEEPALIVE;
            }
        }
        if(RD(ext->started)&&!asleep(ext)) service(ext,ev);
    }
    PsTerminateSystemThread(STATUS_SUCCESS);
}

static NTSTATUS NanosicDisplayStateCb(const void *SettingGuid, PVOID Value, ULONG ValueLength, PVOID Context) {
    (void)SettingGuid;
    NANOSIC_EXT *ext = (NANOSIC_EXT *)Context;
    if (!ext || !Value || ValueLength < sizeof(ULONG))
        return STATUS_SUCCESS;
    /* GUID_CONSOLE_DISPLAY_STATE: 0 = Off (all monitors off / Modern Standby), 1 = On, 2 = Dimmed */
    LONG entering = (*(const ULONG *)Value == 0U) ? 1L : 0L;
    LONG prev = __atomic_exchange_n(&ext->in_s0ix, entering, __ATOMIC_ACQ_REL);
    if (prev == entering)
        return STATUS_SUCCESS;

    if(RD(ext->started)){
        if(!entering) ADD(ext->work_events,NANOSIC_EVENT_RESUME);
        KeSetEvent(&ext->input_ev,0,FALSE);
        KeSetEvent(&ext->bus_ev,0,FALSE);
    }
    return STATUS_SUCCESS;
}

static VOID NanosicIrqDpc(PKDPC Dpc, PVOID DeferredContext, PVOID Arg1, PVOID Arg2) {
    (void)Dpc; (void)Arg1; (void)Arg2;
    NANOSIC_EXT *ext = (NANOSIC_EXT *)DeferredContext;
    if (!__atomic_load_n(&ext->started, __ATOMIC_ACQUIRE) ||
        !ExAcquireRundownProtection(&ext->work_rundown))
        return;
    KeSetEvent(&ext->input_ev,0,FALSE);
    ExReleaseRundownProtection(&ext->work_rundown);
}

static BOOLEAN NanosicIsr(PKINTERRUPT Interrupt, PVOID ServiceContext) {
    (void)Interrupt;
    PDEVICE_OBJECT dev = (PDEVICE_OBJECT)ServiceContext;
    NANOSIC_EXT *ext = get_ext(dev);
    if (!sm8550_gpio_intr_pending(ext->tlmm_va, SHENG_GPIO_KBD_IRQ)) {
        uint32_t pin = 0xFFFFFFFFU, cfg = 0U, cnt = 0U;
        if (sm8550_tlmm_isr_defend_stray(ext->tlmm_va, &pin, &cfg, &cnt)) {
            if (cnt > 0U) {
                __atomic_fetch_add(&ext->stray_isr_count, cnt, __ATOMIC_RELAXED);
                __atomic_store_n(&ext->last_stray_pin, pin, __ATOMIC_RELAXED);
            }
            return TRUE;
        }
        return FALSE;
    }
    sm8550_gpio_intr_clear(ext->tlmm_va, SHENG_GPIO_KBD_IRQ);
    ULONG seq = __atomic_fetch_add(&ext->irq_count, 1U, __ATOMIC_SEQ_CST);
    LONGLONG irq_time = KeQueryPerformanceCounter(NULL).QuadPart;
    __atomic_store_n(&ext->irq_qpc[seq & 63U], irq_time, __ATOMIC_SEQ_CST);
    __atomic_fetch_add(&ext->pending_irqs, 1U, __ATOMIC_SEQ_CST);
    KeInsertQueueDpc(&ext->irq_dpc, NULL, NULL);
    return TRUE;
}

/* ---- Bridge callbacks exposed to child NanosicKeyboardHid.sys ---- */
static VOID nanosic_bridge_attach_slot(PVOID ctx, ULONG pdo_gen, HID_READ_SLOT *slot) {
    NANOSIC_EXT *ext = (NANOSIC_EXT *)ctx;
    if (!ext || !slot) return;
    /* Lock order everywhere is bus -> cancel. A late START cannot revive a
     * retired slot, even if another mode change has restored its scale. */
    KIRQL bus = KeAcquireSpinLockRaiseToDpc(&ext->bus_lock);
    NANOSIC_PDO_EXT *pdo = ext->child_pdo ? get_pdo_ext(ext->child_pdo) : NULL;
    if (!pdo || !pdo->present || pdo_gen != pdo->pdo_gen || !RD(ext->started) ||
        !nanosic_can_reuse(pdo->surprise_removed, pdo->force_recreate,
                           pdo->tp_smooth_active, ext->tp_smooth_active)) {
        KeReleaseSpinLock(&ext->bus_lock, bus);
        return;
    }
    KIRQL irql;
    IoAcquireCancelSpinLock(&irql);
    nanosic_bind_slot(&ext->binding, slot, pdo_gen, pdo->tp_smooth_active);
    WR(ext->input_mode, PTP_INPUT_MODE_MOUSE);
    WR(ext->selective_reporting, 0x03U);
    IoReleaseCancelSpinLock(irql);
    KeReleaseSpinLock(&ext->bus_lock, bus);
    tp_wake(ext);
}

static VOID nanosic_bridge_detach_slot(PVOID ctx, ULONG pdo_gen, HID_READ_SLOT *slot) {
    NANOSIC_EXT *ext = (NANOSIC_EXT *)ctx;
    if (!ext) return;
    KIRQL irql;
    IoAcquireCancelSpinLock(&irql);
    if (nanosic_unbind_slot(&ext->binding, pdo_gen, slot))
        WR(ext->input_mode, PTP_INPUT_MODE_MOUSE);
    IoReleaseCancelSpinLock(irql);
    tp_wake(ext);
}

static NTSTATUS nanosic_bridge_set_capslock(PVOID ctx, BOOLEAN on) {
    NANOSIC_EXT *ext = (NANOSIC_EXT *)ctx;
    if (!ext || !__atomic_load_n(&ext->started, __ATOMIC_ACQUIRE) ||
        !ExAcquireRundownProtection(&ext->work_rundown))
        return STATUS_DEVICE_NOT_READY;
    __atomic_store_n(&ext->capslock_on, on, __ATOMIC_RELAXED);
    __atomic_fetch_or(&ext->work_events, NANOSIC_EVENT_LED, __ATOMIC_RELEASE);
    if (__atomic_load_n(&ext->started, __ATOMIC_ACQUIRE))
        KeInsertQueueDpc(&ext->irq_dpc, NULL, NULL);
    ExReleaseRundownProtection(&ext->work_rundown);
    return STATUS_SUCCESS;
}

static NTSTATUS nanosic_bridge_set_input_mode(PVOID ctx, uint8_t mode) {
    NANOSIC_EXT *ext = (NANOSIC_EXT *)ctx;
    if (!ext) return STATUS_DEVICE_NOT_READY;
    mode = (mode == PTP_INPUT_MODE_PTP) ? PTP_INPUT_MODE_PTP : PTP_INPUT_MODE_MOUSE;
    __atomic_store_n(&ext->input_mode, mode, __ATOMIC_RELEASE);

    tp_wake(ext);
    /* HIDClass selects PTP again on a fresh child. The hardware never
     * detached during a descriptor swap, so do not resend keyboard power. */
    if (mode == PTP_INPUT_MODE_PTP && !TAKE(ext->skip_ptp_sync) &&
        __atomic_load_n(&ext->started, __ATOMIC_ACQUIRE) &&
        !__atomic_load_n(&ext->in_s0ix, __ATOMIC_ACQUIRE) &&
        ExAcquireRundownProtection(&ext->work_rundown)) {
        __atomic_fetch_or(&ext->work_events, NANOSIC_EVENT_SYNC, __ATOMIC_RELEASE);
        KeInsertQueueDpc(&ext->irq_dpc, NULL, NULL);
        ExReleaseRundownProtection(&ext->work_rundown);
    }
    return STATUS_SUCCESS;
}

static uint8_t nanosic_bridge_get_input_mode(PVOID ctx) {
    NANOSIC_EXT *ext = (NANOSIC_EXT *)ctx;
    return ext ? __atomic_load_n(&ext->input_mode, __ATOMIC_ACQUIRE) : PTP_INPUT_MODE_MOUSE;
}

static NTSTATUS nanosic_bridge_set_selective(PVOID ctx, uint8_t flags) {
    NANOSIC_EXT *ext = (NANOSIC_EXT *)ctx;
    if (!ext) return STATUS_DEVICE_NOT_READY;
    __atomic_store_n(&ext->selective_reporting, (uint8_t)(flags & 0x03U), __ATOMIC_RELEASE);
    tp_wake(ext);
    return STATUS_SUCCESS;
}

static uint8_t nanosic_bridge_get_selective(PVOID ctx) {
    NANOSIC_EXT *ext = (NANOSIC_EXT *)ctx;
    return ext ? __atomic_load_n(&ext->selective_reporting, __ATOMIC_ACQUIRE) : 0x03U;
}

static NTSTATUS nanosic_bridge_set_backlight(PVOID ctx, uint8_t level) {
    NANOSIC_EXT *ext = (NANOSIC_EXT *)ctx;
    if (!ext || !__atomic_load_n(&ext->started, __ATOMIC_ACQUIRE) ||
        !ExAcquireRundownProtection(&ext->work_rundown))
        return STATUS_DEVICE_NOT_READY;
    if (level > WN8030_BACKLIGHT_MAX) level = WN8030_BACKLIGHT_MAX;
    __atomic_store_n(&ext->backlight_level, level, __ATOMIC_RELAXED);
    __atomic_fetch_or(&ext->work_events, NANOSIC_EVENT_BACKLIGHT, __ATOMIC_RELEASE);
    KeInsertQueueDpc(&ext->irq_dpc, NULL, NULL);
    ExReleaseRundownProtection(&ext->work_rundown);
    return STATUS_SUCCESS;
}

static NTSTATUS nanosic_bridge_get_backlight(PVOID ctx, uint8_t *level) {
    NANOSIC_EXT *ext = (NANOSIC_EXT *)ctx;
    if (!level) return STATUS_INVALID_PARAMETER;
    if (!ext || !__atomic_load_n(&ext->started, __ATOMIC_ACQUIRE))
        return STATUS_DEVICE_NOT_READY;
    uint8_t cur = __atomic_load_n(&ext->backlight_level, __ATOMIC_RELAXED);
    *level = cur > WN8030_BACKLIGHT_MAX ? WN8030_BACKLIGHT_MAX : cur;
    return STATUS_SUCCESS;
}

static NTSTATUS nanosic_bridge_set_tp_smooth(PVOID ctx, uint8_t enabled) {
    NANOSIC_EXT *ext = ctx;
    if (enabled > 1U) return STATUS_INVALID_PARAMETER;
    if (!ext || !RD(ext->started) || !ExAcquireRundownProtection(&ext->work_rundown))
        return STATUS_DEVICE_NOT_READY;
    if (nanosic_request_smooth(&ext->tp_smooth_desired, enabled)) {
        ADD(ext->work_events, NANOSIC_EVENT_TP_MODE);
        KeSetEvent(&ext->input_ev, 0, FALSE);
        ADD(ext->jobs, NANOSIC_EVENT_TP_SAVE);
        KeSetEvent(&ext->bus_ev, 0, FALSE);
    }
    ExReleaseRundownProtection(&ext->work_rundown);
    return STATUS_SUCCESS;
}

static NTSTATUS nanosic_bridge_get_tp_smooth(PVOID ctx, uint8_t *enabled) {
    NANOSIC_EXT *ext = ctx;
    if (!enabled) return STATUS_INVALID_PARAMETER;
    if (!ext || !RD(ext->started)) return STATUS_DEVICE_NOT_READY;
    *enabled = RD(ext->tp_smooth_desired);
    return STATUS_SUCCESS;
}

static NTSTATUS NanosicInternalIoctl(PDEVICE_OBJECT Dev, PIRP Irp) {
    if (!is_pdo(Dev)) {
        NANOSIC_EXT *ext = get_ext(Dev);
        IoSkipCurrentIrpStackLocation(Irp);
        return IoCallDriver(ext->lower_dev, Irp);
    }

    NANOSIC_PDO_EXT *pext = get_pdo_ext(Dev);
    PIO_STACK_LOCATION sl = IoGetCurrentIrpStackLocation(Irp);
    ULONG code = sl->Parameters.DeviceIoControl.IoControlCode;
    ULONG out_len = sl->Parameters.DeviceIoControl.OutputBufferLength;
    NTSTATUS st = STATUS_INVALID_DEVICE_REQUEST;
    ULONG_PTR info = 0;

    if (code == IOCTL_NANOSIC_BIND_CHILD && pext->pdo_kind == NANOSIC_PDO_KIND_HID) {
        PVOID buf = Irp->AssociatedIrp.SystemBuffer ? Irp->AssociatedIrp.SystemBuffer : Irp->UserBuffer;
        ULONG version = nanosic_bridge_version(out_len, pext->tp_smooth_active);
        NANOSIC_EXT *parent = pext->parent;
        BOOLEAN present = FALSE;
        if (parent) {
            KIRQL bus = KeAcquireSpinLockRaiseToDpc(&parent->bus_lock);
            present = parent->child_pdo == Dev && pext->present && !pext->force_recreate;
            KeReleaseSpinLock(&parent->bus_lock, bus);
        }
        if (!buf || out_len < NANOSIC_BRIDGE_V1_SIZE) {
            st = STATUS_BUFFER_TOO_SMALL;
        } else if (!version || !present || !RD(parent->started)) {
            st = STATUS_DEVICE_NOT_READY;
        } else {
            NANOSIC_HID_BRIDGE *b = (NANOSIC_HID_BRIDGE *)buf;
            info = version == NANOSIC_BRIDGE_VERSION_V1 ? NANOSIC_BRIDGE_V1_SIZE :
                   version == NANOSIC_BRIDGE_VERSION_V2 ? NANOSIC_BRIDGE_V2_SIZE :
                   version == NANOSIC_BRIDGE_VERSION_V3 ? NANOSIC_BRIDGE_V3_SIZE : sizeof(*b);
            memset(b, 0, info);
            b->magic = NANOSIC_BRIDGE_MAGIC;
            b->version = version;
            b->parent_ctx = pext->parent;
            b->pdo_gen = pext->pdo_gen;
            b->attach_slot = nanosic_bridge_attach_slot;
            b->detach_slot = nanosic_bridge_detach_slot;
            b->set_capslock = nanosic_bridge_set_capslock;
            b->set_input_mode = nanosic_bridge_set_input_mode;
            b->get_input_mode = nanosic_bridge_get_input_mode;
            b->set_selective = nanosic_bridge_set_selective;
            b->get_selective = nanosic_bridge_get_selective;
            b->set_backlight = nanosic_bridge_set_backlight;
            if (version >= NANOSIC_BRIDGE_VERSION_V2) b->get_backlight = nanosic_bridge_get_backlight;
            if (version >= NANOSIC_BRIDGE_VERSION_V3) b->read_ready = tp_ready;
            if (version == NANOSIC_BRIDGE_VERSION) {
                b->tp_smooth_active = pext->tp_smooth_active;
                b->set_tp_smooth = nanosic_bridge_set_tp_smooth;
                b->get_tp_smooth = nanosic_bridge_get_tp_smooth;
            }
            st = STATUS_SUCCESS;
        }
    }

    hid_complete_irp(Irp, st, info);
    return st;
}

static BOOLEAN nanosic_vote_rails(volatile void *rsc, const QcomRpmhResource rails[2]) {
    QcomRscLayout layout = qcom_rsc_layout(mmio_read32(rsc, 0));
    rsc = (volatile uint8_t *)rsc + NANOSIC_TCS_BASE;
    uint32_t base = NANOSIC_TCS_INDEX * layout.tcs_stride;
    uint32_t irq = 1U << NANOSIC_TCS_INDEX;
    const uint32_t voltage[] = { 1800, 3296 };
    for (unsigned rail = 0; rail < 2; ++rail) {
        if (!(mmio_read32(rsc, base + layout.status) & 1U) ||
            mmio_read32(rsc, base + layout.cmd_enable) != 0)
            return FALSE;

        uint32_t address[] = { rails[rail].address + 8U, rails[rail].address, rails[rail].address + 4U };
        uint32_t value[] = { 7, voltage[rail], 1 };
        uint32_t irq_enable = mmio_read32(rsc, 0);
        mmio_write32(rsc, 0, irq_enable | irq);
        QcomRpmhWrite writes[16];
        unsigned count = qcom_rpmh_active_request(&layout, NANOSIC_TCS_INDEX, address, value, 3, writes, 16);
        for (unsigned i = 0; i < count; ++i)
            mmio_write32(rsc, writes[i].offset, writes[i].value);

        BOOLEAN done = FALSE;
        for (unsigned attempt = 0; attempt < 25; ++attempt) {
            if ((mmio_read32(rsc, layout.irq_status) & irq) &&
                (mmio_read32(rsc, base + layout.status) & 1U)) {
                done = TRUE;
                break;
            }
            ws_sleep_ms(1);
        }
        if (!done) {
            mmio_write32(rsc, 0, (mmio_read32(rsc, 0) & ~irq) | (irq_enable & irq));
            return FALSE;
        }
        count = qcom_rpmh_finish(&layout, NANOSIC_TCS_INDEX, writes, 16);
        for (unsigned i = 0; i < count; ++i)
            mmio_write32(rsc, writes[i].offset, writes[i].value);
        mmio_write32(rsc, 0, (mmio_read32(rsc, 0) & ~irq) | (irq_enable & irq));
    }
    return TRUE;
}

static BOOLEAN nanosic_setup_rails(void) {
    volatile void *db = nanosic_map(NANOSIC_CMD_DB_BASE, NANOSIC_CMD_DB_SIZE);
    uint32_t *snapshot = ExAllocatePool2(POOL_FLAG_NON_PAGED, NANOSIC_CMD_DB_SIZE, NANOSIC_FIRMWARE_TAG);
    if (!db || !snapshot) {
        if (db) MmUnmapIoSpace((PVOID)db, NANOSIC_CMD_DB_SIZE);
        if (snapshot) ExFreePoolWithTag(snapshot, NANOSIC_FIRMWARE_TAG);
        return FALSE;
    }

    for (uint32_t i = 0; i < NANOSIC_CMD_DB_SIZE / sizeof(*snapshot); ++i)
        snapshot[i] = mmio_read32(db, i * sizeof(*snapshot));
    MmUnmapIoSpace((PVOID)db, NANOSIC_CMD_DB_SIZE);

    QcomRpmhResource rails[2];
    BOOLEAN found = qcom_cmd_db_find((const uint8_t *)snapshot, NANOSIC_CMD_DB_SIZE, "ldob12", &rails[0]) == 0
                 && qcom_cmd_db_find((const uint8_t *)snapshot, NANOSIC_CMD_DB_SIZE, "ldob13", &rails[1]) == 0;
    ExFreePoolWithTag(snapshot, NANOSIC_FIRMWARE_TAG);
    if (!found)
        return FALSE;

    volatile void *rsc = nanosic_map(SM8550_PA_APPS_RSC, NANOSIC_RSC_SIZE);
    if (!rsc)
        return FALSE;
    BOOLEAN ok = nanosic_vote_rails(rsc, rails);
    MmUnmapIoSpace((PVOID)rsc, NANOSIC_RSC_SIZE);
    return ok;
}

static BOOLEAN nanosic_vote_qup2_clocks(NANOSIC_EXT *ext) {
    static const uint32_t halts[] = {
        SM8550_GCC_QUP2_M_AHB_CBCR, SM8550_GCC_QUP2_S_AHB_CBCR,
        SM8550_GCC_QUP2_CORE_CBCR, SM8550_GCC_QUP2_CORE2X_CBCR, SM8550_GCC_QUP2_S1_CBCR
    };
    const uint32_t vote = SM8550_GCC_QUP2_M_AHB_BIT | SM8550_GCC_QUP2_S_AHB_BIT |
                          SM8550_GCC_QUP2_CORE_BIT | SM8550_GCC_QUP2_CORE_2X_BIT | SM8550_GCC_QUP2_S1_BIT;
    return ext && ext->gcc_va && geni_vote_clocks(ext->gcc_va, SM8550_GCC_VOTE_2, vote, halts, 5);
}

static BOOLEAN nanosic_init_i2c_regs(NANOSIC_EXT *ext) {
    if (!ext->i2c_va || ((mmio_read32(ext->i2c_va, GENI_FW_REVISION) >> 8) & 0xFFU) != GENI_PROTO_I2C)
        return FALSE;

    for (unsigned level = 0; level < TB_DFS_LEVELS; ++level) {
        uint32_t cfg = mmio_read32(ext->gcc_va, NANOSIC_QUP2_SE1_RCG + TB_RCG_PERF_CFG(level));
        uint32_t m = mmio_read32(ext->gcc_va, NANOSIC_QUP2_SE1_RCG + TB_RCG_PERF_M(level));
        uint32_t n = mmio_read32(ext->gcc_va, NANOSIC_QUP2_SE1_RCG + TB_RCG_PERF_N(level));
        if (tb_dfs_level_hz(cfg, m, n) != 19200000ULL)
            continue;
        mmio_write32(ext->i2c_va, 0x28, mmio_read32(ext->i2c_va, 0x28) | 0x7FU);
        mmio_write32(ext->i2c_va, 0xE30, mmio_read32(ext->i2c_va, 0xE30) | 0x0FU);
        mmio_write32(ext->i2c_va, 0x24, 0x7FU);
        mmio_write32(ext->i2c_va, 0x20, 1U);
        mmio_write32(ext->i2c_va, 0xE18, 0);
        mmio_write32(ext->i2c_va, 0x7C, level);
        /* Mainline i2c-qcom-geni.c exact 400.0 kHz Fast-Mode at 19.2 MHz (clk_div=2, t_high=5, t_low=12, t_cycle=24) */
        mmio_write32(ext->i2c_va, GENI_CLK_CFG, (2U << 4) | 1U);
        mmio_write32(ext->i2c_va, GENI_SCL_COUNTERS, (5U << 20) | (12U << 10) | 24U);
        break;
    }

    GeniIo io = { nanosic_reg_read, nanosic_reg_write, (void *)ext->i2c_va };
    uint32_t prev_done = ext->bus.done;
    uint32_t prev_failed = ext->bus.failed;
    uint32_t prev_timeouts = ext->bus.timeouts;
    if (geni_i2c_prepare(&ext->bus, &io, WN8030_ADDRESS, NULL) != 0)
        return FALSE;
    ext->bus.done = prev_done;
    ext->bus.failed = prev_failed;
    ext->bus.timeouts = prev_timeouts;
    return TRUE;
}

static BOOLEAN nanosic_setup_i2c(NANOSIC_EXT *ext) {
    ext->i2c_va = nanosic_map(SM8550_PA_QUP2_SE1_I2C, SM8550_QUP_SE_STRIDE);
    return nanosic_init_i2c_regs(ext);
}

static BOOLEAN nanosic_transfer_firmware(NANOSIC_EXT *ext, const uint8_t *image, uint32_t size) {
    uint32_t code_size;
    if (wn8030_image_check(image, size, &code_size))
        return FALSE;

    ws_sleep_ms(10);
    sm8550_gpio_write(ext->tlmm_va, SHENG_GPIO_KBD_RESET, TRUE);
    ws_sleep_ms(20);
    sm8550_gpio_write(ext->tlmm_va, SHENG_GPIO_KBD_SLEEP, TRUE);
    ws_sleep_ms(5);
    if (nanosic_rom_query(ext, WN8030_ROM_ID) != WN8030_BOOT_ID ||
        nanosic_rom_query(ext, WN8030_ROM_STATE) != Wn8030RomIdle)
        return FALSE;

    uint8_t command[1 + WN8030_DATA_COMMAND_BYTES];
    uint32_t length = wn8030_header_command(command, image, code_size);
    if (!nanosic_write_buffer(ext, command, length) || nanosic_rom_query(ext, WN8030_ROM_STATE) != Wn8030RomHeader)
        return FALSE;

    uint32_t next;
    for (uint32_t offset = 0; offset < code_size; offset = next) {
        length = wn8030_data_command(command, image, code_size, offset, &next);
        if (!length || !nanosic_write_buffer(ext, command, length))
            return FALSE;
    }
    if (!nanosic_rom_write(ext, WN8030_ROM_VERIFY))
        return FALSE;
    ws_sleep_ms(10);
    if (nanosic_rom_query(ext, WN8030_ROM_STATE) != Wn8030RomVerified || !nanosic_rom_write(ext, WN8030_ROM_BOOT))
        return FALSE;
    ws_sleep_ms(50);
    return TRUE;
}

static NTSTATUS nanosic_load_firmware(NANOSIC_EXT *ext) {
    static const WCHAR path[] = L"\\SystemRoot\\System32\\drivers\\MCU_Upgrade.bin";
    uint8_t *image;
    size_t size;
    NTSTATUS status = ws_read_file_alloc(path, NANOSIC_FIRMWARE_TAG, &image, &size);
    if (!NT_SUCCESS(status))
        return status;
    BOOLEAN ok = nanosic_transfer_firmware(ext, image, (uint32_t)size);
    ExFreePoolWithTag(image, NANOSIC_FIRMWARE_TAG);
    return ok ? STATUS_SUCCESS : STATUS_UNSUCCESSFUL;
}

static NTSTATUS NanosicStart(PDEVICE_OBJECT Dev, PDEVICE_OBJECT Pdo, NANOSIC_EXT *ext) {
    ext->gcc_va = nanosic_map(SM8550_PA_GCC, 0x60000U);
    ext->tlmm_va = nanosic_map(SM8550_PA_TLMM, SM8550_SZ_TLMM);
    ext->gicd_va = nanosic_map(SM8550_PA_GICD, SM8550_SZ_GICD);
    ext->last_stray_pin = 0xFFFFFFFFU;
    if (!ext->tlmm_va || !nanosic_vote_qup2_clocks(ext))
        return STATUS_DEVICE_NOT_READY;

    sm8550_gpio_intr_arm(ext->tlmm_va, SHENG_GPIO_KBD_IRQ, 1, FALSE);
    sm8550_gpio_write(ext->tlmm_va, SHENG_GPIO_KBD_RESET, FALSE);
    sm8550_gpio_write(ext->tlmm_va, SHENG_GPIO_KBD_SLEEP, FALSE);
    /* Match mainline sm8550-xiaomi-sheng.dts nanosic_mcu_default pinctrl (GPIO 62 bias-disable) */
    sm8550_gpio_cfg(ext->tlmm_va, SHENG_GPIO_KBD_STATUS, 0, 0, TLMM_PULL_NONE, FALSE);
    sm8550_gpio_cfg(ext->tlmm_va, SHENG_GPIO_KBD_RESET, 0, 0, TLMM_PULL_NONE, TRUE);
    sm8550_gpio_cfg(ext->tlmm_va, SHENG_GPIO_KBD_SLEEP, 0, 0, TLMM_PULL_DOWN, TRUE);
    sm8550_gpio_cfg(ext->tlmm_va, SHENG_GPIO_KBD_IRQ, 0, 0, TLMM_PULL_NONE, FALSE);
    sm8550_gpio_cfg(ext->tlmm_va, 60, 1, 0, TLMM_PULL_NONE, FALSE);
    sm8550_gpio_cfg(ext->tlmm_va, 61, 1, 0, TLMM_PULL_NONE, FALSE);
    if (!nanosic_setup_rails() || !nanosic_setup_i2c(ext)) {
        ws_log_write(L"\\??\\C:\\Users\\Public\\winsheng_kbd.log", "NanosicStart: FAIL rails/i2c\r\n");
        return STATUS_DEVICE_NOT_READY;
    }

    NTSTATUS status = nanosic_load_firmware(ext);
    if (!NT_SUCCESS(status)) {
        ws_log_write(L"\\??\\C:\\Users\\Public\\winsheng_kbd.log", "NanosicStart: FAIL load_firmware\r\n");
        return status;
    }
    /* Read initial Hall sensors (GPIO 171 lid, GPIO 172 tablet fold-back, active-low) and sync MCU */
    sm8550_gpio_cfg(ext->tlmm_va, SHENG_GPIO_HALL_LID, 0U, 0U, TLMM_PULL_UP, FALSE);
    sm8550_gpio_cfg(ext->tlmm_va, SHENG_GPIO_HALL_TABLET, 0U, 0U, TLMM_PULL_UP, FALSE);
    BOOLEAN init_lid = !sm8550_gpio_read(ext->tlmm_va, SHENG_GPIO_HALL_LID);
    BOOLEAN init_tab = !sm8550_gpio_read(ext->tlmm_va, SHENG_GPIO_HALL_TABLET);
    __atomic_store_n(&ext->lid_closed, init_lid ? 1 : 0, __ATOMIC_RELEASE);
    __atomic_store_n(&ext->tablet_mode, init_tab ? 1 : 0, __ATOMIC_RELEASE);
    __atomic_store_n(&ext->input_enabled, (!init_lid && !init_tab) ? 1 : 0, __ATOMIC_RELEASE);

    ws_sleep_ms(20);
    BOOLEAN pwr_ok = nanosic_write_cmd(ext, WN8030_CMD_KEYBOARD_POWER, 1U);
    ws_sleep_ms(10);
    nanosic_apply_input_state(ext);
    ws_log_write(L"\\??\\C:\\Users\\Public\\winsheng_kbd.log", "NanosicStart v2.8.3.0: OK BusFDO+DynHidPDO+NativePTP+OptIn288Hz0x20+OffPathWd+Backlight0x1F+PNP0C60SlateSelfHeal+BootGrace+KbdPluginIPC+MiAuth+safe_gic240\r\n");

    WR(ext->keyboard_attached,pwr_ok);
    WR(ext->pogo_confirmed,FALSE);
    nanosic_slate_init(&ext->slate);
    __atomic_store_n(&ext->bus_debounce_deadline, 0LL, __ATOMIC_RELEASE);
    {
        LARGE_INTEGER freq = {0};
        LARGE_INTEGER now = KeQueryPerformanceCounter(&freq);
        ext->qpc_freq = freq.QuadPart;
        uint64_t clock_test = 0;
        if (!nts_clock(now.QuadPart, ext->qpc_freq, &clock_test))
            return STATUS_DEVICE_NOT_READY;
        LONGLONG grace = 0LL;
        if (ext->qpc_freq > 0LL) {
            grace = now.QuadPart + (ext->qpc_freq * NANOSIC_SLATE_BOOT_GRACE_MS) / 1000LL;
            if (grace <= 0LL) grace = 1LL;
        }
        __atomic_store_n(&ext->boot_grace_deadline, grace, __ATOMIC_RELEASE);
    }
    ext->raw_sent.contact_count = ext->raw_sent.buttons = 0;
    ext->raw_retry.report_id = ext->raw_up = 0;
    ext->tp_switch_deadline = 0;
    ext->tp_swapping = FALSE;
    __atomic_store_n(&ext->tp_wait, 0, __ATOMIC_RELAXED);
    ext->tp_mode = PTP_INPUT_MODE_MOUSE;
    ext->tp_sel = 0x03U;
    ext->tp_held = 0;
    ext->tp_block = 0;
    ext->mouse_up = 0;
    ext->mouse_buttons = 0;
    ext->irq_next = __atomic_load_n(&ext->irq_count, __ATOMIC_SEQ_CST);
    ext->irq_uncertain = FALSE;
    ext->auth_epoch = 1U;
    ext->auth_uid_valid = FALSE;
    __atomic_store_n(&ext->auth_req_gen, 0U, __ATOMIC_RELAXED);
    __atomic_store_n(&ext->auth_busy, 0, __ATOMIC_RELAXED);
    __atomic_store_n(&ext->auth_token_ready, 0U, __ATOMIC_RELAXED);
    __atomic_store_n(&ext->input_mode, PTP_INPUT_MODE_MOUSE, __ATOMIC_RELAXED);
    __atomic_store_n(&ext->selective_reporting, 0x03U, __ATOMIC_RELAXED);
    __atomic_store_n(&ext->work_events, 0U, __ATOMIC_RELAXED);
    __atomic_store_n(&ext->pending_irqs, 0U, __ATOMIC_RELAXED);
    ExInitializeRundownProtection(&ext->work_rundown);
    KeInitializeDpc(&ext->irq_dpc, NanosicIrqDpc, ext);

    ext->initialized = TRUE;
    ext->jobs = ext->gate = ext->last_touch = ext->consec_i2c_err = 0;
    ext->wd_seq = ext->irq_next;
    KeInitializeEvent(&ext->input_ev, SynchronizationEvent, FALSE);
    __atomic_store_n(&ext->in_d3, 0, __ATOMIC_RELEASE);
    __atomic_store_n(&ext->in_s0ix, 0, __ATOMIC_RELEASE);
    __atomic_store_n(&ext->stopping, 0, __ATOMIC_RELEASE);
    KeInitializeEvent(&ext->stop_ev, NotificationEvent, FALSE);
    KeInitializeEvent(&ext->bus_ev, SynchronizationEvent, FALSE);
    KeInitializeEvent(&ext->auth_wake_ev, SynchronizationEvent, FALSE);

    WR(ext->skip_ptp_sync, FALSE);
    ext->tp_smooth_active = nanosic_read_parameter(kTouchpadSmooth) == 1U;
    if (ext->tp_smooth_active) {
        ext->timer = ExAllocateTimer(NULL, NULL, EX_TIMER_HIGH_RESOLUTION);
        if (!ext->timer)
            ext->tp_smooth_active = FALSE;
        else
            nts_init(&ext->smooth);
    }
    WR(ext->tp_smooth_desired, ext->tp_smooth_active);

    /* Subscribe to interrupt-driven Hall state notifications from WinQcomSensors (ZERO polling) */
    {
        static const WCHAR cb_name[] = L"\\Callback\\ShengHallState";
        UNICODE_STRING u;
        OBJECT_ATTRIBUTES oa;
        RtlInitUnicodeString(&u, cb_name);
        InitializeObjectAttributes(&oa, &u, OBJ_CASE_INSENSITIVE | OBJ_PERMANENT, NULL, NULL);
        if (NT_SUCCESS(ExCreateCallback(&ext->hall_cb_obj, &oa, TRUE, TRUE)) && ext->hall_cb_obj) {
            ext->hall_cb_reg = ExRegisterCallback(ext->hall_cb_obj, NanosicHallCallback, ext);
        }
    }

    /* Publish POGO keyboard attach/detach to QcomAudio -> ADSP XM_BATT_KEYBOARD_PLUGIN (0xe4) */
    {
        static const WCHAR pub_name[] = L"\\Callback\\WinShengKbdPlugin";
        static const WCHAR req_name[] = L"\\Callback\\WinShengKbdReq";
        UNICODE_STRING uPub, uReq;
        OBJECT_ATTRIBUTES oaPub, oaReq;
        RtlInitUnicodeString(&uPub, pub_name);
        InitializeObjectAttributes(&oaPub, &uPub, OBJ_CASE_INSENSITIVE | OBJ_PERMANENT, NULL, NULL);
        (void)ExCreateCallback(&ext->kbd_pub_cb, &oaPub, TRUE, TRUE);

        RtlInitUnicodeString(&uReq, req_name);
        InitializeObjectAttributes(&oaReq, &uReq, OBJ_CASE_INSENSITIVE | OBJ_PERMANENT, NULL, NULL);
        if (NT_SUCCESS(ExCreateCallback(&ext->kbd_req_cb, &oaReq, TRUE, TRUE)) && ext->kbd_req_cb) {
            ext->kbd_req_reg = ExRegisterCallback(ext->kbd_req_cb, NanosicKbdReqCb, ext);
        }
    }

    IO_CONNECT_INTERRUPT_PARAMETERS connection = {0};
    connection.Version = CONNECT_LINE_BASED;
    connection.LineBased.PhysicalDeviceObject = Pdo;
    connection.LineBased.InterruptObject = &ext->irq_obj;
    connection.LineBased.ServiceRoutine = NanosicIsr;
    connection.LineBased.ServiceContext = Dev;
    status = IoConnectInterruptEx(&connection);
    if (NT_SUCCESS(status)) {
        uint32_t stray_pin = 0xFFFFFFFFU, stray_cfg = 0U;
        uint32_t stray_cnt = sm8550_tlmm_mask_stray_irqs(ext->tlmm_va, &stray_pin, &stray_cfg);
#if NANOSIC_VERBOSE_LOG
        if (stray_cnt > 0U) {
            char line[96];
            size_t pos = 0;
            nanosic_append_str(line, &pos, sizeof(line), "TLMM: masked stray=");
            nanosic_append_u32(line, &pos, sizeof(line), stray_cnt);
            nanosic_append_str(line, &pos, sizeof(line), " first_pin=");
            nanosic_append_u32(line, &pos, sizeof(line), stray_pin);
            nanosic_append_str(line, &pos, sizeof(line), "\r\n");
            line[pos] = 0;
            ws_log_write(L"\\??\\C:\\Users\\Public\\winsheng_kbd.log", line);
        }
#else
        (void)stray_cnt; (void)stray_pin; (void)stray_cfg;
#endif

        /* Create permanent PNP0C60 child PDO for inbox msgpiowin32.sys (Laptop/Slate Indicator) */
        {
            PDEVICE_OBJECT spdo = NULL;
            if (NT_SUCCESS(IoCreateDevice(
                    Dev->DriverObject,
                    sizeof(NANOSIC_PDO_EXT),
                    NULL,
                    FILE_DEVICE_UNKNOWN,
                    FILE_AUTOGENERATED_DEVICE_NAME | FILE_DEVICE_SECURE_OPEN,
                    FALSE,
                    &spdo)) && spdo) {
                NANOSIC_PDO_EXT *sp = get_pdo_ext(spdo);
                for (size_t i = 0; i < sizeof(*sp); i++) ((uint8_t *)sp)[i] = 0;
                sp->magic = NANOSIC_MAGIC_PDO;
                sp->pdo_kind = NANOSIC_PDO_KIND_SLATE;
                sp->parent = ext;
                sp->present = TRUE;
                spdo->Flags |= DO_POWER_PAGABLE;
                spdo->Flags &= ~DO_DEVICE_INITIALIZING;

                KIRQL irql = KeAcquireSpinLockRaiseToDpc(&ext->bus_lock);
                ext->slate_pdo = spdo;
                KeReleaseSpinLock(&ext->bus_lock, irql);
                IoInvalidateDeviceRelations(ext->pdo, BusRelations);
#if NANOSIC_VERBOSE_LOG
                ws_log_write(L"\\??\\C:\\Users\\Public\\winsheng_kbd.log", "Bus: PNP0C60 Slate Indicator PDO ONLINE\r\n");
#endif
            }
        }

        status=spawn(ext,&ext->auth_thread,NanosicAuthThread);
        if(!NT_SUCCESS(status)) return status;
        status=spawn(ext,&ext->keepalive_thread,NanosicKeepaliveThread);
        if(!NT_SUCCESS(status)) return status;
        status=spawn(ext,&ext->input_thread,InputThread);
        if(!NT_SUCCESS(status)) return status;
        WR(ext->started,1);
        status=PoRegisterPowerSettingCallback(Dev,kGuidConsoleDisplayState,NanosicDisplayStateCb,ext,&ext->lpe_reg);
        if(!NT_SUCCESS(status)) return status;
        sm8550_gpio_intr_arm(ext->tlmm_va,SHENG_GPIO_KBD_IRQ,1,TRUE);
        maint(ext,PUB|NANOSIC_EVENT_BUS|NANOSIC_EVENT_SYNC);
        KeSetEvent(&ext->input_ev,0,FALSE);
    }
    return status;
}

static VOID NanosicStop(NANOSIC_EXT *ext, BOOLEAN delete_child_pdo) {
    __atomic_store_n(&ext->stopping, 1, __ATOMIC_RELEASE);
    __atomic_store_n(&ext->started, 0, __ATOMIC_RELEASE);
    __atomic_store_n(&ext->bus_debounce_deadline, 0LL, __ATOMIC_RELEASE);
    __atomic_store_n(&ext->boot_grace_deadline, 0LL, __ATOMIC_RELEASE);
    nanosic_clear_active_slot(ext, 0U);
    if (ext->kbd_req_reg) {
        ExUnregisterCallback(ext->kbd_req_reg);
        ext->kbd_req_reg = NULL;
    }
    if (ext->kbd_req_cb) {
        ObDereferenceObject(ext->kbd_req_cb);
        ext->kbd_req_cb = NULL;
    }

    if (ext->lpe_reg) {
        PoUnregisterPowerSettingCallback(ext->lpe_reg);
        ext->lpe_reg = NULL;
    }

    if(ext->initialized){
        KeSetEvent(&ext->stop_ev,0,FALSE);
        KeSetEvent(&ext->input_ev,0,FALSE);
        KeSetEvent(&ext->auth_wake_ev,0,FALSE);
        join_thread(&ext->input_thread);
        join_thread(&ext->keepalive_thread);
        join_thread(&ext->auth_thread);
        if(ext->timer){(void)ExDeleteTimer(ext->timer,TRUE,TRUE,NULL);ext->timer=NULL;}
    }
    if (ext->kbd_pub_cb) {
        ObDereferenceObject(ext->kbd_pub_cb);
        ext->kbd_pub_cb = NULL;
    }

    if (ext->hall_cb_reg) {
        ExUnregisterCallback(ext->hall_cb_reg);
        ext->hall_cb_reg = NULL;
    }
    if (ext->hall_cb_obj) {
        ObDereferenceObject(ext->hall_cb_obj);
        ext->hall_cb_obj = NULL;
    }
    if (ext->irq_obj) {
        sm8550_gpio_intr_arm(ext->tlmm_va, SHENG_GPIO_KBD_IRQ, 1, FALSE);
        IO_DISCONNECT_INTERRUPT_PARAMETERS connection = { CONNECT_LINE_BASED, { ext->irq_obj } };
        IoDisconnectInterruptEx(&connection);
        ext->irq_obj = NULL;
    }
    if(ext->initialized){
        ExWaitForRundownProtectionRelease(&ext->work_rundown);
        if (RD(ext->jobs) & NANOSIC_EVENT_TP_SAVE) nanosic_save_touchpad_smooth(ext);
        KeRemoveQueueDpc(&ext->irq_dpc);
        KeFlushQueuedDpcs();
        ext->initialized=FALSE;
    }
    /* Tear down child PDOs safely */
    {
        PDEVICE_OBJECT to_delete_hid = NULL;
        PDEVICE_OBJECT to_delete_slate = NULL;
        KIRQL irql = KeAcquireSpinLockRaiseToDpc(&ext->bus_lock);
        ext->child_present = FALSE;
        ext->child_recreate_pending = FALSE;
        if (ext->child_pdo) {
            NANOSIC_PDO_EXT *pext = get_pdo_ext(ext->child_pdo);
            pext->present = FALSE;
            if (delete_child_pdo || !pext->reported_to_pnp) {
                to_delete_hid = ext->child_pdo;
                ext->child_pdo = NULL;
            }
        }
        if (ext->slate_pdo) {
            NANOSIC_PDO_EXT *sp = get_pdo_ext(ext->slate_pdo);
            sp->present = FALSE;
            if (delete_child_pdo || !sp->reported_to_pnp) {
                to_delete_slate = ext->slate_pdo;
                ext->slate_pdo = NULL;
            }
        }
        KeReleaseSpinLock(&ext->bus_lock, irql);
        if (to_delete_hid)
            IoDeleteDevice(to_delete_hid);
        if (to_delete_slate)
            IoDeleteDevice(to_delete_slate);
    }
    if (ext->gicd_va) { MmUnmapIoSpace((PVOID)ext->gicd_va, SM8550_SZ_GICD); ext->gicd_va = NULL; }
    if (ext->tlmm_va) { MmUnmapIoSpace((PVOID)ext->tlmm_va, SM8550_SZ_TLMM); ext->tlmm_va = NULL; }
    if (ext->i2c_va)  { MmUnmapIoSpace((PVOID)ext->i2c_va, SM8550_QUP_SE_STRIDE); ext->i2c_va = NULL; }
    if (ext->gcc_va)  { MmUnmapIoSpace((PVOID)ext->gcc_va, 0x60000U); ext->gcc_va = NULL; }
}

static PWCHAR nanosic_alloc_wstr(const WCHAR *src, size_t count) {
    SIZE_T bytes = count * sizeof(WCHAR);
    PWCHAR dst = (PWCHAR)ExAllocatePool2(POOL_FLAG_NON_PAGED, bytes, NANOSIC_BUS_TAG);
    if (!dst) return NULL;
    for (size_t i = 0; i < count; ++i) dst[i] = src[i];
    return dst;
}

static NTSTATUS NanosicPdoPnp(PDEVICE_OBJECT Dev, PIRP Irp) {
    NANOSIC_PDO_EXT *pext = get_pdo_ext(Dev);
    PIO_STACK_LOCATION sl = IoGetCurrentIrpStackLocation(Irp);
    UCHAR minor = sl->MinorFunction;
    NTSTATUS st = Irp->IoStatus.Status;
    ULONG_PTR info = Irp->IoStatus.Information;

    switch (minor) {
    case IRP_MN_START_DEVICE:
    case IRP_MN_QUERY_STOP_DEVICE:
    case IRP_MN_CANCEL_STOP_DEVICE:
    case IRP_MN_STOP_DEVICE:
    case IRP_MN_QUERY_REMOVE_DEVICE:
    case IRP_MN_CANCEL_REMOVE_DEVICE:
        st = STATUS_SUCCESS;
        break;

    case IRP_MN_SURPRISE_REMOVAL:
        if (pext->parent) {
            KIRQL irql = KeAcquireSpinLockRaiseToDpc(&pext->parent->bus_lock);
            pext->surprise_removed = TRUE;
            KeReleaseSpinLock(&pext->parent->bus_lock, irql);
        }
        st = STATUS_SUCCESS;
        break;

    case IRP_MN_REMOVE_DEVICE: {
        BOOLEAN do_delete = FALSE;
        BOOLEAN deleting_hid = FALSE;
        NANOSIC_EXT *parent = pext->parent;
        if (parent) {
            KIRQL irql = KeAcquireSpinLockRaiseToDpc(&parent->bus_lock);
            do_delete = (!pext->present);
            if (do_delete && parent->child_pdo == Dev) {
                parent->child_pdo = NULL;
                deleting_hid = RD(parent->started) && ExAcquireRundownProtection(&parent->work_rundown);
                parent->child_deleting = deleting_hid;
            }
            if (do_delete && parent->slate_pdo == Dev) {
                parent->slate_pdo = NULL;
            }
            KeReleaseSpinLock(&parent->bus_lock, irql);
        } else {
            do_delete = TRUE;
        }
        hid_complete_irp(Irp, STATUS_SUCCESS, 0);
        if (do_delete) {
            IoDeleteDevice(Dev);
            if (deleting_hid) {
                KIRQL irql = KeAcquireSpinLockRaiseToDpc(&parent->bus_lock);
                parent->child_deleting = FALSE;
                BOOLEAN pending = parent->child_recreate_pending;
                KeReleaseSpinLock(&parent->bus_lock, irql);
                if (pending && RD(parent->started) && RD(parent->pogo_confirmed) && !RD(parent->tablet_mode))
                    nanosic_bus_set_child(parent, TRUE);
                ExReleaseRundownProtection(&parent->work_rundown);
            }
        }
        return STATUS_SUCCESS;
    }

    case IRP_MN_QUERY_CAPABILITIES: {
        PDEVICE_CAPABILITIES caps = (PDEVICE_CAPABILITIES)sl->Parameters.Others.Argument1;
        if (caps && caps->Version == 1U && caps->Size >= sizeof(DEVICE_CAPABILITIES)) {
            caps->Removable = (pext->pdo_kind == NANOSIC_PDO_KIND_HID) ? 1U : 0U;
            caps->UniqueID = 1U;
            caps->SilentInstall = 1U;
            caps->SurpriseRemovalOK = 1U;
            caps->RawDeviceOK = 0U;
            caps->Address = (pext->pdo_kind == NANOSIC_PDO_KIND_SLATE) ? 1U : 0U;
            caps->UINumber = 0U;
            caps->DeviceState[PowerSystemWorking] = PowerDeviceD0;
            for (ULONG i = PowerSystemSleeping1; i <= PowerSystemShutdown; ++i)
                caps->DeviceState[i] = PowerDeviceD3;
            caps->SystemWake = PowerSystemUnspecified;
            caps->DeviceWake = PowerDeviceUnspecified;
        }
        st = STATUS_SUCCESS;
        break;
    }

    case IRP_MN_QUERY_DEVICE_RELATIONS: {
        ULONG rel_type = (ULONG)(uintptr_t)sl->Parameters.Others.Argument1;
        if (rel_type == TargetDeviceRelation) {
            PDEVICE_RELATIONS rel = (PDEVICE_RELATIONS)ExAllocatePool2(
                POOL_FLAG_NON_PAGED, sizeof(DEVICE_RELATIONS), NANOSIC_BUS_TAG);
            if (!rel) {
                st = STATUS_INSUFFICIENT_RESOURCES;
                info = 0;
            } else {
                rel->Count = 1U;
                rel->Objects[0] = Dev;
                ObfReferenceObject(Dev);
                st = STATUS_SUCCESS;
                info = (ULONG_PTR)rel;
            }
        }
        break;
    }

    case IRP_MN_QUERY_ID: {
        ULONG id_type = (ULONG)(uintptr_t)sl->Parameters.Others.Argument1;
        if (pext->pdo_kind == NANOSIC_PDO_KIND_SLATE) {
            if (id_type == BusQueryDeviceID) {
                static const WCHAR kDevId[] = L"NANO8030\\SLATE";
                PWCHAR s = nanosic_alloc_wstr(kDevId, sizeof(kDevId) / sizeof(WCHAR));
                st = s ? STATUS_SUCCESS : STATUS_INSUFFICIENT_RESOURCES;
                info = (ULONG_PTR)s;
            } else if (id_type == BusQueryHardwareIDs) {
                static const WCHAR kHwIds[] = L"ACPI\\PNP0C60\0PNP0C60\0";
                PWCHAR s = nanosic_alloc_wstr(kHwIds, sizeof(kHwIds) / sizeof(WCHAR));
                st = s ? STATUS_SUCCESS : STATUS_INSUFFICIENT_RESOURCES;
                info = (ULONG_PTR)s;
            } else if (id_type == BusQueryCompatibleIDs) {
                static const WCHAR kCompatIds[] = L"PNP0C60\0";
                PWCHAR s = nanosic_alloc_wstr(kCompatIds, sizeof(kCompatIds) / sizeof(WCHAR));
                st = s ? STATUS_SUCCESS : STATUS_INSUFFICIENT_RESOURCES;
                info = (ULONG_PTR)s;
            } else if (id_type == BusQueryInstanceID) {
                static const WCHAR kInstId[] = L"0";
                PWCHAR s = nanosic_alloc_wstr(kInstId, sizeof(kInstId) / sizeof(WCHAR));
                st = s ? STATUS_SUCCESS : STATUS_INSUFFICIENT_RESOURCES;
                info = (ULONG_PTR)s;
            }
        } else {
            if (id_type == BusQueryDeviceID) {
                static const WCHAR kDevId[] = L"NANO8030\\HIDKBD";
                PWCHAR s = nanosic_alloc_wstr(kDevId, sizeof(kDevId) / sizeof(WCHAR));
                st = s ? STATUS_SUCCESS : STATUS_INSUFFICIENT_RESOURCES;
                info = (ULONG_PTR)s;
            } else if (id_type == BusQueryHardwareIDs || id_type == BusQueryCompatibleIDs) {
                static const WCHAR kHwIds[] = L"NANO8030\\HIDKBD\0";
                PWCHAR s = nanosic_alloc_wstr(kHwIds, sizeof(kHwIds) / sizeof(WCHAR));
                st = s ? STATUS_SUCCESS : STATUS_INSUFFICIENT_RESOURCES;
                info = (ULONG_PTR)s;
            } else if (id_type == BusQueryInstanceID) {
                static const WCHAR kInstId[] = L"0";
                PWCHAR s = nanosic_alloc_wstr(kInstId, sizeof(kInstId) / sizeof(WCHAR));
                st = s ? STATUS_SUCCESS : STATUS_INSUFFICIENT_RESOURCES;
                info = (ULONG_PTR)s;
            }
        }
        break;
    }

    case IRP_MN_QUERY_DEVICE_TEXT: {
        ULONG txt_type = (ULONG)(uintptr_t)sl->Parameters.Others.Argument1;
        if (pext->pdo_kind == NANOSIC_PDO_KIND_SLATE) {
            if (txt_type == DeviceTextDescription) {
                static const WCHAR kDesc[] = L"GPIO Laptop or Slate Indicator";
                PWCHAR s = nanosic_alloc_wstr(kDesc, sizeof(kDesc) / sizeof(WCHAR));
                st = s ? STATUS_SUCCESS : STATUS_INSUFFICIENT_RESOURCES;
                info = (ULONG_PTR)s;
            } else if (txt_type == DeviceTextLocationInformation) {
                static const WCHAR kLoc[] = L"Nanosic WN8030 Posture Sensor";
                PWCHAR s = nanosic_alloc_wstr(kLoc, sizeof(kLoc) / sizeof(WCHAR));
                st = s ? STATUS_SUCCESS : STATUS_INSUFFICIENT_RESOURCES;
                info = (ULONG_PTR)s;
            }
        } else {
            if (txt_type == DeviceTextDescription) {
                static const WCHAR kDesc[] = L"Nanosic WN8030 Magnetic Keyboard & Touchpad";
                PWCHAR s = nanosic_alloc_wstr(kDesc, sizeof(kDesc) / sizeof(WCHAR));
                st = s ? STATUS_SUCCESS : STATUS_INSUFFICIENT_RESOURCES;
                info = (ULONG_PTR)s;
            } else if (txt_type == DeviceTextLocationInformation) {
                static const WCHAR kLoc[] = L"POGO Magnetic Connector";
                PWCHAR s = nanosic_alloc_wstr(kLoc, sizeof(kLoc) / sizeof(WCHAR));
                st = s ? STATUS_SUCCESS : STATUS_INSUFFICIENT_RESOURCES;
                info = (ULONG_PTR)s;
            }
        }
        break;
    }

    case IRP_MN_QUERY_BUS_INFORMATION: {
        PPNP_BUS_INFORMATION bi = (PPNP_BUS_INFORMATION)ExAllocatePool2(
            POOL_FLAG_NON_PAGED, sizeof(PNP_BUS_INFORMATION), NANOSIC_BUS_TAG);
        if (!bi) {
            st = STATUS_INSUFFICIENT_RESOURCES;
            info = 0;
        } else {
            for (size_t i = 0; i < 16U; ++i) bi->BusTypeGuid[i] = kGuidNanosicBus[i];
            bi->LegacyBusType = 15U; /* PNPBus */
            bi->BusNumber = 0U;
            st = STATUS_SUCCESS;
            info = (ULONG_PTR)bi;
        }
        break;
    }

    case IRP_MN_QUERY_RESOURCES:
    case IRP_MN_QUERY_RESOURCE_REQS:
        st = STATUS_SUCCESS;
        info = 0;
        break;

    case IRP_MN_QUERY_PNP_DEVICE_STATE:
        st = STATUS_SUCCESS;
        break;

    default:
        break;
    }

    hid_complete_irp(Irp, st, info);
    return st;
}

static NTSTATUS NanosicFdoPnp(PDEVICE_OBJECT Dev, PIRP Irp) {
    NANOSIC_EXT *ext = get_ext(Dev);
    PIO_STACK_LOCATION sl = IoGetCurrentIrpStackLocation(Irp);
    UCHAR minor = sl->MinorFunction;

    if (minor == IRP_MN_START_DEVICE) {
        NTSTATUS status = STATUS_INSUFFICIENT_RESOURCES;
        if (IoForwardIrpSynchronously(ext->lower_dev, Irp)) {
            status = Irp->IoStatus.Status;
            if (NT_SUCCESS(status))
                status = NanosicStart(Dev, ext->pdo, ext);
        }
        if (!NT_SUCCESS(status))
            NanosicStop(ext, TRUE);
        hid_complete_irp(Irp, status, 0);
        return status;
    }

    if (minor == IRP_MN_QUERY_DEVICE_RELATIONS) {
        ULONG rel_type = (ULONG)(uintptr_t)sl->Parameters.Others.Argument1;
        if (rel_type == BusRelations) {
            PDEVICE_OBJECT children[2];
            ULONG add_cnt = 0U;
            KIRQL irql = KeAcquireSpinLockRaiseToDpc(&ext->bus_lock);
            if (ext->slate_pdo && get_pdo_ext(ext->slate_pdo)->present) {
                PDEVICE_OBJECT s = ext->slate_pdo;
                ObfReferenceObject(s);
                get_pdo_ext(s)->reported_to_pnp = TRUE;
                children[add_cnt++] = s;
            }
            if (ext->child_present && ext->child_pdo) {
                PDEVICE_OBJECT c = ext->child_pdo;
                ObfReferenceObject(c);
                get_pdo_ext(c)->reported_to_pnp = TRUE;
                children[add_cnt++] = c;
            }
            KeReleaseSpinLock(&ext->bus_lock, irql);

            PDEVICE_RELATIONS old_rel = (PDEVICE_RELATIONS)Irp->IoStatus.Information;
            ULONG old_cnt = old_rel ? old_rel->Count : 0U;
            ULONG new_cnt = old_cnt + add_cnt;
            SIZE_T alloc_sz = sizeof(DEVICE_RELATIONS) +
                              ((new_cnt > 1U) ? (SIZE_T)(new_cnt - 1U) * sizeof(PDEVICE_OBJECT) : 0U);
            PDEVICE_RELATIONS rel = (PDEVICE_RELATIONS)ExAllocatePool2(
                POOL_FLAG_NON_PAGED, alloc_sz, NANOSIC_BUS_TAG);
            if (!rel) {
                for (ULONG i = 0; i < add_cnt; ++i) ObDereferenceObject(children[i]);
                hid_complete_irp(Irp, STATUS_INSUFFICIENT_RESOURCES, 0);
                return STATUS_INSUFFICIENT_RESOURCES;
            }
            for (ULONG i = 0; i < old_cnt; ++i)
                rel->Objects[i] = old_rel->Objects[i];
            for (ULONG i = 0; i < add_cnt; ++i)
                rel->Objects[old_cnt + i] = children[i];
            rel->Count = new_cnt;
            if (old_rel)
                ExFreePoolWithTag(old_rel, 0U);
            Irp->IoStatus.Information = (ULONG_PTR)rel;
            Irp->IoStatus.Status = STATUS_SUCCESS;
        }
        IoSkipCurrentIrpStackLocation(Irp);
        return IoCallDriver(ext->lower_dev, Irp);
    }

    if (minor == IRP_MN_REMOVE_DEVICE) {
        PDEVICE_OBJECT lower = ext->lower_dev;
        NanosicStop(ext, TRUE);
        Irp->IoStatus.Status = STATUS_SUCCESS;
        IoSkipCurrentIrpStackLocation(Irp);
        NTSTATUS st = IoCallDriver(lower, Irp);
        IoDetachDevice(lower);
        IoDeleteDevice(Dev);
        return st;
    }

    if (minor == IRP_MN_STOP_DEVICE || minor == IRP_MN_SURPRISE_REMOVAL) {
        NanosicStop(ext, FALSE);
        Irp->IoStatus.Status = STATUS_SUCCESS;
    } else if (minor == IRP_MN_QUERY_REMOVE_DEVICE || minor == IRP_MN_CANCEL_REMOVE_DEVICE ||
               minor == IRP_MN_QUERY_STOP_DEVICE || minor == IRP_MN_CANCEL_STOP_DEVICE) {
        Irp->IoStatus.Status = STATUS_SUCCESS;
    }

    IoSkipCurrentIrpStackLocation(Irp);
    return IoCallDriver(ext->lower_dev, Irp);
}

static NTSTATUS NanosicPnp(PDEVICE_OBJECT Dev, PIRP Irp) {
    return is_pdo(Dev) ? NanosicPdoPnp(Dev, Irp) : NanosicFdoPnp(Dev, Irp);
}

static NTSTATUS NanosicAddDevice(PDRIVER_OBJECT DriverObject, PDEVICE_OBJECT Pdo) {
    PDEVICE_OBJECT fdo = NULL;
    NTSTATUS st = IoCreateDevice(
        DriverObject,
        sizeof(NANOSIC_EXT),
        NULL,
        FILE_DEVICE_BUS_EXTENDER,
        FILE_DEVICE_SECURE_OPEN,
        FALSE,
        &fdo);
    if (!NT_SUCCESS(st) || !fdo)
        return st;

    NANOSIC_EXT *ext = get_ext(fdo);
    for (size_t i = 0; i < sizeof(*ext); i++) ((uint8_t *)ext)[i] = 0;
    ext->magic = NANOSIC_MAGIC_FDO;
    ext->self_dev = fdo;
    ext->pdo = Pdo;
    ext->backlight_level = 40U;
    KeInitializeSpinLock(&ext->bus_lock);

    ext->lower_dev = IoAttachDeviceToDeviceStack(fdo, Pdo);
    if (!ext->lower_dev) {
        IoDeleteDevice(fdo);
        return STATUS_NO_SUCH_DEVICE;
    }
    if (ext->lower_dev->Flags & DO_POWER_PAGABLE)
        fdo->Flags |= DO_POWER_PAGABLE;
    fdo->Flags &= ~DO_DEVICE_INITIALIZING;
    return STATUS_SUCCESS;
}

static NTSTATUS NanosicPower(PDEVICE_OBJECT Dev, PIRP Irp) {
    PIO_STACK_LOCATION sl = IoGetCurrentIrpStackLocation(Irp);
    if (is_pdo(Dev)) {
        NTSTATUS st = Irp->IoStatus.Status;
        if (sl->MinorFunction == IRP_MN_SET_POWER || sl->MinorFunction == IRP_MN_QUERY_POWER)
            st = STATUS_SUCCESS;
        PoStartNextPowerIrp(Irp);
        hid_complete_irp(Irp, st, Irp->IoStatus.Information);
        return st;
    }

    NANOSIC_EXT *ext = get_ext(Dev);
    if (sl->MinorFunction == IRP_MN_SET_POWER && sl->Parameters.Power.Type == DevicePowerState) {

        LONG off=sl->Parameters.Power.State!=PowerDeviceD0;
        WR(ext->in_d3,off);
        if(RD(ext->started)){
            if(!off) ADD(ext->work_events,NANOSIC_EVENT_RESUME);
            KeSetEvent(&ext->input_ev,0,FALSE);
            KeSetEvent(&ext->bus_ev,0,FALSE);
        }
    }
    PoStartNextPowerIrp(Irp);
    IoSkipCurrentIrpStackLocation(Irp);
    return PoCallDriver(ext->lower_dev, Irp);
}

static NTSTATUS NanosicSystemControl(PDEVICE_OBJECT Dev, PIRP Irp) {
    if (is_pdo(Dev)) {
        NTSTATUS st = Irp->IoStatus.Status;
        hid_complete_irp(Irp, st, Irp->IoStatus.Information);
        return st;
    }
    NANOSIC_EXT *ext = get_ext(Dev);
    IoSkipCurrentIrpStackLocation(Irp);
    return IoCallDriver(ext->lower_dev, Irp);
}

static NTSTATUS NanosicPassThrough(PDEVICE_OBJECT Dev, PIRP Irp) {
    if (is_pdo(Dev)) {
        hid_complete_irp(Irp, STATUS_INVALID_DEVICE_REQUEST, 0);
        return STATUS_INVALID_DEVICE_REQUEST;
    }
    NANOSIC_EXT *ext = get_ext(Dev);
    IoSkipCurrentIrpStackLocation(Irp);
    return IoCallDriver(ext->lower_dev, Irp);
}

static VOID NanosicUnload(PDRIVER_OBJECT DriverObject) {
    (void)DriverObject;
    qcom_devauth_shutdown();
}

NTSTATUS DriverEntry(PDRIVER_OBJECT DriverObject, PUNICODE_STRING RegistryPath) {
    (void)RegistryPath;
    DriverObject->DriverUnload = NanosicUnload;
    DriverObject->DriverExtension->AddDevice = NanosicAddDevice;
    for (int i = 0; i <= IRP_MJ_MAXIMUM_FUNCTION; i++) DriverObject->MajorFunction[i] = NanosicPassThrough;
    DriverObject->MajorFunction[IRP_MJ_INTERNAL_DEVICE_CONTROL] = NanosicInternalIoctl;
    DriverObject->MajorFunction[IRP_MJ_SYSTEM_CONTROL] = NanosicSystemControl;
    DriverObject->MajorFunction[IRP_MJ_POWER] = NanosicPower;
    DriverObject->MajorFunction[IRP_MJ_PNP] = NanosicPnp;
    return STATUS_SUCCESS;
}
#endif

#if defined(__clang__) && defined(__aarch64__) && defined(_MSC_VER)
#pragma clang attribute pop
#endif
