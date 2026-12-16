/*
 * NanosicKeyboardHid.c - Dynamic Child HIDClass Minidriver for Nanosic WN8030
 * Magnetic Keyboard, Consumer Control & Windows Precision Touchpad (NANO8030\HIDKBD).
 *
 * Binds to parent NanosicKeyboard.sys WDM Bus PDO via IOCTL_NANOSIC_BIND_CHILD.
 * Dynamically created when the magnetic keyboard is attached and open, and
 * surprise-removed when detached or folded behind the tablet so Windows 11
 * natively enters tablet posture and shows the touch keyboard taskbar icon.
 */
#if defined(__clang__) && defined(__aarch64__) && defined(_MSC_VER)
#pragma clang attribute push (__attribute__((target("nofp,nosimd"))), apply_to = function)
#endif
#include <string.h>
#include "NanosicBridge.h"
#include "Wn8030.h"

#ifndef NANOSIC_BRIDGE_HOST_TEST
/* Exact Microsoft Windows Precision Touchpad THQA Certification Blob (256 bytes) */
static const uint8_t g_PtpThqaBlob[256] = {
    0xFC, 0x28, 0xFE, 0x84, 0x40, 0xCB, 0x9A, 0x87, 0x0D, 0xBE, 0x57, 0x3C, 0xB6, 0x70, 0x09, 0x88,
    0x07, 0x97, 0x2D, 0x2B, 0xE3, 0x38, 0x34, 0xB6, 0x6C, 0xED, 0xB0, 0xF7, 0xE5, 0x9C, 0xF6, 0xC2,
    0x2E, 0x84, 0x1B, 0xE8, 0xB4, 0x51, 0x78, 0x43, 0x1F, 0x28, 0x4B, 0x7C, 0x2D, 0x53, 0xAF, 0xFC,
    0x47, 0x70, 0x1B, 0x59, 0x6F, 0x74, 0x43, 0xC4, 0xF3, 0x47, 0x18, 0x53, 0x1A, 0xA2, 0xA1, 0x71,
    0xC7, 0x95, 0x0E, 0x31, 0x55, 0x21, 0xD3, 0xB5, 0x1E, 0xE9, 0x0C, 0xBA, 0xEC, 0xB8, 0x89, 0x19,
    0x3E, 0xB3, 0xAF, 0x75, 0x81, 0x9D, 0x53, 0xB9, 0x41, 0x57, 0xF4, 0x6D, 0x39, 0x25, 0x29, 0x7C,
    0x87, 0xD9, 0xB4, 0x98, 0x45, 0x7D, 0xA7, 0x26, 0x9C, 0x65, 0x3B, 0x85, 0x68, 0x89, 0xD7, 0x3B,
    0xBD, 0xFF, 0x14, 0x67, 0xF2, 0x2B, 0xF0, 0x2A, 0x41, 0x54, 0xF0, 0xFD, 0x2C, 0x66, 0x7C, 0xF8,
    0xC0, 0x8F, 0x33, 0x13, 0x03, 0xF1, 0xD3, 0xC1, 0x0B, 0x89, 0xD9, 0x1B, 0x62, 0xCD, 0x51, 0xB7,
    0x80, 0xB8, 0xAF, 0x3A, 0x10, 0xC1, 0x8A, 0x5B, 0xE8, 0x8A, 0x56, 0xF0, 0x8C, 0xAA, 0xFA, 0x35,
    0xE9, 0x42, 0xC4, 0xD8, 0x55, 0xC3, 0x38, 0xCC, 0x2B, 0x53, 0x5C, 0x69, 0x52, 0xD5, 0xC8, 0x73,
    0x02, 0x38, 0x7C, 0x73, 0xB6, 0x41, 0xE7, 0xFF, 0x05, 0xD8, 0x2B, 0x79, 0x9A, 0xE2, 0x34, 0x60,
    0x8F, 0xA3, 0x32, 0x1F, 0x09, 0x78, 0x62, 0xBC, 0x80, 0xE3, 0x0F, 0xBD, 0x65, 0x20, 0x08, 0x13,
    0xC1, 0xE2, 0xEE, 0x53, 0x2D, 0x86, 0x7E, 0xA7, 0x5A, 0xC5, 0xD3, 0x7D, 0x98, 0xBE, 0x31, 0x48,
    0x1F, 0xFB, 0xDA, 0xAF, 0xA2, 0xA8, 0x6A, 0x89, 0xD6, 0xBF, 0xF2, 0xD3, 0x32, 0x2A, 0x9A, 0xE4,
    0xCF, 0x17, 0xB7, 0xB8, 0xF4, 0xE1, 0x33, 0x08, 0x24, 0x8B, 0xC4, 0x43, 0xA5, 0xE5, 0x24, 0xC2
};

#endif

#define PTP_FINGER_ITEM \
    0x05, 0x0D, 0x09, 0x22, 0xA1, 0x02, /* Usage Page (Digitizer), Usage (Finger), Collection (Logical) */ \
    0x15, 0x00, 0x25, 0x01, 0x35, 0x00, 0x45, 0x01, 0x55, 0x00, 0x65, 0x00, \
    0x75, 0x01, 0x95, 0x01, \
    0x09, 0x47, 0x81, 0x02,             /*   Confidence (1 bit) */ \
    0x09, 0x42, 0x81, 0x02,             /*   Tip Switch (1 bit) */ \
    0x75, 0x06, 0x95, 0x01, 0x81, 0x03, /*   Padding (6 bits) */ \
    0x09, 0x51, 0x15, 0x00, 0x26, 0xFF, 0x00, 0x35, 0x00, 0x46, 0xFF, 0x00, 0x75, 0x08, 0x95, 0x01, 0x81, 0x02, /* Contact ID */ \
    0x05, 0x01, 0x55, 0x0D, 0x65, 0x13, /*   Generic Desktop, UnitExp -3, English Linear (0.001 in) */ \
    0x09, 0x30, 0x15, 0x00, 0x26, PTP_X_MAX_LE, 0x35, 0x00, 0x46, 0x61, 0x0E, 0x75, 0x10, 0x95, 0x01, 0x81, 0x02, /* X, 3.681 in */ \
    0x09, 0x31, 0x15, 0x00, 0x26, PTP_Y_MAX_LE, 0x35, 0x00, 0x46, 0x89, 0x08, 0x75, 0x10, 0x95, 0x01, 0x81, 0x02, /* Y, 2.185 in */ \
    0x55, 0x00, 0x65, 0x00, \
    0xC0

#define PTP_X_MAX_LE 0xE7, 0x0B /* 3047 */
#define PTP_Y_MAX_LE 0xEF, 0x07 /* 2031 */
static const uint8_t g_NanosicReportDesc[] = {
#include "NanosicReportDesc.inc"
};
#undef PTP_X_MAX_LE
#undef PTP_Y_MAX_LE

#define PTP_X_MAX_LE 0x38, 0x5F /* 24376 */
#define PTP_Y_MAX_LE 0x78, 0x3F /* 16248 */
static const uint8_t g_NanosicSmoothReportDesc[] = {
#include "NanosicReportDesc.inc"
};
#undef PTP_X_MAX_LE
#undef PTP_Y_MAX_LE
#undef PTP_FINGER_ITEM

_Static_assert(sizeof(g_NanosicReportDesc) == sizeof(g_NanosicSmoothReportDesc),
               "Both modes must share the HID descriptor length");

static NTSTATUS nanosic_smooth_feature(const NANOSIC_HID_BRIDGE *bridge, BOOLEAN set,
                                       uint8_t *buf, ULONG len) {
    if (!buf || len < 2U) return STATUS_BUFFER_TOO_SMALL;
    if (buf[1] > 1U) return STATUS_INVALID_PARAMETER;
    if (!bridge || !bridge->set_tp_smooth || !bridge->get_tp_smooth)
        return STATUS_DEVICE_NOT_READY;
    if (set) return bridge->set_tp_smooth(bridge->parent_ctx, buf[1]);

    uint8_t enabled = 0;
    NTSTATUS st = bridge->get_tp_smooth(bridge->parent_ctx, &enabled);
    if (NT_SUCCESS(st)) {
        buf[0] = REPORT_ID_TP_SMOOTH;
        buf[1] = enabled;
    }
    return st;
}

#ifndef NANOSIC_BRIDGE_HOST_TEST
static const HID_DESCRIPTOR g_NanosicHidDesc = {
    sizeof(HID_DESCRIPTOR), 0x21, 0x0100, 0x00, 0x01,
    { { 0x22, (USHORT)sizeof(g_NanosicReportDesc) } }
};

typedef struct _NANOSIC_HID_EXT {
    HID_READ_SLOT      read;
    NANOSIC_HID_BRIDGE bridge;
    BOOLEAN            bound;
    BOOLEAN            tp_smooth_active;
} NANOSIC_HID_EXT;

static NANOSIC_HID_EXT *hid_ext(PDEVICE_OBJECT Dev) {
    return (NANOSIC_HID_EXT *)((HID_DEVICE_EXTENSION *)Dev->DeviceExtension)->MiniDeviceExtension;
}

static NTSTATUS NanosicHidBindParent(PDEVICE_OBJECT NextDev, NANOSIC_HID_BRIDGE *out) {
    memset(out, 0, sizeof(*out));
    KEVENT ev;
    IO_STATUS_BLOCK iosb;
    KeInitializeEvent(&ev, NotificationEvent, FALSE);
    iosb.Status = STATUS_UNSUCCESSFUL;
    iosb.Information = 0;

    PIRP irp = IoBuildDeviceIoControlRequest(
        IOCTL_NANOSIC_BIND_CHILD, NextDev,
        NULL, 0, out, sizeof(*out),
        TRUE, &ev, &iosb);
    if (!irp)
        return STATUS_INSUFFICIENT_RESOURCES;

    NTSTATUS st = IoCallDriver(NextDev, irp);
    if (st == STATUS_PENDING) {
        (void)KeWaitForSingleObject(&ev, Executive, KernelMode, FALSE, NULL);
        st = iosb.Status;
    }
    if (!NT_SUCCESS(st))
        return st;
    if (iosb.Information < NANOSIC_BRIDGE_V1_SIZE ||
        out->magic != NANOSIC_BRIDGE_MAGIC ||
        !out->parent_ctx || !out->attach_slot || !out->detach_slot)
        return STATUS_INVALID_DEVICE_REQUEST;
    /* v1/v2 always emit native coordinates. v3 always emits 8x. */
    if (out->version == NANOSIC_BRIDGE_VERSION_V1) {
        out->get_backlight = NULL;
    } else if (out->version == NANOSIC_BRIDGE_VERSION_V2) {
        if (iosb.Information < NANOSIC_BRIDGE_V2_SIZE) return STATUS_INVALID_DEVICE_REQUEST;
    } else if (out->version == NANOSIC_BRIDGE_VERSION_V3) {
        if (iosb.Information < NANOSIC_BRIDGE_V3_SIZE) return STATUS_INVALID_DEVICE_REQUEST;
        out->tp_smooth_active = TRUE;
    } else if (out->version != NANOSIC_BRIDGE_VERSION || iosb.Information < sizeof(*out) ||
               !out->read_ready || !out->set_tp_smooth || !out->get_tp_smooth ||
               out->tp_smooth_active > 1U) {
        return STATUS_INVALID_DEVICE_REQUEST;
    }
    return STATUS_SUCCESS;
}

static VOID NanosicHidStop(NANOSIC_HID_EXT *ext) {
    if (__atomic_exchange_n(&ext->bound, FALSE, __ATOMIC_SEQ_CST)) {
        ext->bridge.detach_slot(ext->bridge.parent_ctx, ext->bridge.pdo_gen, &ext->read);
    }
    hid_stop_reads(&ext->read, STATUS_DEVICE_NOT_READY);
}

static NTSTATUS NanosicHidInternalIoctl(PDEVICE_OBJECT Dev, PIRP Irp) {
    NANOSIC_HID_EXT *ext = hid_ext(Dev);
    PIO_STACK_LOCATION sl = IoGetCurrentIrpStackLocation(Irp);
    ULONG code = sl->Parameters.DeviceIoControl.IoControlCode;
    ULONG out_len = sl->Parameters.DeviceIoControl.OutputBufferLength;
    NTSTATUS st = STATUS_NOT_SUPPORTED;
    ULONG_PTR info = 0;

    if (code == IOCTL_HID_GET_DEVICE_DESCRIPTOR && Irp->UserBuffer && out_len >= sizeof(g_NanosicHidDesc)) {
        *(HID_DESCRIPTOR *)Irp->UserBuffer = g_NanosicHidDesc;
        st = STATUS_SUCCESS; info = sizeof(g_NanosicHidDesc);
    } else if (code == IOCTL_HID_GET_REPORT_DESCRIPTOR && Irp->UserBuffer && out_len >= sizeof(g_NanosicReportDesc)) {
        const uint8_t *desc = ext->tp_smooth_active ? g_NanosicSmoothReportDesc : g_NanosicReportDesc;
        memcpy(Irp->UserBuffer, desc, sizeof(g_NanosicReportDesc));
        st = STATUS_SUCCESS; info = sizeof(g_NanosicReportDesc);
    } else if (code == IOCTL_HID_GET_DEVICE_ATTRIBUTES && Irp->UserBuffer && out_len >= sizeof(HID_DEVICE_ATTRIBUTES)) {
        HID_DEVICE_ATTRIBUTES *a = (HID_DEVICE_ATTRIBUTES *)Irp->UserBuffer;
        a->Size = sizeof(HID_DEVICE_ATTRIBUTES);
        a->VendorID = NANOSIC_VENDOR_ID;
        a->ProductID = NANOSIC_PRODUCT_ID;
        a->VersionNumber = 0x0109;
        st = STATUS_SUCCESS; info = sizeof(HID_DEVICE_ATTRIBUTES);
    } else if (code == IOCTL_HID_WRITE_REPORT && Irp->UserBuffer) {
        HID_XFER_PACKET *packet = (HID_XFER_PACKET *)Irp->UserBuffer;
        if (!packet->reportBuffer || packet->reportBufferLen < 2U) {
            st = STATUS_BUFFER_TOO_SMALL;
        } else if (!ext->bound || !ext->bridge.set_capslock) {
            st = STATUS_DEVICE_NOT_READY;
        } else if (packet->reportId == REPORT_ID_KEYBOARD) {
            st = ext->bridge.set_capslock(ext->bridge.parent_ctx, (packet->reportBuffer[1] & 0x02U) != 0);
            if (NT_SUCCESS(st)) info = 2;
        }
    } else if ((code == IOCTL_HID_SET_FEATURE || code == IOCTL_HID_GET_FEATURE) &&
               Irp->UserBuffer && ((HID_XFER_PACKET *)Irp->UserBuffer)->reportId == REPORT_ID_TP_SMOOTH) {
        HID_XFER_PACKET *packet = (HID_XFER_PACKET *)Irp->UserBuffer;
        st = nanosic_smooth_feature(__atomic_load_n(&ext->bound, __ATOMIC_ACQUIRE) ? &ext->bridge : NULL,
                                    code == IOCTL_HID_SET_FEATURE, packet->reportBuffer, packet->reportBufferLen);
        if (NT_SUCCESS(st)) info = 2U;
    } else if (code == IOCTL_HID_SET_FEATURE && Irp->UserBuffer) {
        HID_XFER_PACKET *packet = (HID_XFER_PACKET *)Irp->UserBuffer;
        if (!packet->reportBuffer || packet->reportBufferLen < 2U) {
            st = STATUS_BUFFER_TOO_SMALL;
        } else if (!ext->bound) {
            st = STATUS_DEVICE_NOT_READY;
        } else if (packet->reportId == REPORT_ID_PTP_MODE && ext->bridge.set_input_mode) {
            st = ext->bridge.set_input_mode(ext->bridge.parent_ctx, packet->reportBuffer[1]);
            if (NT_SUCCESS(st)) info = 2;
        } else if (packet->reportId == REPORT_ID_PTP_SELECTIVE && ext->bridge.set_selective) {
            st = ext->bridge.set_selective(ext->bridge.parent_ctx, (uint8_t)(packet->reportBuffer[1] & 0x03U));
            if (NT_SUCCESS(st)) info = 2;
        } else if (packet->reportId == REPORT_ID_BACKLIGHT) {
            if (packet->reportBuffer[1] > WN8030_BACKLIGHT_MAX) {
                st = STATUS_INVALID_PARAMETER;
            } else if (ext->bridge.set_backlight) {
                st = ext->bridge.set_backlight(ext->bridge.parent_ctx, packet->reportBuffer[1]);
                if (NT_SUCCESS(st)) info = 2;
            }
        } else if (packet->reportId == REPORT_ID_TOUCHPAD && ext->bridge.set_backlight) {
            st = ext->bridge.set_backlight(ext->bridge.parent_ctx, packet->reportBuffer[1]);
            if (NT_SUCCESS(st)) info = 2;
        }
    } else if (code == IOCTL_HID_GET_FEATURE && Irp->UserBuffer) {
        HID_XFER_PACKET *packet = (HID_XFER_PACKET *)Irp->UserBuffer;
        if (!packet->reportBuffer) {
            st = STATUS_BUFFER_TOO_SMALL;
        } else if (packet->reportId == REPORT_ID_BACKLIGHT) {
            if (packet->reportBufferLen < 2U) {
                st = STATUS_BUFFER_TOO_SMALL;
            } else if (!ext->bound || !ext->bridge.get_backlight) {
                st = STATUS_DEVICE_NOT_READY;
            } else {
                uint8_t lvl = 0U;
                st = ext->bridge.get_backlight(ext->bridge.parent_ctx, &lvl);
                if (NT_SUCCESS(st)) {
                    packet->reportBuffer[0] = REPORT_ID_BACKLIGHT;
                    packet->reportBuffer[1] = lvl;
                    info = 2;
                }
            }
        } else if ((packet->reportId == REPORT_ID_PTP_CAPS || packet->reportId == REPORT_ID_TOUCHPAD) &&
                   packet->reportBufferLen >= 2U) {
            packet->reportBuffer[0] = packet->reportId;
            packet->reportBuffer[1] = (uint8_t)WN8030_TOUCHPAD_FINGERS;
            st = STATUS_SUCCESS; info = 2;
        } else if (packet->reportId == REPORT_ID_PTP_SELECTIVE && packet->reportBufferLen >= 2U) {
            packet->reportBuffer[0] = REPORT_ID_PTP_SELECTIVE;
            packet->reportBuffer[1] = (ext->bound && ext->bridge.get_selective)
                ? ext->bridge.get_selective(ext->bridge.parent_ctx) : 0x03U;
            st = STATUS_SUCCESS; info = 2;
        } else if (packet->reportId == REPORT_ID_PTP_MODE && packet->reportBufferLen >= 2U) {
            packet->reportBuffer[0] = REPORT_ID_PTP_MODE;
            packet->reportBuffer[1] = (ext->bound && ext->bridge.get_input_mode)
                ? ext->bridge.get_input_mode(ext->bridge.parent_ctx) : PTP_INPUT_MODE_MOUSE;
            st = STATUS_SUCCESS; info = 2;
        } else if (packet->reportId == REPORT_ID_PTP_THQA &&
                   packet->reportBufferLen >= (1U + sizeof(g_PtpThqaBlob))) {
            packet->reportBuffer[0] = REPORT_ID_PTP_THQA;
            for (size_t i = 0; i < sizeof(g_PtpThqaBlob); i++)
                packet->reportBuffer[1U + i] = g_PtpThqaBlob[i];
            st = STATUS_SUCCESS; info = 1U + sizeof(g_PtpThqaBlob);
        }
    } else if (code == IOCTL_HID_READ_REPORT) {
        st = hid_queue_read(&ext->read, Irp);
        if (st == STATUS_PENDING && __atomic_load_n(&ext->bound, __ATOMIC_ACQUIRE) &&
            ext->bridge.read_ready)
            ext->bridge.read_ready(ext->bridge.parent_ctx);
        return st;
    }

    hid_complete_irp(Irp, st, info);
    return st;
}

static NTSTATUS NanosicHidPnp(PDEVICE_OBJECT Dev, PIRP Irp) {
    NANOSIC_HID_EXT *ext = hid_ext(Dev);
    HID_DEVICE_EXTENSION *h = (HID_DEVICE_EXTENSION *)Dev->DeviceExtension;
    UCHAR minor = IoGetCurrentIrpStackLocation(Irp)->MinorFunction;

    if (minor == IRP_MN_START_DEVICE) {
        NTSTATUS st = STATUS_INSUFFICIENT_RESOURCES;
        if (IoForwardIrpSynchronously(h->NextDeviceObject, Irp)) {
            st = Irp->IoStatus.Status;
            if (NT_SUCCESS(st)) {
                st = NanosicHidBindParent(h->NextDeviceObject, &ext->bridge);
                if (NT_SUCCESS(st)) {
                    ext->tp_smooth_active = ext->bridge.tp_smooth_active;
                    hid_enable_read(&ext->read);
                    __atomic_store_n(&ext->bound, TRUE, __ATOMIC_RELEASE);
                    ext->bridge.attach_slot(ext->bridge.parent_ctx, ext->bridge.pdo_gen, &ext->read);
                }
            }
        }
        if (!NT_SUCCESS(st))
            NanosicHidStop(ext);
        hid_complete_irp(Irp, st, 0);
        return st;
    }
    if (minor == IRP_MN_STOP_DEVICE || minor == IRP_MN_SURPRISE_REMOVAL || minor == IRP_MN_REMOVE_DEVICE)
        NanosicHidStop(ext);

    IoSkipCurrentIrpStackLocation(Irp);
    return IoCallDriver(h->NextDeviceObject, Irp);
}

static NTSTATUS NanosicHidAddDevice(PDRIVER_OBJECT DriverObject, PDEVICE_OBJECT Fdo) {
    (void)DriverObject;
    NANOSIC_HID_EXT *ext = hid_ext(Fdo);
    for (size_t i = 0; i < sizeof(*ext); i++) ((uint8_t *)ext)[i] = 0;
    Fdo->Flags &= ~DO_DEVICE_INITIALIZING;
    return STATUS_SUCCESS;
}

static NTSTATUS NanosicHidPower(PDEVICE_OBJECT Dev, PIRP Irp) {
    HID_DEVICE_EXTENSION *h = (HID_DEVICE_EXTENSION *)Dev->DeviceExtension;
    PoStartNextPowerIrp(Irp);
    IoSkipCurrentIrpStackLocation(Irp);
    return PoCallDriver(h->NextDeviceObject, Irp);
}

static NTSTATUS NanosicHidPassThrough(PDEVICE_OBJECT Dev, PIRP Irp) {
    HID_DEVICE_EXTENSION *h = (HID_DEVICE_EXTENSION *)Dev->DeviceExtension;
    IoSkipCurrentIrpStackLocation(Irp);
    return IoCallDriver(h->NextDeviceObject, Irp);
}

static VOID NanosicHidUnload(PDRIVER_OBJECT DriverObject) {
    (void)DriverObject;
}

NTSTATUS DriverEntry(PDRIVER_OBJECT DriverObject, PUNICODE_STRING RegistryPath) {
    DriverObject->DriverUnload = NanosicHidUnload;
    DriverObject->DriverExtension->AddDevice = NanosicHidAddDevice;
    for (int i = 0; i <= IRP_MJ_MAXIMUM_FUNCTION; i++) DriverObject->MajorFunction[i] = NanosicHidPassThrough;
    DriverObject->MajorFunction[IRP_MJ_INTERNAL_DEVICE_CONTROL] = NanosicHidInternalIoctl;
    DriverObject->MajorFunction[IRP_MJ_POWER] = NanosicHidPower;
    DriverObject->MajorFunction[IRP_MJ_PNP] = NanosicHidPnp;

    HID_MINIDRIVER_REGISTRATION reg = { 1, DriverObject, RegistryPath, sizeof(NANOSIC_HID_EXT), FALSE, {0} };
    return HidRegisterMinidriver(&reg);
}

#endif /* !NANOSIC_BRIDGE_HOST_TEST */

#if defined(__clang__) && defined(__aarch64__) && defined(_MSC_VER)
#pragma clang attribute pop
#endif
