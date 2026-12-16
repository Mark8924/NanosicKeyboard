/* Run the production input worker, including slot dequeue and completion,
 * with deterministic IRQ samples, QPC and HIDClass reads. */
#include "../src/Wn8030.c"
#include "../src/NanosicSlatePosture.h"

#define TRUE 1
#define FALSE 0
#define STATUS_SUCCESS STATUS_SUCCESS_HOST
#define IO_NO_INCREMENT 0
typedef int64_t LONGLONG;
typedef int32_t LONG;
typedef int KIRQL, KSPIN_LOCK, KEVENT, KDPC, EX_RUNDOWN_REF, GeniI2c;
typedef void *HANDLE, *PEX_TIMER, *PKINTERRUPT, *PCALLBACK_OBJECT;
typedef struct { LONGLONG QuadPart; } LARGE_INTEGER;
typedef struct { BOOLEAN force_recreate; } MockPdo;
typedef struct {
    struct { struct { ULONG OutputBufferLength; } DeviceIoControl; } Parameters;
} MockStack, *PIO_STACK_LOCATION;
struct mock_irp {
    MockStack stack;
    void *CancelRoutine, *UserBuffer;
    struct { NTSTATUS Status; size_t Information; } IoStatus;
    uint8_t bytes[NTS_BYTES];
};

static LONGLONG mock_qpc;
static unsigned completed;
static BOOLEAN cancel_read;
static HID_READ_SLOT reads;
static struct mock_irp irps[4];
static uint8_t reports[32][NTS_BYTES];

static void IoCompleteRequest(PIRP irp, int priority) {
    (void)priority;
    assert(irp->IoStatus.Status == STATUS_SUCCESS);
    assert(completed < 32 && irp->IoStatus.Information <= NTS_BYTES);
    memcpy(reports[completed++], irp->UserBuffer, irp->IoStatus.Information);
}
#define IoGetCurrentIrpStackLocation(irp) (&(irp)->stack)
#define IoAcquireCancelSpinLock(k) (*(k) = 0)
static void IoReleaseCancelSpinLock(KIRQL k) {
    (void)k;
    if (cancel_read) {
        reads.Count = 0;
        cancel_read = FALSE;
    }
}
#define KeAcquireSpinLockRaiseToDpc(lock) 0
#define KeReleaseSpinLock(lock, k) ((void)(k))
#define get_pdo_ext(pdo) ((MockPdo *)(pdo))
#define KeQueryPerformanceCounter(freq) ((LARGE_INTEGER){mock_qpc})
#define hid_scan_time_100us() ((uint16_t)mock_qpc)
#define KeSetEvent(event, priority, wait) ((void)0)
#define ExAllocateTimer(cb, ctx, flags) ((PEX_TIMER)&mock_qpc)
#define ExCancelTimer(timer, params) ((void)0)
#define ExDeleteTimer(timer, cancel, wait, params) ((void)0)
#define ExSetTimer(timer, due, period, params) ((void)(due))
#define sm8550_gpio_read(base, pin) TRUE
#define KeStallExecutionProcessor(us) ((void)0)
#define nanosic_apply_input_state(e) ((void)0)
struct _NANOSIC_EXT;
static BOOLEAN NanosicReadFrame(struct _NANOSIC_EXT *, LONGLONG);
#include "../src/NanosicKeyboard.c"

static void tp_wake(PVOID ctx) {
    NANOSIC_EXT *e = ctx;
    ADD(e->work_events, NANOSIC_EVENT_TOUCH);
}

static uint8_t frames[64][WN8030_TOUCHPAD_REPORT];
static BOOLEAN NanosicReadFrame(NANOSIC_EXT *e, LONGLONG edge) {
    nanosic_emit_touchpad(e, frames[(e->irq_next-1) & 63], edge);
    return TRUE;
}

static NANOSIC_EXT worker;
static MockPdo child;
static LONGLONG due, remainder;

static void pass(void) {
    uint64_t before = worker.smooth.sample;
    input_pass(&worker, &due);
    if (worker.tp_smooth_active) tp_update_timer(&worker, before, &due, &remainder);
}

static void bind_child(ULONG generation) {
    reads = (HID_READ_SLOT){ .Active = TRUE };
    child.force_recreate = FALSE;
    nanosic_bind_slot(&worker.binding, &reads, generation, worker.tp_smooth_active);
    worker.input_mode = PTP_INPUT_MODE_MOUSE;
    worker.selective_reporting = 3;
    pass();
}

static void select_mode(uint8_t mode) {
    worker.input_mode = mode; /* SET_FEATURE(0x1E, mode) */
    tp_wake(&worker);
    pass();
}

static void start_worker(BOOLEAN smooth) {
    mock_qpc = 10000;
    completed = due = remainder = 0;
    worker = (NANOSIC_EXT){ .started = 1, .input_enabled = 1, .qpc_freq = 10000,
        .child_pdo = &child, .tp_smooth_desired = smooth, .tp_smooth_active = smooth };
    if (smooth) worker.timer = ExAllocateTimer(NULL, NULL, 4);
    bind_child(1);
    select_mode(PTP_INPUT_MODE_PTP);
}

static void queue_reads(unsigned n) {
    assert(!reads.Count && n <= 4);
    for (unsigned i = 0; i < n; ++i) {
        irps[i].UserBuffer = irps[i].bytes;
        irps[i].stack.Parameters.DeviceIoControl.OutputBufferLength = NTS_BYTES;
        reads.Irps[reads.Count++] = &irps[i];
        tp_ready(&worker);
    }
}

static void queue_frame(unsigned x, uint8_t buttons) {
    unsigned index = worker.irq_count++ & 63;
    uint8_t *r = frames[index];
    memset(r, 0, WN8030_TOUCHPAD_REPORT);
    r[0] = REPORT_ID_TOUCHPAD;
    r[1] = buttons;
    if (x) {
        r[2] = 7;
        r[3] = 1;
        nts_put(r + 4, (uint16_t)x);
        nts_put(r + 6, 200);
        r[20] = 1;
    }
    mock_qpc += 100;
    worker.irq_qpc[index] = mock_qpc;
    ++worker.pending_irqs;
}

static void frame(unsigned x, uint8_t buttons) {
    queue_frame(x, buttons);
    pass();
}

static void request_swap(void) {
    assert(nanosic_request_smooth(&worker.tp_smooth_desired, !worker.tp_smooth_desired));
    ADD(worker.work_events, NANOSIC_EVENT_TP_MODE);
    pass();
}

static void replace_child(void) {
    assert(child.force_recreate && !worker.binding.active_hid_slot);
    assert(worker.tp_swapping && (worker.jobs & NANOSIC_EVENT_TP_REFRESH));
    assert(worker.tp_smooth_active == worker.tp_smooth_desired);
    assert(!!worker.timer == worker.tp_smooth_active);
    bind_child(2);
}
