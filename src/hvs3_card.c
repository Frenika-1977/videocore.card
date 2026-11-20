/* HVS3 in VideoCore.card (VC4 only). The card is the only writer of the HVS
 * display list (C1): app records are copied here and emitted by SetPanning's
 * own list builder between the P96 plane and the pointer (C2, C3).
 * Without app records the card behaves as upstream, except that replaced
 * lists are freed after R1 instead of immediately (C5). */
#include <exec/types.h>
#include <exec/semaphores.h>
#include <proto/exec.h>
#include <stdint.h>
#include <common/compiler.h>

#include "boardinfo.h"
#include "emu68-vc4.h"
#include "buddyalloc.h"
#include "vc4.h"
#include "hvs3_card.h"

#define DISPLIST_SRAM ((volatile uint32_t *)0xf2402000)
#define HVS_DISPSTAT1 ((volatile uint32_t *)(0xf2400000 + SCALER_DISPSTAT1))
#define SYSTIMER_CLO  ((volatile uint32_t *)0xf2003004)

static void c_write(void *ctx, uint32_t word, uint32_t value)
{
    (void)ctx;
    if (word < 0x1000u) wr32le(&DISPLIST_SRAM[word], value);
}

static void c_buddy_free(void *ctx, uint32_t handle)
{
    BuddyFree((struct VC4Base *)ctx, handle);
}

/* B7: scaling kernel for app planes. 1 nearest = the card's unity kernel
 * (nearest neighbour); 0 smooth = a Mitchell-Netravali B = C = 1/3 kernel of
 * HVS3, computed once on first use (11 words of the upstream allocator). */
static uint32_t c_kernel(void *ctx, uint32_t filter)
{
    struct VC4Base *VC4Base = ctx;
    if (filter == 1u) return BUDDY_OFFSET(VC4Base->vc4_UnityKernel);
    if (!VC4Base->vc4_HVS3SmoothKernel) {
        ULONG k = BuddyAlloc(VC4Base, 11);
        if (k == (ULONG)-1) return BUDDY_OFFSET(VC4Base->vc4_ScalingKernel);
        compute_scaling_kernel((volatile uint32_t *)0xf2402000, BUDDY_OFFSET(k), 0x3eaaaaabu, 0x3eaaaaabu);
        VC4Base->vc4_HVS3SmoothKernel = k;
    }
    return BUDDY_OFFSET(VC4Base->vc4_HVS3SmoothKernel);
}

/* 6-bit frame counter of DISPSTAT1 (bits 17:12); two equal reads (C5) */
static uint32_t frame_now(void)
{
    uint32_t a = 0, b = 1, n;
    for (n = 0; n < 8u && a != b; ++n) {
        a = (LE32(*HVS_DISPSTAT1) >> 12) & 63u;
        b = (LE32(*HVS_DISPSTAT1) >> 12) & 63u;
    }
    return a;
}

static uint32_t usec_now(void) { return LE32(*SYSTIMER_CLO); }

static void reap(struct VC4Base *VC4Base)
{
    hvs3_reap(&VC4Base->vc4_HVS3, frame_now(), usec_now());
}

static void diag_max(ULONG *d, int i, ULONG v) { if (v > d[i]) d[i] = v; }

/* wait (bounded) until the retire queue has room and, if wanted (words > 0),
 * the area-2 ring has room for a list of that size. B6: the ring holds many
 * lists, so several lists per frame (several applications) do not wait. */
static void drain(struct VC4Base *VC4Base, uint32_t words)
{
    HVS3Core *c = &VC4Base->vc4_HVS3;
    ULONG *d = VC4Base->vc4_HVS3Diag;
    uint32_t t0 = usec_now(), dt;
    for (;;) {
        int room;
        reap(VC4Base);
        room = c->qn < HVS3_RETIRE_MAX - 1u;
        if (room && (!words || hvs3_can_alloc(c, words))) break;
        if (usec_now() - t0 > 1200000u) break;    /* output stopped: give up, C4 */
    }
    dt = usec_now() - t0;
    d[HVS3_D_LAST_DRAIN_US] = dt; diag_max(d, HVS3_D_MAX_DRAIN_US, dt);
}

/* B4: wait for the vertical blank before writing DISPLIST1 (modes EXACT and
 * WINDOW, kept for comparison). Upstream spins until line == height.
 * Measured in prova F (17.11): DISPSTAT1 reads 1080 for the whole blank, so
 * both modes have the same ~0.67 ms window, and the 68k misses it ~1.5% of
 * the time (it is busy elsewhere for longer than the blank): a lost frame
 * each time, up to 66 ms per call. Counts blanks that went by unseen. */
static void wait_blank(struct VC4Base *VC4Base)
{
    ULONG *d = VC4Base->vc4_HVS3Diag;
    uint32_t h = VC4Base->vc4_DispSize.height, exact = d[HVS3_D_MODE];
    uint32_t t0 = usec_now(), line, prev, wraps = 0, maxl = 0, in, dt;
    in = prev = LE32(*HVS_DISPSTAT1) & 0xfffu;
    for (;;) {
        line = LE32(*HVS_DISPSTAT1) & 0xfffu;
        if (line > maxl) maxl = line;
        if (exact ? line == h
                  : (line >= h && (LE32(*HVS_DISPSTAT1) & 0xfffu) >= h)) break;
        /* missed: the blank went by without being caught. EXACT: line jumped
         * over height (starting after it inside the blank is not a miss) */
        if (exact ? (prev < h && (line > h || line < prev)) : line < prev) ++wraps;
        prev = line;
        if (usec_now() - t0 > 200000u) { ++d[HVS3_D_TIMEOUTS]; break; }
    }
    dt = usec_now() - t0;
    ++d[HVS3_D_WAITS];
    if (wraps) { ++d[HVS3_D_WAITS_MISSED]; d[HVS3_D_WRAPS] += wraps; }
    d[HVS3_D_LAST_WAIT_US] = dt; diag_max(d, HVS3_D_MAX_WAIT_US, dt);
    d[HVS3_D_LAST_WRAPS] = wraps;
    d[HVS3_D_LAST_LINE_IN] = in; d[HVS3_D_LAST_LINE_OUT] = line;
    diag_max(d, HVS3_D_MAX_LINE, maxl);
}

ULONG HVS3_ListAlloc(struct VC4Base *VC4Base, ULONG upstream_words, int *with_apps)
{
    HVS3Core *c = &VC4Base->vc4_HVS3;
    ULONG app = hvs3_app_words(c), h;
    *with_apps = 0;
    drain(VC4Base, app ? upstream_words + app : 0u);
    if (app) {
        h = hvs3_alloc_list(c, upstream_words + app);
        if (h != HVS3_INVALID) {
            c->flags &= ~HVS3_F_HIDDEN_SPACE;
            *with_apps = 1;
            return h;
        }
        c->flags |= HVS3_F_HIDDEN_SPACE;          /* C4: P96 and pointer first */
        ++c->counters[HVS3_C_HIDDEN];
    } else {
        c->flags &= ~HVS3_F_HIDDEN_SPACE;
    }
    return BuddyAlloc(VC4Base, (UWORD)upstream_words);
}

ULONG HVS3_Emit(struct VC4Base *VC4Base, ULONG at, int with_apps)
{
    return with_apps ? hvs3_emit(&VC4Base->vc4_HVS3, at) : at;
}

/* B5: put the list at SRAM word pos on screen and retire the old one.
 * NOWAIT (default): DISPLIST1 is written at once, as the Linux vc4 driver
 * does: the HVS takes it at a frame boundary and the old list stays intact
 * until R1, so no frame can be lost by a late 68k. Pacing comes from the HVS
 * frame counter (drain), which counts by itself and cannot be missed.
 * A write inside the blank or across a frame start is "late": we cannot tell
 * which side of the boundary the HVS took it, so the old list is retired one
 * frame later and P96 waits one frame more.
 * wait_shown (P96 SetPanning): return only once the new list is on screen, as
 * upstream did by switching in the blank (double-buffered P96 screens draw
 * into the old buffer right after). App channels do not wait: their buffers
 * follow the retired generation. */
void HVS3_Present(struct VC4Base *VC4Base, ULONG pos, ULONG old, int wait_shown)
{
    ULONG *d = VC4Base->vc4_HVS3Diag;
    uint32_t h = VC4Base->vc4_DispSize.height, f0, f1, line, late = 0, t0, dt;
    if (d[HVS3_D_MODE] != 2u) {                       /* EXACT / WINDOW (B4) */
        wait_blank(VC4Base);
        wr32le((volatile uint32_t *)0xf2400024, pos);
        hvs3_retire(&VC4Base->vc4_HVS3, old, frame_now(), usec_now());
        hvs3_published(&VC4Base->vc4_HVS3);
        return;
    }
    f0 = frame_now();
    line = LE32(*HVS_DISPSTAT1) & 0xfffu;
    wr32le((volatile uint32_t *)0xf2400024, pos);
    f1 = frame_now();
    if (line >= h || f1 != f0) { late = 1; ++d[HVS3_D_WAITS_MISSED]; }
    hvs3_retire(&VC4Base->vc4_HVS3, old, (f1 + late) & 63u, usec_now());
    hvs3_published(&VC4Base->vc4_HVS3);
    ++d[HVS3_D_WAITS];
    d[HVS3_D_LAST_LINE_IN] = line;
    d[HVS3_D_LAST_WRAPS] = 0;
    diag_max(d, HVS3_D_MAX_LINE, line);
    t0 = usec_now();
    if (wait_shown) {
        uint32_t need = 1u + late;
        while (((frame_now() - f0) & 63u) < need)
            if (usec_now() - t0 > 100000u) { ++d[HVS3_D_TIMEOUTS]; break; }
    }
    dt = usec_now() - t0;
    d[HVS3_D_LAST_WAIT_US] = dt; diag_max(d, HVS3_D_MAX_WAIT_US, dt);
    d[HVS3_D_LAST_LINE_OUT] = LE32(*HVS_DISPSTAT1) & 0xfffu;
}

static uint32_t i_set_channel(void *card, uint32_t channel, const uint32_t *records, uint32_t n_words)
{
    struct VC4Base *VC4Base = card;
    struct ExecBase *SysBase = VC4Base->vc4_SysBase;
    HVS3Core *c = &VC4Base->vc4_HVS3;
    ULONG *d = VC4Base->vc4_HVS3Diag;
    uint32_t e, t0 = usec_now(), t1;
    ObtainSemaphore(&VC4Base->vc4_HVS3Lock);
    t1 = usec_now();
    d[HVS3_D_LAST_LOCK_US] = t1 - t0; diag_max(d, HVS3_D_MAX_LOCK_US, t1 - t0);
    d[HVS3_D_LAST_DRAIN_US] = d[HVS3_D_LAST_WAIT_US] = d[HVS3_D_LAST_WRAPS] = 0;
    c->out_w = VC4Base->vc4_DispSize.width;
    c->out_h = VC4Base->vc4_DispSize.height;
    e = hvs3_set_records(c, channel, records, n_words);
    if (!e) {
        if (VC4Base->vc4_UnicamVisible) {
            c->flags |= HVS3_F_UNICAM;             /* shown with the next P96 list */
        } else {
            c->flags &= ~HVS3_F_UNICAM;
            if (VC4Base->vc4_ActivePlane != (ULONG)-1 && VC4Base->vc4_LastBoard) {
                VC4_Rebuild(VC4Base);
                ++d[HVS3_D_CALLS];
            }
        }
        e = c->gen_shown;
    }
    d[HVS3_D_LAST_TOTAL_US] = usec_now() - t0;
    ReleaseSemaphore(&VC4Base->vc4_HVS3Lock);
    return e;
}

static uint32_t i_diag(void *card, uint32_t op, uint32_t *out, uint32_t n)
{
    struct VC4Base *VC4Base = card;
    struct ExecBase *SysBase = VC4Base->vc4_SysBase;
    ULONG *d = VC4Base->vc4_HVS3Diag;
    HVS3Core *c = &VC4Base->vc4_HVS3;
    uint32_t i, k = 0;
    ObtainSemaphore(&VC4Base->vc4_HVS3Lock);
    for (i = 0; i < HVS3_D_WORDS && out && k < n; ++i, ++k)
        out[k] = i < HVS3_D_CORE ? d[i] : c->counters[i - HVS3_D_CORE];
    if (op & HVS3_DIAG_RESET)
        for (i = 0; i < HVS3_D_CORE; ++i) if (i != HVS3_D_MODE) d[i] = 0;
    if (op & HVS3_DIAG_EXACT) d[HVS3_D_MODE] = 1;
    if (op & HVS3_DIAG_WINDOW) d[HVS3_D_MODE] = 0;
    if (op & HVS3_DIAG_NOWAIT) d[HVS3_D_MODE] = 2;
    ReleaseSemaphore(&VC4Base->vc4_HVS3Lock);
    return k;
}

static void i_status(void *card, uint32_t *shown, uint32_t *retired, uint32_t *flags,
                     uint32_t *out_w, uint32_t *out_h)
{
    struct VC4Base *VC4Base = card;
    struct ExecBase *SysBase = VC4Base->vc4_SysBase;
    HVS3Core *c = &VC4Base->vc4_HVS3;
    ObtainSemaphore(&VC4Base->vc4_HVS3Lock);
    reap(VC4Base);
    if (shown) *shown = c->gen_shown;
    if (retired) *retired = c->gen_retired;
    if (flags) *flags = c->flags | (VC4Base->vc4_UnicamVisible ? HVS3_F_UNICAM : 0);
    if (out_w) *out_w = VC4Base->vc4_DispSize.width;
    if (out_h) *out_h = VC4Base->vc4_DispSize.height;
    ReleaseSemaphore(&VC4Base->vc4_HVS3Lock);
}


void HVS3_Init(struct VC4Base *VC4Base)
{
    struct ExecBase *SysBase = VC4Base->vc4_SysBase;
    HVS3CoreIO io;
    io.ctx = VC4Base; io.write = c_write; io.buddy_free = c_buddy_free; io.kernel = c_kernel;
    VC4Base->vc4_HVS3SmoothKernel = 0;
    hvs3_init(&VC4Base->vc4_HVS3, &io, 0, 0);
    InitSemaphore(&VC4Base->vc4_HVS3Lock);
    VC4Base->vc4_LastBoard = NULL;
    VC4Base->vc4_HVS3Iface.version = HVS3_IFACE_VERSION;
    VC4Base->vc4_HVS3Iface.size = sizeof(HVS3CardIface);
    VC4Base->vc4_HVS3Iface.card = VC4Base;
    VC4Base->vc4_HVS3Iface.set_channel = i_set_channel;
    VC4Base->vc4_HVS3Iface.status = i_status;
    VC4Base->vc4_HVS3Iface.diag = i_diag;
    VC4Base->vc4_HVS3Iface.caps = HVS3_CAP_SCALED | HVS3_CAP_YUV | HVS3_CAP_TPZ;   /* B7 scaled, B10 I420, B13 TPZ */
    VC4Base->vc4_HVS3Iface.capture = 0;
    VC4Base->vc4_HVS3Iface.underflow = 0;
    {   /* diagnostics start at zero; B5: no blank wait (NOWAIT) */
        ULONG i;
        for (i = 0; i < HVS3_D_CORE; ++i) VC4Base->vc4_HVS3Diag[i] = 0;
        VC4Base->vc4_HVS3Diag[HVS3_D_MODE] = 2;
    }
}

/* Vector -42. VC4 only: VC6 keeps upstream behaviour. */
const HVS3CardIface *HVS3_GetInterface(REGARG(ULONG version, "d0"), REGARG(struct VC4Base *VC4Base, "a6"))
{
    if (version != HVS3_IFACE_VERSION || VC4Base->vc4_VideoCore6 ||
        VC4Base->vc4_ActivePlane == (ULONG)-1) return NULL;
    return &VC4Base->vc4_HVS3Iface;
}

/* diagnostics for tools: counters and queue, read-only copy */
const HVS3Core *HVS3_Core(struct VC4Base *VC4Base) { return &VC4Base->vc4_HVS3; }
