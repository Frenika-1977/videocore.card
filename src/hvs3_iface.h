/* HVS3: interface between VideoCore.card (only writer of the HVS display list)
 * and its clients (hvs.library 3, test tools). SPEC-HVS3 rules C1-C10.
 * Exported by the card through vector -42: HVS3_GetInterface(version d0),
 * card base in a6. NULL = version not supported, VC6 or card not ready. */
#ifndef HVS3_IFACE_H
#define HVS3_IFACE_H
#include <stdint.h>

#define HVS3_IFACE_VERSION 3u   /* distinct from HVS2 hooks (1): an old hvs.library gets NULL */

#define HVS3_CH_OVERLAY 0u
#define HVS3_CH_PIP     1u
#define HVS3_CHANNELS   2u

/* One app plane = one HVS unity record of 7 words (RGBA8888, 1:1):
 *  [0] control: VALID | WORDS(7) | UNITY | format 7, optional pixel order,
 *      HFLIP, VFLIP, FIXED_ALPHA; nothing else
 *  [1] POS0: x, y (inside the output), alpha
 *  [2] POS2: width, height (>0, inside the output), alpha mode bits
 *  [3] scratch (the card writes it)
 *  [4] 0xc0000000 | bus address of the first visible pixel (Fast RAM)
 *  [5] scratch (the card writes it)
 *  [6] pitch in bytes (multiple of 4, >= 4*width)
 * Records contain no SRAM address. Clipping to the output is the client's job:
 * a record outside the output is rejected. */
#define HVS3_RECORD_WORDS     7u
#define HVS3_MAX_PLANES_CH    64u
#define HVS3_MAX_WORDS_CH     (HVS3_MAX_PLANES_CH * HVS3_RECORD_WORDS)

/* B7 (caps & HVS3_CAP_SCALED): scaled plane = 16 words (PPF both axes,
 * RGBA8888, as the HVS024 demo proved on hardware):
 *  [0] VALID | WORDS(16) | format 7, optional pixel order (no UNITY)
 *  [1] POS0: x, y (inside the output), alpha
 *  [2] POS1: width, height ON SCREEN (inside the output)
 *  [3] POS2: source width, height + alpha mode bits
 *  [4] scratch   [5] 0xc0000000 | bus address   [6] scratch   [7] pitch
 *  [8] LBM (the card writes it)
 *  [9] [10] PPF x / y: only bits 7:0 are read (initial phase), the card
 *      writes AGC and the scale from the sizes
 *  [11] scratch
 *  [12] filter: 0 smooth (Mitchell), 1 nearest; [13..15] the card writes
 *      the kernel addresses in [12..15]
 * Limits: each axis 2/3 <= on screen / source <= 16; the line buffer memory
 * (8 words per source pixel of width, rounded) of all scaled planes of both
 * channels must fit HVS3_LBM_WORDS, otherwise HVS3_E_LIMIT. */
#define HVS3_SCALED_WORDS     16u
#define HVS3_CAP_SCALED       1u
#define HVS3_CAP_CAPTURE      2u   /* B9: capture() through channel 2 + TXP */
#define HVS3_CAP_YUV          4u   /* B10: I420 planes, HVS3_YUV_WORDS records */
#define HVS3_CAP_UFLOW       16u   /* B14: underflow() reads / clears the HDMI channel status (DISPSTAT ch 1) */
#define HVS3_CAP_TPZ          8u   /* B13: I420 down to 1/16 (TPZ below 2/3); the card may emit up to 4 words more per I420 record */

/* B10 (caps & HVS3_CAP_YUV): I420 plane = 28 words, always scaled (PPF on luma and chroma, the layout of
 * Linux vc4_plane for YCBCR_YUV420_3PLANE on VC4):
 *  [0] VALID | WORDS(28) | format 8, optional pixel order (0 = U then V), no UNITY, no SCL bits
 *  [1] POS0: x, y, alpha       [2] POS1: width, height ON SCREEN      [3] POS2: luma source w, h + alpha bits
 *  [4] scratch                 [5] [6] [7] 0xc0000000 | bus of Y, U, V at the first visible pixel (4-aligned)
 *  [8] [9] [10] scratch        [11] [12] [13] pitch of Y, U, V
 *  [14] [15] [16] colour conversion (HVS3_CSC*_601 or _709)
 *  [17] LBM (the card)         [18..23] the card: PPF chroma H, V, context, luma H, V, context
 *  [24] filter 0 smooth, 1 nearest; [24..27] the card writes the kernels
 * Limits: luma 2/3 <= on screen / source <= 8 per axis (chroma is half: <= 16); LBM as HVS3_LBM_OF(sw). */
#define HVS3_YUV_WORDS        28u
#define HVS3_CSC0_601         0x00f00000u   /* ITU-R BT.601, limited range (Linux SCALER_CSC*_ITR_R_601_5) */
#define HVS3_CSC1_601         0xe73304a8u
#define HVS3_CSC2_601         0x00066604u
#define HVS3_CSC0_709         0x00f00000u   /* ITU-R BT.709, limited range (Linux SCALER_CSC*_ITR_R_709_3) */
#define HVS3_CSC1_709         0xf27784a8u
#define HVS3_CSC2_709         0x00072e1du
#define HVS3_LBM_FIRST        16384u   /* below: P96 plane and pointer (upstream) */
#define HVS3_LBM_END          49152u   /* VC4 LBM, 48K words (Linux vc4_hvs) */
#define HVS3_LBM_WORDS        (HVS3_LBM_END - HVS3_LBM_FIRST)
#define HVS3_LBM_OF(sw)       (((((sw) * 16u) + 63u) & ~63u) / 2u)

/* results: set_channel returns a generation (>= 1) or HVS3_ERROR | code */
#define HVS3_ERROR        0x80000000u
#define HVS3_E_ARGUMENT   2u
#define HVS3_E_RECORD     3u    /* a record failed validation (index in bits 15:8) */
#define HVS3_E_LIMIT      5u    /* too many words for the channel / list */
#define HVS3_E_STATE      9u    /* card has no list yet */
#define HVS3_E_TIMEOUT    10u   /* B9 capture: the TXP did not finish */

/* status flags */
#define HVS3_F_HIDDEN_SPACE 1u  /* C4: apps not shown, no room for the list */
#define HVS3_F_UNICAM       2u  /* Unicam list on screen, apps not shown */

typedef struct HVS3CardIface {
    uint32_t version, size;
    void *card;
    /* Replace the records of a channel (n_words multiple of 7, 0 = empty).
     * Synchronous: the card validates, rebuilds the whole list and switches
     * DISPLIST1 at the next vertical blank. Returns the generation shown. */
    uint32_t (*set_channel)(void *card, uint32_t channel, const uint32_t *records, uint32_t n_words);
    /* Every list the card publishes (app change or P96 SetPanning) gets the
     * next generation. shown: generation on screen. retired: every list with
     * generation <= retired is no longer read by the HVS (C5).
     * A buffer dropped by the set_channel that returned G may be reused once
     * retired >= G - 1. */
    void     (*status)(void *card, uint32_t *shown, uint32_t *retired, uint32_t *flags,
                       uint32_t *out_w, uint32_t *out_h);
    /* Present when size >= 24 (card B4+): timing diagnostics. op = HVS3_DIAG_*
     * bits; copies up to n words (HVS3_D_* layout) to out, returns the count. */
    uint32_t (*diag)(void *card, uint32_t op, uint32_t *out, uint32_t n);
    /* Present when size >= 28 (card B7+): HVS3_CAP_* */
    uint32_t caps;
    /* Present when size >= 32 and caps & HVS3_CAP_CAPTURE (card B9): one frame of the screen AFTER the HVS,
     * through HVS channel 2 and the transposer (TXP, writeback; Linux vc4_txp). The card copies the list on
     * screen (LBM of its scaled records moved to free LBM), composes it once on channel 2 and the TXP writes it
     * to dst (bus address, ARGB8888 bytes A,R,G,B per pixel, pitch multiple of 16). width/height = the output
     * size (status out_w/out_h). Returns the lines written (= height when complete) or HVS3_ERROR | code:
     * HVS3_E_ARGUMENT, HVS3_E_LIMIT (no free LBM for the copy: fewer scaled app planes), HVS3_E_STATE (no
     * list, channel 2 busy, TXP absent), HVS3_E_TIMEOUT. */
    uint32_t (*capture)(void *card, uint32_t dst_bus, uint32_t pitch, uint32_t width, uint32_t height, uint32_t timeout_us);
    /* Present when size >= 36 and caps & HVS3_CAP_UFLOW (card B14): the 6 status bits of
     * HVS channel 1 (HDMI) from DISPSTAT bits 21:16 = Linux SCALER_DISPSTAT_*(1): bit 0 EMPTY, 1 EUFLOW
     * (underflow: the HVS was late for a line), 2 ESLINE, 3 ESFRAME, 4 EOLN, 5 COBLOW. They stay set until
     * cleared. clear != 0: after the read the card writes 1 to them (write 1 to clear), channel 1 only;
     * nothing else is written. */
    uint32_t (*underflow)(void *card, uint32_t clear);
} HVS3CardIface;

#define HVS3_DIAG_RESET   1u    /* clear counters and maxima after the copy */
#define HVS3_DIAG_EXACT   2u    /* blank wait as upstream: line == height */
#define HVS3_DIAG_WINDOW  4u    /* blank wait: two reads with line >= height (B4 default) */
#define HVS3_DIAG_NOWAIT  8u    /* B5 default: write DISPLIST1 at once (latched by the HVS at
                                 * frame start); P96 SetPanning then waits for the frame counter */

/* diag words. "last" = the last set_channel; the waits also count P96 SetPanning */
enum {
    HVS3_D_CALLS,          /* set_channel calls that rebuilt the list */
    HVS3_D_LAST_LOCK_US,   /* waiting for the card semaphore */
    HVS3_D_LAST_DRAIN_US,  /* waiting for a free list slot / retire queue room */
    HVS3_D_LAST_WAIT_US,   /* waiting for the vertical blank (NOWAIT: P96 waits for the
                            * frame counter after the write; set_channel does not wait) */
    HVS3_D_LAST_WRAPS,     /* blanks that went by during that wait without being caught */
    HVS3_D_LAST_LINE_IN,   /* DISPSTAT1 line when the wait began */
    HVS3_D_LAST_LINE_OUT,  /* line when DISPLIST was written */
    HVS3_D_LAST_TOTAL_US,  /* whole set_channel inside the card */
    HVS3_D_MAX_LOCK_US, HVS3_D_MAX_DRAIN_US, HVS3_D_MAX_WAIT_US,
    HVS3_D_WAITS,          /* list switches (set_channel and P96) */
    HVS3_D_WAITS_MISSED,   /* EXACT/WINDOW: waits with an uncaught blank; NOWAIT: late
                            * writes (in the blank or across a frame start) */
    HVS3_D_WRAPS,          /* EXACT/WINDOW: uncaught blanks in total */
    HVS3_D_MAX_LINE,       /* highest line ever read while waiting */
    HVS3_D_MODE,           /* 0 window, 1 exact, 2 nowait */
    HVS3_D_TIMEOUTS,       /* waits given up after 200 ms (output stopped) */
    HVS3_D_CORE,           /* 8 core counters follow (HVS3_C_*) */
    HVS3_D_WORDS = HVS3_D_CORE + 8
};

#endif
