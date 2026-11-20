/* HVS3 card core: portable logic of the card side (no AmigaOS calls).
 * Channel copies and validation (C2, C4), second list allocator in SRAM
 * 0x400-0xFFF (C6), deferred retirement R1 (C5), generations.
 * It never reads the HVS SRAM (C8): it only writes through io.write. */
#ifndef HVS3_CORE_H
#define HVS3_CORE_H
#include <stdint.h>
#include "hvs3_iface.h"

#define HVS3_AREA2_FIRST  0x400u
#define HVS3_AREA2_END    0x1000u          /* B6: ring of lists of any size in 0x400-0xFFF */
#define HVS3_AREA2_LIVE   64u              /* lists alive in the ring (on screen + retiring) */
#define HVS3_INVALID      0xffffffffu
#define HVS3_RETIRE_MAX   64u
#define HVS3_RETIRE_US    900000u          /* R1 fallback */
#define HVS3_RETIRE_FRAMES 2u

typedef struct HVS3CoreIO {
    void *ctx;
    void     (*write)(void *ctx, uint32_t word, uint32_t value);   /* SRAM word */
    void     (*buddy_free)(void *ctx, uint32_t handle);           /* upstream allocator */
    uint32_t (*kernel)(void *ctx, uint32_t filter);              /* B7: SRAM word of a scaling kernel */
} HVS3CoreIO;

typedef struct HVS3Retire {
    uint32_t handle, frame, usec, gen;
} HVS3Retire;

typedef struct HVS3Core {
    HVS3CoreIO io;
    uint32_t out_w, out_h;
    uint32_t ch_words[HVS3_CHANNELS];
    uint32_t ch_lbm[HVS3_CHANNELS];      /* B7: LBM words needed by the scaled planes */
    uint32_t ch[HVS3_CHANNELS][HVS3_MAX_WORDS_CH];
    /* ring, oldest first: blocks are freed in the order they were allocated
     * (R1 retires lists in publication order) */
    uint16_t live_off[HVS3_AREA2_LIVE], live_len[HVS3_AREA2_LIVE];
    uint8_t  live_freed[HVS3_AREA2_LIVE];
    uint32_t live_n;
    HVS3Retire q[HVS3_RETIRE_MAX];
    uint32_t qn;
    uint32_t gen_shown, gen_retired, flags;
    uint32_t counters[8];      /* diagnostics: see HVS3_C_* */
    uint32_t ch_yuv[HVS3_CHANNELS];      /* B13: I420 records per channel (each may emit up to 4 words more) */
} HVS3Core;

enum { HVS3_C_LISTS, HVS3_C_AREA2, HVS3_C_REAPED, HVS3_C_REJECTED,
       HVS3_C_HIDDEN, HVS3_C_FALLBACK_US, HVS3_C_QFULL, HVS3_C_SETS };

void     hvs3_init(HVS3Core *c, const HVS3CoreIO *io, uint32_t out_w, uint32_t out_h);
/* returns 0 or HVS3_ERROR|code; on error the channel is unchanged */
uint32_t hvs3_set_records(HVS3Core *c, uint32_t channel, const uint32_t *r, uint32_t n);
uint32_t hvs3_validate(const HVS3Core *c, const uint32_t *r, uint32_t n);
uint32_t hvs3_app_words(const HVS3Core *c);
/* writes OVERLAY then PIP records at SRAM word `at`; returns the next word */
uint32_t hvs3_emit(HVS3Core *c, uint32_t at);
/* list block from area 2 (handle compatible with BUDDY_OFFSET/BUDDY_SIZE);
 * HVS3_INVALID when the ring has no room until older lists pass R1 */
uint32_t hvs3_alloc_list(HVS3Core *c, uint32_t words);
int      hvs3_can_alloc(const HVS3Core *c, uint32_t words);
int      hvs3_is_area2(uint32_t handle);
/* the list `old` left the screen when generation `gen` was published */
void     hvs3_retire(HVS3Core *c, uint32_t old, uint32_t frame, uint32_t usec);
/* frees lists that passed R1; returns how many */
uint32_t hvs3_reap(HVS3Core *c, uint32_t frame, uint32_t usec);
/* a new list is on screen: returns its generation */
uint32_t hvs3_published(HVS3Core *c);
#endif
