/* HVS3 in VideoCore.card, see hvs3_card.c and SPEC-HVS3 */
#ifndef HVS3_CARD_H
#define HVS3_CARD_H
#include <exec/types.h>
#include <common/compiler.h>
#include "hvs3_core.h"
struct VC4Base;
void  HVS3_Init(struct VC4Base *VC4Base);
const HVS3CardIface *HVS3_GetInterface(REGARG(ULONG version, "d0"), REGARG(struct VC4Base *VC4Base, "a6"));
/* SetPanning list builder (vc4.c), card lock held */
ULONG HVS3_ListAlloc(struct VC4Base *VC4Base, ULONG upstream_words, int *with_apps);
ULONG HVS3_Emit(struct VC4Base *VC4Base, ULONG at, int with_apps);
/* B5: write DISPLIST1 = pos, retire the old list (R1); wait_shown: P96 */
void  HVS3_Present(struct VC4Base *VC4Base, ULONG pos, ULONG old, int wait_shown);
/* vc4.c: rebuild the list from the last panning, card lock held */
void  VC4_Rebuild(struct VC4Base *VC4Base);
#endif
