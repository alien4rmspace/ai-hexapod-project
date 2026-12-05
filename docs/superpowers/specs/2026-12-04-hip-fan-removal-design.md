# Hip lobes without the cable-loop fan: short design

Approved by the user in chat, 2026-12-04 ("Yes, go ahead").

## Why

The user asked what the hip lobes' fan is for, then chose to drop it: the body gets narrower and lighter, and the
coxa lead is zip-tied instead of running in a loop covered by the plates.

## Approaches considered

- **Rectangular hips** (the user's first idea). A rectangle holding all of today's lobe has its outer corners cut
  round by the legs' swing anyway (~+20 g); one no leg touches stops 30.4 mm out (~−9 g) and still uncovers 43 % of
  the cable loop. Not taken.
- **No fan, the lead rerouted through the hip pivot** (recommended at the time: the lead only twists there). A
  redesign of the coxa bracket and the bottom plate round the pivot. Not taken.
- **No fan, the lead zip-tied, its slack hanging free.** Chosen by the user.

## The design

- Each hip lobe is the r 22 collar (`BODY_HIP_COLLAR_R`: the coxa axle's nut slot, the case screws' pads) plus a
  small tab round the body-side tie's two slots, whose outer slot is 25.5 mm out, past the collar. Both plates
  share the outline, so the top plate has the tab too. The collar-to-tab inside corners stay rounded at
  `BODY_LOBE_FILLET_R`; the tab's outside corners stay square (the user keeps corners square).
- The lead keeps its two ties: through the bottom plate past the servo (`COXA_LEAD_TIE_X`) and on the bracket
  spine (`COXA_TIE_Z`). The slack between them hangs free. Its space (`COXA_LOOP_R` × `COXA_LOOP_DEG`) stays a
  keep-out, so the checks still catch any body or leg part placed there.
- Expected: plates 249 × 224 mm (from 249 × 249), about 33 g lighter for both (estimate before the rebuild).
- Built (builder's note): 249 × 246.5 mm. Every hip has the same bracket, so the tie is on the same side of each
  leg; at LR and RF that side faces straight out, and their tabs reach 11 mm past the collars. Dropping the
  body-side tie would give 224 mm but leave the servo's plug as the lead's only strain relief.

## Goals and limits

- Hard rows stay passing; twist stays at 3 × or more (`BODY_TWIST_GAIN_MIN`).
- Not analysed: the free slack's pinch risk where the bracket's horn and idler arms sweep over and under the plate
  edges. The user accepted it, with zip ties.

## Left to the builder

- The tab's size: the tie slots' rectangle grown so the slots keep `MIN_WALL` to the edge with margin.
- Every README and decisions-doc figure the rebuild changes.
