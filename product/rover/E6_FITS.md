# Explorer 6: fits and running gaps

Internal design page, written by `cad/rover/fits.py` (CP-E5a). Do not edit by hand.

## Owner decisions

1. The bearings run on ISO 7379 shoulder bolts (kingpins 8 x 12, bogie pivots 8 x 40, A2 by the magnet) and 8 mm ground silver-steel stub shafts (h6); the arm pivot moved to a 25 x 2 mm hollow shaft on 61905 bearings (owner, D-039: the cables run through it).
2. Bearing seats 16H7, reamed (the arm pivot 42H7, bored), with a low-strength bearing-retaining compound (Loctite 641).

## Fits (Calculated from ISO 286 and ISO 492)

| Fit | Hole | Shaft | Min clear um | Max clear um | Kind | Where and why |
|---|---|---|---|---|---|---|
| Bearing OD in the arm seat | 16H7 (reamed) | 16 bearing OD (P0) | 0 | 26 | clearance | 8 seats x 2 bearings: rear and front arms, bogies; 6 corner heads. With Loctite 641 (owner). |
| Pivot bearing OD in the arm hub | 42H7 (bored) | 42 bearing OD (61905, P0) | 0 | 36 | clearance | D-039: 4 seats x 2 bearings, the rear and front arm hubs. With Loctite 641: the 61905 has no flange, the compound and the inner-ring clamp hold it. |
| Pivot bearing bore on the hollow shaft | 25 bearing bore (P0) | 25 x 2 6061-T6 tube (Assumption: precision drawn, h9) | -10 | 52 | transition | D-039: fixed tube, the outer ring turns; the spacers clamp the inner rings, so the clearance does not let them creep. Measure the tube; Loctite 641 on the inner rings if it is loose. |
| Bearing bore on the shoulder bolt | 8 bearing bore (P0) | 8f9 shoulder (ISO 7379) | 5 | 49 | clearance | Kingpins and bogie pivots: the nut clamps the inner rings, so the clearance does not let them creep. |
| Hollow shaft in the rocker block | 25H7 (bored with the bar in place) | 25 tube (h9) | 0 | 73 | clearance | D-039: slide fit, then the slit closes on it with the M3 pinch bolt. |
| Kingpin / bogie-pivot thread in its hole | 6H7 (reamed) | M6 major diameter (6g: 5.794..5.974) | 26 | 218 | clearance | Locates the knuckle on the kingpin and the bogie pivot on the front arm; clamped by the nut. |
| Dowel in a match-reamed hole | 3H7 | 3m6 (ISO 8734) | -8 | 8 | transition | Transition: tapped home with a small hammer; comes out with a drift. |
| Motor boss in the knuckle | 12H8 (reamed) | 12 boss (Assumption: h9) | 0 | 70 | clearance | Wheel toe and camber (CP-E3 J10). Pololu gives no boss tolerance: measure. |
| Knee and damper pins in the eyes | 4.25 eye (Supplier drawing) | 4h8 pin | 200 | 318 | clearance | Clevis pins with e-clips; the play is the eye's own (Supplier-published 4.25). |

## Running gaps and stacks (Calculated, worst case)

| Gap | Made of | Nominal mm | Worst mm | Result | Held by |
|---|---|---|---|---|---|
| Tray wall to the rear hub | inner spacer 6 on the tube, through the wall and doubler (4); the hub may stand 0.69 proud of its bearings here | 2.0 | 0.53 | OK | the first inner spacer, from the block's face |
| Rear hub to the front hub | inner spacer 1; both hubs' rings bonded flush on this side | 1.0 | 0.79 | OK | the hub spacer |
| Pivot inner-ring stack under the circlip (play) | spacers and four 61905 (each 0 .. -0.12) from the block to the circlip groove | 0.0 | [-0.15, 0.73] | OK | a DIN 988 25 x 35 shim under the circlip, picked on assembly |
| Knuckle top to the corner head's lower bearing flange | inner spacer 0.9; ring faces flush | 0.9 | 0.82 | OK | the 0.9 inner spacer |
| Front arm to the bogie's inner bearing flange | sleeve 26.9 (turned) | 26.9 | 26.82 | OK | the sleeve on the bogie pivot |
| Inner rings of a bearing pair in a 4 + 4 mm seat (fit-up) | two 4 mm plates, two bearings | 0.2 | [-0.1, 0.74] | OK | a DIN 988 shim picked on assembly |
| Kingpin inner stack under the shoulder-bolt head (clamp) | 0.9 + 5 + shim + 5 + top shim vs the 12 mm shoulder | 0.1 | [-0.44, 0.4] | OK | the top shim, picked on assembly |

Set on assembly:

- Pivot inner-ring stack under the circlip (play): Fit the stack without a shim, measure the play under the circlip (up to 0.73 mm) and shim it out: the inner rings must not creep. If the circlip does not go in, face the 1 mm outer spacer.
- Inner rings of a bearing pair in a 4 + 4 mm seat (fit-up): Measure the plate pair: shim = pair - 7.8 mm (0.1 .. 0.5). Below 7.8 mm (thin plates) the upper flange stands off up to 0.1 mm; the retaining compound holds it, and the running gaps above do not change (they ride on the inner rings).
- Kingpin inner stack under the shoulder-bolt head (clamp): Fit without the top shim, measure how far the shoulder stands below the upper inner ring, then shim so the head clamps the rings (the stack 0..0.3 longer than the shoulder).

## Tolerances used

| Item | Value | Label |
|---|---|---|
| sheet_4mm | 0.15 | Assumption: 4 mm 5052 sheet thickness +/-0.15 (EN 485-4 class; ask the supplier) |
| sheet_2mm | 0.1 | Assumption: 2 mm 5052 sheet thickness +/-0.10 (EN 485-4 class; ask the supplier) |
| sheet_10mm | 0.3 | Assumption: 10 mm plate thickness +/-0.30 (ask the supplier) |
| bow | 0.5 | Assumption: the bent tray wall bows or leans outward up to 0.5 at the hub's edge: check with a feeler |
| bond_flush | 0.05 | Design: the pivot bearings bonded with the hub's face down on a flat plate: flush within 0.05 |
| groove | 0.1 | Design: the circlip groove's position on the tube +/-0.10 (turned) |
| spacer | 0.05 | Assumption: turned or bought spacer length +/-0.05 |
| shim | 0.01 | Supplier-published: DIN 988 shim thickness, about +/-0.01 on the thin sizes |
| flush | 0.03 | Assumption: a bearing's inner and outer ring faces flush within 0.03 |
| shoulder_l | 0.25 | Supplier-published: ISO 7379 shoulder length +/-0.25 |
| pin_eye | 0.05 | Assumption: the actuator / damper eye bore 4.25 +/-0.05 (Supplier drawing gives no tolerance) |
| gap_min | 0.2 | Design: a running gap must stay at least 0.2 mm in the worst case |

## Checks

| Check | Result |
|---|---|
| bearing_seat_is_slide_fit | OK |
| running_gaps_worst_case_ok | OK |
| kingpin_nut_clears_tyre | OK |
| every_input_labelled | OK |
