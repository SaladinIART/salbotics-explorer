# Explorer 6: fits and running gaps

Internal design page, written by `cad/rover/fits.py` (CP-E5a). Do not edit by hand.

## Owner decisions

1. The bearings run on ISO 7379 shoulder bolts (kingpins 8 x 20; the bogie pivots on a turned 12 mm bolt in 6201 bearings, D-039) and 8 mm ground silver-steel stub shafts (h6); the arm pivot moved to a 25 x 2 mm hollow shaft on 61905 bearings (owner, D-039: the cables run through it).
2. Bearing seats 22H7, reamed (the arm pivot 42H7 and the bogie 32H7, bored), with a low-strength bearing-retaining compound (Loctite 641).

## Fits (Calculated from ISO 286 and ISO 492)

| Fit | Hole | Shaft | Min clear um | Max clear um | Kind | Where and why |
|---|---|---|---|---|---|---|
| Bearing OD in the corner head seat | 22H7 (reamed) | 22 bearing OD (608, P0) | 0 | 30 | clearance | 6 corner heads x 2 bearings. With Loctite 641 (owner). |
| Pivot bearing OD in the arm hub | 42H7 (bored) | 42 bearing OD (61905, P0) | 0 | 36 | clearance | D-039: 4 seats x 2 bearings, the rear and front arm hubs. With Loctite 641: the 61905 has no flange, the compound and the inner-ring clamp hold it. |
| Pivot bearing bore on the hollow shaft | 25 bearing bore (P0) | 25 x 2 6061-T6 tube (Assumption: precision drawn, h9) | -10 | 52 | transition | D-039: fixed tube, the outer ring turns; the spacers clamp the inner rings, so the clearance does not let them creep. Measure the tube; Loctite 641 on the inner rings if it is loose. |
| Bogie bearing OD in the hub rings | 32H7 (bored) | 32 bearing OD (6201, P0) | 0 | 36 | clearance | CP-P1e: 2 seats x 2 bearings, against the bogie plate. With Loctite 641. |
| Bogie bearing bore on the turned bolt | 12 bearing bore (P0) | 12h6 seat (turned) | -8 | 11 | transition | The bolt is fixed and the outer rings turn: the nut clamps the inner rings. |
| Bogie bolt's spigot in the front arm | 10H7 (reamed) | 10h6 spigot (turned) | 0 | 24 | clearance | Locates the bogie on the front arm; the flange and the M10 nut hold it. |
| Bearing bore on the shoulder bolt | 8 bearing bore (P0) | 8f9 shoulder (ISO 7379) | 5 | 49 | clearance | Kingpins: the nut clamps the inner rings, so the clearance does not let them creep. |
| Hollow shaft in the rocker block | 25H7 (bored with the bar in place) | 25 tube (h9) | 0 | 73 | clearance | D-039: slide fit, then the slit closes on it with the M3 pinch bolt. |
| Kingpin thread in its hole | 6H7 (reamed) | M6 major diameter (6g: 5.794..5.974) | 26 | 218 | clearance | Locates the knuckle on the kingpin; clamped by the nut. |
| Dowel in a match-reamed hole | 3H7 | 3m6 (ISO 8734) | -8 | 8 | transition | Transition: tapped home with a small hammer; comes out with a drift. |
| Motor boss in the knuckle | 12H8 (reamed) | 12 boss (Assumption: h9) | 0 | 70 | clearance | Wheel toe and camber (CP-E3 J10). Pololu gives no boss tolerance: measure. |
| Knee and damper pins in the eyes | 4.25 eye (Supplier drawing) | 4h8 pin | 200 | 318 | clearance | Clevis pins with e-clips; the play is the eye's own (Supplier-published 4.25). |

## Running gaps and stacks (Calculated, worst case)

| Gap | Made of | Nominal mm | Worst mm | Result | Held by |
|---|---|---|---|---|---|
| Tray wall to the rear hub | inner spacer 6 on the tube, through the wall and doubler (4); the hub may stand 0.69 proud of its bearings here | 2.0 | 0.53 | OK | the first inner spacer, from the block's face |
| Rear hub to the front hub | inner spacer 1; both hubs' rings bonded flush on this side | 1.0 | 0.79 | OK | the hub spacer |
| Pivot inner-ring stack under the circlip (play) | spacers and four 61905 (each 0 .. -0.12) from the block to the circlip groove | 0.0 | [-0.2, 0.78] | OK | a DIN 988 25 x 35 shim under the circlip, picked on assembly |
| Knuckle top to the corner head's lower bearing | inner spacer 2.0; ring faces flush | 2.0 | 1.92 | OK | the 2.0 inner spacer |
| Damper cap to the bogie plate | the bolt's flange to collar (28, turned); the plate 4 mm inboard of the bearings | 4.0 | 3.3 | OK | the turned bogie bolt |
| Bogie bearing pair in its two 10 mm rings (fit-up) | two 10 mm rings, two 10 mm bearings | 0.0 | [-0.6, 0.36] | OK | the plate's shoulder and the retaining compound |
| Kingpin inner stack under the shoulder-bolt head (clamp) | 2 + 7 + 3 + 7 + top shim vs the 20 mm shoulder | 0.0 | [-0.54, 0.3] | OK | the top shim, picked on assembly |

Set on assembly:

- Pivot inner-ring stack under the circlip (play): Fit the stack without a shim, measure the play under the circlip (up to 0.78 mm) and shim it out: the inner rings must not creep. If the circlip does not go in, face the 1 mm outer spacer.
- Bogie bearing pair in its two 10 mm rings (fit-up): The sensor cap's base is relieved over the bearing; the thin nut clamps the inner rings on the collar whatever the rings' thickness.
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
