# Explorer 6: lighter motors and wheels (CP-M7 shortlist)

Internal page for the owner's decision on the mass target (D-033: 7.5 kg). Nothing is bought by the assistant.
Labels: Calculated / Supplier-published / Assumption, as everywhere else. Pages read 2026-11-28.

> **Outcome (D-037, amended 2026-11-28):** Pololu's pages give the 25D gearbox a 4 kg.cm continuous-load limit;
> the 20 deg slope needs about 4.3 kg.cm per wheel at 9.1 kg, so neither 25D ratio passes. The owner kept the
> 37D 70:1 (10 kg.cm continuous). The 9.1 kg target is withdrawn; 3 mm heads and a 1.5 mm deck go ahead.

## Where the mass stands

- CAD with allowances: **9.73 kg** (Calculated, `cad/rover/out/rover2_checks.json`), **2.23 kg over 7.5 kg**.
- Pockets (CP-M5 / M6) took 10.02 -> 9.73 kg (293 g, Calculated). The rest of the plate structure has little
  left to give in the CP-M4 maps.
- Motors 6 x 210 g = 1.26 kg and wheels 6 x 130 g = 0.78 kg, both Assumption (CP-R3). Together 2.04 kg:
  **less than the gap**, so no motor and wheel swap alone reaches 7.5 kg.

## Motors

Need today (Calculated, `sim/out/rover2_check.json`): 14.5 kg.cm stall and 104.9 rpm no-load per wheel at 9.73 kg.
Pack factor 0.926 (25.0 / 27 kg.cm for the 37D on the 3S pack, Calculated).

| Option | Mass | Stall at 12 V | No-load at 12 V | On the pack, at the lighter mass | Saves (6 motors) |
|---|---|---|---|---|---|
| Today: Pololu 37D 70:1 encoder (#4754) | 205 g (Supplier-published; 210 g used) | 27 kg.cm (Supplier-published) | 150 rpm (Supplier-published) | x1.72 torque (Calculated) | - |
| **Pololu 25D HP 75:1 encoder (#4846)** | about 104 g (Assumption: the LP 75:1 page's figure) | 22 kg.cm (Supplier-published) | 130 rpm (table row, header not confirmed) | 20.4 / 13.5 kg.cm = x1.51; about 120 rpm (Calculated) | about 640 g (Calculated) |
| Pololu 25D HP 99:1 encoder (#4847) | 104 g (Supplier-published) | 29 kg.cm (Supplier-published) | 100 rpm (Supplier-published) | x2.0 torque, but about 93 rpm: under the 104.9 rpm need (Calculated) | about 640 g (Calculated) |

- "At the lighter mass": the stall need scaled with mass, 14.5 x 9.09 / 9.73 = 13.5 kg.cm (Calculated, hand
  scale; re-run `sim/rover2_check.py` with the new motor before deciding).
- Pick for a trial: **25D HP 75:1**. It keeps the speed and has a 1.5 x torque margin; the 99:1 is the fallback
  if the bench shows the 75:1 short on the kerb.
- What changes: 4 mm shaft (today 6 mm D), so new wheel hubs; a 25 mm motor boss and face pattern in the knuckle;
  the knuckle drop and motor-to-tyre gaps re-checked. Stall current 5.0 A (Supplier-published) is still over the
  MDD3A's 3 A, as with today's motor (current-limit in firmware, as now).
- Still over after the motor swap: 9.73 - 0.64 = **about 9.09 kg, 1.59 kg over 7.5 kg** (Calculated).

## Wheels

- No 130 mm wheel lighter than the 130 g used was found. The common 130 x 59 mm foam-core wheels with a 12 mm hex
  are listed at **160-173 g each** with hub (Supplier-published): the 130 g Assumption may be light by 30-40 g
  per wheel, so **the real robot may be 0.2 kg heavier**. Weigh one before ordering six.
- A lighter wheel needs a different build (a printed hub with a thin moulded or printed tyre): Assumption only,
  not sourced; a bench weigh-in and a kerb grip test would decide it.

## For the owner

The 7.5 kg target is not met by pockets, a motor swap or wheels. The choices are:

1. **A new target of about 9.1 kg** with the 25D HP 75:1 motors (about 9.7 kg if the motors stay).
2. **Keep 7.5 kg** and redesign the heaviest structure (heads 0.97 kg, tray 0.84 kg, knuckles 0.79 kg,
   Calculated), which undoes part of the CP-M3b/c stiffening (D-034, D-035).

## Sources

- [Pololu 37D 70:1 with encoder, #4754 specs](https://pololu.com/product/4754/specs)
- [Pololu 25D HP 99:1 with encoder, #4847 specs](https://www.pololu.com/product/4847/specs)
- [Pololu 25D HP 75:1 with encoder, #4846 specs](https://pololu.com/product/4846/specs)
- [Pololu 25D LP 75:1 with encoder, #4886 specs (mass figure)](https://www.pololu.com/product/4886/specs)
- [Pololu 12 V HP 25D table](https://www.pololu.com/category/186/12v-high-power-hp-25d-mm-gearmotors)
- [130 x 59 mm off-road wheel, 12 mm hex, 173 g](https://kitsguru.com/products/130mm-large-and-60mm-width-off-road-robot-rubber-wheel-blue)
- [All-terrain robot wheel 130 x 59 mm (pair)](https://ca.robotshop.com/products/all-terrain-robot-wheel-130-x-59-mm-pair)
