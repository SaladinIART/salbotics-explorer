# Rover base CAD (modular steel robot kit, D-021)

Standard base body for the modular robot kit: a 2 mm mild steel tray and top deck, 4 geared encoder motors, 65 mm
wheels, ESP32-S3, 2 motor drivers, power parts. Spec: `rover.json`. Plan: `product/rover/PLAN.md`.
3D viewer (private): [removed link]

```
"D:/Program Files/FreeCAD 1.1/bin/python.exe" cad/rover/build_rover.py
python sim/rover_sizing.py
```

![rover base](out/rover_base.png)
![parts as they come out of the box](out/rover_base_parts.png)

## Steel parts (CP-2, concept CAD, not built)

| Part | What it is | Mass (Calculated) |
|---|---|---|
| Tray | One sheet: floor, 2 side walls with 18 mm inward top lips, front and rear walls; corners open (1 mm gap) | 994 g |
| Top deck | Flat plate on the lips: M3 clearance holes on a 20 mm grid (73 holes), 24 mm cable hole, 10 deck bolts | 523 g |

- Bends: inner radius 2 mm (= thickness), flanges 18-45 mm (minimum 10 mm). Holes at least 6 mm from every bend
  tangent line (worst 6.0 mm, side-wall window).
- Motors bolt to the side walls through their gearbox face (2 x M3, 17 mm apart, 8 mm boss hole). Motor screw
  spacing and boss size are Assumptions: check against the bought motor before CP-3 sends drawings.
- Packs bolt to the top deck and to the front and rear walls (M3 grid, 20 mm pitch). The rear wall also carries the
  power switch cut-out.
- Bend order and the inward lips (they need a gooseneck punch) are for the steel shop to confirm at CP-3.

## Checks (`out/rover_checks.json`, all pass)

- No overlaps between parts (> 1 mm3).
- Wheels on the ground; ground clearance 16 mm; wheelbase 150 mm and track 200 mm match the spec.
- Mass: steel body 1,516 g, robot 2,309 g. CP-1's panel estimate (1,214 g body) was 25 % light; the sizing now uses
  the CAD mass (`rover.json` body.cad_mass_g), and CAD and sizing agree within 0.5 %.
- Centre of mass: x -0.2 mm, y -1.2 mm, z 37.9 mm (within 10 % of wheelbase and track from the middle).

## Quote pack for the steel shop (CP-3)

```
python cad/rover/quote_pack.py      # after build_rover.py
```

`out/quote/`: `tray_flat.dxf`, `deck_flat.dxf` (layer CUT = laser, layer BEND = bend lines), `tray.step`,
`deck.step`, `rover_steel_drawing.pdf` (3 pages, PNG previews `drawing_p1..3.png`), `flat_checks.json`.
Flat pattern: inside face up, all bends UP 90°, K = 0.38 (bend allowance 4.34 mm). Holes and slots come from
`features.py`, which `build_rover.py` also uses, so the drawing and the 3D model cannot drift apart.
Quote request text (English and Malay): `product/rover/QUOTE_REQUEST.md`.

![tray flat pattern](out/quote/drawing_p1.png)
