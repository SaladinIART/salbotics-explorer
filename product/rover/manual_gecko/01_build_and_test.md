# Chapter 1: Build and test the Salbotics Gecko

**What you will have at the end:** a Gecko that holds itself on a steel wall, climbs, turns on the spot, and stops
by itself if it starts to slide.

**Size and mass:** 220 x 175 x 110 mm and about 1.04 kg (Calculated, CAD).
**Time:** about 3 hours (Assumption).
**Tools:** 2.5 mm hex key, small screwdriver, a spring scale or kitchen scale, a steel sheet or a steel door at
least 2 mm thick, the safety line.

**Safety first:** the magnet is strong.
- It snaps onto steel from a few centimetres. Keep fingers off its face and away from the wall when you place the
  Gecko.
- Keep it away from phones, cards and watches.
- Never drive the Gecko on a wall without the safety line tied above it.

## 1.1 Why: a magnet that never touches the wall

The Gecko needs the wall to press its wheels hard enough that their grip holds its weight with a safety factor of
2.5. With rubber on painted steel (grip 0.5, Assumption) that is about 51 N of pull for its 1.04 kg.

The magnet module is two N52 magnets on a steel keeper. Together they make a horseshoe, whose flux runs through the
wall from one magnet to the other. It sits 5 mm off the wall, so it rides over paint and 3 mm welds without
touching.

| | Value | Where it comes from |
|---|---|---|
| Magnet pull at 5 mm | 60.6 N | Calculated (a simple magnetic circuit) |
| Pull needed for the drawn Gecko | 50.8 N | Calculated (weight, grip, safety factor 2.5) |
| Pull at 3 mm / 8 mm | 85.9 N / 39.4 N | Calculated |
| Wheels | four 60 mm, on N20 gearmotors | Calculated / Design |
| Weld it can cross | 3 mm (a 60 mm wheel climbs about 3.2 mm) | Calculated |
| Top speed | about 0.32 m/s at the firmware's cap | Calculated (firmware) |
| Safety line | 2 mm Dyneema, 23 times the pull of a 30 cm fall | Calculated / Supplier-published |

![The Gecko from below](img/gecko_underside.png)

## 1.2 Build

1. **Chassis plate:** the 3 mm aluminium plate. It must not be steel: steel there would pull the magnet's flux
   away from the wall.
2. **Motors and wheels:** four N20 gearmotors in their brackets under the plate, wheels pushed onto the shafts.
3. **Magnet module:**
   - Glue the two magnets onto the steel keeper, north and south facing out. They will snap together: slide them,
     never let them jump.
   - Bolt the keeper to the module holder.
   - Bolt the holder into the belly bay on four spacers, with stainless steel screws. Check the gap with a 5 mm
     drill shank: the magnets must clear it.
4. **Brain:** the carrier board with its two motor drivers on top of the plate, and the pack on its tray above.
5. **Module plug:** plug the module's lead into the bay connector. Without it the Gecko will not drive.

## 1.3 Set up

1. On the console: `service`, then `chassis crawler`, then restart.
2. `status` shows a line like `crawler | not on a wall` and `module fitted`.
3. Turn each wheel a full turn by hand with `cal` (the encoder counts: about 4200 per wheel turn, Assumption).

## 1.4 Test on a wall

Tie the safety line above the test area first.

| Test | How | Expected | Measured |
|---|---|---|---|
| Hold | place it on the wall, nose up | it stays; `status`: `on the wall`, heading about 0 | |
| Pull | spring scale on the belly, pull straight off | lets go at about 60 N | |
| Climb | `go 50` | climbs 50 cm | |
| Down | turn it nose down, `go 30` | drives down at half speed | |
| Turn on the spot | `turn 90` | turns; the heading reads about 90 | |
| Weld | drive over a 3 mm weld bead | crosses without touching the magnet | |
| No module | unplug the module lead, `go 10` | refuses: `no adhesion module` | |

## 1.5 Fault cards

| You see | Likely cause | Fix |
|---|---|---|
| `no adhesion module` | the module's lead is not plugged into the bay | plug it in |
| `Wheels stopped; the tether holds it` | it slid or fell: wet, oily or thin steel, or a gap over 5 mm | check the wall and the gap; it waits 1 s, then moves are allowed again |
| it slides slowly down | the wall is thinner than 2 mm, or painted thickly | test on thicker steel; measure the pull |
| the wheels spin but it does not climb | dust or oil on the wall | clean the wall: the grip sets everything |
