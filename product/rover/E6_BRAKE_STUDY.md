# Explorer 6: does a spring brake fit? (CP-N8, H10)

**Status: a paper study. Nothing was bought, drawn or built. H10 (rolling away on a slope after the e-stop) stays open.**

## Answer

**No, not on this robot's motors.** A ready-made spring brake is strong enough many times over, but it has nothing to grip:

- the motor's own shaft is 2 mm thick, and the encoder's magnet already sits on its rear end;
- behind the two middle motors there are 10.9 mm to the rocker arm, and the thinnest suitable brake needs 20.5 mm;
- the gearbox's output shaft is used up by the wheel hub.

A brake is therefore a **v2 item, chosen together with the motor**. Buying a motor that already has the brake inside is the
usual way in industry too: a hoist motor comes with its brake, it is not added later.

## What the brake must hold

20 deg slope, 11.93 kg, no gearbox losses counted (Calculated).

| Braked wheels | At each wheel | At each motor shaft (70:1) | Motor shaft with a margin of 2 | Tyre grip needed |
|---|---|---|---|---|
| 6 | 0.43 N.m | 6.1 mN.m | 12 mN.m | 0.36 |
| 4 | 0.65 N.m | 9.2 mN.m | 18 mN.m | 0.55 |
| 2 | 1.29 N.m | 18 mN.m | 37 mN.m | 1.09: **the tyres would slide** |

The simulator's tyre grip is 0.8 (Assumption: rubber on dry concrete). So **four brakes is the least**, and six if the floor is
wet or dusty. The margin of 2 is a Design choice.

## Real parts looked at (2026-12-27)

All three grip when the power is off, and need power all the time the robot drives.

| Brake | Holds | Bore | Size | Mass | Coil | Fits? |
|---|---|---|---|---|---|---|
| [Miki Pulley BXW-01-10H](https://www.mikipulley.co.jp/en/electromagnetic-clutches-brakes/offbrakes/holding/bxw-h) | 0.24 N.m | 5 mm | largest radial size in its table 37 mm; length not clear | 0.2 kg (read from the table, check) | 12 V, 5 W | motor side: 13 times the need, but the shaft is 2 mm |
| [Ogura MCNB-T type 3](https://ogura-clutch.com/files/pdf/MCNB-T%20Spec%2001.pdf) | 0.32 N.m | 8 mm | 35 x 20.5 mm | 0.1 kg | 12 V, 3.3 W | motor side: 17 times the need, but the shaft is 2 mm |
| Ogura MCNB-T type 10 | 1.37 N.m | 10 mm | 52 x 20.5 mm | 0.25 kg | 12 V, 4 W | wheel side: strong enough, but no free shaft and no room beside the hub |

Supplier-published, except "Fits?" (Calculated, against the CAD). The ETC MNB series was read too: its smallest holds 2 N.m, is
85 mm wide and needs 24 V, so it is too big. **No price was found** for any of them; these are quote-only parts.

Four type 3 brakes would add 0.4 kg and draw about 13 W while driving; four type 10 brakes 1.0 kg and 16 W (Calculated).

## Motors with their own brake, looked at on 2026-12-30

**Owner, 2026-12-30: this version keeps the Pololu 37D 70:1 (D-037).** No ready-made motor was found that holds by itself and still does the job.

Today's motor: 210 g, about 14 kg.cm at the driver's 3 A limit (Calculated), holds nothing without power. Figures below are
Supplier-published unless marked; rows marked "search summary only" were not read on the seller's own page. No maker was asked.

| Type | Holds without power | Mass each | Why not now |
|---|---|---|---|
| [Worm gear motor 5840-31ZY, 49:1](https://precisionminidrives.com/product/31mm-worm-reduction-motor-with-encoder-115mm-type-model-nfp-5840-31zy-en), 12 V, encoder, USD 31 | probably, not guaranteed | about 355 g | too weak for the kerb, see below |
| [56 mm planetary with a power-off brake, 1.5 N.m](https://www.twirlmotor.com/56mm-12v-dc-gear-motor-with-brake/), 12 or 24 V | yes | about 1.75 kg (Calculated: carton net weight / 12) | six add about 9 kg |
| [36 mm planetary, brake as an option](https://www.directindustry.com/prod/dongyang-city-dongzheng-motor-co-ltd/product-209469-2163947.html) | yes, if ordered so (search summary only) | not found | right size, but no brake torque, length or price found |
| [Joint motor RMD-X4 (12.5:1)](https://openelab.io/products/myactuator-x4-10-l-actuator), 24 V (search summary only) | no: this size is listed without a brake | 0.33 kg | hundreds of US dollars each, and another battery |

The worm gear motor came closest. Why it still fails:

- **Kerb:** 25 kg.cm at 6.5 A becomes about 11 kg.cm at the driver's 3 A (Calculated, straight line), against about 14 today, and six of them
  add about 0.9 kg. The kerb had only about 10 % to spare, so by this sum it is lost.
- **Data:** [another seller](https://microdcmotors.com/product/12v-24v-high-torque-low-speed-dc-motor-with-encoder-self-locking-model-nfp-5840-31zy-en) lists the same model with 2.6 kg.cm at 54:1, where the first gives 8 kg.cm at 49:1. The slope needs about 6.5 kg.cm at
  the higher mass (Calculated, with the assumed drag).
- **Holding:** shock and vibration can make a worm slip, so it should not be the only thing that holds
  ([Machine Design](https://www.machinedesign.com/mechanical-drives/self-locking-worm-gears-fact-or-fiction), search summary).

**For the next version:** ask makers for a 36 to 42 mm planetary motor with a power-off brake fitted at the factory, after the one-wheel
test has shown the real torque. The brake sits on the motor shaft, so 18 mN.m each is enough with four of them (table above).
**Check with any motor that locks:** a motor or brake that fails then drags a locked wheel, so the dead-motor rules must be worked out again.

## What to do instead

1. **Now, no parts:** keep the rules in `E6_SAFETY.md`: STOP first on a slope, chocks when parked, nobody below the robot.
2. **v1.1 or later, small:** let K1's spare contact short the motors when it drops. It does **not** hold the robot, it only slows
   it: 0.31 m in 3 s, where coasting passes 3 m (Simulated, 20 deg). Not decided.
3. **v2:** choose a motor that holds by itself: one with a built-in power-off brake, or a worm gearbox that cannot be turned from
   the wheel side. Both change the arms, the mass and the top speed, so they belong with the one-wheel test's results.

## Not known

- Whether the gearbox's own drag holds more than the 0.17 N.m a wheel assumed so far: the one-wheel bench measures it.
- Heat of a brake coil held on for hours beside the motor.
