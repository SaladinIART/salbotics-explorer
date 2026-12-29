# Explorer 6: which process for which part, and what to buy in sets

Paper study, 2026-12-28. **Nothing was ordered and no shop has been asked.** Shop limits come from the shops' own pages,
read on that day; which process costs least is a Design judgement until there are quotes. What is still wrong or hard
in the parts themselves is in [E6_MANUFACTURING.md](E6_MANUFACTURING.md).

## 1. The idea in four lines

- **Laser cutting** is the cheapest way to make a flat part. Use it for every outline.
- **Bending** turns a flat part into a stiff one without machining, up to what a shop's press can bend.
- **Boring and turning** cost the most for each part. Pay for them only where a bearing sits.
- **Screws, bearings, spacers and pins are standard parts.** Never make what can be bought.

## 2. Process for each part

| Parts | Pieces | Cheapest sensible process | Why not another one |
|---|---|---|---|
| Arms, their doublers and tube plates, servo plates, balance bar (4 mm) | 35 | Laser only; drill or ream the few fitted holes | Milling gives nothing extra on a flat plate |
| Body tray and wall doublers (2 mm), deck (1.5 mm) | 4 | Laser and bend | Milling a box would throw most of the metal away |
| Wheel brackets (3 mm) | 6 | Laser and bend | As above. The bend order needs the shop's word |
| **Wheel plates (7 mm, one bend)** | 6 | **Ask for two prices: bent, and milled from a block** | See section 3 |
| Bearing pads and their doublers (6 mm) | 12 | Laser the outline, ream the 22 mm seat | Turning a square plate needs a special chuck |
| Hub rings (10 mm) | 8 | Laser the outline, then bore each hub **bolted together** | Bored one by one, the two bearings would not line up |
| Steering clamps (26 x 11.5 mm, D-051) | 4 | Turn from 26 mm bar, then mill one pocket, the slit and the kerf | A print would creep, and lose its grip |
| Clamp posts (20 mm) | 2 | Saw from flat bar, mill, bore, slit | Too thick for the laser cutters listed below |
| Balance bar bracket (5 mm) | 1 | Laser, then tap 5 threads | |
| Box tubes | 8 | Saw and drill by hand with a printed guide | A tube laser is not worth it for 8 short pieces |
| Pivot tubes, knee pins, damper pins, bogie bolts | 12 | Turn, **all in one order** | One set-up fee instead of four |
| Sensor caps, sensor and plug brackets | 8 | 3D print in PETG | They carry no load |

The flat parts use **nine thicknesses** (1.5, 2, 3, 4, 5, 6, 7, 10 and 20 mm). Each one is another sheet to buy and another
set-up. The 5 mm sheet is needed for one small bracket: ask the shop for an offcut, or make it from 4 mm with a 1 mm
washer (four threads fewer turns: check first).

## 3. The one part that decides the choice of shop

The wheel plate is 7 mm thick, and that is the problem:

| Shop (its own page) | Aluminium cutting | Aluminium bending |
|---|---|---|
| [JLCCNC](https://jlccnc.com/capabilities/sheet-metal-fabrication) | 5052 from 0.5 to 6.0 mm | offered, limit not stated |
| [Xometry Asia](https://xometry.asia/en/laser-cutting/) | 1.0 to 6.0 mm | not on that page |
| [Toyomi, Malaysia](https://www.toyomi.com.my/services/sheet-metal-services/) | up to 10 mm | **up to 5 mm** |

So none of these three says it can both cut and bend it. Three ways out, for the owner to choose after two quotes:

1. **Find a shop that bends 7 mm** at the radius it needs. Lightest and probably cheapest, if it can be done.
2. **Mill it from 6061 block.** No bend, no crack, accurate holes. About 160 g of a 900 g block is left (Calculated), so
   most of the price is machine time.
3. **Two flat plates and a corner block, screwed.** Laser and drill only. It needs a new design and a new strength sum.

## 4. Where to ask

Asked for nothing yet. What the pages say:

| Shop | Offers | Good for |
|---|---|---|
| [U-Metal, Bayan Lepas, Penang](https://www.u-metal.org/) | Laser, bending, milling and turning; lists 5052 and 6061; "from a single prototype" | **One shop for almost everything.** Ask here first |
| [Lasertech, Senai, Johor](https://www.lstmetal.com.my/) | Laser, bending, milling; [turning](https://www.lstmetal.com.my/services/cid/0/sid/15523/) in aluminium, prototypes and small batches | The second quote |
| [Toyomi](https://www.toyomi.com.my/services/sheet-metal-services/) | Laser to 10 mm, bending to 5 mm | The 1.5 to 4 mm sheet set and the 10 mm rings |
| [JLCCNC](https://jlccnc.com/capabilities/sheet-metal-fabrication) | Laser and bending to 6 mm | A price to compare; shipping and tax come on top |

**Three packages, not forty parts:** (1) all sheet parts, laser and bent; (2) all boring and milling, with the parts already
bolted and pinned together; (3) all turned parts.

## 5. What to buy in sets

| What | Set | Note |
|---|---|---|
| M3 socket screws and nuts, stainless | 300 pieces, RM 23.00 ([Knight Auto](https://www.knightauto.com.my/index.php?cat=Bolt-Nut&cid=571126&lang=en&ws=ourproducts), 2026-12-28) | Check the lengths in the box |
| M3 button heads and nuts, stainless | 320 pieces, RM 14.00 (same page) | The robot uses about 130, 4 to 12 mm long |
| M4 socket screws and nuts, stainless | 200 pieces, RM 22.00 (same page) | The long ones (35 and 40 mm) are probably not in it |
| Standoffs M3 | One mixed brass set | 6, 8, 10, 20 and 35 mm are needed |
| Bearings 608, 6201 | By the ten, one maker | The list has single prices; ask for the price at ten |
| Angle sensors AS5600 | Pack of 10 (already in the list) | 3 needed: 7 spares, or share with another robot |
| Wire, sleeve, heat-shrink, ties | One order for all colours | |

**Buy these one by one, not from a set:** the arm bearings 61905 (their maker's sheet must show at least 4.6 kN), the
shoulder bolts, the countersunk and long screws, the dowel pins and the locknuts. A set's screws have no stated strength,
so they are for boards and covers, not for the arms.

## 6. Mistakes found in the cost list

| What | Was | Now |
|---|---|---|
| 14 small kingpin spacers | priced like a shim set, RM 15.00 each: RM 210.00 | RM 1.50 each: RM 21.00 (Assumption) |
| Two spare titanium bolts | RM 160.00 | none: a made-to-order part is ordered again if it breaks |
| **All hardware**, 28 December | **RM 1043.38** | **RM 694.38** |
| Posts under the servo plates | 8 counted, but there are 16 (4 on each of 4 corners) | 16 |
| **All hardware**, 29 December, with the steering clamps' screws | RM 694.38 | **RM 703.78** |

These are assumed prices, not quotes.
