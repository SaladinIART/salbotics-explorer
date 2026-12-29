# Explorer 6: the motor battery and its charger (CP-N9, C4)

**Status: chosen by the owner on 2026-12-30 (D-054). Nothing is bought (hardware on hold, D-040).** The pack is first needed at bench stage 8;
the stages before it run on a bench supply.

## In short

- **The cells on the old list are not suitable.** Their page recommends about 2.5 A of discharge and says they have no protection
  circuit ([Cytron](https://my.cytron.io/p-3.7v-3350mah-18650-li-ion-battery), read 2026-12-27). The robot can ask 9 A of each cell.
- **Loose cells in plastic holders are out.** No current rating was found for such holders, not even for a well-known maker's.
- **New choice:** a welded 3S2P pack of high-current cells with a protection board and a balance lead, made up by a battery shop.
- **Charger:** [Cytron LIP-CR-B6AC](https://my.cytron.io/p-lip-cr-b6ac), a balance charger for 1 to 6 Li-ion cells, RM 95.00.

## The current each part can see

| Where | Current | Label |
|---|---|---|
| All six motors at the 3 A limit | 18 A from the pack, **9 A a cell** | Calculated |
| Until the 20 A fuse blows | 20 A from the pack, 10 A a cell | Calculated |
| The cell must be rated for | **15 A continuous or more** (1.5 times the fuse's share) | Design |
| The protection board must be rated for | **30 A continuous** (1.5 times the fuse) | Design |

It is the same rule as in a panel: the fuse must be the weakest part, and every cable and contact behind it stronger. With the old
board of 20 A the board and the fuse were equal, so nobody could say which one trips first.

## What to ask the battery shop for

- Six 18650 cells, new, all the same type, **at least 15 A continuous on the maker's own datasheet**. Sellers print bigger numbers:
  for one well-known cell (Molicel P28A) they give anything from 10 to 35 A. Ask for the datasheet.
- 3S2P, spot-welded, insulated ends, wrapped; 3S protection board, 30 A continuous, with balancing off or on as the shop advises.
- Main lead 14 AWG or thicker, no longer than needed; a 4-pin balance lead (JST-XH) brought out for the charger.
- Laid flat in one row: about 111 x 65 x 19 mm of cells (Calculated), so it fits the CAD's space of 123 x 77 x 25 mm with room for
  the board and the wrap. The mass stays about 330 g (Assumption), so the robot's weight does not change.
- Ready-made hobby LiPo packs were looked at too: [one 5000 mAh pack](https://readymaderc.com/products/details/gens-ace-3s-50c-5000mah-lipo-xt60)
  is 155 mm long and does not fit the tray, and soft LiPo cells are easier to damage in a classroom.

## Ready-made packs, compared again on 2026-12-30

The tray is 124 x 80 mm inside. Sizes and prices are Supplier-published by Cytron; fit and running time are Calculated.

| Pack | RM | Fits | Running time | Protection board | |
|---|---|---|---|---|---|
| Welded 3S2P 18650, 2500 to 2800 mAh cells | about 200 to 370 (Assumption) | yes | about 6 to 7 h | yes | **chosen** |
| [LiPo 3S 3000 mAh, 25C](https://my.cytron.io/c-lipo-rechargeable-battery-and-charger/p-lipo-rechargeable-battery-11.1v-3000mah-25c), 100 x 32 x 27 mm | 85 | only with the control pack moved beside it | about 3.7 h | no | a cheap pack for the builder's own tests at most |
| [LiPo 3S 5200 mAh, 30C](https://my.cytron.io/c-lipo-rechargeable-battery-and-charger/p-lipo-rechargeable-battery-11.1v-5200mah), 145 x 45 x 28 mm | 155 | **no** | - | no | too long |

The robot stops its motors at 9.6 V, but its other parts keep drawing. Without a protection board, a robot left switched on ruins the pack.

## Charging

- Li-ion mode, 3 cells, 12.6 V, at most 0.5 C (about 2.5 to 3 A for a 5 to 6 Ah pack), always through the balance lead (Design).
- In a fire-resistant bag or on a tile, in sight, as in `E6_SAFETY.md` section 5. The pack comes out of the robot for it.
- **The control pack** (2S) gives little current, so its holder can stay. It charges on the same charger, 2 cells.

## Not known

- A price from a Malaysian pack builder: the parts list carries an Assumption.
- The real current: the one-wheel test shows what a motor takes. If it is far under 3 A, there is only more margin.
- Whether the protection board trips when a motor brakes hard and pushes current back: check on the bench supply first.
