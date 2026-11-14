# Study: forklift control modes, manual and automatic (CP-F4)

Internal research note, 2026-11-14. Question from the owner: how do real forklifts and warehouse AGVs split control into
modes (manual, automatic, service), which interlocks guard them, and how should the forklift pack copy that, so
students learn the real thing and the tutorials (CP-F5 onwards) teach it. Sources are read and cited, never
copied. Evidence labels: **Published** (a regulator, a standard's own scope page, or an open specification),
**Published, secondary** (a vendor or blog summarising a paywalled standard: check the standard before relying on it),
**Supplier-published** (a maker's claim about its own product), **Calculated**, **Assumption**. Every number about
our robot comes from the repo (`sim/out/forklift_check.json`, `rover_config.h`) and keeps its label from there.

## 1. What the robot does today (CP-S7, CP-F1..F3)

- **One mode in practice: manual.** A human drives (console `drive` / `go` / `turn`, the phone's drive pad, or a
  sketch) and moves the forks to a height (`fhome`, `fork <mm>`, the phone's Forklift card). The firmware's own
  "modes" (`idle`, `drive`, `remote`, `move`, `line`, `test`) say what the wheels are doing, not who is in charge.
- **Automatic exists only as a sketch:** `examples/Forklift/Forklift.ino` (CP-F3) runs a step chain (home,
  approach, lift, carry, set down). It cannot be started from the phone or paused and resumed.
- **Service functions** (self-test, `cal`, `strim`, single motors, Wi-Fi) are kept off the phone (`web_allowed`),
  but nothing names a service mode or asks for the stand.
- **Interlocks now:** limit loop and 12 s time-out on the lift; any stop with a reason stops the lift; soft stops
  with the forks above 10 mm; link-loss stop (300 ms); STOP on any phone; battery cut-off; obstacle stop on the
  two side lasers (the front laser senses the load). **Not interlocked:** the lift may move while the robot drives,
  and nothing limits speed with the forks raised.
- **Physics (Calculated, `forklift_check.json`):** the loaded robot cannot tip on a hard stop: the tyres slide at
  6.87 m/s² before the body would tip at 16.14 m/s² (forks high). So, unlike a real forklift, our interlocks are
  for **the load** (a box sliding off the forks) and for **teaching the habit**, not for tipping. A box on bare
  steel forks slides at roughly 3-4 m/s² (Assumption: friction 0.3-0.4), below the 6.87 m/s² a hard stop can
  reach: that is why the soft stop exists.

## 2. Real forklifts: the operator's rules and the truck's interlocks

**Operator rules (Published, OSHA eTool on 29 CFR 1910.178, [traveling](https://osha.gov/etools/powered-industrial-trucks/operating-forklift/traveling-maneuvering), [load handling](https://www.osha.gov/etools/powered-industrial-trucks/operating-forklift/load-handling)):**

1. Approach slowly, square to the load, stop about 8-12 in (0.20-0.30 m) short, forks at pocket height, neutral.
2. Lift or lower only with the truck stopped and the brake set.
3. Forks level, fully under the load (at least two thirds of its length), weight centred; tilt the mast back.
4. Lift only enough to clear (about 4 in, 0.10 m), check nothing snags.
5. Travel with the load low and tilted back; never travel with the load raised. Slow down for turns and slopes;
   if the load blocks the view, travel with the load trailing.
6. Set down: stop, lower, back out. Leaving the truck: forks fully down, controls neutral, power off, brake on.
7. No speed number in the federal rule: "a speed that lets you stop safely" (Published, secondary:
   [J.J. Keller](https://jjkellercompliancenetwork.com/regsense/what-is-a-recommended-speed-for-forklifts-and-other-powered-industrial-trucks-operating-within-a-manufacturing-or-warehousing-facility)).

**Interlocks the truck adds (machine, not the operator):**

- **Speed limited by fork height** (Published patent [US4265337A](https://patents.google.com/patent/US4265337A/OSRAM)): a
  height sensor caps travel speed as the forks rise; simpler trucks use one mast switch. Makers offer it as a
  setting (forum reports only, not evidence).
- **Operator presence** (Supplier-published, e.g. a maker claiming conformity with ISO 3691-1 for a seat-switch
  system): leaving the seat stops travel and lift; some makers lock all hydraulics too. The exact requirement sits
  in ISO 3691-1 / EN 16307-1 (paywalled, [EN 16307-1 scope](https://iteh.es/catalog/standards/sist/08f600e2-fefd-48b4-959a-c41a19a3cad7/sist-en-16307-1-2020)); not confirmed here.
- **Lift-height switches** (Published patent summary): above a set height only slow lift is allowed.

## 3. Driverless trucks (AGVs): modes, zones and the pick sequence

**Modes in the safety standard.** ISO 3691-4 (driverless industrial trucks) covers trucks with **automatic modes**,
additional **manual modes**, and a **maintenance mode** that allows manual operation of truck functions for
maintenance (Published: [ISO 3691-4:2023 scope](https://www.boutique.afnor.org/en-gb/standard/iso-369142023/industrial-trucks-safety-requirements-and-verification-part-4-driverless-in/xs140360/346822);
the 2020 edition lists them as separate clauses; a revision is in draft).

**Modes in the fleet interface.** VDA 5050 3.0.0 (open AGV-to-fleet-control specification, [GitHub](https://github.com/VDA5050/VDA5050);
Published; reproduction only with the source named, so only paraphrased here) names who is in charge:

| VDA 5050 mode | Who drives | Fleet control (the "job giver") |
|---|---|---|
| AUTOMATIC | the vehicle, from its orders | in charge |
| SEMIAUTOMATIC | the vehicle steers; a human sets the speed | in charge |
| INTERVENED | a human steers, sets speed, works the forks | not in charge; may only cancel |
| MANUAL | a human, through the vehicle's controls | must send nothing |
| STARTUP | nobody: booting, not ready | must send nothing |
| SERVICE | authorised staff reconfigure it | must send nothing |
| TEACH_IN | an operator teaches it (maps, positions) | must send nothing |

Its action states are useful for a step chain: INITIALIZING, RUNNING, **PAUSED** (for example a safety field
violated; carries on when it clears), FINISHED, **FAILED**, **RETRIABLE** (failed, waits for a person or the
fleet to retry). **Pick** and **drop** are standard actions with parameters such as lift height and fork depth.

**Manual takeover in practice** (Supplier-published, [Crown dual-mode](https://www.crown.com/en-us/blog/articles/automation/how-automation-and-manual-operations-can-work-together.html);
[Automation.com, 2011](https://www.automation.com/article/material-handling-automation-bottom-line-impacts-w)):
an operator switches the automatic truck to manual, drives it round a blocked aisle, then hands it back to
automatic; one operator looks after several trucks.

**Zones and detection** (Published, secondary: [Fabrico on ISO 3691-4](https://www.fabrico.io/blog/iso-3691-4-driverless-industrial-trucks/),
[Dematic](https://dematic.com/en-us/insights/articles/agv-safety-standards)):

- **Operating zone** (people present): full personnel detection, the truck must stop before reaching a person.
  **Restricted zone**: trained staff only. **Confined zone**: people kept out (fencing), fewer measures.
- Protective fields switch with speed: an outer **warning field** slows the truck and warns, an inner
  **protective field** stops it. Every field set is verified at commissioning.
- Where detection must be muted (docking, picking up), speed is limited, reported as 0.3 m/s, with warning
  signals. Test pieces: a standing cylinder 200 x 600 mm and a lying one 70 x 400 mm.

**Automatic pick sequence** (Published patents and a thesis, Supplier-published fork sensors:
[Chalmers thesis](https://odr.chalmers.se/bitstreams/dcc2900e-8bf5-4e25-a51f-bf5e41d37e28/download),
[VETTER SmartForks AGVReady](https://www.forkliftaction.com/news/vetter-smartforks-agvready.aspx?n=29745)):

1. Approach: either the pallet is placed precisely, or sensors find the fork pockets and the pallet's pose.
2. Entry: front safety monitoring is muted for the pick, so fork-tip distance sensors watch for edges and broken
   boards; an entry-depth sensor stops before pushing into a load behind.
3. Lift and **verify**: a sensor confirms the load is on the forks and fully back; it keeps checking for slipping
   during transport.
4. Drop: lower, then withdraw the forks; confirm the forks are empty.

## 4. How teaching kits handle forklifts

- LEGO Education WeDo 2.0 "Moving materials" (ages about 6-10): explore a motorised forklift, design a safe,
  efficient mover; no modes, no sensors on the load ([lesson](https://education.lego.com/en-us/lessons/wedo-2-science/moving-materials)).
- LEGO EV3 "Make a pick-and-place robot" (ages about 14-18): pick and place, and measure placement accuracy by
  marking expected and actual positions on graph paper ([lesson](https://education.lego.com/vi-vn/lessons/ev3-cim/make-a-pick-and-place-robot/)).
- VEX V5 Workcell: pallets and palletising, taught on a robot arm, not a truck ([STEM Lab](https://education.vex.com/stemlabs/workcellv1/stemlab/dropping-off-objects/preview)).
- **Gap:** none of these teaches modes, takeover, interlocks or load verification on a truck. That is what a
  real warehouse technician meets first, and what the forklift pack can teach with parts it already has
  (lasers, limit loop, phone, step chain).

## 5. What this means for the robot

**Scale (for the numbers below).** Our front axle to kingpin is 312 mm (CAD); a small counterbalance truck's wheelbase
is about 1.5 m (Assumption), so the robot is about 1:5. Speeds scale with the square root of size when weight and
inertia matter (Froude scaling): the reported 0.3 m/s muted-detection limit becomes about 0.14 m/s (Calculated from
those two Assumptions). OSHA's 4 in (0.10 m) lift-to-clear becomes about 20 mm (Calculated, 1:5): the same as our
Carry preset (20 mm). Its 8-12 in stop-short distance becomes about 40-60 mm.

**Recommended mode set (to grill before CP-F5).** Five modes, named for students, each mapped to the real ones:

| Our mode | Real equivalent | Who is in charge | How you enter it |
|---|---|---|---|
| **Start-up** | VDA STARTUP | nobody: lift found or locked, steering found, packs checked | power on |
| **Manual** | VDA MANUAL, ISO manual mode | a person: phone pad and Forklift card, console, sketch commands | default after start-up |
| **Auto job** | VDA AUTOMATIC, ISO automatic mode | the robot runs a pick-and-drop job step by step; a person can pause or stop | Start job on the phone, `job` on the console, or a sketch |
| **Taken over** | VDA INTERVENED, Crown dual mode | a person drives mid-job; the job waits | touch the drive pad (or Take over) during a job; **Resume job** hands back |
| **Service** | VDA SERVICE, ISO maintenance mode | a person on the bench: self-test, `cal`, `strim`, single motors | `service` on the console, robot on its stand; any drive command leaves it |

**Recommended interlocks** (each one names the real rule it teaches):

1. **Lift only when stopped** (OSHA rule 2). A `fork` while the wheels turn waits for the robot to stop, or is
   refused in Manual. Today it is allowed.
2. **Speed cap with the forks raised** (fork-height speed limit, OSHA rule 5). Above the Carry height, top
   speed drops (number to choose; not needed for tipping, Calculated, but it keeps a box on and builds the habit).
3. **Slow approach with the front laser muted** (ISO 3691-4 muted detection): with the forks down and the front
   laser busy with the load, forward speed is capped at about 0.14 m/s (Calculated scale value above).
4. **Start warning** (AGV practice): an Auto job beeps and waits about 2 s before the first move.
5. **Verify the load** (VETTER-style fork sensors): after the lift, during carry and after the drop, the front
   laser must agree (`load yes` / `load no`); a mismatch fails the job. Needs the FYP Pro lasers; without them
   the job runs open-loop and says so.
6. **Pause, not fail, for obstacles in Auto** (VDA PAUSED): a side-laser obstacle pauses the job and it carries on
   when the way is clear for a few seconds; a lift fault or a lost load fails it (VDA FAILED), and a person must
   clear it.
7. **Presence** (operator-presence systems): the driving phone leaving already stops everything (CP-F1); in Auto
   the job pauses instead, so a lost phone link does not leave a raised load moving.

**Recommended pick-and-drop job (Auto job steps, from the OSHA order and the AGV sequence):**
`HOME (if needed) -> APPROACH (forks 0, stop 50 mm short, creep at the muted speed until load yes or the depth
limit) -> LIFT (to Carry, verify load) -> CARRY (reverse out, turn, drive; speed cap) -> DROP (stop, lower to 0)
-> WITHDRAW (reverse 20 cm, verify no load) -> DONE`, with PAUSED / FAILED / RETRIABLE as in VDA 5050.

**Recommended tutorials (CP-F5 onwards):**

| # | Tutorial | Teaches | Uses |
|---:|---|---|---|
| T1 | Drive a forklift by hand | the operator rules: approach square, lift to clear, travel low, set down, back out | phone (Forklift card) |
| T2 | Why the forks stay low | the speed cap and the soft stop: measure how far a box slides at different stops | phone or console, `log.csv` |
| T3 | Write your own step chain | a PLC-style sequence with checks and a fail state | `Forklift.ino` |
| T4 | Run an Auto job and take over | modes, pause, take over, resume; who is in charge | phone (Start job, Take over, Resume) |
| T5 | How accurate is the drop? | placement accuracy (the EV3 graph-paper method), repeat 10 jobs, plot the spread | Auto job, ruler, `log.csv` |
| T6 | Service mode | trim, calibrate, self-test on the stand; why these are not on the phone | console |

## 6. Open decisions (to grill before planning CP-F5)

1. The mode set: all five (Start-up, Manual, Auto job, Taken over, Service), or fewer? Student-facing names?
2. Auto job set-up: fixed distances and turn (as in `Forklift.ino`), parameters on the phone, or "teach-in" (drive
   it once by hand, the robot records the path; VDA TEACH_IN)?
3. Lift while driving: wait until stopped, refuse, or keep allowed?
4. Speed cap with the forks raised: how much (for example 50 % above Carry), and does it apply in Manual too?
5. Muted-front-laser approach speed: adopt the Calculated 0.14 m/s, or measure a box's slide at CP-9 first?
6. Obstacles in Auto: pause and resume by itself, or pause and wait for a person?
7. Service mode: a real mode (`service` command, refusing motor commands off the stand) or just a name in the
   tutorials for today's console-only functions? Making it real changes today's console behaviour.
8. Tutorials: where they live (manual chapter 6, the FYP guide, or both) and which come with CP-F5.
9. Order: interlocks first (smaller, safer), then the Auto job and its phone controls, then the tutorials?

## Sources

- OSHA eTool, Powered Industrial Trucks: [Traveling & maneuvering](https://osha.gov/etools/powered-industrial-trucks/operating-forklift/traveling-maneuvering), [Load handling](https://www.osha.gov/etools/powered-industrial-trucks/operating-forklift/load-handling)
- J.J. Keller, [recommended forklift speed](https://jjkellercompliancenetwork.com/regsense/what-is-a-recommended-speed-for-forklifts-and-other-powered-industrial-trucks-operating-within-a-manufacturing-or-warehousing-facility)
- Google Patents, [US4265337A, fork lift truck speed control dependent upon fork elevation](https://patents.google.com/patent/US4265337A/OSRAM)
- iTeh, [SIST EN 16307-1:2020](https://iteh.es/catalog/standards/sist/08f600e2-fefd-48b4-959a-c41a19a3cad7/sist-en-16307-1-2020); DirectIndustry, [operator presence system listing](https://www.directindustry.com/prod/zhejiang-goodsense-forklift-co-ltd/product-160726-2591101.html)
- AFNOR, [ISO 3691-4:2023](https://www.boutique.afnor.org/en-gb/standard/iso-369142023/industrial-trucks-safety-requirements-and-verification-part-4-driverless-in/xs140360/346822); ISO, [ISO 3691-4 revision](https://www.iso.org/standard/88615.html)
- Fabrico, [ISO 3691-4 driverless industrial trucks](https://www.fabrico.io/blog/iso-3691-4-driverless-industrial-trucks/); Dematic, [AGV safety standards](https://dematic.com/en-us/insights/articles/agv-safety-standards)
- VDA, [VDA 5050 on GitHub](https://github.com/VDA5050/VDA5050) (version 3.0.0)
- Crown, [how automation and manual operations can work together](https://www.crown.com/en-us/blog/articles/automation/how-automation-and-manual-operations-can-work-together.html); Automation.com, [material handling automation](https://www.automation.com/article/material-handling-automation-bottom-line-impacts-w)
- Chalmers, [pallet pocket detection thesis](https://odr.chalmers.se/bitstreams/dcc2900e-8bf5-4e25-a51f-bf5e41d37e28/download); Forkliftaction, [VETTER SmartForks AGVReady](https://www.forkliftaction.com/news/vetter-smartforks-agvready.aspx?n=29745)
- LEGO Education, [WeDo 2.0 Moving materials](https://education.lego.com/en-us/lessons/wedo-2-science/moving-materials), [EV3 pick-and-place robot](https://education.lego.com/vi-vn/lessons/ev3-cim/make-a-pick-and-place-robot/); VEX, [Workcell dropping off objects](https://education.vex.com/stemlabs/workcellv1/stemlab/dropping-off-objects/preview)
