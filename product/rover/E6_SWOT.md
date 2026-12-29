# Explorer 6: SWOT, fixes, SWOT again, 5 whys

Written on 2026-12-29, for the owner. Plain rule: a point is only here if something in this repository or a public page shows it.
"Judgement" marks an opinion. Nothing on Explorer 6 has been built.

**In five lines**

1. The real strength is not the rover. It is the robot's **real control program running in a free simulator**, with faults you can switch
   on and mistakes that are written down.
2. The largest weakness has not moved: **nothing is measured, and nobody outside has used it.** No desk work can fix that.
3. The largest threat is simple: a similar rover from NASA's JPL costs a little less, weighs about the same, and has really been built.
4. New today: the climb depends on **tyre grip**, more than on the motor everybody worried about. The first test costs about RM 47 and delivery
   (corrected 2026-12-30: one wheel is enough, the picture still says RM 181).
5. Next step that counts: 3 to 5 students and lesson 1. It costs nothing.

![One page with the SWOT, the fixes, the five whys and the verdict](swot_img/explorer6_swot.png)

## 1. SWOT, before today's fixes

| Strengths | Proof |
|---|---|
| S1. The robot's own control program drives the simulated robot, unchanged | `sim/sil/`; GitHub runs it on every push |
| S2. Safe behaviour is taught, not only built in: stop, e-stop, restart, dead motors | lessons 1 to 4, `what_to_do.md` |
| S3. Decisions, failed results and mistakes are kept | `docs/DECISIONS.md`, `E6_MANUFACTURING.md` M1 to M7 |
| S4. One change is checked everywhere: CAD, sums, parts list, pages | over 700 automatic Python tests |
| S5. Free to use and change | MIT licence |

| Weaknesses | Proof |
|---|---|
| W1. Nothing is measured. Every margin stands on published or assumed numbers | `bench_2a_results.json` is empty |
| W2. Nobody has tried a lesson or built a part | no class yet; 0 stars and 0 copies on GitHub on this day |
| W3. Hard to start: Windows only, several typed commands | lesson 1, teacher's guide, before today |
| W4. Heavy and dear for its job: 12.04 kg against a 7.5 kg wish, about RM 7,382, a price seen for 47 % of it | `rover2_bom.json`, D-037 |
| W5. The checks missed real mistakes for weeks: a servo that gripped nothing, parts in the same place | D-051, `E6_MANUFACTURING.md` |
| W6. Known faults in the program: with 3 or 4 dead motors the first message can miss one | `E6_GAPS.md` B5 |
| W7. It rolls away on a slope after the e-stop | H10, `E6_SAFETY.md` |
| W8. Pages fall behind the sums | the report still said RM 7,180 and a 1.66 margin |

| Opportunities | Why it is real |
|---|---|
| O1. Teach stops, restarts and fault finding without a machine | of 369 robot accidents in Korea from 2009 to 2019, 43 % happened during maintenance and 11 % during installation or setting up; many of the 46 % in operation happened when someone cleared something without a proper stop ([study](https://pmc.ncbi.nlm.nih.gov/articles/PMC8640605)) |
| O2. Simulated robots can teach | one US study: high-school classes with virtual robots learned as much, in less time ([Carnegie Mellon](https://www.cmu.edu/roboticsacademy/PDFs/Research/LearnProgrammingFasterThroughSimulation.pdf)). One study, programming only |
| O3. No free project found that joins the real control program, switchable faults and e-stop lessons | a short web search on this day, so "not found", not "does not exist" |
| O4. The same method fits other machines: a conveyor, a lift, a gripper | Judgement |

| Threats | Why it is real |
|---|---|
| T1. Better proven and cheaper rovers exist | [JPL Open Source Rover](https://github.com/nasa-jpl/open-source-rover) about US$1,600 and 11.3 kg, built by others; [Sawppy](https://github.com/Roger-random/Sawppy_Rover) under US$500; [ExoMy](https://github.com/esa-prl/ExoMy) EUR 500 or less |
| T2. One person, one laptop, little time | D-040; the drive failure of 16 December |
| T3. An early money mistake: ordering many parts on untested sums | half the cost is assumed |
| T4. Someone trusts a simulated safety result on a real robot | the rolling robot on a slope is the example |
| T5. Most of it is written with AI, so the same blind spot can be in the part and in its check | README; W5 is an example |

## 2. What I changed, and why this and not something else

I chose by one question: **what removes the most doubt for the least money?** Nothing here needs a purchase.

| Against | Fix made today | Why this one | Result |
|---|---|---|---|
| W3, W2 | `python start.py`: one command sets up, builds, makes a test drive and opens the simulator. The program now also builds for Linux and Mac | a lesson nobody can start teaches nobody | works on this Windows laptop; since 2026-12-30 its test drive also passes on GitHub's Linux; on a Mac it is **built but not run** |
| W1, T3 | [E6_UNCERTAINTY.md](E6_UNCERTAINTY.md): every unknown varied together, 40,000 times | with little money, the order of tests matters more than their number | grip and knocks decide most; **under a grip of 0.59 no motor climbs the kerb** |
| W1, T3 | [BENCH_GRIP.md](BENCH_GRIP.md): a grip test with one wheel and a luggage scale, limits set first | cheapest test that can still change the design | written, not done |
| W4, T3 | [E6_STEPS.md](E6_STEPS.md): five steps from RM 0 to the whole robot, each with a stop limit | stops the project from spending RM 7,382 on trust | owner to accept |
| T1 | the README and the steps page now say: if you only want a rover, build another one | it is true, and it says what this one is for | done |
| W2, T5 | [CONTRIBUTING.md](../../CONTRIBUTING.md) and three report forms: start, lesson, measurement | outside eyes are the only cure for a shared blind spot | ready; waits for people |
| W6 | the robot reports dead motors only when no other wheel is in doubt, 2 s at most (`motor_check.h`) | a wrong count lets the robot drive when it should not | four dead, 47 runs it had never seen: the first message missed one in **1, before in 9**. It stops about 1.3 s later (Simulated). On a 20 degree ramp, a robot with three dead motors can still name only two at first |
| W8 | a test compares the main pages' figures with the sums | found two old figures at once | 12 figures guarded |

**Looked at, and not done:** a spring brake against W7 (it does not fit these motors, `E6_BRAKE_STUDY.md`), a lighter body (it
would restart every strength check before a single number is measured), and more robot functions (they add doubt, not proof).

## 3. SWOT again, after the fixes

| Point | Before | After | Honest reason |
|---|---|---|---|
| W1 nothing measured | very serious | **very serious** | I now know what to measure first. That is not a measurement |
| W2 no users | very serious | **very serious** | the door is open; nobody has walked in |
| W3 hard to start | serious | small | one command; passes on Windows and Linux, not tried on a Mac |
| W4 heavy and dear | serious | serious | unchanged; only the risk of paying it blindly is smaller |
| W5 checks miss mistakes | serious | medium | a grip check was added with D-051; the next blind spot is unknown by nature |
| W6 dead motor count | medium | small | missed in 1 of 47 runs instead of 9 (Simulated) |
| W7 rolls after e-stop | serious | serious | taught and written down, not solved |
| W8 old figures | medium | small | guarded by a test |
| T1 cheaper rovers | serious | medium | the project no longer competes on the rover. The rovers are still there |
| T3 early money mistake | serious | small | if the steps are followed |

**New weaknesses that today's work made visible**

- W9. The kerb promise has a cliff nobody had seen: grip 0.59. The sums take 0.8, an Assumption.
- W10. The rear pivot stands right at its rule. If the hardest knock is a little over 3 g, its 1.5 margin is gone.
- W11. More desk work was added today. It is useful, and it is also the habit that question 1 below is about.

## 4. Five whys

**Problem 1. After six weeks of work, nothing is measured.**

1. Why? No part has been bought.
2. Why? Hardware was put on hold on 2 December (D-040), to simulate first.
3. Why has the hold lasted, when that simulation work was finished on 8 December? Because the next step on paper was large: a whole robot, or a
   bench with motors, boards and tools.
4. Why was there no small step? Nobody had asked which unknown matters most, so every test looked equally necessary.
5. Why had nobody asked? **The project counts checks that pass, not doubts that are removed.** Desk work always gives a pass, costs nothing and
   never says "stop".

*Cure:* the ranking and the steps page. *Proposed rule, for the owner to decide:* **no new robot function until step 0 (students) or step 1 (grip) is
done.** Mistakes and safety faults may always be fixed.

**Problem 2. Nobody outside has used it.**

1. Why? Nobody has been asked to.
2. Why not? There was always one more thing to improve first.
3. Why did that feel necessary? It was never written down what "good enough to show" means.
4. Why not? The four learning goals say what a student should be able to do, but not when to start testing them.
5. Why? **Showing it to students was planned as the end of the work. It is a test, so it belongs at the start.**

*Cure:* step 0 comes first and has a pass limit. Lesson 1 is good enough today: it runs, it has a teacher's guide and an observation sheet.

**Problem 3. A servo that gripped nothing stayed in the CAD for about six weeks.**

1. Why? No check failed.
2. Why? The checks look for parts that overlap. A missing grip is not an overlap.
3. Why was grip never checked? Each check was written after a mistake of its own kind.
4. Why did nobody notice? The part and its checks come from the same source, an AI assistant, and share the same blind spot.
5. Why was that not balanced? **There is no regular look by someone who has to put the parts together.** The mistake showed up on the day the
   assembly was drawn step by step.

*Cure:* one person with workshop experience reads the picture manual for an hour before anything is ordered. That costs a coffee.

## 5. Does it help people?

**Today: no.** Nobody has used it, so it has helped nobody except its maker, who has learned from it. Anything more would be a claim without proof.

**It could, in one narrow way.** People get hurt when a machine starts again unexpectedly, or when they work on it with the power on. Beginners rarely
practise that, because practising on a real machine is dangerous and expensive. Here they can press the wrong stop on a slope and watch
the robot roll away, for nothing, as often as they like. Whether that teaches better than a page of rules is **not known**. Step 0 asks exactly that.

**It does not help** explorers, farmers or rescue teams. It is not waterproof, not measured, cannot stop on a slope without power, and better
rovers exist for that.

## 6. Where to put the effort

| View | Worth it? | Why |
|---|---|---|
| **A free lab for safe behaviour and fault finding** | **yes, first** | strongest proof (S1, S2), no parts, least competition found |
| A method: real program, simulated machine, faults, lessons, applied to other machines | yes, second | only after one class shows that it works |
| An example of careful work with AI, mistakes included | yes, as a by-product | already written down; costs nothing more |
| A robot kit to build | later, or never | dear, unproven, and others already have one |
| A rover for real field work | no | see above |

## 7. Innovations: what is new, and what is not

| What | Verdict |
|---|---|
| Real firmware against a simulated robot | **not new** in industry. Rare in free teaching material, as far as a short search shows |
| Lessons in which faults are cards you switch on, and the robot says what it can still do safely | **the best idea here.** Not tried with learners |
| Finding a dead motor without a sensor on each motor, by nudging one at a time | neat and cheap. Probably known in some form; not searched. Simulated only |
| The allowed actions shrink as more motors die: crawl, no climbing, no driving | **good.** Industry calls it limp mode; seldom taught |
| Every number labelled by how well it is known | good practice, not an invention. It is why this page could be written |
| A test that ties CAD, sums, parts and pages together | good practice at a size unusual for one person |
| Powered knees that lift the belly | interesting, heavy and dear (two actuators, RM 812), and no lesson needs them. **Doubtful** |
| Six wheels and rocker-bogie | not new: Mars rovers since the 1990s |
| Bad: 12 kg after a 7.5 kg wish; six weeks without a part in hand; weeks of trust in checks that look only for overlaps | lessons, written down |
