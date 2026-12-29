# Explorer 6: what to do if...

**No Explorer 6 has been built. The robot's reactions here were tested in the simulator or with the firmware's own tests, not on real
hardware.** This page adds to the [teaching rules](teaching_rules.md). Print it and keep it with the robot.

## Always, in this order

1. **People first.** Everybody at least 1 m away. Could someone get hurt? Press the **red button**. On a slope it then rolls
   away, so nobody stands below it.
2. **Otherwise press STOP** on the phone, or Enter on the console.
3. **On a slope, block the wheels** before you do anything else. Put the block on the downhill side, from beside the robot.
4. **Read the message** on the phone. It says what the robot found.
5. **Find the row below.** Only the supervisor sends `reset`.

## Dead wheel motors

The robot checks its six motors while it drives. It often needs 8 to 10 seconds of driving to notice a dead one, and 20 or more when it steers a lot. Then it
stops, names every motor that does not pull, and shows the next step. **It can miss one at first and name it after `reset`, so read every new
message again and use the row for the new number.**

| Motors that still work | What it can still do (Simulated) | What you do | What the robot allows |
|---|---|---|---|
| **5 or 4** | climbs and holds a 20 deg slope | `reset`, then drive it back slowly by the shortest easy way. End of the lesson for this robot. | 0.15 m/s at most |
| **3** | drives on flat ground and climbs 10 deg; on 20 deg it hardly climbs or slips back | On a slope: block the wheels, then `reset`, take the block away from the side and drive **down**. Then go back on flat ground only. | 0.15 m/s at most; no climbing over 10 deg |
| **2, 1 or none** | on a slope it can roll away, even after STOP | **Do not drive.** Block the wheels, **then** switch off. Two people lift it by the body and carry it. | nothing: `reset` is refused |

**Afterwards:** switch off, then check the named motor's plug and wires. Two motors on the same driver dead together: check that driver and
its supply too. After the repair, restart the robot and run the self-test with the wheels in the air. A restart alone repairs nothing: it
only makes the robot forget, until it finds the same dead motor again.

**What it cannot notice:** a jammed steering servo, and often a dead motor on a steep way down. If one corner points the wrong way, stop
and switch off.

## Other situations

| You see | Do this now | Drive again when |
|---|---|---|
| **It stopped on a slope** | Block the wheels. After STOP or a fault it holds its place while it has power. After the red button, with an empty battery or with a silent drive board it does **not**. | the cause is found and nobody is below it |
| **"floor edge ahead"** or **"no floor seen ahead"** (needs the floor sensors of version 1.1) | Leave it. Look at the floor yourself. Then drive **straight back**, slowly. "Behind" means straight forward. | it is 2 m from the edge |
| **A wheel hangs over an edge** | Do not drive. Red button if it is slipping. Hold it by the body only if it is safe for you, then switch off and lift it back with two people. | it stands on flat floor and the wheels and arms are checked |
| **"Tipped over: set me back on my wheels"** | Switch off first. Two people turn it by the body, never by an arm or a wheel. Look for loose cables, a bent arm and a dented battery. | nothing is damaged and the self-test passes |
| **"Stuck"** | Look under and around it. Drive back the way it came, or turn away. Do not push harder. | it moves freely |
| **"a wheel stalled"** | Switch off and press the red button before a hand goes near. Take out what blocks the wheel. | the wheel turns freely |
| **"laser not answering"** or **"floor sensor lost or covered"** | The lesson stops. The supervisor sends `reset` and drives it back, watching that side. | the sensor works again |
| **"tilt sensor (IMU) not answering"** | It will not drive. Block the wheels if it is on a slope, switch off, carry it. | the sensor works again after a restart |
| **"the driving phone disconnected"** | It has stopped. Connect again, and look at the robot before you touch the pad. | the phone page shows the robot again |
| **"drive board not answering"** | Block the wheels. Switch off. Check the cable between the two boards. | it answers after a restart |
| **"The brain was busy for"** and a time | Look at the robot: if it also says "the drive board braked the wheels", it slowed or stopped by itself. Type `status` and write down the scan time. If it comes back, stop, and check the sensor cables. | the message stays away |
| **One short beep again and again** (battery low) | Drive back now, not up a slope. | the battery is charged |
| **"cut-off: motors off"** | Block the wheels: they only brake, so on a slope it creeps. Switch off and carry it. | the battery is charged |
| **It moves without a command** | Red button. | the cause is found; not in this lesson |
| **Smoke, a hot smell, heat, or a swollen battery** | Everybody out of reach. Press the red button only if you can do it without reaching into smoke. Do not touch or carry the battery. Smoke or fire: leave the room and call the emergency number. | never with that battery |

## If you are not sure

Press STOP, block the wheels, switch off, and carry it with two people. It weighs about 12 kg (Calculated). A robot that is switched off
on a flat floor is always a good answer.
