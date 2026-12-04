# Calibration log: making the real arm and the sim agree

**Date:** 4 December 2026 · **Arm:** fully assembled Talos, 6 × STS3215 on one bus · **Result:** the sim twin follows the real arm joint for joint, and every joint moves under computer control.

This is how we went from an assembled arm that had never been powered to one that the computer drives in the same angles as the simulation. The plan behind it is [`NEXT_STEPS.md`](NEXT_STEPS.md); this is what actually happened.

## Why calibrate at all

A servo reads its position as a number from 0 to 4095 over one turn. Where 0 lands depends on how the horn happened to go onto the spline during assembly, so out of the box the numbers mean nothing about the arm. The sim, on the other hand, works in radians with every joint at 0 in the **zero pose**: arm straight up, gripper square, jaw closed.

Calibration finds two things for each joint:

| | What it is | Where it's kept |
| --- | --- | --- |
| **Offset** | How far the horn sits from centre. Stored in the servo (register 31), so the servo itself reads **2048** in the zero pose | In the servo's EEPROM, and in `calibration.json` |
| **Direction** | Whether the reading goes up or down when the joint moves the sim's + way | `calibration.json` |

After that, one line converts in each direction:

```
reading   = 2048 + direction × angle × 4096 / 2π
angle     = direction × (reading − 2048) × 2π / 4096
```

Centring every joint on 2048 also keeps it far from the 4095 → 0 wrap. The widest joint, wrist roll at ±148°, only spans readings 364 to 3732.

## Step 0: power and wiring (phases 1 and 2)

Before calibrating, every servo needed its own ID and had to answer on the bus.

1. **Board:** Waveshare bus servo adapter, both jumpers on **B** (USB control), 12 V barrel jack for the servos, USB-C to the laptop (COM3).
2. **IDs, one servo at a time.** New STS3215s all ship as ID 1, so on a shared bus they talk over each other. We unplugged the whole chain, then plugged in one servo at a time straight into the board and gave it its ID with `set_ids.py`: pan 1, shoulder 2, elbow 3, wrist flex 4, wrist roll 5, gripper 6. Each one got a small test spin to prove which joint it was.
3. **Rebuilt the chain** one servo at a time, scanning after each, until all six answered with `scan.py` (model 777, about 12.2 V, about 31 °C).

**What went wrong:** twice the bus went completely silent: not one byte back at any baud rate. Both times the 12 V barrel plug had worked loose. The board's red LED is powered by USB, not 12 V, so it stayed on and hid the problem. **Lesson:** if the bus is dead, unplug USB. If the LED goes out, the LED tells you nothing about the servos' power; reseat the 12 V plug.

## Step 1: the zero pose and the offsets

With torque off, we held the arm in the zero pose (compare `sim/renders/zero.png`). The calibration script:

1. Cleared every servo's offset to 0, so it reported its raw position.
2. Waited until every joint had held still (within 15 counts, about 1.3°) for 2 seconds, then took the median of several reads per servo.
3. Set each offset to `raw − 2048` and wrote it into the servo's EEPROM (unlock register 55, write, relock).
4. Read every servo back and checked it now said 2048, within 8 counts (0.7°).

We wrote the offset ourselves, rather than letting the servo do it with its "call this position centre" command (writing 128 to register 40). That way we could check the sign convention: the servo reports `raw − offset`, as LeRobot's code assumes. The read-back confirmed it on every joint.

**Where the horns actually were** (the offset, as an angle):

| Joint | Offset (counts) | Horn was off centre by |
| --- | --- | --- |
| Pan | −1041 | −91° |
| Shoulder | −1902 | −167° |
| Elbow | −407 | −36° |
| Wrist flex | +1307 | +115° |
| Wrist roll | +41 | +4° |
| Gripper | −1135 | −100° |

So without calibration, commanding the shoulder to "0" would have tried to swing it most of a half turn.

**What went wrong:** the first run stopped on *"ID 3, write register 31: There is no status packet!"* The write had actually worked; only the servo's reply got lost. Blindly retrying a write is risky, so `joints.py`'s `ArmBus` now retries carefully: after a lost reply it reads the register back, and only resends if the value didn't take. Every later run was clean.

## Step 2: directions

Next, one joint at a time, we moved each joint a little the sim's + way by hand. The script watched for the first joint to move more than 150 counts (13°) and recorded whether its reading went up or down.

| Joint | + way in the sim | Direction |
| --- | --- | --- |
| Pan | counterclockwise, seen from above | −1 |
| Shoulder | forward and down | −1 |
| Elbow | down | −1 |
| Wrist flex | gripper down | −1 |
| Wrist roll | clockwise, looking along the arm from the base | −1 |
| Gripper | opens | +1 |

Five of six came out −1. That's just how the servos ended up facing in the links; the direction column takes care of it.

## Step 3: limits inside the servos

Each joint's range from the sim (`sim/model/talos.xml`) went into the servo's own min and max angle registers (9 and 11), **2° inside** the sim's range. The servo refuses any goal outside them, so even a bug in our code can't drive a joint into a hard stop or wind a cable loop.

Two adjustments came from using the real arm:

- **The jaw goes 5° past closed.** The real jaw closed 2° further than the zero pose's "closed", and a gripper has to be able to squeeze. Its low torque limit keeps that gentle.
- **Our own limits.** After driving the arm, we chose tighter stops on two joints, by moving each one to where it should stop and saving that angle. They're kept in `calibration.json` under `own_limits_deg`, so rewriting the limits keeps them.

**Final limits, as written to the servos:**

| Joint | Low | High | Note |
| --- | --- | --- | --- |
| Pan | −108° | +108° | |
| Shoulder | **−62°** | +98° | S (back) was going too far; stopped where we chose |
| Elbow | **−2°** | +98° | K (straightening) stops about straight |
| Wrist flex | −98° | +93° | |
| Wrist roll | −148° | +148° | |
| Gripper | −5° | +113° | 5° past closed, to squeeze |

## Step 4: checking it (the twin)

`watch.py --twin` reads all six servos and puts the angles straight into the sim's viewer. With torque off, we moved the real arm around by hand and watched the sim copy it.

**What went wrong:** the gripper was mirrored. On the real arm the moving jaw is on the right; in the sim it was on the left. The gripper had been mounted **half a turn round the roll axis** compared with the CAD. Rather than take the arm apart, we changed the sim to match the arm as built: `AS_BUILT_TURN` in `sim/build_model.py` turns the gripper link 180° about the roll axis. Then the twin matched on every joint.

## Step 5: first powered moves (phase 4)

`first_move.py` set every goal to the present position before turning torque on, so nothing jumped. Then it moved one joint at a time, 10° and back, at low torque (25–45 % limit) and slow speed. It started at the gripper, where a mistake costs least, and finished with the shoulder.

| Joint | Moved | Peak load | Right way? |
| --- | --- | --- | --- |
| Gripper | +10° | 17 % | Yes |
| Wrist roll | +10° | 15 % | Yes |
| Wrist flex | +10° | 17 % | Yes |
| Elbow | −10° | 20 % | Yes |
| Pan | +10° | 18 % | Yes |
| Shoulder | +10° | 28 % | Yes |

The elbow moved −10° because +10° from the ready pose would have run into its limit. The full log is [`logs/first_move_20261204_170027.csv`](logs/first_move_20261204_170027.csv). It has three single temperature readings of 46–81 °C between readings of 31–32 °C. Those are bad reads, not heat: a servo can't jump 50 °C and back in a second.

**Holding the ready pose**, real against sim (% of the servo's max torque):

| Joint | Real | Sim |
| --- | --- | --- |
| Shoulder | 10 % | 17 % |
| Elbow | 0 % | 12 % |
| Wrist flex | 3 % | 1 % |
| Pan, roll, gripper | 0–2 % | 0 % |

The real arm holds with less effort than the sim predicts. The servo's gearbox has friction that carries part of the load for the motor, and the sim doesn't model it. This is what phase 6 will measure and feed back into the sim.

## How to recalibrate

You only need to redo this if a horn comes off, a servo is swapped, or the arm is rebuilt.

```
control\run.bat calibrate.py                 # offsets, directions and limits, step by step
control\run.bat calibrate.py --limits-only   # just rewrite the limits from calibration.json
control\run.bat watch.py --twin              # check: the sim should copy the arm
```

Torque stays off for the whole calibration, so **support the arm**. To change one of our own limits, edit `own_limits_deg` in `calibration.json` and run `--limits-only`.

## Files

| File | What it does |
| --- | --- |
| [`calibration.json`](calibration.json) | The result: IDs, offsets, directions, limits, our own limits |
| [`calibrate.py`](calibrate.py) | The calibration itself |
| [`joints.py`](joints.py) | Angle ↔ reading conversion, and the careful retrying bus |
| [`watch.py`](watch.py) | Live angles; `--twin` shows the arm in the sim |
| [`first_move.py`](first_move.py) | The first powered moves |
| [`drive_real.py`](drive_real.py) | Phase 5: drive the real arm with the sim's keys |
