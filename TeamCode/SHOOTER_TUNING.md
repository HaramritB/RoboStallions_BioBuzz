# Shooter tuning and distance calibration

## Dual-motor shooter (2026-12-17): read this first

**What changed**

- The flywheel has two motors: `shooter` (primary, its encoder is required) and `shooter2`. Add
  `shooter2` to the robot's hardware configuration. Without it the robot runs single-motor as before.
- Every OpMode (V2 TeleOp, AutoPath, the original TeleOp, Flywheel Tuning) now runs the flywheel on
  `FlywheelController`, in software. It computes **one power and sends it to both motors**. The hub's
  velocity PIDF is no longer used: the hub runs a separate loop for each motor from that motor's own
  encoder, so two motors would fight, and a motor with no encoder plugged in would sit at full power.
- Gains keep the same numbers and units as before (P 320, F 11.9598 at 13.3 V). There is one new
  optional gain, `SHOOTER_KS`: a constant friction power, 0 until you measure it.
- If `shooter2`'s encoder is plugged in and agrees with the primary, the two readings are averaged.
  That halves the ~43 RPM reading step. Without that encoder, the primary encoder alone is used.
- Two safety cut-offs. Telemetry names whichever one tripped:
  - **Stall guard**: 0.5+ power for 1.5 s while the flywheel is still under 300 RPM cuts both
    motors until the shooter is turned off and on.
  - **Direction guard**: both encoders spinning opposite ways (`SHOOTER2_DIRECTION` is wrong) cuts
    both motors.

**Bring-up, in this order**

1. **Shooter Motor Check** (Testing group), flywheel only:
   - Hold **X** to run `shooter` alone: the flywheel must spin the shooting way. If it does not,
     flip `SHOOTER_DIRECTION` **and** `SHOOTER2_DIRECTION` in `Robot.java`.
   - Hold **B** to run `shooter2` alone: telemetry must say **OK**. On **WRONG**, flip
     `SHOOTER2_DIRECTION`. Do not run TeleOp or Auto until both checks pass.
2. Same OpMode, press **A**: a ~15 s sweep at five fixed powers fits **kS and F** for the new
   wheels and two motors. Copy them into `Robot.java`:
   - `SHOOTER_KS` gets kS.
   - `SHOOTER_F` and `V2_TELEOP_SHOOTER_F` get F.

   To keep kS at 0, use the "F-only" number instead. The fit is also appended to
   `Datalogs/shooter_characterization.csv`.
3. Same OpMode, press **Y** with the flywheel stopped: time from rest to 1000 / 2000 / 3000 RPM at
   full power. Write it down. It is the direct measure of torque vs. inertia, so compare it whenever
   the motors, wheels or gearing change.
4. **Flywheel Tuning + Burst Logger**: shoot four-ball volleys as in the P comparison below, with
   one addition: **START** cycles the controller mode, and each volley line and CSV row records it.
   Compare **1st-last** across modes on the same battery. Two motors give the same P about 1.5x more
   effect on the heavier wheel. If the speed hunts at idle, drop P (presets 90/150/180) before
   anything else.

**Controller modes** (`FlywheelController.Mode`; competition OpModes always use `DEFAULT_MODE` = HYBRID)

| Mode | Below target | Near target | Above target |
| --- | --- | --- | --- |
| HYBRID (default) | Full power once 120+ RPM low, until within 60 (acts on the predicted speed while accelerating, so no overshoot) | kS + F x target + P x error | P term pulls power down, never below 0 |
| PIDF | kS + F x target + P x error (what the hub ran) | same | same |
| BANG_BANG | Full power when 30+ RPM low | kS + F x target | 0 when 30+ RPM high |

**Reading your volleys**

- **1st-last** over ~75 RPM: the wheel is not recovering between balls. Feed slower
  (`TRANSMISSION_SHOOT_POWER`), use the Feed Wait TeleOp, or check the spin-up time.
- **1st-last** small but shots still miss: flywheel speed is not the cause. Look at aim, ball
  compression, the feed, or how each ball reaches the wheel.
- Steady error at idle: F (or kS) is off. Re-run the sweep.


Current V2 TeleOp trial: **P=180, I=D=0, reference F=12.71 at 13.3 V** (P was 90 until 2026-11-12), set in `Robot.java` as
`V2_TELEOP_SHOOTER_P` and `V2_TELEOP_SHOOTER_F`. Only Blue/Red V2 TeleOp use these; the original
OpModes and AutoPath keep `SHOOTER_P` / `SHOOTER_F`. **Flywheel Tuning + Burst Logger** starts from
the same reference F, so its results go straight back into those two constants.

The latest calibrated distance table (team, 2026-12-04, heavier flywheel, P 320 / F 11.96) is:

| Shot distance (m) | Base RPM | Measured with |
| --- | --- | --- |
| 1.43 | 3025 | Limelight |
| 1.48 | 3060 | Limelight |
| 1.53 | 3080 | Limelight (written down as 3800; 3080 assumed, between its neighbours) |
| 1.58 | 3100 | Limelight |
| 1.63 | 3135 | Limelight |
| 1.66 | 3155 | Limelight |
| 1.70 | 3155 | odometry |
| 1.75 | 3175 | odometry |
| 1.80 | 3175 | odometry |
| 1.85 | 3195 | odometry |
| 1.90 | 3225 | odometry |
| 1.95 | 3235 | odometry |

Below 1.43 m the table clamps at 3025, beyond 1.95 m at 3235. "Odometry" rows used the odometry
fallback distance, which is converted to the same camera-distance measure, so both kinds share one table.
The no-distance default (`TELEOP_DEFAULT_RPM`) stays 3215.

The tuner cycles every distinct table speed, then 3300 as headroom:
**3025 -> 3060 -> 3080 -> 3100 -> 3135 -> 3155 -> 3175 -> 3195 -> 3225 -> 3235 -> 3300 -> 3025**.

## Where the logs are

Both files are on the **Control Hub**, in `/sdcard/FIRST/java/src/Datalogs/`:

| File | Written when | Contents |
| --- | --- | --- |
| `shooter_volleys.csv` | Every volley, recording or not | One row per volley: P, F, battery, target, launch RPM of balls 1-4, ball count, min RPM, drop, recovery time |
| `shooter_burst_<time>.csv` | While recording (A) | Every loop sample: RPM, error, battery, P/F, gate/feeder state, loop time, volley number, dip count, events |

`shooter_volleys.csv` keeps growing across runs (new rows are appended), so one pull covers a
whole test session. Telemetry shows both full paths under **FILES**.

**Getting them onto a laptop** (robot on, laptop on the robot's Wi-Fi):

```sh
~/Library/Android/sdk/platform-tools/adb connect 192.168.43.1:5555
~/Library/Android/sdk/platform-tools/adb pull /sdcard/FIRST/java/src/Datalogs ~/Downloads/Datalogs
```

Or in Android Studio: **View > Tool Windows > Device Explorer**, open
`/sdcard/FIRST/java/src/Datalogs`, right-click the files, **Save As**.

## Voltage scaling

```text
applied F = reference F * 13.3 / measured battery voltage
```

13.3 V is a fixed normalization point, not a battery reading; never change it. At 12.8 V the tuner
applies 12.71 x 13.3 / 12.8 = **13.21**. Always save **reference F**, never applied F. Scaling keeps
the steady speed right as the battery drops, but a lower battery still has less power left over for
recovering between balls, so recovery looks worse on a low battery. That is real; compare P values
on the same battery.

## Tuner controls (gamepad 1)

| Input | Action |
| --- | --- |
| Left stick click | Flywheel on/off |
| Y | Next test RPM (every distinct table speed, then 3300) |
| **Right stick click** | **P preset: 90 -> 150 -> 180 -> 90** |
| D-pad up/down | P up/down by the step size |
| D-pad right/left | Reference F up/down by the step size |
| B | Step size: 0.1 -> 0.01 -> 0.001 -> 0.0001 -> 10 -> 1 -> 0.1 |
| Back | P to zero (F-only tuning) |
| Start | Controller mode: HYBRID -> PIDF -> BANG_BANG (shown on telemetry and saved with each volley) |
| A | Start/stop the sample CSV (does not touch the flywheel) |
| X | Gate open/closed (opening backs the transmission off at `Robot.GATE_RELIEF_POWER` 1.00 for `GATE_RELIEF_MS` 100 ms, feeding waits 250 ms) |
| RT / LT (hold) | Load inward / eject outward |
| RB (hold) | Feed a volley (needs flywheel ON and gate OPEN) |
| LB (hold) | Mark a volley fed some other way (no motors) |

It starts with **P=0**, reference F **12.71**, step **0.1**, flywheel off and gate closed.
It does not drive, aim the turret or move the flower.

## What the readouts mean

- **Target / actual / error**: live speed.
- **Velocity steps**: the smallest change the hub's speed reading can show. If it says
  **20 ticks/s = 42.9 RPM**, readings jump in ~43 RPM steps, so a +/-10 RPM window cannot be judged.
- **Loop**: how often the tuner samples. Lower is better for seeing each ball's dip.
- **VOLLEYS**: one line per volley, newest first, for example
  `#3 P=150 F=12.71 @3235: launch 3248/3205/3161/3120 (1st-last 128) min 2990 drop 258 rec 310 ms`
  - **launch**: speed just before each ball hit the wheel (ball 1 / 2 / 3 / 4).
  - **1st-last**: how much slower the last ball launched than the first. **This is the main number.**
  - **min / drop**: lowest speed in the volley and how far below the starting speed that was.
  - **rec**: time from the last ball's dip until speed is back within +/-50 RPM (held 150 ms).
  - Fewer than 4 launch numbers for 4 balls means some dips merged: the wheel never sped back up
    between those balls. That is useful information in itself.
  - `launch none` means no dip was bigger than 60 RPM; compare **min / drop** instead and send the
    sample CSV.

## The P comparison test (full steps)

Goal: find the lowest P that keeps ball 4 launching about as fast as ball 1. Takes ~30 minutes.

### 0. Prepare

1. Build and deploy. Charge or swap to a full battery if you can (12.8 V resting works, but use the
   **same battery for every trial**). Note the voltage on telemetry at the start and end.
2. Stand the robot where balls can fly safely (ideally at a spot you shoot from, aimed at the HIVE,
   so you can count makes too). The tuner does not aim the turret: point it by hand or with
   V2 TeleOp first, then switch OpModes.
3. Have 4 balls ready for every volley, loaded the same way each time.

### 1. Check feedforward (P = 0), about 3 minutes

1. Select **Flywheel Tuning + Burst Logger** (Testing group), INIT, START.
2. Check telemetry: **P / reference F = 0 / 12.71**, **Battery** shows a real voltage.
3. Click the **left stick**: flywheel spins to **3215**. Wait 3 seconds.
4. Watch **error**. If it averages within about **+/-50 RPM**, F is fine. Note **Velocity steps**.
5. Press **Y** to step through 3220, 3235, 3300, waiting ~3 s at each.
6. Only if error is consistently one-sided at all speeds: D-pad right (too slow) or left (too fast),
   press B once for 0.01 steps when close. Write down the final reference F.

### 2. Compare P values with four-ball volleys, about 20 minutes

Use **3235 RPM** (your farthest shot so far); press Y until target reads 3235.

For **each volley**:

1. Click the **right stick** until **P preset** shows the P for this trial (90, 150 or 180).
2. Gate closed. Hold **RT** to load 4 balls, release, wait **2 seconds** for the speed to settle.
3. Press **A** to start a sample recording (optional; the volley summary is saved anyway).
4. Press **X** to open the gate, then hold **RB** until all 4 balls are out (~1 s). Release RB.
5. Press **X** to close the gate. Wait until the volley line appears under **VOLLEYS** (up to
   1.5 s). Press **A** to stop recording if you started one.
6. Write down the volley line and, if aimed, how many of the 4 went in.

Run **3 volleys per P in this order** so battery drain affects every P equally:

```text
90, 150, 180,   180, 150, 90,   90, 150, 180
```

Optional: repeat the order at **3300**.

### 3. Pick P

Compare the **1st-last** numbers (and makes):

- Pick the **lowest P whose 1st-last stays under ~50-75 RPM**, with recovery under ~300 ms and no
  hunting (speed swinging above and below target) while idle.
- If even **P=180** shows ball 4 launching **100+ RPM slower**, the balls come faster than the wheel
  can recover. More P will not fix it: space the balls out (slower feed) or raise the RPM target
  briefly while feeding. Send the logs and we will change that next.
- If **1st-last is small but ball 4 still falls short** when shooting, the cause is mechanical (the
  last ball has nothing pushing it into the wheel), not the PIDF.

Then set `V2_TELEOP_SHOOTER_P` (and `V2_TELEOP_SHOOTER_F` if step 1 changed it) in `Robot.java`,
rebuild, deploy, and re-check a few volleys in V2 TeleOp. Pull `shooter_volleys.csv` and send it
along if you want a second look. Live tuner changes are never saved on the robot: they reset when
the OpMode restarts, and `Robot.java` is the only place gains are stored.

## 4. Calibrate distance to RPM in V2

1. Select the matching Blue/Red V2 TeleOp. Park at the first measured distance, stay still,
   and confirm the turret is pointing at the upward CELL.
2. Press **A** to turn on the shooter. **X** toggles the gate and **RT** feeds inward.
3. Click the **left stick** to enter calibration and freeze the table's base RPM. Begin with
   the existing RPM for that distance. D-pad up/down trims by **10 RPM** per press; hold **LB**
   while pressing up/down for **1 RPM**. Back clears trim; left stick click exits calibration.
   `Speed stable` indicates measured speed stayed within **+/-10 RPM for 150 ms**. Aim and gate
   calibration are also needed for READY/rumble. Manual X/RT feeding does not wait for this.
   If the tuner shows **Velocity steps 20 ticks/s**, this +/-10 window may rarely or never pass.
4. Check aim first. For consistent short shots, increase RPM; for consistent long shots,
   decrease RPM. Sideways misses require aim correction rather than RPM changes.
5. Validate the chosen RPM with at least **three four-ball volleys**. Recheck aim when the HIVE
   tips. Record the V2 **Shot distance** in meters, final **commanded RPM**, battery voltage,
   and makes/attempts. With a HIVE tag visible, click the **right stick** to log the current
   distance/RPM to `/sdcard/FIRST/biobuzz_shot_table.csv`; telemetry confirms the save.
   Use the displayed camera/tag distance consistently, not floor distance.
   (Since 2026-11-28 the robot shoots from this same camera distance whenever the CELL's tags are
   in view; without tags it converts the odometry floor range with a learned tag height, so keep
   recording the camera distance.)
6. Repeat at the three calibrated distances and your usual farther shooting spots, about every
   **0.3-0.5 m**. Outside 1.43-1.95 m the current table clamps at 3025 / 3235 RPM until you trim it.
7. Add the measured points to `SHOOTER_DISTANCE_METERS` and `SHOOTER_DISTANCE_RPM` in
   `Robot.java`. Keep matching entries in ascending distance order, then rebuild/deploy.
   Exit calibration and clear RPM trim (Back or restart TeleOp), then validate between table
   points and at lower battery voltage. Logging alone does not update the table.
   The shot-table file is pulled the same way as the tuner logs: `adb pull /sdcard/FIRST/biobuzz_shot_table.csv`.

V2 keeps the one-person drive/feed layout with the calibration additions above; the tuner has
its own controls. Auto keeps its +/-50 RPM window.

## Feeding controller (2026-11-24)

Balls now arrive closer together, and the hub velocity PIDF (P = 180) only reaches full power about
140 RPM below target and eases off below that, so the flywheel could not regain the last ~140 RPM
before the next ball. The top DECODE teams (RevAmped, Meta^Infinity, Golden Dragons, BAYI RONG ZHEN)
all recover with full power until the flywheel is nearly back to target, then a gentle hold.

`Robot.updateShooter` now does that **whenever the gate is open** (AutoPath volleys and continuous
feeding, TeleOp V2 X shooting, the original TeleOp's X gate):

- more than `Robot.FEED_BOOST_ENTER_RPM` (120) below target -> **full power**, held until within
  `Robot.FEED_BOOST_EXIT_RPM` (60) of target;
- otherwise the hub's own law, F x target + P x error, computed in software with the same P and
  (in V2, voltage-compensated) F that are on the hub, so the hold between shots is unchanged.

**Thresholds are above the encoder step.** The 28-tick shooter encoder reads velocity in ~43 RPM
steps. The first version (30 / 10 RPM) boosted on reading jitter right as the gate opened, so ball 1
left ~85 RPM fast (run log 2026-11-25).

**Slower shooting feed (2026-11-25).** At full transmission power the four balls left ~70 ms apart
and the single-motor flywheel fell from 3257 to ~2400 RPM, so balls 2-4 went short. Stopping the
transmission between balls risks breaking the gate with balls loaded, so instead, whenever the gate is
open (shooting), the transmission runs at the constant `Robot.TRANSMISSION_SHOOT_POWER` (0.70, team-tuned 2026-11-29; 0.75 before, 0.5 originally) - never
stopped - which spaces the balls so the flywheel recovers between them. Collecting with the gate
closed stays at full power (1.0). AutoPath's volley 1/3 feed window is 1.6 s (was 1.25 s) to fit the
slower feed. Tune `TRANSMISSION_SHOOT_POWER` until all balls fly alike: lower if later balls are still
short, higher if volleys take too long.

With the gate closed the hub velocity PIDF runs exactly as before. `Robot.FEED_BOOST_ENABLED = false`
turns the feeding controller off. TeleOp V2 telemetry shows `Flywheel control` (HUB PIDF / FEED BOOST /
FEED HOLD); the AutoPath run log has `shooter_rpm, shooter_target_rpm, shooter_mode, shooter_power`.
Tuning: if shots right after a recovery go long (overshoot), raise `FEED_BOOST_EXIT_RPM`; keep both
boost thresholds above ~43 RPM (one velocity reading step).

**Since 2026-12-17 (dual motors) this controller runs all the time**, gate open or closed, in every
OpMode including Flywheel Tuning. The hub velocity PIDF is never used. See the section at the top.

