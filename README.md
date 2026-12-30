## NOTICE

This repository contains the code FTC Team 18121 for the BIOBUZZ (2026-2027) competition season.

## Welcome!
This GitHub repository contains the source code that is used by FTC team 18121 for their robot. To use this SDK, download/clone the entire project to your local computer.

## Season Results

| Date | Event | Result |
|---|---|---|
| December 12, 2026 | Competition | **3rd place** after qualification matches. **Finalist alliance** in the playoffs. **Advancing to Semi-Regionals.** |

## Recent Objects

A full debrief of each meeting from the past two weeks, newest first: what was worked on, why, and who did it. Numbers in `code font` are the settings in the code, so they can be found and changed later.

---

### December 30, 2026: Testing branch: tuner for the two IMUs
**Contributor:** Shaurya Modi (sn402323red)  **Branch:** `MAV-Testing`

**Goal:** get ready to check the robot's heading with two sensors: the IMU in the Pinpoint (the heading the robot uses) and the one in the Control Hub (a backup).

**New "IMU Compare Tuner" (`Tuning/ImuCompareTuner.java`)**
* Needs open space and a flat wall, and takes about 4 minutes. The Control Hub's IMU must be called `imu` in the robot configuration (`HUB_IMU_NAME`). Keep the robot still in INIT.
* A = next step. While it spins by itself, B or any stick stops it.

  | Step | What happens | What it finds |
  |---|---|---|
  | 1. Hub mounting | Turns once by itself in open space | Which way the Control Hub is mounted |
  | 2. Wall | You push the back flat against a wall | The exact starting angle |
  | 3. Drift | Stands still for `DRIFT_S` (30 s) | How fast each heading creeps |
  | 4. Spin | Spins `SPIN_TURNS` (10) turns by itself in open space | |
  | 5. Same wall again | You push the back flat against the same wall | Each IMU's scale error |
  | 6. Drive | You drive like in a match for at least `DRIVE_MIN_S` (30 s) | How far apart the two normally get |
* If the numbers after step 5 don't make sense (another wall, or not flat), it does steps 2 to 5 again.
* The Pinpoint's scale is only changed if it's more than 0.25% off (`PINPOINT_OK_ERROR`), because goBILDA already calibrates it.
* It ends with 5 lines to **copy into `pedro/Constants.java`**: `HUB_IMU_LOGO`, `HUB_IMU_USB`, `HUB_IMU_SCALE`, `PINPOINT_YAW_SCALAR` and `IMU_WARN_DEG`. They're in the robot log too.

**What the 5 values do**
* `PINPOINT_YAW_SCALAR` is used by TeleOp and the autonomous programs. 0 (the default) keeps goBILDA's calibration, so nothing changes until it's tuned. Going back to 0 needs a robot power cycle.
* The other four are only used by the tuner so far. **TeleOp doesn't compare the two IMUs yet.**

**Still to do:** run it on the robot (it hasn't been yet) and copy the 5 lines in. If `PINPOINT_YAW_SCALAR` isn't 0, re-check the autonomous programs. Then add the comparison to TeleOp.

---

### December 29, 2026: Testing branch: ball-counting autonomous, wall positions and match-safety fixes
**Contributor:** Shaurya Modi (sn402323red)  **Branch:** `MAV-Testing`

**Goal:** cut wasted shooting time out of the autonomous, and fix problems found by reading through all of the code.

**New `Flower_2Tip_Testing` autonomous**
* A copy of `Flower_2Tip_auto` that counts the balls as they leave. Every ball slows the flywheel for a moment, so each rpm dip is one ball.
* A ball counts when the rpm falls `BALL_DIP_RPM` (120) below its highest point. It must climb back `BALL_RISE_RPM` (60) before the next one can count, and dips closer than `BALL_MIN_GAP_S` (0.08 s) are the same ball.
* Once `BALLS_PER_VOLLEY` (4) are out, it waits `LAST_BALL_S` (0.1 s) and goes to the next step. This covers the preloads, point 5 and the top flower. If all 4 are out early at the top flower, the small move left is skipped.
* The shoot times are now the longest it will wait, so a missed dip just means the normal time. `COUNT_BALLS` = false turns the counting off.
* Telemetry "Balls out" shows the count and how deep each dip was.
* It has its own copy of every setting, so changing one autonomous doesn't change the other.

**Walls and obstacles**
* The walls are now at `WALL_MIN_IN` 1.35 and `WALL_MAX_IN` 142.65 (`RobotSize`), because the real field is about 141.3 in wall to wall, not 144. The X auto-drive's obstacle boxes were moved to match.
* This moves every pose that's worked out from a wall:

  | Pose (red) | Before | Now |
  |---|---|---|
  | Flower auto and TeleOp test start | y = 6.98 | y = 8.33 |
  | Park start | x = 6.98 | x = 8.33 |
  | D-pad down corner reset | (6.98, 136.54) | (8.33, 135.19) |

**TeleOp**
* **Auto shoot pauses while the turret swings around.** If the turret is doing a wire-limit side switch, or is more than `PAUSE_FEED_OFF_DEG` (30°) off, feeding stops until it's aimed again. The fixed shot (RB) isn't affected.
* **The drive brakes** when the sticks are let go. Pedro was leaving the motors on coast.
* **X auto-drive:** `LOW_BATTERY_VOLTS` 12 → 11 V (it's read while driving) and `TIMEOUT_S` 4 → 8 s. If no route is found while A is held, the robot goes back to holding its spot.
* Button presses left over from INIT (D-pad down, D-pad up, Back, ...) are ignored at START.

**Limelight**
* The camera's status is only asked for in INIT now (`Vision.checkCamera`, every 1 s). With the camera unplugged, that request could freeze the loop for 0.1 s or more. During the match, "Vision camera" shows connected / NOT CONNECTED.
* If the Limelight isn't in the robot configuration, INIT shows a warning instead of crashing, and the robot aims with odometry only.

**Autonomous**
* The shooting-while-moving aim is now really off in the autonomous programs (`Shooter.teleopMovingComp` starts false).
* `Park_ENTROPY` preselects the TeleOp, like the Flower autonomous.

**Tuners**
* **Flywheel Tuner** edits the settings the flywheel really uses: `FF_TOP_RPM`, `HOLD_KP` and `BANG_BAND_RPM` (P / I / D / F only when `CONTROL` is `HUB_PIDF`).
* **Shot Calibration** prints full `SHOT_TABLE` rows (distance, base rpm, band), so they can be pasted straight in.

**Still to do:** none of this has been tested on the robot. Measure the field wall to wall (W) and set `WALL_MIN_IN` = 72 − W/2 and `WALL_MAX_IN` = 72 + W/2, re-check both autonomous programs from the new start poses, and tune `BALL_DIP_RPM` from the "Balls out" line.

---

### December 26, 2026: Testing branch: X auto-drive reworked, back to the simpler turret tracking
**Contributor:** Shaurya Modi (sn402323red)  **Branch:** `MAV-Testing`

**Goal:** make the X auto-drive move every time X is held, drive straight to the spot without hitting anything, and only shoot once the robot has stopped.

**Removed from December 25**
* The turret's spin compensation (`Turret.SPIN_COMP`, `SPIN_LEAD_S`, `SPIN_VOLTAGE_COMP`) is out. The turret is back to the December 15 tracking, with `MAX_TRACK_RATE` at 8 rad/s.
* So are the trip's speed caps (`SPOT_MAX_*`), the pause when pushed off the spot (`PUSHED_OFF_IN`), `POS_TOL_TIMEOUT_S` and the "Auto-drive arrival" telemetry.

**Moves every time (`Robot.giveDriveToPedro`)**
* **The problem:** Pedro remembers the last power it sent each wheel and doesn't send the same one again, but it doesn't know the sticks changed the motors in between, so a wheel could stay off. The motors also still had the stick directions for the first loop of a trip.
* **The fix:** the motors and Pedro's memory are zeroed, and the directions switched, before Pedro moves the robot. The A hold uses this too.
* It can now start from right against a wall, as long as it drives away from it.
* A stick still held from driving when X is pressed no longer cancels the trip. Only a new push past `STICK_CANCEL` does.
* Turning on the spot faster than `STUCK_TURN_DEG_S` (20°/s) doesn't count as stuck.

**Routes that fit the real robot (`ShootingSpotDrive`)**
* The robot is checked as its real rectangle (`RobotSize`, flower arm down) all along the route, against the obstacles (`CLEARANCE_IN`, 1.5 in) and the walls (`WALL_CLEARANCE_IN`, 0.25 in). Near the start and the spot it may be closer. `ROBOT_RADIUS_IN` isn't used any more.
* It looks for a route in this order, and skips a long way round if a shorter one fits:
  1. Straight to the spot, turning on the way.
  2. Around 1 or 2 obstacle corners.
  3. Straight out to open space, turn there, straight in (`ESCAPE_MAX_IN`, `MIN_TURN_IN`, `TURN_DONE_FRACTION`).
* A spot that would park the robot touching something is moved off it, up to 3 in. If nothing fits, telemetry shows "NO ROUTE" and it doesn't move.
* A few routes are planned in INIT, so the first X press is quick.

**Shoots only when stopped**
* It revs and aims on the way, then feeds once the robot is slower than `STOPPED_SPEED_IN_S` (2.5 in/s) and `STOPPED_TURN_DEG_S` (15°/s) for `FEED_SETTLE_S` (0.15 s), and is within `SHOOT_POS_TOL_IN` (2 in) and `SHOOT_HEADING_TOL_DEG` (5°) of the spot. After `OFF_SPOT_OK_S` (1 s) stopped, it feeds even if it's a bit off.
* It also waits for the flywheel and the turret, at most `FEED_SPEED_TIMEOUT_S` and `FEED_AIM_TIMEOUT_S` (1 s each), counted only while stopped. Once it starts it feeds until X is let go.
* New telemetry "Auto-drive flywheel": actual / target rpm, REVVING or AT SPEED.

**Still to do:** test on the robot. The routes were only checked on a computer (368 trips from 23 starts, no hits).

---

### December 25, 2026: Testing branch: turret keeps up with a spinning robot, calmer X auto-drive
**Contributor:** Shaurya Modi (sn402323red)  **Branch:** `MAV-Testing`

**Most of this was removed or replaced on December 26 (see above).**

**Goal:** stop the turret losing the goal when the robot spins fast, and stop the X auto-drive skidding, turning oddly and shooting before it has arrived.

**Turret keeps up with the robot spinning (`Turret.SPIN_COMP` = true)**
* **The problem:** the smooth aim capped the turret's TOTAL speed at `AIM_MAX_SPEED_DEG_S` (180°/s). Spinning the robot faster than that left the turret behind until it lost the goal. The goal's speed was also worked out from how the target changed, which reacts late.
* **The fix:** every loop the Shooter works out how fast the goal moves for the turret, from the robot's turn rate (read straight from the Pinpoint's IMU, so no lag) and its driving speed. The turret is driven at that speed on top of its aiming. The faster the robot spins, the faster the turret spins the other way.
* The smooth aim limit now only limits **catching up** to the goal, not following it. Aiming onto the goal stays slow and smooth, but a fast spin is followed at full turret speed. A sudden change in spin is followed straight away.
* `SPIN_LEAD_S` (0.03 s) aims that far ahead along the goal's motion, to make up for the loop and motor delay.
* `SPIN_VOLTAGE_COMP`: the feedforward (`kV`, `kS`) is scaled by `SPIN_COMP_REF_VOLTS` (12 V) / battery volts, so the turret still reaches the speed it needs on a tired battery.
* `MAX_TRACK_RATE` 8 → 15 rad/s (only used when there is no goal speed from the Shooter, for example the turret tuner).
* Telemetry "Turret tracking" shows the goal speed and "from robot spin + drive". The autos get this too (same Shooter code).
* **Tuning:** turret still falls behind a fast spin: raise `SPIN_LEAD_S` a little (or `kV`). Runs ahead: lower them.

**X auto-drive to a shooting spot (`ShootingSpots`, `ShootingSpotDrive`)**
* **Waits until it has arrived to shoot.** It still revs to the spot's rpm and aims on the way, but nothing is fed until the robot is on the spot (`SHOOT_POS_TOL_IN`, 1.5 in, and `SHOOT_HEADING_TOL_DEG`, 4°), stopped (`STOPPED_SPEED_IN_S`, 2 in/s, and `STOPPED_TURN_DEG_S`, 15°/s, so no skid, slide or turn) for `FEED_SETTLE_S`, the flywheel is at speed and the turret is aimed. Before, Pedro saying "path over" counted as arrived, even while the robot was still sliding.
* If Pedro's hold sits a bit off the spot, after `POS_TOL_TIMEOUT_S` (1 s) stopped within twice the tolerance is enough, so it can't wait forever.
* `FEED_AIM_TIMEOUT_S` 1 → 0 s (0 = never feed unaimed).
* If it gets pushed off while feeding (more than `PUSHED_OFF_IN`, 3 in, or moving faster than 3 × `STOPPED_SPEED_IN_S`), feeding pauses until it has settled back on the spot.
* **Turns while driving:** the turn to the spot's heading is done by `TURN_DONE_FRACTION` (0.6) of the way, so it arrives already facing the right way instead of finishing the turn on the spot. The route is still the straight line, or around the obstacle corners by the shortest way.
* **No skid:** Pedro's top speed and acceleration are capped for the trip only (`SPOT_MAX_SPEED_IN_S` 55 in/s, `SPOT_MAX_ACCEL_IN_S2` 100 in/s², `SPOT_MAX_DECEL_IN_S2` 0 = Pedro's own; 0 = no cap). They're Pedro path modifiers, so the A hold and the autos are not changed.
* Telemetry "Auto-drive arrival" shows the distance and heading off the spot, the speed and turn rate, and "SETTLED". The status says what it's waiting for (on spot, stop, settle, speed, aim).

**Still to do:** test both on the robot. If the auto-drive still skids, lower `SPOT_MAX_SPEED_IN_S` / `SPOT_MAX_ACCEL_IN_S2`.

---

### December 15, 2026: Testing branch: shooting while moving, turret tracking and the automatic turret tuner
**Contributor:** Shaurya Modi (sn402323red)  **Branch:** `MAV-Testing`

**Goal:** stop the turret overshooting when the driver aims before reaching the spot, and stop shots drifting left or right when shooting while driving.

**Turret tracking (`Turret.TRACKING_FF` = true)**
* **The problem:** the turret only reacted to how far off target it was. While the robot drives or turns, the target angle keeps moving, so the turret lagged behind, sped up to catch it, and flew past when the robot stopped.
* **The fix:** the turret now measures how fast its target angle is moving and drives at that speed too (`kV` × target speed, `kV` = 0.0246 from the turret's top speed). The braking (`kD`) works on the difference from the target's speed, so it brakes as the target stops instead of coasting past.
* A target jump faster than `MAX_TRACK_RATE` (8 rad/s, for example a vision step) isn't treated as motion. When the target is still, the turret behaves exactly as before.
* The old turning lead (`Shooter.TURN_LEAD_S`) is now 0: it used a delayed turn-rate reading and kept leading after the robot stopped.
* **Slow-down near the wire limits (`Turret.LIMIT_SLOWDOWN`):** within `LIMIT_SLOW_ZONE_DEG` (30°) of a limit the power toward it shrinks to `LIMIT_CREEP_POWER` (0.15), and if the turret is too fast to stop in the distance left (`LIMIT_DECEL_DEG_S2`, 4000°/s²), power toward the limit is cut so the brakes stop it. Before, power was only cut once it was already at the limit, so a fast turret could coast past.
* `Turret` is now `@Config`, so `kP`, `kD`, `kS`, `kV` and `TRACKING_FF` can be changed live in FTC Dashboard. The autos use the same turret code, so they track better too.

**Shooting while moving (TeleOp only, `Robot.MOVING_SHOT_COMP_TELEOP` = true)**
* The ball carries the robot's speed, so the turret aims at the goal shifted against the motion (goal − speed × flight time, flight time from the distance, see below).
* The shot map rpm comes from the distance to that shifted goal (`LEAD_ADJUSTS_RPM`): driving toward the goal lowers it, driving away raises it.
* Updated every loop, while moving and after stopping. Below `MIN_LEAD_SPEED_IN_S` (2 in/s) the shift fades to zero, so a stopped robot aims at the real goal and odometry jitter can't wiggle the aim.
* The autos keep `Shooter.MOVING_SHOT_COMP` (off). RB's fixed shot holds the turret still, so it isn't compensated.
* **Flight time by distance (`Shooter.USE_FLIGHT_TABLE` = true):** a far shot spends longer in the air than a close one, so the flight time comes from a table instead of one ball speed: `FLIGHT_S_24IN`, `FLIGHT_S_48IN`, `FLIGHT_S_72IN`, `FLIGHT_S_96IN`, `FLIGHT_S_120IN` (seconds in the air from that distance). In between it's interpolated, past the ends extrapolated from the end rows. The defaults (0.16, 0.32, 0.48, 0.64, 0.80 s) equal the old 150 in/s, so nothing changes until tuned. `USE_FLIGHT_TABLE` = false goes back to distance / `BALL_SPEED_IN_PER_S`.
* **Tuning, one row at a time:** from that distance, strafe past the goal at a steady speed holding RT. Balls land behind the motion (still drifting the way you drive): raise that row's time; ahead: lower it. Or film a shot at 240 fps and count the frames from leaving the shooter to reaching the goal. `LEAD_GAIN` (1.0) scales the whole lead.
* Telemetry: "Moving shot" shows the speed and aim shift; "Turret tracking" shows the target's and the turret's speed (they should match while driving).

**Automatic turret tuner (`Tuning/TurretTuner.java`, "Turret Tuner (auto)")**
* Start the turret at HOME, the same start as auto and TeleOp (turret 0, shooter pointing back). Press START and it runs by itself (about 2 minutes):
  1. `kS`: creeps the power up until the turret moves, each direction.
  2. `kV`: open loop at 0.15 and 0.25 power both ways, measures the speed. It stops `KV_LIMIT_MARGIN_DEG` (100°) before the limits, and the turret's own closed loop then brakes and holds it.
  3. `kP` / `kD`: big (90° ↔ 270°) and small (30°) steps; tries more and less of each, keeps what settles fastest without overshooting, repeats with smaller changes.
  4. `kV` again: sweeps the target at 90°/s and corrects `kV` until the turret doesn't lag or run ahead.
  5. A final check step, then back HOME.
* Circle (B) aborts: motor off, then home. A failed measurement keeps the old value and says so.
* The new gains are live for that run only: **copy them from the screen into `Turret.java`.**

**Other TeleOp changes**
* **Ends itself at 2:01** (`Robot.MATCH_END_S` = 121 s from START). `stop()` still runs, so the pose is saved and everything turns off. "Match time left" counts down in telemetry. `AUTO_END` = false turns it off for practice.
* **"Auto shoot" status line:** shows what auto shoot is doing or waiting for: idle, shooting, rpm not in the band yet, turret not aimed (or goal outside its limits), or settling.
* **Wall fix works under defense (`WallOdometryFix.DRIFT_CHECK` = true):** a fix is only taken if odometry drift can explain it. Moving the robot TOWARD the wall is allowed only up to `DRIFT_BASE_IN` (1 in) + `DRIFT_PER_100IN` (2 in) per 100 in driven since that axis was last exact (max `MAX_FIX_IN`); more means a defender or ball is between the robot and the wall, so it's ignored. Moving it AWAY from the wall (odometry says it's inside the wall) is always taken. The heading may only snap by `HEADING_BASE_DEG` (1°) + `HEADING_DRIFT_PER_TURN_DEG` (1°) per full turn since the last heading fix; more means the robot is twisted, not flat, so the whole fix is ignored. The D-pad down corner reset zeroes the budgets. Telemetry "Wall fix allows" shows the current limits.
* **Limelight status every 0.25 s (`Vision.STATUS_EVERY_MS`):** asking the camera for its status is a network request that waits for the reply, so it's no longer done every loop.
* **Faster shooting (TeleOp):**
  * **Gate pre-open (`Robot.GATE_PREOPEN`):** while RT / RB is held, the gate opens once the flywheel is within `GATE_PREOPEN_RPM` (300 rpm) of its target, with the transfer and intake stopped (`HOLD_OPEN`), so no ball goes in early. The gate's `FEED_DELAY_MS` wait now overlaps the spin-up, and feeding starts the moment the flywheel is ready. Let go of RT = the gate closes.
  * `AUTO_SHOOT_SETTLE_MS` 100 → 50 ms.
  * The flywheel idles at `Shooter.IDLE_RPM` (2250 rpm) between shots, so spin-up starts closer to the shot speed.
* **Always aim, smoothly (TeleOp, `Robot.ALWAYS_AIM_TELEOP` / `SLOW_AIM_TELEOP`):** the turret keeps aiming at the goal while not shooting (instead of parking home), so it's already on target when RT is pulled. It no longer snaps: it follows a smooth setpoint that speeds up at `Turret.AIM_ACCEL_DEG_S2` (720°/s²), cruises at `AIM_MAX_SPEED_DEG_S` (180°/s) and slows down to land exactly on the goal, with a tighter `AIM_DEADBAND_DEG` (1°). When the goal moves (driving, turning) the setpoint moves with it. The autos keep their own fast aiming and park home.
  * **Fast side switch (`Turret.FAST_SIDE_SWITCH`):** the wire limits still apply. When the goal passes a limit, the aim flips to the other side (almost a full turn the other way, so the wires never wrap). That flip (a goal jump of more than `SIDE_SWITCH_DEG`, 90°, in one loop) is done as a fast full-power snap like before; once the turret is within `SNAP_DONE_DEG` (10°) of the goal, the smooth aim takes over again. Telemetry shows "FAST SIDE SWITCH" while it runs.
* **Intake battery compensation (`Intake.VOLTAGE_COMP` = true):** the intake power is scaled by `COMP_REF_VOLTS` (12 V) / battery volts (read every `VOLTS_READ_MS`, 250 ms), so it runs the same on a tired battery. Intake only, not the transfer.

**Still to do:** run the turret tuner and copy the gains in, then tune `BALL_SPEED_IN_PER_S` on the field. Nothing here has been tested on the robot yet.

---

### December 15, 2026: Testing branch: hold RT to auto shoot
**Contributor:** Shaurya Modi (sn402323red)  **Branch:** `MAV-Testing`

**Goal:** the driver holds one button to shoot and never feeds a ball into a flywheel that isn't up to speed.

**Auto shoot (TeleOp, both control schemes, `Robot.AUTO_SHOOT` = true)**
* **Hold RT:** the flywheel revs and the turret aims.
* **At speed:** once the flywheel has stayed within `AUTO_SHOOT_RPM` (40 rpm, the same band the autos wait for) of its target for `AUTO_SHOOT_SETTLE_MS` (100 ms), and the turret is aimed (`AUTO_SHOOT_NEEDS_AIM`), it feeds by itself: gate opens, then the transfer and intake push.
* **Keeps going:** it keeps feeding for the rest of the hold. The rpm dips with every ball, so it doesn't stop between balls.
* **Let go of RT:** feeding stops at once (the gate still clears a ball halfway through, `FEED_RELEASE_MS`).
* **RB:** fixed shot, auto shoots the same way. It doesn't wait for the turret to aim.
* **A now only holds the robot in place** (Pedro Pathing). RT alone shoots while driving; RT + A shoots locked in place. The moving-shot aim (`Shooter.MOVING_SHOT_COMP`) is still off, so shots while driving aim straight at the goal.
* The X auto-drive to a shooting spot still feeds on its own, as before.
* `AUTO_SHOOT` = false goes back to the old way: RT revs and buzzes when at speed, A feeds and holds in place.

**Rumble:** the controller now vibrates only while balls are actually being shot (gate open and the transfer pushing), whether from auto shoot or the X auto-drive. The "at speed" buzz only runs when `AUTO_SHOOT` is off.

**Feed wheels off while intaking (`Transfer.FEED_WHEELS_WHILE_INTAKING` = false)**
* While only intaking, the feed wheels (the 2.5 in white wheels right before the shooter, `transferMotor`) stay off. The intake motor alone (rollers and surgical tubing) brings the balls in.
* While feeding, everything runs: gate, feed wheels and intake. Outtake still runs everything backwards.
* This applies everywhere that intakes: TeleOp, the Flower auto and the tuners. The auto's `FIRST_FLOWER_TRANSFER_POWER` is ignored while it's off.
* `true` goes back to the old way (feed wheels at `INTAKING_POWER`, 0.75, while intaking). Editable live in Panels / FTC Dashboard.

**Still to do:** test on the robot, and check that the intake alone pushes the balls up to the gate (in TeleOp and the auto). `Robot` isn't `@Config`, so the `AUTO_SHOOT_*` settings are changed in the code, not live in Panels.

---

### December 14, 2026: Testing branch: odometry + shot tuner and battery tracking
**Contributor:** Shaurya Modi (sn402323red)  **Branch:** `MAV-Testing`

**Goal:** one OpMode that tunes everything for odometry and shooting, and a log that shows which batteries are getting weak.

**Odometry + Shot Tuner (`Tuning/OdometryShotTuner.java`, "Odometry + Shot Tuner" in the Tuning group, RED only)**
* **Start:** bottom-left corner (red wall + audience wall), intake facing the garden (heading 90°). The start pose comes from `RobotSize`.
* **Menu:** D-pad up / down picks a stage, A starts it, the sticks drive slowly. B stops a stage (at a shooting target B logs LONG, so there it's Start).
* Every result is shown on telemetry and saved to `/sdcard/FIRST/odometry_shot_tuner.txt`. Panels edits are lost when the app restarts, so copy the printed numbers into the code.

  | Stage | What it does | Result |
  |---|---|---|
  | 1. Pod offsets | Drives to (24, 30) and spins 3 turns each way. If the pod offsets are wrong, the odometry traces a circle; it fits that circle | `RobotSize.X_POD_LEFT_IN` / `Y_POD_FORWARD_IN`. A = use them now |
  | 2. Pod scale | Drives 72 in forward, then strafes 48 in. You tape-measure the real distance and enter it with the D-pad | `RobotSize.POD_TICKS_PER_MM`. A = use it now |
  | 3. Turret | Steps the turret through `TURRET_STEPS_DEG` (90, 0, 180, 0) | Settle time, overshoot and error for each step. "Turret angle deg" / "Turret target deg" graph in Panels |
  | 4. Spot rpm | Drives to each of the 8 shooting spots. LT load, RT feed, D-pad rpm / turret trim, X / Y / B log short / good / long | A writes the rpm into `ShootingSpots`, Back skips |
  | 5. Shot map | Same at 7 points 30–105 in from CELL A | `SHOT_TABLE` rows to paste into `ShooterCalculator` |
* Suggested order: 1, then 2, then 1 again (the scale changes the spin result).
* Safety: every drive has a timeout, the spin gives up after `SPIN_TIMEOUT_S` (30 s) if the robot isn't turning, and B always stops. Keep a hand on STOP and leave room around the bottom-left of the field.
* `RobotSize.POD_TICKS_PER_MM = 0` keeps the goBILDA 4-bar pod default (19.894 ticks/mm). `pedro/Constants.applyPodOffsets()` uses it in every OpMode when it's set.

**Battery tracking (`BatteryTracker.java`, in TeleOp, Park, Flower auto and the tuner)**
* Number the batteries. In INIT, **D-pad left / right** picks the battery in the robot (remembered between runs).
* Each run adds a line to `/sdcard/FIRST/battery_log.csv`: date, battery, OpMode, seconds, start volts, lowest volts, average volts, seconds at or below `SAG_VOLTS` (9.0 V), number of dips.
* INIT shows that battery's last `HISTORY_RUNS` (5) runs, "LOW: charge it?" under `LOW_START_VOLTS` (12.6 V), and **"RETIRE?"** if it sagged to 9 V in `RETIRE_SAG_RUNS` (2) or more of them.
* **"Battery V"** and **"Battery lowest V"** are numbers: add them to a Panels Graph to watch the battery live.
* TeleOp uses the brownout guard's reading, so the battery isn't read twice per loop.

**Still to do:** run the tuner on the field (stage 1 first), copy the numbers into the code, and number the batteries.

---

### December 14, 2026: Testing branch: odometry based on the robot's real size, wall-touch fix, brownout guard, light bar
**Contributor:** Shaurya Modi (sn402323red)  **Branch:** `MAV-Testing`

**Goal:** the odometry slowly got off during matches. Two of the reasons came from the code assuming a different robot size than Maverick's. This fixes those and adds three TeleOp helpers. Every part has an on/off switch in Panels.

**Robot size (`RobotSize.java`, numbers from the CAD, still to tune with a tape measure)**
* All distances are from the middle of the 4 mecanum wheels, the point the robot spins about and the point the odometry reports:

  | Edge | Distance from center |
  |---|---|
  | Front (intake funnels, flower arm up) | 8.23 in |
  | Front, flower arm down | 12.15 in |
  | Back (back plate) | 7.46 in |
  | Left / right (outer drive plates) | 6.98 in each |
* **Odometry pod offsets fixed.** The CAD has the forward-measuring pod **3.76 in left** of center and the strafe pod **3.24 in behind** it. The code had 2.95 / 2.33, about 1.2 in off.
  * A wrong offset makes the position move whenever the robot turns: about 1.7 in after a 90° turn and 2.4 in after a half turn.
  * Every pose fix (D-pad down, Limelight, auto handoff) then locks that error in.
  * `pedro/Constants.applyPodOffsets()` now uses the `RobotSize` numbers in every OpMode. `USE_POD_OFFSETS = false` puts the old ones back.
* **Start poses against a wall come from the size** (`SIZE_BASED_POSES`). The old numbers assumed a bigger robot:

  | Pose | Before | Now |
  |---|---|---|
  | Flower auto and TeleOp test start (left side on the audience wall) | y = 8.21 | y = 6.98 |
  | Park start (left side on the red wall) | x = 9.07 | x = 6.98 |
  | D-pad down corner reset (red, facing 270°) | (8.3, 133.3) | (6.98, 136.54) |

  * The coordinate along the wall is still the typed number.
  * `RED_CORNER_GAP_X_IN` / `_Y_IN` (in `OdometryReset`) cover a field element that keeps the robot off a corner wall.
  * The robot is placed on the field exactly as before. Only the number the code believes changed.
* The Panels field now draws the robot's real outline instead of a 16 in circle.
* **The autonomous programs' real positions move by about 1–2 in** because of the new pod offsets and start poses. Re-check the Flower auto's shots and Park.

**Wall-touch odometry fix (`Drive/WallOdometryFix.java`)**
* Push the robot flat into a wall: left stick into it, no turning, still for `STILL_TIME_S` (0.3 s).
  * The distance from that wall is set from `RobotSize`, and the heading snaps to the nearest 90°.
  * In a corner both x and y are fixed.
  * It fixes once per touch.
* Skipped when:
  * more than `SQUARE_DEG` (8°) off square to the wall
  * the fix would be over `MAX_FIX_IN` (6 in) or `MAX_FIX_DEG` (10°): probably a ball or a robot in the way
  * the touching face is the front while the flower arm is down or in BLOCKER
  * a flower is on that stretch of wall
  * Pedro is driving or holding
* After a real fix, the vision correction is reset, like D-pad down. Telemetry: **"Wall fix"** and **"Wall fix last"**.

**Brownout guard (`Drive/BrownoutGuard.java`, `pedro/ScaledMecanum.java`)**
* With the battery at `BROWNOUT_VOLTS` (**9.0 V**) or below, the drive drops at once to `MIN_DRIVE_SCALE` (60%). Above `RECOVER_VOLTS` (9.4 V) it climbs back to full over `RECOVER_TIME_S` (0.5 s).
* It covers the sticks and Pedro (auto-drive and hold). It never touches the flywheel, intake or transfer, so shots keep their speed and the hubs don't brown out and reset.
* It reads the battery every 40 ms. The autonomous programs always run at full power.

**Controller light bar (`ControllerLights.java`, PS4 / PS5 controllers only)**
* **Purple:** auto-drive is driving to a shooting spot.
* **Green:** at speed and aimed, safe to feed.
* **Yellow:** revving.
* **Alliance color:** anything else.
* Every color is editable in Panels. A color is only sent when it changes.

**Cleanup:** the old `TestCode/` folder (Rooster code, old autos, the untested 3-tip autos, old path files) was removed from `MAV-Testing` only. It's still on the other branches.

**Still to do:**
1. Measure the bumper and pod distances on the real robot.
2. Spin test: set the pose with D-pad down and spin in place. x and y should stay within about 0.3 in. If they swing in a circle, adjust the pod offsets.
3. Re-check the Flower auto and Park.
4. Watch "Wall fix" telemetry against each wall.

---

### December 13, 2026: Testing branch: TeleOp keeps the autonomous's live odometry
**Contributor:** Shaurya Modi (sn402323red)  **Branch:** `MAV-Testing`

**Goal:** make TeleOp always start from where the odometry pods actually measured the robot to be during the autonomous, not from a saved or planned number.

**The problem:** the autonomous already saved its live pod reading every loop. But when TeleOp started, Pedro and `Drive` both reset the Pinpoint to 0,0,0, then wrote the autonomous's last saved pose back in. Any movement after that last save was lost.

**Live odometry handoff (`PoseHandoff.java`, `Robot.java`, `pedro/Constants.java`, `Drive.java`)**
* **TeleOp no longer resets the Pinpoint after an autonomous.** The Pinpoint keeps counting from the autonomous's start right through TeleOp (`Constants.create(hardwareMap, keepPose)`, `Drive(hardwareMap, keepPose)`). The autonomous programs and other OpModes still reset as before.
* **It checks the count is real.** In INIT, TeleOp compares the Pinpoint's live pose with the autonomous's last saved pose:
  * Within `MATCH_IN` (6 in) and `MATCH_DEG` (15°): the live pose is used exactly as it is. Telemetry shows **"Odometry source: LIVE"**.
  * Otherwise the Pinpoint must have lost power or been reset, so the autonomous's last live pose is written in. Telemetry shows **"SAVED"**.
* **The autonomous's pose is always used** if it was saved in the last `MAX_AGE_S` (300 s). The old "already used by a TeleOp" rule is gone. Y in INIT still switches to the test start pose.
* **TeleOp saves its own live pose every loop.** A TeleOp restarted mid-match carries on from it within `TELEOP_RESUME_S` (60 s). After that, a practice run starts from the test pose.

**Drive to a shooting spot: feed only when aimed**
* The auto-drive now also waits for the turret to be aimed (`ShooterCalculator.isAimed`) before feeding. Turn it off with `FEED_WAIT_FOR_AIM`. It feeds anyway after `FEED_AIM_TIMEOUT_S` (1 s), so it can't get stuck.
* Telemetry shows what it's waiting for: speed, aim, or both.

**Still to do:** run an autonomous, then INIT TeleOp. Check that it says **LIVE** and that the pose matches where the robot really sits.

---

### December 13, 2026: Testing branch: drive to a shooting spot and Limelight position correction
**Contributor:** Shaurya Modi (sn402323red)  **Branch:** `MAV-Testing`

**Goal:** try two new TeleOp features on the testing branch. Both can be turned off in Panels, and every setting is editable there.

**Drive to a shooting spot and shoot (`ShootingSpots.java`, `Drive/ShootingSpotDrive.java`)**
* **Hold X:** Pedro Pathing drives to the best shooting spot on our side of the field.
  * With the battery under `LOW_BATTERY_VOLTS` (12 V), it always goes to the low-battery spot.
  * Otherwise it goes to the nearer of the 2 normal spots.
* **Tap X once, then hold:** it goes to the double-tap spot.
  * A tap is a press shorter than `TAP_MAX_MS` (200 ms). Then press and hold within `TAP_WINDOW_MS` (400 ms).
  * A tap alone never moves the robot. Because of that, a plain hold waits 200 ms before driving.
* **Right stick press:** this trip goes to the other side, for when the HIVE is tipped down on our side.
* **Goes around the HIVE stands and the flowers.** Each obstacle is grown by the robot's size, and the robot detours through 1 or 2 corners if the straight line is blocked. It turns to the spot's heading on the way.
* **Shoots on its own** (`SHOOT_AT_SPOT`):
  1. While driving, the flywheel revs to the spot's own rpm (`RED_*_RPM`, not the shot map), and the turret aims at the CELL on the spot's side.
  2. Once it holds the spot, it waits `FEED_SETTLE_S` (0.15 s) and for the flywheel to reach speed (at most `FEED_SPEED_TIMEOUT_S`, 1 s).
  3. It feeds until X is let go.
  4. Letting go of X gives the driver full control again.
* **The spot rpm were worked out from today's shot map** at each spot's distance to its CELL. They don't follow later shot map changes, so retune them by hand.

  | Spot | Distance | RPM |
  |---|---|---|
  | Bottom double-tap | 55.4 in | 3161 |
  | Bottom 1 | 50.2 in | 3073 |
  | Bottom 2 | 51.9 in | 3102 |
  | Bottom low battery | 33.5 in | 2964 |
  | Top double-tap | 47.7 in | 3054 |
  | Top 1 | 49.4 in | 3077 |
  | Top 2 | 45.2 in | 3044 |
  | Top low battery | 32.8 in | 2979 |
* **Cancels** on a stick moved past `STICK_CANCEL` (0.3), after `TIMEOUT_S` (4 s) without arriving, or when stuck for `STUCK_TIME_S` (0.5 s). There's no rumble (rumble is only for shooting).
* All 8 spots are set for red. Blue uses each spot turned half a turn about the field center, with the same rpm.

**Limelight position correction (`Shooter/Vision/LimelightPoseCorrection.java`)**
* Gently pulls the odometry x and y toward the position the Limelight measures from the AprilTags. That way the distance, and so the flywheel speed, come out right, not just the turret angle. Heading is never changed.
* Uses MegaTag2 by default (`USE_MEGATAG2`). It works with the turret-mounted camera by using the turret angle at the moment each picture was taken. In the Limelight web page, set the camera's robot-space pose to all 0.
* Only uses good pictures: enough tags, close enough, recent, robot and turret nearly still, inside the field, and within `MAX_JUMP_IN` (12 in) of odometry.
* Moves the pose in small steps: `GAIN` 15% of the error, at most `MAX_STEP_IN` (0.75 in), at most every 100 ms.
* Paused while Pedro holds the robot or auto-drive is running.
* The **"LL pose calib"** telemetry shows which `FIELD_ROTATION_DEG` fits best.
* `ENABLED` starts **false**. TeleOp still runs if the Limelight isn't in the robot configuration.

**Still to do:** test both on the robot.
* Check `FIELD_ROTATION_DEG` with the calib line before turning on `ENABLED`.
* Check that the spots are reachable and the routes clear the HIVE stands.
* Fine-tune the spot rpm from real shots.

---

### December 13, 2026: Odometry and vision fixes after the competition
**Contributor:** Shaurya Modi (sn402323red)  **Branch:** `MAV-Working`

**Goal:** fix the problems seen at the competition. The biggest was that the turret didn't correct itself with the camera when the odometry got off.

**Odometry**
* **PedroPathing is now the localizer in TeleOp too** (`PedroLocalization.java`). It's switched on and off live in Panels with `PedroPathing_Localization` (default `true`). Both settings read the same Pinpoint, so switching mid-run doesn't make the pose jump.
* **One set of odometry pod settings.** `Drive` used to set its own pod offsets, which didn't match Pedro's. TeleOp, the autonomous and Shot Calibration now all use the ones in `pedro/Constants.java`. Change them only there.
* **The start pose is checked before the autonomous drives** (`StartPose.java`). The Pinpoint drops a pose written while it's still calibrating, so the autonomous now writes the start pose during INIT and keeps re-writing it until the Pinpoint reads it back. Telemetry shows **"Odometry: SET"** when it's in.
* **The corner reset is now tunable** (`OdometryReset.java`). The D-pad down reset pose has separate Red and Blue values, editable in Panels. Our robot isn't standard-size, so the old pose was a little off. To set it:
  1. Drive into the corner with good odometry.
  2. Read the **"Corner reset: copy these"** telemetry line, which shows the exact pose to 2 decimals.
  3. Type those numbers in.

**Vision (`Vision.java`, rewritten)**
* **Centers between the middle 2 tags first.** When the camera sees both middle tags of the up CELL, the turret centers exactly between them, whether or not it also sees the outer two. Only when a middle tag is missing does it fit a line through whatever tags it sees.
* **It now recovers when the odometry jumps.** Before, after a bump, every new reading was more than `OUTLIER_DEG` (25°) away from the old correction, so it was thrown out forever. Now `RESEED_AFTER` (3) readings in a row that agree with each other make the correction jump straight to them. Telemetry shows "re-seeded".
* **Corrects while moving.** Each picture is matched to where the robot and turret were when it was *taken*, not when it arrived. So the motion limits were raised: turret `MAX_TURRET_SPEED_DEG_S` 35 → 90°/s, robot turn `MAX_ROBOT_TURN_DEG_S` 35 → 60°/s. `MAX_CORRECTION_DEG` went 20 → 30°.
* Every Vision setting is now editable in Panels and FTC Dashboard.

**Turret**
* **Always the shortest turn that stays inside the wire limits.** The trims, TeleOp angle bias and vision correction used to be added *after* the turret picked its angle, so near a limit they could get cut off. Now everything is included before the choice.
* The limits (`TURRET_MIN_DEG` 0, `TURRET_MAX_DEG` 360 = 180° each way from straight forward) and the turret's position on the robot are editable in Panels.

**Other**
* **Park autonomous:** now works on both alliances (X = blue, B = red in INIT; Blue drives the mirrored path) and hands the picked alliance to TeleOp.
* Moved the two 3-tip autonomous programs to `TestCode/` until they're tested.

**Still to do:** test it all on the robot. Check that **"Vision tag tx"** is positive for a tag right of the camera's center, and calibrate the corner reset on both alliances.

---

### December 12, 2026: Competition day 🏆
**Contributors:** Shaurya Modi (sn402323red), Nitin S.  **Branch:** `MAV-Working`

**Result:** we finished qualification matches in **3rd place**, made it to the **finals as an alliance** in the playoffs, and **we advance to Semi-Regionals!**

Changes made through the day:

**TeleOp**
* **Fixed shot (Nitin S.):** hold RB for a shot that doesn't trust odometry.
  * The flywheel runs at the shot map's speed for `FIXED_SHOT_DISTANCE_IN` (48 in), whatever the odometry says.
  * Hold RB + A to feed.
  * The turret stays where it was when RB was pressed (`FIXED_SHOT_HOLDS_TURRET`).
* **Flower BLOCKER:** D-pad right puts the flower arm a little below up (`FLOWER_BLOCKER_POSITION` = 0.5467), to block other robots' shots. Press again to go back.
* **The corner reset moved to the top corner** (Nitin S.): red (8.3, 133.3) facing 270°.
* **The start pose is set during INIT,** and telemetry shows "Odometry: SET" once the Pinpoint reads it back. Y in INIT switches between the autonomous's pose and the test start pose.

**Auto → TeleOp handoff (`PoseHandoff.java`)**
* The autonomous saves the pose, turret angle and alliance **every loop**, so TeleOp gets the latest pose even if the autonomous is stopped early.
* It's also written to a file on the Control Hub, so it survives the app restarting.
* TeleOp only uses it if it's recent and no TeleOp has used it yet.

**Autonomous**
* **`Flower_2Tip_auto`:**
  * The preloads now rev for at least `PRELOAD_REV_MIN_S` (1.78 s) and at most `PRELOAD_REV_MAX_S` (2.2 s) before feeding.
  * Retuned the trims: top flower −6.67 rpm, point 5 −17.68 rpm.
  * Preload feed power is now 0.9.
* **Park moved to the corner end of the parking zone** (point 8 at y = 123.6). The robot turns to the park heading on the way there. `PARK_AT_S` is now 28 s.
* **New `Flower_3Tip_sync_auto`:** starts against the top wall and uses the Limelight to wait for the alliance partner to tip the far CELL up before shooting (`Vision.cellTagsInView`).
* **New `Park` autonomous** (`Park_ENTROPY`): just drives into the parking zone.

**Shot map:** the far adjustment changed from 80 to 110.

---

### December 11, 2026: Top-flower back-out and TeleOp aim biases
**Contributor:** Shaurya Modi (sn402323red)  **Branch:** `MAV-Working`

**Goal:** get more balls out of the top flower, and fix TeleOp shots that were off at some distances.

**Autonomous (`Flower_2Tip_auto`)**
* **Back out and re-ram at the top flower,** instead of the side shimmy (`TOP_BACKOUT`):
  1. Intake for `TOP_BACKOUT_AFTER_S` (0.4 s).
  2. Back straight out `TOP_BACKOUT_IN` (3.4 in).
  3. Ram straight back in.

  All of this happens inside `TOP_INTAKE_S` (2 s).
* **Retuned on the field:**
  * Times: `TOP_SHOOT_S` 1.5 s, `PRELOAD_SHOOT_S` 2.85 s, `REV_MAX_S` 1.05 s, `PARK_AT_S` 28.5 s.
  * Stuck timeout: 0.6 s and 0.5 in.
  * The unjam is off (`UNJAM_S` = 0).
  * Trims: top flower −26.67 rpm and −1°, point 5 −32.68 rpm, preloads +15 rpm.

**TeleOp**
* **Turret angle bias per range** (`AngleCloseShotMap` / `AngleMedShotMap` / `AngleFarShotMap` = 0 / 1 / 1°). It's blended smoothly between shot map rows and only used in TeleOp; the autonomous has its own trims.
* **Top close rpm trim** (`TopCloseRpmTrim`, +20 rpm): only for close shots at the top CELL, which were off at close range.
* Ready rumble tightened: `READY_RUMBLE_RPM` 200 → 40 rpm.

**Shooter and transfer**
* Shot map adjustments retuned to **265 / 160 / 80** rpm.
* Shooting while moving (`MOVING_SHOT_COMP`) was turned **off** after testing.
* `FEED_POWER` 0.95, `FEED_RELEASE_MS` 200 → 100 ms.

---

### December 10, 2026: Shooting while moving, Blue aiming fix and a faster top flower
**Contributor:** Shaurya Modi (sn402323red)  **Branch:** `MAV-Working`

**Goal:** fix the autonomous aiming on Blue, speed up the top flower, and try shooting while driving.

**Blue CELL aiming fix (autonomous)**
* On Blue, the autonomous aimed at the wrong CELL. It now picks the CELL on the robot's half of the field the same way TeleOp does (`cellForHalf`), by looking up where CELL A and B are for *this* alliance.

**Shooting while moving (`Shooter`, `MOVING_SHOT_COMP`)**
* A ball leaves the robot carrying the robot's own speed, so the turret aims at a "virtual" goal shifted against the robot's motion.
* The turret also turns ahead of the robot's rotation (`TURN_LEAD_S`).
* Speed is measured from the pose every loop. (Turned off again on December 11.)

**Autonomous (`Flower_2Tip_auto`)**
* **The top flower now intakes first, stops, then shoots,** instead of shooting while still intaking:
  1. Intakes for `TOP_INTAKE_S`.
  2. Holds still until the robot is slower than 1 in/s, at most 1 s.
  3. Shoots.

  The flywheel revs the whole time.
* **Every pose is editable in Panels** (`START_X`, `P1_X` … `P8_H`). Changes made in INIT show on the Panels field right away.
* **Every period has its own feed power and intake power** (`PRELOAD_FEED_POWER`, `TOP_FEED_POWER`, `FIRST_FLOWER_INTAKE_SCALE`, …).

**TeleOp**
* **Position hold moved to the feed button.** While A is held, Pedro holds the robot in place, so it can't be pushed off its spot while shooting.

**Other**
* `FEED_POWER` 0.6 → 1.0. The transfer's intaking power is now its own setting (`INTAKING_POWER`, 0.75). `Transfer` is now editable in Panels and FTC Dashboard.
* Shot map adjustments 220 / 140 / 110. Vision motion limits 35°/s.

---

### December 9, 2026: Planning the alliance 3-tip autonomous
**Contributor:** Shaurya Modi (sn402323red)  **Branch:** `MAV-Working`

**Goal:** plan an autonomous where **both alliance robots together get 3 tips**. Our 2-tip takes 29.7 of the 30 s, so we can't add a third flower on our own.

**The alliance plan**
* **We do the two flower tips. The partner team does the GARDEN,** because their GARDEN pickup is consistent and ours isn't. They're also very accurate shooters.
* **The robots swap halves of the field.**
  * We start at the **top** and finish at the bottom.
  * The partner starts at the **bottom** (55, 8), picks up in the GARDEN, shoots, then drives up to the top once we've left it.
* **The plan is safe because of timing, not because the routes are apart.** Each robot passes through spots where the other stops. A simulation of both path files (visualizer speeds, estimated action times) found no collision while moving: the closest approach was over 24 in. It also found the hand-offs:

  | Shared spot | When we're there | When the partner is there | Margin |
  |---|---|---|---|
  | **Top of the field** (our preloads and top flower) | until about 12.9 s | from about 18 s | about **5 s** (the tightest) |
  | **Our bottom shooting spot** (40, 18) | about 21–25 s | they shoot at (50, 19) about 11–14 s, and leave the bottom at about 15 s | about **7 s** |

  The two bottom shooting spots are only 10 in apart, so the robots can never be there at the same time.
* **The partner finishes at about 20 s,** so they can wait 2–3 s before driving up to the top. That makes the tightest hand-off safer for free.

**Path files**
* `PedroPathing_Paths/3_Tip_Us.pp.json`: our route. Revised once during the meeting:
  * The extra point between the preloads and the top flower was removed (one fewer stop).
  * The bottom shooting spot moved up from (41, 12) to (40, 18).
  * Total driving went from 268 in to 252 in.
* `TestCode/OTHER_3Tip.pp.json`: the partner's route. Start (55, 8), preloads, GARDEN (7, 8), shoot at (50, 19), then up the x = 60 lane to the top, ending at (10, 120).

**Built `Flower_3Tip_alliance_auto`**
1. **Start:** the flower moves, then nothing runs for `FLOWER_CLEAR_S` (1.63 s). Then it revs and shoots the 4 preloads. The shooter stays on and aiming afterwards.
2. **Paths 1–2, top flower:** rams the top flower. It intakes and shoots at the same time, so balls go straight through, for `TOP_INTAKE_SHOOT_S` (4 s). Then it does the half-and-half finish from the 2-tip. The shooter idles after.
3. **Paths 3–4, side flower:** rams the side flower and intakes for `SIDE_INTAKE_S` (2.1 s). No shimmy.
4. **Paths 5–6:** backs out, then drives to the shooting spot. The shooter starts revving and aiming at the **start** of path 6, and shoots 4 when it stops.
5. **Path 7:** park. The park safety at `PARK_AT_S` (28.85 s) and the stuck-path timeout still apply.

**Settings**

Everything can be tuned on its own and changed live in Panels.

* **Every volley** (preloads, top flower, final) has its own:
  * RPM trim and turret trim;
  * unjam time, ready-RPM and rev time limit;
  * shoot time, transfer feed power and intake power.

  The final volley also has a settle time.
* **Each flower** has its own intake time, intake power, transfer speed and ram on/off switch.
* **The top flower** also has:
  * feed during path 2, or only after arriving;
  * the half-and-half on/off, with its times, side step and feed power.
* **The side flower** also has:
  * start intaking on path 3 or path 4;
  * whether the intake roller keeps running afterwards.

**Supporting changes**
* `Intake.setIntakeScale()` and `Transfer.setIntakePower()` let the autonomous set the intake roller power and the transfer speed per flower. When they're not used, nothing changes, so TeleOp and the 2-tip behave exactly as before.
* **A "Timeline" line on telemetry** records the time each step starts. These are the real times to give the partner team, in place of the estimates above.

**Still to do**
* **Test on the field.** The route is estimated at about **30–30.5 s**, so watch the Timeline and whether `PARK_AT_S` cuts the final volley short.
* **Tune the preload and final volley trims.** Both are 0 for now, because those shooting spots are new.
* **Fix the start pose mismatch.** The Java file starts at (62.6, 133.4), but `3_Tip_Us.pp.json` says x = 60.0, so one of them is out of date.
* **Check the flower moves the right way at START** (`START_FLOWER_OPEN`).
* **Run both robots together at low speed** to check the hand-offs.

**Also today:** updated this README (the meeting debriefs and the "How the Main Code Works" section).

---

### December 8, 2026: Faster scoring at the top flower, flywheel feedforward and Panels
**Contributors:** Shaurya Modi (sn402323red), Nitin S.  **Branch:** `MAV-Working`

**Goal:** stop missing the first balls at the shooting spot, make the flywheel hold its speed better, and be able to watch and tune the robot live from Panels.

**What was done**

**Flywheel feedforward (Nitin S.)**

The flywheel was sitting about 80 rpm *below* its target. The cause was a wrong `FF_TOP_RPM` (the wheel's top speed at full power, which the feedforward uses to guess the right motor power).
* **Measured the real top speed:** `FF_TOP_RPM` changed from 5400 to **4230**, measured at **12.45 V** (`FF_VOLTAGE`).
* **Added a self-correcting feedforward** (`FF_LEARN_RATE` = 0.002):
  * While the wheel is holding steady (not recovering from a ball), any steady error slowly scales the feedforward until the wheel sits right on the target.
  * It only learns once `LEARN_AFTER_FULL_POWER_MS` (400 ms) has passed since the last full-power burst, so a ball going through doesn't confuse it.
  * The learned value carries over from the autonomous into TeleOp, until the app restarts.
* **New telemetry:**
  * *Flywheel power*: if it's stuck at 1.0 while the wheel is below target, the target is more than the motor can do.
  * *Flywheel FF*: the `FF_TOP_RPM` the loop has learned. Copy it into the code.
  * *Loop time*.
* Added `@Config` to `Flywheel`, so its values can be changed live from FTC Dashboard.

**Panels (Nitin S. and Shaurya Modi (sn402323red))**
* **Nitin S.** sent TeleOp telemetry to Panels as well as the Driver Station and FTC Dashboard.
* **Shaurya Modi (sn402323red)** added `PanelsDrawing.java`. It draws the robot on the Panels Field widget, in TeleOp and in the autonomous:
  * a circle with a heading line for the robot;
  * a line showing where the turret is pointing;
  * the aim target;
  * a trail of where the robot has been.

  In the autonomous's INIT it also shows the start pose, which updates when the alliance is switched.
* Marked `Shooter`, `ShooterCalculator` and `Flower_2Tip_auto` as `@Configurable`, so their settings (speeds, trims, shoot times) can be edited live in Panels.

**Shot map rework (Shaurya Modi (sn402323red))**
* **The range adjustments are now live-editable.** Each `SHOT_TABLE` row now has a third number, its band (0 = close, 1 = medium, 2 = far).
* The `MinusCloseShotMap` / `MinusMedShotMap` / `MinusFarShotMap` adjustment is applied every loop instead of once at startup. So changing one in Panels or FTC Dashboard takes effect immediately, without redeploying.
* Retuned the adjustments to **180 / 180 / 150.5** rpm.

**Autonomous (`Flower_2Tip_auto`) (Shaurya Modi (sn402323red))**
* **Fixed missing the first 2 balls at point 5.** The robot was aiming too far left there, so point 5 got its own trims:
  * `POINT5_TURRET_TRIM_DEG` = −5.3°: aim more right.
  * `POINT5_RPM_TRIM` = −60 rpm.
* **The flywheel now charges up while driving paths 4–5.** The turret aims on the way too, so the robot is ready to shoot the moment it stops. After stopping it:
  1. Holds position and settles for `POINT5_SETTLE_S` (0.3 s). The unjam runs during this settle, so it adds no extra time.
  2. Shoots.

  The ready check was tightened to `READY_RPM` = 40 rpm, so balls are only fed when the wheel is right at speed.
* **Every shooting period has its own time,** so each can be tuned separately:

  | Setting | Shooting period |
  |---|---|
  | `PRELOAD_SHOOT_S` (3.93 s) | the preloads |
  | `POINT5_SHOOT_S` (4.06 s) | point 5 |
  | `TOP_INTAKE_SHOOT_S` (4 s) | shooting while intaking at the top flower |
  | `TOP_FIRST_HALF_S` / `TOP_SECOND_HALF_S` (0.5 s each) | the two halves of the last volley |

  The second half also runs the transfer harder (`TOP_SECOND_HALF_FEED_POWER` = 0.75), so the last balls make it out in time. A new `Transfer.setFeedPower()` sets the feed power for just that one volley.
* **Shimmy now has one on/off switch** (`SHIMMY`), and it's turned **off**. With it off, no time is spent on it.
* **Vision reset when the target changes.** When the target CELL changes from bottom to top, the vision correction learned on the bottom CELL is thrown away. Before, it was being added to the new aim and pushed the first top-side shots off.
* **Moved poses:** point 5 (the shooting spot) moved to (46.8, 125.3). The park spot moved to (10.4, 100.9). Park safety is now at **28.85 s**.

**TeleOp**
* The test start pose (used when TeleOp runs without an autonomous first) is now the autonomous start pose, (55.2, 8.2) facing 180°.

---

### December 7, 2026: Shooting on the move and the odometry reset button
**Contributor:** Shaurya Modi (sn402323red)  **Branch:** `MAV-Working`

**Goal:** fit more scoring into the 30 s autonomous by never fully stopping the shooter, and give drivers a way to fix the robot's position during TeleOp.

**What was done**

**New autonomous plan (`Flower_2Tip_auto`)**

The second trip to the flower used to stop, intake, drive back and shoot. It's now one continuous sequence:
1. **Point 5:** the robot holds its position, then aims, revs and shoots 4.
2. **The shooter doesn't stop afterwards.** The flywheel, gate, transfer and intake all stay on (`revAndShoot(..., keepOn = true)`).
3. **Path 6 drives into the top flower while still shooting,** so every ball the intake pulls in goes straight through into the flywheel.
4. **The "half-and-half" last volley** (`shootHalfAndHalf`):
   1. Feeds for half the time.
   2. Pauses the transfer. The gate stays open and the flywheel stays at speed.
   3. Moves the robot `MID_VOLLEY_LEFT_IN` (3 in) to the left.
   4. Feeds the rest.

   The flywheel speed is locked for the whole volley with the new `Shooter.lockShotRpm()`, so moving the robot doesn't change it.
5. **Park** (paths 7–8). This cut the autonomous from 10 paths to 8.

**Top-flower trims**

Shots from the top flower were going high and left, so that spot gets its own trims:
* `TOP_FLOWER_RPM_TRIM` (about −75 rpm).
* `TOP_FLOWER_TURRET_TRIM_DEG` (−7°, aim more right).

They're applied only there, then put back.

**Ramming the flowers**
* Paths 2 and 6 no longer brake at their end (`RAM_FIRST_FLOWER`, `RAM_SECOND_FLOWER`), so the robot drives into the flower at speed and pushes the balls loose.
* Path 1 still brakes. Without that, the robot carried path 1's sideways speed into path 2 and slid off to the right.
* Point 2 moved 1.5 in closer to the first flower, at the same height as path 1, so path 2 goes in dead straight.

**Shimmy**

While intaking at a flower, the robot slides a few inches to its right and back, to shake balls loose:
* first flower: `FIRST_SHIMMY_IN` = 2 in;
* top flower: `SHIMMY_IN` = 3.3 in.

**Path changes and tuning**
* Path 4 now drives forward instead of backward.
* New point 5 and point 6 positions, and new park points.
* Retuned all the timings: `PRELOAD_SHOOT_S` 3.93 s, `SHOOT_S` 4.06 s, `INTAKE_S` 2.1 s, `UNJAM_S` 0.08 s, `REV_MAX_S` 1.03 s, `PATH_STUCK_S` 0.6 s.

**Odometry reset button (TeleOp)**
* **D-pad down is now a full odometry reset,** not just a heading reset. To use it:
  1. Push the robot into the bottom corner of your alliance's GARDEN, square to the walls.
  2. Press D-pad down.
* x, y and heading are all set to that known spot (red: (8.3, 31.1) facing 90°; blue is the half-turn of it). The controller rumbles once to confirm.
* Use it if the robot's position drifts during a match and the shots start missing.
* If position hold is on, the hold spot is moved too, so the robot isn't dragged back to the old, wrong position.

**Vision**

The Limelight correction now reacts faster and can fix bigger errors:
* `GAIN` 0.15 → 0.3.
* `OUTLIER_DEG` 12° → 25°.
* `MAX_CORRECTION_DEG` 10° → 20°.
* The first 3 readings after a reset now skip the outlier check (`ACCEPT_FIRST_READINGS`). Before, on the far / top CELL, a real aim error bigger than the outlier limit was rejected forever, because the correction starts at 0.

**Other tuning**
* `FEED_POWER` 0.55 → 0.6.
* Flower open position 0.343 → 0.348.
* Turret limit tolerance set to 1.766°.
* Shot map medium / far adjustments set to 137.5 / 130.5.

---

### December 6, 2026: The new two-tip Flower autonomous
**Contributor:** Shaurya Modi (sn402323red)  **Branch:** `MAV-Working`

**Goal:** replace the older Flower autonomous with a faster, more reliable one that scores 12 balls (4 preloads + 2 pickups of 4) and always parks.

**What was done**
* **Created `Flower_2Tip_auto`** (Pedro Pathing). The routine:
  1. Flower moves at START. Nothing else runs (no driving, aiming or flywheel) for `FLOWER_CLEAR_S` (1.7 s), so the turret can't swing into the flower while it's moving.
  2. Shoots the 4 preloads.
  3. Paths 1–2: drives to the flower with the intake on, and intakes for `INTAKE_S` (2 s).
  4. Paths 3–5: drives back to shoot. The flywheel starts spinning up during path 5, so it's ready when the robot arrives. Shoots 4.
  5. Paths 6–7: second flower pickup, same as step 3.
  6. Path 8: drives back with the flywheel spinning up, and shoots 4.
  7. Paths 9–10: park.
* **Designed a reliable volley** (`revAndShoot`). Each volley:
  1. Runs the transfer backwards for `UNJAM_S` (0.1 s) to take the balls' pressure off the gate, so the gate can open.
  2. Waits until the flywheel is within `READY_RPM` (150 rpm) of shot speed, or `REV_MAX_S` (1.5 s) at most, so it can never hang.
  3. Opens the gate and feeds for `SHOOT_S` (3.7 s). The first volley uses `PRELOAD_SHOOT_S` (4.3 s), because it was leaving the 4th preload behind.
* **Added safety features**
  * **Stuck-path timeout:** if the robot moves less than 1 in and turns less than 5° for `PATH_STUCK_S` (0.7 s), for example because it's pushed against a wall or another robot, that path ends and the routine moves on instead of freezing.
  * **Park safety:** at `PARK_AT_S` (29.35 s), whatever is running is dropped and the robot drives straight to the park spot, so it parks even if the routine runs late.
  * **Holding balls:** after a pickup the intake roller keeps running (so a half-in ball still gets pulled in), but the transfer stops so the balls don't jam against the gate.
* **Added alliance selection in INIT** (X = blue, B = red). The paths are written for red. Blue is made automatically by turning each pose half a turn around the field center: (x, y, h) → (144 − x, 144 − y, h + 180°).
* **Saved the paths** in `PedroPathing_Paths/Flower_2Tip_Auto.pp.json` for the Pedro visualizer.
* **Tuned many values on the field** through the day: shot time, park time, unjam time, and the stuck timeout (first 3 s, then 1 s, then 0.7 s).
* **Flower servo:** added the flower servo to the intake, plus a **Flower Servo Tuner** OpMode. It doesn't move anything until a button is pressed, and lets you nudge the servo to find the exact UP / DOWN positions. They were found to be `FLOWER_OPEN_POSITION` = 0.343 and `FLOWER_CLOSED_POSITION` = 0.65. In TeleOp, Circle (B) toggles the flower.
* **Ready rumble (TeleOp):** while RT is held, the controller vibrates once the flywheel is within 200 rpm of its target, so the driver knows when to shoot without looking at telemetry.
* **Position hold (TeleOp):** while Square (X) is held, Pedro Pathing holds the robot in place, so it can't be pushed off its shooting spot.
* **Gate jam fix:** the gate sometimes stayed stuck open. The cause was the gate closing onto a ball that was halfway through, and the servo stalling against it. Added `FEED_RELEASE_MS` (200 ms): when feeding stops, the gate stays open and the transfer keeps pushing that long, so the ball clears before the gate closes.
* **Shot map tuning:** retuned the shot map's medium and far ranges (see *The shot map* below).
* **Organization:** moved the old Maverick autos to `TestCode/OLD_Autos`.

---

### December 5, 2026: Pedro Pathing tuning and repackaging
**Contributor:** Shaurya Modi (sn402323red)  **Branch:** `MAV-Working`

**Goal:** get Pedro Pathing fully tuned on Maverick, so autonomous paths are followed accurately.

**What was done**
* **Finished the full Pedro Pathing tuning** (commit "FULL PEDRO TUNING DONE"). Ran the tuners in `teamcode/pedro` (localizer, velocity and PID tuning) and saved the results in `pedro/Constants.java`. Every autonomous now creates its path follower with `Constants.create(hardwareMap)`.
* **Repackaged the project:** moved all Maverick code into the `org.firstinspires.ftc.teamcode` package and the Pedro setup into `teamcode/pedro`. The old Rooster Pedro autos were commented out so they don't conflict.
* **Started the new Flower two-tip autonomous** (finished on December 6).
* **Fixed the shooter:** turret limit tolerance raised to 1.9°, and the shot map was retuned several times.
* **Added FTC Dashboard and Panels** to the build, so values can be watched and changed live from a laptop while the robot runs.

---

### December 3, 2026: Shooter tuning
**Contributor:** Shaurya Modi (sn402323red)  **Branch:** `MAV-Working`

**Goal:** make the shooter more accurate.

**What was done**
* **Shot map:** tuned the close / medium / far speed adjustments in `ShooterCalculator` by test-shooting from different distances.
* **Turret:** turned off `TRACK_WHEN_IDLE`, so the turret no longer keeps aiming when not shooting. This saves the motor and stops it moving around for no reason. Turret limit tolerance set to 1.5°.
* **Limelight setup:** set the camera's real mounting in `Vision`: tilted up `CAMERA_PITCH_DEG` = 45°, mounted upside down (`CAMERA_UPSIDE_DOWN`), and the vision aim correction capped at `MAX_CORRECTION_DEG` = 10°.

---

### November 30, 2026: Shooter, vision and the shot map
**Contributors:** Shaurya Modi (sn402323red), Nitin S.  **Branch:** `MAV-Working`

**Goal:** make the flywheel speed match the distance to the goal, and line up the Limelight aim.

**What was done**
* **Nitin S. brought back the shot map** in `Shooter` and `ShooterCalculator`:
  * With `USE_SHOT_MAP` = true, the flywheel speed comes from a table of distance → rpm (`SHOT_TABLE`), interpolated for the robot's actual distance to the goal.
  * With it false, the robot uses two fixed speeds, `CLOSE_RPM` (3250) and `FAR_RPM` (3600), switched with Back.
  * The flywheel idles at `IDLE_RPM` (1500) between shots, so it spins up faster.
* **Shaurya Modi (sn402323red) worked on the shooter** (about 13 updates to `Shooter.java`) and **calibrated the Limelight** angle offset (`CAMERA_YAW_OFFSET_DEG`). It was tried at 8° and 5.25°, then set back to 0.
* **Transfer:** set `FEED_DELAY_MS` (450 ms), the wait after the gate starts opening before balls are pushed, so balls don't hit a half-open gate.
* **TeleOp:** set the robot to the one-driver control scheme (`TWO_DRIVER` = false).
* **Panels** was added and removed again the same day.

---

### November 29, 2026: Robot fixes and file organization
**Contributor:** Shaurya Modi (sn402323red)  **Branch:** `MAV-Working`

**Goal:** fix problems found while testing the robot, and clean up the project.

**What was done**
* **Added the driver + operator control scheme** to TeleOp. The driver drives and intakes, and the operator revs, opens the gate and feeds. It also works with a single gamepad.
* **Flywheel:** corrected the setup for the actual motor: a goBILDA 5203 6000 rpm motor (28 encoder ticks per turn) at a 1:1 ratio. The previous setup assumed a 1.5× step-up belt, which made every rpm reading wrong.
* **Tweaked the Flower double-tip autonomous.**
* **Organization:** moved all of the old robot's (Rooster) code into `TestCode/Rooster_OLD`, so the current code is easy to find.

---

### November 25, 2026: Classwork, motor control practice
**Contributors:** Aarav (cyber-forge250), Laksh (lgarg10074-tech)  **Branch:** `Classwork`

**Goal:** learn the basics of FTC Java: the hardware map, motor direction and gamepad input.

**Assignment:** program two motors, get them from the hardware map, reverse one of them, and make the right bumper run both at full power.

**What was done**
* **Aarav (cyber-forge250)** wrote `AaravTestCode.java`, an `OpMode` that gets `motor1` and `motor2`, reverses `motor1`, and runs both at power 1 while the right bumper is held (0 otherwise).
  * Note: it doesn't have the `@TeleOp` line above the class yet, so it won't show up on the Driver Station until that's added.
* **Laksh (lgarg10074-tech)** wrote `LakshTestCode.java` ("Second Assignment"), which does the same with `first_motor` and `second_motor` and is set up to show on the Driver Station.

**Concepts learned:** `init()` runs once when INIT is pressed, and `loop()` runs over and over after START. `hardwareMap.get` connects code to a device by the name in the robot configuration. `setDirection(REVERSE)` flips a motor so both spin the same way on the robot.

---

### November 24, 2026: Flower-only autonomous and cleanup
**Contributor:** Shaurya Modi (sn402323red)  **Branch:** `MAV-Working`

**Goal:** add an autonomous that scores using only the flower, and remove old code.

**What was done**
* **Added the "Red: Flower Double Tip + Park" autonomous:** shoots 4 preloads, lowers the flower grabber, intakes, raises it, drives back and shoots 4. It does that twice, then parks. Its path file is `FLOWER_ONLY-AUTON.pp.json`.
* The shots used a pulse sequence: open the gate for the first ball, then pause and pulse the transfer once per ball. The timings were marked to be tuned with Nitin.
* **Cleanup:** removed unused code and test files (an older Limelight class and test OpModes). Documented `FieldConstants`: all field positions are in the Pedro Pathing frame, and blue is red turned half a turn around the field center.

---

### November 23, 2026: First Pedro Pathing autonomous for Maverick
**Contributor:** Shaurya Modi (sn402323red)  **Branch:** `MAV-Working`

**Goal:** move Maverick's autonomous from hard-coded driving to Pedro Pathing.

**What was done**
* **Added "Red: Double Tip + Park"**, Maverick's first Pedro Pathing autonomous:
  1. Drives to the shot spot while the shooter spins up and the turret aims, then shoots the 4 preloads.
  2. Drives to the loading corner and intakes.
  3. Drives back and shoots.
  4. Goes to the flower and grabs.
  5. Shoots again.
  6. Parks.
* **Aiming in autonomous:** the Pedro position is handed to `Drive` every loop, so the shooter aims from where Pedro says the robot is.
* **Handoff to TeleOp:** at the end of the autonomous, the robot's position and turret angle are saved and handed to TeleOp, so TeleOp starts knowing where the robot is.

## Requirements
To use this Android Studio project, you will need Android Studio Narwhal 3 Feature Drop or later.

To program your robot in Blocks or OnBot Java, you do not need Android Studio.

## Getting Started
If you are new to robotics or new to the *FIRST* Tech Challenge, then you should consider reviewing the [FTC Blocks Tutorial](https://ftc-docs.firstinspires.org/programming_resources/blocks/Blocks-Tutorial.html) to get familiar with how to use the control system:

&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[FTC Blocks Online Tutorial](https://ftc-docs.firstinspires.org/programming_resources/blocks/Blocks-Tutorial.html)

Even if you are an advanced Java programmer, it is helpful to start with the [FTC Blocks tutorial](https://ftc-docs.firstinspires.org/programming_resources/blocks/Blocks-Tutorial.html), and then migrate to the [OnBot Java Tool](https://ftc-docs.firstinspires.org/programming_resources/onbot_java/OnBot-Java-Tutorial.html) or to [Android Studio](https://ftc-docs.firstinspires.org/programming_resources/android_studio_java/Android-Studio-Tutorial.html) afterwards.

## Downloading the Project
If you are an Android Studio programmer, there are several ways to download this repo.  Note that if you use the Blocks or OnBot Java Tool to program your robot, then you do not need to download this repository.

* If you are a git user, you can clone the most current version of the repository:

<p>&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;git clone https://github.com/FIRST-Tech-Challenge/FtcRobotController.git</p>

* Or, if you prefer, you can use the "Download Zip" button available through the main repository page.  Downloading the project as a .ZIP file will keep the size of the download manageable.

* You can also download the project folder (as a .zip or .tar.gz archive file) from the Downloads subsection of the [Releases](https://github.com/FIRST-Tech-Challenge/FtcRobotController/releases) page for this repository.

* The Releases page also contains prebuilt APKs.

Once you have downloaded and uncompressed (if needed) your folder, you can use Android Studio to import the folder  ("Import project (Eclipse ADT, Gradle, etc.)").

## Getting Help
### User Documentation and Tutorials
*FIRST* maintains online documentation with information and tutorials on how to use the *FIRST* Tech Challenge software and robot control system.  You can access this documentation using the following link:

&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[FIRST Tech Challenge Documentation](https://ftc-docs.firstinspires.org/index.html)

Note that the online documentation is an "evergreen" document that is constantly being updated and edited.  It contains the most current information about the *FIRST* Tech Challenge software and control system.

### Javadoc Reference Material
The Javadoc reference documentation for the FTC SDK is now available online.  Click on the following link to view the FTC SDK Javadoc documentation as a live website:

&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[FTC Javadoc Documentation](https://javadoc.io/doc/org.firstinspires.ftc)

### Online User Forum
For technical questions regarding the Control System or the FTC SDK, please visit the FIRST Tech Challenge Community site:

&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;[FIRST Tech Challenge Community](https://ftc-community.firstinspires.org/)

### Sample OpModes
This project contains a large selection of Sample OpModes (robot code examples) which can be cut and pasted into your /teamcode folder to be used as-is, or modified to suit your team's needs.

Samples Folder: &nbsp;&nbsp; [/FtcRobotController/src/main/java/org/firstinspires/ftc/robotcontroller/external/samples](https://github.com/MercsMavs-MSA/2026-FTC-18121/blob/MAV-Working/FtcRobotController/src/main/java/org/firstinspires/ftc/robotcontroller/external/samples)

The readme.md file located in the [/TeamCode/src/main/java/org/firstinspires/ftc/teamcode](https://github.com/MercsMavs-MSA/2026-FTC-18121/blob/MAV-Working/TeamCode/src/main/java/org/firstinspires/ftc/RoosterDrive_Version1) folder contains an explanation of the sample naming convention, and instructions on how to copy them to your own project space.

# Release Information

This repository has three branches:

| Branch | Purpose |
|---|---|
| **master** | The original robot's code (**Rooster**). |
| **Classwork** | Where the software members learn FTC Java: practice and test code. |
| **MAV-Working** | The current branch for the latest robot (**Maverick**). New robot code goes here. |
| **MAV-Testing** | Maverick features being tried out before they go into `MAV-Working`. |

# TeamCode

All of the robot's code is in [`TeamCode/src/main/java`](TeamCode/src/main/java). Everything else in the project (`FtcRobotController`, the Gradle files) is the FTC SDK and normally doesn't need to be changed.

```
TeamCode/src/main/java/
├── org/firstinspires/ftc/teamcode/
│   ├── Maverick/                  Maverick's code (the current robot)
│   │   ├── Robot.java             TeleOp
│   │   ├── FieldConstants.java    Field positions
│   │   ├── OdometryReset.java     Corner reset pose (Panels)
│   │   ├── PoseHandoff.java       Auto -> TeleOp pose handoff
│   │   ├── StartPose.java         Sets and checks the autonomous start pose
│   │   ├── PanelsDrawing.java     Robot drawing on the Panels field
│   │   ├── RobotSize.java         Robot size, pod offsets, wall poses (MAV-Testing)
│   │   ├── ControllerLights.java  Controller light bar colors (MAV-Testing)
│   │   ├── Autos/                 Autonomous OpModes
│   │   ├── PedroPathing_Paths/    Pedro visualizer path files (.pp.json)
│   │   ├── Subsystems/            One class per mechanism
│   │   │   ├── Drive/
│   │   │   ├── Intake/
│   │   │   ├── Transfer/
│   │   │   └── Shooter/           (Flywheel, Turret, ShooterCalculator, Vision/)
│   │   └── Tuning/                Tuning and calibration OpModes
│   └── pedro/                     Pedro Pathing setup and tuners
└── TestCode/                      Old robot code, untested autos and test programs (removed on MAV-Testing)
```

### Maverick/
The code for the current robot.
* **`Robot.java`**: the TeleOp, **"18121 Maverick TeleOp"**. It creates every subsystem and maps the gamepad controls to them. It has a one-driver mode and a driver + operator mode (`TWO_DRIVER`), and picks the alliance (X = blue, B = red) in INIT.
* **`FieldConstants.java`**: field positions for BIOBUZZ (start poses, aim points, CELLs, AprilTag IDs) in Pedro Pathing coordinates, so poses carry straight from the autonomous into TeleOp. Blue positions are the red ones turned half a turn about the field center.
* **`OdometryReset.java`**: the corner reset pose (D-pad down), with separate Red and Blue values, editable in Panels. On `MAV-Testing` it's worked out from the robot's size by default (`RobotSize.SIZE_BASED_POSES`).
* **`RobotSize.java`** (testing): the robot's real size from the CAD (center to each bumper edge) and the odometry pod offsets. Used for the pod offsets, the start and corner poses against walls, the wall-touch fix and the Panels outline.
* **`BatteryTracker.java`** (testing): logs every run's battery voltage per battery number, flags weak batteries in INIT, and graphs the voltage live in Panels.
* **`ControllerLights.java`** (testing): the PS4 / PS5 light bar color shows the robot's state.
* **`PoseHandoff.java`**: passes the autonomous's live pose, turret angle and alliance to TeleOp. It's saved every loop and to a file, so it survives the app restarting. TeleOp keeps the Pinpoint's live count from the autonomous when it can, and otherwise starts from the test start pose.
* **`StartPose.java`**: used by the autonomous programs to write the start pose during INIT and check that the Pinpoint really took it.
* **`ShootingSpots.java`** (testing): the TeleOp auto-drive shooting spots, their rpm, the X controls, when it may feed, and the field obstacles to drive around. All editable in Panels.
* **`PanelsDrawing.java`**: draws the robot, turret aim line, target and trail on the Panels Field widget.

### Maverick/Autos/
The autonomous OpModes.
* **`Flower_2Tip_auto.java`**: shoots the preloads, picks up at the flower twice and shoots each time, then parks. Built with Pedro Pathing and its command scheduler.
* **`Flower_2Tip_Testing.java`** (testing): a copy of `Flower_2Tip_auto` that counts the balls from the flywheel's rpm dips and moves on as soon as all 4 are out. It has its own copy of every setting.
* **`Park.java`** (`Park_ENTROPY`): only drives into the parking zone. Pick the alliance in INIT (X = blue, B = red).

The 3-tip autonomous programs (`Flower_3Tip_alliance_auto`, `Flower_3Tip_sync_auto`) are in `TestCode/` until they're tested.

### Maverick/PedroPathing_Paths/
Path files (`.pp.json`) for the [Pedro Pathing visualizer](https://visualizer.pedropathing.com), one per autonomous, so paths can be seen and edited on the field drawing. If a path is changed in the visualizer, copy the new points into the autonomous's Java file too.

### Maverick/Subsystems/
Each mechanism has its own class with an `update()` method that is called once per loop, so OpModes only set states (for example `INTAKING`, `FEEDING`) and the subsystem handles the hardware.
* **`Drive/`**: the mecanum drivetrain and the goBILDA Pinpoint odometry (robot position on the field). `PedroLocalization.java` lets TeleOp take its position from Pedro Pathing's localizer (`PedroPathing_Localization`, on by default). `ShootingSpotDrive.java` (testing) plans a route the real robot fits through and drives it to a shooting spot when X is held. `WallOdometryFix.java` (testing) corrects the odometry when the robot is pushed flat into a wall. `BrownoutGuard.java` (testing) turns the drive down when the battery sags to 9 V.
* **`Intake/`**: the intake motor and the flower servo.
* **`Transfer/`**: the transfer motor and the gate servo that holds balls until the robot shoots.
* **`Shooter/`**: everything for scoring.
  * `Shooter.java` puts the turret and flywheel together.
  * `Flywheel.java` is the flywheel speed control.
  * `Turret.java` and `TurretRTP.java` aim the turret. `Turret.java` also follows a moving target (tracking feedforward, `kV`).
  * `ShooterCalculator.java` works out the turret angle to the target from the robot's position, and the flywheel speed from the shot map (speed by distance).
  * `Vision/Vision.java` uses the Limelight to correct the aim using the AprilTags, centering between the up CELL's middle 2 tags.
  * `Vision/LimelightPoseCorrection.java` (testing, off by default) uses the Limelight's field position to correct the odometry x and y.

### Maverick/Tuning/
OpModes for tuning the robot (they show in the "Tuning" group on the Driver Station).
* **`FlywheelTuner.java`**: tunes the flywheel speed control. It shows the settings of the control loop in use (`FF_TOP_RPM`, `HOLD_KP` and `BANG_BAND_RPM` for `BANG_BANG`).
* **`ShotCalibration.java`**: finds the flywheel speeds for the shot map, and prints rows to paste into `SHOT_TABLE`.
* **`FlowerServoTuner.java`**: finds the flower servo positions.
* **`OdometryShotTuner.java`** (testing, `MAV-Testing`): one OpMode for pod offsets, pod scale, turret response, shooting-spot rpm and the shot map.
* **`TurretTuner.java`** (testing, `MAV-Testing`): automatic. Start the turret at HOME, press START, and it measures `kS` / `kV` and tunes `kP` / `kD` by itself, then goes home. Copy the numbers into `Turret.java`.
* **`ImuCompareTuner.java`** (testing, `MAV-Testing`): compares the Pinpoint's IMU with the Control Hub's, step by step on the screen. Copy the 5 lines it ends with into `pedro/Constants.java`.

### pedro/
The [Pedro Pathing](https://pedropathing.com) setup.
* **`Constants.java`**: the tuned follower constants for Maverick. Autonomous OpModes create the follower with `Constants.create(hardwareMap)`. On `MAV-Testing` the pod offsets come from `RobotSize` (`applyPodOffsets()`). It also holds the two IMUs' settings from the IMU Compare Tuner; `applyYawScalar()` sets the Pinpoint's heading scale when `PINPOINT_YAW_SCALAR` isn't 0.
* **`ScaledMecanum.java`** (testing): Pedro's mecanum drivetrain, turned down by the brownout guard.
* **`Tuning.java`** and **`procedures/`**: Pedro's tuning OpModes (localizer, velocity, PID tuners).

### TestCode/
Code that is no longer used on the current robot, or isn't tested yet. **Removed on `MAV-Testing`**; still on the other branches.
* **`Flower_3Tip_alliance_auto.java`** and **`Flower_3Tip_sync_auto.java`**: the 3-tip autonomous programs (see the December 9 and 12 debriefs). Not tested yet.
* **`Rooster_OLD/`**: the old robot's (Rooster) TeleOp and autonomous code.
* **`OLD_Autos/`**: older Maverick autonomous OpModes.
* Test programs and old path files.

# How the Main Code Works

This section explains how Maverick's code works as a whole: what happens each loop, how the mechanisms talk to each other, and how a ball gets from the floor into the goal.

## The big idea: subsystems with states

Each mechanism (drive, intake, transfer, shooter) is its own class in `Maverick/Subsystems/`. The OpModes (TeleOp and autonomous) never control motors directly. Instead they:

1. **Set a state** on each subsystem, for example `intake.setState(Intake.State.INTAKING)` or `shooter.startShooter()`.
2. **Call `update()`** on every subsystem once per loop. `update()` reads the state and does the hardware work: sets motor powers, moves servos, runs timers.

This keeps the OpModes short and readable, and means TeleOp and every autonomous share exactly the same mechanism code. A fix to the transfer fixes it everywhere.

## One loop of TeleOp (`Robot.java`)

TeleOp runs this over and over, many times a second:

1. **Read sensors once.** All hub data is read in one bulk read (`clearBulkCache`), which makes the loop much faster.
2. **Update position.** `drive.updatePose()` reads the goBILDA Pinpoint odometry through Pedro Pathing's localizer (or straight from the Pinpoint if `PedroPathing_Localization` is off), so the robot knows where it is on the field.
3. **Read the controls** and set each subsystem's state (`oneDriverControls()` or `twoDriverControls()`).
4. **Drive.** Field-centric mecanum drive from the sticks. The motors brake when the sticks are let go. While A (hold position) is held, Pedro Pathing holds the robot in place instead. While X is held, Pedro Pathing drives to a shooting spot, revs on the way, and feeds once it has stopped there (testing, `ShootingSpots`).
5. **Pick the target.** The robot aims at the CELL on its own half of the field (`AUTO_CELL`). The target position comes from `FieldConstants` for the chosen alliance.
6. **Vision correction.** If `USE_VISION` is on, the Limelight nudges the aim (see *Aiming* below).
7. **Update every subsystem:** `shooter.update()`, `intake.update()`, `transfer.update()`.
8. **Telemetry** to the Driver Station, FTC Dashboard and Panels.

**Match timer:** TeleOp stops itself 2:01 after START (`MATCH_END_S`, `AUTO_END`), the same as `stop()` being pressed.

**Before START (INIT),** TeleOp picks its start pose:
* **After an autonomous** (`PoseHandoff`): it doesn't reset the Pinpoint, so the odometry keeps the autonomous's live count ("Odometry source: LIVE"). If the Pinpoint was reset or lost power, the autonomous's last saved pose is written in instead ("SAVED").
* **Otherwise** (also when TeleOp is restarted: a pose saved by an earlier TeleOp isn't used): the test start pose is written into the Pinpoint, and telemetry shows "Odometry: SET" once it reads back.

### TeleOp controls (one-driver mode, `TWO_DRIVER` = false)

| Control | Action |
|---|---|
| Left stick / right stick | Drive / turn |
| LT (hold) | Intake: balls stack up against the closed gate. The feed wheels run too, at `INTAKING_POWER` (`FEED_WHEELS_WHILE_INTAKING`) |
| LB (hold) | Outtake: everything runs backwards |
| RT (hold) | Shoot (auto shoot): revs and aims, then once the flywheel is at speed and aimed it feeds by itself until RT is let go. Pauses while the turret swings around to the other side. The controller rumbles while balls are being shot |
| RB (hold) | Fixed shot: like RT, but the flywheel uses the shot map speed for 48 in whatever odometry says, and the turret stays still. Shoots without waiting for aim |
| A (hold) | Hold position: Pedro Pathing holds the robot in place (hold with RT to shoot locked in place) |
| X (hold) | Testing: drive to the best shooting spot on our side, revving to that spot's rpm on the way, then feed once stopped until X is let go. Hold it: a press under 0.2 s is a tap. Letting go or pushing a stick cancels |
| Tap X once, then hold | Testing: same, but to the double-tap spot |
| Right stick press | Testing: the X trip goes to the other side (HIVE tipped down on ours) |
| Push flat into a wall | Testing: the odometry fixes the distance from that wall and the heading (`WallOdometryFix`) |
| Circle (B) | Flower up / down |
| D-pad right | Flower BLOCKER (a little below up, blocks other robots' shots) / back |
| D-pad up | Manually toggle the gate |
| D-pad down | Full odometry reset: push the robot into your alliance's GARDEN corner first (pose in `OdometryReset`) |
| Back | Switch CLOSE / FAR speed (1 rumble = CLOSE, 2 = FAR; only used when the shot map is off) |
| INIT: X / B | Pick alliance: blue / red |
| INIT: Y | Start from the autonomous's saved pose / the test start pose |
| INIT: D-pad left / right | Testing: pick the battery number for the battery log (`BatteryTracker`) |

Setting `TWO_DRIVER` = true splits these between a driver (gamepad 1) and an operator (gamepad 2). The full list is at the top of `Robot.java`.

## The path of a ball

1. **Intake** (`Intake.java`): the intake motor pulls the ball in. The flower servo raises and lowers the flower grabber.
2. **Transfer** (`Transfer.java`): the intake's surgical tubing carries balls up to the **gate servo**. While intaking, the gate is closed, so balls stack up against it and wait, and the transfer motor's feed wheels (the 2.5 in wheels right before the shooter) help at `INTAKING_POWER` (0.65). `FEED_WHEELS_WHILE_INTAKING` = false keeps them off while intaking.
3. **Feeding**: while RT is held and the flywheel is at speed (auto shoot), the transfer:
   1. Opens the gate.
   2. Waits `FEED_DELAY_MS` (450 ms) so the gate is fully open before any ball reaches it.
   3. Pushes the balls into the flywheel at `FEED_POWER`.
   4. When RT is released, keeps the gate open and pushing for `FEED_RELEASE_MS` (100 ms), so the gate never closes on a ball halfway through.
4. **Shooter** (`Shooter.java`): the flywheel launches the ball, and the turret points it at the goal.

The transfer also re-sends the gate position every 100 ms (`GATE_REFRESH_MS`), so if a servo command is missed, it's retried right away.

## Aiming

The turret aims in two layers:

1. **Odometry (always on).** `ShooterCalculator` takes the robot's position and heading, works out the angle from the turret to the goal, and subtracts the robot's heading. That's the angle the turret has to point.
   * Every offset (vision correction, TeleOp angle bias, autonomous trims) is added in at this point.
   * The turret then takes the **shortest turn that stays inside its wire limits** (`TURRET_MIN_DEG` / `TURRET_MAX_DEG`, 0–360 = 180° each way from straight forward).
   * `Turret.java` drives the turret motor to that angle and never goes past a limit. While the target angle moves (robot driving or turning), it also drives at the target's speed (`kV`, `TRACKING_FF`), so it keeps up and doesn't overshoot when the robot stops.
   * **Shooting while moving (TeleOp, `MOVING_SHOT_COMP_TELEOP`):** the aim and the shot map rpm use the goal shifted against the robot's motion (speed × flight time), updated every loop. Below 2 in/s the shift fades to zero.
2. **Vision (optional, `USE_VISION`).** The Limelight 3A on the turret looks at the 4 AprilTags under the up CELL. It measures where the goal really is compared to where odometry thinks it is, and adds a smoothed correction to the aim (at most `MAX_CORRECTION_DEG`, 30°).
   * **Middle 2 tags first:** if both middle tags are seen, it centers exactly between them. If not, it fits a line through at least 2 of the tags it sees.
   * Each frame is matched to where the robot and turret were when the picture was taken, so it keeps correcting while moving.
   * A single reading far from the current correction is ignored, but 3 in a row that agree mean the odometry really moved, and the correction jumps to them.
   * If it's turned off at INIT, the camera isn't even opened, so the robot still runs if the Limelight is unplugged. If it's on but the Limelight isn't in the robot configuration, INIT shows a warning and the robot aims with odometry only.
3. **Position correction (testing, `LimelightPoseCorrection.ENABLED`, off by default).** Instead of only nudging the aim, this moves the odometry x and y toward the Limelight's measured field position, so the distance used for the shot map is right too.
   * **Check after changing the camera mount:** with a tag right of the camera's center, "Vision tag tx" must be positive. If it isn't, flip `CAMERA_UPSIDE_DOWN`.

## The shot map

The farther the goal, the faster the flywheel has to spin. `ShooterCalculator.SHOT_TABLE` lists distance (inches) → flywheel speed (rpm), from 24 in → 3150 rpm to 132 in → 4065 rpm, before the adjustments below.

* For distances between rows, the speed is interpolated (a straight line between the two nearest rows).
* `MinusCloseShotMap`, `MinusMedShotMap` and `MinusFarShotMap` shift the close (24–48 in), medium (60–96 in) and far (108–132 in) rows down, so a whole range can be tuned with one number. Each row's third number says which band it's in. The adjustments are applied every loop, so they can be changed live in Panels or FTC Dashboard.
* **TeleOp only:** `AngleCloseShotMap` / `AngleMedShotMap` / `AngleFarShotMap` add a turret angle bias per range, and `TopCloseRpmTrim` adds rpm to close shots at the top CELL. The autonomous uses its own trims instead.
* To tune a row, use the **Shot Calibration** OpMode. Its telemetry shows the distance to use.
* If `Shooter.USE_SHOT_MAP` is false, the flywheel uses the two fixed speeds `CLOSE_RPM` / `FAR_RPM` instead.

## The flywheel

`Flywheel.java` holds the wheel at the target rpm.

* It uses our own control loop (`CONTROL` = `BANG_BANG`): full power when the wheel is more than `BANG_BAND_RPM` (90) too slow, power off when it's that much too fast, and in between a battery-compensated feedforward (`FF_TOP_RPM`) plus `HOLD_KP`. Tune them in the **Flywheel Tuner** OpMode.
* `CONTROL` = `HUB_PIDF` uses the motor's built-in velocity control (`P`, `I`, `D`, `F`) instead.
* "At speed" (`atSpeed()`) means the rpm has settled near the target. TeleOp's ready rumble and the autonomous's `READY_RPM` check both use it, so balls are only fed once the wheel is ready.
* Between shots it idles at `IDLE_RPM` (2250) instead of stopping, so it gets back to speed faster.

## Autonomous (`Autos/Flower_2Tip_auto.java`)

The autonomous uses **Pedro Pathing** to follow paths and its **command scheduler** to run steps in order.

* **Paths:** the red poses are settings (`START_X` … `P8_H`, editable in Panels), and each `pathN()` is a straight line between two poses. The heading is either kept constant, turns smoothly, or follows the direction of travel.
* **Start pose:** written during INIT and re-written until the Pinpoint reads it back (`StartPose`, telemetry "Odometry: SET").
* **The routine** (`autoRoutine()`) is one `sequential(...)` list of steps:
  * `followOrTimeout(path)` drives a path. It ends early if the robot gets stuck.
  * `instant(...)` changes a subsystem's state.
  * `waitMs(...)` waits a set time.
  * `revAndShoot()` does a whole volley.
* **Each loop** updates Pedro (`follower.update()`), copies Pedro's position into `Drive` so the shooter aims from it, saves the handoff for TeleOp, runs the scheduler, then updates the subsystems. These are the same `update()` methods TeleOp uses.
* **Safety:** a stuck-path timeout (`PATH_STUCK_S`), and at `PARK_AT_S` (28 s) everything is dropped and the robot drives straight to park.
* **Ball counting (testing, `Flower_2Tip_Testing.java`):** `waitForBalls(...)` replaces the shooting waits. It ends as soon as 4 rpm dips have been counted, or at the normal shoot time.

## Field positions and alliances (`FieldConstants.java`)

All positions use the **Pedro Pathing field frame**:
* (0, 0) is the red / audience corner.
* +x points toward the blue wall, +y points away from the audience.
* Units are inches, and the field is drawn 144 × 144. The real walls are a little inside that, at 1.35 and 142.65 (`RobotSize.WALL_MIN_IN` / `WALL_MAX_IN`, `MAV-Testing`).
* Heading 0° faces +x, and counter-clockwise is positive.

Because the autonomous and TeleOp use the same frame, the autonomous can hand its final position straight to TeleOp:
* Every loop, the autonomous saves the pose, turret angle and alliance with `PoseHandoff`. It also goes into a file on the Control Hub, so it survives an app restart or a stopped OpMode.
* TeleOp doesn't reset the Pinpoint after an autonomous, so the odometry keeps counting from the autonomous's start. The saved pose is only a check, and a backup if the Pinpoint lost its count. TeleOp knows exactly where the robot is and aims correctly from the first second. Y in INIT switches to the test start pose instead.

Blue is red turned half a turn around the field center, (x, y, h) → (144 − x, 144 − y, h + 180°). So every position, path and target only has to be written once, for red.

**The robot's size (`RobotSize`, `MAV-Testing`).** The pose is the middle of the 4 mecanum wheels. When the robot is placed against a wall, its center is the wall plus the distance from the center to the touching edge (front 8.23, back 7.46, sides 6.98 in). The start poses, the corner reset and the wall-touch fix all use that, and the odometry pod offsets are measured from the same center.

## Changing values live

Many settings can be changed while the robot is running, without redeploying the code:
* **FTC Dashboard:** classes marked `@Config`: `Shooter`, `ShooterCalculator`, `Flywheel`, `Turret`, `Intake`, `Transfer`, `Vision`, `OdometryReset`, `TurretTuner`, `RobotSize`, `ShootingSpots`, `BrownoutGuard`, `WallOdometryFix`, `LimelightPoseCorrection`, `BatteryTracker`, `ControllerLights`, `OdometryShotTuner`, `ImuCompareTuner`, `Flower_2Tip_auto` and `Flower_2Tip_Testing`.
* **Panels:** every Maverick class with settings is marked `@Configurable`: `Robot` (TeleOp: auto shoot, moving shot, match timer, ...), `Shooter`, `ShooterCalculator`, `Turret`, `TurretRTP`, `Flywheel`, `Intake`, `Transfer`, `Vision`, `LimelightPoseCorrection`, `Drive`, `PedroLocalization`, `BrownoutGuard`, `WallOdometryFix`, `ShootingSpots`, `OdometryReset`, `PoseHandoff`, `RobotSize`, `BatteryTracker`, `ControllerLights`, `PanelsDrawing`, `Flower_2Tip_auto`, `Flower_2Tip_Testing` and the tuners (`TurretTuner`, `FlywheelTuner`, `ShotCalibration`, `OdometryShotTuner`, `ImuCompareTuner`). Pedro Pathing's own files (`pedro/`) are left as they are. Panels also shows the robot, turret aim line and target on its Field widget (`PanelsDrawing.java`).

To make another class live-tunable, add `@Config` and / or `@Configurable` above it. **Values changed live are lost when the robot app restarts:** once a good value is found, write it into the code so it's kept.
