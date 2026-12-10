## NOTICE

This repository contains the code FTC Team 18121 for the BIOBUZZ (2026-2027) competition season.

## Welcome!
This GitHub repository contains the source code that is used by FTC team 18121 for their robot. To use this SDK, download/clone the entire project to your local computer.

## Recent Objects

A full debrief of each meeting from the past two weeks, newest first: what was worked on, why, and who did it. Numbers in `code font` are the settings in the code, so they can be found and changed later.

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

# TeamCode

All of the robot's code is in [`TeamCode/src/main/java`](TeamCode/src/main/java). Everything else in the project (`FtcRobotController`, the Gradle files) is the FTC SDK and normally doesn't need to be changed.

```
TeamCode/src/main/java/
├── org/firstinspires/ftc/teamcode/
│   ├── Maverick/                  Maverick's code (the current robot)
│   │   ├── Robot.java             TeleOp
│   │   ├── FieldConstants.java    Field positions
│   │   ├── Autos/                 Autonomous OpModes
│   │   ├── PedroPathing_Paths/    Pedro visualizer path files (.pp.json)
│   │   ├── Subsystems/            One class per mechanism
│   │   │   ├── Drive/
│   │   │   ├── Intake/
│   │   │   ├── Transfer/
│   │   │   └── Shooter/           (Flywheel, Turret, ShooterCalculator, Vision/)
│   │   └── Tuning/                Tuning and calibration OpModes
│   └── pedro/                     Pedro Pathing setup and tuners
└── TestCode/                      Old robot code, old autos and test programs
```

### Maverick/
The code for the current robot.
* **`Robot.java`**: the TeleOp, **"18121 Maverick TeleOp"**. It creates every subsystem and maps the gamepad controls to them. It has a one-driver mode and a driver + operator mode (`TWO_DRIVER`), and picks the alliance (X = blue, B = red) in INIT.
* **`FieldConstants.java`**: field positions for BIOBUZZ (start poses, aim points, CELLs, AprilTag IDs) in Pedro Pathing coordinates, so poses carry straight from the autonomous into TeleOp. Blue positions are the red ones turned half a turn about the field center.

### Maverick/Autos/
The autonomous OpModes.
* **`Flower_2Tip_auto.java`**: shoots the preloads, picks up at the flower twice and shoots each time, then parks. Built with Pedro Pathing and its command scheduler.

### Maverick/PedroPathing_Paths/
Path files (`.pp.json`) for the [Pedro Pathing visualizer](https://visualizer.pedropathing.com), one per autonomous, so paths can be seen and edited on the field drawing. If a path is changed in the visualizer, copy the new points into the autonomous's Java file too.

### Maverick/Subsystems/
Each mechanism has its own class with an `update()` method that is called once per loop, so OpModes only set states (for example `INTAKING`, `FEEDING`) and the subsystem handles the hardware.
* **`Drive/`**: the mecanum drivetrain and the goBILDA Pinpoint odometry (robot position on the field).
* **`Intake/`**: the intake motor and the flower servo.
* **`Transfer/`**: the transfer motor and the gate servo that holds balls until the robot shoots.
* **`Shooter/`**: everything for scoring.
  * `Shooter.java` puts the turret and flywheel together.
  * `Flywheel.java` is the flywheel speed control.
  * `Turret.java` and `TurretRTP.java` aim the turret.
  * `ShooterCalculator.java` works out the turret angle to the target from the robot's position, and the flywheel speed from the shot map (speed by distance).
  * `Vision/Vision.java` uses the Limelight to correct the aim using the AprilTags.

### Maverick/Tuning/
OpModes for tuning the robot (they show in the "Tuning" group on the Driver Station).
* **`FlywheelTuner.java`**: tunes the flywheel speed control.
* **`ShotCalibration.java`**: finds the flywheel speeds for the shot map.
* **`FlowerServoTuner.java`**: finds the flower servo positions.

### pedro/
The [Pedro Pathing](https://pedropathing.com) setup.
* **`Constants.java`**: the tuned follower constants for Maverick. Autonomous OpModes create the follower with `Constants.create(hardwareMap)`.
* **`Tuning.java`** and **`procedures/`**: Pedro's tuning OpModes (localizer, velocity, PID tuners).

### TestCode/
Code that is no longer used on the current robot, kept for reference.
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
2. **Update position.** `drive.updatePose()` reads the goBILDA Pinpoint odometry, so the robot knows where it is on the field.
3. **Read the controls** and set each subsystem's state (`oneDriverControls()` or `twoDriverControls()`).
4. **Drive.** Field-centric mecanum drive from the sticks. While Square (X) is held, Pedro Pathing holds the robot in place instead.
5. **Pick the target.** The robot aims at the CELL on its own half of the field (`AUTO_CELL`). The target position comes from `FieldConstants` for the chosen alliance.
6. **Vision correction.** If `USE_VISION` is on, the Limelight nudges the aim (see *Aiming* below).
7. **Update every subsystem:** `shooter.update()`, `intake.update()`, `transfer.update()`.
8. **Telemetry** to the Driver Station and FTC Dashboard.

### TeleOp controls (one-driver mode, `TWO_DRIVER` = false)

| Control | Action |
|---|---|
| Left stick / right stick | Drive / turn |
| LT (hold) | Intake: balls stack up against the closed gate |
| LB (hold) | Outtake: everything runs backwards |
| RT (hold) | Rev up: flywheel to shot speed and turret aims. The controller rumbles when it's at speed |
| A (hold) | Feed: gate opens, then the transfer pushes balls into the flywheel |
| Square (X) (hold) | Hold position with Pedro Pathing |
| Circle (B) | Flower up / down |
| D-pad up | Manually toggle the gate |
| D-pad down | Full odometry reset: push the robot into the bottom corner of your alliance's GARDEN first |
| Back | Switch CLOSE / FAR speed (1 rumble = CLOSE, 2 = FAR; only used when the shot map is off) |
| INIT: X / B | Pick alliance: blue / red |

Setting `TWO_DRIVER` = true splits these between a driver (gamepad 1) and an operator (gamepad 2). The full list is at the top of `Robot.java`.

## The path of a ball

1. **Intake** (`Intake.java`): the intake motor pulls the ball in. The flower servo raises and lowers the flower grabber.
2. **Transfer** (`Transfer.java`): the transfer motor carries balls up to the **gate servo**. While intaking, the gate is closed, so balls stack up against it and wait.
3. **Feeding**: when A is pressed, the transfer:
   1. Opens the gate.
   2. Waits `FEED_DELAY_MS` (450 ms) so the gate is fully open before any ball reaches it.
   3. Pushes the balls into the flywheel at `FEED_POWER`.
   4. When A is released, keeps the gate open and pushing for `FEED_RELEASE_MS` (200 ms), so the gate never closes on a ball halfway through.
4. **Shooter** (`Shooter.java`): the flywheel launches the ball, and the turret points it at the goal.

The transfer also re-sends the gate position every 100 ms (`GATE_REFRESH_MS`), so if a servo command is missed, it's retried right away.

## Aiming

The turret aims in two layers:

1. **Odometry (always on).** `ShooterCalculator` takes the robot's position and heading from the Pinpoint, works out the angle from the turret to the goal, and subtracts the robot's heading. That's the angle the turret has to point. `Turret.java` drives the turret motor to that angle, and keeps it inside its allowed range so it can't wrap its wires.
2. **Vision (optional, `USE_VISION`).** The Limelight 3A on the turret looks at the 4 AprilTags under the up CELL. It measures where the goal really is compared to where odometry thinks it is, and adds a small, slowly smoothed correction to the aim (at most `MAX_CORRECTION_DEG`, 10°).
   * It only uses frames when the robot and turret are almost still, so camera lag can't cause a wrong correction.
   * It needs at least 2 tags to use a frame, and ignores readings that are far off.
   * If it's turned off at INIT, the camera isn't even opened, so the robot still runs if the Limelight is unplugged.

## The shot map

The farther the goal, the faster the flywheel has to spin. `ShooterCalculator.SHOT_TABLE` lists distance (inches) → flywheel speed (rpm), for example 24 in → about 3070 rpm and 132 in → about 3930 rpm.

* For distances between rows, the speed is interpolated (a straight line between the two nearest rows).
* `MinusCloseShotMap`, `MinusMedShotMap` and `MinusFarShotMap` shift the close (24–48 in), medium (60–96 in) and far (108–132 in) rows down, so a whole range can be tuned with one number. Each row's third number says which band it's in. The adjustments are applied every loop, so they can be changed live in Panels or FTC Dashboard.
* To tune a row, use the **Shot Calibration** OpMode. Its telemetry shows the distance to use.
* If `Shooter.USE_SHOT_MAP` is false, the flywheel uses the two fixed speeds `CLOSE_RPM` / `FAR_RPM` instead.

## The flywheel

`Flywheel.java` holds the wheel at the target rpm.

* It uses the motor's built-in velocity PIDF control (`USE_PIDF`, with `P`, `D` and `F` tuned in the **Flywheel Tuner** OpMode).
* "At speed" (`atSpeed()`) means the rpm has settled near the target. TeleOp's ready rumble and the autonomous's `READY_RPM` check both use it, so balls are only fed once the wheel is ready.
* Between shots it idles at `IDLE_RPM` (1500) instead of stopping, so it gets back to speed faster.

## Autonomous (`Autos/Flower_2Tip_auto.java`)

The autonomous uses **Pedro Pathing** to follow paths and its **command scheduler** to run steps in order.

* **Paths:** the poses are listed once (`RED_POSES`), and each `pathN()` is a straight line between two poses. The heading is either kept constant or follows the direction of travel.
* **The routine** (`autoRoutine()`) is one `sequential(...)` list of steps:
  * `followOrTimeout(path)` drives a path. It ends early if the robot gets stuck.
  * `instant(...)` changes a subsystem's state.
  * `waitMs(...)` waits a set time.
  * `revAndShoot()` does a whole volley.
* **Each loop** updates Pedro (`follower.update()`), copies Pedro's position into `Drive` so the shooter aims from it, runs the scheduler, then updates the subsystems. These are the same `update()` methods TeleOp uses.

## Field positions and alliances (`FieldConstants.java`)

All positions use the **Pedro Pathing field frame**:
* (0, 0) is the red / audience corner.
* +x points toward the blue wall, +y points away from the audience.
* Units are inches, and the field is 144 × 144.
* Heading 0° faces +x, and counter-clockwise is positive.

Because the autonomous and TeleOp use the same frame, the autonomous can hand its final position straight to TeleOp:
* At the end of the autonomous, `drive.saveForTeleop()` and `turret.saveForTeleop()` save the pose and turret angle.
* TeleOp's `start()` loads them, so TeleOp knows exactly where the robot is, and it aims correctly from the first second.

Blue is red turned half a turn around the field center, (x, y, h) → (144 − x, 144 − y, h + 180°). So every position, path and target only has to be written once, for red.

## Changing values live

Many settings can be changed while the robot is running, without redeploying the code:
* **FTC Dashboard:** classes marked `@Config`: `Shooter`, `ShooterCalculator`, `Flywheel` and `Intake`.
* **Panels:** classes marked `@Configurable`: `Shooter`, `ShooterCalculator` and `Flower_2Tip_auto`. Panels also shows the robot, turret aim line and target on its Field widget (`PanelsDrawing.java`).

To make another class live-tunable (for example `Transfer`), add `@Config` and / or `@Configurable` above it. Once a good value is found, write it into the code so it's kept.
