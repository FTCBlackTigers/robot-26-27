# Robot project

- Install the TeamCode APK using the normal Android Run configuration.
- Pedro AutoTune 1.0.0 is required (web UI `http://192.168.43.1:10158`, sources in
  `teamcode/pedroPathing/`). It pulls the Sloth library at runtime; that is accepted. Keep the
  Sloth Load/fast-deploy plugin, Slothboard, and Sloth Panels forks out: Sloth was earlier
  associated with controller startup failures (3680d6d). If the RC app stops starting, bisect
  `com.pedropathing:tuning` first.
- `ForesightTuner.java` has local safety stops (`DriveGuard`, `checkSafety`): distance, time, Stop
  button, stall, and swapped-pod checks. Upstream's loops trust the localizer alone and drove into a wall.
  Its axis stop points to Utilities > `Odometry Check` (`opmodes/utilities/OdometryCheck.java`), which tells swapped/reversed
  Pinpoint pods from drive-motor problems; run it before the tuner after any odometry or drive wiring change.
  Its `step()` wrapper lists the values already measured when a later step fails (results otherwise
  appear only at the very end). Keep both if you re-copy the tuner from upstream.
- The robot has goBILDA **Swingarm** pods (48 mm wheel). Until 2026-12-15 the code said 4-Bar, so distances read 2/3 of
  real. `PinpointTuner` now defaults to Swingarm. The Y pod is REVERSED (confirmed by hand push: left -> y up) and
  behind center, so `yPodOffset` is negative. The offsets are the 2026-12-14 run converted by 1.5.
- `Constants.foresightConfig` is the 2026-12-23 tuner run as printed (after weight and protection were added), not yet driven.
  Reject a run whose forward P is far above the strafe one: 4.81 (2026-12-15) made the robot jitter at the end of a path. The forward pod missed ~4 in on one
  hand push on 2026-12-15, so check for slipping (push out and back, x returns to 0) before tuning.
  Re-run Odometry Check, then the tuner, after drive or odometry changes.
- Pedro drives paths AND holds their end in FLOAT, so the robot rolled freely after a path. `HoldBrakeMecanum` (used by
  `Constants.createFollower`) brakes while holding only. Keep FLOAT during paths: the tuner measured braking that way.
  Not yet run on the robot. Stopping the OpMode in the middle of a path still coasts.
- Autos hit a wall (reported 2026-12-23; which auto and why unknown). Added since, not yet run on the robot: `Constants.AUTO_SPEED` 0.5 (raise in
  steps), `WallGuard` (inside `HoldBrakeMecanum`, autos only: no power toward a close wall; motors on but not moving 0.7 s = stops until that path is given up, which only `driveInto` does,
  with a Driver Station warning), start pose set again at START, INIT telemetry says how to place the robot (autos start in different directions!),
  and points at least 14 in from the walls. `WallGuardTest` simulates every auto: add new autos to its list. Neither knows the flowers (red wall: x 0-5, y 48) or the hive frame (side bars x 47-49 and 95-97, y 52-92). The runnable samples are `@Disabled`.
- Only the Gideon autos are left (Kobi's decision 2026-12-26; the others are in git at 373681c). `docs/auto-placement.html` shows where to place the robot for each: update it when poses in `GideonSafe` / `GideonAuto` change.
  `docs/visualizer/*.pp.json` = the same autos for visualizer.pedropathing.com, copied from the code 2026-12-28 with the default parks; the shot / collect waits are estimates. Changing a file there
  doesn't change the robot. The visualizer's field is 141.5 in, the code's 144, so the blue files' x and y are 2.5 lower than in the code (same place on the field).
- `./gradlew :TeamCode:testDebugUnitTest` runs laptop-only JUnit tests (needs `JAVA_HOME` on Java 21; Gradle 9.1 fails on 27). Duplicate OpMode names already fail
  the build (FTC `OpModeAnnotationProcessor`), so no test is needed for that.
- Autos that use mechanisms extend `opmodes/AutonomousBase` and use the SolversLib commands (Kobi's decision; don't
  rebuild them for Ivy). Visualizer exports run Pedro's Ivy scheduler, which never calls subsystem `periodic()`, and
  `Shooter`'s speed control lives there. So copy only an export's poses and paths (steps in `AutonomousBase`).
  Hold-commands never finish: end them with `withTimeout` or `deadlineWith`. `GideonAuto` is the example.
  Start each path at the pose the last one ended at: export headings often differ there, and the robot spins at the stop (`GideonAuto`).
  But an export heading can be a shooting spot: newer exports turn the robot's back to the hive there, because the shooter fires
  out the back, opposite the intake (confirmed by Kobi 2026-12-23). `GideonAuto` driven 2026-12-23 (video): start shot all in,
  position ~1 in off at the second shot, but ~4 in left at the top flower. `GideonAuto` has the pickups and shoots them all at the end; `GideonSafe` (red) and
  `GideonSafeBlue` only shoot the preload and park. Red worked 2026-12-23 (all balls in, hive tipped) but stopped next to the zone; the last slide into it and all of blue are not yet run.
  Blue = red turned 180 degrees around the field center, NOT mirrored (manual figure 9-2): (x, y, h) -> (144-x, 144-y, h-180), so it starts at the FAR wall. At match start only the
  red audience-side and blue far-side baskets are up. 0 balls were collected in every 2026-12-23 video. The `flower` servo is an ARM that swings ~10 in out in front of the intake (closed = folded on top), not a roller lift.
  Garden: the arm holds the robot off the wall but knocked a ball loose, so it goes in arm out, folds it, goes in again; not yet run. If the first shot gives up, `GideonAuto` stops.
  SolversLib `schedule()` runs the first command's `initialize()` immediately, so `AutonomousBase` schedules at START, not INIT: timers ran out during INIT and
  the first path was skipped (2026-12-23). One of those runs also had the robot placed backwards: it shot a ball at a person outside the field.
  The preload once stayed inside: `FeedAtSpeed` ran the funnel at 0.6, too weak for 4 balls. Full power plus the intake worked (SAFE run); full power without the intake also fired all 4 (Red2, 2026-12-26).
  A full robot can't collect, so the pickups are still untested. In two runs it never backed away from the flower (cause not certain; `WallGuard` stop suspected, so
  that now ends when `driveInto` gives a path up). Its position there is up to ~5 in off sideways. Use `driveInto` for paths, or being blocked for
  0.7 s makes `WallGuard` stop driving; its `BLOCKED_SPEED` must stay above `WallGuard.STUCK_SPEED`. Battery fell to 9.2 V in one run and both hubs stopped
  answering for a moment: don't tune shots on a low battery.
- Shooter speed from distance: operator A = Limelight distance (inches) through `shootingCalc.TABLE`, B = manual RPM
  (dpad tunes it). The table has 5 rows, 47-65 in (2026-12-16/18; add more, steps in `shootingCalc`; measure
  again after changing `Shooter` gains). From 44 in nothing went in at any speed (fixed angle). The rows are
  a nearly flat 2200-2220 (2026-12-23, 100 less because shots were too strong; not yet shot; history in the comment there). `Shooter` now pauses KI while a ball slows the wheel; not yet run on the robot. Rumble: gamepad1 two blips =
  aimed and inside the table's distances, gamepad2 buzz = flywheel at speed.
  Pinpoint distance isn't used: TeleOp starts with a leftover position, so it doesn't know where the goal is.
  Autos use the same table; the path before a shot is `driveSpinningUp`, so the flywheel is ready on arrival (2026-12-26, not yet run on the robot). Or a fixed speed with
  `new ShooterCommand(robot.shooter, () -> rpm)`. `Shooter` reads the encoder once per loop and the battery every 100 ms: hub reads slow the loop.
- TeleOp driving is robot-centric only (2026-12-26, team request): stick up = toward the intake. No Y switch, no heading reset. The field-centric mode, its
  heading hold and the forward-after-an-auto code are in git at 6a544b0. Don't use OPTIONS for anything: the SDK aliases it to START (START + A connects a gamepad).
- No color sensor code since 2026-12-27: the team doesn't shoot red / blue balls (Kobi). `ColorSensor` and the extra RPM are in git at 977594f. It can also be deleted from the robot configuration.
- One-button shot: gamepad2 X (`commands/automations/AimAndShoot`) aims + spins up, waits until ready, pauses, feeds 3.5 s (pauses not counted). X again, or the driver's turn stick / RT / LT, cancels.
  Since 2026-12-26 the driver's left stick keeps driving during the shot (and during driver RT); nothing is fed until the robot is still and aimed again (`DriverGate`).
  Only the funnel feeds: the intake is off during every shot (team decision 2026-12-26; don't add it back without asking). `Shooter.RECOVERY_KP` pushes harder after a ball (chosen in a simulation). Not yet run on the robot.
  Telemetry `Last shot` says the distance, aim, RPM and battery at the first ball and where the time went (also in the robot log as `AimAndShoot`): read it before tuning the shot. `last ball at` = feeding time after which nothing more came out: lower `FEED_MS` to a bit above it.
  `FeedAtSpeed` feeds slowly and pauses until the wheel is within 50 RPM again (dpad-left feeding doesn't): at 2200 RPM the first ball went in, balls fed ~100 RPM slow fell short. It never feeds unaimed; one long gamepad2 rumble = gave up after 4 s. Times and aim limit are constants at its top. Not yet run on the robot.
- Flower arm down (operator Y, `Flower.OPEN`) = the intake runs by itself in TeleOp, arm up = off (`IntakeWithFlower`, mentor request 2026-12-26; the
  mentors' exact wish and "down = 1.0" are not confirmed). Off while the flywheel runs. Not yet run on the robot.
- `Flower.OPEN` is 0.96 since 2026-12-27: at 1.0 the tip got stuck on the flower's bottom ring. The 0.96 is a guess, not yet run; operator RB / LB tune it in TeleOp while the arm is down (kept until the app restarts,
  so also for the next auto). Copy the team's number into `Flower.java`.
- Flower servo (team 2026-12-27: sometimes late, sometimes doesn't move; cause not found): `Flower` now sends its position every loop, because one lost command left the arm where it was, and Y uses
  `yWasPressed`, which can't miss a quick tap. Telemetry `Flower arm told to be` changes but the arm doesn't move = hardware; `Loop` shows slow loops. Not yet run on the robot.
- gamepad2 LT hold = `EjectAll` (shooter, funnel and intake in reverse; intake outward is final, Kobi 2026-12-27 after trying both), gamepad1 LT hold = `Shake` (mentor requests 2026-12-26). Not yet run on the robot.
- SolversLib 0.3.6: `ParallelRaceGroup` (`raceWith`, `withTimeout`, `interruptOn`) never calls `end()` on the command that finished by itself. Don't race a
  command that finishes and has to stop motors. `SequentialCommandGroup.end(true)` after its last step throws IndexOutOfBounds (crashed the TeleOp 2026-12-26):
  a group with its own cancel must check `super.isFinished()` first. `TeleOpButtonsTest` presses the real buttons on a fake robot: add new buttons there.
- Shared TeleOp code is `MainTeleOp`; the red and blue autos preselect their TeleOp on the Driver Station (`preselectTeleOp`).
- `GideonSafe` has INIT choices on gamepad1: dpad up/down = wait 0-8 s, left/right = where to park (default NEAR end since 2026-12-26: the middle left no room for the partner). Every auto lets go 0.5 s after its end
  (`routineThenRelease`, brakes only), so a pushed robot stays pushed. Neither yet run on the robot. `GideonSafeRed2` / `GideonSafeBlue2` start by the garden (x 34),
  Red2 run twice on 2026-12-26, blue2 not yet. Run 1 (no video, cause unknown): first 3 balls missed, the 4th left very late. Run 2 (video): 2 balls in,
  0.15 s apart, then nothing for the rest of the feeding; the other 2 stayed inside by the green intake wheels. So the last balls don't always reach the
  funnel: look there before the RPM table. Since then autos feed 4.5 s (`AUTO_FEED_MS`). `GideonAuto` is `@Disabled` (Kobi, 2026-12-26). It drives 25 s in the simulation, so with two shots it
  doesn't fit in 30 s: its second shot probably gets cut off. `GideonSafeBlue` on 2026-12-26 also shot only 2 of 4, then drove off. Likely cause: since 8845344 the
  intake kept pushing while the funnel was paused; the intake was then removed from the shot, not yet run on the robot. Run 3 (funnel only): all 4 fired, all missed, too close to the hive, so the
  funnel alone does empty the robot; the garden shooting spot then moved ~9 in back to (26, 17). The normal spot moved 4 in back
  to (56, 14), as far as the wall allows (it turns at y 18 first); it did work from y 18 on 2026-12-23. Neither yet run. Red2 was stopped by hand while turning in run 2, so its drive and park are unproven. Leave + park of BOTH robots = 16 points = the SWARM ranking point (manual 10.5.5), so agree on the zone's ends with the partner.
- `GideonSafeRedFlower` (2026-12-27) = SAFE RED + far flower (x 47) + second shot + park at the FAR end. The flower shot only feeds when it sees the OTHER basket's tags than the preload shot did
  (`seesOtherBasket`; tags are on the baskets' undersides, manual fig. 9-10). Never by tag number: on the practice field red 30-33 is on the AUDIENCE side (decoded from a video 2026-12-27), in the manual 34-37. Not yet tested
  on the field. First run 2026-12-27: 4 balls left in 2 bursts of 2 and 2 missed, and the arm dropped too late (y 117) and got stuck on the flower. Now it drops at (29, 105), to the side and far
  before the flower (Kobi: it must be down long before). At the flower it moves back and forward for 2 s (`Shake.backAndForward`, team request; not yet run). Y during INIT folds it. ~13 s driving + 2 shots is tight for 30 s:
  `LAST_FLOWER_START_S` skips the flower, `PARK_AT_S` cuts the second shot. `GideonSafeBlueFlower` (2026-12-28) = the same auto turned 180 degrees
  (its flower is on the AUDIENCE wall, x 97); change poses only in the red class. Not yet run.
- `FeedAtSpeed` pushes in short pulses (`PUSH_MS`, `REST_MS`) in every shot, TeleOp too: the flywheel check alone reacts after the second ball is already going in. Run on 2026-12-27 (which version isn't certain): still 2 bursts of 2 in the auto's first shot, first burst missed both, second hit both.
  Since then 60 ms pushes, autos need 0.3 s of steady aim and speed first (`AUTO_SETTLE_MS`), and `Last shot` lists time, RPM and aim of every ball (a shot also ends at the 4th counted ball, or 1.2 s after the last one, `EMPTY_MS`: the team doesn't want to wait): read that before changing the shot again.
  2026-12-27 21:04, X from the auto's spot (55.7, 14.2): all 4 in. 56.0 in, 2229 of 2200 RPM, aim -1, 12.4 V; 4.9 s, of which 1.4 aiming, 1.7 of feeding until the first ball, 1.2 after the last. Only 2 drops counted
  (0.3 s apart), so probably still pairs. Garden spot (25.9, 17.2) 21:06: 61.9 in, 2229 of 2210 RPM, aim -0.9,
  3.1 s, one drop counted, result not visible in the video.
- Intake motor is REVERSED in `Intake` since 2026-12-27: eject and arm-down turned the wrong way, while driver LB (then "outtake") pulled balls in. So driver LB = in, RB = out
  (the drivers' buttons do the same as before). Not yet run. Wrong again = change that line, never single commands.
- `AimAtTarget` slowly adds power while stuck off target (`BOOST_PER_SECOND`). The one-button shot wants 2 deg, then accepts 5 deg
  at its timeout.
- Goal tags: red 30-37, blue 38-45 (two faces of 4 each, 82.55 mm, 36h11). `Limelight` uses the alliance from the OpMode
  (`Main TeleOp RED` / `BLUE`, autos: `isRed()`; fixed, no button changes it, so an accidental press can't: Kobi's decision 2026-12-26) and one face (the nearer basket when both are in line, else the most centered), so keep the pipeline's ID filter at 30-45 or empty.
- Keep `com.pedropathing:revhub` >= 3.0.1 (now 3.0.2): 3.0.0 ran `Paths.line(a, b).linear(a, b)` headings backwards.
- Pedro visualizer exports don't compile as-is: fix the package line, import `pedroPathing.Constants`, and change
  `Constants.create` to `Constants.createFollower`. Points are the robot's center, so keep them 14-130.
  In LinearOpMode exports also add `AutonomousBase.showStart` before `waitForStart()` and `follower.setPose(start)` after it.
- Keep Pedro revhub/path following enabled. Hardware initialization occurs at OpMode INIT.
- Build success is not proof of hub startup; report physical startup verification separately.
- Intake smoke test requires only `INTAKE`: gamepad1 LB/RB hold runs intake/outtake,
  release stops. Main TeleOp uses the same buttons, also on gamepad1 (the operator has none since 2026-12-21), and also requires drive hardware.

| Skill | Use |
|---|---|
| focused-verification | Verify build/dependency changes and distinguish APK checks from physical robot startup. |
