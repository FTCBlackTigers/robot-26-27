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
- `Constants.foresightConfig` and the Pinpoint pod offsets are this robot's Foresight Tuner re-run (committed
  2026-12-09; offsets 5.6/4.8 replaced the hand-picked 4.5/4.5). Lateral P jumped ~7x vs the 2026-11-30 run: if it
  shakes sideways, lower that first. Re-run Odometry Check, then the tuner, after drive or odometry changes. The Y pod was flipped to REVERSED on
  2026-12-14, after that run, so its lateral values are stale until the tuner is re-run (Hold Test jitters).
- `./gradlew :TeamCode:testDebugUnitTest` runs laptop-only JUnit tests. Duplicate OpMode names already fail
  the build (FTC `OpModeAnnotationProcessor`), so no test is needed for that.
- Autos run Pedro's Ivy scheduler, not SolversLib's, so subsystem `periodic()` is not called for them:
  `Shooter`'s speed control lives in `periodic()`. Autos use `opmodes/autonomous/AutoActions` (create
  hardware in `runOpMode`, call `actions.periodic()` every loop). SolversLib hold-commands never finish,
  so don't put them in an Ivy `sequential`.
- Keep Pedro revhub/path following enabled. Hardware initialization occurs at OpMode INIT.
- Build success is not proof of hub startup; report physical startup verification separately.
- Intake smoke test requires only `INTAKE`: gamepad1 RB/LB hold runs intake/outtake,
  release stops. Main TeleOp uses the same commands on gamepad2 and also requires drive hardware.

| Skill | Use |
|---|---|
| focused-verification | Verify build/dependency changes and distinguish APK checks from physical robot startup. |
