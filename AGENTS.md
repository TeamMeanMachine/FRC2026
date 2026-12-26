# AGENT Instructions

- Kotlin. WPILib and Vendor libs.
- Look inside build.gradle for WPILib version and vendordeps folder for vendor libraries.
- Check our utility libraries (meanlib) before writing/using new helpers.
- Make small, targeted changes and explain why for each one.
- Never deploy to the robot.
- Run `./gradlew build` after edits.
- Run `./gradlew run` to simulate the robot code.
- Never run git commit. I make all commits.

- For simulation, follow `.agents/skills/wpilib-simulator/SKILL.md` and use `./gradlew run` (the 2027 WPILib simulation task).
- Check `build.gradle` for simulator GUI and WebSocket settings. Keep the GUI enabled when the user needs to select an OpMode; restore any temporary setting changes afterward.
- Before launching, check port 3300. If it is occupied, identify the process and report it before stopping anything.
- If a simulator WebSocket command hangs for more than 30 seconds, don't retry it. Keep the simulator running, tell the user exactly what to do in the GUI, and wait for their confirmation.
- Disable the robot when the requested routine ends. Analyze the newest WPILOG using `.agents/skills/analyze-wpilog/SKILL.md`, then stop the simulator and verify port 3300 is clear.

### AdvantageKit log replay

- Replay a log with `FRC_REPLAY=true AKIT_LOG_PATH=/absolute/path/to/log.wpilog ./gradlew run`. Replay mode disables the simulator GUI, Driver Station, and WebSocket extensions; the log supplies the recorded inputs.
- A `.wpilog` extension alone does not make a log replayable. Use the analyze-WPILOG skill to catalog it first. The source must be a direct AdvantageKit log with `/Timestamp` and direct AdvantageKit records; a NetworkTables-only log whose entries are all prefixed `NT:` is not a replay source.
- Confirm the console says AdvantageKit is replaying the requested path and does not report that the log was not produced by AdvantageKit. Gradle can still say `BUILD SUCCESSFUL` after that replay-reader error.
- Confirm a non-empty `<source>_sim.wpilog` was created, then compare Driver Station mode/enable transitions and relevant input/output signals between source and replay logs. Check joystick axis entries before claiming joystick-driven behavior; an autonomous run does not test joystick inputs.
- Report simulation warnings such as stale CAN signals or missing vision updates, and distinguish simulated pose tracking from real-robot validation.
- When starting a replay, share an ETA with the user based on the source log's duration (plus Gradle/startup overhead when running in real time, e.g. when `setUseTiming(false)` is not enabled), and report back if it runs noticeably longer than expected.

### Motor simulation and hardware configuration

- Treat real motor configuration as authoritative. A simulation fix must not change real motor inversion, feedback ratios, gearing, or sensor selection unless explicitly requested.
- Before changing inversion, alternate-feedback ratios, or simulation behavior, inspect configuration order and verify the device API semantics from vendor documentation or project code. Do not rely on assumptions.
- Keep simulation-only overrides clearly gated by `isSim` and apply them after the real motor configuration when they depend on its settings.
- Use the motor model matching the mechanism’s actual motor type. For follower motors, follow the project’s established convention rather than inventing separate simulated behavior.
- Don’t tune a simulation by adding arbitrary feedback scaling or changing real gearing. Use the configured ratios and tune model parameters such as MOI and PID values instead.
- Distinguish estimates from measured facts. Validate tuning against logged commanded and measured behavior, and describe what the test does—and does not—establish.
- Preserve existing user changes. Make only requested edits, and never commit or deploy.

### Reference documentation

Check `build.gradle` and `vendordeps/` for the versions actually used. Links marked `latest`, `stable`, `current`, `release`, or `beta` may not match those versions; verify APIs against the pinned version when possible.

| Library | Documentation | API documentation / reference |
| --- | --- | --- |
| Phoenix 6 | [Docs](https://v6.docs.ctr-electronics.com/en/stable/) | [Java API](https://api.ctr-electronics.com/phoenix6/stable/java/) |
| REVLib | [Docs](https://docs.revrobotics.com/revlib) | [Java API](https://codedocs.revrobotics.com/java/com/revrobotics/package-summary.html) |
| Redux | [Docs](https://docs.reduxrobotics.com/reduxlib/) | [Java API](https://apidocs.reduxrobotics.com/current/java/) |
| Swyft Robotics | [Docs](https://docs.swyftrobotics.com/) | [GitHub organization](https://github.com/swyft-robotics) (source; no generated API docs listed) |
| Limelight | [Docs](https://docs.limelightvision.io/docs/docs-limelight/getting-started/summary) | [Java API](https://limelightlib-wpijava-reference.limelightvision.io/frc/robot/package-summary.html) |
| WPILib | [Docs](https://docs.wpilib.org/en/latest/) | [Java API](https://github.wpilib.org/allwpilib/docs/beta/java/index.html) |
| ChoreoLib | [Docs](https://choreo.autos/choreolib/getting-started/) | [Java API](https://choreo.autos/api/choreolib/java/index.html) |
| PhotonVision | [Docs](https://docs.photonvision.org/en/latest/index.html) | [Java API](https://javadocs.photonvision.org/release/) |
| AdvantageKit | [Docs](https://docs.advantagekit.org/) | [Javadoc](https://docs.advantagekit.org/javadoc/index.html) |
| AdvantageScope | [Docs](https://docs.advantagescope.org/) | No API documentation listed; AdvantageScope is an analysis application. |
| Meanlib |  | [GitHub Source](https://github.com/TeamMeanMachine/meanlib) |
| FRC Mean Machine GitHub |  | [GitHub](https://github.com/TeamMeanMachine) Repositories of past & current robot code.|

