# AGENT Instructions

- Kotlin. WPILib and Vendor libs.
- Look inside build.gradle for WPILib version and vendordeps folder for vendor libraries.
- Check our utility libraries (<path>) before writing new helpers.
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

### Motor simulation and hardware configuration

- Treat real motor configuration as authoritative. A simulation fix must not change real motor inversion, feedback ratios, gearing, or sensor selection unless explicitly requested.
- Before changing inversion, alternate-feedback ratios, or simulation behavior, inspect configuration order and verify the device API semantics from vendor documentation or project code. Do not rely on assumptions.
- Keep simulation-only overrides clearly gated by `isSim` or `isReplay` or `!isReal`, and apply them after the real motor configuration when they depend on its settings.
- Use the motor model matching the mechanism’s actual motor type. For follower motors, follow the project’s established convention rather than inventing separate simulated behavior.
- Don’t tune a simulation by adding arbitrary feedback scaling or changing real gearing. Use the configured ratios and tune model parameters such as MOI and PID values instead.
- Distinguish estimates from measured facts. Validate tuning against logged commanded and measured behavior, and describe what the test does—and does not—establish.
- Preserve existing user changes. Make only requested edits, and never commit or deploy.


