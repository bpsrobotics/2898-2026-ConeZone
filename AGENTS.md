Welcome to FRC Team 2898, The Flying Hedgehogs' robot code.

- Language: We mainly use Kotlin because of its null safety advantages over Java, extension functions, full
  cross-compatibility with Java, and easy singletons with the `object` keyword. We don't use C++ because memory
  management is harder, and it won't/doesn't have coroutine support in WPILib 2027.
- Utilities: We keep all our utilities in-repo, without submodules. We used to use Beaverlib, but push permissions to
  that repository were inconsistent. If WPILib has a utility for it, use that, else make your own.
- Units: Use WPILib Units (edu.wpi.first.units) for **every** constant. Values should stay as Measure instances for as
  long as possible. We have extension functions on Number in [
  `utils/Units.kt`](./src/main/kotlin/frc/robot/utils/Units.kt).
    - Never use ``.`in`()``, use each `.asMeters` instead, or `.convert(Units.Volts)` if one doesn't exist.
- Put some "constants" in NetworkTables so they can be easily tested/reconfigured without deploying.
    - If the user says whether to put it in NT directly or via "configurable" or "tunable", use that.
    - Otherwise, if it's something like PID constants or other values that could need to be tuned quickly without
      redeploying, put it in NT.
- Style: Use Kotlinlang styles (run ktfmt if available through IntelliJ) and channel YAGNI, DRY and KISS principles.
    - Avoid class-based commands at all costs. Use compositions wherever possible.
    - Put single-subsystem commands as methods in their respective subsystems
        - Don’t qualify the names with `doThing` or `thingCommand` etc. except to avoid name collisions (or just pick a
          slightly different name that doesn’t have to qualify)
- Testing: Run `./gradlew build` to check your changes and nothing more unless the user requests otherwise.

## Glossary

- NT: NetworkTables
- Configurable: there's a constant in code for it, no NT hooks
- Tunable: that variable shows up in NetworkTables and is adjustable live