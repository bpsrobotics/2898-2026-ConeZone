package frc.robot.subsystems

import com.fasterxml.jackson.annotation.JsonCreator
import com.fasterxml.jackson.annotation.JsonIgnoreProperties
import com.fasterxml.jackson.annotation.JsonProperty
import com.fasterxml.jackson.databind.DeserializationFeature
import com.fasterxml.jackson.databind.ObjectMapper
import com.studica.frc.AHRS
import edu.wpi.first.math.Matrix
import edu.wpi.first.math.controller.PIDController
import edu.wpi.first.math.geometry.Pose2d
import edu.wpi.first.math.geometry.Transform2d
import edu.wpi.first.math.interpolation.TimeInterpolatableBuffer
import edu.wpi.first.math.kinematics.ChassisSpeeds
import edu.wpi.first.math.kinematics.SwerveModuleState
import edu.wpi.first.math.numbers.N1
import edu.wpi.first.math.numbers.N3
import edu.wpi.first.networktables.NetworkTableInstance
import edu.wpi.first.networktables.StructArrayPublisher
import edu.wpi.first.networktables.StructPublisher
import edu.wpi.first.units.Units
import edu.wpi.first.units.measure.Angle
import edu.wpi.first.wpilibj.DriverStation
import edu.wpi.first.wpilibj.Filesystem
import edu.wpi.first.wpilibj.Timer
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser
import edu.wpi.first.wpilibj2.command.Command
import edu.wpi.first.wpilibj2.command.Commands
import edu.wpi.first.wpilibj2.command.SubsystemBase
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine
import frc.robot.subsystems.Drivetrain.driveSysIdRoutine
import frc.robot.utils.DashboardBoolean
import frc.robot.utils.NetworkTableDashboard
import frc.robot.utils.clearUnwrappedDevice
import frc.robot.utils.controls.PIDConstants
import frc.robot.utils.degrees
import frc.robot.utils.degreesPerSecond
import frc.robot.utils.feetPerSecond
import frc.robot.utils.fieldmap.FieldMapConeZone
import frc.robot.utils.radiansPerSecond
import frc.robot.utils.unwrappedDeviceAlerts
import swervelib.parser.PIDFConfig
import swervelib.parser.SwerveParser
import yams.mechanisms.config.SwerveDriveConfig
import yams.mechanisms.swerve.SwerveDrive
import yams.motorcontrollers.SmartMotorControllerConfig.TelemetryVerbosity
import yams.telemetry.SwerveDriveTelemetry.BooleanTelemetryField
import yams.telemetry.SwerveDriveTelemetry.StructTelemetryField
import yams.telemetry.SwerveDriveTelemetryConfig
import java.io.File
import java.io.IOException
import kotlin.math.PI

object Drivetrain : SubsystemBase() {
    object Constants {
        val MAX_SPEED = 15.1.feetPerSecond
        val MAX_ANGULAR_SPEED = PI.radiansPerSecond

        val TRANSLATION_PID = PIDConstants(2.0, 0.3, 0.1)
        val ROTATION_PID = PIDConstants(2.0, 0.01, 0.2)
        // Chassis configuration (left to right dist of center of the wheels)
        // private val TRACK_WIDTH = 11.5.inches.asMeters

        // Distance between centers of right and left wheels on robot (front to back dist)
        // private val WHEEL_BASE = 11.5.inches.asMeters

        // YAGSL `File` Configs
        val DRIVE_CONFIG: File = File(Filesystem.getDeployDirectory(), "swerve")
    }

    /**
     * Master off-switch (NetworkTables `Drivetrain/enabled`). Set to `false` to run as a defense
     * bot: drive requests are ignored (outputs zeroed) and vision corrections are rejected, while
     * odometry telemetry keeps publishing.
     */
    var enabled: Boolean by DashboardBoolean(true, "Drivetrain")

    /** Whether the gyro is currently trustworthy; refreshed every cycle in [periodic]. */
    private var imuOk = true

    /** Whether field-oriented driving is safe (subsystem on and gyro healthy). */
    val fieldOrientedAvailable: Boolean
        get() = enabled && imuOk

    /** SwerveModuleStates publisher for swerve display */
    private val swerveStatePublisher: StructArrayPublisher<SwerveModuleState> =
        NetworkTableInstance.getDefault()
            .getStructArrayTopic("SwerveStates/swerveStates", SwerveModuleState.struct)
            .publish()
    private val posePublisher: StructPublisher<Pose2d> =
        NetworkTableInstance.getDefault().getStructTopic("RobotPose", Pose2d.struct).publish()
    private val hasFieldPosePublisher =
        NetworkTableInstance.getDefault().getBooleanTopic("/Drivetrain/hasFieldPose").publish()
    private val fieldVelocityPublisher: StructPublisher<ChassisSpeeds> =
        NetworkTableInstance.getDefault()
            .getStructTopic("Odometry/FieldVelocity", ChassisSpeeds.struct)
            .publish()
    private val poseHistory = TimeInterpolatableBuffer.createBuffer<Pose2d>(2.0)

    /**
     * NavX IMU. YAGSL 2026.9.17 dropped SPI NavX support from `swervedrive.json` (only `navx3_can`
     * is parsed), so it is supplied to the [SwerveDriveConfig] directly via
     * [SwerveDriveConfig.withGyro].
     */
    val navX = AHRS(AHRS.NavXComType.kMXP_SPI)

    private val config: SwerveDriveConfig =
        SwerveDriveConfig()
            .withSubsystem(this)
            // Use the installed NavX's observed turn direction for both yaw and yaw rate.
            .withGyro { navX.angle.degrees }
            .withGyroVelocity { navX.rate.degreesPerSecond }
            // .withGyroOffset(...), .withGyroVelocity(...) are also available
            // these controllers are used in [SwerveDrive.driveToPose]:
            .withTranslationController(PIDController(4.0, 0.0, 0.0))
            .withRotationController(PIDController(1.0, 0.0, 0.0))
            .withMaximumChassisSpeed(Constants.MAX_SPEED, Constants.MAX_ANGULAR_SPEED)
            .withTelemetry(
                "swerve",
                SwerveDriveTelemetryConfig(TelemetryVerbosity.HIGH)
                    // Built-in field speed and auto-align use raw gyro yaw.
                    .withCustom(BooleanTelemetryField.AutoAlignEnabled, false)
                    .withCustom(StructTelemetryField.FieldRelativeChassisSpeeds, false)
                    .withCustom(StructTelemetryField.Pose, false),
            )

    private val swerveDevices: SwerveParser.SwerveDriveDevices
    private val swerveDrive: SwerveDrive

    init {
        // why does SwerveParser use global state?
        // the world may never know
        SwerveParser.parse(Constants.DRIVE_CONFIG)
        swerveDevices = SwerveParser.createSwerveDriveDevices(config)
        swerveDrive = swerveDevices.swerveDrive()

        registerHealth()
    }

    @JsonIgnoreProperties($$"$schema")
    private data class ModulePIDFSet
    @JsonCreator
    constructor(
        @param:JsonProperty("drive", required = true) val drive: PIDFConfig,
        @param:JsonProperty("angle", required = true) val angle: PIDFConfig,
    )

    private val pidChooser = SendableChooser<File>()
    private val mapper =
        ObjectMapper()
            .enable(DeserializationFeature.FAIL_ON_NULL_CREATOR_PROPERTIES)
            .enable(DeserializationFeature.FAIL_ON_NULL_FOR_PRIMITIVES)
            .enable(DeserializationFeature.FAIL_ON_TRAILING_TOKENS)

    init {
        pidChooser.setDefaultOption(
            "Default",
            Constants.DRIVE_CONFIG.resolve("modules/pidfproperties.json"),
        )
        Constants.DRIVE_CONFIG.resolve("pidf")
            .listFiles { file -> file.isFile && file.extension == "json" }
            ?.sortedBy { it.name }
            ?.forEach { pidChooser.addOption(it.name, it) }
        pidChooser.onChange { file -> if (file != null) applyPIDPreset(file) }
        NetworkTableDashboard.putData("Drivetrain/PID Select", pidChooser)
    }

    private fun applyPIDPreset(file: File) {
        val preset =
            try {
                mapper.readValue(file, ModulePIDFSet::class.java)
                    ?: throw IOException("Expected drive and angle gains")
            } catch (error: IOException) {
                DriverStation.reportError(
                    "Could not load PID preset ${file.name}: ${error.message}",
                    false,
                )
                return
            }

        if (!preset.drive.hasValidGains() || !preset.angle.hasValidGains()) {
            DriverStation.reportError("PID preset ${file.name} has invalid gains", false)
            return
        }

        val (drive, angle) = preset
        for (module in swerveDrive.modules) {
            module.driveMotorController.apply {
                // Match YAGSL's startup fallback for a zero drive kV.
                val driveKv =
                    if (drive.v == 0.0) {
                        val wheelFreeSpeed =
                            Units.RadiansPerSecond.of(
                                dcMotor.freeSpeedRadPerSec * config.gearing.rotorToMechanismRatio,
                            )
                        dcMotor.nominalVoltageVolts / wheelFreeSpeed.`in`(Units.RotationsPerSecond)
                    } else {
                        drive.v
                    }
                setFeedback(drive.p, drive.i, drive.d)
                setFeedforward(drive.s, driveKv, drive.a, 0.0)
            }

            module.azimuthMotorController.apply {
                setFeedback(angle.p, angle.i, angle.d)
                setFeedforward(angle.s, angle.v, angle.a, 0.0)
            }
        }
    }

    private fun PIDFConfig.hasValidGains(): Boolean =
        listOf(p, i, d, s, v, a).all { it.isFinite() } && v >= 0.0 && a >= 0.0

    /**
     * Registers every swerve device (drive + angle motors, absolute encoders, IMU) with [Alerts],
     * plus a subsystem-level source for the off-switch.
     */
    private fun registerHealth() {
        Alerts.register("Drivetrain", {}) {
            if (enabled) emptyList()
            else listOf(Alerts.Alert("Drivetrain", "disabled by off-switch", Alerts.Level.WARNING))
        }
        // Module devices are in the same order as the JSON names in `swervedrive.json`.
        val moduleNames = SwerveParser.swerveDriveJson.modules
        for ((index, module) in swerveDevices.modules().withIndex()) {
            val name = moduleNames.getOrNull(index)?.substringBeforeLast('.') ?: "module$index"
            registerRawDevice("Drivetrain/$name/drive", module.drive())
            registerRawDevice("Drivetrain/$name/angle", module.azimuth())
            registerRawDevice("Drivetrain/$name/encoder", module.absoluteEncoder())
        }
        Alerts.register("Drivetrain/IMU", {}) { imuAlerts() }
        Alerts.register("Drivetrain/Pose", check = ::fieldPoseAlerts)
    }

    private fun fieldPoseAlerts(): List<Alerts.Alert> {
        val position = fieldPose
        val message =
            if (position == null) {
                "No field pose. Tower auto requires localization."
            } else {
                if (!DriverStation.isDisabled()) return emptyList()
                val alliance = DriverStation.getAlliance().orElse(null) ?: return emptyList()
                val centerline = FieldMapConeZone.centerlineX
                val poseAlliance =
                    when {
                        position.x < centerline -> DriverStation.Alliance.Blue
                        position.x > centerline -> DriverStation.Alliance.Red
                        else -> return emptyList()
                    }
                if (poseAlliance == alliance) return emptyList()
                "Field pose is on the $poseAlliance half but Driver Station reports $alliance."
            }
        return listOf(Alerts.Alert("Drivetrain/Pose", message, Alerts.Level.WARNING))
    }

    /** Registers a raw vendor device (motor controller / encoder) with [Alerts]. */
    private fun registerRawDevice(label: String, raw: Any?) {
        Alerts.register(label, { clearUnwrappedDevice(raw) }) { unwrappedDeviceAlerts(label, raw) }
    }

    /** Live IMU health: gyro probe plus wrapped-vendor faults. Empty when healthy. */
    private fun imuAlerts(): List<Alerts.Alert> {
        val alerts = mutableListOf<Alerts.Alert>()
        if (runCatching { swerveDrive.gyroAngle }.isFailure)
            alerts += Alerts.Alert("Drivetrain/IMU", "unreadable", Alerts.Level.ERROR)
        alerts += unwrappedDeviceAlerts("Drivetrain/IMU", navX)
        return alerts
    }

    override fun periodic() {
        hasFieldPosePublisher.set(hasFieldPose)
        swerveDrive.updateTelemetry()
        if (!hasFieldPose) {
            swerveDrive.field2d.getObject("Robot").setPoses(emptyList<Pose2d>())
            swerveDrive.field2d.getObject("modules").setPoses(emptyList<Pose2d>())
        }
        imuOk = imuAlerts().none { it.level == Alerts.Level.ERROR }
        val currentPose = pose
        poseHistory.addSample(Timer.getFPGATimestamp(), currentPose)
        swerveStatePublisher.set(swerveDrive.moduleStates)
        if (!enabled) {
            swerveDrive.setRobotRelativeChassisSpeeds(ChassisSpeeds())
            return
        }
        if (hasFieldPose) {
            posePublisher.set(currentPose)
            fieldVelocityPublisher.set(fieldVelocity)
            NetworkTableDashboard.putNumber("Odometry/X", currentPose.x)
            NetworkTableDashboard.putNumber("Odometry/Y", currentPose.y)
            NetworkTableDashboard.putNumber("Odometry/HEADING", currentPose.rotation.radians)
        }
    }

    /**
     * Drives field-oriented speeds. Field-oriented is always field-oriented: this never silently
     * degrades to robot-oriented. Callers that need a trustworthy heading must check
     * [fieldOrientedAvailable] first.
     */
    fun driveFieldOriented(speeds: ChassisSpeeds) {
        val robotSpeeds =
            if (fieldOrientedAvailable) ChassisSpeeds.fromFieldRelativeSpeeds(speeds, pose.rotation)
            else ChassisSpeeds()
        driveRobotOriented(robotSpeeds)
    }

    fun driveRobotOriented(speeds: ChassisSpeeds) {
        if (!enabled) {
            swerveDrive.setRobotRelativeChassisSpeeds(ChassisSpeeds())
            return
        }
        swerveDrive.setRobotRelativeChassisSpeeds(speeds)
    }

    fun stop() {
        driveRobotOriented(ChassisSpeeds())
    }

    /**
     * Live command that drives field-oriented [ChassisSpeeds] from a supplier. Requires the
     * drivetrain. Intended for full-axis auto-mode aligners.
     *
     * Ends immediately when field-oriented driving is unavailable (gyro untrustworthy): driving
     * field-frame on a bad heading is worse than not driving.
     *
     * @param speeds supplier of the desired field-oriented speeds, polled every cycle.
     */
    fun driveLive(speeds: () -> ChassisSpeeds): Command = run {
        driveFieldOriented(speeds())
    }
        .until { !fieldOrientedAvailable }

    /**
     * Live command that drives robot-oriented [ChassisSpeeds] from a supplier. Requires the
     * drivetrain. Intended for full-axis auto-mode aligners.
     *
     * @param speeds supplier of the desired robot-oriented speeds, polled every cycle.
     */
    fun driveLiveRobotOriented(speeds: () -> ChassisSpeeds): Command = run {
        driveRobotOriented(speeds())
    }

    /**
     * Generic WPILib SysId routine for the drive motors.
     *
     * Follows the WPILib "Creating an Identification Routine" pattern used by CTRE's swerve example
     * and described across ChiefDelphi: the drive callback sends the routine voltage to every drive
     * motor, and the log callback records per-module voltage, angular position, and angular
     * velocity (same signals YAMS logged in PR #73). Wheels are pre-aligned straight ahead so the
     * robot drives in a straight line, matching a translation characterization. Needs ~10-20 ft of
     * space per WPILib docs.
     */
    private val driveSysIdRoutine =
        SysIdRoutine(
            SysIdRoutine.Config(),
            SysIdRoutine.Mechanism(
                { voltage ->
                    swerveDrive.modules.forEach { it.driveMotorController.voltage = voltage }
                },
                { log ->
                    swerveDrive.modules.forEach { mod ->
                        log.motor("${mod.name}-drive")
                            .voltage(mod.driveMotorController.voltage)
                            .angularPosition(mod.driveMotorController.mechanismPosition)
                            .angularVelocity(mod.driveMotorController.mechanismVelocity)
                    }
                },
                this,
            ),
        )

    /**
     * Generic WPILib SysId routine for the azimuth (angle) motors.
     *
     * Same pattern as [driveSysIdRoutine] but driving every azimuth motor and logging its signals.
     */
    private val angleSysIdRoutine =
        SysIdRoutine(
            SysIdRoutine.Config(),
            SysIdRoutine.Mechanism(
                { voltage ->
                    swerveDrive.modules.forEach { it.azimuthMotorController.voltage = voltage }
                },
                { log ->
                    swerveDrive.modules.forEach { mod ->
                        log.motor("${mod.name}-azimuth")
                            .voltage(mod.azimuthMotorController.voltage)
                            .angularPosition(mod.azimuthMotorController.mechanismPosition)
                            .angularVelocity(mod.azimuthMotorController.mechanismVelocity)
                    }
                },
                this,
            ),
        )

    /** Align all azimuths straight ahead (0 rotations) for a drive-straight SysId run. */
    private fun alignModulesStraight() {
        swerveDrive.modules.forEach {
            it.azimuthMotorController.setPosition(Units.Rotations.of(0.0))
        }
    }

    /**
     * Align all azimuths tangentially (per-module angle for pure rotation) for a spin-in-place
     * SysId run. Same idea as the old `SwerveDriveTest` `testWithSpinning` option and YAMS PR #73
     * `DriveSysIdTestType.SPIN`: the robot rotates about its center instead of driving away, so no
     * long linear area is needed.
     */
    private fun alignModulesTangential() {
        val rotaryStates = swerveDrive.kinematics.toSwerveModuleStates(ChassisSpeeds(0.0, 0.0, 1.0))
        swerveDrive.modules.forEachIndexed { i, mod ->
            mod.azimuthMotorController.setPosition(Units.Radians.of(rotaryStates[i].angle.radians))
        }
    }

    /**
     * Combined SysId command for drive motors (replaces removed `SwerveDriveTest`).
     *
     * Runs quasistatic forward/reverse then dynamic forward/reverse with settle delays, mirroring
     * the old `SwerveDriveTest.generateSysIdCommand(routine, 3.0, 5.0, 3.0)` timings. Stops the
     * drive closed-loop controllers for the run (required by YAMS before out-of-band `setVoltage`)
     * and restarts them afterward.
     *
     * @param spin if true, aligns modules tangentially so the robot spins in place (old
     *   `testWithSpinning` behavior) instead of driving in a straight line.
     * @return A command that SysIDs the drive motors.
     */
    fun sysIdDriveMotors(spin: Boolean = false): Command {
        val label = if (spin) "spin " else ""
        return Commands.print("Starting drive ${label}SysId!")
            .andThen(
                Commands.runOnce(
                    { if (spin) alignModulesTangential() else alignModulesStraight() },
                    this,
                ),
            )
            .andThen(
                Commands.print("Waiting for wheels to align").andThen(Commands.waitSeconds(1.5)),
            )
            .andThen(
                Commands.runOnce(
                    {
                        swerveDrive.modules.forEach {
                            it.driveMotorController.stopClosedLoopController()
                        }
                    },
                    this,
                ),
            )
            .andThen(
                driveSysIdRoutine.quasistatic(SysIdRoutine.Direction.kForward).withTimeout(5.0),
            )
            .andThen(Commands.waitSeconds(3.0))
            .andThen(
                driveSysIdRoutine.quasistatic(SysIdRoutine.Direction.kReverse).withTimeout(5.0),
            )
            .andThen(Commands.waitSeconds(3.0))
            .andThen(driveSysIdRoutine.dynamic(SysIdRoutine.Direction.kForward).withTimeout(3.0))
            .andThen(Commands.waitSeconds(3.0))
            .andThen(driveSysIdRoutine.dynamic(SysIdRoutine.Direction.kReverse).withTimeout(3.0))
            .finallyDo(
                Runnable {
                    swerveDrive.modules.forEach {
                        it.driveMotorController.startClosedLoopController()
                    }
                },
            )
            .andThen(Commands.print("Done with drive ${label}SysId!"))
    }

    /**
     * Spin-in-place variant of [sysIdDriveMotors]: modules align tangentially and the robot rotates
     * about its center, so characterization needs no long linear area.
     *
     * @return A command that SysIDs the drive motors while spinning.
     */
    fun sysIdDriveMotorsSpin(): Command = sysIdDriveMotors(spin = true)

    /**
     * Combined SysId command for angle motors (replaces removed `SwerveDriveTest`).
     *
     * Same structure as [sysIdDriveMotors] but for the azimuth motors.
     *
     * @return A command that SysIDs the angle motors.
     */
    fun sysIdAngleMotors(): Command {
        return Commands.print("Starting azimuth SysId!")
            .andThen(
                Commands.runOnce(
                    {
                        swerveDrive.modules.forEach {
                            it.azimuthMotorController.stopClosedLoopController()
                        }
                    },
                    this,
                ),
            )
            .andThen(
                angleSysIdRoutine.quasistatic(SysIdRoutine.Direction.kForward).withTimeout(5.0),
            )
            .andThen(Commands.waitSeconds(3.0))
            .andThen(
                angleSysIdRoutine.quasistatic(SysIdRoutine.Direction.kReverse).withTimeout(5.0),
            )
            .andThen(Commands.waitSeconds(3.0))
            .andThen(angleSysIdRoutine.dynamic(SysIdRoutine.Direction.kForward).withTimeout(3.0))
            .andThen(Commands.waitSeconds(3.0))
            .andThen(angleSysIdRoutine.dynamic(SysIdRoutine.Direction.kReverse).withTimeout(3.0))
            .finallyDo(
                Runnable {
                    swerveDrive.modules.forEach {
                        it.azimuthMotorController.startClosedLoopController()
                    }
                },
            )
            .andThen(Commands.print("Done with azimuth SysId!"))
    }

    /**
     * Simple drive method that uses ChassisSpeeds to control the robot. Robot-oriented is always
     * robot-oriented.
     *
     * @param velocity The desired ChassisSpeeds of the robot
     */
    fun drive(velocity: ChassisSpeeds, fieldOriented: Boolean = false) {
        if (fieldOriented) driveFieldOriented(velocity) else driveRobotOriented(velocity)
    }

    /** PathPlanner output is robot-relative and requires a valid field pose. */
    val driveConsumer: (ChassisSpeeds) -> Unit = { speeds ->
        if (hasFieldPose && fieldOrientedAvailable) driveRobotOriented(speeds) else stop()
    }

    private var hasFieldPose = false
    private var lastPoseReset = Double.NEGATIVE_INFINITY

    /** Reset odometry to a known always-blue field pose, such as a PathPlanner starting pose. */
    fun resetOdometry(initialHolonomicPose: Pose2d) {
        swerveDrive.resetOdometry(initialHolonomicPose)
        lastPoseReset = Timer.getFPGATimestamp()
        poseHistory.clear()
        poseHistory.addSample(lastPoseReset, initialHolonomicPose)
        hasFieldPose = true
    }

    /**
     * Current odometry pose. It is local until the first field fix, then always blue-origin. Use
     * [fieldPose] when comparing against fixed field coordinates.
     */
    val pose: Pose2d
        get() = swerveDrive.pose

    /** Odometry pose at a camera capture time, for latency-corrected calibration. */
    fun poseAt(timestampSeconds: Double): Pose2d? =
        if (timestampSeconds < lastPoseReset) null
        else poseHistory.getSample(timestampSeconds).orElse(null)

    /** Always-blue pose, or null until vision or an explicit starting pose locates the robot. */
    val fieldPose: Pose2d?
        get() = if (hasFieldPose) pose else null

    /**
     * Raw gyro yaw, or `null` when the subsystem is switched off or the IMU is unreadable.
     * Consumers must fall back (robot-oriented drive, pose-only heading) instead of assuming zero.
     */
    val rawYaw: Angle?
        get() =
            if (!fieldOrientedAvailable) null else runCatching { swerveDrive.gyroAngle }.getOrNull()

    /** Returns the current field oriented velocity of the robot. */
    val fieldVelocity: ChassisSpeeds
        get() = ChassisSpeeds.fromRobotRelativeSpeeds(robotVelocity, pose.rotation)

    /** Returns the current robot oriented velocity of the robot. */
    val robotVelocity: ChassisSpeeds
        get() = swerveDrive.robotRelativeSpeed

    /** Method to enable the lock position of the swerve drive to prevent motion. */
    fun lock() {
        if (!enabled) return
        swerveDrive.lockPose()
    }

    /**
     * Add a vision measurement to the swerve drive's pose estimator. Called by the Vision subsystem
     * Measurements use the always-blue AprilTag layout.
     *
     * @param measurement The pose measurement to add.
     * @param timestamp The timestamp of the pose measurement.
     * @param stdDevs The measurement's standard deviations in meters, meters, and radians.
     */
    fun addVisionMeasurement(
        measurement: Pose2d,
        timestamp: Double,
        stdDevs: Matrix<N3, N1>,
    ) {
        if (!enabled || !timestamp.isFinite() || timestamp <= lastPoseReset) return
        if (
            !measurement.x.isFinite() ||
                !measurement.y.isFinite() ||
                !measurement.rotation.radians.isFinite()
        )
            return

        if (!hasFieldPose) {
            if (!fieldOrientedAvailable) return
            val capturePose = poseAt(timestamp) ?: return
            // Apply the robot-relative motion since capture to the first field measurement.
            resetOdometry(measurement.transformBy(Transform2d(capturePose, pose)))
            return
        }

        swerveDrive.addVisionMeasurement(measurement, timestamp, stdDevs)
    }
}
