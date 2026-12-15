package frc.robot.input

import edu.wpi.first.math.MathUtil
import edu.wpi.first.math.geometry.Rotation2d
import edu.wpi.first.units.measure.Time
import edu.wpi.first.wpilibj.DriverStation
import edu.wpi.first.wpilibj.GenericHID
import edu.wpi.first.wpilibj.Timer
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser
import edu.wpi.first.wpilibj2.command.Command
import edu.wpi.first.wpilibj2.command.SubsystemBase
import edu.wpi.first.wpilibj2.command.button.CommandJoystick
import edu.wpi.first.wpilibj2.command.button.CommandXboxController
import edu.wpi.first.wpilibj2.command.button.Trigger
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine
import frc.robot.commands.swerve.DriveManager
import frc.robot.commands.vision.calibrateCameraMount
import frc.robot.input.OI.process
import frc.robot.subsystems.Arm
import frc.robot.subsystems.Drivetrain
import frc.robot.subsystems.Elevator
import frc.robot.subsystems.Vision
import frc.robot.utils.NetworkTableDashboard
import frc.robot.utils.asSeconds
import frc.robot.utils.sec
import kotlin.math.absoluteValue
import kotlin.math.pow
import kotlin.math.sign

/** The Operating Interface object. This is where you put joystick, button, or keyboard inputs. */
object OI : SubsystemBase() {
    object Constants {
        const val DRIVER_CONTROLLER_PORT = 0
        const val OPERATOR_CONTROLLER_PORT = 1
    }

    init {
        defaultCommand = rumble(GenericHID.RumbleType.kBothRumble, 0.0)
    }

    private var driverForwardOverride: Rotation2d? = null

    /** Direction of joystick forward in the odometry frame. */
    val driverForward: Rotation2d
        get() =
            driverForwardOverride
                ?: if (DriverStation.getAlliance().orElse(null) == DriverStation.Alliance.Red)
                    Rotation2d.kPi
                else Rotation2d.kZero

    fun resetDriverForward() {
        driverForwardOverride = Drivetrain.pose.rotation
    }

    fun useAllianceDriverForward() {
        driverForwardOverride = null
    }

    val driveManager = DriveManager()

    /**
     * Use this method to define your trigger->command mappings. Triggers can be created via the
     * Trigger constructor with an arbitrary predicate, or via the named factories in [ ]'s
     * subclasses for [ ]/[ PS4][edu.wpi.first.wpilibj2.command.button.CommandPS4Controller]
     * controllers or [Flight][edu.wpi.first.wpilibj2.command.button.CommandJoystick].
     */
    fun configureBindings() {
        val calibrationCamera = SendableChooser<String>()
        Vision.cameras.forEachIndexed { index, camera ->
            if (index == 0) calibrationCamera.setDefaultOption(camera.name, camera.name)
            else calibrationCamera.addOption(camera.name, camera.name)
        }
        NetworkTableDashboard.putData("CameraCalibration/Camera", calibrationCamera)
        NetworkTableDashboard.putData(
            "CameraCalibration/Run",
            calibrateCameraMount { calibrationCamera.selected },
        )

        /** SysID */
        NetworkTableDashboard.putData(
            "SysIdCommands/Drivetrain/DriveMotors",
            Drivetrain.sysIdDriveMotors(),
        )
        NetworkTableDashboard.putData(
            "SysIdCommands/Drivetrain/DriveMotorsSpin",
            Drivetrain.sysIdDriveMotorsSpin(),
        )
        NetworkTableDashboard.putData(
            "SysIdCommands/Drivetrain/AngleMotors",
            Drivetrain.sysIdAngleMotors(),
        )
        for ((name, direction) in
            listOf(
                "Forward" to SysIdRoutine.Direction.kForward,
                "Reverse" to SysIdRoutine.Direction.kReverse,
            )) {
            NetworkTableDashboard.putData(
                "SysIdCommands/Arm/Quasistatic$name",
                Arm.sysIdQuasistatic(direction),
            )
            NetworkTableDashboard.putData(
                "SysIdCommands/Arm/Dynamic$name",
                Arm.sysIdDynamic(direction),
            )
            NetworkTableDashboard.putData(
                "SysIdCommands/Elevator/Quasistatic$name",
                Elevator.sysIdQuasistatic(direction),
            )
            NetworkTableDashboard.putData(
                "SysIdCommands/Elevator/Dynamic$name",
                Elevator.sysIdDynamic(direction),
            )
        }
        NetworkTableDashboard.putData(
            "SysIdCommands/Elevator/AnalyzeGravity",
            Elevator.analyzeGravity(),
        )
    }

    /**
     * Threshold below which [process] will return 0. 0.1 historically used, but optimal value
     * unknown.
     */
    private const val DEADZONE_THRESHOLD = 0.1

    /**
     * Utility function for controller axis, optional deadzone and square/cube for extra fine-grain
     * control
     */
    private fun process(
        input: Double,
        deadzone: Double = DEADZONE_THRESHOLD,
        power: Double,
    ): Double {
        var output = 0.0

        if (deadzone != 0.0) {
            output = MathUtil.applyDeadband(input, deadzone)
        }

        if (power != 1.0) {
            // To keep the signage for output, we multiply by sign(output). This keeps negative
            // inputs resulting in negative outputs.
            output = output.absoluteValue.pow(power) * sign(output)
        }

        return output
    }

    // conflicts with the other definition, name it something else after compilation
    @JvmName("process1")
    fun Double.process(deadzone: Double = DEADZONE_THRESHOLD, power: Double) =
        process(this, deadzone, power)

    val driverController = CommandXboxController(Constants.DRIVER_CONTROLLER_PORT)
    val operatorController = CommandJoystick(Constants.OPERATOR_CONTROLLER_PORT)

    // Right joystick y-axis. Controller mapping can be tricky, the best way is to use the driver
    // station to see what buttons and axis are being pressed. Squared for better control on turn,
    // cubed on throttle
    /**
     * Driver controller's throttle on the left joystick for the X Axis, from -1 (left) to 1 (right)
     */
    val translationX
        get() = process(driverController.leftX, power = 1.5)

    /**
     * Driver controller's throttle on the left joystick for the Y Axis, from -1 (down) to 1 (up)
     */
    val translationY
        get() = process(driverController.leftY, power = 1.5)

    /**
     * Driver controller's throttle on the right joystick for the X Axis, from -1 (left) to 1
     * (right)
     */
    val turn
        get() = process(driverController.rightX, power = 1.5)

    val rightTrigger
        get() = driverController.rightTriggerAxis

    val resetGyro: Trigger = driverController.rightBumper()

    val highHatForward: Trigger = operatorController.pov(0)
    val highHatBack: Trigger = operatorController.pov(180)
    val operatorTrigger: Trigger = operatorController.trigger()

    val slowFactor: Double
        get() = 1.0 - (rightTrigger.pow(3) * 0.8)

    /** Rumbles the driver controller continuously until interrupted. */
    fun rumble(side: GenericHID.RumbleType, power: Double): Command =
        runEnd(
            { driverController.setRumble(side, power) },
            { driverController.setRumble(side, 0.0) },
        )

    /** Rumbles the driver controller until the given time has elapsed. */
    fun rumble(side: GenericHID.RumbleType, power: Double, time: Time): Command =
        rumble(side, power).withTimeout(time.asSeconds)

    /**
     * Heavy alternating left-right rumble that runs until interrupted. Scheduled while the gyro is
     * untrustworthy so the driver feels teleop drop to robot-oriented. Preempts the idle no-rumble
     * default command and silences the controller on end.
     */
    fun alternatingRumble(
        onWeight: Double = 1.0,
        offWeight: Double = 0.0,
        halfPeriod: Time = 0.25.sec,
    ): Command =
        runEnd(
            {
                val leftOn = (Timer.getFPGATimestamp() / halfPeriod.asSeconds).toInt() % 2 == 0
                driverController.setRumble(
                    GenericHID.RumbleType.kLeftRumble,
                    if (leftOn) onWeight else offWeight,
                )
                driverController.setRumble(
                    GenericHID.RumbleType.kRightRumble,
                    if (leftOn) offWeight else onWeight,
                )
            },
            { driverController.setRumble(GenericHID.RumbleType.kBothRumble, 0.0) },
        )
}
