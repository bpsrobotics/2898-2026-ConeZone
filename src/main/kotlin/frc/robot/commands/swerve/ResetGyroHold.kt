package frc.robot.commands.swerve

import edu.wpi.first.math.geometry.Pose2d
import edu.wpi.first.math.geometry.Rotation2d
import edu.wpi.first.units.Units
import edu.wpi.first.units.measure.Time
import edu.wpi.first.wpilibj.DriverStation
import edu.wpi.first.wpilibj.GenericHID
import edu.wpi.first.wpilibj.Timer
import edu.wpi.first.wpilibj2.command.Command
import frc.robot.input.OI
import frc.robot.subsystems.Drivetrain
import frc.robot.subsystems.Vision
import frc.robot.utils.DashboardMeasure
import frc.robot.utils.asMeters
import frc.robot.utils.asSeconds
import frc.robot.utils.fieldmap.FieldMapConeZone
import frc.robot.utils.sec

/**
 * Hold to reset odometry to the selected alliance corner in the always-blue frame. The long hold
 * also pauses vision fusion until disabled.
 *
 * Slight buzz while arming, firm buzz once fired so the driver knows to release. Requires [OI] only
 * for rumble so holding the button can run alongside driving.
 */
class ResetGyroHold : Command() {
    private val timer = Timer()
    private var fired = false

    /** True when the vision feed is on at press time, so firing also disables it. */
    private var disablesVision = true

    private val longHold: Time by DashboardMeasure(Units.Seconds, 2.0.sec, "ResetGyroHold")
    private val shortHold: Time by DashboardMeasure(Units.Seconds, 0.5.sec, "ResetGyroHold")
    private val firedTime: Time by DashboardMeasure(Units.Seconds, 0.2.sec, "ResetGyroHold")

    init {
        addRequirements(OI)
    }

    override fun initialize() {
        timer.restart()
        fired = false
        disablesVision = Vision.enablePoseEstimation
    }

    val threshold: Time
        get() = if (disablesVision) longHold else shortHold

    override fun execute() {
        if (!fired && timer.hasElapsed(threshold.asSeconds)) {
            fired = true
            val field = FieldMapConeZone
            val pose =
                when (DriverStation.getAlliance().orElse(null)) {
                    DriverStation.Alliance.Blue -> Pose2d.kZero
                    DriverStation.Alliance.Red ->
                        Pose2d(
                            field.fieldLength.asMeters,
                            field.fieldWidth.asMeters,
                            Rotation2d.kPi,
                        )
                    null -> {
                        DriverStation.reportWarning(
                            "Pose reset skipped because alliance is unavailable",
                            false,
                        )
                        return
                    }
                }
            if (disablesVision) Vision.enablePoseEstimation = false
            Drivetrain.resetOdometry(pose)
        }
        OI.driverController.setRumble(
            GenericHID.RumbleType.kBothRumble,
            if (fired) 0.6 else if (disablesVision) 0.15 else 0.0,
        )
    }

    override fun isFinished(): Boolean {
        // Give some extra time for the "finished" vibration
        return timer.hasElapsed(threshold + firedTime)
    }

    override fun end(interrupted: Boolean) {
        OI.driverController.setRumble(GenericHID.RumbleType.kBothRumble, 0.0)
    }
}
