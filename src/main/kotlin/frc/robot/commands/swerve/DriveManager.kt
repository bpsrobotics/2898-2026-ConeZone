package frc.robot.commands.swerve

import edu.wpi.first.math.MathUtil
import edu.wpi.first.math.kinematics.ChassisSpeeds
import edu.wpi.first.units.Units
import edu.wpi.first.units.measure.AngularVelocity
import edu.wpi.first.units.measure.LinearVelocity
import edu.wpi.first.wpilibj2.command.Command
import frc.robot.subsystems.Drivetrain
import frc.robot.utils.DashboardMeasure
import frc.robot.utils.DashboardString
import frc.robot.utils.asRadians
import frc.robot.utils.controls.toPID
import frc.robot.utils.degrees
import frc.robot.utils.metersPerSecond
import frc.robot.utils.radiansPerSecond
import kotlin.math.PI
import kotlin.math.abs
import kotlin.math.hypot

private object HeadingHoldTuning {
    var minTranslation by
        DashboardMeasure(Units.MetersPerSecond, 0.10.metersPerSecond, "DriveManager/HeadingHold")
    var turnDeadband by
        DashboardMeasure(Units.RadiansPerSecond, 0.02.radiansPerSecond, "DriveManager/HeadingHold")
    var tolerance by DashboardMeasure(Units.Degrees, 1.0.degrees, "DriveManager/HeadingHold")
    var maxCorrection by
        DashboardMeasure(Units.RadiansPerSecond, 0.5.radiansPerSecond, "DriveManager/HeadingHold")
}

class DriveManager() : Command() {
    interface DriveRequest {
        val vx: LinearVelocity?
        val vy: LinearVelocity?
        val omega: AngularVelocity?
        val doLock: Boolean?
        val isEnabled: Boolean
        val priority: Int
        /**
         * Whether this request's speeds stay meaningful robot-oriented when the gyro is
         * untrustworthy. Only teleop driving opts in; field-frame vision aligners go quiet instead.
         */
        val allowRobotOrientedFallback: Boolean
            get() = false
    }

    abstract class DriveRequestBase : Command(), DriveRequest {
        override var vx: LinearVelocity? = null
        override var vy: LinearVelocity? = null
        override var omega: AngularVelocity? = null
        override var doLock: Boolean? = null
        override var isEnabled: Boolean = false

        override fun initialize() {
            isEnabled = true
        }

        override fun end(interrupted: Boolean) {
            isEnabled = false
        }

        /** Runs this driver in its own DriveManager. */
        fun solitarily(): Command = alongWith(DriveManager(listOf(this)))
    }

    constructor(initRequests: List<DriveRequest>) : this() {
        requests.addAll(initRequests)
    }

    init {
        addRequirements(Drivetrain)
    }

    var requestsDebug by DashboardString("", "DriveManager")
    var requestsEnabledDebug by DashboardString("", "DriveManager")

    private val requests = mutableListOf<DriveRequest>()
    private val headingPID =
        Drivetrain.Constants.ROTATION_PID.toPID().apply { enableContinuousInput(-PI, PI) }
    private var heldHeading: Double? = null
    private var correctingHeading = false

    override fun initialize() {
        resetHeadingHold()
    }

    private fun resetHeadingHold() {
        heldHeading = null
        correctingHeading = false
        headingPID.reset()
    }

    private fun applyHeadingHold(speeds: ChassisSpeeds, rotationRequest: DriveRequest?) {
        val yaw = Drivetrain.rawYaw?.asRadians
        if (
            rotationRequest?.priority != DriverPriority.BASE_TELEOP.ordinal ||
                yaw == null ||
                abs(speeds.omegaRadiansPerSecond) >
                    HeadingHoldTuning.turnDeadband.`in`(Units.RadiansPerSecond) ||
                hypot(speeds.vxMetersPerSecond, speeds.vyMetersPerSecond) <
                    HeadingHoldTuning.minTranslation.`in`(Units.MetersPerSecond)
        ) {
            resetHeadingHold()
            return
        }

        val target = heldHeading ?: yaw.also { heldHeading = it }
        val error = abs(MathUtil.angleModulus(target - yaw))
        val tolerance = HeadingHoldTuning.tolerance.asRadians
        // Use a wider threshold to resume correcting after settling.
        correctingHeading = error > if (correctingHeading) tolerance else 2.0 * tolerance
        speeds.omegaRadiansPerSecond =
            if (correctingHeading) {
                val limit = HeadingHoldTuning.maxCorrection.`in`(Units.RadiansPerSecond)
                headingPID.calculate(yaw, target).coerceIn(-limit, limit)
            } else {
                headingPID.reset()
                0.0
            }
    }

    fun <T : DriveRequest> defineDriver(rq: T): T {
        requests.add(rq)
        return rq
    }

    override fun execute() {
        requestsDebug = requests.map { it.priority }.joinToString()
        requestsEnabledDebug = requests.filter { it.isEnabled }.map { it.priority }.joinToString()

        val doLock =
            requests
                .filter { it.doLock != null && it.isEnabled }
                .maxByOrNull { it.priority }
                ?.doLock ?: false
        if (doLock) {
            resetHeadingHold()
            Drivetrain.lock()
            return
        }

        if (Drivetrain.fieldOrientedAvailable) {
            val vx =
                requests.filter { it.vx != null && it.isEnabled }.maxByOrNull { it.priority }?.vx
                    ?: 0.0.metersPerSecond
            val vy =
                requests.filter { it.vy != null && it.isEnabled }.maxByOrNull { it.priority }?.vy
                    ?: 0.0.metersPerSecond
            val rotationRequest =
                requests.filter { it.omega != null && it.isEnabled }.maxByOrNull { it.priority }
            val speeds = ChassisSpeeds(vx, vy, rotationRequest?.omega ?: 0.0.radiansPerSecond)
            applyHeadingHold(speeds, rotationRequest)
            Drivetrain.driveFieldOriented(speeds)
            return
        }

        // Gyro untrustworthy: field-frame requests (vision aligners) are disabled outright. Only
        // teleop falls back to robot-oriented so the driver keeps a drivable robot.
        resetHeadingHold()
        val vx =
            requests
                .filter { it.vx != null && it.isEnabled && it.allowRobotOrientedFallback }
                .maxByOrNull { it.priority }
                ?.vx
        val vy =
            requests
                .filter { it.vy != null && it.isEnabled && it.allowRobotOrientedFallback }
                .maxByOrNull { it.priority }
                ?.vy
        val omega =
            requests
                .filter { it.omega != null && it.isEnabled && it.allowRobotOrientedFallback }
                .maxByOrNull { it.priority }
                ?.omega
        if (vx == null && vy == null && omega == null) {
            Drivetrain.stop()
            return
        }
        Drivetrain.driveRobotOriented(
            ChassisSpeeds(
                vx ?: 0.0.metersPerSecond,
                vy ?: 0.0.metersPerSecond,
                omega ?: 0.0.radiansPerSecond,
            ),
        )
    }
}
