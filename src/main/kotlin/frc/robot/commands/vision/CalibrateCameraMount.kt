package frc.robot.commands.vision

import edu.wpi.first.math.MathUtil
import edu.wpi.first.math.geometry.Pose2d
import edu.wpi.first.math.geometry.Translation2d
import edu.wpi.first.math.geometry.Translation3d
import edu.wpi.first.math.kinematics.ChassisSpeeds
import edu.wpi.first.units.Units.Degrees
import edu.wpi.first.units.Units.Inches
import edu.wpi.first.units.Units.Meters
import edu.wpi.first.units.Units.MetersPerSecond
import edu.wpi.first.units.Units.RadiansPerSecond
import edu.wpi.first.units.Units.Seconds
import edu.wpi.first.units.measure.Angle
import edu.wpi.first.units.measure.Distance
import edu.wpi.first.units.measure.LinearVelocity
import edu.wpi.first.units.measure.Time
import edu.wpi.first.wpilibj.Timer
import edu.wpi.first.wpilibj2.command.Command
import frc.robot.subsystems.Drivetrain
import frc.robot.subsystems.Vision
import frc.robot.utils.DashboardMeasure
import frc.robot.utils.DashboardNumber
import frc.robot.utils.NetworkTableDashboard
import frc.robot.utils.asMeters
import frc.robot.utils.asRadians
import frc.robot.utils.asSeconds
import frc.robot.utils.convert
import frc.robot.utils.degrees
import frc.robot.utils.fieldmap.FieldMapConeZone
import frc.robot.utils.inches
import frc.robot.utils.meters
import frc.robot.utils.metersPerSecond
import frc.robot.utils.radiansPerSecond
import frc.robot.utils.sec
import org.photonvision.targeting.PhotonTrackedTarget
import kotlin.math.PI
import kotlin.math.abs
import kotlin.math.cos
import kotlin.math.sin
import kotlin.math.sqrt

private object CameraMountCalibrationTuning {
    // The tag's top edge is 2 inches below the top of an 18-inch tower.
    var tagCenterHeight: Distance by
        DashboardMeasure(
            Meters,
            18.inches - 2.inches - FieldMapConeZone.tagSize / 2.0,
            "CameraCalibration",
        )
    var minimumStartRadius: Distance by DashboardMeasure(Meters, 1.0.meters, "CameraCalibration")
    var orbitAmplitude: Angle by DashboardMeasure(Degrees, 20.degrees, "CameraCalibration")
    var orbitPeriod: Time by DashboardMeasure(Seconds, 7.sec, "CameraCalibration")
    var maxSpeed: LinearVelocity by
        DashboardMeasure(MetersPerSecond, 0.35.metersPerSecond, "CameraCalibration")
    var maxTurnSpeed by
        DashboardMeasure(RadiansPerSecond, 0.8.radiansPerSecond, "CameraCalibration")
    var minimumPairRotation: Angle by DashboardMeasure(Degrees, 20.degrees, "CameraCalibration")
    var maxTagAge: Time by DashboardMeasure(Seconds, 0.25.sec, "CameraCalibration")
    var maxTagAmbiguity by DashboardNumber(0.2, "CameraCalibration")
    var positionGain by DashboardNumber(1.5, "CameraCalibration")
    var turnGain by DashboardNumber(2.0, "CameraCalibration")
}

private class CoordinateStats {
    var count = 0
        private set

    var mean = 0.0
        private set

    private var squaredDeviation = 0.0

    val standardDeviation: Double
        get() = if (count > 1) sqrt(squaredDeviation / (count - 1)) else Double.NaN

    fun add(value: Double) {
        count++
        val delta = value - mean
        mean += delta / count
        squaredDeviation += delta * (value - mean)
    }

    fun clear() {
        count = 0
        mean = 0.0
        squaredDeviation = 0.0
    }
}

private data class MountObservation(val robotPose: Pose2d, val cameraToTagInRobot: Translation3d)

/**
 * Estimates camera X/Y from pairs of robot headings and a stationary tag; estimates Z from the
 * measured tag-center height. The camera's configured mounting rotation is treated as known.
 */
fun calibrateCameraMount(selectedCameraName: () -> String?): Command {
    val timer = Timer()
    val xStats = CoordinateStats()
    val yStats = CoordinateStats()
    val zStats = CoordinateStats()
    var camera: Vision.Camera? = null
    var subscription: Vision.Subscription? = null
    var previousVisionEnabled = false
    var tagId: Int? = null
    var tagFieldPosition: Translation2d? = null
    var orbitStartAngle = 0.0
    var orbitRadius = 0.0
    var lastTagSeenAt = Double.NaN
    var pairReference: MountObservation? = null
    var outputPath = "CameraCalibration"

    fun publish() {
        NetworkTableDashboard.putNumber("$outputPath/PairCount", xStats.count.toDouble())
        NetworkTableDashboard.putNumber("$outputPath/FrameCount", zStats.count.toDouble())
        for ((name, stats) in listOf("X" to xStats, "Y" to yStats, "Z" to zStats)) {
            NetworkTableDashboard.putNumber(
                "$outputPath/${name}MeanInches",
                if (stats.count > 0) stats.mean.meters.convert(Inches) else Double.NaN,
            )
            NetworkTableDashboard.putNumber(
                "$outputPath/${name}StdDevInches",
                stats.standardDeviation.meters.convert(Inches),
            )
        }
    }

    fun recordPair(first: MountObservation, second: MountObservation) {
        val firstAngle = first.robotPose.rotation.radians
        val secondAngle = second.robotPose.rotation.radians
        val c0 = cos(firstAngle)
        val s0 = sin(firstAngle)
        val c1 = cos(secondAngle)
        val s1 = sin(secondAngle)
        val a = c1 - c0
        val b = s1 - s0
        val determinant = a * a + b * b
        if (determinant < 1e-6) return

        val q0 = first.cameraToTagInRobot.toTranslation2d().rotateBy(first.robotPose.rotation)
        val q1 = second.cameraToTagInRobot.toTranslation2d().rotateBy(second.robotPose.rotation)
        val difference = first.robotPose.translation + q0 - second.robotPose.translation - q1
        val cameraX = (a * difference.x + b * difference.y) / determinant
        val cameraY = (-b * difference.x + a * difference.y) / determinant
        if (cameraX.isFinite() && cameraY.isFinite()) {
            xStats.add(cameraX)
            yStats.add(cameraY)
            publish()
        }
    }

    fun onTarget(target: PhotonTrackedTarget, resultTimestamp: Double) {
        val selected = camera ?: return
        if (target.fiducialId !in FieldMapConeZone.towerTagIds) return
        if (target.poseAmbiguity !in 0.0..CameraMountCalibrationTuning.maxTagAmbiguity) return
        if (tagId != null && target.fiducialId != tagId) return
        if (
            Timer.getFPGATimestamp() - resultTimestamp >
                CameraMountCalibrationTuning.maxTagAge.asSeconds
        )
            return
        val pose = Drivetrain.poseAt(resultTimestamp) ?: return
        val cameraToTag = target.bestCameraToTarget.translation
        if (!cameraToTag.x.isFinite() || !cameraToTag.y.isFinite() || !cameraToTag.z.isFinite())
            return
        if (cameraToTag.norm < 0.1) return

        val tagInRobot = cameraToTag.rotateBy(selected.robotToCamera.rotation)
        val observation = MountObservation(pose, tagInRobot)
        if (tagId == null) {
            val robotToTag = selected.robotToCamera.plus(target.bestCameraToTarget)
            val fieldTag =
                pose.translation + robotToTag.translation.toTranslation2d().rotateBy(pose.rotation)
            val fromTag = pose.translation - fieldTag
            val radius = fromTag.norm
            if (radius < CameraMountCalibrationTuning.minimumStartRadius.asMeters) {
                NetworkTableDashboard.putString(
                    "CameraCalibration/Status",
                    "Start farther from the tower",
                )
                return
            }
            tagId = target.fiducialId
            tagFieldPosition = fieldTag
            orbitStartAngle = fromTag.angle.radians
            orbitRadius = radius
            timer.restart()
            NetworkTableDashboard.putNumber("$outputPath/TagId", tagId!!.toDouble())
        }

        lastTagSeenAt = Timer.getFPGATimestamp()
        zStats.add(CameraMountCalibrationTuning.tagCenterHeight.asMeters - tagInRobot.z)
        val first = pairReference
        if (first == null) pairReference = observation
        else if (
            abs(MathUtil.angleModulus(pose.rotation.radians - first.robotPose.rotation.radians)) >=
                CameraMountCalibrationTuning.minimumPairRotation.asRadians
        ) {
            recordPair(first, observation)
            pairReference = observation
        }
        publish()
        NetworkTableDashboard.putString("CameraCalibration/Status", "Collecting tag ${tagId}")
    }

    fun speeds(): ChassisSpeeds {
        val tag = tagFieldPosition ?: return ChassisSpeeds()
        if (
            lastTagSeenAt.isNaN() ||
                Timer.getFPGATimestamp() - lastTagSeenAt >
                    CameraMountCalibrationTuning.maxTagAge.asSeconds
        ) {
            NetworkTableDashboard.putString("CameraCalibration/Status", "Tag lost; stopped")
            return ChassisSpeeds()
        }
        val pose = Drivetrain.pose
        val orbitOffset =
            CameraMountCalibrationTuning.orbitAmplitude.asRadians *
                sin(2.0 * PI * timer.get() / CameraMountCalibrationTuning.orbitPeriod.asSeconds)
        val targetPosition =
            tag +
                Translation2d(
                    orbitRadius * cos(orbitStartAngle + orbitOffset),
                    orbitRadius * sin(orbitStartAngle + orbitOffset),
                )
        val error = targetPosition - pose.translation
        val maxSpeed = CameraMountCalibrationTuning.maxSpeed.convert(MetersPerSecond)
        val maxTurnSpeed = CameraMountCalibrationTuning.maxTurnSpeed.convert(RadiansPerSecond)
        val cameraYaw = camera?.robotToCamera?.rotation?.z ?: return ChassisSpeeds()
        val desiredHeading = (tag - pose.translation).angle.radians - cameraYaw
        return ChassisSpeeds(
            MathUtil.clamp(
                error.x * CameraMountCalibrationTuning.positionGain,
                -maxSpeed,
                maxSpeed,
            ),
            MathUtil.clamp(
                error.y * CameraMountCalibrationTuning.positionGain,
                -maxSpeed,
                maxSpeed,
            ),
            MathUtil.clamp(
                MathUtil.angleModulus(desiredHeading - pose.rotation.radians) *
                    CameraMountCalibrationTuning.turnGain,
                -maxTurnSpeed,
                maxTurnSpeed,
            ),
        )
    }

    return Drivetrain.driveLiveRobotOriented {
            ChassisSpeeds.fromFieldRelativeSpeeds(speeds(), Drivetrain.pose.rotation)
        }
        .beforeStarting({
            xStats.clear()
            yStats.clear()
            zStats.clear()
            tagId = null
            tagFieldPosition = null
            lastTagSeenAt = Double.NaN
            pairReference = null
            camera = Vision.cameras.firstOrNull { it.name == selectedCameraName() }
            outputPath = "CameraCalibration/${camera?.name ?: "Unselected"}"
            publish()
            NetworkTableDashboard.putString(
                "CameraCalibration/Assumption",
                "X/Y/Z use the configured camera mounting rotation",
            )
            if (camera == null) {
                NetworkTableDashboard.putString("CameraCalibration/Status", "No camera selected")
                return@beforeStarting
            }
            previousVisionEnabled = Vision.enablePoseEstimation
            Vision.enablePoseEstimation = false
            NetworkTableDashboard.putString("CameraCalibration/Status", "Waiting for a tower tag")
            subscription = Vision.onResult { result, source ->
                if (source === camera) {
                    for (target in result.targets) onTarget(target, result.timestampSeconds)
                }
            }
        })
        .until { camera == null || !Drivetrain.fieldOrientedAvailable }
        .finallyDo(
            Runnable {
                subscription?.close()
                if (camera != null) Vision.enablePoseEstimation = previousVisionEnabled
                Drivetrain.stop()
                if (camera != null)
                    NetworkTableDashboard.putString("CameraCalibration/Status", "Stopped")
            },
        )
}
