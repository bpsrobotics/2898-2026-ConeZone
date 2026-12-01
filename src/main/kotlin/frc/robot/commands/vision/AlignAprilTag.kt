package frc.robot.commands.vision

import edu.wpi.first.math.geometry.Translation2d
import edu.wpi.first.math.kinematics.ChassisSpeeds
import edu.wpi.first.wpilibj.Timer
import edu.wpi.first.wpilibj2.command.Command
import frc.robot.subsystems.Drivetrain
import frc.robot.subsystems.Vision
import frc.robot.utils.asRadians
import frc.robot.utils.controls.toPID
import frc.robot.utils.degrees
import frc.robot.utils.polarTranslation
import frc.robot.utils.radians
import org.photonvision.targeting.PhotonTrackedTarget
import kotlin.math.absoluteValue
import kotlin.math.cos
import kotlin.math.sign
import kotlin.math.sin

/**
 * Auto-mode aligner that drives robot-oriented speeds to face an AprilTag and hold [yToTag] lateral
 * offset. Built on [Drivetrain.driveLiveRobotOriented].
 */
fun alignAprilTag(apriltagId: Int, yToTag: Double = 0.0): Command {
    val timer = Timer()
    val yPID = Drivetrain.Constants.TRANSLATION_PID.toPID()
    val rotationPID = Drivetrain.Constants.ROTATION_PID.toPID()
    rotationPID.enableContinuousInput(-180.degrees.asRadians, 180.degrees.asRadians)

    var subscription: Vision.Subscription? = null
    var desiredTag: PhotonTrackedTarget? = null
    var timeSinceTagSeen = 0.0
    var trueFrames = 0
    var lastDesiredTag: PhotonTrackedTarget? = null

    fun computeSpeeds(): ChassisSpeeds {
        val tag = desiredTag
        if (tag == null || timer.get() - timeSinceTagSeen > 0.1) {
            return ChassisSpeeds()
        }
        val yawToTag = tag.bestCameraToTarget.rotation.z.radians
        val xDistVector = tag.bestCameraToTarget.x
        val yDistVector = tag.bestCameraToTarget.y
        val robotPos = Translation2d(0.0, -Vision.cameras.first().robotToCamera.y)
        val xVector = polarTranslation(xDistVector, yawToTag)
        val yVector = polarTranslation(yDistVector, yawToTag - 90.degrees)

        val tagPos = robotPos + xVector + yVector

        val speed = yPID.calculate(tagPos.y).coerceIn(-1.0, 1.0)
        var ySpeed = speed * cos(-yawToTag.asRadians).coerceIn(-1.0, 1.0)
        var xSpeed = speed * sin(-yawToTag.asRadians).coerceIn(-1.0, 1.0)

        var rotationSpeed = -rotationPID.calculate(yawToTag.asRadians).coerceIn(-1.0, 1.0)

        val deadzone = 0.02
        if (xSpeed.absoluteValue < deadzone) xSpeed = 0.0 else xSpeed += deadzone * xSpeed.sign
        if (ySpeed.absoluteValue < deadzone) ySpeed = 0.0 else ySpeed += deadzone * ySpeed.sign
        if (rotationSpeed.absoluteValue < deadzone) rotationSpeed = 0.0
        else rotationSpeed += deadzone * rotationSpeed.sign

        return ChassisSpeeds(xSpeed, ySpeed, rotationSpeed)
    }

    return Drivetrain.driveLiveRobotOriented(::computeSpeeds)
        .beforeStarting({
            subscription = Vision.onResult { result, _ ->
                val desiredTagA = result.targets.filter { it.fiducialId == apriltagId }
                if (desiredTagA.isEmpty() || desiredTagA.first().poseAmbiguity > 0.5) {
                    return@onResult
                }
                timeSinceTagSeen = timer.get()
                desiredTag = desiredTagA.first()
            }
            timer.restart()
            yPID.setpoint = yToTag
            rotationPID.setpoint = 180.degrees.asRadians
            yPID.reset()
            rotationPID.reset()
            desiredTag = null
            trueFrames = 0
        })
        .until {
            val aligned =
                desiredTag != null &&
                    yPID.error < 0.02 &&
                    rotationPID.error < 0.02 &&
                    timer.hasElapsed(2.0) &&
                    desiredTag != lastDesiredTag
            if (aligned) trueFrames += 1 else trueFrames = 0
            lastDesiredTag = desiredTag
            trueFrames > 3
        }
        .finallyDo(
            Runnable {
                subscription?.close()
                Drivetrain.stop()
            },
        )
}
