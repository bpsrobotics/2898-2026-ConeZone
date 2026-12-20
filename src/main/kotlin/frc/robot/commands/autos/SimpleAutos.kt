package frc.robot.commands.autos

import edu.wpi.first.math.kinematics.ChassisSpeeds
import edu.wpi.first.wpilibj2.command.Command
import frc.robot.subsystems.Drivetrain
import frc.robot.utils.metersPerSecond
import frc.robot.utils.radiansPerSecond
import frc.robot.utils.sec

/** Placeholder auto: drives forward at 1 m/s for 2 seconds. */
fun simpleDriveAuto(): Command =
    Drivetrain.driveLiveRobotOriented {
            ChassisSpeeds(1.0.metersPerSecond, 0.0.metersPerSecond, 0.0.radiansPerSecond)
        }
        .withTimeout(2.0.sec)
        .finallyDo(Runnable(Drivetrain::stop))
