package frc.robot.input

import edu.wpi.first.wpilibj.DriverStation
import edu.wpi.first.wpilibj2.command.button.Trigger
import frc.robot.commands.swerve.CardinalAlign
import frc.robot.commands.swerve.HoldAngle
import frc.robot.commands.swerve.ResetGyroHold
import frc.robot.commands.swerve.TeleopDrive
import frc.robot.commands.vision.alignCone
import frc.robot.commands.vision.towerAlign
import frc.robot.subsystems.Arm
import frc.robot.subsystems.ConeFlipper
import frc.robot.subsystems.Drivetrain
import frc.robot.subsystems.Elevator
import frc.robot.subsystems.Vision
import frc.robot.utils.angle
import frc.robot.utils.degrees
import frc.robot.utils.getAlliance
import frc.robot.utils.opposite
import frc.robot.utils.rotation2d
import frc.robot.utils.sec

fun OI.driverAndOperatorBindings() {
    // region Drivetrain
    // Hold to set driver forward to the robot's heading and pause vision fusion.
    resetGyro.whileTrue(ResetGyroHold())

    // Default drive
    Drivetrain.defaultCommand =
        driveManager.alongWith(
            driveManager.defineDriver(
                TeleopDrive(
                    { -translationY },
                    { -translationX },
                    { -turn },
                    { rightTrigger },
                    { driverController.leftStick().asBoolean },
                ),
            ),
        )

    // Lock pose: put the wheels in an X shape to make it harder for other robots to move ours
    driverController.x().debounce(0.2).whileTrue(Drivetrain.run { Drivetrain.lock() })

    // Tower align: hold A to approach the selected tower, orbit with left X, and adjust distance
    // with left Y. The robot keeps facing the tower.
    driverController
        .a()
        .whileTrue(towerAlign({ translationX }, { -translationY }, { rightTrigger }))

    // Hold angle: use PID to keep the robot at the same angle while right stick is clicked
    driverController.rightStick().whileTrue(driveManager.defineDriver(HoldAngle()))

    /**
     * B and Y: Cone alignment
     * - B alone: my alliance
     * - Y alone: Bunnies
     * - both: opposite alliance
     */
    driverController
        .b()
        .or(driverController.y())
        .whileTrue(
            alignCone(
                {
                    if (!driverController.y().asBoolean) {
                        if (driverController.b().asBoolean)
                            Vision.ConePipeline.forAlliance(getAlliance())
                        else Vision.ConePipeline.WHITE
                    } else Vision.ConePipeline.forAlliance(getAlliance().opposite())
                },
                { slowFactor },
            ),
        )

    // Gyro untrustworthy in teleop: DriveManager drops teleop to robot-oriented, so shake the
    // controller left-right-left-right until field-relative driving is back.
    Trigger { DriverStation.isTeleop() && Drivetrain.enabled && !Drivetrain.fieldOrientedAvailable }
        .onTrue(alternatingRumble().withTimeout(2.0.sec))

    // Cardinal align uses the same driver perspective as the translation stick.
    Trigger { driverController.hid.pov != -1 }
        .whileTrue(
            driveManager.defineDriver(
                CardinalAlign {
                    (driverForward + (-driverController.hid.pov).degrees.rotation2d).angle
                },
            ),
        )

    // endregion Drivetrain

    // region Arm

    operatorController.povUp().whileTrue(Arm.runIntake(1.0))
    operatorController.povDown().whileTrue(Arm.runIntake(-1.0))
    operatorController.button(5).whileTrue(Arm.runIntakeUntilPresent(1.0))
    operatorController.button(3).whileTrue(Arm.runIntake(-1.0).withTimeout(0.5))

    // endregion

    // region Elevator

    operatorController.button(8).whileTrue(Elevator.goToMaxHeight())
    operatorController
        .button(6)
        .onTrue(Elevator.adjustTowerHeight { Elevator.Constants.OPERATOR_STEP })
    operatorController
        .button(4)
        .onTrue(Elevator.adjustTowerHeight { -Elevator.Constants.OPERATOR_STEP })
    operatorController.button(7).whileTrue(Elevator.goToTowerHeight())
    operatorController.button(9).whileTrue(Elevator.goToIntakeHeight())
    operatorController
        .button(11)
        .onTrue(Elevator.adjustIntakeHeight { -Elevator.Constants.OPERATOR_STEP / 2.0 })
    operatorController
        .button(12)
        .onTrue(Elevator.adjustIntakeHeight { Elevator.Constants.OPERATOR_STEP / 2.0 })

    // endregion

    // region ConeFlipper

    operatorController.button(10).whileTrue(ConeFlipper.extend())

    // endregion
}
