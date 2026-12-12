package frc.robot.input

import edu.wpi.first.wpilibj.DriverStation
import edu.wpi.first.wpilibj2.command.button.Trigger
import edu.wpi.first.units.Units.Centimeters;
import frc.robot.commands.swerve.CardinalAlign
import frc.robot.commands.swerve.ResetGyroHold
import frc.robot.commands.swerve.TeleopDrive
import frc.robot.subsystems.Intake;
import frc.robot.subsystems.Drivetrain
import frc.robot.subsystems.Elevator.Elevator;
import frc.robot.subsystems.Vision

fun OI.driverAndOperatorBindings() {
    // region Drivetrain
    // Hold to zero the gyro, with a firm rumble on fire. Usage while vision is enabled turns off
    // vision pose estimation and has a heavy rumble to signify this.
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
                ),
            ),
        )

    // Lock pose: put the wheels in an X shape to make it harder for other robots to move ours
    driverController.x().debounce(0.2).whileTrue(Drivetrain.run { Drivetrain.lock() })

    // Tower align: hold A to approach the selected tower, orbit with left X, and adjust distance
    // with left Y. The robot keeps facing the tower.

    // Hold angle: use PID to keep the robot at the same angle while right stick is clicked

    /**
     * B and Y: Cone alignment
     * - B alone: my alliance
     * - Y alone: Bunnies
     * - both: opposite alliance
     */
    /*driverController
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
                { 0.5 },
            ),
        )*/

    // Gyro untrustworthy in teleop: DriveManager drops teleop to robot-oriented, so shake the
    // controller left-right-left-right until field-relative driving is back.

    // endregion

    // region Arm

    operatorController.povUp().whileTrue(Intake.getInstance().rotateAt(1.0))
    operatorController.povDown().whileTrue(Intake.getInstance().rotateAt(-1.0))


    // endregion

    // region Elevator

    operatorController.button(7).whileTrue(Elevator.getInstance().moveTo(1.0))
    operatorController
        .button(6)
        .onTrue(Elevator.getInstance().moveBy(Centimeters.of(5.0)))
    operatorController
        .button(4)
        .onTrue(Elevator.getInstance().moveBy(Centimeters.of(-5.0)))
    operatorController.button(8).whileTrue(Elevator.getInstance().moveTo(Elevator.getInstance().getTargetHeight()))
    operatorController.button(9).whileTrue(Elevator.getInstance().moveTo(Elevator.getInstance().getTargetHeight()))

    // endregion
}