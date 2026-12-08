// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.
package frc.robot

import com.ctre.phoenix6.SignalLogger

import com.pathplanner.lib.auto.AutoBuilder
import com.pathplanner.lib.auto.NamedCommands
import com.pathplanner.lib.commands.PathPlannerAuto
import com.pathplanner.lib.events.EventTrigger
import com.pathplanner.lib.path.GoalEndState
import com.pathplanner.lib.path.PathPlannerPath
import com.pathplanner.lib.path.Waypoint

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser
import edu.wpi.first.wpilibj2.command.Command

import frc.robot.input.OI
import frc.robot.input.driverAndOperatorBindings
import frc.robot.subsystems.Alerts
import frc.robot.subsystems.PowerMonitor
import frc.robot.subsystems.Elevator.*
import frc.robot.subsystems.Vision
import frc.robot.subsystems.Pathfinder
import frc.robot.subsystems.Drivetrain
import frc.robot.subsystems.Intake

/**
 * This class is where the bulk of the robot should be declared. Since Command-based is a
 * "declarative" paradigm, very little robot logic should actually be handled in the [Robot]
 * periodic methods (other than the scheduler calls). Instead, the structure of the robot (including
 * subsystems, commands, and trigger mappings) should be declared here.
 */
class RobotContainer {
    // The robot's subsystems and commands are defined here...
    // private val m_exampleSubsystem = ExampleSubsystem()
    // Replace with CommandPS4Controller or CommandJoystick if needed

    /** The container for the robot. Contains subsystems, OI devices, and commands. */

    private val autoChooser: SendableChooser<Command>

    init {
        
        
        NamedCommands.registerCommand("topLeftTower", 
            Pathfinder.getInstance().pathfindCommandTo(
                Pathfinder.getInstance().keyPoses.get("Top left tower station")
            )
        )

        NamedCommands.registerCommand("centerLeftTower", 
            Pathfinder.getInstance().pathfindCommandTo(
                Pathfinder.getInstance().keyPoses.get("Center left tower station")
            )
        )

        NamedCommands.registerCommand("bottomLeftTower", 
            Pathfinder.getInstance().pathfindCommandTo(
                Pathfinder.getInstance().keyPoses.get("Bottom left tower station")
            )
        )

        NamedCommands.registerCommand("topCenterTower", 
            Pathfinder.getInstance().pathfindCommandTo(
                Pathfinder.getInstance().keyPoses.get("Top center tower station")
            )
        )

        NamedCommands.registerCommand("bottomCenterTower", 
            Pathfinder.getInstance().pathfindCommandTo(
                Pathfinder.getInstance().keyPoses.get("Bottom center tower station")
            )
        )

        NamedCommands.registerCommand("topRightTower", 
            Pathfinder.getInstance().pathfindCommandTo(
                Pathfinder.getInstance().keyPoses.get("Top right tower station")
            )
        )

        NamedCommands.registerCommand("centerRightTower", 
            Pathfinder.getInstance().pathfindCommandTo(
                Pathfinder.getInstance().keyPoses.get("Center right tower station")
            )
        )

        NamedCommands.registerCommand("bottomRightTower", 
            Pathfinder.getInstance().pathfindCommandTo(
                Pathfinder.getInstance().keyPoses.get("Bottom right tower station")
            )
        )

        NamedCommands.registerCommand("raiseElevatorToAutoHeight",
            Elevator.getInstance().moveTo(0.5)
        )

        NamedCommands.registerCommand("outtakeCone",
            Intake.getInstance().rotateAt(-0.1)
        )


        SignalLogger.stop()

        initializeObjects()

        autoChooser = AutoBuilder.buildAutoChooser();

        OI.driverAndOperatorBindings()
        OI.configureBindings()
        SmartDashboard.putData("Available Autos", autoChooser)
    }

    /**
     * By using the names of the subsystems the JVM will initialize these objects, which can
     * sometimes take a while so it is good to do it before match starts
     */
    @Suppress("UnusedExpression")
    private fun initializeObjects() {
        Alerts
        Drivetrain
        Vision
        PowerMonitor
    }

    public fun getAutonomousCommand() : Command {
        return autoChooser.getSelected();
    }
}
