package frc.robot

import com.pathplanner.lib.auto.AutoBuilder
import com.pathplanner.lib.config.RobotConfig
import com.pathplanner.lib.controllers.PPHolonomicDriveController
import com.pathplanner.lib.path.GoalEndState
import com.pathplanner.lib.path.PathConstraints
import com.pathplanner.lib.path.PathPlannerPath
import com.pathplanner.lib.pathfinding.Pathfinding
import com.pathplanner.lib.util.FlippingUtil
import edu.wpi.first.math.geometry.Pose2d
import edu.wpi.first.math.geometry.Rotation2d
import edu.wpi.first.units.Units
import edu.wpi.first.units.measure.AngularAcceleration
import edu.wpi.first.units.measure.AngularVelocity
import edu.wpi.first.units.measure.LinearAcceleration
import edu.wpi.first.units.measure.LinearVelocity
import edu.wpi.first.util.datalog.DoubleArrayLogEntry
import edu.wpi.first.wpilibj.DataLogManager
import edu.wpi.first.wpilibj.DriverStation
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser
import edu.wpi.first.wpilibj2.command.Command
import edu.wpi.first.wpilibj2.command.Commands
import frc.robot.commands.autos.GridPathfinder
import frc.robot.commands.autos.registerTowerAutos
import frc.robot.commands.autos.simpleDriveAuto
import frc.robot.subsystems.Arm
import frc.robot.subsystems.Drivetrain
import frc.robot.subsystems.Elevator
import frc.robot.utils.DashboardMeasure
import frc.robot.utils.DashboardNumber
import frc.robot.utils.NetworkTableDashboard
import frc.robot.utils.asMeters
import frc.robot.utils.controls.PIDConstants
import frc.robot.utils.controls.PathPlannerPID
import frc.robot.utils.convert
import frc.robot.utils.fieldmap.FieldMapConeZone
import frc.robot.utils.metersPerSecond
import frc.robot.utils.metersPerSecondSquared
import frc.robot.utils.radiansPerSecond
import frc.robot.utils.radiansPerSecondSquared
import frc.robot.utils.sec
import kotlin.math.PI

object Autos {
    private val pathPlannerOutputLog by lazy {
        DoubleArrayLogEntry(DataLogManager.getLog(), "Autos/PathPlanner/RequestedChassisSpeeds")
    }
    private var translationKp by DashboardNumber(5.0, "Autos")
    private var rotationKp by DashboardNumber(5.0, "Autos")
    private var autoCommandChooser = SendableChooser<Command>()
    private val idleAuto = Commands.none()
    private val preparedAutos = mutableMapOf<Command, Command>()
    private val preloadStallTimeout by DashboardMeasure(Units.Seconds, 2.sec, "Autos")
    private val preloadIntakePower by DashboardNumber(1.0, "Autos")
    private val homeTimeout by DashboardMeasure(Units.Seconds, 2.sec, "Autos")

    val autonomousCommand: Command
        get() {
            val selected = autoCommandChooser.selected ?: idleAuto
            return preparedAutos.getOrPut(selected) {
                Commands.defer(
                        {
                            Commands.deadline(
                                    Arm.runIntakeUntilPresent(
                                        preloadIntakePower,
                                        preloadStallTimeout,
                                    ),
                                    Elevator.keepStopped(),
                                )
                                .andThen(Elevator.homeIfNeeded().withTimeout(homeTimeout))
                        },
                        setOf(Arm, Elevator),
                    )
                    .andThen(selected)
                    .withName(selected.name)
            }
        }

    internal val gridPathfinder by lazy { GridPathfinder.fromDeploy() }

    fun addAutos() {
        Pathfinding.setPathfinder(gridPathfinder)
        val config = runCatching {
            RobotConfig.fromGUISettings()
        }
            .getOrElse { error ->
                DriverStation.reportError(
                    "Could not load PathPlanner settings: ${error.message}",
                    false,
                )
                null
            }

        autoCommandChooser =
            if (config != null) {
                configurePathPlanner(config)
                registerTowerAutos()
                AutoBuilder.buildAutoChooser()
            } else {
                SendableChooser<Command>().apply { setDefaultOption("None", Commands.none()) }
            }

        autoCommandChooser.addOption("Simple Drive", simpleDriveAuto())
        NetworkTableDashboard.putData("Auto Chooser", autoCommandChooser)
    }

    private fun configurePathPlanner(config: RobotConfig) {
        FlippingUtil.symmetryType = FlippingUtil.FieldSymmetry.kRotational
        FlippingUtil.fieldSizeX = FieldMapConeZone.fieldLength.asMeters
        FlippingUtil.fieldSizeY = FieldMapConeZone.fieldWidth.asMeters
        AutoBuilder.configure(
            { Drivetrain.pose },
            Drivetrain::resetOdometry,
            { Drivetrain.robotVelocity },
            { speeds ->
                pathPlannerOutputLog.append(
                    doubleArrayOf(
                        speeds.vxMetersPerSecond,
                        speeds.vyMetersPerSecond,
                        speeds.omegaRadiansPerSecond,
                    ),
                )
                Drivetrain.driveConsumer(speeds)
            },
            PPHolonomicDriveController(
                PIDConstants(translationKp, 0.0, 0.0).PathPlannerPID,
                PIDConstants(rotationKp, 0.0, 0.0).PathPlannerPID,
            ),
            config,
            { DriverStation.getAlliance().orElse(null) == DriverStation.Alliance.Red },
            Drivetrain,
        )
    }

    @Suppress("unused")
    fun generatePath(
        vararg pose2dWaypoints: Pose2d,
        maxVelocity: LinearVelocity = 3.0.metersPerSecond,
        maxAcceleration: LinearAcceleration = 3.0.metersPerSecondSquared,
        maxAngularVelocity: AngularVelocity = (2 * PI).radiansPerSecond,
        maxAngularAcceleration: AngularAcceleration = (4 * PI).radiansPerSecondSquared,
    ): PathPlannerPath {
        // Create a list of waypoints from poses. Each pose represents one waypoint.
        // The rotation component of the pose should be the direction of travel. Do not use
        // holonomic rotation.
        val waypoints = PathPlannerPath.waypointsFromPoses(pose2dWaypoints.asList())

        val constraints =
            PathConstraints(
                maxVelocity.convert(Units.MetersPerSecond),
                maxAcceleration.convert(Units.MetersPerSecondPerSecond),
                maxAngularVelocity.convert(Units.RadiansPerSecond),
                maxAngularAcceleration.convert(Units.RadiansPerSecondPerSecond),
            ) // The constraints for this path.
        // PathConstraints constraints = PathConstraints.unlimitedConstraints(12.0); // You can also
        // use unlimited constraints, only limited by motor torque and nominal battery voltage

        // Create the path using the waypoints created above
        val path =
            PathPlannerPath(
                waypoints,
                constraints,
                null, // The ideal starting state, this is only relevant for pre-planned paths, so
                // can be null for on-the-fly paths.
                GoalEndState(
                    0.0,
                    Rotation2d.fromDegrees(-90.0),
                ), // Goal end state. You can set a holonomic rotation here. If using a differential
                // drivetrain, the rotation will have no effect.
            )
        // Prevent the path from being flipped if the coordinates are already correct
        path.preventFlipping = true
        return path
    }

    @Suppress("unused")
    // The target is an absolute blue-origin pose. PathPlanner flips authored paths separately.
    fun pathFindToPose(
        pose: Pose2d,
        maxVelocity: LinearVelocity = 1.0.metersPerSecond,
        maxAcceleration: LinearAcceleration = 1.0.metersPerSecondSquared,
        maxAngularVelocity: AngularVelocity = (2 * PI).radiansPerSecond,
        maxAngularAcceleration: AngularAcceleration = (4 * PI).radiansPerSecondSquared,
    ): Command =
        AutoBuilder.pathfindToPose(
            pose,
            PathConstraints(
                maxVelocity.convert(Units.MetersPerSecond),
                maxAcceleration.convert(Units.MetersPerSecondPerSecond),
                maxAngularVelocity.convert(Units.RadiansPerSecond),
                maxAngularAcceleration.convert(Units.RadiansPerSecondPerSecond),
            ),
        ) // The constraints for this path.
}
