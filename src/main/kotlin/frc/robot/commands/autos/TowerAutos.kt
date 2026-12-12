package frc.robot.commands.autos

import com.pathplanner.lib.auto.NamedCommands
import com.pathplanner.lib.pathfinding.Pathfinding
import edu.wpi.first.math.Pair
import edu.wpi.first.math.geometry.Pose2d
import edu.wpi.first.math.geometry.Translation2d
import edu.wpi.first.math.kinematics.ChassisSpeeds
import edu.wpi.first.units.Units
import edu.wpi.first.wpilibj.DriverStation
import edu.wpi.first.wpilibj2.command.Command
import edu.wpi.first.wpilibj2.command.Commands
import frc.robot.Autos
import frc.robot.subsystems.Arm
import frc.robot.subsystems.Drivetrain
import frc.robot.subsystems.Elevator
import frc.robot.utils.DashboardMeasure
import frc.robot.utils.DashboardNumber
import frc.robot.utils.asMeters
import frc.robot.utils.convert
import frc.robot.utils.degrees
import frc.robot.utils.fieldmap.FieldMapConeZone
import frc.robot.utils.meters
import frc.robot.utils.metersPerSecond
import frc.robot.utils.metersPerSecondSquared
import frc.robot.utils.radiansPerSecond
import frc.robot.utils.radiansPerSecondSquared
import frc.robot.utils.sec
import kotlin.math.abs

private object TowerAutoTuning {
    var height by
        DashboardMeasure(
            Units.Meters,
            Elevator.Constants.MIN_HEIGHT +
                (Elevator.Constants.MAX_HEIGHT - Elevator.Constants.MIN_HEIGHT) / 2.0,
            "Autos/Tower",
        )
    var standoff by DashboardMeasure(Units.Meters, 0.9.meters, "Autos/Tower")
    var centerlineClearance by DashboardMeasure(Units.Meters, 0.63.meters, "Autos/Tower")
    var positionTolerance by DashboardMeasure(Units.Meters, 0.20.meters, "Autos/Tower")
    var headingTolerance by DashboardMeasure(Units.Degrees, 12.degrees, "Autos/Tower")
    var maxVelocity by DashboardMeasure(Units.MetersPerSecond, 2.metersPerSecond, "Autos/Tower")
    var maxAcceleration by
        DashboardMeasure(Units.MetersPerSecondPerSecond, 1.metersPerSecondSquared, "Autos/Tower")
    var maxAngularVelocity by
        DashboardMeasure(Units.RadiansPerSecond, 2.radiansPerSecond, "Autos/Tower")
    var maxAngularAcceleration by
        DashboardMeasure(
            Units.RadiansPerSecondPerSecond,
            3.radiansPerSecondSquared,
            "Autos/Tower",
        )
    var homeTimeout by DashboardMeasure(Units.Seconds, 2.sec, "Autos/Tower")
    var raiseTimeout by DashboardMeasure(Units.Seconds, 2.sec, "Autos/Tower")
    var driveTimeout by DashboardMeasure(Units.Seconds, 8.sec, "Autos/Tower")
    var outtakeTimeout by DashboardMeasure(Units.Seconds, 1.sec, "Autos/Tower")
    var outtakePower by DashboardNumber(-0.1, "Autos/Tower")
}

internal fun registerTowerAutos() {
    val stationNames =
        mapOf(
            "centerLeftTower" to 1,
            "topLeftTower" to 2,
            "topCenterTower" to 3,
            "topRightTower" to 4,
            "centerRightTower" to 5,
            "bottomRightTower" to 6,
            "bottomCenterTower" to 7,
            "bottomLeftTower" to 8,
        )
    for ((name, tagId) in stationNames) {
        NamedCommands.registerCommand(
            name,
            Commands.defer({ scoreAtTower(tagId) }, setOf(Drivetrain, Elevator, Arm)),
        )
    }
}

private fun scoreAtTower(tagId: Int): Command {
    val alliance = DriverStation.getAlliance().orElse(null)
    val start = Drivetrain.fieldPose
    val field = FieldMapConeZone
    if (alliance == null || start == null || !Drivetrain.fieldOrientedAvailable) {
        return skipTowerAuto("alliance, field pose, and a healthy drivetrain are required")
    }

    val blue = alliance == DriverStation.Alliance.Blue
    val side = if (blue) -1.0 else 1.0
    val centerline = field.centerlineX
    val clearance = TowerAutoTuning.centerlineClearance.asMeters
    val limit = centerline + side * clearance
    val tower = field.towerCentersByTag.getValue(tagId)
    val homeSide = (tower.x - centerline) * side
    if (homeSide < 0.0 || (start.x - limit) * side < 0.0) {
        return skipTowerAuto("tower or current pose is outside the alliance's autonomous area")
    }

    val inward =
        when (tagId) {
            1 -> Translation2d(1.0, 0.0)
            5 -> Translation2d(-1.0, 0.0)
            3 -> Translation2d(3.0 * side, -1.0)
            7 -> Translation2d(3.0 * side, 1.0)
            2, 4 -> Translation2d(0.0, -1.0)
            else -> Translation2d(0.0, 1.0)
        }
    val approach = tower + inward * (TowerAutoTuning.standoff.asMeters / inward.norm)
    val goal = Pose2d(approach, (tower - approach).angle)
    if ((goal.x - limit) * side < 0.0) {
        return skipTowerAuto("the scoring approach is too close to the centerline")
    }

    // Block the opposing half for this pathfind. These tower poses already use field coordinates.
    val farEdge = if (blue) field.fieldLength.asMeters else 0.0
    val forbiddenArea =
        Pair(Translation2d(limit, 0.0), Translation2d(farEdge, field.fieldWidth.asMeters))
    val height = Elevator.clampToValidHeight(TowerAutoTuning.height)
    val canDrive = {
        Drivetrain.fieldOrientedAvailable &&
            Drivetrain.fieldPose?.let { (it.x - centerline) * side > 0.0 } == true
    }
    val atGoal = {
        canDrive() &&
            Drivetrain.pose.translation.getDistance(goal.translation) <=
                TowerAutoTuning.positionTolerance.asMeters &&
            abs(Drivetrain.pose.rotation.minus(goal.rotation).degrees) <=
                TowerAutoTuning.headingTolerance.convert(Units.Degrees)
    }
    val path =
        Autos.pathFindToPose(
            goal,
            TowerAutoTuning.maxVelocity,
            TowerAutoTuning.maxAcceleration,
            TowerAutoTuning.maxAngularVelocity,
            TowerAutoTuning.maxAngularAcceleration,
        )
            .until { !canDrive() }
            .withTimeout(TowerAutoTuning.driveTimeout)
            .beforeStarting(
                Runnable {
                    Pathfinding.setDynamicObstacles(
                        listOf(forbiddenArea),
                        Drivetrain.pose.translation,
                    )
                },
            )
            .finallyDo(
                Runnable {
                    Drivetrain.drive(ChassisSpeeds())
                    Pathfinding.setDynamicObstacles(emptyList(), Drivetrain.pose.translation)
                },
            )

    val score =
        Commands.waitUntil { Elevator.isAtPosition(height) }
            .withTimeout(TowerAutoTuning.raiseTimeout)
            .andThen(
                path.andThen(
                    Arm.runIntakeUntilGone(TowerAutoTuning.outtakePower)
                        .withTimeout(TowerAutoTuning.outtakeTimeout)
                        .onlyIf { atGoal() && Elevator.isAtPosition(height) },
                )
                    .onlyIf { canDrive() && Elevator.isAtPosition(height) },
            )

    return Elevator.homeIfNeeded()
        .withTimeout(TowerAutoTuning.homeTimeout)
        .andThen(Commands.deadline(score, Elevator.holdHeight { height }))
        .beforeStarting(Runnable { Drivetrain.drive(ChassisSpeeds()) })
}

private fun skipTowerAuto(reason: String): Command =
    Commands.runOnce({ DriverStation.reportWarning("Tower auto skipped: $reason", false) })
