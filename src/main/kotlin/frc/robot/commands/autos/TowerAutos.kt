package frc.robot.commands.autos

import com.pathplanner.lib.auto.NamedCommands
import com.pathplanner.lib.pathfinding.Pathfinding
import edu.wpi.first.math.MathUtil
import edu.wpi.first.math.Pair
import edu.wpi.first.math.geometry.Pose2d
import edu.wpi.first.math.geometry.Rotation2d
import edu.wpi.first.math.geometry.Translation2d
import edu.wpi.first.math.kinematics.ChassisSpeeds
import edu.wpi.first.units.Units
import edu.wpi.first.units.measure.Distance
import edu.wpi.first.util.datalog.StringLogEntry
import edu.wpi.first.wpilibj.DataLogManager
import edu.wpi.first.wpilibj.DriverStation
import edu.wpi.first.wpilibj2.command.Command
import edu.wpi.first.wpilibj2.command.Commands
import frc.robot.Autos
import frc.robot.subsystems.Arm
import frc.robot.subsystems.Drivetrain
import frc.robot.subsystems.Elevator
import frc.robot.utils.DashboardMeasure
import frc.robot.utils.DashboardNumber
import frc.robot.utils.NetworkTableDashboard
import frc.robot.utils.asMeters
import frc.robot.utils.controls.toPID
import frc.robot.utils.convert
import frc.robot.utils.degrees
import frc.robot.utils.feet
import frc.robot.utils.fieldmap.FieldMapConeZone
import frc.robot.utils.inches
import frc.robot.utils.meters
import frc.robot.utils.metersPerSecond
import frc.robot.utils.metersPerSecondSquared
import frc.robot.utils.radiansPerSecond
import frc.robot.utils.radiansPerSecondSquared
import frc.robot.utils.sec
import kotlin.math.PI
import kotlin.math.abs

private object TowerAutoTuning {
    var height: Distance by
        DashboardMeasure(
            Units.Meters,
            Elevator.Constants.MIN_HEIGHT +
                (Elevator.Constants.MAX_HEIGHT - Elevator.Constants.MIN_HEIGHT) / 2.0,
            "Autos/Tower",
        )
    var standoff by DashboardMeasure(Units.Meters, 0.9.meters, "Autos/Tower")
    var centerlineClearance by DashboardMeasure(Units.Meters, 0.63.meters, "Autos/Tower")
    // Measured with the robot positioned by hand for the Center Left drop.
    var centerLeftDropStandoff by DashboardMeasure(Units.Meters, 0.6813.meters, "Autos/Tower")
    var centerLeftDropLateralOffset by DashboardMeasure(Units.Meters, 0.0416.meters, "Autos/Tower")
    var centerLeftDropHeadingOffset by DashboardMeasure(Units.Degrees, 1.19.degrees, "Autos/Tower")
    var centerLeftDropHeight by DashboardMeasure(Units.Meters, 1.325.meters, "Autos/Tower")
    var lateralOffset by DashboardMeasure(Units.Meters, 0.inches, "Autos/Tower")
    var positionTolerance by DashboardMeasure(Units.Meters, 1.inches, "Autos/Tower")
    var headingTolerance by DashboardMeasure(Units.Degrees, 3.degrees, "Autos/Tower")
    var straightTravelDistance by DashboardMeasure(Units.Meters, 1.feet, "Autos/Tower")
    var stagingSettleTime by DashboardMeasure(Units.Seconds, 0.15.sec, "Autos/Tower")
    var finalApproachSpeed by
        DashboardMeasure(Units.MetersPerSecond, 0.25.metersPerSecond, "Autos/Tower")
    var finalApproachTimeout by DashboardMeasure(Units.Seconds, 3.sec, "Autos/Tower")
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
    var outtakeDuration by DashboardMeasure(Units.Seconds, 0.5.sec, "Autos/Tower")
    var outtakePower by DashboardNumber(-1.0, "Autos/Tower")
}

private val towerAutoLog by lazy {
    StringLogEntry(DataLogManager.getLog(), "Autos/Tower/Events")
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
    NamedCommands.registerCommand(
        "raiseElevatorToAutoHeight",
        Commands.defer(
            {
                val height = Elevator.clampToValidHeight(TowerAutoTuning.height)
                Elevator.homeIfNeeded()
                    .withTimeout(TowerAutoTuning.homeTimeout)
                    .andThen(
                        Elevator.moveTo(height).withTimeout(TowerAutoTuning.raiseTimeout),
                    )
            },
            setOf(Elevator),
        ),
    )
    NamedCommands.registerCommand(
        "outtakeCone",
        Commands.defer(
            {
                Arm.runIntake(TowerAutoTuning.outtakePower)
                    .withTimeout(TowerAutoTuning.outtakeDuration)
            },
            setOf(Arm),
        ),
    )
}

private fun scoreAtTower(tagId: Int): Command {
    val alliance = DriverStation.getAlliance().orElse(null)
    val start = Drivetrain.fieldPose
    val field = FieldMapConeZone
    if (alliance == null) return skipTowerAuto("Driver Station alliance is unavailable")
    if (!Drivetrain.fieldOrientedAvailable)
        return skipTowerAuto("drivetrain or gyro is unavailable")
    if (start == null)
        return skipTowerAuto("no field pose from AprilTags or odometry initialization")

    val blue = alliance == DriverStation.Alliance.Blue
    val side = if (blue) -1.0 else 1.0
    val centerline = field.centerlineX
    val clearance = TowerAutoTuning.centerlineClearance.asMeters
    val limit = centerline + side * clearance
    val tower = field.towerCentersByTag.getValue(tagId)
    val homeSide = (tower.x - centerline) * side
    if (homeSide < 0.0) return skipTowerAuto("selected tower is on the opposing alliance's side")
    if ((start.x - limit) * side < 0.0)
        return skipTowerAuto("starting pose is outside the allowed area")

    val inward =
        when (tagId) {
            1 -> Translation2d(1.0, 0.0)
            5 -> Translation2d(-1.0, 0.0)
            3 -> Translation2d(3.0 * side, -1.0)
            7 -> Translation2d(3.0 * side, 1.0)
            2,
            4 -> Translation2d(0.0, -1.0)
            else -> Translation2d(0.0, 1.0)
        }
    val approach = tower + inward * (TowerAutoTuning.standoff.asMeters / inward.norm)
    val heading = (tower - approach).angle
    val left = heading + Rotation2d.kCCW_90deg
    val dropLateralOffset = Translation2d(TowerAutoTuning.lateralOffset.asMeters, left)
    val goal =
        if (tagId == 1) {
            // The measured drop point is within the navgrid's inflated tower obstacle.
            val drop = tower + inward * (TowerAutoTuning.centerLeftDropStandoff.asMeters / inward.norm)
            val lateral = Translation2d(TowerAutoTuning.centerLeftDropLateralOffset.asMeters, left)
            val yaw = Rotation2d(TowerAutoTuning.centerLeftDropHeadingOffset)
            Pose2d(drop + lateral + dropLateralOffset, heading + yaw)
        } else {
            Pose2d(approach + dropLateralOffset, heading)
        }
    val straightDistance = TowerAutoTuning.straightTravelDistance.asMeters
    val forward = Translation2d(1.0, goal.rotation)
    val stagingPose = Pose2d(goal.translation - forward * straightDistance, goal.rotation)
    towerAutoLog.append("Tower tag $tagId, alliance $alliance, start $start, staging $stagingPose, goal $goal")
    if ((goal.x - limit) * side < 0.0 || (stagingPose.x - limit) * side < 0.0) {
        return skipTowerAuto("the scoring approach is too close to the centerline")
    }

    // Block the opposing half for this pathfind. These tower poses already use field coordinates.
    val farEdge = if (blue) field.fieldLength.asMeters else 0.0
    val forbiddenArea =
        Pair(Translation2d(limit, 0.0), Translation2d(farEdge, field.fieldWidth.asMeters))
    val height =
        Elevator.clampToValidHeight(
            if (tagId == 1) TowerAutoTuning.centerLeftDropHeight else TowerAutoTuning.height,
        )
    val canDrive = {
        Drivetrain.fieldOrientedAvailable &&
            Drivetrain.fieldPose?.let { (it.x - centerline) * side > 0.0 } == true
    }
    val positionTolerance = TowerAutoTuning.positionTolerance.asMeters
    val stagingTolerance = positionTolerance / 2.0
    fun isAt(target: Pose2d, tolerance: Double = positionTolerance): Boolean =
        canDrive() &&
            Drivetrain.pose.translation.getDistance(target.translation) <=
                tolerance &&
            abs(Drivetrain.pose.rotation.minus(target.rotation).degrees) <=
                TowerAutoTuning.headingTolerance.convert(Units.Degrees)

    // PathfindingCommand exits without driving when initialized inside this radius.
    val pathfindingMinimumDistance = 0.5.meters
    val nearStaging = {
        canDrive() &&
            Drivetrain.pose.translation.getDistance(stagingPose.translation) <=
                pathfindingMinimumDistance.asMeters
    }
    val path =
        if (nearStaging()) {
            Commands.none()
        } else {
            Autos.pathFindToPose(
                    stagingPose,
                    TowerAutoTuning.maxVelocity,
                    TowerAutoTuning.maxAcceleration,
                    TowerAutoTuning.maxAngularVelocity,
                    TowerAutoTuning.maxAngularAcceleration,
                )
                .until { !canDrive() }
                .withTimeout(TowerAutoTuning.driveTimeout)
                .beforeStarting({
                    val status = "Driving to tower tag $tagId using grid pathfinding"
                    NetworkTableDashboard.putString("Autos/Tower/Status", status)
                    towerAutoLog.append(status)
                    Pathfinding.setDynamicObstacles(
                        listOf(forbiddenArea),
                        Drivetrain.pose.translation,
                    )
                })
                .finallyDo(
                    Runnable {
                        Drivetrain.stop()
                        Pathfinding.setDynamicObstacles(emptyList(), Drivetrain.pose.translation)
                    },
                )
        }

    val finalDistancePID = Drivetrain.Constants.TRANSLATION_PID.toPID()
    val finalHeadingPID =
        Drivetrain.Constants.ROTATION_PID.toPID().apply {
            enableContinuousInput(-PI, PI)
        }
    val atStaging = { isAt(stagingPose, stagingTolerance) && Elevator.isAtPosition(height) }
    val readyToScore = { isAt(goal) && Elevator.isAtPosition(height) }
    val alignAtStaging =
        Drivetrain.driveLive {
                val pose = Drivetrain.pose
                val delta = stagingPose.translation - pose.translation
                val distance = delta.norm
                val speed =
                    if (distance <= stagingTolerance) 0.0
                    else
                        finalDistancePID
                            .calculate(-distance)
                            .coerceIn(
                                0.0,
                                TowerAutoTuning.finalApproachSpeed.convert(Units.MetersPerSecond),
                            )
                val velocity = Translation2d(speed, delta.angle)
                val headingError =
                    MathUtil.angleModulus(stagingPose.rotation.radians - pose.rotation.radians)
                val turnLimit = TowerAutoTuning.maxAngularVelocity.convert(Units.RadiansPerSecond)
                val omega =
                    if (
                        abs(headingError) <= TowerAutoTuning.headingTolerance.convert(Units.Radians)
                    )
                        0.0
                    else
                        finalHeadingPID
                            .calculate(pose.rotation.radians, stagingPose.rotation.radians)
                            .coerceIn(-turnLimit, turnLimit)
                ChassisSpeeds(velocity.x, velocity.y, omega)
            }
            .until { atStaging() || !nearStaging() }
            .withTimeout(TowerAutoTuning.finalApproachTimeout + TowerAutoTuning.raiseTimeout)
            .beforeStarting({
                finalDistancePID.reset()
                finalHeadingPID.reset()
                reportTowerStatus("Aligning in front of tower and waiting for scoring height")
            })
            .finallyDo(Runnable(Drivetrain::stop))
            .onlyIf { nearStaging() && !atStaging() }

    // Once lined up, command only motion along the bumper gap's axis.
    fun straightDrive(target: () -> Pose2d, reversing: Boolean, status: String): Command {
        val distanceAlongAxis = { -Drivetrain.pose.relativeTo(target()).x }
        val canContinue = {
            val error = Drivetrain.pose.relativeTo(target())
            canDrive() &&
                Elevator.isAtPosition(height) &&
                abs(error.y) <= positionTolerance &&
                abs(error.rotation.degrees) <= TowerAutoTuning.headingTolerance.convert(Units.Degrees)
        }
        val reachedTarget = {
            val remaining = distanceAlongAxis() * (if (reversing) -1 else 1)
            remaining <= stagingTolerance
        }

        return Drivetrain.driveLive {
                val maxSpeed = TowerAutoTuning.finalApproachSpeed.convert(Units.MetersPerSecond)
                val speed =
                    when {
                        !canContinue() || reachedTarget() -> 0.0
                        reversing ->
                            finalDistancePID.calculate(-distanceAlongAxis()).coerceIn(-maxSpeed, 0.0)
                        else ->
                            finalDistancePID.calculate(-distanceAlongAxis()).coerceIn(0.0, maxSpeed)
                    }
                ChassisSpeeds(forward.x * speed, forward.y * speed, 0.0)
            }
            .until { reachedTarget() || !canContinue() }
            .withTimeout(TowerAutoTuning.finalApproachTimeout)
            .beforeStarting({
                finalDistancePID.reset()
                reportTowerStatus(status)
            })
            .finallyDo(Runnable(Drivetrain::stop))
    }

    val finalApproach =
        Commands.waitTime(TowerAutoTuning.stagingSettleTime)
            .andThen(
                straightDrive({ goal }, false, "Driving straight into bumper gap").onlyIf(atStaging),
            )
    var scored = false
    var retreatTarget = stagingPose
    val retreat =
        straightDrive({ retreatTarget }, true, "Backing away from tower")
            .beforeStarting({
                retreatTarget =
                    Pose2d(Drivetrain.pose.translation - forward * straightDistance, goal.rotation)
            })
    val outtake =
        Arm.runIntake(TowerAutoTuning.outtakePower)
            .until { !readyToScore() }
            .withTimeout(TowerAutoTuning.outtakeDuration)
            .beforeStarting({ reportTowerStatus("Outtaking at tower") })
            .andThen(
                Commands.runOnce({
                    scored = readyToScore()
                    if (!scored) reportTowerStatus("Outtake stopped: scoring pose or height lost")
                }),
                retreat.onlyIf { scored },
            )
    val reportFailure =
        Commands.runOnce({
            val pose = Drivetrain.pose
            val lift = Elevator.getPos()?.asMeters
            val error = goal.relativeTo(pose)
            reportTowerStatus(
                "Scoring skipped: pose ready=${isAt(goal)}, elevator ready=${Elevator.isAtPosition(height)}; " +
                    "robot-relative pose error=$error; elevator=$lift m, target=${height.asMeters} m",
            )
        })
    val elevator =
        Elevator.homeIfNeeded()
            .withTimeout(TowerAutoTuning.homeTimeout)
            .andThen(Elevator.holdHeight { height })
    val driveAndScore =
        path.andThen(
            alignAtStaging,
            finalApproach,
            Commands.either(outtake, reportFailure, readyToScore),
        )

    // Tower scoring is the terminal action in these autos. Keep the elevator requirement until
    // autonomous ends so its default command cannot lower it while the robot is at the tower.
    val endOfAuto = Commands.waitUntil { !DriverStation.isAutonomousEnabled() }
    return Commands.deadline(driveAndScore, elevator)
        .andThen(
            Commands.either(
                Commands.deadline(endOfAuto, Elevator.holdHeight { height }),
                Commands.waitUntil { !DriverStation.isAutonomousEnabled() },
                { scored },
            ),
        )
}

private fun reportTowerStatus(status: String) {
    towerAutoLog.append(status)
    NetworkTableDashboard.putString("Autos/Tower/Status", status)
}

private fun skipTowerAuto(reason: String): Command =
    Commands.runOnce({
        val status = "Tower auto skipped: $reason"
        reportTowerStatus(status)
        DriverStation.reportWarning(status, false)
    })
