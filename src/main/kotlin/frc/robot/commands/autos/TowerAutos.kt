package frc.robot.commands.autos

import com.pathplanner.lib.auto.NamedCommands
import com.pathplanner.lib.pathfinding.Pathfinding
import edu.wpi.first.math.MathUtil
import edu.wpi.first.math.Pair
import edu.wpi.first.math.filter.Debouncer
import edu.wpi.first.math.geometry.Pose2d
import edu.wpi.first.math.geometry.Translation2d
import edu.wpi.first.math.kinematics.ChassisSpeeds
import edu.wpi.first.units.Units
import edu.wpi.first.units.measure.Time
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
import frc.robot.utils.asSeconds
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

internal object TowerAutoTuning {
    var standoff by DashboardMeasure(Units.Meters, 22.inches, "Autos/Tower")
    val minimumPathfindingStandoff = 0.9.meters
    var centerlineClearance by DashboardMeasure(Units.Meters, 0.63.meters, "Autos/Tower")
    var positionTolerance by DashboardMeasure(Units.Meters, 1.5.inches, "Autos/Tower")
    var headingTolerance by DashboardMeasure(Units.Degrees, 4.degrees, "Autos/Tower")
    var elevatorTolerance by DashboardMeasure(Units.Meters, 1.25.inches, "Autos/Tower")
    var straightDriveHeadingLimit by DashboardMeasure(Units.Degrees, 6.degrees, "Autos/Tower")
    var straightDriveTurnSpeed by
        DashboardMeasure(Units.RadiansPerSecond, 0.35.radiansPerSecond, "Autos/Tower")
    var straightTravelDistance by DashboardMeasure(Units.Meters, 1.feet, "Autos/Tower")
    var stagingSettleTime by DashboardMeasure(Units.Seconds, 0.15.sec, "Autos/Tower")
    var finalApproachSpeed by
        DashboardMeasure(Units.MetersPerSecond, 0.25.metersPerSecond, "Autos/Tower")
    var straightDriveLateralSpeed by
        DashboardMeasure(Units.MetersPerSecond, 0.10.metersPerSecond, "Autos/Tower")
    var approachStallSpeed by
        DashboardMeasure(Units.MetersPerSecond, 0.025.metersPerSecond, "Autos/Tower")
    var approachStallTime by DashboardMeasure(Units.Seconds, 0.25.sec, "Autos/Tower")
    var finalApproachTimeout by DashboardMeasure(Units.Seconds, 3.sec, "Autos/Tower")
    var teleopMaxVelocity by
        DashboardMeasure(Units.MetersPerSecond, 2.metersPerSecond, "Autos/Tower")
    var maxVelocity by DashboardMeasure(Units.MetersPerSecond, 2.metersPerSecond, "Autos/Tower")
    var maxAcceleration by
        DashboardMeasure(Units.MetersPerSecondPerSecond, 2.metersPerSecondSquared, "Autos/Tower")
    var maxAngularVelocity by
        DashboardMeasure(Units.RadiansPerSecond, 2.radiansPerSecond, "Autos/Tower")
    var maxAngularAcceleration by
        DashboardMeasure(
            Units.RadiansPerSecondPerSecond,
            3.radiansPerSecondSquared,
            "Autos/Tower",
        )
    var driveTimeout by DashboardMeasure(Units.Seconds, 8.sec, "Autos/Tower")
    var outtakeDuration by DashboardMeasure(Units.Seconds, 2.sec, "Autos/Tower")
    var outtakePower by DashboardNumber(-1.0, "Autos/Tower")
}

private val towerAutoLog by lazy {
    StringLogEntry(DataLogManager.getLog(), "Autos/Tower/Events")
}

internal fun registerTowerAutos() {
    // Left and right are as viewed from behind the alliance's driver stations.
    val stations =
        mapOf(
            "leftTower" to (2 to 6),
            "centerTower" to (1 to 5),
            "rightTower" to (8 to 4),
        )
    for ((name, tags) in stations) {
        val (blueTag, redTag) = tags
        NamedCommands.registerCommand(
            name,
            Commands.waitUntil { Drivetrain.fieldPose != null && Drivetrain.fieldOrientedAvailable }
                .beforeStarting({
                    if (Drivetrain.fieldPose == null || !Drivetrain.fieldOrientedAvailable) {
                        reportTowerStatus("Waiting for a field pose and trustworthy gyro")
                    }
                })
                .andThen(
                    Commands.defer(
                        {
                            when (val alliance = DriverStation.getAlliance().orElse(null)) {
                                DriverStation.Alliance.Blue -> scoreAtTower(blueTag, alliance)
                                DriverStation.Alliance.Red -> scoreAtTower(redTag, alliance)
                                null -> skipTowerAuto("Driver Station alliance is unavailable")
                            }
                        },
                        setOf(Drivetrain, Elevator, Arm),
                    ),
                ),
        )
    }
    NamedCommands.registerCommand(
        "raiseElevatorToAutoHeight",
        Commands.defer(
            { Elevator.moveTo(Elevator.towerHeight) },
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

private fun scoreAtTower(tagId: Int, alliance: DriverStation.Alliance): Command {
    val start = Drivetrain.fieldPose
    val field = FieldMapConeZone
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

    val goal = field.towerDropPose(tagId, TowerAutoTuning.standoff)
    val straightDistance = TowerAutoTuning.straightTravelDistance
    val forward = Translation2d(1.0, goal.rotation)
    val left = Translation2d(-forward.y, forward.x)
    // Keep the planner’s endpoint outside the inflated tower obstacle.
    val pathfindingStandoff =
        maxOf(TowerAutoTuning.standoff, TowerAutoTuning.minimumPathfindingStandoff)
    val stagingPose =
        field.towerStagingPose(field.towerDropPose(tagId, pathfindingStandoff), straightDistance)
    towerAutoLog.append(
        "Tower tag $tagId, alliance $alliance, start $start, staging $stagingPose, goal $goal",
    )
    if ((goal.x - limit) * side < 0.0 || (stagingPose.x - limit) * side < 0.0) {
        return skipTowerAuto("the scoring approach is too close to the centerline")
    }

    // Block the opposing half for this pathfind. These tower poses already use field coordinates.
    val farEdge = if (blue) field.fieldLength.asMeters else 0.0
    val forbiddenArea =
        Pair(Translation2d(limit, 0.0), Translation2d(farEdge, field.fieldWidth.asMeters))
    val height = Elevator.towerHeight
    val canDrive = {
        Drivetrain.fieldOrientedAvailable &&
            Drivetrain.fieldPose?.let { (it.x - centerline) * side > 0.0 } == true
    }
    val positionTolerance = TowerAutoTuning.positionTolerance.asMeters
    val stagingTolerance = positionTolerance / 2.0
    fun isAt(target: Pose2d, tolerance: Double = positionTolerance): Boolean =
        canDrive() &&
            Drivetrain.pose.translation.getDistance(target.translation) <= tolerance &&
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
    val elevatorReady = { Elevator.isWithinPosition(height, TowerAutoTuning.elevatorTolerance) }
    val stagingSettled = Debouncer(TowerAutoTuning.stagingSettleTime.asSeconds)
    var readyToApproach = false
    val alignAtStaging =
        alignAtTowerStaging(
                stagingPose,
                nearStaging,
                {
                    readyToApproach =
                        stagingSettled.calculate(
                            isAt(stagingPose, stagingTolerance) && elevatorReady(),
                        )
                    readyToApproach
                },
                stagingTolerance,
            )
            .beforeStarting({ stagingSettled.calculate(false) })

    var approachStalled = false
    fun straightDrive(target: Pose2d, reversing: Boolean, status: String): Command {
        val headingPID =
            Drivetrain.Constants.ROTATION_PID.toPID().apply { enableContinuousInput(-PI, PI) }
        val lateralPID = Drivetrain.Constants.TRANSLATION_PID.toPID()
        val stallDebouncer = Debouncer(TowerAutoTuning.approachStallTime.asSeconds)
        val distanceAlongAxis = { -Drivetrain.pose.relativeTo(target).x }
        val canContinue = {
            val error = Drivetrain.pose.relativeTo(target)
            canDrive() &&
                abs(error.y) <= positionTolerance &&
                abs(error.rotation.degrees) <=
                    TowerAutoTuning.straightDriveHeadingLimit.convert(Units.Degrees)
        }
        val reachedTarget = {
            val remaining = distanceAlongAxis() * (if (reversing) -1 else 1)
            remaining <= stagingTolerance
        }

        val finished = {
            reachedTarget() &&
                abs(Drivetrain.pose.relativeTo(target).y) <= stagingTolerance &&
                abs(Drivetrain.pose.rotation.minus(goal.rotation).degrees) <=
                    TowerAutoTuning.headingTolerance.convert(Units.Degrees)
        }

        return Drivetrain.driveLive {
                if (!canContinue()) return@driveLive ChassisSpeeds()
                val turnLimit =
                    TowerAutoTuning.straightDriveTurnSpeed.convert(Units.RadiansPerSecond)
                val omega =
                    headingPID
                        .calculate(Drivetrain.pose.rotation.radians, goal.rotation.radians)
                        .coerceIn(-turnLimit, turnLimit)
                val maxSpeed = TowerAutoTuning.finalApproachSpeed.convert(Units.MetersPerSecond)
                val speed =
                    when {
                        reachedTarget() -> 0.0
                        reversing ->
                            finalDistancePID
                                .calculate(-distanceAlongAxis())
                                .coerceIn(-maxSpeed, 0.0)
                        else ->
                            finalDistancePID.calculate(-distanceAlongAxis()).coerceIn(0.0, maxSpeed)
                    }
                val lateralLimit =
                    TowerAutoTuning.straightDriveLateralSpeed.convert(Units.MetersPerSecond)
                val lateralSpeed =
                    lateralPID
                        .calculate(Drivetrain.pose.relativeTo(target).y)
                        .coerceIn(-lateralLimit, lateralLimit)
                if (!reversing) {
                    val stallSpeed =
                        TowerAutoTuning.approachStallSpeed.convert(Units.MetersPerSecond)
                    val velocity = Drivetrain.robotVelocity
                    approachStalled =
                        stallDebouncer.calculate(
                            speed > stallSpeed &&
                                kotlin.math.hypot(
                                    velocity.vxMetersPerSecond,
                                    velocity.vyMetersPerSecond,
                                ) <= stallSpeed,
                        )
                    if (approachStalled) {
                        reportTowerStatus("Forward approach stalled; proceeding to scoring check")
                        return@driveLive ChassisSpeeds()
                    }
                }
                val translation = forward * speed + left * lateralSpeed
                ChassisSpeeds(translation.x, translation.y, omega)
            }
            .until { finished() || !canContinue() || (!reversing && approachStalled) }
            .beforeStarting({
                finalDistancePID.reset()
                headingPID.reset()
                lateralPID.reset()
                stallDebouncer.calculate(false)
                reportTowerStatus(status)
            })
            .finallyDo(Runnable(Drivetrain::stop))
    }

    val finalApproach =
        straightDrive(goal, false, "Driving straight into bumper gap")
            .onlyIf { readyToApproach }
            .beforeStarting({ approachStalled = false })
    val outtake =
        Arm.runIntake(TowerAutoTuning.outtakePower)
            .withTimeout(TowerAutoTuning.outtakeDuration)
            .beforeStarting({ reportTowerStatus("Outtaking at tower") })
    var backedAway = false
    val retreat =
        Commands.defer(
            {
                val retreatTarget =
                    Pose2d(
                        Drivetrain.pose.translation - forward * straightDistance.asMeters,
                        goal.rotation,
                    )
                straightDrive(retreatTarget, true, "Backing away from tower")
                    .andThen(
                        Commands.runOnce({
                            backedAway = isAt(retreatTarget)
                            if (!backedAway) reportTowerStatus("Retreat incomplete; keeping elevator raised")
                        }),
                    )
            },
            setOf(Drivetrain),
        )
    val scoreAndRetreat =
        outtake.andThen(
            retreat,
            Commands.waitUntil { !DriverStation.isAutonomousEnabled() }.onlyIf { !backedAway },
        )
    val reportFailure =
        Commands.runOnce({
            val pose = Drivetrain.pose
            val lift = Elevator.getPos()?.asMeters
            val error = goal.relativeTo(pose)
            reportTowerStatus(
                "Scoring skipped: pose ready=${isAt(goal)}, elevator ready=${elevatorReady()}; " +
                    "robot-relative pose error=$error; elevator=$lift m, target=${height.asMeters} m",
            )
        })
    val driveAndScore =
        path.andThen(
            alignAtStaging,
            finalApproach,
            Commands.either(scoreAndRetreat, reportFailure) {
                canDrive() && elevatorReady() && (isAt(goal) || approachStalled)
            },
        )

    return Commands.deadline(driveAndScore, Elevator.holdHeight { height })
        .andThen(
            Elevator.goToBottom()
                .beforeStarting({ reportTowerStatus("Lowering elevator") })
                .onlyIf { backedAway },
            Elevator.keepStopped()
                .until { !DriverStation.isAutonomousEnabled() }
                .onlyIf { !backedAway },
        )
}

internal fun alignAtTowerStaging(
    stagingPose: Pose2d,
    nearStaging: () -> Boolean,
    atStaging: () -> Boolean,
    stagingTolerance: Double,
    timeout: Time? = null,
): Command {
    val finalDistancePID = Drivetrain.Constants.TRANSLATION_PID.toPID()
    val finalHeadingPID =
        Drivetrain.Constants.ROTATION_PID.toPID().apply {
            enableContinuousInput(-PI, PI)
        }
    val alignment =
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
            .beforeStarting({
                finalDistancePID.reset()
                finalHeadingPID.reset()
                reportTowerStatus("Aligning at tower staging pose")
            })
            .finallyDo(Runnable(Drivetrain::stop))
    return (if (timeout == null) alignment else alignment.withTimeout(timeout)).onlyIf {
        nearStaging() && !atStaging()
    }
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
