package frc.robot.commands.vision

import com.pathplanner.lib.auto.AutoBuilder
import edu.wpi.first.units.Units
import edu.wpi.first.wpilibj.DriverStation
import edu.wpi.first.wpilibj2.command.Command
import edu.wpi.first.wpilibj2.command.Commands
import frc.robot.Autos
import frc.robot.commands.autos.TowerAutoTuning
import frc.robot.commands.autos.alignAtTowerStaging
import frc.robot.subsystems.Drivetrain
import frc.robot.utils.DashboardMeasure
import frc.robot.utils.asMeters
import frc.robot.utils.convert
import frc.robot.utils.fieldmap.FieldMapConeZone
import frc.robot.utils.meters
import kotlin.math.abs

private val towerHeadingPreferenceRange by DashboardMeasure(Units.Meters, 1.25.meters, "Drive")

internal fun driveToNearestTower(driverOverride: () -> Boolean): Command =
    Commands.defer(
        {
            val pose = Drivetrain.fieldPose
            if (pose == null || !AutoBuilder.isConfigured()) return@defer Commands.none()
            val canDrive = {
                DriverStation.isTeleopEnabled() &&
                    !driverOverride() &&
                    Drivetrain.fieldOrientedAvailable &&
                    Drivetrain.fieldPose != null
            }
            if (!canDrive()) return@defer Commands.none()

            val target =
                FieldMapConeZone.selectTowerStagingPose(
                    pose,
                    maxOf(TowerAutoTuning.standoff, TowerAutoTuning.minimumPathfindingStandoff) +
                        TowerAutoTuning.straightTravelDistance,
                    towerHeadingPreferenceRange,
                    Autos.gridPathfinder::isOpen,
                ) ?: return@defer Commands.none()

            val tolerance = TowerAutoTuning.positionTolerance.asMeters
            val distance = { Drivetrain.pose.translation.getDistance(target.translation) }
            val nearTarget = { canDrive() && distance() <= 0.5.meters.asMeters }
            val atTarget = {
                distance() <= tolerance &&
                    abs(Drivetrain.pose.rotation.minus(target.rotation).degrees) <=
                        TowerAutoTuning.headingTolerance.convert(Units.Degrees)
            }
            Autos.pathFindToPose(
                    target,
                    TowerAutoTuning.teleopMaxVelocity,
                    TowerAutoTuning.maxAcceleration,
                    TowerAutoTuning.maxAngularVelocity,
                    TowerAutoTuning.maxAngularAcceleration,
                )
                .withTimeout(TowerAutoTuning.driveTimeout)
                .onlyIf { !nearTarget() }
                .andThen(
                    alignAtTowerStaging(
                        target,
                        nearTarget,
                        atTarget,
                        tolerance,
                        TowerAutoTuning.finalApproachTimeout,
                    ),
                )
                .until { !canDrive() }
                .finallyDo(Runnable(Drivetrain::stop))
        },
        setOf(Drivetrain),
    )
