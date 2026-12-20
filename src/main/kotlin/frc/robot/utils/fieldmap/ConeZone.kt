package frc.robot.utils.fieldmap

import edu.wpi.first.math.geometry.Pose2d
import edu.wpi.first.math.geometry.Rotation2d
import edu.wpi.first.math.geometry.Translation2d
import edu.wpi.first.units.measure.Distance
import frc.robot.utils.asMeters
import frc.robot.utils.feet
import frc.robot.utils.inches
import frc.robot.utils.meters
import kotlin.math.abs

/**
 * Field map for BunnyBots 2026: Cone Zone.
 *
 * Derived from the official "BB26 Cone Zone Field Drawings v1.0" (Team 1540). All positions use the
 * WPILib field frame shared with `conezone.json`: origin at the blue-end wall on the B-side corner,
 * +X toward the red end, +Y toward the D side, in meters.
 */
object FieldMapConeZone {
    val fieldLength: Distance = 54.feet + 8.75.inches
    val fieldWidth: Distance = 26.feet + 4.inches

    /** Physical size of the AprilTags on the field (6.5" black square, 36h11 family). */
    val tagSize: Distance = 6.5.inches

    /** Half of the 15" tower footprint, i.e. the distance from a tag to the tower center. */
    val towerHalfWidth: Distance = 7.5.inches

    /** Tag IDs on the tower stations (full-size robot scoring locations). */
    val towerTagIds = 1..8

    /** Tag IDs on the inside walls of the minibot arena. */
    val arenaTagIds = 9..12

    /**
     * Center of each tower station, keyed by its AprilTag ID. Sheet 3 dimensions the tag faces. The
     * stations on the end walls and in the corners are centered 7.5 in farther from midfield.
     */
    val towerCentersByTag: Map<Int, Translation2d> =
        mapOf(
                1 to Translation2d((-288.0).inches, 0.0.inches),
                2 to Translation2d((-180.0).inches, 140.0.inches),
                3 to Translation2d(0.0.inches, 140.0.inches),
                4 to Translation2d(180.0.inches, 140.0.inches),
                5 to Translation2d(288.0.inches, 0.0.inches),
                6 to Translation2d(180.0.inches, (-140.0).inches),
                7 to Translation2d(0.0.inches, (-140.0).inches),
                8 to Translation2d((-180.0).inches, (-140.0).inches),
            )
            .mapValues { (_, fromCenter) ->
                fromCenter + Translation2d(fieldLength.asMeters / 2.0, fieldWidth.asMeters / 2.0)
            }

    /**
     * The 15"x15" footprint of a tower station, centered on [center].
     *
     * @return the (min corner, max corner) of the footprint.
     */
    fun towerFootprint(center: Translation2d): Pair<Translation2d, Translation2d> {
        val half = 15.0.inches.asMeters / 2.0
        val offset = Translation2d(half, half)
        return Pair(center - offset, center + offset)
    }

    /**
     * Outer boundary of the 10ft x 8ft minibot arena, centered on the field, as (min corner, max
     * corner).
     */
    val minibotArena: Pair<Translation2d, Translation2d> =
        Pair(
            Translation2d(
                (fieldLength.asMeters - 120.0.inches.asMeters) / 2.0,
                (fieldWidth.asMeters - 96.0.inches.asMeters) / 2.0,
            ),
            Translation2d(
                (fieldLength.asMeters + 120.0.inches.asMeters) / 2.0,
                (fieldWidth.asMeters + 96.0.inches.asMeters) / 2.0,
            ),
        )

    /** X of the field centerline (robots may not fully cross it in auto). */
    val centerlineX: Double = fieldLength.asMeters / 2.0

    /** X of the blue starting line (blue robots start between it and the centerline). */
    val blueStartingLineX: Double = centerlineX - 180.0.inches.asMeters

    /** X of the red starting line (red robots start between it and the centerline). */
    val redStartingLineX: Double = centerlineX + 180.0.inches.asMeters

    fun towerDropPose(tagId: Int, standoff: Distance): Pose2d {
        val tower = towerCentersByTag.getValue(tagId)
        val inward =
            when (tagId) {
                1 -> Translation2d(1.0, 0.0)
                5 -> Translation2d(-1.0, 0.0)
                2,
                3,
                4 -> Translation2d(0.0, -1.0)
                else -> Translation2d(0.0, 1.0)
            }
        val approach = tower + inward * (standoff.asMeters / inward.norm)
        return Pose2d(approach, (tower - approach).angle)
    }

    fun towerStagingPose(goal: Pose2d, distance: Distance): Pose2d =
        Pose2d(goal.translation - Translation2d(distance.asMeters, goal.rotation), goal.rotation)

    internal fun selectTowerStagingPose(
        robot: Pose2d,
        distanceFromTower: Distance,
        headingPreferenceRange: Distance,
        isOpen: (Translation2d) -> Boolean,
    ): Pose2d? {
        val tower = nearestTower(robot.translation)
        val closest =
            (0 until 4)
                .map { step ->
                    val outward = Rotation2d.fromDegrees(step * 90.0)
                    Pose2d(
                        tower + Translation2d(distanceFromTower.asMeters, outward),
                        outward + Rotation2d.kPi,
                    )
                }
                .filter { stagingFootprintFits(it) && isOpen(it.translation) }
                .sortedBy { it.translation.getDistance(robot.translation) }
                .take(3)
        // Distance breaks heading ties because the candidates are already sorted by distance.
        return closest
            .filter {
                it.translation.getDistance(robot.translation) <= headingPreferenceRange.asMeters
            }
            .minByOrNull { abs(it.rotation.minus(robot.rotation).radians) } ?: closest.firstOrNull()
    }

    private fun stagingFootprintFits(pose: Pose2d): Boolean {
        // Use a conservative axis-aligned envelope for the rotated bumper footprint.
        val halfBumperWidth = 0.864.meters / 2.0
        val extent = halfBumperWidth.asMeters * (abs(pose.rotation.cos) + abs(pose.rotation.sin))
        val low = pose.translation - Translation2d(extent, extent)
        val high = pose.translation + Translation2d(extent, extent)
        if (
            low.x <= 0 ||
                low.y <= 0 ||
                high.x >= fieldLength.asMeters ||
                high.y >= fieldWidth.asMeters
        )
            return false

        fun overlaps(min: Translation2d, max: Translation2d): Boolean =
            high.x >= min.x && low.x <= max.x && high.y >= min.y && low.y <= max.y

        val (arenaMin, arenaMax) = minibotArena
        val panelThickness = 0.125.inches.asMeters
        val polycarbonate = Translation2d(panelThickness, panelThickness)
        return !overlaps(arenaMin - polycarbonate, arenaMax + polycarbonate) &&
            towerCentersByTag.values.none { center ->
                val (min, max) = towerFootprint(center)
                overlaps(min, max)
            }
    }

    /** Returns the center of the tower station nearest to [pos]. */
    fun nearestTower(pos: Translation2d): Translation2d = pos.nearest(towerCentersByTag.values)
}
