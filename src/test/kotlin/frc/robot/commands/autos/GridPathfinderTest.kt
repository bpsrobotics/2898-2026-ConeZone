package frc.robot.commands.autos

import com.pathplanner.lib.commands.PathfindingCommand
import com.pathplanner.lib.config.PIDConstants
import com.pathplanner.lib.config.RobotConfig
import com.pathplanner.lib.controllers.PPHolonomicDriveController
import com.pathplanner.lib.path.GoalEndState
import com.pathplanner.lib.path.PathConstraints
import com.pathplanner.lib.path.PathPlannerPath
import com.pathplanner.lib.pathfinding.LocalADStar
import com.pathplanner.lib.pathfinding.Pathfinder
import com.pathplanner.lib.pathfinding.Pathfinding
import com.pathplanner.lib.trajectory.PathPlannerTrajectory
import edu.wpi.first.apriltag.AprilTagFieldLayout
import edu.wpi.first.hal.HAL
import edu.wpi.first.math.Pair
import edu.wpi.first.math.geometry.Pose2d
import edu.wpi.first.math.geometry.Rotation2d
import edu.wpi.first.math.geometry.Translation2d
import edu.wpi.first.math.kinematics.ChassisSpeeds
import frc.robot.utils.asMeters
import frc.robot.utils.feet
import frc.robot.utils.fieldmap.FieldMapConeZone
import java.io.File
import java.lang.management.ManagementFactory
import java.nio.file.Path
import java.util.PriorityQueue
import java.util.concurrent.locks.LockSupport
import kotlin.math.abs
import kotlin.random.Random
import org.junit.jupiter.api.Assertions.*
import org.junit.jupiter.api.BeforeAll
import org.junit.jupiter.api.Test
import org.junit.jupiter.api.io.TempDir

class GridPathfinderTest {
    private val constraints = PathConstraints(2.0, 1.0, 2.0, 3.0)
    private val endState = GoalEndState(0.0, Rotation2d.kPi)

    @Test
    fun agreesWithDijkstraOnSeededRandomGrids() {
        val random = Random(2898)
        repeat(1_200) {
            val width = random.nextInt(2, 27)
            val height = random.nextInt(2, 25)
            val size = width * height
            val search = GridSearch(width, height)
            val blocked = BooleanArray(size) { random.nextDouble() < 0.30 }
            repeat(4) {
                val start = random.nextInt(size)
                val goal = random.nextInt(size)
                val expected = dijkstra(start, goal, width, height, blocked)
                val count = search.find(start, goal, blocked)
                if (expected == Int.MAX_VALUE) {
                    assertEquals(0, count)
                } else {
                    assertTrue(count > 0)
                    assertEquals(start, search.route[0])
                    assertEquals(goal, search.route[count - 1])
                    var actual = 0
                    for (i in 1 until count) {
                        val edge = stepCost(search.route[i - 1], search.route[i], width, blocked)
                        assertTrue(edge < Int.MAX_VALUE, "Invalid step in route")
                        actual += edge
                    }
                    assertEquals(expected, actual)
                }
            }
        }
    }

    @Test
    fun handlesEndpointsNarrowRoutesAndDiagonalCorners() {
        val search = GridSearch(3, 3)
        assertEquals(1, search.find(0, 0, BooleanArray(9)))
        assertEquals(3, search.find(0, 8, BooleanArray(9)))
        assertEquals(0, search.find(0, 8, BooleanArray(9) { it == 1 || it == 3 }))
        assertEquals(0, search.find(0, 8, BooleanArray(9) { it == 8 }))
        val corridor = BooleanArray(9) { it !in setOf(0, 1, 2, 5, 8) }
        assertEquals(5, search.find(0, 8, corridor))
        val line = GridSearch(1, 512)
        assertEquals(512, line.find(0, 511, BooleanArray(512)))
        assertEquals(512, line.find(511, 0, BooleanArray(512)))
    }

    @Test
    fun usesExactEndpointsAndRejectsInvalidOnes() {
        val grid = NavigationGrid(8, 8, 1.0, BooleanArray(64) { it == 0 })
        val planner = GridPathfinder(grid)
        val start = Translation2d(1.12, 1.49)
        val end = Translation2d(1.85, 1.75)
        val path = assertNotNullPath(request(planner, start, end))
        assertEquals(start, path.waypoints.first().anchor())
        assertEquals(end, path.waypoints.last().anchor())
        assertEquals(endState.rotation(), path.goalEndState.rotation())
        assertTrue(path.preventFlipping)
        assertFalse(planner.isNewPathAvailable)
        assertNull(request(planner, start, start))
        assertNull(request(planner, start, Translation2d(0.5, 0.5)))
        assertNull(request(planner, start, Translation2d(-0.01, 1.0)))
        assertNull(request(planner, start, Translation2d(8.0, 1.0)))
        assertNull(request(planner, start, Translation2d(Double.NaN, 1.0)))
        assertNull(request(planner, Translation2d(0.5, 0.5), end))
    }

    @Test
    fun replansAroundObstaclesAndClearsStaleResults() {
        val grid = NavigationGrid(12, 10, 0.3, BooleanArray(120))
        val planner = GridPathfinder(grid)
        val start = Translation2d(0.42, 1.52)
        val end = Translation2d(3.12, 1.52)
        val normal = assertNotNullPath(request(planner, start, end))
        assertEquals(2, normal.waypoints.size)
        val wall = Pair(Translation2d(1.51, 0.0), Translation2d(1.51, 2.18))
        planner.setDynamicObstacles(listOf(wall), start)
        val detour = assertNotNullPath(awaitPath(planner))
        assertTrue(detour.waypoints.size > 2)
        assertClear(detour, grid) { it % grid.width == 5 && it / grid.width <= 7 }

        val fullWall = Pair(Translation2d(1.51, 0.0), Translation2d(1.51, 3.0))
        planner.setDynamicObstacles(listOf(fullWall), start)
        assertNull(awaitPath(planner))
        planner.setDynamicObstacles(emptyList(), start)
        repeat(100) { planner.setGoalPosition(Translation2d(2.5, 0.6 + it * 0.01)) }
        planner.setGoalPosition(end)
        assertEquals(end, assertNotNullPath(awaitPath(planner)).waypoints.last().anchor())
    }

    @Test
    fun verifiesTowerRoutesAndGeneratedTrajectories() {
        val grid = deployGrid()
        val planner = GridPathfinder(grid)
        val config = RobotConfig.fromGUISettings()
        val field = FieldMapConeZone
        for (side in listOf(-1, 1)) {
            val limit = field.centerlineX + side * 0.63
            val farEdge = if (side < 0) field.fieldLength.asMeters else 0.0
            val boundaryColumn = grid.coordinate(limit)
            val forbidden =
                Pair(Translation2d(limit, 0.0), Translation2d(farEdge, field.fieldWidth.asMeters))
            val starts =
                listOf(
                    Translation2d(field.centerlineX + 4.0 * side, 1.5),
                    Translation2d(field.centerlineX + 4.0 * side, 4.05),
                    Translation2d(field.centerlineX + 4.0 * side, 6.5),
                )
            for ((tag, tower) in field.towerCentersByTag) {
                if ((tower.x - field.centerlineX) * side < 0) continue
                val inward =
                    when (tag) {
                        1 -> Translation2d(1.0, 0.0)
                        5 -> Translation2d(-1.0, 0.0)
                        3 -> Translation2d(3.0 * side, -1.0)
                        7 -> Translation2d(3.0 * side, 1.0)
                        2,
                        4 -> Translation2d(0.0, -1.0)
                        else -> Translation2d(0.0, 1.0)
                    }
                val outward = inward / inward.norm
                val heading = (-outward).angle
                val drop =
                    if (tag == 1) {
                        tower + outward * 0.6813 +
                            Translation2d(0.0416, heading + Rotation2d.kCCW_90deg)
                    } else {
                        tower + outward * 0.9
                    }
                val dropHeading = if (tag == 1) heading + Rotation2d.fromDegrees(1.19) else heading
                val end = drop - Translation2d(1.feet.asMeters, dropHeading)
                for (start in starts) {
                    planner.setDynamicObstacles(listOf(forbidden), start)
                    val path =
                        assertNotNullPath(
                            request(planner, start, end),
                            "side=$side tag=$tag start=$start",
                        )
                    val isForbidden: (Int) -> Boolean = {
                        if (side < 0) it % grid.width >= boundaryColumn
                        else it % grid.width <= boundaryColumn
                    }
                    assertClear(path, grid, isForbidden)
                    val trajectory =
                        PathPlannerTrajectory(path, ChassisSpeeds(), (tower - end).angle, config)
                    val seconds = trajectory.totalTimeSeconds
                    assertTrue(seconds.isFinite() && seconds > 0, "Invalid trajectory for tag $tag")
                    for (step in 0..250) {
                        val point = trajectory.sample(seconds * step / 250.0).pose.translation
                        assertOpen(grid, point, isForbidden)
                    }
                }
            }
        }
    }

    @Test
    fun towerTagsSitOnTheMappedTowerFaces() {
        val field = FieldMapConeZone
        val layout = AprilTagFieldLayout(Path.of("src/main/deploy/conezone.json"))
        assertEquals(field.fieldLength.asMeters, layout.fieldLength, 1e-6)
        assertEquals(field.fieldWidth.asMeters, layout.fieldWidth, 1e-6)
        for ((id, tower) in field.towerCentersByTag) {
            val tag = layout.getTagPose(id).orElseThrow().toPose2d()
            val expected = tower + Translation2d(field.towerHalfWidth.asMeters, tag.rotation)
            assertEquals(0.0, expected.getDistance(tag.translation), 1e-6, "Tag $id face")
        }
    }

    @Test
    fun pathPlannerCommandsChassisMotionForTheRecordedStart() {
        val grid = deployGrid()
        val planner = GridPathfinder(grid)
        Pathfinding.setPathfinder(planner)
        val start = Pose2d(3.72, 4.05, Rotation2d.fromDegrees(-175.28))
        val goal = Pose2d(2.116025, 4.0132, Rotation2d.kPi)
        val farEdge = FieldMapConeZone.fieldLength.asMeters
        val limit = FieldMapConeZone.centerlineX - 0.63
        val restriction =
            Pair(
                Translation2d(limit, 0.0),
                Translation2d(farEdge, FieldMapConeZone.fieldWidth.asMeters),
            )
        planner.setDynamicObstacles(listOf(restriction), start.translation)
        var output = ChassisSpeeds()
        val command =
            PathfindingCommand(
                goal,
                constraints,
                { start },
                { ChassisSpeeds() },
                { speeds, _ -> output = speeds },
                PPHolonomicDriveController(
                    PIDConstants(5.0, 0.0, 0.0),
                    PIDConstants(5.0, 0.0, 0.0),
                ),
                RobotConfig.fromGUISettings(),
            )
        command.initialize()
        try {
            val deadline = System.nanoTime() + 3_000_000_000L
            while (output.vxMetersPerSecond <= 0.01 && !command.isFinished) {
                check(System.nanoTime() < deadline) { "PathPlanner did not command motion" }
                command.execute()
                LockSupport.parkNanos(100_000)
            }
            // The robot starts facing toward the tower, so robot-relative forward is positive.
            assertTrue(output.vxMetersPerSecond > 0.01)
        } finally {
            command.end(true)
        }
    }

    @Test
    fun handlesAFieldSizedMazeAndNoRouteWithoutGrowingTheWorkingSet() {
        val width = 112
        val height = 54
        val size = width * height
        val search = GridSearch(width, height)
        val maze =
            BooleanArray(size) {
                val x = it % width
                val y = it / width
                x in 4..104 && x % 4 == 0 && if (x % 8 == 0) y < height - 2 else y > 1
            }
        val count = search.find(0, size - 1, maze)
        assertTrue(count > 1_000)
        for (i in 1 until count) {
            assertTrue(stepCost(search.route[i - 1], search.route[i], width, maze) < Int.MAX_VALUE)
        }
        val disconnected = BooleanArray(size) { it % width == width / 2 }
        repeat(40) {
            assertEquals(0, search.find(0, size - 1, disconnected))
            assertEquals(count, search.find(size - 1, 0, maze))
        }
        val timings =
            LongArray(40) {
                val time = System.nanoTime()
                assertEquals(count, search.find(0, size - 1, maze))
                System.nanoTime() - time
            }
        timings.sort()
        println(
            "field-sized maze | grid A* core | $count cells in route | median ${timings[20] / 1_000.0} us"
        )
    }

    @Test
    fun rejectsMalformedGridAndUsesPhysicalFieldEdge(@TempDir temp: Path) {
        val file = temp.resolve("navgrid.json").toFile()
        file.writeText(
            """{"nodeSizeMeters":1.0,"field_size":{"x":1.8,"y":1.8},"grid":[[false,false],[false]]}"""
        )
        assertThrows(IllegalArgumentException::class.java) { NavigationGrid.read(file) }
        file.writeText(
            """{"nodeSizeMeters":1.0,"field_size":{"x":1.8,"y":1.8},"grid":[[false,false],[false,false]]}"""
        )
        val grid = NavigationGrid.read(file)
        assertEquals(3, grid.cell(Translation2d(1.79, 1.79)))
        assertEquals(-1, grid.cell(Translation2d(1.8, 1.79)))
        assertEquals(-1, grid.cell(Translation2d(1.79, 1.8)))
    }

    @Test
    fun benchmarksAgainstADStar() {
        val grid = deployGrid()
        val replacement = GridPathfinder(grid)
        val baseline = LocalADStar()
        val bean = ManagementFactory.getThreadMXBean() as? com.sun.management.ThreadMXBean
        val adStarThread =
            Thread.getAllStackTraces().keys.single { it.name == "ADStar Planning Thread" }
        if (bean?.isThreadAllocatedMemorySupported == true)
            bean.isThreadAllocatedMemoryEnabled = true
        val scenarios =
            listOf(
                Triple(
                    "logged Center Left",
                    Translation2d(3.72, 4.05),
                    Translation2d(2.116025, 4.0132),
                ),
                Triple("arena detour", Translation2d(5.0, 4.0), Translation2d(11.7, 4.0)),
                Triple("field diagonal", Translation2d(1.7, 1.2), Translation2d(15.0, 6.6)),
            )
        for ((name, start, goal) in scenarios) {
            for ((label, planner, thread) in
                listOf(
                    Triple("grid A*", replacement, replacement.workerThreadId),
                    Triple("ADStar", baseline, adStarThread.id),
                )) {
                repeat(8) { assertNotNullPath(request(planner, start, goal)) }
                val times = LongArray(40)
                val allocations = LongArray(40)
                repeat(times.size) { index ->
                    val bytes = bean?.getThreadAllocatedBytes(thread) ?: -1L
                    val nano = System.nanoTime()
                    assertNotNullPath(request(planner, start, goal))
                    times[index] = System.nanoTime() - nano
                    val endBytes = bean?.getThreadAllocatedBytes(thread) ?: -1L
                    allocations[index] =
                        if (bytes >= 0 && endBytes >= bytes) endBytes - bytes else -1L
                }
                times.sort()
                allocations.sort()
                println(
                    "$name | $label | median ${times[20] / 1_000.0} us | " +
                        "p95 ${times[37] / 1_000.0} us | median worker allocation ${allocations[20]} B"
                )
            }
        }
    }

    private fun request(
        planner: Pathfinder,
        start: Translation2d,
        end: Translation2d,
    ): PathPlannerPath? {
        planner.setStartPosition(start)
        planner.setGoalPosition(end)
        return awaitPath(planner)
    }

    private fun awaitPath(planner: Pathfinder): PathPlannerPath? {
        val deadline = System.nanoTime() + 3_000_000_000L
        while (!planner.isNewPathAvailable) {
            check(System.nanoTime() < deadline) { "Planner did not publish a result" }
            LockSupport.parkNanos(100_000)
        }
        return planner.getCurrentPath(constraints, endState)
    }

    private fun assertNotNullPath(path: PathPlannerPath?, context: String = ""): PathPlannerPath {
        assertNotNull(path, "Expected a route. $context")
        return checkNotNull(path)
    }

    private fun assertClear(
        path: PathPlannerPath,
        grid: NavigationGrid,
        dynamic: (Int) -> Boolean,
    ) {
        for ((a, b) in path.waypoints.zipWithNext()) {
            for (sample in 0..100) {
                // Controls lie on the same line, so this checks the full geometric segment.
                assertOpen(grid, a.anchor().interpolate(b.anchor(), sample / 100.0), dynamic)
            }
        }
    }

    private fun assertOpen(grid: NavigationGrid, point: Translation2d, dynamic: (Int) -> Boolean) {
        val cell = grid.cell(point)
        assertTrue(cell >= 0 && !grid.blocked[cell] && !dynamic(cell), "Blocked point $point")
    }

    private fun deployGrid(): NavigationGrid =
        NavigationGrid.read(File("src/main/deploy/pathplanner/navgrid.json"))

    private fun dijkstra(
        start: Int,
        goal: Int,
        width: Int,
        height: Int,
        blocked: BooleanArray,
    ): Int {
        if (blocked[start] || blocked[goal]) return Int.MAX_VALUE
        val distances = IntArray(blocked.size) { Int.MAX_VALUE }
        val queue = PriorityQueue(compareBy<kotlin.Pair<Int, Int>> { it.second })
        distances[start] = 0
        queue.add(start to 0)
        while (queue.isNotEmpty()) {
            val (cell, cost) = queue.remove()
            if (cell == goal) return cost
            if (cost != distances[cell]) continue
            val x = cell % width
            val y = cell / width
            for (ny in maxOf(0, y - 1)..minOf(height - 1, y + 1)) {
                for (nx in maxOf(0, x - 1)..minOf(width - 1, x + 1)) {
                    val next = ny * width + nx
                    val edge = stepCost(cell, next, width, blocked)
                    if (edge == Int.MAX_VALUE || cost + edge >= distances[next]) continue
                    distances[next] = cost + edge
                    queue.add(next to distances[next])
                }
            }
        }
        return Int.MAX_VALUE
    }

    private fun stepCost(from: Int, to: Int, width: Int, blocked: BooleanArray): Int {
        val x = from % width
        val y = from / width
        val xx = to % width
        val yy = to / width
        val dx = abs(x - xx)
        val dy = abs(y - yy)
        if (from == to || dx > 1 || dy > 1 || blocked[to]) return Int.MAX_VALUE
        if (dx + dy == 1) return 10
        return if (blocked[y * width + xx] || blocked[yy * width + x]) Int.MAX_VALUE else 14
    }

    companion object {
        @BeforeAll
        @JvmStatic
        fun initializeHal() {
            check(HAL.initialize(500, 0))
        }
    }
}
