package frc.robot.commands.autos

import com.fasterxml.jackson.databind.ObjectMapper
import com.pathplanner.lib.path.GoalEndState
import com.pathplanner.lib.path.PathConstraints
import com.pathplanner.lib.path.PathPlannerPath
import com.pathplanner.lib.path.Waypoint
import com.pathplanner.lib.pathfinding.Pathfinder
import edu.wpi.first.math.Pair
import edu.wpi.first.math.geometry.Translation2d
import edu.wpi.first.wpilibj.DriverStation
import edu.wpi.first.wpilibj.Filesystem
import java.io.File
import java.util.concurrent.locks.ReentrantLock
import kotlin.concurrent.withLock
import kotlin.math.abs
import kotlin.math.floor

/** Searches the PathPlanner navgrid on one worker and publishes only the latest request. */
internal class GridPathfinder(private val grid: NavigationGrid) : Pathfinder {
    private val lock = ReentrantLock()
    private val requestAvailable = lock.newCondition()
    private val dynamic = BooleanArray(grid.blocked.size)
    private val searchObstacles = BooleanArray(grid.blocked.size)
    private val search = GridSearch(grid.width, grid.height)
    private var start: Translation2d? = null
    private var goal: Translation2d? = null
    private var revision = 0L
    private var completedRevision = 0L
    private var unread = false
    private var waypoints: List<Waypoint>? = null
    internal val workerThreadId =
        Thread(::plan, "Cone Zone grid planner")
            .apply {
                isDaemon = true
                start()
            }
            .id

    internal fun isOpen(point: Translation2d): Boolean {
        val cell = grid.cell(point)
        return cell >= 0 && !grid.blocked[cell]
    }

    override fun setStartPosition(startPosition: Translation2d) = lock.withLock {
        if (start != startPosition) {
            start = startPosition
            request()
        }
    }

    override fun setGoalPosition(goalPosition: Translation2d) = lock.withLock {
        goal = goalPosition
        request()
    }

    override fun setDynamicObstacles(
        obstacles: List<Pair<Translation2d, Translation2d>>,
        currentRobotPos: Translation2d,
    ) = lock.withLock {
        dynamic.fill(false)
        for (obstacle in obstacles) {
            val a = obstacle.first
            val b = obstacle.second
            if (!grid.finite(a) || !grid.finite(b)) continue
            val minX = grid.coordinate(minOf(a.x, b.x)).coerceAtLeast(0)
            val maxX = grid.coordinate(maxOf(a.x, b.x)).coerceAtMost(grid.width - 1)
            val minY = grid.coordinate(minOf(a.y, b.y)).coerceAtLeast(0)
            val maxY = grid.coordinate(maxOf(a.y, b.y)).coerceAtMost(grid.height - 1)
            for (y in minY..maxY) {
                for (x in minX..maxX) dynamic[y * grid.width + x] = true
            }
        }
        start = currentRobotPos
        request()
    }

    private fun request() {
        revision++
        unread = false
        requestAvailable.signal()
    }

    override fun isNewPathAvailable(): Boolean = lock.withLock { unread }

    override fun getCurrentPath(
        constraints: PathConstraints,
        goalEndState: GoalEndState,
    ): PathPlannerPath? {
        val result =
            lock.withLock {
                unread = false
                waypoints.takeIf { revision == completedRevision }
            } ?: return null
        return PathPlannerPath(result, constraints, null, goalEndState).apply {
            preventFlipping = true
        }
    }

    private fun plan() {
        while (true) {
            val (version, from, to) =
                lock.withLock {
                    while (revision == completedRevision || start == null || goal == null) {
                        requestAvailable.await()
                    }
                    for (cell in dynamic.indices) searchObstacles[cell] =
                        dynamic[cell] || grid.blocked[cell]
                    Triple(revision, checkNotNull(start), checkNotNull(goal))
                }
            val result = buildWaypoints(from, to)
            lock.withLock {
                completedRevision = version
                if (revision == version) {
                    waypoints = result
                    unread = true
                }
            }
        }
    }

    private fun buildWaypoints(from: Translation2d, to: Translation2d): List<Waypoint>? {
        val startCell = grid.cell(from)
        val goalCell = grid.cell(to)
        if (startCell < 0 || goalCell < 0 || from == to) return null
        // Reject blocked endpoints rather than driving from or to the original blocked coordinate.
        val routeSize = search.find(startCell, goalCell, searchObstacles)
        if (routeSize == 0) return null

        val anchors = ArrayList<Translation2d>()
        anchors.add(from)
        var index = 0
        while (index < routeSize - 1) {
            var next = index + 1
            while (
                next < routeSize - 1 &&
                    grid.clearRectangle(
                        search.route[index],
                        search.route[next + 1],
                        searchObstacles,
                    )
            ) {
                next++
            }
            if (next < routeSize - 1) anchors.add(grid.center(search.route[next]))
            index = next
        }
        anchors.add(to)

        // Place both Bézier control points on their segment so corners cannot cut into obstacles.
        return anchors.mapIndexed { i, anchor ->
            Waypoint(
                anchors.getOrNull(i - 1)?.let { anchor.interpolate(it, 1.0 / 3.0) },
                anchor,
                anchors.getOrNull(i + 1)?.let { anchor.interpolate(it, 1.0 / 3.0) },
            )
        }
    }

    companion object {
        fun fromDeploy(): GridPathfinder {
            val file = Filesystem.getDeployDirectory().resolve("pathplanner/navgrid.json")
            val grid = runCatching {
                NavigationGrid.read(file)
            }
                .getOrElse {
                    DriverStation.reportError(
                        "Cannot load PathPlanner navgrid: ${it.message}",
                        false,
                    )
                    // Fail closed if the obstacle data is missing or malformed.
                    NavigationGrid(1, 1, 1.0, BooleanArray(1) { true })
                }
            return GridPathfinder(grid)
        }
    }
}

internal class NavigationGrid(
    val width: Int,
    val height: Int,
    private val cellSize: Double,
    val blocked: BooleanArray,
    private val fieldLength: Double = width * cellSize,
    private val fieldWidth: Double = height * cellSize,
) {
    fun finite(point: Translation2d): Boolean = point.x.isFinite() && point.y.isFinite()

    fun coordinate(meters: Double): Int = floor(meters / cellSize).toInt()

    fun cell(point: Translation2d): Int {
        if (
            !finite(point) ||
                point.x < 0 ||
                point.y < 0 ||
                point.x >= fieldLength ||
                point.y >= fieldWidth
        )
            return -1
        return coordinate(point.y) * width + coordinate(point.x)
    }

    fun center(cell: Int): Translation2d =
        Translation2d(
            minOf((cell % width + 0.5) * cellSize, Math.nextDown(fieldLength)),
            minOf((cell / width + 0.5) * cellSize, Math.nextDown(fieldWidth)),
        )

    fun clearRectangle(from: Int, to: Int, obstacles: BooleanArray): Boolean {
        val x1 = from % width
        val x2 = to % width
        val y1 = from / width
        val y2 = to / width
        for (y in minOf(y1, y2)..maxOf(y1, y2)) {
            for (x in minOf(x1, x2)..maxOf(x1, x2)) {
                if (obstacles[y * width + x]) return false
            }
        }
        return true
    }

    companion object {
        fun read(file: File): NavigationGrid {
            val json = ObjectMapper().readTree(file)
            val size = json.path("nodeSizeMeters").asDouble()
            val fieldLength = json.path("field_size").path("x").asDouble()
            val fieldWidth = json.path("field_size").path("y").asDouble()
            val rows = json.path("grid")
            val width = rows.path(0).size()
            val height = rows.size()
            require(size.isFinite() && size > 0.0 && width > 0 && height > 0)
            require(fieldLength.isFinite() && fieldLength > 0 && fieldLength <= width * size)
            require(fieldWidth.isFinite() && fieldWidth > 0 && fieldWidth <= height * size)
            val blocked = BooleanArray(Math.multiplyExact(width, height))
            for ((y, row) in rows.withIndex()) {
                require(row.isArray && row.size() == width)
                for ((x, cell) in row.withIndex()) {
                    require(cell.isBoolean)
                    blocked[y * width + x] = cell.booleanValue()
                }
            }
            return NavigationGrid(width, height, size, blocked, fieldLength, fieldWidth)
        }
    }
}

/** A* with an indexed min-heap. All cell storage is allocated once and reused. */
internal class GridSearch(private val width: Int, private val height: Int) {
    private val size = width * height
    private val cost = IntArray(size)
    private val parent = IntArray(size)
    private val heap = IntArray(size)
    private val heapIndex = IntArray(size)
    val route = IntArray(size)
    private var openCount = 0
    private var goal = 0

    fun find(start: Int, target: Int, blocked: BooleanArray): Int {
        if (blocked[start] || blocked[target]) return 0
        cost.fill(Int.MAX_VALUE)
        heapIndex.fill(-1)
        openCount = 0
        goal = target
        parent[start] = -1
        cost[start] = 0
        offer(start)
        while (openCount > 0) {
            val current = pop()
            if (current == goal) return recoverRoute(current)
            val x = current % width
            val y = current / width
            for (dy in -1..1) {
                for (dx in -1..1) {
                    val nx = x + dx
                    val ny = y + dy
                    if ((dx == 0 && dy == 0) || nx !in 0 until width || ny !in 0 until height)
                        continue
                    val neighbor = ny * width + nx
                    if (blocked[neighbor]) continue
                    val diagonal = dx != 0 && dy != 0
                    if (diagonal && (blocked[y * width + nx] || blocked[ny * width + x])) continue
                    val nextCost = cost[current] + if (diagonal) 14 else 10
                    if (nextCost >= cost[neighbor]) continue
                    cost[neighbor] = nextCost
                    parent[neighbor] = current
                    offer(neighbor)
                }
            }
        }
        return 0
    }

    private fun priority(cell: Int): Int {
        val dx = abs(cell % width - goal % width)
        val dy = abs(cell / width - goal / width)
        return cost[cell] + 10 * maxOf(dx, dy) + 4 * minOf(dx, dy)
    }

    private fun offer(cell: Int) {
        var index = heapIndex[cell]
        if (index < 0) index = openCount++
        while (index > 0) {
            val above = (index - 1) / 2
            val candidate = heap[above]
            if (priority(candidate) <= priority(cell)) break
            heap[index] = candidate
            heapIndex[candidate] = index
            index = above
        }
        heap[index] = cell
        heapIndex[cell] = index
    }

    private fun pop(): Int {
        val result = heap[0]
        val tail = heap[--openCount]
        heapIndex[result] = -1
        if (openCount == 0) return result
        var index = 0
        while (2 * index + 1 < openCount) {
            var child = 2 * index + 1
            if (child + 1 < openCount && priority(heap[child + 1]) < priority(heap[child])) child++
            val candidate = heap[child]
            if (priority(tail) <= priority(candidate)) break
            heap[index] = candidate
            heapIndex[candidate] = index
            index = child
        }
        heap[index] = tail
        heapIndex[tail] = index
        return result
    }

    private fun recoverRoute(end: Int): Int {
        var length = 0
        var cell = end
        while (cell >= 0) {
            route[length++] = cell
            cell = parent[cell]
        }
        route.reverse(0, length)
        return length
    }
}
