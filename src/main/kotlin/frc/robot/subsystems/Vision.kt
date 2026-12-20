package frc.robot.subsystems

import edu.wpi.first.apriltag.AprilTagFieldLayout
import edu.wpi.first.math.Matrix
import edu.wpi.first.math.VecBuilder
import edu.wpi.first.math.geometry.Pose2d
import edu.wpi.first.math.geometry.Pose3d
import edu.wpi.first.math.geometry.Rotation3d
import edu.wpi.first.math.geometry.Transform3d
import edu.wpi.first.math.numbers.N1
import edu.wpi.first.math.numbers.N3
import edu.wpi.first.networktables.NetworkTableInstance
import edu.wpi.first.networktables.StringPublisher
import edu.wpi.first.units.Units
import edu.wpi.first.wpilibj.DriverStation
import edu.wpi.first.wpilibj.Filesystem
import edu.wpi.first.wpilibj.Timer
import edu.wpi.first.wpilibj2.command.Command
import edu.wpi.first.wpilibj2.command.Commands
import edu.wpi.first.wpilibj2.command.SubsystemBase
import edu.wpi.first.wpilibj2.command.WaitCommand
import frc.robot.subsystems.Vision.coneCamera
import frc.robot.utils.DashboardBoolean
import frc.robot.utils.DashboardMeasure
import frc.robot.utils.DashboardNumber
import frc.robot.utils.NetworkTableDashboard
import frc.robot.utils.asMeters
import frc.robot.utils.asRadians
import frc.robot.utils.asSeconds
import frc.robot.utils.degrees
import frc.robot.utils.inches
import frc.robot.utils.meters
import frc.robot.utils.registerConnectedSensor
import frc.robot.utils.sec
import org.photonvision.PhotonCamera
import org.photonvision.PhotonPoseEstimator
import org.photonvision.targeting.PhotonPipelineResult
import org.photonvision.targeting.PhotonTrackedTarget
import kotlin.jvm.optionals.getOrNull
import kotlin.math.hypot
import kotlin.math.sqrt

object Vision : SubsystemBase() {
    private object PoseNoise {
        // Pixel reprojection error at the 1280 × 800 calibration resolution.
        val calibrationErrorPixels by DashboardNumber(0.3, "Vision/PoseNoise")
        val translationStdDev by DashboardMeasure(Units.Meters, 0.10.meters, "Vision/PoseNoise")
        val headingStdDev by DashboardMeasure(Units.Degrees, 15.degrees, "Vision/PoseNoise")
        val trustedRange by DashboardMeasure(Units.Meters, 2.meters, "Vision/PoseNoise")
        val trustedLatency by DashboardMeasure(Units.Seconds, 0.10.sec, "Vision/PoseNoise")
        val maxAge by DashboardMeasure(Units.Seconds, 0.5.sec, "Vision/PoseNoise")
        val translationResidualScale by
            DashboardMeasure(Units.Meters, 0.5.meters, "Vision/PoseNoise")
        val headingResidualScale by DashboardMeasure(Units.Degrees, 30.degrees, "Vision/PoseNoise")
        val ambiguityWeight by DashboardNumber(3.0, "Vision/PoseNoise")
        val maxSingleTagAmbiguity by DashboardNumber(0.3, "Vision/PoseNoise")
    }

    internal data class PoseObservation(
        val pose: Pose3d,
        val timestamp: Double,
        val targets: List<PhotonTrackedTarget>,
        val ambiguity: Double,
    )

    /**
     * Pipelines on the [coneCamera]. Indices must match the PhotonVision UI, and every color
     * pipeline must sort its targets largest-first.
     */
    enum class ConePipeline(val index: Int) {
        RED(0),
        BLUE(1),
        WHITE(2),
        DRIVER(3);

        companion object {
            fun forAlliance(alliance: DriverStation.Alliance): ConePipeline =
                when (alliance) {
                    DriverStation.Alliance.Red -> RED
                    else -> BLUE
                }
        }
    }

    /** A single PhotonVision camera and its pose estimator. */
    class Camera
    internal constructor(
        val name: String,
        val robotToCamera: Transform3d,
        private val cam: PhotonCamera,
        private val poseEstimator: PhotonPoseEstimator,
        private val layout: AprilTagFieldLayout,
    ) {
        private val posePublisher =
            NetworkTableInstance.getDefault()
                .getStructTopic("Vision/$name/MeasuredPose", Pose2d.struct)
                .publish()

        internal fun publishMeasurement(pose: Pose2d, stdDevs: Matrix<N3, N1>) {
            posePublisher.set(pose)
            NetworkTableDashboard.putNumberArray("Vision/$name/StdDevs", stdDevs.data)
        }

        val isConnected: Boolean
            get() = cam.isConnected

        val results: List<PhotonPipelineResult>
            get() = cam.allUnreadResults

        /** Returns the pose and the targets that actually contributed to the solve. */
        internal fun estimatePose(
            result: PhotonPipelineResult,
            capturePose: Pose2d?,
        ): PoseObservation? {
            if (!isConnected || !result.timestampSeconds.isFinite()) return null
            val timestamp = result.timestampSeconds
            val multiTag = result.multiTagResult.getOrNull()
            if (multiTag != null) {
                val ids = multiTag.fiducialIDsUsed.map { it.toInt() }.toSet()
                val targets =
                    result.targets
                        .filter {
                            it.fiducialId in ids && layout.getTagPose(it.fiducialId).isPresent
                        }
                        .distinctBy { it.fiducialId }
                if (targets.size >= 2 && targets.size == ids.size) {
                    poseEstimator.estimateCoprocMultiTagPose(result).getOrNull()?.let {
                        val ambiguity = multiTag.estimatedPose.ambiguity.takeIf { it in 0.0..1.0 }
                        return PoseObservation(
                            it.estimatedPose,
                            timestamp,
                            targets,
                            ambiguity ?: 0.0,
                        )
                    }
                }
            }

            val reference = capturePose?.let { Pose3d(it) }
            return result.targets
                .asSequence()
                .filter { it.poseAmbiguity in 0.0..PoseNoise.maxSingleTagAmbiguity }
                .mapNotNull { target ->
                    val tagPose =
                        layout.getTagPose(target.fiducialId).getOrNull() ?: return@mapNotNull null
                    val best =
                        tagPose
                            .transformBy(target.bestCameraToTarget.inverse())
                            .transformBy(robotToCamera.inverse())
                    val chosen =
                        if (reference == null) best
                        else {
                            val alternate =
                                tagPose
                                    .transformBy(target.alternateCameraToTarget.inverse())
                                    .transformBy(robotToCamera.inverse())
                            if (
                                alternate.translation.getDistance(reference.translation) <
                                    best.translation.getDistance(reference.translation)
                            )
                                alternate
                            else best
                        }
                    PoseObservation(chosen, timestamp, listOf(target), target.poseAmbiguity)
                }
                .minByOrNull { observation ->
                    reference?.translation?.getDistance(observation.pose.translation)
                        ?: observation.ambiguity
                }
        }
    }

    /** The AR0234 color camera: three cone-detection pipelines plus a driver feed. */
    class ConeCamera internal constructor(val name: String, private val cam: PhotonCamera) {
        val isConnected: Boolean
            get() = cam.isConnected

        val results: List<PhotonPipelineResult>
            get() = cam.allUnreadResults

        var pipeline: ConePipeline = ConePipeline.DRIVER
            set(value) {
                field = value
                cam.setPipelineIndex(value.index)
            }
    }

    /** Disposable handle for a result subscription; call [close] to unsubscribe. */
    class Subscription internal constructor(private val onClose: () -> Unit) : AutoCloseable {
        override fun close() = onClose()
    }

    private val statePublisher: StringPublisher =
        NetworkTableInstance.getDefault().getStringTopic("Vision/State").publish()

    /** Cameras that failed to initialize, each reported once. */
    private val failedCameras = mutableSetOf<String>()

    /** Cameras already reported as missing, so we only complain once per state change. */
    private val reportedMissing = mutableSetOf<String>()

    /**
     * Whether field measurements should be fused into odometry. The driver can pause fusion while
     * keeping the current field reference. Fusion is enabled again at disabled init.
     */
    var enablePoseEstimation: Boolean by DashboardBoolean(true, "Vision")

    /**
     * Master off-switch (NetworkTables `Vision/enabled`). Set to `false` to run as a defense bot:
     * camera results are ignored entirely (estimates read as `null`), while connection state keeps
     * publishing.
     */
    var enabled: Boolean by DashboardBoolean(true, "Vision")

    private val resultSubscribers = mutableListOf<(PhotonPipelineResult, Camera) -> Unit>()
    private val coneResultSubscribers = mutableListOf<(PhotonPipelineResult, ConeCamera) -> Unit>()

    private val fieldLayout: AprilTagFieldLayout? =
        try {
            AprilTagFieldLayout(Filesystem.getDeployDirectory().toPath().resolve("conezone.json"))
                .apply { setOrigin(AprilTagFieldLayout.OriginPosition.kBlueAllianceWallRightSide) }
        } catch (e: Exception) {
            reportProblem("Failed to load the Cone Zone AprilTag field layout", e)
            null
        }

    /** The configured cameras; may be empty if the field layout or a camera failed to load. */
    val cameras: List<Camera> =
        fieldLayout?.let { layout ->
            listOfNotNull(
                createCamera(
                    "Front_Arducam",
                    Transform3d(
                        (9.25).inches,
                        7.875.inches,
                        26.125.inches,
                        Rotation3d(0.degrees, 15.degrees, 0.degrees),
                    ),
                    layout,
                ),
                createCamera(
                    "Back_Arducam",
                    Transform3d(
                        5.75.inches,
                        7.875.inches,
                        26.125.inches,
                        Rotation3d(0.degrees, 15.degrees, 180.degrees),
                    ),
                    layout,
                ),
            )
        } ?: emptyList()

    /** The AR0234 cone/driver camera; `null` if it failed to initialize. */
    private val coneCamera: ConeCamera? = createConeCamera("AR0234_Camera")

    /**
     * The active cone-camera pipeline. Defaults to [ConePipeline.DRIVER] and can be switched at
     * runtime by commands.
     */
    var pipeline: ConePipeline
        get() = coneCamera?.pipeline ?: ConePipeline.DRIVER
        set(value) {
            coneCamera?.pipeline = value
        }

    init {
        pipeline = ConePipeline.DRIVER
        updateState()
        registerHealth()
        defaultCommand = WaitCommand(0.25).andThen(run { pipeline = ConePipeline.DRIVER })
    }

    override fun periodic() {
        updateState()
        if (!enabled) return
        for (camera in cameras) {
            for (result in camera.results) {
                if (enablePoseEstimation) addVisionMeasurement(camera, result)
                for (subscriber in resultSubscribers) subscriber(result, camera)
            }
        }
        coneCamera?.let { camera ->
            for (result in camera.results) {
                for (subscriber in coneResultSubscribers) subscriber(result, camera)
            }
        }
    }

    /** Registers a handler to run for every camera result. */
    fun onResult(handler: (PhotonPipelineResult, Camera) -> Unit): Subscription {
        resultSubscribers += handler
        return Subscription { resultSubscribers -= handler }
    }

    /** Registers a handler to run for every cone-camera result. */
    fun onConeResult(handler: (PhotonPipelineResult, ConeCamera) -> Unit): Subscription {
        coneResultSubscribers += handler
        return Subscription { coneResultSubscribers -= handler }
    }

    /** Command that switches the cone camera to [selected] until another selection replaces it. */
    fun selectPipeline(selected: ConePipeline): Command =
        Commands.runOnce({ pipeline = selected }, this)

    private fun createCamera(
        name: String,
        robotToCamera: Transform3d,
        layout: AprilTagFieldLayout,
    ): Camera? =
        try {
            Camera(
                name,
                robotToCamera,
                PhotonCamera(name),
                PhotonPoseEstimator(layout, robotToCamera),
                layout,
            )
        } catch (e: Exception) {
            failedCameras += name
            reportProblem("Failed to initialize camera '$name'", e)
            null
        }

    private fun createConeCamera(name: String): ConeCamera? =
        try {
            ConeCamera(name, PhotonCamera(name))
        } catch (e: Exception) {
            failedCameras += name
            reportProblem("Failed to initialize camera '$name'", e)
            null
        }

    private fun addVisionMeasurement(camera: Camera, result: PhotonPipelineResult) {
        val timestamp = result.timestampSeconds
        val age = Timer.getFPGATimestamp() - timestamp
        if (age !in 0.0..PoseNoise.maxAge.asSeconds) return
        val capturePose = Drivetrain.fieldPose?.let { Drivetrain.poseAt(timestamp) }
        val observation = camera.estimatePose(result, capturePose) ?: return
        val pose = observation.pose.toPose2d()
        val stdDevs = measurementStdDevs(camera, observation, pose, capturePose, age) ?: return
        camera.publishMeasurement(pose, stdDevs)
        Drivetrain.addVisionMeasurement(pose, observation.timestamp, stdDevs)
    }

    private fun measurementStdDevs(
        camera: Camera,
        observation: PoseObservation,
        pose: Pose2d,
        capturePose: Pose2d?,
        age: Double,
    ): Matrix<N3, N1>? {
        val layout = fieldLayout ?: return null
        val cameraPosition = observation.pose.transformBy(camera.robotToCamera).translation
        val range =
            observation.targets
                .map {
                    cameraPosition.getDistance(layout.getTagPose(it.fiducialId).get().translation)
                }
                .average()
        if (!range.isFinite()) return null

        // A dimension measured between two image corners inherits error from both corners.
        // Small or foreshortened projections make that error a larger fraction of tag size.
        val relativeCornerError =
            observation.targets
                .mapNotNull { target ->
                    val corners = target.detectedCorners
                    if (corners.size != 4) return@mapNotNull null
                    val shortestSide =
                        corners.indices.minOf { i ->
                            val a = corners[i]
                            val b = corners[(i + 1) % corners.size]
                            hypot(a.x - b.x, a.y - b.y)
                        }
                    if (!shortestSide.isFinite() || shortestSide <= 0.0) null
                    else sqrt(2.0) * PoseNoise.calibrationErrorPixels / shortestSide
                }
                .takeIf { it.isNotEmpty() }
                ?.average() ?: 0.0

        val rangeScale = (range / PoseNoise.trustedRange.asMeters).coerceAtLeast(1.0)
        val latencyScale = (age / PoseNoise.trustedLatency.asSeconds).coerceAtLeast(1.0)
        val ambiguityScale = 1.0 + PoseNoise.ambiguityWeight * observation.ambiguity
        val residualScale =
            if (capturePose == null) 1.0
            else {
                val translation =
                    capturePose.translation.getDistance(pose.translation) /
                        PoseNoise.translationResidualScale.asMeters
                val heading =
                    (pose.rotation - capturePose.rotation).radians /
                        PoseNoise.headingResidualScale.asRadians
                1.0 + translation * translation + heading * heading
            }
        val scale =
            latencyScale * ambiguityScale * residualScale /
                sqrt(observation.targets.size.toDouble())
        val xy =
            hypot(PoseNoise.translationStdDev.asMeters * rangeScale, range * relativeCornerError) *
                scale
        val theta =
            hypot(PoseNoise.headingStdDev.asRadians * rangeScale, relativeCornerError) * scale
        if (!xy.isFinite() || !theta.isFinite() || xy <= 0.0 || theta <= 0.0) return null
        return VecBuilder.fill(xy, xy, theta)
    }

    /** Registers the subsystem and every camera with [Alerts]. Cameras can't clear faults. */
    private fun registerHealth() {
        Alerts.register("Vision", {}) {
            when {
                !enabled ->
                    listOf(Alerts.Alert("Vision", "disabled by off-switch", Alerts.Level.WARNING))
                !enablePoseEstimation ->
                    listOf(
                        Alerts.Alert(
                            "Vision",
                            "odometry feed disabled, pose is gyro-relative",
                            Alerts.Level.WARNING,
                        ),
                    )
                failedCameras.isNotEmpty() ->
                    failedCameras.sorted().map {
                        Alerts.Alert(
                            "Vision",
                            "camera '$it' failed to initialize",
                            Alerts.Level.ERROR,
                        )
                    }
                cameras.isEmpty() && coneCamera == null ->
                    listOf(Alerts.Alert("Vision", "no cameras configured", Alerts.Level.ERROR))
                else -> emptyList()
            }
        }
        for (camera in cameras) {
            Alerts.registerConnectedSensor(
                "Vision/${camera.name}",
                isConnected = { camera.isConnected },
            )
        }
        coneCamera?.let { camera ->
            Alerts.registerConnectedSensor(
                "Vision/${camera.name}",
                isConnected = { camera.isConnected },
            )
        }
    }

    private fun updateState() {
        val disconnected = buildList {
            cameras.filterNot { it.isConnected }.mapTo(this) { it.name }
            coneCamera?.takeUnless { it.isConnected }?.let { add(it.name) }
        }
        statePublisher.set(
            when {
                failedCameras.isNotEmpty() -> "ERROR: ${failedCameras.sorted().joinToString()}"
                cameras.isEmpty() && coneCamera == null -> "NO CAMERAS"
                disconnected.isEmpty() -> "OK"
                else -> "MISSING: ${disconnected.sorted().joinToString()}"
            },
        )
        for (name in disconnected) {
            if (reportedMissing.add(name)) {
                DriverStation.reportWarning("Vision: camera '$name' is not connected", false)
            }
        }
        reportedMissing.retainAll(disconnected.toSet())
    }

    private fun reportProblem(message: String, error: Exception) {
        DriverStation.reportError("Vision: $message: ${error.message}", false)
        statePublisher.set("ERROR: $message")
    }
}
