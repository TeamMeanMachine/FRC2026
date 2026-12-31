package org.team2471.frc.localization

import com.fasterxml.jackson.databind.JsonNode
import com.fasterxml.jackson.databind.ObjectMapper
import org.junit.jupiter.api.AfterEach
import org.junit.jupiter.api.Assertions.assertEquals
import org.junit.jupiter.api.Assertions.assertFalse
import org.junit.jupiter.api.Assertions.assertNotNull
import org.junit.jupiter.api.Assertions.assertTrue
import org.junit.jupiter.api.Test
import org.photonvision.simulation.PhotonCameraSim
import org.photonvision.targeting.TargetCorner
import org.team2471.frc.lib.localization.Measurement
import org.team2471.frc.lib.localization.NTManager
import org.team2471.frc.lib.localization.PoseEstimate
import org.team2471.frc.lib.vision.PipelineConfig
import org.team2471.frc.lib.vision.PipelineVisionPacket
import org.team2471.frc.lib.vision.QuixVisionCamera
import org.wpilib.fields.Field
import org.wpilib.fields.FieldImage
import org.wpilib.fields.FieldTag
import org.wpilib.math.geometry.Pose2d
import org.wpilib.math.geometry.Pose3d
import org.wpilib.math.geometry.Rotation2d
import org.wpilib.math.geometry.Rotation3d
import org.wpilib.math.geometry.Transform3d
import org.wpilib.math.geometry.Translation3d
import org.wpilib.math.linalg.MatBuilder
import org.wpilib.math.linalg.Matrix
import org.wpilib.math.numbers.N1
import org.wpilib.math.numbers.N3
import org.wpilib.math.numbers.N8
import org.wpilib.math.util.Nat
import org.wpilib.networktables.NetworkTableInstance
import java.io.File
import java.nio.file.Files
import java.util.Optional
import java.util.concurrent.TimeUnit
import kotlin.math.PI
import kotlin.math.abs

/**
 * End-to-end integration test verifying NetworkTables communication between meanlib's [NTManager]
 * and ParticleFilter's Python NTManager + ParticleFilter implementation.
 *
 * Tests:
 * 1. field (Field protobuf: name, season, game, program, dimensions, FieldImage, and FieldTag[]) serialized by meanlib is decoded accurately in Python.
 * 2. cameras (CameraInfo[]) serialized by meanlib are decoded accurately in Python.
 * 3. measurements (odometry + AprilTag corners) are decoded accurately in Python.
 * 4. ParticleFilter produces vision-corrected PoseEstimates closer to ground truth than drifted odometry.
 * 5. PoseEstimate structs published by Python are decoded accurately back in meanlib.
 */
class ParticleFilterNTIntegrationTest {
    private var ntInst: NetworkTableInstance? = null
    private var pythonProcess: Process? = null

    @AfterEach
    fun tearDown() {
        pythonProcess?.let { proc ->
            if (proc.isAlive) {
                proc.destroyForcibly()
                proc.waitFor(5, TimeUnit.SECONDS)
            }
        }
        ntInst?.stopServer()
    }

    @Test
    fun `meanlib and ParticleFilter exchange NT4 data and correct drifted odometry`() {
        val repoRoot = findRepoRoot()
        val particleFilterDir = File(repoRoot, "ParticleFilter")
        val pythonExe = File(particleFilterDir, ".venv/bin/python")
        assertTrue(
            pythonExe.exists(),
            "Expected ParticleFilter virtualenv python at ${pythonExe.absolutePath}"
        )

        val reportFile = Files.createTempFile("pf_nt_report_", ".json").toFile()
        reportFile.deleteOnExit()

        // Start a local NT4 server using the default instance (which meanlib's NTManager uses).
        val inst = NetworkTableInstance.getDefault()
        ntInst = inst
        inst.stopServer()
        inst.startServer()

        val ntManager = NTManager()

        // Known AprilTag on the field facing back toward the robot (-X).
        val tagSize = 0.1651 // 6.5 inches in meters
        val tagPose = Pose3d(
            Translation3d(4.0, 0.0, 1.0),
            Rotation3d(0.0, 0.0, PI)
        )
        val targets = listOf(FieldTag(1, tagPose))
        val fieldImage = FieldImage("frc/2026-rebuilt.png", 121, 254, 1917, 3951)
        val field = Field(
            "Test 2026 Rebuilt Field",
            "2026",
            "Rebuilt",
            fieldImage,
            16.541,
            8.069,
            "frc",
            targets
        )

        // Camera mounted 0.3m forward, 0.5m up, facing straight ahead (+X).
        val camTransform = Transform3d(
            Translation3d(0.3, 0.0, 0.5),
            Rotation3d(0.0, 0.0, 0.0)
        )
        val fx = 600.0
        val fy = 600.0
        val cx = 320.0
        val cy = 240.0
        val cameraMatrix: Matrix<N3, N3> = MatBuilder.fill(
            Nat.N3(), Nat.N3(),
            fx, 0.0, cx,
            0.0, fy, cy,
            0.0, 0.0, 1.0
        )
        val distCoeffs: Matrix<N8, N1> = MatBuilder.fill(
            Nat.N8(), Nat.N1(),
            0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0
        )
        val cameras = listOf<QuixVisionCamera>(
            StubCamera("test_cam", camTransform, cameraMatrix, distCoeffs)
        )

        val numMeasurements = 16 // id 0 (init) + ids 1..15 (vision + drifted odom)
        val workerScript = File(particleFilterDir, "nt_integration_worker.py")

        val processBuilder = ProcessBuilder(
            pythonExe.absolutePath,
            workerScript.absolutePath,
            "--server", "127.0.0.1",
            "--expected", numMeasurements.toString(),
            "--num-particles", "500",
            "--timeout", "15",
            "--report", reportFile.absolutePath
        ).directory(particleFilterDir).redirectErrorStream(true)
        // Gradle sets DYLD_LIBRARY_PATH to WPILib 2027's JNI dir; remove it so Python loads its own robotpy 2026 native libs.
        processBuilder.environment().remove("DYLD_LIBRARY_PATH")
        processBuilder.environment().remove("DYLD_FALLBACK_LIBRARY_PATH")
        processBuilder.environment().remove("LD_LIBRARY_PATH")

        val proc = processBuilder.start()
        pythonProcess = proc
        val outputFuture = java.util.concurrent.CompletableFuture.supplyAsync {
            proc.inputStream.bufferedReader().readText()
        }

        // Publish field and cameras (SEND_ALL + flush so Python receives them reliably).
        ntManager.publishField(field)
        ntManager.publishCameras(cameras)
        inst.flush()

        // True robot pose starts at (2.0, 0.0, 0.0) facing the tag at (4.0, 0.0, 1.0)
        // in the center-origin field (x in [-8.27, 8.27], y in [-4.03, 4.03]).
        // Each step the true robot stays stationary at (2.0, 0.0, 0.0) while odometry drifts in +Y.
        val trueX = 2.0
        val trueY = 0.0
        val trueTheta = 0.0
        val driftPerStepY = 0.025 // 15 steps -> +0.375m drift in Y
        val pixelSigma = 15.0

        val projectedCorners = projectTagCorners(
            robotPose = Pose2d(trueX, trueY, Rotation2d.fromRadians(trueTheta)),
            camTransform = camTransform,
            tagPose = tagPose,
            tagSize = tagSize,
            fx = fx, fy = fy, cx = cx, cy = cy
        )

        // Publish measurement 0 (initial pose, no vision) and wait for estimate 0.
        ntManager.publishMeasurement(Measurement(Pose2d(trueX, trueY, Rotation2d.fromRadians(trueTheta))), 0)
        val initEstimate = waitForEstimate(ntManager, expectedId = 0, timeoutMs = 15_000, proc = proc, outputFuture = outputFuture)
        assertEquals(0, initEstimate.id)
        assertFalse(initEstimate.hasVision)
        assertNotNull(initEstimate.pose)

        // Publish measurements 1..15 with drifted odometry + true projected AprilTag corners.
        var latestEstimate: PoseEstimate = initEstimate
        for (id in 1 until numMeasurements) {
            val driftedY = trueY + driftPerStepY * id
            val measurement = Measurement(Pose2d(trueX, driftedY, Rotation2d.fromRadians(trueTheta)))
            measurement.setVisionUncertainty(pixelSigma)
            for (cornerId in projectedCorners.indices) {
                measurement.addVisionMeasurement(0, 1, cornerId, projectedCorners[cornerId])
            }
            ntManager.publishMeasurement(measurement, id)

            latestEstimate = waitForEstimate(ntManager, expectedId = id, timeoutMs = 15_000, proc = proc, outputFuture = outputFuture)
            assertEquals(id, latestEstimate.id, "Estimate ID should match published measurement ID")
            assertNotNull(latestEstimate.pose, "Estimate pose should not be null")
            assertTrue(latestEstimate.hasVision, "Estimate $id should report hasVision = true")
        }

        val exited = proc.waitFor(15, TimeUnit.SECONDS)
        val pythonOutput = outputFuture.get(5, TimeUnit.SECONDS)
        assertTrue(exited, "Python worker did not exit in time. Output:\n$pythonOutput")
        assertEquals(0, proc.exitValue(), "Python worker failed with output:\n$pythonOutput")

        // Verify JSON report of what Python decoded over NT4.
        val mapper = ObjectMapper()
        val report: JsonNode = mapper.readTree(reportFile)

        // 1. Field & targets round-trip
        val pyField = report.path("field")
        assertFalse(pyField.isMissingNode, "Python did not receive field")
        assertEquals(field.name, pyField.path("name").asText())
        assertEquals(field.season, pyField.path("season").asText())
        assertEquals(field.game, pyField.path("game").asText())
        assertEquals(field.program, pyField.path("program").asText())
        assertEquals(field.fieldLength, pyField.path("length").asDouble(), 1e-6)
        assertEquals(field.fieldWidth, pyField.path("width").asDouble(), 1e-6)
        val pyImage = pyField.path("image")
        assertFalse(pyImage.isMissingNode || pyImage.isNull, "Python did not receive field image metadata")
        assertEquals(fieldImage.path, pyImage.path("path").asText())
        assertEquals(fieldImage.top, pyImage.path("top").asInt())
        assertEquals(fieldImage.left, pyImage.path("left").asInt())
        assertEquals(fieldImage.bottom, pyImage.path("bottom").asInt())
        assertEquals(fieldImage.right, pyImage.path("right").asInt())
        assertFalse(pyField.path("resolvedImagePath").isNull, "Python failed to resolve field image file")
        assertFalse(pyField.path("loadedImageShape").isNull, "Python failed to load field image")

        val pyTag = report.path("targets").path("1")
        assertFalse(pyTag.isMissingNode, "Python did not receive target ID 1")
        assertEquals(1, pyTag.path("id").asInt())
        assertEquals(tagPose.x, pyTag.path("pose").path("x").asDouble(), 1e-6)
        assertEquals(tagPose.y, pyTag.path("pose").path("y").asDouble(), 1e-6)
        assertEquals(tagPose.z, pyTag.path("pose").path("z").asDouble(), 1e-6)
        assertEquals(tagPose.rotation.z, pyTag.path("pose").path("rz").asDouble(), 1e-6)

        // 2. Cameras round-trip
        val pyCam = report.path("cameras").path("0")
        assertFalse(pyCam.isMissingNode, "Python did not receive camera ID 0")
        assertTrue(pyCam.path("hasCalibration").asBoolean())
        assertEquals(camTransform.x, pyCam.path("transform").path("x").asDouble(), 1e-6)
        assertEquals(camTransform.y, pyCam.path("transform").path("y").asDouble(), 1e-6)
        assertEquals(camTransform.z, pyCam.path("transform").path("z").asDouble(), 1e-6)
        assertEquals(fx, pyCam.path("cameraMatrix").get(0).get(0).asDouble(), 1e-6)
        assertEquals(fy, pyCam.path("cameraMatrix").get(1).get(1).asDouble(), 1e-6)
        assertEquals(cx, pyCam.path("cameraMatrix").get(0).get(2).asDouble(), 1e-6)
        assertEquals(cy, pyCam.path("cameraMatrix").get(1).get(2).asDouble(), 1e-6)
        assertEquals(8, pyCam.path("distCoeffs").size())

        // 3. Measurements round-trip (check last measurement with all 4 corners)
        val measurementsNode = report.path("measurements")
        assertEquals(numMeasurements, measurementsNode.size())
        val lastMeas = measurementsNode.get(numMeasurements - 1)
        val expectedDriftedY = trueY + driftPerStepY * (numMeasurements - 1)
        assertEquals(numMeasurements - 1, lastMeas.path("id").asInt())
        assertEquals(trueX, lastMeas.path("odom").path("x").asDouble(), 1e-6)
        assertEquals(expectedDriftedY, lastMeas.path("odom").path("y").asDouble(), 1e-6)
        assertEquals(trueTheta, lastMeas.path("odom").path("theta").asDouble(), 1e-6)
        val visionNode = lastMeas.path("vision")
        assertEquals(4, visionNode.size(), "Expected 4 AprilTag corner measurements")
        for (cornerId in 0 until 4) {
            val v = visionNode.get(cornerId)
            assertEquals(0, v.path("cameraID").asInt())
            assertEquals(1, v.path("targetID").asInt())
            assertEquals(cornerId, v.path("targetCornerID").asInt())
            assertEquals(pixelSigma, v.path("pixelSigma").asDouble(), 1e-6)
            assertEquals(projectedCorners[cornerId].x, v.path("pixelX").asDouble(), 1e-4)
            assertEquals(projectedCorners[cornerId].y, v.path("pixelY").asDouble(), 1e-4)
        }

        // 4. Estimates round-trip (last estimate in Python matches Kotlin NTManager)
        val lastPyEst = report.path("estimates").get(numMeasurements - 1)
        val finalPose = latestEstimate.pose!!
        assertEquals(lastPyEst.path("id").asInt(), latestEstimate.id)
        assertEquals(lastPyEst.path("hasVision").asBoolean(), latestEstimate.hasVision)
        assertEquals(lastPyEst.path("x").asDouble(), finalPose.x, 1e-6)
        assertEquals(lastPyEst.path("y").asDouble(), finalPose.y, 1e-6)
        assertEquals(lastPyEst.path("theta").asDouble(), finalPose.rotation.radians, 1e-6)

        // 5. ParticleFilter accuracy check: estimate must beat drifted odometry significantly in Y
        val odomErrorY = abs(expectedDriftedY - trueY)
        val estimateErrorY = abs(finalPose.y - trueY)
        val estimateErrorX = abs(finalPose.x - trueX)
        assertTrue(
            estimateErrorY < odomErrorY * 0.5,
            "Expected PF Y error ($estimateErrorY m) to be < 50% of drifted odometry Y error ($odomErrorY m). " +
                "Final estimate: $finalPose"
        )
        assertTrue(
            estimateErrorX < 0.2,
            "Expected PF X error ($estimateErrorX m) to be < 0.2 m. Final estimate: $finalPose"
        )
    }

    private fun waitForEstimate(
        ntManager: NTManager,
        expectedId: Int,
        timeoutMs: Long,
        proc: Process,
        outputFuture: java.util.concurrent.CompletableFuture<String>
    ): PoseEstimate {
        val deadline = System.currentTimeMillis() + timeoutMs
        while (System.currentTimeMillis() < deadline) {
            ntManager.updateInputs()
            val est = ntManager.latestPoseEstimate
            if (est.pose != null && est.id == expectedId) {
                return est
            }
            if (!proc.isAlive) {
                val out = outputFuture.get(5, TimeUnit.SECONDS)
                throw AssertionError("Python worker exited early (code=${proc.exitValue()}) while waiting for estimate $expectedId:\n$out")
            }
            Thread.sleep(10)
        }
        throw AssertionError("Timed out after ${timeoutMs}ms waiting for PoseEstimate id=$expectedId")
    }

    /**
     * Projects the 4 AprilTag corners using the same convention as ParticleFilter's
     * `helpers.get_tag_corner_offset_T` and `compute_single_measurement_log_likelihoods`.
     */
    private fun projectTagCorners(
        robotPose: Pose2d,
        camTransform: Transform3d,
        tagPose: Pose3d,
        tagSize: Double,
        fx: Double,
        fy: Double,
        cx: Double,
        cy: Double
    ): List<TargetCorner> {
        val half = 0.5 * tagSize
        val localOffsets = listOf(
            Translation3d(0.0, -half, -half), // 0: Bottom Left
            Translation3d(0.0, half, -half),  // 1: Bottom Right
            Translation3d(0.0, half, half),   // 2: Top Right
            Translation3d(0.0, -half, half)   // 3: Top Left
        )
        val fieldToCam = Pose3d(robotPose).transformBy(camTransform)
        return localOffsets.map { offset ->
            val cornerField = tagPose.transformBy(Transform3d(offset, Rotation3d()))
            val cornerCam = cornerField.relativeTo(fieldToCam)
            // OpenCV coordinate convention used in ParticleFilter: X = -Y_cam, Y = -Z_cam, Z = X_cam
            val xCv = -cornerCam.y
            val yCv = -cornerCam.z
            val zCv = cornerCam.x
            val u = fx * (xCv / zCv) + cx
            val v = fy * (yCv / zCv) + cy
            TargetCorner(u, v)
        }
    }

    private fun findRepoRoot(): File {
        var dir: File? = File(System.getProperty("user.dir")).absoluteFile
        while (dir != null) {
            if (File(dir, "ParticleFilter/nt_manager.py").exists() && File(dir, "meanlib").exists()) {
                return dir
            }
            dir = dir.parentFile
        }
        error("Could not locate FRC2026 repository root from ${System.getProperty("user.dir")}")
    }

    private class StubCamera(
        override val cameraName: String,
        override val transform: Transform3d,
        matrix: Matrix<N3, N3>,
        dist: Matrix<N8, N1>
    ) : QuixVisionCamera {
        override val cameraSim: PhotonCameraSim
            get() = throw UnsupportedOperationException("Not used in NT test")
        override fun updateInputs() {}
        override val latestMeasurement: PipelineVisionPacket
            get() = PipelineVisionPacket(false, null, null, -1.0)
        override fun setPipelineIndex(index: Int) {}
        override val pipelineConfig: PipelineConfig
            get() = throw UnsupportedOperationException("Not used in NT test")
        override val cameraMatrix: Optional<Matrix<N3, N3>> = Optional.of(matrix)
        override val distCoeffs: Optional<Matrix<N8, N1>> = Optional.of(dist)
        override var allDataPopulated: Boolean = true
        override val isConnected: Boolean = true
    }
}
