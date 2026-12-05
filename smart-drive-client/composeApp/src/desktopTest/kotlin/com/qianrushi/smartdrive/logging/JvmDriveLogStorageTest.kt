package com.qianrushi.smartdrive.logging

import com.qianrushi.smartdrive.model.DriveLogCompression
import com.qianrushi.smartdrive.model.DriveLogSettings
import kotlinx.coroutines.runBlocking
import java.nio.file.Files
import java.util.zip.ZipFile
import kotlin.io.path.createTempDirectory
import kotlin.test.Test
import kotlin.test.assertEquals
import kotlin.test.assertNotNull
import kotlin.test.assertTrue

class JvmDriveLogStorageTest {
    @Test
    fun exportsViewerTelemetryIndexAndJpeg() = runBlocking {
        val root = createTempDirectory("smart-drive-log-test")
        val storage = JvmDriveLogStorage(root.resolve("buffer"), root.resolve("exports"))
        try {
            storage.resetBuffer()
            val jpeg = byteArrayOf(0xFF.toByte(), 0xD8.toByte(), 1, 2, 0xFF.toByte(), 0xD9.toByte())
            storage.writeFrame("frame_1000_0.jpg", jpeg)
            val telemetry = DriveLogTelemetry(
                timestampMs = 1_000,
                throttlePercent = 25,
                brakePercent = 0,
                actualSpeedKmh = 30,
                targetSpeedKmh = 32,
                gear = "D",
                driveMode = "人驾",
                ackermannAngleDeg = 2,
                targetAckermannAngleDeg = 2,
                steeringWheelAngleX10 = 45,
                targetSteeringWheelAngleX10 = 45,
                event = "测试记录",
            )
            val exported = storage.export(
                DriveLogExportSnapshot(
                    createdAtMs = 2_000,
                    startAtMs = 0,
                    endAtMs = 2_000,
                    settings = DriveLogSettings(
                        retentionMinutes = 20,
                        exportMinutes = 20,
                        compression = DriveLogCompression.Compact,
                    ),
                    telemetry = listOf(telemetry),
                    frames = listOf(
                        DriveLogFrame(1_000, "frame_1000_0.jpg", telemetry, jpeg.size),
                    ),
                ),
            )

            assertTrue(Files.isRegularFile(java.nio.file.Path.of(exported)))
            ZipFile(exported).use { zip ->
                listOf(
                    "README.txt",
                    "manifest.json",
                    "telemetry.csv",
                    "frame_index.csv",
                    "viewer.html",
                    "frames/frame_1000_0.jpg",
                ).forEach { entry -> assertNotNull(zip.getEntry(entry), entry) }
                assertEquals(
                    jpeg.toList(),
                    zip.getInputStream(zip.getEntry("frames/frame_1000_0.jpg")).readBytes().toList(),
                )
                val csv = zip.getInputStream(zip.getEntry("telemetry.csv")).reader().readText()
                assertTrue(csv.contains("throttle_percent"))
                assertTrue(csv.contains("\"人驾\""))
            }

            val archive = openJvmDriveLogArchive(exported)
            try {
                assertEquals(1, archive.frames.size)
                val frame = archive.frames.single()
                assertEquals(1_000, frame.timestampMs)
                assertEquals(25, frame.throttlePercent)
                assertEquals(30, frame.actualSpeedKmh)
                assertEquals("人驾", frame.driveMode)
                assertEquals(4.5, frame.steeringWheelAngleDeg)
                assertEquals(jpeg.toList(), assertNotNull(archive.readFrame(0)).toList())
            } finally {
                archive.close()
            }
        } finally {
            root.toFile().deleteRecursively()
        }
    }
}
