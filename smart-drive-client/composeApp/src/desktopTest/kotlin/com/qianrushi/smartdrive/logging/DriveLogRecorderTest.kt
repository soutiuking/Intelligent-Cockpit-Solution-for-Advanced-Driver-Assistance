package com.qianrushi.smartdrive.logging

import com.qianrushi.smartdrive.model.DriveLogCompression
import com.qianrushi.smartdrive.model.DriveLogSettings
import com.qianrushi.smartdrive.model.VehicleState
import kotlinx.coroutines.delay
import kotlinx.coroutines.runBlocking
import kotlinx.coroutines.withTimeout
import kotlin.test.Test
import kotlin.test.assertEquals
import kotlin.test.assertNotNull

class DriveLogRecorderTest {
    @Test
    fun normalizesConfigurableRetentionAndExportDuration() {
        assertEquals(
            DriveLogSettings(
                retentionMinutes = 60,
                exportMinutes = 60,
                compression = DriveLogCompression.Compact,
            ),
            DriveLogSettings(
                retentionMinutes = 90,
                exportMinutes = 80,
                compression = DriveLogCompression.Compact,
            ).normalized(),
        )
        assertEquals(1, DriveLogSettings(retentionMinutes = 0, exportMinutes = 0).normalized().exportMinutes)
    }

    @Test
    fun samplesFramesAtCompressionRateAndExportsRecentSnapshot() = runBlocking {
        val storage = FakeStorage()
        var now = 1_000_000L
        val recorder = DriveLogRecorder(storage) { now }
        try {
            eventually { recorder.status.value.recording }
            recorder.updateSettings(
                DriveLogSettings(
                    retentionMinutes = 30,
                    exportMinutes = 10,
                    compression = DriveLogCompression.Balanced,
                ),
            )
            val vehicle = VehicleState(
                mode = "智能驾驶",
                actualSpeed = 42,
                targetSpeed = 45,
                throttle = 31,
                brake = 4,
                wheelAngleKnown = true,
                wheelActualX10 = 123,
            )

            recorder.recordTelemetry(vehicle)
            recorder.recordFrame(byteArrayOf(1, 2, 3), vehicle)
            now += 100
            recorder.recordTelemetry(vehicle.copy(actualSpeed = 43))
            recorder.recordFrame(byteArrayOf(4, 5, 6), vehicle)
            now += 400
            recorder.recordFrame(byteArrayOf(7, 8, 9), vehicle)

            eventually { recorder.status.value.frameCount == 2 }
            recorder.exportRecent()
            eventually { storage.exported != null }

            val exported = assertNotNull(storage.exported)
            assertEquals(2, exported.frames.size)
            assertEquals(10, exported.settings.exportMinutes)
            assertEquals(1_000_000L, exported.startAtMs)
            assertEquals("智能驾驶", exported.frames.last().telemetry.driveMode)
            assertEquals(12.3, exported.frames.last().telemetry.steeringWheelAngleX10 / 10.0)
        } finally {
            recorder.close()
        }
    }
}

private class FakeStorage : DriveLogStorage {
    val frames = mutableMapOf<String, ByteArray>()
    var exported: DriveLogExportSnapshot? = null

    override suspend fun resetBuffer() {
        frames.clear()
    }

    override suspend fun writeFrame(relativePath: String, jpeg: ByteArray) {
        frames[relativePath] = jpeg
    }

    override suspend fun deleteFrame(relativePath: String) {
        frames.remove(relativePath)
    }

    override suspend fun export(snapshot: DriveLogExportSnapshot): String {
        exported = snapshot
        return "fake.zip"
    }
}

private suspend fun eventually(condition: () -> Boolean) {
    withTimeout(5_000) {
        while (!condition()) delay(10)
    }
}
