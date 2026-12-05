package com.qianrushi.smartdrive.logging

import com.qianrushi.smartdrive.model.DriveLogSettings

data class DriveLogTelemetry(
    val timestampMs: Long,
    val throttlePercent: Int,
    val brakePercent: Int,
    val actualSpeedKmh: Int,
    val targetSpeedKmh: Int,
    val gear: String,
    val driveMode: String,
    val ackermannAngleDeg: Int,
    val targetAckermannAngleDeg: Int,
    val steeringWheelAngleX10: Int,
    val targetSteeringWheelAngleX10: Int,
    val event: String,
)

data class DriveLogFrame(
    val timestampMs: Long,
    val relativePath: String,
    val telemetry: DriveLogTelemetry,
    val byteCount: Int,
)

data class DriveLogExportSnapshot(
    val createdAtMs: Long,
    val startAtMs: Long,
    val endAtMs: Long,
    val settings: DriveLogSettings,
    val telemetry: List<DriveLogTelemetry>,
    val frames: List<DriveLogFrame>,
)

interface DriveLogStorage {
    suspend fun resetBuffer()
    suspend fun writeFrame(relativePath: String, jpeg: ByteArray)
    suspend fun deleteFrame(relativePath: String)
    suspend fun export(snapshot: DriveLogExportSnapshot): String
}

data class DriveLogPlaybackFrame(
    val timestampMs: Long,
    val offsetMs: Long,
    val relativePath: String,
    val throttlePercent: Int,
    val brakePercent: Int,
    val actualSpeedKmh: Int,
    val driveMode: String,
    val steeringWheelAngleDeg: Double,
)

interface DriveLogArchive {
    val frames: List<DriveLogPlaybackFrame>
    suspend fun readFrame(index: Int): ByteArray?
    fun close()
}

expect fun createDriveLogStorage(): DriveLogStorage

expect suspend fun openDriveLogArchive(path: String): DriveLogArchive

expect fun currentEpochMillis(): Long
