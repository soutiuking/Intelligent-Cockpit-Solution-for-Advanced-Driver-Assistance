package com.qianrushi.smartdrive.logging

import com.qianrushi.smartdrive.model.DriveLogCompression
import com.qianrushi.smartdrive.model.DriveLogSettings
import com.qianrushi.smartdrive.model.DriveLogStatus
import com.qianrushi.smartdrive.model.VehicleState
import kotlinx.coroutines.CancellationException
import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.Job
import kotlinx.coroutines.SupervisorJob
import kotlinx.coroutines.cancel
import kotlinx.coroutines.channels.BufferOverflow
import kotlinx.coroutines.channels.Channel
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.asStateFlow
import kotlinx.coroutines.launch

class DriveLogRecorder(
    private val storage: DriveLogStorage = createDriveLogStorage(),
    private val clock: () -> Long = ::currentEpochMillis,
) {
    companion object {
        const val MIN_RETENTION_MINUTES = 1
        const val MAX_RETENTION_MINUTES = 60
        private const val TELEMETRY_INTERVAL_MS = 100L
    }

    private val scope = CoroutineScope(SupervisorJob() + Dispatchers.Default)
    private val events = Channel<Event>(
        capacity = 96,
        onBufferOverflow = BufferOverflow.DROP_OLDEST,
    )
    private val _status = MutableStateFlow(DriveLogStatus())
    val status: StateFlow<DriveLogStatus> = _status.asStateFlow()
    private val worker: Job = scope.launch { runRecorder() }

    fun recordTelemetry(vehicle: VehicleState) {
        val timestamp = clock()
        events.trySend(Event.Telemetry(timestamp, vehicle.toTelemetry(timestamp)))
    }

    fun recordFrame(jpeg: ByteArray, vehicle: VehicleState) {
        val timestamp = clock()
        events.trySend(Event.Frame(timestamp, jpeg, vehicle.toTelemetry(timestamp)))
    }

    fun updateSettings(settings: DriveLogSettings) {
        events.trySend(Event.Settings(settings.normalized()))
    }

    fun exportRecent() {
        events.trySend(Event.Export)
    }

    fun clearError() {
        events.trySend(Event.ClearError)
    }

    fun close() {
        events.close()
        worker.cancel()
        scope.cancel()
    }

    private suspend fun runRecorder() {
        val telemetry = ArrayDeque<DriveLogTelemetry>()
        val frames = ArrayDeque<DriveLogFrame>()
        var settings = _status.value.settings.normalized()
        var lastTelemetryAt = Long.MIN_VALUE
        var lastFrameAt = Long.MIN_VALUE
        var frameSequence = 0L
        var storedBytes = 0L

        try {
            storage.resetBuffer()
            _status.value = _status.value.copy(recording = true, settings = settings)
        } catch (error: Throwable) {
            if (error is CancellationException) throw error
            _status.value = _status.value.copy(
                recording = false,
                error = "日志缓存初始化失败：${error.readableMessage()}",
            )
        }

        for (event in events) {
            try {
                when (event) {
                    is Event.Telemetry -> {
                        if (lastTelemetryAt == Long.MIN_VALUE ||
                            event.timestampMs - lastTelemetryAt >= TELEMETRY_INTERVAL_MS
                        ) {
                            telemetry.addLast(event.value)
                            lastTelemetryAt = event.timestampMs
                        }
                    }

                    is Event.Frame -> {
                        val frameIntervalMs = 1_000L / settings.compression.framesPerSecond
                        if (_status.value.recording &&
                            (lastFrameAt == Long.MIN_VALUE || event.timestampMs - lastFrameAt >= frameIntervalMs)
                        ) {
                            val relativePath = "frame_${event.timestampMs}_${frameSequence++}.jpg"
                            storage.writeFrame(relativePath, event.jpeg)
                            frames.addLast(
                                DriveLogFrame(
                                    timestampMs = event.timestampMs,
                                    relativePath = relativePath,
                                    telemetry = event.telemetry,
                                    byteCount = event.jpeg.size,
                                ),
                            )
                            lastFrameAt = event.timestampMs
                            storedBytes += event.jpeg.size
                        }
                    }

                    is Event.Settings -> settings = event.value
                    Event.Export -> {
                        if (!_status.value.exporting) {
                            val endAt = maxOf(
                                telemetry.lastOrNull()?.timestampMs ?: 0L,
                                frames.lastOrNull()?.timestampMs ?: 0L,
                                clock(),
                            )
                            val requestedStartAt = endAt - settings.exportMinutes * 60_000L
                            val selectedTelemetry = telemetry.filter { it.timestampMs >= requestedStartAt }
                            val selectedFrames = frames.filter { it.timestampMs >= requestedStartAt }
                            val firstAvailableAt = minOf(
                                selectedTelemetry.firstOrNull()?.timestampMs ?: Long.MAX_VALUE,
                                selectedFrames.firstOrNull()?.timestampMs ?: Long.MAX_VALUE,
                            )
                            val effectiveStartAt = if (firstAvailableAt == Long.MAX_VALUE) {
                                requestedStartAt
                            } else {
                                firstAvailableAt
                            }
                            val snapshot = DriveLogExportSnapshot(
                                createdAtMs = clock(),
                                startAtMs = effectiveStartAt,
                                endAtMs = endAt,
                                settings = settings,
                                telemetry = selectedTelemetry,
                                frames = selectedFrames,
                            )
                            _status.value = _status.value.copy(exporting = true, error = null)
                            val path = storage.export(snapshot)
                            _status.value = _status.value.copy(
                                exporting = false,
                                lastExportPath = path,
                            )
                        }
                    }

                    Event.ClearError -> _status.value = _status.value.copy(error = null)
                }

                val cutoff = clock() - settings.retentionMinutes * 60_000L
                while (telemetry.firstOrNull()?.timestampMs?.let { it < cutoff } == true) {
                    telemetry.removeFirst()
                }
                while (frames.firstOrNull()?.timestampMs?.let { it < cutoff } == true) {
                    val expired = frames.removeFirst()
                    storage.deleteFrame(expired.relativePath)
                    storedBytes -= expired.byteCount
                }
                val oldest = minOf(
                    telemetry.firstOrNull()?.timestampMs ?: Long.MAX_VALUE,
                    frames.firstOrNull()?.timestampMs ?: Long.MAX_VALUE,
                )
                val newest = maxOf(
                    telemetry.lastOrNull()?.timestampMs ?: 0L,
                    frames.lastOrNull()?.timestampMs ?: 0L,
                )
                _status.value = _status.value.copy(
                    settings = settings,
                    bufferedSeconds = if (oldest == Long.MAX_VALUE) 0 else ((newest - oldest) / 1_000L).coerceAtLeast(0),
                    frameCount = frames.size,
                    telemetryCount = telemetry.size,
                    storedBytes = storedBytes.coerceAtLeast(0),
                )
            } catch (error: Throwable) {
                if (error is CancellationException) throw error
                _status.value = _status.value.copy(
                    exporting = false,
                    error = "行车日志处理失败：${error.readableMessage()}",
                )
            }
        }
    }

    private sealed interface Event {
        data class Telemetry(
            val timestampMs: Long,
            val value: DriveLogTelemetry,
        ) : Event

        data class Frame(
            val timestampMs: Long,
            val jpeg: ByteArray,
            val telemetry: DriveLogTelemetry,
        ) : Event

        data class Settings(val value: DriveLogSettings) : Event
        data object Export : Event
        data object ClearError : Event
    }
}

fun DriveLogSettings.normalized(): DriveLogSettings {
    val retained = retentionMinutes.coerceIn(
        DriveLogRecorder.MIN_RETENTION_MINUTES,
        DriveLogRecorder.MAX_RETENTION_MINUTES,
    )
    return copy(
        retentionMinutes = retained,
        exportMinutes = exportMinutes.coerceIn(1, retained),
    )
}

private fun VehicleState.toTelemetry(timestampMs: Long): DriveLogTelemetry = DriveLogTelemetry(
    timestampMs = timestampMs,
    throttlePercent = throttle,
    brakePercent = brake,
    actualSpeedKmh = actualSpeed,
    targetSpeedKmh = targetSpeed,
    gear = actualGear,
    driveMode = mode,
    ackermannAngleDeg = actualAngle,
    targetAckermannAngleDeg = targetAngle,
    steeringWheelAngleX10 = wheelActualX10,
    targetSteeringWheelAngleX10 = wheelTargetX10,
    event = event,
)

private fun Throwable.readableMessage(): String =
    message?.trim()?.takeIf { it.isNotEmpty() } ?: this::class.simpleName ?: "未知错误"
