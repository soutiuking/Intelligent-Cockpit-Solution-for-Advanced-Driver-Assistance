package com.qianrushi.smartdrive

import com.qianrushi.smartdrive.model.CameraProfile
import com.qianrushi.smartdrive.model.CameraStatus
import com.qianrushi.smartdrive.model.ControlAction
import com.qianrushi.smartdrive.model.ControlSource
import com.qianrushi.smartdrive.model.DashboardState
import com.qianrushi.smartdrive.model.DriveLogCompression
import com.qianrushi.smartdrive.model.DriveLogSettings
import com.qianrushi.smartdrive.model.DriveLogViewerState
import com.qianrushi.smartdrive.model.NetworkMode
import com.qianrushi.smartdrive.model.SteeringRangeMode
import com.qianrushi.smartdrive.model.VideoConnectionState
import com.qianrushi.smartdrive.model.VideoState
import com.qianrushi.smartdrive.network.DeviceApi
import com.qianrushi.smartdrive.network.MjpegReceiver
import com.qianrushi.smartdrive.network.decodeJpeg
import com.qianrushi.smartdrive.logging.DriveLogArchive
import com.qianrushi.smartdrive.logging.DriveLogRecorder
import com.qianrushi.smartdrive.logging.openDriveLogArchive
import kotlinx.coroutines.CancellationException
import kotlinx.coroutines.CoroutineStart
import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.Job
import kotlinx.coroutines.SupervisorJob
import kotlinx.coroutines.async
import kotlinx.coroutines.cancel
import kotlinx.coroutines.coroutineScope
import kotlinx.coroutines.delay
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.asStateFlow
import kotlinx.coroutines.flow.update
import kotlinx.coroutines.flow.collect
import kotlinx.coroutines.isActive
import kotlinx.coroutines.launch
import kotlin.math.abs

class SmartDriveController(
    private val api: DeviceApi = DeviceApi(),
    private val mjpeg: MjpegReceiver = MjpegReceiver(),
    private val driveLog: DriveLogRecorder = DriveLogRecorder(),
) {
    private val scope = CoroutineScope(SupervisorJob() + Dispatchers.Default)
    private val _dashboard = MutableStateFlow(DashboardState())
    val dashboard: StateFlow<DashboardState> = _dashboard.asStateFlow()

    private val _video = MutableStateFlow(VideoState())
    val video: StateFlow<VideoState> = _video.asStateFlow()

    private val _driveLogViewer = MutableStateFlow(DriveLogViewerState())
    val driveLogViewer: StateFlow<DriveLogViewerState> = _driveLogViewer.asStateFlow()

    private var telemetryJob: Job? = null
    private var diagnosticsJob: Job? = null
    private var cameraStatusJob: Job? = null
    private var videoJob: Job? = null
    private var commandJob: Job? = null
    private var startupJob: Job? = null
    private var driveLogArchive: DriveLogArchive? = null
    private var driveLogOpenJob: Job? = null
    private var driveLogFrameJob: Job? = null
    private var driveLogPlaybackJob: Job? = null
    private var driveLogViewerGeneration = 0L
    private var running = false
    private var videoWanted = true
    private var networkRevision = 0L

    init {
        scope.launch {
            driveLog.status.collect { status ->
                _dashboard.update { it.copy(driveLog = status) }
            }
        }
    }

    fun start() {
        if (running) return
        running = true
        startAutoDetection()
    }

    fun refreshNetwork() {
        videoWanted = true
        if (!running) {
            start()
            return
        }

        networkRevision++
        cancelNetworkJobs()
        _dashboard.update {
            DashboardState(
                networkMode = it.networkMode,
                safetyConfirmed = it.safetyConfirmed,
                diagnosticsExpanded = it.diagnosticsExpanded,
                driveLog = it.driveLog,
                notice = "正在刷新 Wi-Fi 并重新探测设备",
            )
        }
        _video.value = VideoState(
            connection = VideoConnectionState.Connecting,
            message = "Wi-Fi 已更新，正在重新探测摄像头",
        )
        startAutoDetection()
    }

    fun notifyWifiSelectionStarted() {
        _dashboard.update {
            it.copy(notice = "请在系统 Wi-Fi 面板中选择设备热点，返回软件后会自动刷新")
        }
    }

    fun notifyWifiSelectionFailed() {
        _dashboard.update {
            it.copy(notice = "无法打开系统 Wi-Fi 面板，请手动连接热点后点击“刷新连接”")
        }
    }

    fun stop() {
        if (!running) return
        running = false
        networkRevision++
        cancelNetworkJobs()
        _video.update {
            it.copy(connection = VideoConnectionState.Stopped, message = "应用已进入后台")
        }
    }

    private fun cancelNetworkJobs() {
        startupJob?.cancel()
        telemetryJob?.cancel()
        diagnosticsJob?.cancel()
        cameraStatusJob?.cancel()
        videoJob?.cancel()
        commandJob?.cancel()
        startupJob = null
        telemetryJob = null
        diagnosticsJob = null
        cameraStatusJob = null
        videoJob = null
        commandJob = null
    }

    fun dispose() {
        stop()
        closeDriveLogViewer()
        api.close()
        mjpeg.close()
        driveLog.close()
        scope.cancel()
    }

    fun setNetworkMode(mode: NetworkMode) {
        val detectionInProgress = startupJob?.isActive == true
        if (_dashboard.value.networkMode == mode && !detectionInProgress) return
        val wasRunning = running
        stop()
        _dashboard.update {
            DashboardState(
                networkMode = mode,
                safetyConfirmed = it.safetyConfirmed,
                driveLog = it.driveLog,
                notice = "已切换到${mode.label}",
            )
        }
        _video.value = VideoState(message = "等待连接 ${mode.streamUrl}")
        if (wasRunning) {
            running = true
            startNetworkJobs(networkRevision)
        }
    }

    fun setSafetyConfirmed(confirmed: Boolean) {
        _dashboard.update { it.copy(safetyConfirmed = confirmed) }
    }

    fun setDiagnosticsExpanded(expanded: Boolean) {
        _dashboard.update { it.copy(diagnosticsExpanded = expanded) }
    }

    fun clearNotice() {
        _dashboard.update { it.copy(notice = null) }
    }

    fun setLogRetentionMinutes(minutes: Int) {
        val current = _dashboard.value.driveLog.settings
        driveLog.updateSettings(
            current.copy(
                retentionMinutes = minutes,
                exportMinutes = current.exportMinutes.coerceAtMost(minutes.coerceAtLeast(1)),
            ),
        )
    }

    fun setLogExportMinutes(minutes: Int) {
        val current = _dashboard.value.driveLog.settings
        driveLog.updateSettings(current.copy(exportMinutes = minutes))
    }

    fun setLogCompression(compression: DriveLogCompression) {
        val current: DriveLogSettings = _dashboard.value.driveLog.settings
        driveLog.updateSettings(current.copy(compression = compression))
    }

    fun exportDriveLog() {
        driveLog.exportRecent()
    }

    fun openExportedDriveLog() {
        val path = _dashboard.value.driveLog.lastExportPath
        if (path.isNullOrBlank()) {
            _dashboard.update { it.copy(notice = "请先导出一份行车记录") }
            return
        }

        closeDriveLogViewer()
        val generation = driveLogViewerGeneration
        _driveLogViewer.value = DriveLogViewerState(
            visible = true,
            loading = true,
            archivePath = path,
        )
        driveLogOpenJob = scope.launch {
            try {
                val archive = openDriveLogArchive(path)
                if (generation != driveLogViewerGeneration) {
                    archive.close()
                    return@launch
                }
                driveLogArchive = archive
                val frames = archive.frames
                _driveLogViewer.update {
                    it.copy(
                        loading = frames.isNotEmpty(),
                        frameCount = frames.size,
                        durationMs = frames.lastOrNull()?.offsetMs ?: 0,
                        error = if (frames.isEmpty()) "该记录没有可回放的画面帧" else null,
                    )
                }
                if (frames.isNotEmpty()) requestDriveLogFrame(0, generation)
            } catch (cancelled: CancellationException) {
                throw cancelled
            } catch (error: Throwable) {
                if (generation == driveLogViewerGeneration) {
                    _driveLogViewer.update {
                        it.copy(loading = false, error = "打开记录失败：${error.readableMessage()}")
                    }
                }
            }
        }
    }

    fun seekDriveLogFrame(index: Int) {
        stopDriveLogPlayback()
        requestDriveLogFrame(index, driveLogViewerGeneration)
    }

    fun toggleDriveLogPlayback() {
        if (driveLogPlaybackJob?.isActive == true) {
            stopDriveLogPlayback()
            return
        }
        val archive = driveLogArchive ?: return
        if (archive.frames.size < 2) return
        if (_driveLogViewer.value.currentIndex >= archive.frames.lastIndex) {
            requestDriveLogFrame(0, driveLogViewerGeneration)
        }
        val generation = driveLogViewerGeneration
        _driveLogViewer.update { it.copy(playing = true) }
        driveLogPlaybackJob = scope.launch {
            try {
                while (isActive && generation == driveLogViewerGeneration) {
                    val current = _driveLogViewer.value.currentIndex
                    val next = current + 1
                    if (next > archive.frames.lastIndex) break
                    val delayMs = (archive.frames[next].offsetMs - archive.frames[current].offsetMs)
                        .coerceIn(50L, 2_000L)
                    delay(delayMs)
                    requestDriveLogFrame(next, generation)
                }
            } finally {
                if (generation == driveLogViewerGeneration) {
                    _driveLogViewer.update { it.copy(playing = false) }
                }
            }
        }
    }

    fun closeDriveLogViewer() {
        driveLogViewerGeneration++
        driveLogOpenJob?.cancel()
        driveLogFrameJob?.cancel()
        driveLogPlaybackJob?.cancel()
        driveLogOpenJob = null
        driveLogFrameJob = null
        driveLogPlaybackJob = null
        driveLogArchive?.close()
        driveLogArchive = null
        _driveLogViewer.value = DriveLogViewerState()
    }

    private fun stopDriveLogPlayback() {
        driveLogPlaybackJob?.cancel()
        driveLogPlaybackJob = null
        _driveLogViewer.update { it.copy(playing = false) }
    }

    private fun requestDriveLogFrame(index: Int, generation: Long) {
        val archive = driveLogArchive ?: return
        if (archive.frames.isEmpty()) return
        val safeIndex = index.coerceIn(0, archive.frames.lastIndex)
        val frame = archive.frames[safeIndex]
        driveLogFrameJob?.cancel()
        _driveLogViewer.update {
            it.copy(
                loading = true,
                currentIndex = safeIndex,
                positionMs = frame.offsetMs,
                actualSpeedKmh = frame.actualSpeedKmh,
                throttlePercent = frame.throttlePercent,
                brakePercent = frame.brakePercent,
                driveMode = frame.driveMode,
                steeringWheelAngleDeg = frame.steeringWheelAngleDeg,
                error = null,
            )
        }
        driveLogFrameJob = scope.launch {
            try {
                val jpeg = archive.readFrame(safeIndex) ?: error("记录画面缺失")
                val image = decodeJpeg(jpeg) ?: error("记录画面解码失败")
                if (generation == driveLogViewerGeneration && driveLogArchive === archive) {
                    _driveLogViewer.update { it.copy(image = image, loading = false) }
                }
            } catch (cancelled: CancellationException) {
                throw cancelled
            } catch (error: Throwable) {
                if (generation == driveLogViewerGeneration && driveLogArchive === archive) {
                    _driveLogViewer.update { it.copy(loading = false, error = error.readableMessage()) }
                }
            }
        }
    }

    fun clearDriveLogError() {
        driveLog.clearError()
    }

    fun reconnectVideo() {
        videoWanted = true
        videoJob?.cancel()
        if (running && startupJob?.isActive != true) startVideo(networkRevision)
    }

    fun stopVideo() {
        videoWanted = false
        videoJob?.cancel()
        videoJob = null
        _video.update {
            it.copy(image = null, connection = VideoConnectionState.Stopped, message = "画面已关闭")
        }
    }

    fun setCameraProfile(profile: CameraProfile) {
        if (_dashboard.value.profileChanging || _dashboard.value.camera.profile == profile) return
        scope.launch {
            _dashboard.update { it.copy(profileChanging = true, notice = "正在切换到${profile.label}档") }
            val revision = networkRevision
            val mode = _dashboard.value.networkMode
            val shouldRestartVideo = running && videoWanted
            val previousVideoJob = videoJob
            videoJob = null
            previousVideoJob?.cancel()
            previousVideoJob?.join()
            if (shouldRestartVideo) {
                _video.update {
                    it.copy(
                        connection = VideoConnectionState.Reconnecting,
                        message = "正在释放视频连接并切换到${profile.label}档",
                    )
                }
            }
            try {
                val changed = api.setCameraProfile(mode, profile)
                _dashboard.update {
                    it.copy(
                        camera = it.camera.copy(
                            profile = changed.profile,
                            frameWidth = changed.frameWidth,
                            frameHeight = changed.frameHeight,
                            jpegQuality = changed.jpegQuality,
                            psram = changed.psram,
                        ),
                        profileChanging = false,
                        notice = "画质已切换：${changed.profile.label} ${changed.frameWidth}×${changed.frameHeight}",
                    )
                }
            } catch (cancelled: CancellationException) {
                throw cancelled
            } catch (error: Throwable) {
                _dashboard.update {
                    it.copy(profileChanging = false, notice = error.message ?: "画质切换失败")
                }
            } finally {
                if (
                    shouldRestartVideo &&
                    running &&
                    videoWanted &&
                    revision == networkRevision &&
                    _dashboard.value.networkMode == mode
                ) {
                    startVideo(revision)
                }
            }
        }
    }

    fun performAction(action: ControlAction) {
        val snapshot = _dashboard.value
        if (snapshot.busyAction != null) {
            if (action != ControlAction.EmergencyStop) return
            // 急停优先于任何尚在等待 HTTP 响应的普通操作。
            commandJob?.cancel()
            _dashboard.update { it.copy(busyAction = null) }
        }
        val deniedReason = actionDeniedReason(snapshot, action)
        if (deniedReason != null) {
            _dashboard.update { it.copy(notice = deniedReason) }
            return
        }

        commandJob = scope.launch {
            _dashboard.update { it.copy(busyAction = action, notice = "正在执行：${action.label}") }
            try {
                val mode = _dashboard.value.networkMode
                api.sendAction(mode, action)
                delay(80)
                val state = api.getVehicleState(mode)
                _dashboard.update {
                    it.copy(
                        vehicle = state,
                        controlConnected = true,
                        busyAction = null,
                        notice = state.event,
                    )
                }
            } catch (cancelled: CancellationException) {
                throw cancelled
            } catch (error: Throwable) {
                _dashboard.update {
                    it.copy(
                        busyAction = null,
                        notice = "${action.label}请求状态未知：${error.message ?: "通信失败"}。请先查看当前模式，不要盲目重试。",
                    )
                }
            }
        }
    }

    private fun startAutoDetection() {
        val revision = networkRevision
        val preferredMode = _dashboard.value.networkMode
        _video.update {
            it.copy(
                image = null,
                connection = VideoConnectionState.Connecting,
                message = "正在探测摄像头网络：${NetworkMode.entries.joinToString { mode -> "${mode.cameraBaseUrl}/status" }}",
            )
        }
        startupJob = scope.launch {
            val probes = probeNetworkModes()
            if (!isActive || !running || revision != networkRevision) return@launch

            val selectedProbe = probes.firstOrNull {
                it.mode == preferredMode && it.status?.cameraAvailable == true
            } ?: probes.firstOrNull {
                it.status?.cameraAvailable == true
            } ?: probes.firstOrNull {
                it.mode == preferredMode && it.status != null
            } ?: probes.firstOrNull { it.status != null }
            val selectedMode = selectedProbe?.mode ?: preferredMode
            val selectedStatus = selectedProbe?.status
            val failedSummary = probes.joinToString("；") { probe ->
                "${probe.mode.shortLabel}：${probe.error ?: "未返回摄像头状态"}"
            }

            _dashboard.update { current ->
                if (!running || revision != networkRevision) {
                    current
                } else {
                    current.copy(
                        networkMode = selectedMode,
                        camera = selectedStatus ?: current.camera,
                        cameraConnected = selectedStatus?.cameraAvailable == true,
                        notice = if (selectedProbe != null) {
                            "已自动识别：${selectedMode.label}"
                        } else {
                            "摄像头网络探测失败，将按${selectedMode.shortLabel}重试。$failedSummary"
                        },
                    )
                }
            }
            if (!isActive || !running || revision != networkRevision) return@launch

            if (videoWanted) {
                _video.value = VideoState(
                    connection = VideoConnectionState.Connecting,
                    message = "准备连接 ${selectedMode.streamUrl}",
                )
            } else {
                _video.update {
                    it.copy(
                        image = null,
                        connection = VideoConnectionState.Stopped,
                        message = "画面已关闭",
                    )
                }
            }
            startupJob = null
            startNetworkJobs(revision)
        }
    }

    private suspend fun probeNetworkModes(): List<NetworkProbe> = coroutineScope {
        NetworkMode.entries.map { mode ->
            async {
                try {
                    NetworkProbe(mode = mode, status = api.getCameraStatus(mode))
                } catch (cancelled: CancellationException) {
                    throw cancelled
                } catch (error: Throwable) {
                    NetworkProbe(mode = mode, error = error.readableMessage())
                }
            }
        }.map { probe -> probe.await() }
    }

    private fun startNetworkJobs(revision: Long) {
        if (!running || revision != networkRevision) return
        startTelemetry(revision)
        startDiagnostics(revision)
        startCameraStatus(revision)
        if (videoWanted) startVideo(revision)
    }

    private fun startTelemetry(revision: Long) {
        telemetryJob = scope.launch {
            var failures = 0
            while (isActive && running && revision == networkRevision) {
                val mode = _dashboard.value.networkMode
                try {
                    val vehicle = api.getVehicleState(mode)
                    failures = 0
                    _dashboard.update {
                        if (revision == networkRevision && it.networkMode == mode) {
                            it.copy(vehicle = vehicle, controlConnected = true)
                        } else {
                            it
                        }
                    }
                    driveLog.recordTelemetry(vehicle)
                } catch (cancelled: CancellationException) {
                    throw cancelled
                } catch (_: Throwable) {
                    failures++
                    if (failures >= 3) {
                        _dashboard.update {
                            if (revision != networkRevision || it.networkMode != mode) return@update it
                            it.copy(
                                controlConnected = false,
                                vehicle = it.vehicle.copy(
                                    wheelOnline = false,
                                    wheelLink = "软件通信中断",
                                    carKnown = false,
                                    carOnline = false,
                                    carLink = "未知",
                                ),
                            )
                        }
                    }
                }
                delay(50)
            }
        }
    }

    private fun startDiagnostics(revision: Long) {
        diagnosticsJob = scope.launch {
            while (isActive && running && revision == networkRevision) {
                if (_dashboard.value.diagnosticsExpanded) {
                    val mode = _dashboard.value.networkMode
                    try {
                        val diagnostics = api.getDiagnostics(mode)
                        _dashboard.update {
                            if (revision == networkRevision && it.networkMode == mode) {
                                it.copy(diagnostics = diagnostics)
                            } else {
                                it
                            }
                        }
                    } catch (cancelled: CancellationException) {
                        throw cancelled
                    } catch (_: Throwable) {
                        // 诊断信息是辅助数据，下一轮继续尝试即可。
                    }
                }
                delay(1_000)
            }
        }
    }

    private fun startCameraStatus(revision: Long) {
        cameraStatusJob = scope.launch {
            var consecutiveFailures = 0
            while (isActive && running && revision == networkRevision) {
                val mode = _dashboard.value.networkMode
                try {
                    val status = api.getCameraStatus(mode)
                    consecutiveFailures = 0
                    _dashboard.update {
                        if (revision == networkRevision && it.networkMode == mode) {
                            it.copy(camera = status, cameraConnected = status.cameraAvailable)
                        } else {
                            it
                        }
                    }
                } catch (cancelled: CancellationException) {
                    throw cancelled
                } catch (_: Throwable) {
                    consecutiveFailures++
                    _dashboard.update {
                        if (revision == networkRevision && it.networkMode == mode) {
                            it.copy(cameraConnected = false)
                        } else {
                            it
                        }
                    }

                    if (consecutiveFailures >= 2) {
                        // 当前地址不可达时才探测备用拓扑。失败后重新计数，使无设备时
                        // 备用探测间隔约为 4 秒，避免两个离线地址被持续高频请求。
                        consecutiveFailures = 0
                        val alternateMode = NetworkMode.entries.firstOrNull { it != mode }
                        if (alternateMode != null) {
                            val alternateStatus = try {
                                api.getCameraStatus(alternateMode)
                            } catch (cancelled: CancellationException) {
                                throw cancelled
                            } catch (_: Throwable) {
                                null
                            }

                            if (
                                alternateStatus?.cameraAvailable == true &&
                                running &&
                                revision == networkRevision &&
                                _dashboard.value.networkMode == mode
                            ) {
                                scheduleAutomaticNetworkSwitch(
                                    expectedRevision = revision,
                                    previousMode = mode,
                                    newMode = alternateMode,
                                    cameraStatus = alternateStatus,
                                )
                                // 切换任务不能取消正在执行的 cameraStatusJob；让本任务
                                // 自然退出，新拓扑会启动自己的状态轮询任务。
                                return@launch
                            }
                        }
                    }
                }
                delay(2_000)
            }
        }
    }

    private fun scheduleAutomaticNetworkSwitch(
        expectedRevision: Long,
        previousMode: NetworkMode,
        newMode: NetworkMode,
        cameraStatus: CameraStatus,
    ) {
        if (
            !running ||
            expectedRevision != networkRevision ||
            _dashboard.value.networkMode != previousMode
        ) {
            return
        }

        // LAZY 可保证 startupJob 先被登记。手动切换调用 stop() 时就能取消本任务，
        // revision 和当前模式检查则防止探测响应晚到后覆盖用户选择。
        val switchJob = scope.launch(start = CoroutineStart.LAZY) {
            if (
                !isActive ||
                !running ||
                expectedRevision != networkRevision ||
                _dashboard.value.networkMode != previousMode
            ) {
                return@launch
            }

            val nextRevision = expectedRevision + 1
            networkRevision = nextRevision

            val obsoleteJobs = listOfNotNull(
                telemetryJob,
                diagnosticsJob,
                videoJob,
                commandJob,
            )
            obsoleteJobs.forEach { it.cancel() }
            telemetryJob = null
            diagnosticsJob = null
            videoJob = null
            commandJob = null
            obsoleteJobs.forEach { it.join() }

            _dashboard.update { current ->
                if (
                    !running ||
                    networkRevision != nextRevision ||
                    current.networkMode != previousMode
                ) {
                    current
                } else {
                    current.copy(
                        networkMode = newMode,
                        camera = cameraStatus,
                        cameraConnected = true,
                        controlConnected = false,
                        busyAction = null,
                        notice = "已自动切换到${newMode.label}",
                    )
                }
            }

            if (
                !isActive ||
                !running ||
                networkRevision != nextRevision ||
                _dashboard.value.networkMode != newMode
            ) {
                return@launch
            }

            if (videoWanted) {
                _video.value = VideoState(
                    connection = VideoConnectionState.Connecting,
                    message = "已发现摄像头，准备连接 ${newMode.streamUrl}",
                )
            } else {
                _video.update {
                    it.copy(
                        image = null,
                        connection = VideoConnectionState.Stopped,
                        message = "画面已关闭",
                    )
                }
            }
            startNetworkJobs(nextRevision)
        }
        startupJob = switchJob
        switchJob.start()
    }

    private fun startVideo(revision: Long) {
        videoJob?.cancel()
        val mode = _dashboard.value.networkMode
        val url = mode.streamUrl
        videoJob = scope.launch {
            mjpeg.run(
                url = url,
                onConnection = { connection, message ->
                    if (revision == networkRevision && _dashboard.value.networkMode == mode) {
                        _video.update { it.copy(connection = connection, message = message) }
                    }
                },
                onFrame = { image ->
                    if (revision == networkRevision && _dashboard.value.networkMode == mode) {
                        _video.update {
                            it.copy(
                                image = image,
                                connection = VideoConnectionState.Streaming,
                                message = "视频已连接：$url",
                            )
                        }
                    }
                },
                onMetrics = { metrics ->
                    if (revision == networkRevision && _dashboard.value.networkMode == mode) {
                        _video.update { it.copy(metrics = metrics) }
                    }
                },
                onJpeg = { jpeg ->
                    if (revision == networkRevision && _dashboard.value.networkMode == mode) {
                        driveLog.recordFrame(jpeg, _dashboard.value.vehicle)
                    }
                },
            )
        }
    }
}

private data class NetworkProbe(
    val mode: NetworkMode,
    val status: CameraStatus? = null,
    val error: String? = null,
)

private fun Throwable.readableMessage(): String =
    message?.trim()?.takeIf { it.isNotEmpty() } ?: this::class.simpleName ?: "未知错误"

fun actionDeniedReason(state: DashboardState, action: ControlAction): String? {
    if (!state.controlConnected) return "ESP8266 控制端未连接"
    val mode = state.vehicle.mode
    val safe = state.safetyConfirmed
    return when (action) {
        ControlAction.Connect ->
            if (mode != "人驾") "仅人驾空闲状态可以重新建立链路" else null
        ControlAction.Takeover -> when {
            !safe -> "请先完成安全确认"
            mode != "人驾" -> "当前不是人驾空闲状态"
            !state.vehicle.wheelOnline -> "ESP32-S3 当前离线"
            state.vehicle.controlSource == ControlSource.ExternalController &&
                !state.vehicle.externalControllerOnline -> "外部电位器控制器尚未连接"
            else -> null
        }
        ControlAction.Confirm -> when {
            !safe -> "请先完成安全确认"
            mode != "等待网页确认" || !state.vehicle.takeoverPending -> "当前没有待网页确认的接管请求"
            else -> null
        }
        ControlAction.AssistAccept -> when {
            !safe -> "接受辅助驾驶前必须完成安全确认"
            mode != "等待网页确认" || !state.vehicle.assistPending -> "当前没有方向盘端发起的辅助驾驶申请"
            else -> null
        }
        ControlAction.AssistReject ->
            if (mode != "等待网页确认" || !state.vehicle.assistPending) "当前没有方向盘端发起的辅助驾驶申请" else null
        ControlAction.Release ->
            if (mode == "人驾" || mode == "急停" || mode == "等待机械零点确认") "当前不能请求停止控制" else null
        ControlAction.EmergencyStop -> null
        ControlAction.Recover -> when {
            !safe -> "恢复人驾前必须完成安全确认"
            mode != "急停" -> "当前不在急停状态"
            else -> null
        }
        ControlAction.OriginSet -> when {
            !safe -> "请先完成安全确认"
            mode != "人驾" -> "仅人驾空闲状态可设置机械零点"
            !state.vehicle.wheelOnline -> "ESP32-S3 当前离线"
            !state.vehicle.carKnown -> "车辆状态未知，不能设置机械零点"
            state.vehicle.actualSpeed != 0 || state.vehicle.actualGear != "N" -> "请先停车并挂 N 挡"
            else -> null
        }
        ControlAction.SelectFixedSource ->
            if (state.vehicle.controlSource == ControlSource.FixedDemo) "当前已选择固定示例程序" else null
        ControlAction.SelectExternalSource ->
            if (state.vehicle.controlSource == ControlSource.ExternalController) "当前已选择外部电位器控制器" else null
        ControlAction.SteeringRangeNormal, ControlAction.SteeringRangeDemo -> {
            val requested = if (action == ControlAction.SteeringRangeDemo) {
                SteeringRangeMode.Demo
            } else {
                SteeringRangeMode.Normal
            }
            when {
                !safe -> "请先完成安全确认"
                state.vehicle.steeringRangeSetPending -> "方向盘端正在处理上一条范围配置"
                mode != "人驾" -> "仅人驾空闲状态可以切换转向范围"
                !state.vehicle.wheelOnline -> "ESP32-S3 当前离线"
                state.vehicle.actualSpeed != 0 || state.vehicle.actualGear != "N" -> "请先停车并挂 N 挡"
                !state.vehicle.wheelAngleKnown -> "方向盘角度未知，不能切换转向范围"
                abs(state.vehicle.wheelActualX10) > 100 -> "请先将方向盘回中到 ±10° 内"
                state.vehicle.steeringRangeMode == requested -> "当前已经是${requested.label}"
                else -> null
            }
        }
        ControlAction.DemoStart -> when {
            !safe -> "开始示例前必须完成安全确认"
            state.vehicle.controlSource != ControlSource.FixedDemo -> "请先选择固定示例程序"
            mode != "智能驾驶" -> "请先完成接管确认"
            else -> null
        }
        ControlAction.DemoStop -> when {
            state.vehicle.controlSource != ControlSource.FixedDemo -> "当前来源不是固定示例程序"
            mode != "智能驾驶" -> "当前未运行智能驾驶"
            else -> null
        }
    }
}

fun externalControllerNextStep(state: DashboardState): String {
    val vehicle = state.vehicle
    return when {
        !state.controlConnected ->
            "第 1 步：让手机或电脑连接控制网络，并点击“刷新连接”，直到 ESP8266 控制端在线。"
        vehicle.controlSource != ControlSource.ExternalController ->
            "第 1 步：点击“选择电位器控制器”。切换来源时，ESP8266 会先安全释放原有智能驾驶。"
        !vehicle.externalControllerOnline ->
            "第 2 步：让电位器控制器连接 ${vehicle.controllerSsid}。此处变为绿色，且接收帧数持续增加后再继续。"
        !state.safetyConfirmed && vehicle.mode != "智能驾驶" ->
            "第 3 步：在下方勾选“我确认在安全台架或仿真环境中操作”。"
        vehicle.mode == "人驾" ->
            "第 4 步：松开所有按键，再点击“请求接管”；也可单独按一次控制器油门或刹车发起请求。"
        vehicle.mode == "等待网页确认" && vehicle.takeoverPending ->
            "第 5 步：点击下方“驾驶员确认”。确认后还不能操作，继续等待方向盘端确认。"
        vehicle.mode == "等待网页确认" && vehicle.assistPending ->
            "方向盘端发起了辅助驾驶申请：完成安全确认后，选择“接受辅助驾驶”或“拒绝辅助驾驶”。"
        vehicle.mode == "等待网页确认" ->
            "正在等待 ESP8266 收到待确认请求，请保持控制器在线，不要同时踩下两个踏板。"
        vehicle.mode == "等待GPIO37" ->
            "第 6 步：在方向盘端按一次 GPIO37 做本地确认；此时电位器输入仍不会控制车辆。"
        vehicle.mode == "等待控制就绪" || vehicle.mode == "等待首帧执行" ->
            "第 7 步：保持控制器在线并等待状态自动进入“智能驾驶”，不要重复按接管键。"
        vehicle.mode == "智能驾驶" ->
            "控制已生效：电位器控制转角，油门提高目标速度，刹车降低目标速度；双踏板会立即停车，持续 3 秒才切回人驾。"
        vehicle.mode == "等待人驾接管" ->
            "正在安全切回人驾。最近原因：${vehicle.lastManualCause}"
        vehicle.mode.contains("急停") ->
            "当前处于${vehicle.mode}；排除危险后完成安全确认，再按“恢复人驾”。"
        else ->
            "当前状态为“${vehicle.mode}”，请保持控制器在线，并按“当前事件”的提示继续。"
    }
}
