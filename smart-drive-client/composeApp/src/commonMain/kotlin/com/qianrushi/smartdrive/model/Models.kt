package com.qianrushi.smartdrive.model

import androidx.compose.ui.graphics.ImageBitmap

enum class NetworkMode(
    val label: String,
    val shortLabel: String,
    val wifiSsid: String,
    val cameraBaseUrl: String,
    val streamUrl: String,
    val controlBaseUrl: String,
) {
    CameraHotspot(
        label = "ESP32-CAM 热点（推荐）",
        shortLabel = "摄像头热点",
        wifiSsid = "ESP32-CAM-VIDEO",
        cameraBaseUrl = "http://192.168.8.1",
        streamUrl = "http://192.168.8.1:81/stream",
        controlBaseUrl = "http://192.168.8.250",
    ),
    ControllerHotspot(
        label = "ESP8266 热点（兼容）",
        shortLabel = "8266 热点",
        wifiSsid = "ESP8266-SMART-DRIVE",
        cameraBaseUrl = "http://192.168.4.250",
        streamUrl = "http://192.168.4.250:81/stream",
        controlBaseUrl = "http://192.168.4.1",
    ),
}

enum class ControlSource(
    val wireValue: String,
    val label: String,
) {
    FixedDemo("fixed", "固定示例程序"),
    ExternalController("external", "外部电位器控制器");

    companion object {
        fun fromWireValue(value: String?): ControlSource =
            entries.firstOrNull { it.wireValue == value } ?: FixedDemo
    }
}

enum class SteeringRangeMode(
    val wireValue: String,
    val totalDegrees: Int,
    val label: String,
) {
    Normal("normal", 1440, "正常 1440°"),
    Demo("demo", 720, "演示 720°");

    companion object {
        fun fromWireValue(value: String?, degrees: Int): SteeringRangeMode = when {
            value == Demo.wireValue || degrees == Demo.totalDegrees -> Demo
            else -> Normal
        }
    }
}

enum class CameraProfile(
    val id: String,
    val label: String,
    val resolution: String,
    val jpegQuality: Int,
) {
    Smooth("smooth", "流畅", "320×240", 18),
    Balanced("balanced", "均衡", "400×296", 16),
    Clear("clear", "清晰", "640×480", 12);

    companion object {
        fun fromId(id: String?): CameraProfile = entries.firstOrNull { it.id == id } ?: Balanced
    }
}

data class VehicleState(
    val wheelOnline: Boolean = false,
    val wheelLink: String = "检测中",
    val carKnown: Boolean = false,
    val carOnline: Boolean = false,
    val carLink: String = "未知",
    val firmware: String = "--",
    val mode: String = "读取中",
    val controlSource: ControlSource = ControlSource.FixedDemo,
    val controlSourceName: String = ControlSource.FixedDemo.label,
    val externalControllerOnline: Boolean = false,
    val externalControllerLink: String = "等待连接",
    val externalControllerAgeMs: Long = -1,
    val externalControllerPackets: Long = 0,
    val controllerUdpEndpoint: String = "192.168.4.1:4210",
    val controllerSsid: String = "ESP8266-SMART-DRIVE",
    val takeoverPending: Boolean = false,
    val assistPending: Boolean = false,
    val lastManualCause: String = "尚未发生人驾切换",
    val steeringRangeMode: SteeringRangeMode = SteeringRangeMode.Normal,
    val steeringRangeDegrees: Int = SteeringRangeMode.Normal.totalDegrees,
    val steeringRangeName: String = SteeringRangeMode.Normal.label,
    val steeringRangeSetPending: Boolean = false,
    val steeringRangeSetResult: Int = 255,
    val actualSpeed: Int = 0,
    val targetSpeed: Int = 0,
    val actualGear: String = "N",
    val actualAngle: Int = 0,
    val targetAngle: Int = 0,
    val throttle: Int = 0,
    val brake: Int = 0,
    val wheelAngleKnown: Boolean = false,
    val wheelActualX10: Int = 0,
    val wheelTargetX10: Int = 0,
    val showIdeal: Boolean = false,
    val event: String = "等待设备连接",
    val ack: Int = 255,
)

data class Diagnostics(
    val fault: Long = 0,
    val releaseReason: Long = 0,
    val lastType: Long = 0,
    val rxFrames: Long = 0,
    val crcErrors: Long = 0,
    val readyCount: Long = 0,
    val controlCount: Long = 0,
    val maxGapMs: Long = 0,
    val ackTimeouts: Long = 0,
    val sendErrors: Long = 0,
    val retry: Long = 0,
    val controllerRx: Long = 0,
    val controllerReject: Long = 0,
    val controllerTimeout: Long = 0,
)

data class CameraStatus(
    val cameraAvailable: Boolean = false,
    val stationConnected: Boolean = false,
    val apClients: Int = 0,
    val stationIp: String = "0.0.0.0",
    val apIp: String = "0.0.0.0",
    val rssi: Int = 0,
    val profile: CameraProfile = CameraProfile.Balanced,
    val frameWidth: Int = 400,
    val frameHeight: Int = 296,
    val jpegQuality: Int = 16,
    val psram: Boolean = false,
)

enum class VideoConnectionState {
    Stopped,
    Connecting,
    Streaming,
    Reconnecting,
    Offline,
}

data class VideoMetrics(
    val receivedFps: Double = 0.0,
    val renderedFps: Double = 0.0,
    val kilobitsPerSecond: Double = 0.0,
    val decodeMs: Double = 0.0,
    val droppedFrames: Long = 0,
    val receivedFrames: Long = 0,
)

data class VideoState(
    val image: ImageBitmap? = null,
    val connection: VideoConnectionState = VideoConnectionState.Stopped,
    val message: String = "画面已关闭",
    val metrics: VideoMetrics = VideoMetrics(),
)

enum class DriveLogCompression(
    val label: String,
    val framesPerSecond: Int,
    val description: String,
) {
    Compact("省空间", 1, "每秒 1 帧，适合较长演示"),
    Balanced("均衡", 2, "每秒 2 帧，默认演示档"),
    Detailed("较清晰", 5, "每秒 5 帧，占用空间较高"),
}

data class DriveLogSettings(
    val retentionMinutes: Int = 20,
    val exportMinutes: Int = 20,
    val compression: DriveLogCompression = DriveLogCompression.Balanced,
)

data class DriveLogStatus(
    val settings: DriveLogSettings = DriveLogSettings(),
    val recording: Boolean = false,
    val bufferedSeconds: Long = 0,
    val frameCount: Int = 0,
    val telemetryCount: Int = 0,
    val storedBytes: Long = 0,
    val exporting: Boolean = false,
    val lastExportPath: String? = null,
    val error: String? = null,
)

data class DriveLogViewerState(
    val visible: Boolean = false,
    val loading: Boolean = false,
    val image: ImageBitmap? = null,
    val currentIndex: Int = 0,
    val frameCount: Int = 0,
    val positionMs: Long = 0,
    val durationMs: Long = 0,
    val actualSpeedKmh: Int = 0,
    val throttlePercent: Int = 0,
    val brakePercent: Int = 0,
    val driveMode: String = "--",
    val steeringWheelAngleDeg: Double = 0.0,
    val playing: Boolean = false,
    val archivePath: String? = null,
    val error: String? = null,
)

enum class ControlAction(val path: String, val label: String) {
    Connect("/connect", "重新连接"),
    Takeover("/takeover", "请求接管"),
    Confirm("/confirm", "驾驶员确认"),
    AssistAccept("/assist_accept?confirm=1", "接受辅助驾驶"),
    AssistReject("/assist_reject", "拒绝辅助驾驶"),
    Release("/release", "停止控制"),
    EmergencyStop("/estop", "急停"),
    Recover("/recover?confirm=1", "恢复人驾"),
    OriginSet("/origin_set", "设置机械零点"),
    SelectFixedSource("/source?value=fixed", "选择固定示例"),
    SelectExternalSource("/source?value=external", "选择电位器控制器"),
    SteeringRangeNormal("/steering_range?degrees=1440&confirm=1", "切换为正常 1440°"),
    SteeringRangeDemo("/steering_range?degrees=720&confirm=1", "切换为演示 720°"),
    DemoStart("/demo", "开始示例"),
    DemoStop("/demo_stop", "停止示例"),
}

data class DashboardState(
    val networkMode: NetworkMode = NetworkMode.CameraHotspot,
    val vehicle: VehicleState = VehicleState(),
    val diagnostics: Diagnostics = Diagnostics(),
    val camera: CameraStatus = CameraStatus(),
    val controlConnected: Boolean = false,
    val cameraConnected: Boolean = false,
    val safetyConfirmed: Boolean = false,
    val diagnosticsExpanded: Boolean = false,
    val busyAction: ControlAction? = null,
    val profileChanging: Boolean = false,
    val driveLog: DriveLogStatus = DriveLogStatus(),
    val notice: String? = null,
)
