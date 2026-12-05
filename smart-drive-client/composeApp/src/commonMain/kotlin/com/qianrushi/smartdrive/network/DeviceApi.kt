package com.qianrushi.smartdrive.network

import com.qianrushi.smartdrive.model.CameraProfile
import com.qianrushi.smartdrive.model.CameraStatus
import com.qianrushi.smartdrive.model.ControlAction
import com.qianrushi.smartdrive.model.ControlSource
import com.qianrushi.smartdrive.model.Diagnostics
import com.qianrushi.smartdrive.model.NetworkMode
import com.qianrushi.smartdrive.model.SteeringRangeMode
import com.qianrushi.smartdrive.model.VehicleState
import io.ktor.client.HttpClient
import io.ktor.client.plugins.HttpRequestTimeoutException
import io.ktor.client.plugins.timeout
import io.ktor.client.request.get
import io.ktor.client.request.post
import io.ktor.client.request.setBody
import io.ktor.client.statement.bodyAsText
import io.ktor.http.isSuccess
import kotlinx.coroutines.delay
import kotlinx.serialization.json.Json
import kotlinx.serialization.json.JsonObject
import kotlinx.serialization.json.booleanOrNull
import kotlinx.serialization.json.contentOrNull
import kotlinx.serialization.json.intOrNull
import kotlinx.serialization.json.jsonObject
import kotlinx.serialization.json.jsonPrimitive
import kotlinx.serialization.json.longOrNull

class DeviceApi(
    private val client: HttpClient = createPlatformHttpClient(),
) {
    private val json = Json { ignoreUnknownKeys = true; isLenient = true }

    suspend fun getVehicleState(mode: NetworkMode): VehicleState {
        val root = getJson("${mode.controlBaseUrl}/state")
        val controlSource = ControlSource.fromWireValue(root.string("source"))
        val controllerLink = root.string("controllerLink", "等待连接")
        val steeringRangeDegrees = root.int("steeringRange", 1440)
        val steeringRangeMode = SteeringRangeMode.fromWireValue(
            root.string("steeringRangeMode"),
            steeringRangeDegrees,
        )
        return VehicleState(
            wheelOnline = root.bool("wheelOnline"),
            wheelLink = root.string("wheelLink", "未知"),
            carKnown = root.bool("carKnown"),
            carOnline = root.bool("carOnline"),
            carLink = root.string("carLink", "未知"),
            firmware = root.string("fw", "--"),
            mode = root.string("mode", "未知"),
            controlSource = controlSource,
            controlSourceName = root.string("sourceName", controlSource.label),
            externalControllerOnline = root.bool("controllerOnline", controllerLink == "已连接"),
            externalControllerLink = controllerLink,
            externalControllerAgeMs = root.long("controllerAgeMs", -1),
            externalControllerPackets = root.long("controllerRx"),
            controllerUdpEndpoint = root.string("udpEndpoint", "192.168.4.1:4210"),
            controllerSsid = root.string("controlSsid", "ESP8266-SMART-DRIVE"),
            takeoverPending = root.bool("takeoverPending"),
            assistPending = root.bool("assistPending"),
            lastManualCause = root.string("manualCause", "尚未发生人驾切换"),
            steeringRangeMode = steeringRangeMode,
            steeringRangeDegrees = steeringRangeDegrees,
            steeringRangeName = root.string("steeringRangeName", steeringRangeMode.label),
            steeringRangeSetPending = root.bool("rangeSetPending"),
            steeringRangeSetResult = root.int("rangeSetResult", 255),
            actualSpeed = root.int("as").coerceIn(0, 255),
            targetSpeed = root.int("ts").coerceIn(0, 255),
            actualGear = root.string("ag", "N"),
            actualAngle = root.int("aa"),
            targetAngle = root.int("ta"),
            throttle = root.int("throttle").coerceIn(0, 100),
            brake = root.int("brake").coerceIn(0, 100),
            wheelAngleKnown = root.bool("wheelAngleKnown"),
            wheelActualX10 = root.int("wheelActual"),
            wheelTargetX10 = root.int("wheelTarget"),
            showIdeal = root.bool("showIdeal"),
            event = root.string("event", "无事件"),
            ack = root.int("ack", 255),
        )
    }

    suspend fun getDiagnostics(mode: NetworkMode): Diagnostics {
        val root = getJson("${mode.controlBaseUrl}/diag")
        return Diagnostics(
            fault = root.long("fault"),
            releaseReason = root.long("releaseReason"),
            lastType = root.long("lastType"),
            rxFrames = root.long("rxFrames"),
            crcErrors = root.long("crcErrors"),
            readyCount = root.long("readyCount"),
            controlCount = root.long("controlCount"),
            maxGapMs = root.long("maxGap"),
            ackTimeouts = root.long("ackTimeouts"),
            sendErrors = root.long("sendErrors"),
            retry = root.long("retry"),
            controllerRx = root.long("controllerRx"),
            controllerReject = root.long("controllerReject"),
            controllerTimeout = root.long("controllerTimeout"),
        )
    }

    suspend fun getCameraStatus(mode: NetworkMode): CameraStatus {
        val root = getJson("${mode.cameraBaseUrl}/status")
        return CameraStatus(
            cameraAvailable = root.bool("camera"),
            stationConnected = root.bool("staConnected"),
            apClients = root.int("apClients"),
            stationIp = root.string("staIp", "0.0.0.0"),
            apIp = root.string("apIp", "0.0.0.0"),
            rssi = root.int("rssi"),
            profile = CameraProfile.fromId(root.string("profile", "balanced")),
            frameWidth = root.int("frameWidth", 400),
            frameHeight = root.int("frameHeight", 296),
            jpegQuality = root.int("jpegQuality", 16),
            psram = root.bool("psram"),
        )
    }

    suspend fun sendAction(mode: NetworkMode, action: ControlAction) {
        val response = client.get("${mode.controlBaseUrl}${action.path}")
        if (!response.status.isSuccess()) {
            throw DeviceApiException("${action.label}请求失败：HTTP ${response.status.value}")
        }
        // 固件的 {"ok":true} 仅说明路由被调用；真实结果必须随后读取 /state。
        response.bodyAsText()
    }

    suspend fun setCameraProfile(mode: NetworkMode, profile: CameraProfile): CameraStatus {
        val url = "${mode.cameraBaseUrl}/camera/profile?mode=${profile.id}"
        repeat(3) { attempt ->
            val response = client.post(url) {
                timeout {
                    connectTimeoutMillis = 2_000
                    requestTimeoutMillis = 5_000
                    socketTimeoutMillis = 5_000
                }
                setBody(ByteArray(0))
            }
            val body = response.bodyAsText()
            if (response.status.isSuccess()) {
                return parseCameraProfile(body, profile)
            }

            val error = runCatching { json.parseToJsonElement(body).jsonObject }.getOrNull()
            val errorCode = error?.string("error")
            if (response.status.value == 503 && errorCode == "camera_busy" && attempt < 2) {
                delay(250)
                return@repeat
            }
            val message = when {
                response.status.value == 404 || response.status.value == 405 ->
                    "当前摄像头固件没有画质切换接口（HTTP ${response.status.value}）"
                errorCode == "psram_required" ->
                    "摄像头未检测到 PSRAM，只能使用流畅 320×240 档"
                errorCode == "camera_busy" ->
                    "摄像头仍在忙，请稍后重试"
                else -> error?.string("message", body)?.takeIf { it.isNotBlank() }
                    ?: "HTTP ${response.status.value}"
            }
            throw DeviceApiException("画质切换失败：$message")
        }
        throw DeviceApiException("画质切换失败：摄像头没有响应")
    }

    private fun parseCameraProfile(body: String, fallback: CameraProfile): CameraStatus {
        val root = json.parseToJsonElement(body).jsonObject
        return CameraStatus(
            cameraAvailable = true,
            profile = CameraProfile.fromId(root.string("profile", fallback.id)),
            frameWidth = root.int("frameWidth", 400),
            frameHeight = root.int("frameHeight", 296),
            jpegQuality = root.int("jpegQuality", 16),
            psram = root.bool("psram"),
        )
    }

    fun close() = client.close()

    private suspend fun getJson(url: String): JsonObject {
        try {
            val response = client.get(url)
            val body = response.bodyAsText()
            if (!response.status.isSuccess()) {
                throw DeviceApiException("设备返回 HTTP ${response.status.value}")
            }
            return json.parseToJsonElement(body).jsonObject
        } catch (error: HttpRequestTimeoutException) {
            throw DeviceApiException("连接设备超时", error)
        }
    }
}

class DeviceApiException(message: String, cause: Throwable? = null) : Exception(message, cause)

private fun JsonObject.string(key: String, default: String = ""): String =
    this[key]?.jsonPrimitive?.contentOrNull ?: default

private fun JsonObject.bool(key: String, default: Boolean = false): Boolean =
    this[key]?.jsonPrimitive?.booleanOrNull ?: default

private fun JsonObject.int(key: String, default: Int = 0): Int =
    this[key]?.jsonPrimitive?.intOrNull ?: default

private fun JsonObject.long(key: String, default: Long = 0): Long =
    this[key]?.jsonPrimitive?.longOrNull ?: default
