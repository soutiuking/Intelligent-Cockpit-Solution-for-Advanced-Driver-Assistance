package com.qianrushi.smartdrive.network

import androidx.compose.ui.graphics.ImageBitmap
import com.qianrushi.smartdrive.model.VideoConnectionState
import com.qianrushi.smartdrive.model.VideoMetrics
import io.ktor.client.HttpClient
import io.ktor.client.plugins.HttpTimeoutConfig
import io.ktor.client.plugins.timeout
import io.ktor.client.request.prepareGet
import io.ktor.client.statement.bodyAsChannel
import io.ktor.http.isSuccess
import io.ktor.utils.io.readFully
import io.ktor.utils.io.readUTF8Line
import kotlinx.coroutines.CancellationException
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.channels.Channel
import kotlinx.coroutines.coroutineScope
import kotlinx.coroutines.currentCoroutineContext
import kotlinx.coroutines.delay
import kotlinx.coroutines.ensureActive
import kotlinx.coroutines.isActive
import kotlinx.coroutines.launch
import kotlin.time.TimeSource
import kotlin.time.measureTimedValue

class MjpegReceiver(
    private val client: HttpClient = createPlatformHttpClient(),
) {
    suspend fun run(
        url: String,
        onConnection: (VideoConnectionState, String) -> Unit,
        onFrame: (ImageBitmap) -> Unit,
        onMetrics: (VideoMetrics) -> Unit,
        onJpeg: (ByteArray) -> Unit = {},
    ) = coroutineScope {
        val frames = Channel<ByteArray>(capacity = 1)
        var droppedFrames = 0L
        var receivedFrames = 0L
        var renderedFrames = 0L
        var intervalReceived = 0L
        var intervalRendered = 0L
        var intervalBytes = 0L
        var latestDecodeMs = 0.0
        var intervalStart = TimeSource.Monotonic.markNow()

        val decoder = launch(Dispatchers.Default) {
            for (jpeg in frames) {
                val decoded = measureTimedValue { decodeJpeg(jpeg) }
                latestDecodeMs = decoded.duration.inWholeMicroseconds / 1_000.0
                decoded.value?.let { image ->
                    renderedFrames++
                    intervalRendered++
                    onFrame(image)
                }
            }
        }

        try {
            var firstAttempt = true
            var lastError: String? = null
            while (currentCoroutineContext().isActive) {
                onConnection(
                    if (firstAttempt) VideoConnectionState.Connecting else VideoConnectionState.Reconnecting,
                    if (firstAttempt) {
                        "正在连接摄像头：$url"
                    } else {
                        "视频中断，正在重连：$url；上次错误：${lastError ?: "未知错误"}"
                    },
                )
                firstAttempt = false
                try {
                    client.prepareGet(url) {
                        timeout {
                            connectTimeoutMillis = 2_000
                            requestTimeoutMillis = HttpTimeoutConfig.INFINITE_TIMEOUT_MS
                            socketTimeoutMillis = 5_000
                        }
                    }.execute { response ->
                        if (!response.status.isSuccess()) {
                            error("视频服务返回 HTTP ${response.status.value}")
                        }
                        onConnection(VideoConnectionState.Streaming, "视频已连接：$url")
                        val channel = response.bodyAsChannel()
                        while (!channel.isClosedForRead) {
                            currentCoroutineContext().ensureActive()
                            val boundary = channel.readUTF8Line() ?: break
                            if (!boundary.startsWith("--")) continue

                            var contentLength = -1
                            while (true) {
                                val header = channel.readUTF8Line() ?: break
                                if (header.isEmpty()) break
                                val separator = header.indexOf(':')
                                if (separator > 0 && header.substring(0, separator).trim()
                                        .equals("Content-Length", ignoreCase = true)
                                ) {
                                    contentLength = header.substring(separator + 1).trim().toIntOrNull() ?: -1
                                }
                            }
                            if (contentLength !in 4..2_000_000) continue

                            val jpeg = ByteArray(contentLength)
                            channel.readFully(jpeg)
                            receivedFrames++
                            intervalReceived++
                            intervalBytes += contentLength
                            onJpeg(jpeg)

                            if (frames.trySend(jpeg).isFailure) {
                                frames.tryReceive().getOrNull()
                                droppedFrames++
                                frames.trySend(jpeg)
                            }

                            val elapsed = intervalStart.elapsedNow()
                            if (elapsed.inWholeMilliseconds >= 1_000) {
                                val seconds = elapsed.inWholeMilliseconds / 1_000.0
                                onMetrics(
                                    VideoMetrics(
                                        receivedFps = intervalReceived / seconds,
                                        renderedFps = intervalRendered / seconds,
                                        kilobitsPerSecond = intervalBytes * 8.0 / 1_000.0 / seconds,
                                        decodeMs = latestDecodeMs,
                                        droppedFrames = droppedFrames,
                                        receivedFrames = receivedFrames,
                                    ),
                                )
                                intervalReceived = 0
                                intervalRendered = 0
                                intervalBytes = 0
                                intervalStart = TimeSource.Monotonic.markNow()
                            }
                        }
                        error("视频连接已关闭")
                    }
                } catch (cancelled: CancellationException) {
                    throw cancelled
                } catch (error: Throwable) {
                    lastError = error.readableMessage()
                    onConnection(VideoConnectionState.Offline, "视频连接失败：$url；$lastError")
                    delay(1_500)
                }
            }
        } finally {
            frames.close()
            decoder.cancel()
        }
    }

    fun close() = client.close()
}

private fun Throwable.readableMessage(): String {
    val detail = message?.trim()?.takeIf { it.isNotEmpty() }
        ?: this::class.simpleName
        ?: "未知错误"
    return if (detail.contains("timeout", ignoreCase = true) ||
        detail.contains("timed out", ignoreCase = true)
    ) {
        "等待视频数据超时；请关闭正在播放视频的网页后重试"
    } else {
        detail
    }
}
