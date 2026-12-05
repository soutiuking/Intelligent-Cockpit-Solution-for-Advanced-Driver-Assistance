package com.qianrushi.smartdrive.network

import com.qianrushi.smartdrive.model.VideoConnectionState
import com.sun.net.httpserver.HttpServer
import java.awt.image.BufferedImage
import java.io.ByteArrayOutputStream
import java.net.InetSocketAddress
import javax.imageio.ImageIO
import kotlin.test.Test
import kotlin.test.assertEquals
import kotlinx.coroutines.CompletableDeferred
import kotlinx.coroutines.cancelAndJoin
import kotlinx.coroutines.launch
import kotlinx.coroutines.runBlocking
import kotlinx.coroutines.withTimeout

class MjpegReceiverTest {
    @Test
    fun receivesFirstFrameWithoutWaitingForInfiniteResponseToFinish() = runBlocking {
        val jpeg = createJpeg()
        val server = HttpServer.create(InetSocketAddress("127.0.0.1", 0), 0)
        server.createContext("/stream") { exchange ->
            exchange.responseHeaders.add("Content-Type", "multipart/x-mixed-replace;boundary=test-boundary")
            exchange.sendResponseHeaders(200, 0)
            runCatching {
                exchange.responseBody.use { output ->
                    repeat(200) {
                        val header = buildString {
                            append("\r\n--test-boundary\r\n")
                            append("Content-Type: image/jpeg\r\n")
                            append("Content-Length: ${jpeg.size}\r\n\r\n")
                        }.encodeToByteArray()
                        output.write(header)
                        output.write(jpeg)
                        output.flush()
                        Thread.sleep(25)
                    }
                }
            }
            exchange.close()
        }
        server.start()

        val receiver = MjpegReceiver()
        val firstFrame = CompletableDeferred<Unit>()
        val streaming = CompletableDeferred<Unit>()
        val job = launch {
            receiver.run(
                url = "http://127.0.0.1:${server.address.port}/stream",
                onConnection = { state, _ ->
                    if (state == VideoConnectionState.Streaming) streaming.complete(Unit)
                },
                onFrame = { firstFrame.complete(Unit) },
                onMetrics = {},
            )
        }

        try {
            withTimeout(3_000) {
                streaming.await()
                firstFrame.await()
            }
            assertEquals(true, streaming.isCompleted)
            assertEquals(true, firstFrame.isCompleted)
        } finally {
            job.cancelAndJoin()
            receiver.close()
            server.stop(0)
        }
    }

    private fun createJpeg(): ByteArray {
        val image = BufferedImage(2, 2, BufferedImage.TYPE_INT_RGB)
        image.setRGB(0, 0, 0x00FF00)
        image.setRGB(1, 0, 0xFF0000)
        image.setRGB(0, 1, 0x0000FF)
        image.setRGB(1, 1, 0xFFFFFF)
        return ByteArrayOutputStream().use { output ->
            check(ImageIO.write(image, "jpg", output))
            output.toByteArray()
        }
    }
}
