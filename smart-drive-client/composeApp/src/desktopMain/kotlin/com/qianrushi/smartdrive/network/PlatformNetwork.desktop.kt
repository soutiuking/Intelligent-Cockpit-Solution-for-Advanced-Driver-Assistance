package com.qianrushi.smartdrive.network

import androidx.compose.ui.graphics.ImageBitmap
import androidx.compose.ui.graphics.toComposeImageBitmap
import io.ktor.client.HttpClient
import io.ktor.client.engine.okhttp.OkHttp
import io.ktor.client.plugins.HttpTimeout
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.withContext
import org.jetbrains.skia.Image
import java.util.concurrent.TimeUnit

actual fun createPlatformHttpClient(): HttpClient = HttpClient(OkHttp) {
    expectSuccess = false
    install(HttpTimeout) {
        connectTimeoutMillis = 2_000
        requestTimeoutMillis = 2_000
        socketTimeoutMillis = 2_000
    }
    engine {
        config {
            connectTimeout(2, TimeUnit.SECONDS)
            readTimeout(5, TimeUnit.SECONDS)
            retryOnConnectionFailure(true)
        }
    }
}

actual suspend fun decodeJpeg(bytes: ByteArray): ImageBitmap? = withContext(Dispatchers.Default) {
    runCatching { Image.makeFromEncoded(bytes).toComposeImageBitmap() }.getOrNull()
}

actual val platformDisplayName: String = "Windows"
