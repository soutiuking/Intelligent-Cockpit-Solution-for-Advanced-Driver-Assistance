package com.qianrushi.smartdrive.network

import androidx.compose.ui.graphics.ImageBitmap
import io.ktor.client.HttpClient

expect fun createPlatformHttpClient(): HttpClient

expect suspend fun decodeJpeg(bytes: ByteArray): ImageBitmap?

expect val platformDisplayName: String
