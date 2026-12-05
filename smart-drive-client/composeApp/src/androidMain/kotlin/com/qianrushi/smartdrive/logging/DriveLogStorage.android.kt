package com.qianrushi.smartdrive.logging

import android.content.Context
import android.os.Environment

private lateinit var applicationContext: Context

fun initializeDriveLogStorage(context: Context) {
    applicationContext = context.applicationContext
}

actual fun createDriveLogStorage(): DriveLogStorage {
    check(::applicationContext.isInitialized) { "Android 日志存储尚未初始化" }
    val buffer = applicationContext.cacheDir.resolve("drive-log-buffer").toPath()
    val exportBase = applicationContext.getExternalFilesDir(Environment.DIRECTORY_DOCUMENTS)
        ?: applicationContext.filesDir
    val exports = exportBase.resolve("SmartDriveLogs").toPath()
    return JvmDriveLogStorage(buffer, exports)
}

actual suspend fun openDriveLogArchive(path: String): DriveLogArchive = openJvmDriveLogArchive(path)

actual fun currentEpochMillis(): Long = System.currentTimeMillis()
