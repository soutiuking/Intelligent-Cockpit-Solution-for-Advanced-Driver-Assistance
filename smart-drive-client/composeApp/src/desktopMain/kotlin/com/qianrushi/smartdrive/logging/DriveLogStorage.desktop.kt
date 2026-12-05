package com.qianrushi.smartdrive.logging

import java.nio.file.Path

actual fun createDriveLogStorage(): DriveLogStorage {
    val temporary = Path.of(System.getProperty("java.io.tmpdir"), "SmartDriveClient", "drive-log-buffer")
    val documents = Path.of(
        System.getProperty("user.home"),
        "Documents",
        "SmartDriveLogs",
    )
    return JvmDriveLogStorage(temporary, documents)
}

actual suspend fun openDriveLogArchive(path: String): DriveLogArchive = openJvmDriveLogArchive(path)

actual fun currentEpochMillis(): Long = System.currentTimeMillis()
