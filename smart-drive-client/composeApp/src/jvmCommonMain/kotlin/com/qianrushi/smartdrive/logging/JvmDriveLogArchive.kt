package com.qianrushi.smartdrive.logging

import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.withContext
import java.io.ByteArrayOutputStream
import java.io.InputStream
import java.nio.charset.StandardCharsets
import java.nio.file.Files
import java.nio.file.Path
import java.util.zip.ZipFile

private const val MAX_INDEX_BYTES = 8 * 1024 * 1024
private const val MAX_FRAME_BYTES = 12 * 1024 * 1024
private const val MAX_FRAME_COUNT = 10_000

suspend fun openJvmDriveLogArchive(path: String): DriveLogArchive = withContext(Dispatchers.IO) {
    val archivePath = Path.of(path).toAbsolutePath().normalize()
    require(Files.isRegularFile(archivePath)) { "导出的记录文件不存在" }
    require(archivePath.fileName.toString().endsWith(".zip", ignoreCase = true)) { "记录文件必须是 ZIP" }

    val zip = ZipFile(archivePath.toFile())
    try {
        val indexEntry = zip.getEntry("frame_index.csv") ?: error("记录中缺少 frame_index.csv")
        require(!indexEntry.isDirectory) { "记录帧索引无效" }
        val indexBytes = zip.getInputStream(indexEntry).use { it.readLimited(MAX_INDEX_BYTES) }
        val frames = parseFrameIndex(indexBytes.toString(StandardCharsets.UTF_8))
        JvmDriveLogArchive(zip, frames)
    } catch (error: Throwable) {
        zip.close()
        throw error
    }
}

private class JvmDriveLogArchive(
    private val zip: ZipFile,
    override val frames: List<DriveLogPlaybackFrame>,
) : DriveLogArchive {
    @Volatile
    private var closed = false

    override suspend fun readFrame(index: Int): ByteArray? = withContext(Dispatchers.IO) {
        check(!closed) { "记录已经关闭" }
        val frame = frames.getOrNull(index) ?: return@withContext null
        val entry = zip.getEntry(frame.relativePath) ?: return@withContext null
        if (entry.isDirectory) return@withContext null
        zip.getInputStream(entry).use { it.readLimited(MAX_FRAME_BYTES) }
    }

    override fun close() {
        if (closed) return
        closed = true
        zip.close()
    }
}

private fun parseFrameIndex(csv: String): List<DriveLogPlaybackFrame> {
    val lines = csv.lineSequence().filter { it.isNotBlank() }.iterator()
    require(lines.hasNext()) { "记录帧索引为空" }
    val header = parseCsvLine(lines.next())
    require(
        header.take(8) == listOf(
            "timestamp_ms",
            "offset_ms",
            "file",
            "throttle_percent",
            "brake_percent",
            "actual_speed_kmh",
            "drive_mode",
            "steering_wheel_deg",
        ),
    ) { "记录帧索引格式不受支持" }

    val frames = ArrayList<DriveLogPlaybackFrame>()
    while (lines.hasNext()) {
        require(frames.size < MAX_FRAME_COUNT) { "记录帧数超过软件回放上限" }
        val values = parseCsvLine(lines.next())
        require(values.size >= 8) { "记录帧索引字段不完整" }
        val relativePath = values[2].replace('\\', '/')
        require(
            relativePath.startsWith("frames/") &&
                !relativePath.contains("../") &&
                !relativePath.startsWith('/')
        ) { "记录包含非法帧路径" }
        frames += DriveLogPlaybackFrame(
            timestampMs = values[0].toLongOrNull() ?: error("记录时间戳无效"),
            offsetMs = values[1].toLongOrNull()?.coerceAtLeast(0) ?: error("记录时间偏移无效"),
            relativePath = relativePath,
            throttlePercent = values[3].toIntOrNull()?.coerceIn(0, 100) ?: error("油门记录无效"),
            brakePercent = values[4].toIntOrNull()?.coerceIn(0, 100) ?: error("刹车记录无效"),
            actualSpeedKmh = values[5].toIntOrNull()?.coerceIn(0, 255) ?: error("速度记录无效"),
            driveMode = values[6],
            steeringWheelAngleDeg = values[7].toDoubleOrNull() ?: error("方向盘角度记录无效"),
        )
    }
    return frames
}

private fun parseCsvLine(line: String): List<String> {
    val values = ArrayList<String>()
    val current = StringBuilder()
    var quoted = false
    var index = 0
    while (index < line.length) {
        val character = line[index]
        when {
            character == '"' && quoted && index + 1 < line.length && line[index + 1] == '"' -> {
                current.append('"')
                index++
            }
            character == '"' -> quoted = !quoted
            character == ',' && !quoted -> {
                values += current.toString()
                current.clear()
            }
            else -> current.append(character)
        }
        index++
    }
    require(!quoted) { "记录 CSV 引号不完整" }
    values += current.toString()
    return values
}

private fun InputStream.readLimited(maxBytes: Int): ByteArray {
    val output = ByteArrayOutputStream(minOf(maxBytes, 64 * 1024))
    val buffer = ByteArray(8 * 1024)
    var total = 0
    while (true) {
        val read = read(buffer)
        if (read < 0) break
        total += read
        require(total <= maxBytes) { "记录内容超过软件读取上限" }
        output.write(buffer, 0, read)
    }
    return output.toByteArray()
}
