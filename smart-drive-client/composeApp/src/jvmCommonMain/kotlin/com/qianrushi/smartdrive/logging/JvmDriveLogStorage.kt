package com.qianrushi.smartdrive.logging

import com.qianrushi.smartdrive.model.DriveLogCompression
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.withContext
import java.io.BufferedOutputStream
import java.nio.charset.StandardCharsets
import java.nio.file.Files
import java.nio.file.Path
import java.nio.file.StandardCopyOption
import java.util.Comparator
import java.util.zip.Deflater
import java.util.zip.ZipEntry
import java.util.zip.ZipOutputStream

class JvmDriveLogStorage(
    private val bufferRoot: Path,
    private val exportRoot: Path,
) : DriveLogStorage {
    private val sessionRoot: Path = bufferRoot.resolve("current")

    override suspend fun resetBuffer() = withContext(Dispatchers.IO) {
        deleteTree(bufferRoot)
        Files.createDirectories(sessionRoot)
        Unit
    }

    override suspend fun writeFrame(relativePath: String, jpeg: ByteArray) = withContext(Dispatchers.IO) {
        val target = safeSessionPath(relativePath)
        Files.createDirectories(target.parent)
        val temporary = target.resolveSibling("${target.fileName}.tmp")
        Files.write(temporary, jpeg)
        moveReplacing(temporary, target)
        Unit
    }

    override suspend fun deleteFrame(relativePath: String) = withContext(Dispatchers.IO) {
        Files.deleteIfExists(safeSessionPath(relativePath))
        Unit
    }

    override suspend fun export(snapshot: DriveLogExportSnapshot): String = withContext(Dispatchers.IO) {
        Files.createDirectories(exportRoot)
        val finalFile = exportRoot.resolve("SmartDriveLog_${snapshot.createdAtMs}.zip")
        val temporary = finalFile.resolveSibling("${finalFile.fileName}.tmp")

        ZipOutputStream(BufferedOutputStream(Files.newOutputStream(temporary))).use { zip ->
            zip.setLevel(snapshot.settings.compression.zipLevel())
            zip.putText("README.txt", readme(snapshot))
            zip.putText("manifest.json", manifest(snapshot))
            zip.putText("telemetry.csv", telemetryCsv(snapshot.telemetry))
            zip.putText("frame_index.csv", frameIndexCsv(snapshot.frames, snapshot.startAtMs))
            zip.putText("viewer.html", viewerHtml(snapshot))
            snapshot.frames.forEach { frame ->
                val source = safeSessionPath(frame.relativePath)
                if (Files.isRegularFile(source)) {
                    zip.putNextEntry(ZipEntry("frames/${frame.relativePath}"))
                    Files.copy(source, zip)
                    zip.closeEntry()
                }
            }
        }
        moveReplacing(temporary, finalFile)
        finalFile.toAbsolutePath().toString()
    }

    private fun safeSessionPath(relativePath: String): Path {
        val resolved = sessionRoot.resolve(relativePath).normalize()
        require(resolved.startsWith(sessionRoot.normalize())) { "非法日志路径" }
        return resolved
    }

    private fun deleteTree(path: Path) {
        if (!Files.exists(path)) return
        Files.walk(path).use { paths ->
            paths.sorted(Comparator.reverseOrder()).forEach { Files.deleteIfExists(it) }
        }
    }

    private fun moveReplacing(source: Path, target: Path) {
        runCatching {
            Files.move(
                source,
                target,
                StandardCopyOption.REPLACE_EXISTING,
                StandardCopyOption.ATOMIC_MOVE,
            )
        }.getOrElse {
            Files.move(source, target, StandardCopyOption.REPLACE_EXISTING)
        }
    }
}

private fun DriveLogCompression.zipLevel(): Int = when (this) {
    DriveLogCompression.Compact -> Deflater.BEST_COMPRESSION
    DriveLogCompression.Balanced -> Deflater.DEFAULT_COMPRESSION
    DriveLogCompression.Detailed -> Deflater.BEST_SPEED
}

private fun ZipOutputStream.putText(path: String, value: String) {
    putNextEntry(ZipEntry(path))
    write(value.toByteArray(StandardCharsets.UTF_8))
    closeEntry()
}

private fun manifest(snapshot: DriveLogExportSnapshot): String = """
    {
      "format": "SmartDriveLog/1",
      "createdAtEpochMs": ${snapshot.createdAtMs},
      "startAtEpochMs": ${snapshot.startAtMs},
      "endAtEpochMs": ${snapshot.endAtMs},
      "requestedMinutes": ${snapshot.settings.exportMinutes},
      "retentionMinutes": ${snapshot.settings.retentionMinutes},
      "compression": "${snapshot.settings.compression.name}",
      "recordedFramesPerSecond": ${snapshot.settings.compression.framesPerSecond},
      "frameCount": ${snapshot.frames.size},
      "telemetryCount": ${snapshot.telemetry.size}
    }
""".trimIndent()

private fun readme(snapshot: DriveLogExportSnapshot): String = """
    智能驾驶行车日志

    1. 解压整个 ZIP 后双击 viewer.html，可按时间轴回看画面及同步的油门、刹车、
       实际速度、驾驶模式和方向盘角度。
    2. telemetry.csv 是 10 Hz 遥测，适合 Excel/数据分析。
    3. frame_index.csv 记录每张 JPEG 与车辆状态的对应关系，frames/ 保存原始压缩画面。
    4. 本次请求导出最近 ${snapshot.settings.exportMinutes} 分钟；实际内容取决于应用已运行并收到
       设备数据的时长。画面采样为 ${snapshot.settings.compression.framesPerSecond} 帧/秒。
    5. 日志仅用于演示与诊断，不替代车辆级事件数据记录器或安全认证设备。
""".trimIndent()

private fun telemetryCsv(values: List<DriveLogTelemetry>): String = buildString {
    appendLine("timestamp_ms,throttle_percent,brake_percent,actual_speed_kmh,target_speed_kmh,gear,drive_mode,ackermann_deg,target_ackermann_deg,steering_wheel_deg,target_steering_wheel_deg,event")
    values.forEach { value ->
        append(value.timestampMs).append(',')
        append(value.throttlePercent).append(',')
        append(value.brakePercent).append(',')
        append(value.actualSpeedKmh).append(',')
        append(value.targetSpeedKmh).append(',')
        append(csv(value.gear)).append(',')
        append(csv(value.driveMode)).append(',')
        append(value.ackermannAngleDeg).append(',')
        append(value.targetAckermannAngleDeg).append(',')
        append(value.steeringWheelAngleX10 / 10.0).append(',')
        append(value.targetSteeringWheelAngleX10 / 10.0).append(',')
        appendLine(csv(value.event))
    }
}

private fun frameIndexCsv(values: List<DriveLogFrame>, startAtMs: Long): String = buildString {
    appendLine("timestamp_ms,offset_ms,file,throttle_percent,brake_percent,actual_speed_kmh,drive_mode,steering_wheel_deg")
    values.forEach { frame ->
        val value = frame.telemetry
        append(frame.timestampMs).append(',')
        append(frame.timestampMs - startAtMs).append(',')
        append(csv("frames/${frame.relativePath}")).append(',')
        append(value.throttlePercent).append(',')
        append(value.brakePercent).append(',')
        append(value.actualSpeedKmh).append(',')
        append(csv(value.driveMode)).append(',')
        appendLine(value.steeringWheelAngleX10 / 10.0)
    }
}

private fun csv(value: String): String = "\"${value.replace("\"", "\"\"")}\""

private fun json(value: String): String = buildString {
    append('"')
    value.forEach { character ->
        when (character) {
            '\\' -> append("\\\\")
            '"' -> append("\\\"")
            '\n' -> append("\\n")
            '\r' -> append("\\r")
            '\t' -> append("\\t")
            else -> append(character)
        }
    }
    append('"')
}

private fun viewerHtml(snapshot: DriveLogExportSnapshot): String {
    val frameJson = snapshot.frames.joinToString(",") { frame ->
        val data = frame.telemetry
        """{"file":${json("frames/${frame.relativePath}")},"offset":${frame.timestampMs - snapshot.startAtMs},"speed":${data.actualSpeedKmh},"throttle":${data.throttlePercent},"brake":${data.brakePercent},"mode":${json(data.driveMode)},"wheel":${data.steeringWheelAngleX10 / 10.0}}"""
    }
    return """
        <!doctype html><html lang="zh-CN"><head><meta charset="UTF-8"><meta name="viewport" content="width=device-width,initial-scale=1">
        <title>智能驾驶行车日志</title><style>
        body{margin:0;background:#07111e;color:#edf6ff;font-family:Arial,"Microsoft YaHei",sans-serif}main{max-width:920px;margin:auto;padding:20px}.panel{background:#101d2d;border:1px solid #24364d;border-radius:18px;padding:16px;margin:12px 0}img{display:block;width:100%;aspect-ratio:4/3;object-fit:contain;background:#03070c;border-radius:12px}.grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(130px,1fr));gap:9px}.metric{background:#091522;border-radius:10px;padding:12px;color:#91a4ba}.metric b{display:block;color:#fff;font-size:22px;margin-top:5px}input{width:100%}button{border:0;border-radius:9px;padding:10px 18px;background:#2489e8;color:white;cursor:pointer}.muted{color:#91a4ba}
        </style></head><body><main><h2>智能驾驶行车日志</h2><div class="panel"><img id="image" alt="尚无记录画面"><p><button id="play">播放</button> <span id="time" class="muted"></span></p><input id="timeline" type="range" min="0" max="0" value="0"></div><div class="panel grid"><div class="metric">速度<b id="speed">--</b></div><div class="metric">油门<b id="throttle">--</b></div><div class="metric">刹车<b id="brake">--</b></div><div class="metric">模式<b id="mode">--</b></div><div class="metric">方向盘角度<b id="wheel">--</b></div></div><p class="muted">遥测明细见 telemetry.csv；画面为按压缩档采样的原始 JPEG。</p></main><script>
        const frames=[$frameJson],image=document.getElementById('image'),timeline=document.getElementById('timeline'),play=document.getElementById('play');let index=0,timer=null;timeline.max=Math.max(0,frames.length-1);function show(i){if(!frames.length)return;index=Math.max(0,Math.min(frames.length-1,Number(i)));const f=frames[index];image.src=f.file;timeline.value=index;document.getElementById('time').textContent=(f.offset/1000).toFixed(1)+' s / '+frames.length+' 帧';document.getElementById('speed').textContent=f.speed+' km/h';document.getElementById('throttle').textContent=f.throttle+'%';document.getElementById('brake').textContent=f.brake+'%';document.getElementById('mode').textContent=f.mode;document.getElementById('wheel').textContent=f.wheel.toFixed(1)+'°'}timeline.oninput=e=>show(e.target.value);play.onclick=()=>{if(timer){clearInterval(timer);timer=null;play.textContent='播放';return}play.textContent='暂停';timer=setInterval(()=>{if(index>=frames.length-1){clearInterval(timer);timer=null;play.textContent='播放'}else show(index+1)},${1000 / snapshot.settings.compression.framesPerSecond})};show(0);
        </script></body></html>
    """.trimIndent()
}
