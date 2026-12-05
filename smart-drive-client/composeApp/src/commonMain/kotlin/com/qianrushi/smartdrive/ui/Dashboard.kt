@file:OptIn(ExperimentalLayoutApi::class)

package com.qianrushi.smartdrive.ui

import androidx.compose.foundation.Canvas
import androidx.compose.foundation.Image
import androidx.compose.foundation.background
import androidx.compose.foundation.border
import androidx.compose.foundation.clickable
import androidx.compose.foundation.horizontalScroll
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.BoxWithConstraints
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.ColumnScope
import androidx.compose.foundation.layout.ExperimentalLayoutApi
import androidx.compose.foundation.layout.FlowRow
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.Spacer
import androidx.compose.foundation.layout.WindowInsets
import androidx.compose.foundation.layout.aspectRatio
import androidx.compose.foundation.layout.fillMaxHeight
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.height
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.safeDrawing
import androidx.compose.foundation.layout.size
import androidx.compose.foundation.layout.width
import androidx.compose.foundation.layout.widthIn
import androidx.compose.foundation.layout.windowInsetsPadding
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.shape.CircleShape
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.foundation.verticalScroll
import androidx.compose.material3.AlertDialog
import androidx.compose.material3.Button
import androidx.compose.material3.ButtonDefaults
import androidx.compose.material3.Checkbox
import androidx.compose.material3.CheckboxDefaults
import androidx.compose.material3.HorizontalDivider
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.Scaffold
import androidx.compose.material3.Slider
import androidx.compose.material3.SnackbarDuration
import androidx.compose.material3.SnackbarHost
import androidx.compose.material3.SnackbarHostState
import androidx.compose.material3.Text
import androidx.compose.material3.TextButton
import androidx.compose.runtime.Composable
import androidx.compose.runtime.LaunchedEffect
import androidx.compose.runtime.collectAsState
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.draw.clip
import androidx.compose.ui.draw.shadow
import androidx.compose.ui.geometry.Offset
import androidx.compose.ui.graphics.Brush
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.layout.ContentScale
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.text.style.TextAlign
import androidx.compose.ui.text.style.TextOverflow
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import com.qianrushi.smartdrive.SmartDriveController
import com.qianrushi.smartdrive.actionDeniedReason
import com.qianrushi.smartdrive.externalControllerNextStep
import com.qianrushi.smartdrive.model.CameraProfile
import com.qianrushi.smartdrive.model.ControlAction
import com.qianrushi.smartdrive.model.ControlSource
import com.qianrushi.smartdrive.model.DashboardState
import com.qianrushi.smartdrive.model.Diagnostics
import com.qianrushi.smartdrive.model.DriveLogCompression
import com.qianrushi.smartdrive.model.DriveLogViewerState
import com.qianrushi.smartdrive.model.NetworkMode
import com.qianrushi.smartdrive.model.SteeringRangeMode
import com.qianrushi.smartdrive.model.VideoConnectionState
import com.qianrushi.smartdrive.network.platformDisplayName
import kotlin.math.roundToInt

@Composable
fun DashboardScreen(
    controller: SmartDriveController,
    onOpenWifiSettings: () -> Unit,
    onRefreshNetwork: () -> Unit,
) {
    val state by controller.dashboard.collectAsState()
    val snackbarHost = remember { SnackbarHostState() }
    var showOriginDialog by remember { mutableStateOf(false) }

    LaunchedEffect(state.notice) {
        state.notice?.let {
            snackbarHost.showSnackbar(it, duration = SnackbarDuration.Short)
            controller.clearNotice()
        }
    }

    if (showOriginDialog) {
        AlertDialog(
            onDismissRequest = { showOriginDialog = false },
            title = { Text("确认设置机械零点") },
            text = {
                Text("请确认方向盘位于机械中心、小车已经停止并挂 N 挡。发送请求后，还必须在 ESP32-S3 上按 GPIO37 确认。")
            },
            confirmButton = {
                TextButton(onClick = {
                    showOriginDialog = false
                    controller.performAction(ControlAction.OriginSet)
                }) { Text("确认发送") }
            },
            dismissButton = {
                TextButton(onClick = { showOriginDialog = false }) { Text("取消") }
            },
        )
    }

    Scaffold(
        containerColor = Color.Transparent,
        snackbarHost = { SnackbarHost(snackbarHost) },
        contentWindowInsets = WindowInsets(0, 0, 0, 0),
    ) { scaffoldPadding ->
        Box(
            Modifier.fillMaxSize().background(
                Brush.verticalGradient(
                    0f to CockpitColors.BackgroundGlow,
                    .24f to CockpitColors.Background,
                    1f to CockpitColors.Background,
                ),
            ).padding(scaffoldPadding),
        ) {
            BoxWithConstraints(
                Modifier.fillMaxSize().windowInsetsPadding(WindowInsets.safeDrawing),
            ) {
                val compact = maxWidth < 700.dp
                Column(
                    Modifier.fillMaxHeight().widthIn(max = 980.dp).align(Alignment.TopCenter)
                        .verticalScroll(rememberScrollState())
                        .padding(if (compact) 11.dp else 18.dp),
                    verticalArrangement = Arrangement.spacedBy(12.dp),
                ) {
                    Header(
                        state = state,
                        compact = compact,
                        onNetworkMode = controller::setNetworkMode,
                        onOpenWifiSettings = {
                            controller.notifyWifiSelectionStarted()
                            onOpenWifiSettings()
                        },
                        onRefreshNetwork = onRefreshNetwork,
                    )
                    VideoCard(state, compact, controller)
                    if (compact) {
                        SpeedCard(state, compact)
                        ConnectionsAndPedalsCard(state)
                    } else {
                        Row(Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.spacedBy(12.dp)) {
                            SpeedCard(state, compact, Modifier.weight(.85f))
                            ConnectionsAndPedalsCard(state, Modifier.weight(1.15f))
                        }
                    }
                    SteeringCard(state, compact)
                    MetricsCard(state, compact)
                    SteeringRangeCard(state, controller)
                    ControlSourceCard(state, controller)
                    SafetyOperationsCard(
                        state = state,
                        controller = controller,
                        onOriginSet = { showOriginDialog = true },
                    )
                    DemoCard(state, controller)
                    EventCard(state)
                    DriveLogCard(state, controller)
                    DiagnosticsCard(state, controller)
                    Text(
                        "Smart Drive Client 1.3.0 · $platformDisplayName · 原生低延迟 MJPEG + 环形行车日志",
                        color = CockpitColors.Muted,
                        fontSize = 12.sp,
                        modifier = Modifier.fillMaxWidth().padding(bottom = 10.dp),
                        textAlign = TextAlign.Center,
                    )
                }
            }
        }
    }
}

@Composable
private fun Header(
    state: DashboardState,
    compact: Boolean,
    onNetworkMode: (NetworkMode) -> Unit,
    onOpenWifiSettings: () -> Unit,
    onRefreshNetwork: () -> Unit,
) {
    if (compact) {
        Column(verticalArrangement = Arrangement.spacedBy(9.dp)) {
            HeaderTitle()
            NetworkSelector(state.networkMode, onNetworkMode)
            WifiControls(state.networkMode, onOpenWifiSettings, onRefreshNetwork)
        }
    } else {
        Row(Modifier.fillMaxWidth(), verticalAlignment = Alignment.CenterVertically) {
            Box(Modifier.weight(1f)) { HeaderTitle() }
            Column(horizontalAlignment = Alignment.End, verticalArrangement = Arrangement.spacedBy(7.dp)) {
                NetworkSelector(state.networkMode, onNetworkMode)
                WifiControls(state.networkMode, onOpenWifiSettings, onRefreshNetwork)
            }
        }
    }
}

@Composable
private fun WifiControls(
    networkMode: NetworkMode,
    onOpenWifiSettings: () -> Unit,
    onRefreshNetwork: () -> Unit,
) {
    Column(horizontalAlignment = Alignment.End) {
        Row {
            CompactButton("选择 Wi-Fi", CockpitColors.PrimaryButton, onOpenWifiSettings)
            Spacer(Modifier.width(5.dp))
            CompactButton("刷新连接", CockpitColors.SecondaryButton, onRefreshNetwork)
        }
        Text(
            "热点：${networkMode.wifiSsid} · 密码：12345678",
            color = CockpitColors.Muted,
            fontSize = 11.sp,
        )
    }
}

@Composable
private fun HeaderTitle() {
    Row(verticalAlignment = Alignment.CenterVertically) {
        Text("智能驾驶控制台", color = CockpitColors.PrimaryText, fontSize = 24.sp, fontWeight = FontWeight.Bold)
        Spacer(Modifier.width(10.dp))
        Text(
            "原生客户端",
            color = Color(0xFFB9CEE2),
            fontSize = 12.sp,
            modifier = Modifier.border(1.dp, Color(0xFF36516E), RoundedCornerShape(20.dp))
                .padding(horizontal = 10.dp, vertical = 6.dp),
        )
    }
}

@Composable
private fun NetworkSelector(selected: NetworkMode, onSelected: (NetworkMode) -> Unit) {
    Row(
        Modifier.clip(RoundedCornerShape(11.dp)).border(1.dp, CockpitColors.Border, RoundedCornerShape(11.dp))
            .horizontalScroll(rememberScrollState()),
    ) {
        NetworkMode.entries.forEach { mode ->
            val active = mode == selected
            Text(
                mode.shortLabel,
                color = if (active) Color.White else CockpitColors.Muted,
                fontSize = 13.sp,
                modifier = Modifier.background(if (active) CockpitColors.PrimaryButton else CockpitColors.InnerPanel)
                    .clickable { onSelected(mode) }.padding(horizontal = 14.dp, vertical = 10.dp),
            )
        }
    }
}

@Composable
private fun VideoCard(state: DashboardState, compact: Boolean, controller: SmartDriveController) {
    val video by controller.video.collectAsState()
    CockpitCard(padding = 12.dp) {
        Row(Modifier.fillMaxWidth(), verticalAlignment = Alignment.CenterVertically) {
            Text("ESP32-CAM 实时画面", fontSize = 19.sp, fontWeight = FontWeight.Bold, modifier = Modifier.weight(1f))
            Text("原生低延迟接收", color = CockpitColors.Muted, fontSize = 13.sp)
        }
        Spacer(Modifier.height(10.dp))
        Box(
            Modifier.fillMaxWidth().aspectRatio(4f / 3f).clip(RoundedCornerShape(13.dp))
                .background(CockpitColors.VideoBackground)
                .border(1.dp, Color(0xFF27405A), RoundedCornerShape(13.dp)),
        ) {
            val frame = video.image
            if (frame != null) {
                Image(
                    bitmap = frame,
                    contentDescription = "ESP32-CAM 视频画面",
                    modifier = Modifier.fillMaxSize(),
                    contentScale = ContentScale.Fit,
                )
            } else {
                Column(Modifier.align(Alignment.Center), horizontalAlignment = Alignment.CenterHorizontally) {
                    Text("ESP32-CAM", color = CockpitColors.Muted, fontSize = 28.sp, fontWeight = FontWeight.Bold)
                    Spacer(Modifier.height(8.dp))
                    Text(video.message, color = videoStatusColor(video.connection), fontSize = 14.sp)
                }
            }
            StatusBadge(
                text = video.message,
                color = videoStatusColor(video.connection),
                modifier = Modifier.align(Alignment.TopStart).padding(10.dp),
            )
            StatusBadge(
                text = "${formatOne(video.metrics.renderedFps)} FPS · ${video.metrics.kilobitsPerSecond.roundToInt()} kb/s · ${formatOne(video.metrics.decodeMs)} ms",
                color = CockpitColors.Blue,
                modifier = Modifier.align(Alignment.TopEnd).padding(10.dp),
            )
        }
        Spacer(Modifier.height(9.dp))
        Text(
            "${state.networkMode.streamUrl} · ${state.camera.frameWidth}×${state.camera.frameHeight} · 丢弃旧帧 ${video.metrics.droppedFrames}",
            color = CockpitColors.Muted,
            fontSize = 12.sp,
            maxLines = 2,
            overflow = TextOverflow.Ellipsis,
        )
        Spacer(Modifier.height(9.dp))
        if (compact) {
            ProfileSelector(state, controller)
            Spacer(Modifier.height(8.dp))
            VideoButtons(controller)
        } else {
            Row(Modifier.fillMaxWidth(), verticalAlignment = Alignment.CenterVertically) {
                Box(Modifier.weight(1f)) { ProfileSelector(state, controller) }
                VideoButtons(controller)
            }
        }
    }
}

@Composable
private fun ProfileSelector(state: DashboardState, controller: SmartDriveController) {
    Row(
        Modifier.clip(RoundedCornerShape(10.dp)).border(1.dp, CockpitColors.Border, RoundedCornerShape(10.dp))
            .horizontalScroll(rememberScrollState()),
    ) {
        CameraProfile.entries.forEach { profile ->
            val selected = state.camera.profile == profile
            Text(
                "${profile.label} ${profile.resolution}",
                color = when {
                    selected -> Color.White
                    else -> CockpitColors.Muted
                },
                fontSize = 12.sp,
                modifier = Modifier.background(if (selected) CockpitColors.PrimaryButton else CockpitColors.InnerPanel)
                    .clickable(enabled = !state.profileChanging) { controller.setCameraProfile(profile) }
                    .padding(horizontal = 11.dp, vertical = 9.dp),
            )
        }
    }
}

@Composable
private fun VideoButtons(controller: SmartDriveController) {
    Row {
        CompactButton("重连画面", CockpitColors.SecondaryButton, controller::reconnectVideo)
        Spacer(Modifier.width(5.dp))
        CompactButton("关闭画面", CockpitColors.SecondaryButton, controller::stopVideo)
    }
}

@Composable
private fun SpeedCard(state: DashboardState, compact: Boolean, modifier: Modifier = Modifier.fillMaxWidth()) {
    CockpitCard(modifier) {
        Text("车辆速度", fontSize = 19.sp, fontWeight = FontWeight.Bold)
        Spacer(Modifier.height(8.dp))
        Box(Modifier.fillMaxWidth(), contentAlignment = Alignment.Center) {
            SpeedGauge(state.vehicle.actualSpeed, state.vehicle.targetSpeed, compact)
        }
    }
}

@Composable
private fun ConnectionsAndPedalsCard(state: DashboardState, modifier: Modifier = Modifier.fillMaxWidth()) {
    CockpitCard(modifier) {
        Text("设备连接", fontSize = 19.sp, fontWeight = FontWeight.Bold)
        Spacer(Modifier.height(12.dp))
        Row(Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.spacedBy(10.dp)) {
            ConnectionTile(
                title = "方向盘控制端",
                label = state.vehicle.wheelLink,
                status = if (state.vehicle.wheelOnline) DeviceStatus.Online else DeviceStatus.Offline,
                modifier = Modifier.weight(1f),
            )
            ConnectionTile(
                title = "阿克曼小车",
                label = state.vehicle.carLink,
                status = when {
                    !state.vehicle.carKnown -> DeviceStatus.Unknown
                    state.vehicle.carOnline -> DeviceStatus.Online
                    else -> DeviceStatus.Offline
                },
                modifier = Modifier.weight(1f),
            )
        }
        Spacer(Modifier.height(10.dp))
        ConnectionTile(
            title = "模拟辅助驾驶控制器（经 ESP8266 UDP）",
            label = if (state.vehicle.externalControllerOnline) {
                "已连接 · ${state.vehicle.externalControllerAgeMs.coerceAtLeast(0)} ms · ${state.vehicle.externalControllerPackets} 帧"
            } else {
                state.vehicle.externalControllerLink
            },
            status = if (state.vehicle.externalControllerOnline) DeviceStatus.Online else DeviceStatus.Unknown,
            modifier = Modifier.fillMaxWidth(),
        )
        Spacer(Modifier.height(5.dp))
        Text(
            "该状态来自 ESP8266 接收计数；连续 400 ms 没有合法意图帧会自动变为离线。",
            color = CockpitColors.Muted,
            fontSize = 12.sp,
        )
        Spacer(Modifier.height(16.dp))
        Text("踏板深度", fontSize = 19.sp, fontWeight = FontWeight.Bold)
        Spacer(Modifier.height(8.dp))
        PedalBar("油门", state.vehicle.throttle, Color(0xFF159C70), Color(0xFF50E6A9))
        Spacer(Modifier.height(11.dp))
        PedalBar("刹车", state.vehicle.brake, Color(0xFFE54B62), Color(0xFFFF8A78))
    }
}

@Composable
private fun SteeringCard(state: DashboardState, compact: Boolean) {
    CockpitCard {
        Text("模拟方向盘", fontSize = 19.sp, fontWeight = FontWeight.Bold)
        Box(Modifier.fillMaxWidth(), contentAlignment = Alignment.Center) {
            SteeringWheelGauge(
                actualX10 = state.vehicle.wheelActualX10,
                targetX10 = state.vehicle.wheelTargetX10,
                actualKnown = state.vehicle.wheelAngleKnown,
                showIdeal = state.vehicle.showIdeal,
                compact = compact,
            )
        }
        Spacer(Modifier.height(8.dp))
        Text(
            "绿色方向盘与指针同步硬件角度；红色指针仅表示模拟智能驾驶的理想位置，不参与控制。",
            color = CockpitColors.Muted,
            fontSize = 13.sp,
            modifier = Modifier.fillMaxWidth(),
            textAlign = TextAlign.Center,
        )
    }
}

@Composable
private fun MetricsCard(state: DashboardState, compact: Boolean) {
    CockpitCard {
        if (compact) {
            Column(verticalArrangement = Arrangement.spacedBy(10.dp)) {
                Row(Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.spacedBy(10.dp)) {
                    MetricTile("当前模式", state.vehicle.mode, CockpitColors.Blue, Modifier.weight(1f))
                    MetricTile("实际挡位", state.vehicle.actualGear, modifier = Modifier.weight(1f))
                }
                Row(Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.spacedBy(10.dp)) {
                    MetricTile("实际 / 目标角度", "${state.vehicle.actualAngle}° / ${state.vehicle.targetAngle}°", modifier = Modifier.weight(1f))
                    MetricTile("执行结果", state.vehicle.ack.toString(), modifier = Modifier.weight(1f))
                }
            }
        } else {
            Row(Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.spacedBy(10.dp)) {
                MetricTile("当前模式", state.vehicle.mode, CockpitColors.Blue, Modifier.weight(1f))
                MetricTile("实际挡位", state.vehicle.actualGear, modifier = Modifier.weight(1f))
                MetricTile("实际 / 目标角度", "${state.vehicle.actualAngle}° / ${state.vehicle.targetAngle}°", modifier = Modifier.weight(1f))
                MetricTile("执行结果", state.vehicle.ack.toString(), modifier = Modifier.weight(1f))
            }
        }
    }
}

@Composable
private fun SteeringRangeCard(state: DashboardState, controller: SmartDriveController) {
    val vehicle = state.vehicle
    val switchAction = if (vehicle.steeringRangeMode == SteeringRangeMode.Normal) {
        ControlAction.SteeringRangeDemo
    } else {
        ControlAction.SteeringRangeNormal
    }
    val deniedReason = actionDeniedReason(state, switchAction)

    CockpitCard {
        Text("方向盘控制范围", fontSize = 19.sp, fontWeight = FontWeight.Bold)
        Spacer(Modifier.height(10.dp))
        Row(Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.spacedBy(10.dp)) {
            MetricTile(
                "当前配置",
                vehicle.steeringRangeName,
                if (vehicle.steeringRangeMode == SteeringRangeMode.Demo) CockpitColors.Yellow else CockpitColors.Blue,
                Modifier.weight(1f),
            )
            MetricTile(
                "左右半程",
                "±${vehicle.steeringRangeDegrees / 2}°",
                modifier = Modifier.weight(1f),
            )
        }
        Spacer(Modifier.height(9.dp))
        ControlButton(state, switchAction, CockpitColors.PrimaryButton) {
            controller.performAction(switchAction)
        }
        Spacer(Modifier.height(7.dp))
        Text(
            "正常 1440° 为 ±720°；演示 720° 为 ±360°。切换命令通过 ESP8266 新配置帧发送，并以方向盘端应答和状态回报为准。",
            color = CockpitColors.Muted,
            fontSize = 13.sp,
            lineHeight = 20.sp,
        )
        if (deniedReason != null) {
            Spacer(Modifier.height(5.dp))
            Text("切换条件：$deniedReason", color = CockpitColors.Yellow, fontSize = 13.sp)
        }
    }
}

@Composable
private fun ControlSourceCard(state: DashboardState, controller: SmartDriveController) {
    val vehicle = state.vehicle
    CockpitCard {
        Text("智能驾驶意图来源", fontSize = 19.sp, fontWeight = FontWeight.Bold)
        Spacer(Modifier.height(10.dp))
        Row(Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.spacedBy(10.dp)) {
            MetricTile("当前来源", vehicle.controlSourceName, CockpitColors.Blue, Modifier.weight(1f))
            MetricTile(
                "外部控制器",
                vehicle.externalControllerLink,
                if (vehicle.externalControllerOnline) CockpitColors.Green else CockpitColors.Yellow,
                Modifier.weight(1f),
            )
        }
        Spacer(Modifier.height(9.dp))
        FlowRow(
            horizontalArrangement = Arrangement.spacedBy(5.dp),
            verticalArrangement = Arrangement.spacedBy(5.dp),
        ) {
            ControlButton(state, ControlAction.SelectFixedSource, CockpitColors.DemoButton) {
                controller.performAction(ControlAction.SelectFixedSource)
            }
            ControlButton(state, ControlAction.SelectExternalSource, CockpitColors.PrimaryButton) {
                controller.performAction(ControlAction.SelectExternalSource)
            }
        }
        Spacer(Modifier.height(9.dp))
        Text(
            "电位器控制器连接 ${vehicle.controllerSsid} 后，以 50 Hz UDP 发送到 ${vehicle.controllerUdpEndpoint}。" +
                "切换来源会先安全释放当前智能驾驶；外部控制器仍必须经 ESP8266 和双端确认，不能直接控制方向盘。",
            color = CockpitColors.Muted,
            fontSize = 13.sp,
            lineHeight = 20.sp,
        )
        if (vehicle.controlSource == ControlSource.ExternalController && !vehicle.externalControllerOnline) {
            Spacer(Modifier.height(7.dp))
            Text(
                "当前已选择外部来源，但控制器尚未上线；请求接管保持禁用。",
                color = CockpitColors.Yellow,
                fontSize = 13.sp,
            )
        }
        Spacer(Modifier.height(10.dp))
        Column(
            Modifier.fillMaxWidth()
                .background(CockpitColors.InnerPanel, RoundedCornerShape(12.dp))
                .border(1.dp, CockpitColors.Blue.copy(alpha = .7f), RoundedCornerShape(12.dp))
                .padding(12.dp),
        ) {
            Text("当前下一步", color = CockpitColors.Blue, fontWeight = FontWeight.Bold, fontSize = 14.sp)
            Spacer(Modifier.height(5.dp))
            Text(
                externalControllerNextStep(state),
                color = if (vehicle.mode == "智能驾驶") CockpitColors.Green else CockpitColors.PrimaryText,
                fontSize = 14.sp,
                lineHeight = 21.sp,
            )
        }
        Spacer(Modifier.height(8.dp))
        Text(
            "最近回人驾原因：${vehicle.lastManualCause}",
            color = if (vehicle.lastManualCause == "尚未发生人驾切换") CockpitColors.Muted else CockpitColors.Yellow,
            fontSize = 13.sp,
            lineHeight = 19.sp,
        )
    }
}

@Composable
private fun SafetyOperationsCard(
    state: DashboardState,
    controller: SmartDriveController,
    onOriginSet: () -> Unit,
) {
    CockpitCard {
        Text("安全操作", fontSize = 19.sp, fontWeight = FontWeight.Bold)
        Spacer(Modifier.height(8.dp))
        Row(verticalAlignment = Alignment.CenterVertically) {
            Checkbox(
                checked = state.safetyConfirmed,
                onCheckedChange = controller::setSafetyConfirmed,
                colors = CheckboxDefaults.colors(checkedColor = CockpitColors.PrimaryButton),
            )
            Text("我确认在安全台架或仿真环境中操作", fontSize = 14.sp)
        }
        Spacer(Modifier.height(5.dp))
        FlowRow(horizontalArrangement = Arrangement.spacedBy(3.dp), verticalArrangement = Arrangement.spacedBy(3.dp)) {
            listOf(
                ControlAction.Connect,
                ControlAction.Takeover,
                ControlAction.Confirm,
                ControlAction.AssistAccept,
                ControlAction.AssistReject,
                ControlAction.Release,
                ControlAction.Recover,
            ).forEach { action ->
                ControlButton(state, action, actionColor(action)) { controller.performAction(action) }
            }
            ControlButton(state, ControlAction.OriginSet, CockpitColors.DangerButton, onOriginSet)
            ControlButton(state, ControlAction.EmergencyStop, CockpitColors.DangerButton) {
                controller.performAction(ControlAction.EmergencyStop)
            }
        }
        Spacer(Modifier.height(8.dp))
        Text(
            "设置机械零点前：方向盘位于机械中心、小车停止并挂 N 挡；请求发出后还必须在 ESP32-S3 上按 GPIO37。急停按钮不受安全勾选限制。",
            color = CockpitColors.Muted,
            fontSize = 13.sp,
            lineHeight = 20.sp,
        )
    }
}

@Composable
private fun DemoCard(state: DashboardState, controller: SmartDriveController) {
    CockpitCard {
        Text("固定示例程序", fontSize = 19.sp, fontWeight = FontWeight.Bold)
        Spacer(Modifier.height(7.dp))
        Text(
            "D 挡 60 km/h → -45° → +45° → 回中 → R 挡 30 km/h → N 挡停车。此示例会真实下发目标，只允许在安全台架运行。",
            color = CockpitColors.Muted,
            fontSize = 13.sp,
            lineHeight = 20.sp,
        )
        Spacer(Modifier.height(7.dp))
        Row {
            ControlButton(state, ControlAction.DemoStart, CockpitColors.DemoButton) {
                controller.performAction(ControlAction.DemoStart)
            }
            Spacer(Modifier.width(4.dp))
            ControlButton(state, ControlAction.DemoStop, CockpitColors.SecondaryButton) {
                controller.performAction(ControlAction.DemoStop)
            }
        }
    }
}

@Composable
private fun EventCard(state: DashboardState) {
    CockpitCard {
        Row(Modifier.fillMaxWidth()) {
            Box(Modifier.width(3.dp).height(58.dp).background(CockpitColors.Blue, RoundedCornerShape(3.dp)))
            Spacer(Modifier.width(12.dp))
            Column(Modifier.weight(1f)) {
                Text("当前事件", fontWeight = FontWeight.Bold)
                Spacer(Modifier.height(4.dp))
                Text(state.vehicle.event, color = CockpitColors.PrimaryText)
                Spacer(Modifier.height(7.dp))
                Text(
                    "CONTROL 100Hz · 状态显示 20Hz · UART 460800 8N1 · 固件 ${state.vehicle.firmware}",
                    color = CockpitColors.Muted,
                    fontSize = 12.sp,
                )
            }
        }
    }
}

@Composable
private fun DriveLogCard(state: DashboardState, controller: SmartDriveController) {
    val log = state.driveLog
    val settings = log.settings
    val viewer by controller.driveLogViewer.collectAsState()
    CockpitCard {
        Row(Modifier.fillMaxWidth(), verticalAlignment = Alignment.CenterVertically) {
            Column(Modifier.weight(1f)) {
                Text("行车日志（自动环形记录）", fontSize = 19.sp, fontWeight = FontWeight.Bold)
                Spacer(Modifier.height(4.dp))
                Text(
                    if (log.recording) "● 正在记录" else "○ 记录未启动",
                    color = if (log.recording) CockpitColors.Green else CockpitColors.Red,
                    fontSize = 13.sp,
                )
            }
            Text(
                "${formatDuration(log.bufferedSeconds)} · ${log.frameCount} 帧 · ${formatBytes(log.storedBytes)}",
                color = CockpitColors.Muted,
                fontSize = 12.sp,
                textAlign = TextAlign.End,
            )
        }
        Spacer(Modifier.height(12.dp))
        HorizontalDivider(color = CockpitColors.Border)
        Spacer(Modifier.height(12.dp))

        Text("环形缓存上限：${settings.retentionMinutes} 分钟（默认 20，可在软件内调至 60）", fontSize = 14.sp)
        Slider(
            value = settings.retentionMinutes.toFloat(),
            onValueChange = { controller.setLogRetentionMinutes(it.roundToInt()) },
            valueRange = 1f..60f,
            steps = 58,
        )
        Text("本次导出最近：${settings.exportMinutes} 分钟", fontSize = 14.sp)
        Slider(
            value = settings.exportMinutes.toFloat(),
            onValueChange = { controller.setLogExportMinutes(it.roundToInt()) },
            enabled = settings.retentionMinutes > 1,
            valueRange = 1f..settings.retentionMinutes.coerceAtLeast(2).toFloat(),
            steps = (settings.retentionMinutes - 2).coerceAtLeast(0),
        )

        Text("画面压缩 / 采样", color = CockpitColors.Muted, fontSize = 13.sp)
        Spacer(Modifier.height(5.dp))
        FlowRow(
            horizontalArrangement = Arrangement.spacedBy(6.dp),
            verticalArrangement = Arrangement.spacedBy(6.dp),
        ) {
            DriveLogCompression.entries.forEach { compression ->
                val selected = compression == settings.compression
                Button(
                    onClick = { controller.setLogCompression(compression) },
                    colors = ButtonDefaults.buttonColors(
                        containerColor = if (selected) CockpitColors.PrimaryButton else CockpitColors.SecondaryButton,
                    ),
                    shape = RoundedCornerShape(10.dp),
                ) {
                    Text("${compression.label} · ${compression.framesPerSecond} fps", fontSize = 12.sp)
                }
            }
        }
        Spacer(Modifier.height(4.dp))
        Text(
            "${settings.compression.description}；JPEG 保持摄像头原始压缩，导出 ZIP 另压缩遥测、索引和播放器。",
            color = CockpitColors.Muted,
            fontSize = 12.sp,
            lineHeight = 18.sp,
        )
        Spacer(Modifier.height(9.dp))
        FlowRow(horizontalArrangement = Arrangement.spacedBy(6.dp), verticalArrangement = Arrangement.spacedBy(6.dp)) {
            Button(
                onClick = controller::exportDriveLog,
                enabled = !log.exporting && (log.frameCount > 0 || log.telemetryCount > 0),
                colors = ButtonDefaults.buttonColors(containerColor = CockpitColors.PrimaryButton),
                shape = RoundedCornerShape(10.dp),
            ) {
                Text(if (log.exporting) "正在压缩导出…" else "导出最近 ${settings.exportMinutes} 分钟")
            }
            Button(
                onClick = controller::openExportedDriveLog,
                enabled = !log.exporting && log.lastExportPath != null,
                colors = ButtonDefaults.buttonColors(containerColor = CockpitColors.DemoButton),
                shape = RoundedCornerShape(10.dp),
            ) {
                Text("在软件中打开记录")
            }
        }
        log.lastExportPath?.let { path ->
            Spacer(Modifier.height(8.dp))
            Text("已导出：$path", color = CockpitColors.Green, fontSize = 12.sp, lineHeight = 18.sp)
        }
        log.error?.let { error ->
            Spacer(Modifier.height(8.dp))
            Row(verticalAlignment = Alignment.CenterVertically) {
                Text(error, color = CockpitColors.Red, fontSize = 12.sp, modifier = Modifier.weight(1f))
                TextButton(onClick = controller::clearDriveLogError) { Text("关闭") }
            }
        }
        Spacer(Modifier.height(5.dp))
        Text(
            "导出包含 viewer.html、逐帧 JPEG、10 Hz telemetry.csv 与 frame_index.csv；记录字段包含画面、油门、刹车、实际/目标速度、驾驶模式、挡位、阿克曼角和方向盘转角。",
            color = CockpitColors.Muted,
            fontSize = 12.sp,
            lineHeight = 18.sp,
        )
        if (viewer.visible) {
            Spacer(Modifier.height(12.dp))
            HorizontalDivider(color = CockpitColors.Border)
            Spacer(Modifier.height(12.dp))
            DriveLogPlaybackPanel(viewer, controller)
        }
    }
}

@Composable
private fun DriveLogPlaybackPanel(viewer: DriveLogViewerState, controller: SmartDriveController) {
    Row(Modifier.fillMaxWidth(), verticalAlignment = Alignment.CenterVertically) {
        Text("导出记录回放", fontSize = 18.sp, fontWeight = FontWeight.Bold, modifier = Modifier.weight(1f))
        TextButton(onClick = controller::closeDriveLogViewer) { Text("关闭回放") }
    }
    Spacer(Modifier.height(8.dp))
    Box(
        Modifier.fillMaxWidth().aspectRatio(4f / 3f).clip(RoundedCornerShape(13.dp))
            .background(CockpitColors.VideoBackground)
            .border(1.dp, Color(0xFF27405A), RoundedCornerShape(13.dp)),
        contentAlignment = Alignment.Center,
    ) {
        val image = viewer.image
        if (image != null) {
            Image(
                bitmap = image,
                contentDescription = "导出行车记录画面",
                modifier = Modifier.fillMaxSize(),
                contentScale = ContentScale.Fit,
            )
        } else {
            Text(
                when {
                    viewer.loading -> "正在读取导出记录…"
                    viewer.error != null -> "记录画面不可用"
                    else -> "该记录没有画面帧"
                },
                color = CockpitColors.Muted,
            )
        }
        if (viewer.loading && image != null) {
            StatusBadge(
                "读取中",
                CockpitColors.Yellow,
                Modifier.align(Alignment.TopEnd).padding(8.dp),
            )
        }
    }
    if (viewer.frameCount > 0) {
        Spacer(Modifier.height(8.dp))
        Row(Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.SpaceBetween) {
            Text(
                "${formatDurationMillis(viewer.positionMs)} / ${formatDurationMillis(viewer.durationMs)}",
                color = CockpitColors.Muted,
                fontSize = 12.sp,
            )
            Text(
                "第 ${viewer.currentIndex + 1} / ${viewer.frameCount} 帧",
                color = CockpitColors.Muted,
                fontSize = 12.sp,
            )
        }
        Slider(
            value = viewer.currentIndex.toFloat(),
            onValueChange = { controller.seekDriveLogFrame(it.roundToInt()) },
            enabled = viewer.frameCount > 1,
            valueRange = 0f..viewer.frameCount.minus(1).coerceAtLeast(1).toFloat(),
            steps = (viewer.frameCount - 2).coerceAtLeast(0),
        )
        FlowRow(horizontalArrangement = Arrangement.spacedBy(6.dp), verticalArrangement = Arrangement.spacedBy(6.dp)) {
            Button(
                onClick = controller::toggleDriveLogPlayback,
                enabled = viewer.frameCount > 1,
                colors = ButtonDefaults.buttonColors(containerColor = CockpitColors.PrimaryButton),
                shape = RoundedCornerShape(10.dp),
            ) {
                Text(if (viewer.playing) "暂停" else "播放")
            }
            MetricTile("速度", "${viewer.actualSpeedKmh} km/h", modifier = Modifier.width(135.dp))
            MetricTile("油门 / 刹车", "${viewer.throttlePercent}% / ${viewer.brakePercent}%", modifier = Modifier.width(150.dp))
            MetricTile("驾驶模式", viewer.driveMode, modifier = Modifier.width(135.dp))
            MetricTile("方向盘", "${formatOne(viewer.steeringWheelAngleDeg)}°", modifier = Modifier.width(135.dp))
        }
    }
    viewer.error?.let { error ->
        Spacer(Modifier.height(8.dp))
        Text(error, color = CockpitColors.Red, fontSize = 12.sp)
    }
    viewer.archivePath?.let { path ->
        Spacer(Modifier.height(7.dp))
        Text("正在打开：$path", color = CockpitColors.Muted, fontSize = 11.sp, lineHeight = 17.sp)
    }
}

@Composable
private fun DiagnosticsCard(state: DashboardState, controller: SmartDriveController) {
    CockpitCard(
        modifier = Modifier.clickable { controller.setDiagnosticsExpanded(!state.diagnosticsExpanded) },
    ) {
        Row(Modifier.fillMaxWidth(), verticalAlignment = Alignment.CenterVertically) {
            Text("通信诊断", fontSize = 19.sp, fontWeight = FontWeight.Bold, modifier = Modifier.weight(1f))
            Text(if (state.diagnosticsExpanded) "▲" else "▼", color = CockpitColors.Muted)
        }
        if (state.diagnosticsExpanded) {
            Spacer(Modifier.height(12.dp))
            HorizontalDivider(color = CockpitColors.Border)
            Spacer(Modifier.height(12.dp))
            DiagnosticsGrid(state.diagnostics)
        }
    }
}

@Composable
private fun DiagnosticsGrid(diag: Diagnostics) {
    FlowRow(
        modifier = Modifier.fillMaxWidth(),
        horizontalArrangement = Arrangement.spacedBy(10.dp),
        verticalArrangement = Arrangement.spacedBy(10.dp),
        maxItemsInEachRow = 3,
    ) {
        listOf(
            "故障码" to diag.fault,
            "释放原因" to diag.releaseReason,
            "最后帧类型" to diag.lastType,
            "接收帧数" to diag.rxFrames,
            "CRC 错误" to diag.crcErrors,
            "READY 次数" to diag.readyCount,
            "CONTROL 发送" to diag.controlCount,
            "CONTROL 最大间隔(ms)" to diag.maxGapMs,
            "ACK 超时次数" to diag.ackTimeouts,
            "UART 发送错误" to diag.sendErrors,
            "当前重试次数" to diag.retry,
            "外部 UDP 接收" to diag.controllerRx,
            "外部帧拒绝" to diag.controllerReject,
            "外部控制超时" to diag.controllerTimeout,
        ).forEach { (label, value) ->
            MetricTile(label, value.toString(), modifier = Modifier.width(190.dp))
        }
    }
}

@Composable
private fun CockpitCard(
    modifier: Modifier = Modifier.fillMaxWidth(),
    padding: androidx.compose.ui.unit.Dp = 17.dp,
    content: @Composable ColumnScope.() -> Unit,
) {
    Column(
        modifier.shadow(12.dp, RoundedCornerShape(18.dp), ambientColor = Color.Black.copy(.25f))
            .clip(RoundedCornerShape(18.dp))
            .background(Brush.linearGradient(listOf(CockpitColors.PanelStart, CockpitColors.PanelEnd)))
            .border(1.dp, CockpitColors.Border, RoundedCornerShape(18.dp))
            .padding(padding),
        content = content,
    )
}

private enum class DeviceStatus { Online, Offline, Unknown }

@Composable
private fun ConnectionTile(title: String, label: String, status: DeviceStatus, modifier: Modifier = Modifier) {
    val color = when (status) {
        DeviceStatus.Online -> CockpitColors.Green
        DeviceStatus.Offline -> CockpitColors.Red
        DeviceStatus.Unknown -> CockpitColors.Yellow
    }
    Column(
        modifier.background(CockpitColors.InnerPanel, RoundedCornerShape(13.dp))
            .border(1.dp, Color(0xFF233B53), RoundedCornerShape(13.dp)).padding(13.dp),
    ) {
        Text(title, color = CockpitColors.Muted, fontSize = 13.sp, maxLines = 1, overflow = TextOverflow.Ellipsis)
        Spacer(Modifier.height(7.dp))
        Row(verticalAlignment = Alignment.CenterVertically) {
            Canvas(Modifier.size(17.dp)) { drawCircle(color, 5.dp.toPx(), center) }
            Text(label, color = CockpitColors.PrimaryText, fontSize = 17.sp, fontWeight = FontWeight.Bold, maxLines = 1)
        }
    }
}

@Composable
private fun PedalBar(label: String, value: Int, startColor: Color, endColor: Color) {
    val safeValue = value.coerceIn(0, 100)
    Row(Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.SpaceBetween) {
        Text(label, color = CockpitColors.Muted, fontSize = 14.sp)
        Text("$safeValue%", fontWeight = FontWeight.Bold)
    }
    Spacer(Modifier.height(6.dp))
    Box(
        Modifier.fillMaxWidth().height(15.dp).clip(RoundedCornerShape(10.dp))
            .background(CockpitColors.Background)
            .border(1.dp, Color(0xFF223950), RoundedCornerShape(10.dp)),
    ) {
        Box(
            Modifier.fillMaxWidth(safeValue / 100f).fillMaxHeight()
                .background(Brush.horizontalGradient(listOf(startColor, endColor)), RoundedCornerShape(10.dp)),
        )
    }
}

@Composable
private fun MetricTile(
    label: String,
    value: String,
    valueColor: Color = CockpitColors.ValueText,
    modifier: Modifier = Modifier,
) {
    Column(
        modifier.background(CockpitColors.InnerPanel, RoundedCornerShape(12.dp))
            .border(1.dp, Color(0xFF1C3045), RoundedCornerShape(12.dp)).padding(12.dp),
    ) {
        Text(label, color = CockpitColors.Muted, fontSize = 13.sp, maxLines = 2)
        Spacer(Modifier.height(6.dp))
        Text(value, color = valueColor, fontSize = 21.sp, fontWeight = FontWeight.Bold, maxLines = 2, overflow = TextOverflow.Ellipsis)
    }
}

@Composable
private fun ControlButton(
    state: DashboardState,
    action: ControlAction,
    color: Color,
    onClick: () -> Unit,
) {
    val busy = state.busyAction != null && action != ControlAction.EmergencyStop
    val enabled = !busy && actionDeniedReason(state, action) == null
    Button(
        onClick = onClick,
        enabled = enabled,
        colors = ButtonDefaults.buttonColors(
            containerColor = color,
            contentColor = Color.White,
            disabledContainerColor = color.copy(alpha = .38f),
            disabledContentColor = Color.White.copy(alpha = .55f),
        ),
        shape = RoundedCornerShape(10.dp),
    ) {
        Text(if (state.busyAction == action) "处理中…" else action.label, fontSize = 13.sp)
    }
}

@Composable
private fun CompactButton(label: String, color: Color, onClick: () -> Unit) {
    Button(
        onClick = onClick,
        colors = ButtonDefaults.buttonColors(containerColor = color),
        shape = RoundedCornerShape(10.dp),
        contentPadding = androidx.compose.foundation.layout.PaddingValues(horizontal = 12.dp, vertical = 8.dp),
    ) { Text(label, fontSize = 12.sp) }
}

@Composable
private fun StatusBadge(text: String, color: Color, modifier: Modifier = Modifier) {
    Text(
        text = text,
        color = color,
        fontSize = 12.sp,
        modifier = modifier.background(Color(0xD9091523), RoundedCornerShape(12.dp))
            .padding(horizontal = 9.dp, vertical = 5.dp),
        maxLines = 1,
        overflow = TextOverflow.Ellipsis,
    )
}

private fun videoStatusColor(state: VideoConnectionState): Color = when (state) {
    VideoConnectionState.Streaming -> CockpitColors.Green
    VideoConnectionState.Offline -> CockpitColors.Red
    VideoConnectionState.Stopped -> CockpitColors.Muted
    VideoConnectionState.Connecting, VideoConnectionState.Reconnecting -> CockpitColors.Yellow
}

private fun actionColor(action: ControlAction): Color = when (action) {
    ControlAction.Takeover -> CockpitColors.PrimaryButton
    ControlAction.EmergencyStop, ControlAction.OriginSet -> CockpitColors.DangerButton
    ControlAction.DemoStart, ControlAction.SteeringRangeDemo -> CockpitColors.DemoButton
    ControlAction.SteeringRangeNormal -> CockpitColors.PrimaryButton
    else -> CockpitColors.SecondaryButton
}

private fun formatOne(value: Double): String = ((value * 10.0).roundToInt() / 10.0).toString()

private fun formatDuration(seconds: Long): String {
    val safe = seconds.coerceAtLeast(0)
    return "${safe / 60}:${(safe % 60).toString().padStart(2, '0')}"
}

private fun formatDurationMillis(milliseconds: Long): String {
    val safe = milliseconds.coerceAtLeast(0)
    val totalSeconds = safe / 1_000
    val tenths = (safe % 1_000) / 100
    return "${totalSeconds / 60}:${(totalSeconds % 60).toString().padStart(2, '0')}.$tenths"
}

private fun formatBytes(bytes: Long): String = when {
    bytes >= 1024L * 1024L -> "${((bytes / 1024.0 / 1024.0) * 10).roundToInt() / 10.0} MB"
    bytes >= 1024L -> "${((bytes / 1024.0) * 10).roundToInt() / 10.0} KB"
    else -> "$bytes B"
}
