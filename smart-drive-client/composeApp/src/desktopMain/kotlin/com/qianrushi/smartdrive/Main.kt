package com.qianrushi.smartdrive

import androidx.compose.runtime.DisposableEffect
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.ui.res.painterResource
import androidx.compose.ui.unit.dp
import androidx.compose.ui.window.Window
import androidx.compose.ui.window.application
import androidx.compose.ui.window.rememberWindowState
import java.awt.event.WindowAdapter
import java.awt.event.WindowEvent

fun main() = application {
    val controller = remember { SmartDriveController() }
    val awaitingWifiSelection = remember { mutableStateOf(false) }
    val windowState = rememberWindowState(width = 1100.dp, height = 800.dp)
    val appIcon = painterResource("app-icon.png")
    Window(
        onCloseRequest = {
            controller.dispose()
            exitApplication()
        },
        title = "智能驾驶控制台",
        state = windowState,
        icon = appIcon,
    ) {
        DisposableEffect(window) {
            val focusListener = object : WindowAdapter() {
                override fun windowGainedFocus(event: WindowEvent) {
                    if (awaitingWifiSelection.value) {
                        awaitingWifiSelection.value = false
                        controller.refreshNetwork()
                    }
                }
            }
            window.addWindowFocusListener(focusListener)
            onDispose { window.removeWindowFocusListener(focusListener) }
        }
        controller.start()
        App(
            controller = controller,
            onOpenWifiSettings = {
                awaitingWifiSelection.value = true
                if (!openWindowsWifiPanel()) {
                    awaitingWifiSelection.value = false
                    controller.notifyWifiSelectionFailed()
                }
            },
            onRefreshNetwork = controller::refreshNetwork,
        )
    }
}

private fun openWindowsWifiPanel(): Boolean = runCatching {
    ProcessBuilder("explorer.exe", "ms-availablenetworks:").start()
}.recoverCatching {
    ProcessBuilder("explorer.exe", "ms-settings:network-wifi").start()
}.isSuccess
