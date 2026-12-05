package com.qianrushi.smartdrive

import androidx.compose.runtime.Composable
import com.qianrushi.smartdrive.ui.DashboardScreen
import com.qianrushi.smartdrive.ui.SmartDriveTheme

@Composable
fun App(
    controller: SmartDriveController,
    onOpenWifiSettings: () -> Unit,
    onRefreshNetwork: () -> Unit,
) {
    SmartDriveTheme {
        DashboardScreen(controller, onOpenWifiSettings, onRefreshNetwork)
    }
}
