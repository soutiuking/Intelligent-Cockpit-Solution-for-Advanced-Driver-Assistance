package com.qianrushi.smartdrive.ui

import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.darkColorScheme
import androidx.compose.runtime.Composable
import androidx.compose.ui.graphics.Color

object CockpitColors {
    val Background = Color(0xFF07111E)
    val BackgroundGlow = Color(0xFF16324B)
    val PanelStart = Color(0xFF132337)
    val PanelEnd = Color(0xFF0D1827)
    val Border = Color(0xFF24364D)
    val InnerPanel = Color(0xFF0A1624)
    val VideoBackground = Color(0xFF050B12)
    val PrimaryText = Color(0xFFEDF6FF)
    val ValueText = Color(0xFFDFF3FF)
    val Muted = Color(0xFF91A4BA)
    val Blue = Color(0xFF46B8FF)
    val Green = Color(0xFF35D59A)
    val Red = Color(0xFFFF667C)
    val Yellow = Color(0xFFFFCB66)
    val PrimaryButton = Color(0xFF2489E8)
    val SecondaryButton = Color(0xFF354B65)
    val DangerButton = Color(0xFFCB3E54)
    val DemoButton = Color(0xFF7A55C7)
}

private val CockpitScheme = darkColorScheme(
    primary = CockpitColors.Blue,
    onPrimary = Color.White,
    secondary = CockpitColors.Green,
    error = CockpitColors.Red,
    background = CockpitColors.Background,
    onBackground = CockpitColors.PrimaryText,
    surface = CockpitColors.PanelEnd,
    onSurface = CockpitColors.PrimaryText,
)

@Composable
fun SmartDriveTheme(content: @Composable () -> Unit) {
    MaterialTheme(colorScheme = CockpitScheme, content = content)
}
