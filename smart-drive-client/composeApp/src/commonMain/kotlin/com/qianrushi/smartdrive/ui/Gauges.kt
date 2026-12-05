package com.qianrushi.smartdrive.ui

import androidx.compose.animation.core.LinearEasing
import androidx.compose.animation.core.animateFloatAsState
import androidx.compose.animation.core.tween
import androidx.compose.foundation.Canvas
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.Spacer
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.height
import androidx.compose.foundation.layout.size
import androidx.compose.foundation.layout.width
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.runtime.getValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.geometry.Offset
import androidx.compose.ui.geometry.Size
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.graphics.StrokeCap
import androidx.compose.ui.graphics.drawscope.Stroke
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import kotlin.math.PI
import kotlin.math.cos
import kotlin.math.sin

@Composable
fun SpeedGauge(actualSpeed: Int, targetSpeed: Int, compact: Boolean) {
    val speed by animateFloatAsState(
        targetValue = actualSpeed.coerceIn(0, 150).toFloat(),
        animationSpec = tween(115, easing = LinearEasing),
    )
    val diameter = if (compact) 220.dp else 240.dp
    Column(horizontalAlignment = Alignment.CenterHorizontally) {
        Box(Modifier.size(diameter), contentAlignment = Alignment.Center) {
            Canvas(Modifier.fillMaxSize()) {
                val stroke = 20.dp.toPx()
                val inset = stroke / 2 + 2.dp.toPx()
                val arcSize = Size(size.width - inset * 2, size.height - inset * 2)
                drawArc(
                    color = Color(0xFF243549),
                    startAngle = 135f,
                    sweepAngle = 270f,
                    useCenter = false,
                    topLeft = Offset(inset, inset),
                    size = arcSize,
                    style = Stroke(stroke, cap = StrokeCap.Round),
                )
                drawArc(
                    color = CockpitColors.Green,
                    startAngle = 135f,
                    sweepAngle = 270f * (speed / 150f),
                    useCenter = false,
                    topLeft = Offset(inset, inset),
                    size = arcSize,
                    style = Stroke(stroke, cap = StrokeCap.Round),
                )
                val center = Offset(size.width / 2f, size.height / 2f)
                val angle = (135f + 270f * speed / 150f) * PI.toFloat() / 180f
                val length = size.minDimension * .33f
                val end = Offset(center.x + cos(angle) * length, center.y + sin(angle) * length)
                drawLine(CockpitColors.Red, center, end, 3.dp.toPx(), StrokeCap.Round)
                drawCircle(Color(0xFFD7E6F2), 8.dp.toPx(), center)
            }
            Column(horizontalAlignment = Alignment.CenterHorizontally) {
                Text(
                    text = speed.toInt().toString(),
                    color = CockpitColors.PrimaryText,
                    fontSize = if (compact) 54.sp else 60.sp,
                    fontWeight = FontWeight.Bold,
                )
                Text("km/h", color = CockpitColors.Muted, fontSize = 14.sp)
            }
            Row(
                modifier = Modifier.align(Alignment.BottomCenter).width(diameter - 52.dp),
                horizontalArrangement = Arrangement.SpaceBetween,
            ) {
                Text("0", color = CockpitColors.Muted, fontSize = 12.sp)
                Text("150", color = CockpitColors.Muted, fontSize = 12.sp)
            }
        }
        Spacer(Modifier.height(2.dp))
        Row(verticalAlignment = Alignment.CenterVertically) {
            Text("目标速度", color = CockpitColors.Muted, fontSize = 14.sp)
            Spacer(Modifier.width(8.dp))
            Text("$targetSpeed km/h", color = CockpitColors.PrimaryText, fontWeight = FontWeight.Bold)
        }
    }
}

@Composable
fun SteeringWheelGauge(
    actualX10: Int,
    targetX10: Int,
    actualKnown: Boolean,
    showIdeal: Boolean,
    compact: Boolean,
) {
    val actualDegrees by animateFloatAsState(
        targetValue = -actualX10 / 10f,
        animationSpec = tween(110, easing = LinearEasing),
    )
    val targetDegrees by animateFloatAsState(
        targetValue = -targetX10 / 10f,
        animationSpec = tween(110, easing = LinearEasing),
    )
    val diameter = if (compact) 230.dp else 250.dp
    Column(horizontalAlignment = Alignment.CenterHorizontally) {
        Canvas(Modifier.size(diameter)) {
            val center = Offset(size.width / 2f, size.height / 2f)
            val radius = size.minDimension / 2f - 25.dp.toPx()
            drawCircle(
                color = Color(0xFF536B82),
                radius = radius,
                center = center,
                style = Stroke(16.dp.toPx()),
            )
            drawCircle(
                color = Color(0xFF7891A8),
                radius = radius - 8.dp.toPx(),
                center = center,
                style = Stroke(2.dp.toPx()),
            )

            listOf(-90f, 30f, 150f).forEach { baseAngle ->
                val radians = (baseAngle + actualDegrees) * PI.toFloat() / 180f
                val end = Offset(
                    center.x + cos(radians) * 82.dp.toPx(),
                    center.y + sin(radians) * 82.dp.toPx(),
                )
                drawLine(Color(0xFF536B82), center, end, 11.dp.toPx(), StrokeCap.Round)
            }

            fun pointer(angleDegrees: Float, color: Color, width: Float, alpha: Float) {
                val radians = (-90f + angleDegrees) * PI.toFloat() / 180f
                val end = Offset(
                    center.x + cos(radians) * (radius - 4.dp.toPx()),
                    center.y + sin(radians) * (radius - 4.dp.toPx()),
                )
                drawLine(color.copy(alpha = alpha), center, end, width, StrokeCap.Round)
            }
            pointer(actualDegrees, CockpitColors.Green, 4.dp.toPx(), if (actualKnown) 1f else .2f)
            if (showIdeal) pointer(targetDegrees, CockpitColors.Red, 3.dp.toPx(), 1f)
            drawCircle(Color(0xFF344C63), 16.dp.toPx(), center)
            drawCircle(Color(0xFFD7E6F2), 9.dp.toPx(), center)
        }
        Row(horizontalArrangement = Arrangement.Center, verticalAlignment = Alignment.CenterVertically) {
            LegendDot(CockpitColors.Green)
            Text(
                if (actualKnown) "当前角度 ${formatAngle(actualX10)}" else "当前角度 --",
                color = CockpitColors.PrimaryText,
                fontSize = 14.sp,
            )
            Spacer(Modifier.width(24.dp))
            LegendDot(CockpitColors.Red)
            Text(
                if (showIdeal) "理想角度 ${formatAngle(targetX10)}" else "模拟运行时显示",
                color = CockpitColors.PrimaryText,
                fontSize = 14.sp,
            )
        }
    }
}

@Composable
private fun LegendDot(color: Color) {
    Canvas(Modifier.size(18.dp)) { drawCircle(color, 5.dp.toPx(), center) }
}

private fun formatAngle(valueX10: Int): String {
    val sign = if (valueX10 < 0) "-" else ""
    val absolute = kotlin.math.abs(valueX10)
    return "$sign${absolute / 10}.${absolute % 10}°"
}
