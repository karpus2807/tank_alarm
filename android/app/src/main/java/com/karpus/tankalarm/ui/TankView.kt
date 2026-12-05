package com.karpus.tankalarm.ui

import androidx.compose.animation.core.LinearEasing
import androidx.compose.animation.core.RepeatMode
import androidx.compose.animation.core.animateFloat
import androidx.compose.animation.core.animateFloatAsState
import androidx.compose.animation.core.infiniteRepeatable
import androidx.compose.animation.core.rememberInfiniteTransition
import androidx.compose.animation.core.tween
import androidx.compose.foundation.Canvas
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.height
import androidx.compose.runtime.Composable
import androidx.compose.runtime.getValue
import androidx.compose.ui.Modifier
import androidx.compose.ui.geometry.CornerRadius
import androidx.compose.ui.geometry.Offset
import androidx.compose.ui.geometry.Size
import androidx.compose.ui.graphics.Brush
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.graphics.Path
import androidx.compose.ui.graphics.PathEffect
import androidx.compose.ui.graphics.StrokeCap
import androidx.compose.ui.graphics.drawscope.Stroke
import androidx.compose.ui.graphics.drawscope.clipRect
import androidx.compose.ui.text.TextStyle
import androidx.compose.ui.text.drawText
import androidx.compose.ui.text.rememberTextMeasurer
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import kotlin.math.sin

@Composable
fun TankGraphic(
    percent: Float?,
    sensorOn: Boolean,
    distanceCm: Float? = null,
    emptyCm: Float? = null,
    fullCm: Float? = null,
) {
    val totalCm = 100f
    val blindCm = 20f
    val usefulSpan = 80f
    val targetCm = when {
        distanceCm != null -> distanceCm.coerceIn(blindCm, totalCm)
        percent != null -> blindCm + (1f - percent.coerceIn(0f, 100f) / 100f) * usefulSpan
        else -> totalCm
    }
    val animatedCm by animateFloatAsState(
        targetValue = targetCm,
        animationSpec = tween(900),
        label = "water",
    )
    val motion = rememberInfiniteTransition(label = "water-motion")
    val wave by motion.animateFloat(
        initialValue = 0f,
        targetValue = 6.2832f,
        animationSpec = infiniteRepeatable(tween(2200, easing = LinearEasing), RepeatMode.Restart),
        label = "wave",
    )
    val rise by motion.animateFloat(
        initialValue = 0f,
        targetValue = 1f,
        animationSpec = infiniteRepeatable(tween(3200, easing = LinearEasing), RepeatMode.Restart),
        label = "bubbles",
    )
    val glow by motion.animateFloat(
        initialValue = 0.45f,
        targetValue = 1f,
        animationSpec = infiniteRepeatable(tween(850), RepeatMode.Reverse),
        label = "led",
    )
        val labels = rememberTextMeasurer()
        val echo by motion.animateFloat(
            initialValue = 0f,
            targetValue = 1f,
            animationSpec = infiniteRepeatable(tween(1600, easing = LinearEasing), RepeatMode.Restart),
            label = "echo",
        )
    Canvas(modifier = Modifier.fillMaxWidth().height(520.dp)) {
        val left = size.width * 0.40f
        val right = size.width * 0.94f
        val top = size.height * 0.14f
        val bottom = size.height * 0.90f
        val bodyW = right - left
        val bodyH = bottom - top
        val wall = 10f
        val innerLeft = left + wall
        val innerRight = right - wall
        val innerTop = top + wall
        val innerBottom = bottom - wall
        val innerH = innerBottom - innerTop

        val shell = Path().apply {
            moveTo(left, bottom - 10f)
            lineTo(left, top + 46f)
            quadraticTo(left - 6f, top + 12f, left - 18f, top - 10f)
            lineTo(right + 18f, top - 10f)
            quadraticTo(right + 6f, top + 12f, right, top + 46f)
            lineTo(right, bottom - 10f)
            close()
        }
        drawPath(shell, Color(0xFF102833))
        drawPath(shell, Color(0xFFE7EEF1), style = Stroke(width = 4f))
        drawRoundRect(
            color = Color(0xFFD7E0E4),
            topLeft = Offset(left - 22f, top - 18f),
            size = Size(bodyW + 44f, 16f),
            cornerRadius = CornerRadius(3f, 3f),
        )
        val mid = (left + right) / 2f
        val lidW = bodyW * 0.46f
        drawRoundRect(
            color = Color(0xFFF4F7F8),
            topLeft = Offset(mid - lidW / 2f, top - 58f),
            size = Size(lidW, 44f),
            cornerRadius = CornerRadius(12f, 12f),
        )
        drawRoundRect(
            color = Color(0xFF90A4AE),
            topLeft = Offset(mid - lidW / 2f, top - 58f),
            size = Size(lidW, 44f),
            cornerRadius = CornerRadius(12f, 12f),
            style = Stroke(width = 3f),
        )
        drawRoundRect(
            color = Color(0xFFB0BEC5),
            topLeft = Offset(mid - lidW / 2f + 12f, top - 46f),
            size = Size(lidW - 24f, 18f),
            cornerRadius = CornerRadius(8f, 8f),
            style = Stroke(width = 2f),
        )
        drawRoundRect(
            color = Color(0xFFCFD8DC),
            topLeft = Offset(mid - 12f, top - 70f),
            size = Size(24f, 16f),
            cornerRadius = CornerRadius(4f, 4f),
        )
        drawRoundRect(
            color = Color(0xFF9AA8B0),
            topLeft = Offset(left + 10f, bottom - 12f),
            size = Size(bodyW - 20f, 14f),
            cornerRadius = CornerRadius(3f, 3f),
        )
        fun yOf(cm: Float) = top + bodyH * (cm / totalCm).coerceIn(0f, 1f)
        val note = TextStyle(color = Color(0xFFB0BEC5), fontSize = 8.sp)
        val totalX = left - 168f
        val usefulX = left - 28f
        drawText(labels, "total", Offset(totalX - 4f, top - 28f), note)
        drawLine(Color(0xFF90A4AE), Offset(totalX, top), Offset(totalX, bottom), strokeWidth = 1.5f)
        for (cm in 0..totalCm.toInt()) {
            val y = top + bodyH * cm / totalCm
            val major = cm % 10 == 0
            drawLine(
                Color(0xFF90A4AE),
                Offset(totalX, y),
                Offset(totalX + if (major) 9f else 4f, y),
                strokeWidth = if (major) 1.5f else 1f,
            )
            if (major) drawText(labels, cm.toString(), Offset(totalX - 24f, y - 5f), note)
        }
        val usefulTop = yOf(blindCm)
        drawText(labels, "useful", Offset(usefulX - 4f, usefulTop - 16f), note)
        drawLine(Color(0xFF80CBC4), Offset(usefulX, usefulTop), Offset(usefulX, bottom), strokeWidth = 1.5f)
        for (cm in 0..usefulSpan.toInt()) {
            val y = usefulTop + (bottom - usefulTop) * cm / usefulSpan
            val major = cm % 10 == 0
            drawLine(
                Color(0xFF80CBC4),
                Offset(usefulX, y),
                Offset(usefulX + if (major) 9f else 4f, y),
                strokeWidth = if (major) 1.5f else 1f,
            )
            if (major) drawText(labels, cm.toString(), Offset(usefulX - 22f, y - 5f), note)
        }
        val usefulY = innerTop + innerH * (blindCm / totalCm)
        val level = innerTop + innerH * (animatedCm / totalCm)
        if (level > usefulY + 16f) {
            drawText(labels, "empty", Offset(left + 14f, usefulY + 6f), note)
        }

        val spanX = (innerRight - innerLeft).coerceAtLeast(1f)
        val amp = 5.5f
        fun along(x: Float) = (x - innerLeft) / spanX
        fun surfaceAt(x: Float): Float {
            val t = along(x)
            return level + sin(wave + t * 10f) * amp + sin(wave * 1.8f + t * 19f) * 2f
        }

        clipRect(innerLeft, innerTop, innerRight, innerBottom) {
            drawRect(
                color = Color(0xFF0B141A),
                topLeft = Offset(innerLeft, innerTop),
                size = Size(innerRight - innerLeft, (usefulY - innerTop).coerceAtLeast(0f)),
            )
            drawRect(
                brush = Brush.horizontalGradient(
                    listOf(Color(0xFF163848), Color(0xFF245066), Color(0xFF142E3C)),
                ),
                topLeft = Offset(innerLeft, usefulY),
                size = Size(innerRight - innerLeft, (innerBottom - usefulY).coerceAtLeast(0f)),
            )
            if (percent != null || distanceCm != null) {
                clipRect(innerLeft, usefulY, innerRight, innerBottom) {
                val water = Path().apply {
                    moveTo(innerLeft, innerBottom)
                    lineTo(innerLeft, surfaceAt(innerLeft))
                    val steps = 40
                    for (i in 0..steps) {
                        val x = innerLeft + (innerRight - innerLeft) * i / steps
                        lineTo(x, surfaceAt(x))
                    }
                    lineTo(innerRight, innerBottom)
                    close()
                }
                drawPath(
                    water,
                    Brush.verticalGradient(
                        listOf(Color(0xFF9BE7FF), Color(0xFF1E88C7), Color(0xFF0A3E68)),
                        startY = level - 8f,
                        endY = innerBottom,
                    ),
                )
                val span = innerBottom - level
                for (i in 0 until 8) {
                    val t = (rise + i * 0.13f) % 1f
                    val y = innerBottom - t * span
                    if (y < level + 6f) continue
                    val x = innerLeft + (innerRight - innerLeft) * (0.12f + (i * 0.11f) % 0.76f) +
                        sin(wave + i) * 5f
                    drawCircle(Color(0x66FFFFFF), 2.2f + (i % 3), Offset(x, y))
                }
                val steps = 48
                val crest = Path().apply {
                    moveTo(innerLeft, surfaceAt(innerLeft))
                    for (i in 1..steps) {
                        val x = innerLeft + spanX * i / steps
                        lineTo(x, surfaceAt(x))
                    }
                }
                val sheet = Path().apply {
                    moveTo(innerLeft, surfaceAt(innerLeft))
                    for (i in 1..steps) {
                        val x = innerLeft + spanX * i / steps
                        lineTo(x, surfaceAt(x))
                    }
                    for (i in steps downTo 0) {
                        val x = innerLeft + spanX * i / steps
                        val t = i / steps.toFloat()
                        val under = surfaceAt(x) + 4f + sin(-wave * 1.4f + t * 12f) * 1.5f
                        lineTo(x, under)
                    }
                    close()
                }
                drawOval(
                    brush = Brush.verticalGradient(
                        listOf(Color(0xFFD7F6FF), Color(0xFF2E96D0)),
                        startY = level - 6f,
                        endY = level + 4f,
                    ),
                    topLeft = Offset(innerLeft + 4f, level - 3f),
                    size = Size(spanX - 8f, 8f),
                )
                drawPath(sheet, Color(0x883EC4FF))
                drawPath(crest, Color(0xFFF7FDFF), style = Stroke(width = 2.5f, cap = StrokeCap.Round))
                val ripple = Path().apply {
                    moveTo(innerLeft, surfaceAt(innerLeft) + 6f)
                    for (i in 1..steps) {
                        val x = innerLeft + spanX * i / steps
                        lineTo(x, surfaceAt(x) + 6f)
                    }
                }
                drawPath(ripple, Color(0x66FFFFFF), style = Stroke(width = 1.5f, cap = StrokeCap.Round))
                }
            }
            val mark = usefulY
            drawLine(
                color = if (sensorOn) Color(0x99FF8A80) else Color(0x66B0BEC5),
                start = Offset(innerLeft, mark),
                end = Offset(innerRight, mark),
                strokeWidth = 2f,
                pathEffect = PathEffect.dashPathEffect(floatArrayOf(10f, 8f)),
            )
        }

        val sensor = Offset(mid, top + 8f)
        val blindY = top + bodyH * (blindCm / totalCm)
        drawRoundRect(
            color = Color(0xFF263238),
            topLeft = Offset(sensor.x - 18f, sensor.y - 12f),
            size = Size(36f, 18f),
            cornerRadius = CornerRadius(4f, 4f),
        )
        drawCircle(Color(0xFF80DEEA), 4f, Offset(sensor.x, sensor.y + 2f))
        val spread = (innerRight - innerLeft) / 2f - 6f
        val cone = Path().apply {
            moveTo(sensor.x, sensor.y + 6f)
            lineTo(sensor.x - spread, blindY)
            lineTo(sensor.x + spread, blindY)
            close()
        }
        drawPath(cone, Color(0x2280DEEA))
        drawLine(Color(0x6680DEEA), Offset(sensor.x, sensor.y + 6f), Offset(sensor.x - spread, blindY), strokeWidth = 1.5f)
        drawLine(Color(0x6680DEEA), Offset(sensor.x, sensor.y + 6f), Offset(sensor.x + spread, blindY), strokeWidth = 1.5f)
        for (band in 0 until 5) {
            val t = (echo + band * 0.2f) % 1f
            val y = sensor.y + 8f + (blindY - sensor.y - 8f) * t
            val half = 8f + (spread - 8f) * t
            val arc = Path().apply {
                moveTo(sensor.x - half, y)
                quadraticTo(sensor.x, y + 10f, sensor.x + half, y)
            }
            drawPath(arc, Color(0xFFB2EBF2).copy(alpha = 0.9f - t * 0.55f), style = Stroke(width = 2.5f))
        }

        val y = usefulY
        drawRoundRect(
            color = Color(0xFF37474F),
            topLeft = Offset(right - 8f, y - 22f),
            size = Size(18f, 44f),
            cornerRadius = CornerRadius(4f, 4f),
        )
        drawCircle(Color(0xFFCFD8DC), 3f, Offset(right - 2f, y - 12f))
        drawCircle(Color(0xFFCFD8DC), 3f, Offset(right - 2f, y + 12f))
        drawLine(
            color = Color(0xFFB0BEC5),
            start = Offset(right - 22f, y),
            end = Offset(right + 10f, y),
            strokeWidth = 4f,
            cap = StrokeCap.Round,
        )
        drawRoundRect(
            color = Color(0xFF455A64),
            topLeft = Offset(right + 6f, y - 7f),
            size = Size(28f, 14f),
            cornerRadius = CornerRadius(3f, 3f),
        )
        val box = Offset(right + 30f, y - 36f)
        val boxSize = Size(78f, 72f)
        if (sensorOn) {
            drawCircle(
                brush = Brush.radialGradient(
                    listOf(Color(0xFFFF1744).copy(alpha = 0.55f * glow), Color.Transparent),
                    center = Offset(box.x + 40f, box.y + 34f),
                    radius = 54f,
                ),
                radius = 54f,
                center = Offset(box.x + 40f, box.y + 34f),
            )
        }
        drawRoundRect(
            brush = Brush.verticalGradient(listOf(Color(0xFF455A64), Color(0xFF102027))),
            topLeft = box,
            size = boxSize,
            cornerRadius = CornerRadius(12f, 12f),
        )
        drawRoundRect(
            color = Color(0xFF1A242B),
            topLeft = Offset(box.x + 10f, box.y + 16f),
            size = Size(58f, 36f),
            cornerRadius = CornerRadius(8f, 8f),
        )
        drawCircle(Color(0xFF90A4AE), 2.4f, Offset(box.x + 16f, box.y + 10f))
        drawCircle(Color(0xFF90A4AE), 2.4f, Offset(box.x + 62f, box.y + 10f))
        val lens = Offset(box.x + 39f, box.y + 34f)
        drawCircle(Color(0xFF212121), 13f, lens)
        if (sensorOn) {
            drawCircle(Color(0xFFFF1744).copy(alpha = glow), 11f, lens)
            drawCircle(Color(0xFFFF8A80), 5f, lens)
            drawCircle(Color(0xFFFFF8E1), 2.2f, lens + Offset(-3f, -3f))
        } else {
            drawCircle(Color(0xFF3E2723), 11f, lens)
            drawCircle(Color(0xFF5D4037), 11f, lens, style = Stroke(width = 2f))
        }
        drawRoundRect(
            color = Color(0xFF263238),
            topLeft = Offset(box.x + 30f, box.y + boxSize.height - 2f),
            size = Size(18f, 8f),
            cornerRadius = CornerRadius(2f, 2f),
        )
        val cable = Path().apply {
            moveTo(box.x + 39f, box.y + boxSize.height + 6f)
            quadraticTo(box.x + 70f, bottom - 10f, box.x + 24f, size.height - 8f)
        }
        drawPath(cable, Color(0xFF10181C), style = Stroke(width = 4f, cap = StrokeCap.Round))
    }
}
