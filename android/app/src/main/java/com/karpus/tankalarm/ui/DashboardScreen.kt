package com.karpus.tankalarm.ui

import android.Manifest
import android.content.Context
import android.os.Build
import android.util.Log
import androidx.activity.compose.rememberLauncherForActivityResult
import androidx.activity.result.contract.ActivityResultContracts
import androidx.compose.foundation.background
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.Spacer
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.size
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.foundation.verticalScroll
import androidx.compose.material3.Button
import androidx.compose.material3.Card
import androidx.compose.material3.CardDefaults
import androidx.compose.material3.DropdownMenu
import androidx.compose.material3.DropdownMenuItem
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.OutlinedTextField
import androidx.compose.material3.Text
import androidx.compose.material3.TextButton
import androidx.compose.runtime.Composable
import androidx.compose.runtime.LaunchedEffect
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.rememberCoroutineScope
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.draw.clip
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.text.style.TextAlign
import androidx.compose.ui.platform.LocalContext
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import com.karpus.tankalarm.SirenService
import com.karpus.tankalarm.data.DeviceApi
import com.karpus.tankalarm.data.DeviceFinder
import com.karpus.tankalarm.data.DeviceFinder.Hit
import com.karpus.tankalarm.data.UdpLive
import com.karpus.tankalarm.data.toStatus
import com.karpus.tankalarm.data.DeviceStatus
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.delay
import kotlinx.coroutines.launch
import kotlinx.coroutines.withContext

private enum class Page { Home, Readings, Settings }
private enum class Side { Tank, Alarm }

@Composable
fun DashboardScreen(api: DeviceApi = remember { DeviceApi() }) {
    val context = LocalContext.current
    val prefs = remember { context.getSharedPreferences("links", Context.MODE_PRIVATE) }
    var tankUrl by remember { mutableStateOf(prefs.getString("tank", "http://192.168.0.104:5005")!!) }
    var alarmUrl by remember { mutableStateOf(prefs.getString("alarm", "http://192.168.5.1:5005")!!) }
    var tank by remember { mutableStateOf(Readout(null, "waiting")) }
    var alarm by remember { mutableStateOf(Readout(null, "waiting")) }
    var hunt by remember { mutableStateOf("") }
    var tankHit by remember { mutableStateOf<Hit?>(null) }
    var alarmHit by remember { mutableStateOf<Hit?>(null) }
    var searchTick by remember { mutableStateOf(0) }
    var page by remember { mutableStateOf(Page.Home) }
    var side by remember { mutableStateOf(Side.Tank) }
    var menu by remember { mutableStateOf(false) }
    var muteHold by remember { mutableStateOf(prefs.getInt(SirenService.HOLD, -1).takeIf { it == 0 || it == 1 }) }
    var muteBusy by remember { mutableStateOf(false) }
    val scope = rememberCoroutineScope()
    val askNotify = rememberLauncherForActivityResult(ActivityResultContracts.RequestPermission()) { }
    val finder = remember { DeviceFinder(context) }
    val readout = if (side == Side.Tank) tank else alarm

    LaunchedEffect(Unit) {
        UdpLive.start(context)
        if (Build.VERSION.SDK_INT >= 33) askNotify.launch(Manifest.permission.POST_NOTIFICATIONS)
    }
    LaunchedEffect(alarm.status?.muted) {
        val held = prefs.getInt(SirenService.HOLD, -1)
        if ((held == 0 || held == 1) && alarm.status?.muted == held) {
            prefs.edit().remove(SirenService.HOLD).apply()
            muteHold = null
        }
    }
    LaunchedEffect(tankUrl) { prefs.edit().putString("tank", tankUrl).apply() }
    LaunchedEffect(alarmUrl) { prefs.edit().putString("alarm", alarmUrl).apply() }
    LaunchedEffect(searchTick) {
        if (searchTick == 0) return@LaunchedEffect
        hunt = "looking"
        val hits = finder.find()
        Log.d("Dashboard", "search result: " + hits.joinToString { it.role + "@" + it.url + " reachable=" + it.reachable })
        hits.forEach { hit ->
            if (hit.role == "tank") {
                tankUrl = hit.url
                tankHit = hit
            } else {
                alarmUrl = hit.url
                alarmHit = hit
            }
        }
        hunt = if (hits.isEmpty()) "not found yet" else ""
    }
    LaunchedEffect(Unit) {
        delay(2500)
        if (tank.status == null || alarm.status == null) searchTick += 1
    }
    LaunchedEffect(tankUrl, alarmUrl) {
        var tankMisses = 0
        var alarmMisses = 0
        var lastAuto = 0L
        while (true) {
            tank = keep(tank, readOrUdp(api, tankUrl, "tank"))
            alarm = keep(alarm, readOrUdp(api, alarmUrl, "alarm"))
            // Heard by UDP but HTTP is out of reach: follow the IP the board announces.
            tank.status?.takeIf { it.mode == "udp-only" && it.ip.isNotBlank() }?.let {
                if (!tankUrl.contains(it.ip)) tankUrl = "http://${it.ip}:5005"
            }
            tankMisses = if (tank.status == null || tank.error != null) tankMisses + 1 else 0
            alarmMisses = if (alarm.status == null || alarm.error != null) alarmMisses + 1 else 0
            // A device that stopped answering may have been given a new IP: look for it by MAC again.
            val now = System.currentTimeMillis()
            if ((tankMisses >= 5 || alarmMisses >= 5) && hunt != "looking" && now - lastAuto > 45_000L) {
                lastAuto = now
                searchTick += 1
            }
            delay(2000)
        }
    }

    Column(
        modifier = Modifier
            .fillMaxSize()
            .background(Color(0xFFE6EEF1))
            .verticalScroll(rememberScrollState())
            .padding(16.dp),
        verticalArrangement = Arrangement.spacedBy(12.dp),
    ) {
        val bothLive = tank.status != null && tank.error == null && alarm.status != null && alarm.error == null
        Row(Modifier.fillMaxWidth(), verticalAlignment = Alignment.CenterVertically) {
            Box {
                if (page == Page.Home) {
                    TextButton(onClick = { menu = true }) { Text("☰", fontSize = 22.sp, color = Color(0xFF102027)) }
                    DropdownMenu(expanded = menu, onDismissRequest = { menu = false }) {
                        DropdownMenuItem(text = { Text("Tank") }, onClick = {
                            side = Side.Tank
                            menu = false
                        })
                        DropdownMenuItem(text = { Text("Alarm") }, onClick = {
                            side = Side.Alarm
                            menu = false
                        })
                    }
                } else {
                    TextButton(onClick = { page = Page.Home }) { Text("←", fontSize = 22.sp, color = Color(0xFF102027)) }
                }
            }
            Text(
                when {
                    page == Page.Settings && side == Side.Tank -> "Tank settings"
                    page == Page.Settings -> "Alarm settings"
                    page == Page.Readings && side == Side.Tank -> "Tank"
                    page == Page.Readings -> "Alarm"
                    side == Side.Tank -> "Overhead tank"
                    else -> "Alarm"
                },
                modifier = Modifier.weight(1f),
                textAlign = TextAlign.Center,
                style = MaterialTheme.typography.titleLarge,
                fontWeight = FontWeight.Bold,
            )
            if (page == Page.Settings) {
                Spacer(Modifier.size(48.dp))
            } else {
                TextButton(onClick = { page = Page.Settings }) { Text("⚙", fontSize = 22.sp, color = Color(0xFF102027)) }
            }
        }

        when (page) {
            Page.Home -> {
                if (side == Side.Tank) {
                    Card(
                        onClick = { page = Page.Readings },
                        modifier = Modifier.fillMaxWidth(),
                        shape = RoundedCornerShape(28.dp),
                        colors = CardDefaults.cardColors(containerColor = Color(0xFF0C1C27)),
                    ) {
                        Column(Modifier.padding(bottom = 16.dp), horizontalAlignment = Alignment.CenterHorizontally) {
                            TankGraphic(
                                percent = tank.status?.percent?.toFloat(),
                                sensorOn = tank.status?.level == 1,
                                distanceCm = tank.status?.cm?.toFloat(),
                                emptyCm = tank.status?.emptyCm?.toFloat(),
                                fullCm = tank.status?.fullCm?.toFloat(),
                            )
                            Text(
                                tank.status?.percent?.let { "${it.toInt()}%" } ?: "--",
                                style = MaterialTheme.typography.displaySmall,
                                color = Color.White,
                                fontWeight = FontWeight.Bold,
                            )
                            // Share of the whole 100 cm tank (sensor at the top), next to the usable %.
                            val totalPct = tank.status?.let { status -> totalPercent(status) }
                            Text(
                                totalPct?.let { "${it.toInt()}% of 100 cm tank" } ?: "-- of 100 cm tank",
                                color = Color(0xFFB0BEC5),
                            )
                        }
                    }
                } else {
                    val shownMuted = muteHold ?: alarm.status?.muted
                    Card(
                        onClick = { page = Page.Readings },
                        modifier = Modifier.fillMaxWidth(),
                        shape = RoundedCornerShape(28.dp),
                        colors = CardDefaults.cardColors(containerColor = Color(0xFF0C1C27)),
                    ) {
                        AlarmGraphic(
                            sounding = shownMuted != 1 && alarmSounding(alarm.status),
                            relayOn = shownMuted != 1 && (alarm.status?.relayOut?.let { it == 1 } ?: alarmRelay(alarm.status)),
                        )
                    }
                }
                val shownMuted = muteHold ?: alarm.status?.muted
                Row(
                    Modifier.fillMaxWidth(),
                    horizontalArrangement = Arrangement.spacedBy(10.dp, Alignment.CenterHorizontally),
                    verticalAlignment = Alignment.CenterVertically,
                ) {
                    if (bothLive) {
                        Box(
                            Modifier
                                .clip(RoundedCornerShape(20.dp))
                                .background(Color(0xFF1B7A3A))
                                .padding(horizontal = 18.dp, vertical = 8.dp),
                        ) {
                            Text("Live", color = Color.White, fontWeight = FontWeight.Bold)
                        }
                    }
                    if (alarm.status != null) {
                        Button(
                            onClick = {
                                val next = if (shownMuted == 1) 0 else 1
                                muteHold = next
                                prefs.edit().putInt(SirenService.HOLD, next).apply()
                                muteBusy = true
                                scope.launch {
                                    val ok = withContext(Dispatchers.IO) {
                                        runCatching { api.mute(alarmUrl, next) }.isSuccess
                                    }
                                    muteBusy = false
                                    if (!ok) {
                                        prefs.edit().remove(SirenService.HOLD).apply()
                                        muteHold = null
                                    }
                                }
                            },
                            enabled = !muteBusy,
                        ) { Text(if (shownMuted == 1) "Unmute" else "Mute") }
                    }
                    if (!bothLive) {
                        Button(onClick = { searchTick += 1 }) { Text("Find both devices") }
                    }
                }
                if (!bothLive && hunt.isNotBlank()) Text(hunt, color = Color(0xFF37515C))
                if (side == Side.Tank) {
                    OutlinedTextField(tankUrl, { tankUrl = it }, label = { Text("Tank address") }, modifier = Modifier.fillMaxWidth(), singleLine = true)
                    DeviceDetails("Tank", "tank", tankUrl, tank.status, tankHit)
                } else {
                    OutlinedTextField(alarmUrl, { alarmUrl = it }, label = { Text("Alarm address") }, modifier = Modifier.fillMaxWidth(), singleLine = true)
                    DeviceDetails("Alarm", "alarm", alarmUrl, alarm.status, alarmHit)
                }
            }
            Page.Readings -> ReadingsPage(side == Side.Tank, readout.status, readout.error)
            Page.Settings -> SettingsPage(api, side == Side.Tank, if (side == Side.Tank) tankUrl else alarmUrl)
        }
    }
}

/**
 * "total" percentage: the original app formula, unchanged in meaning.
 * ((empty - distance) / empty) x 100, with the firmware default empty = 90 cm when the
 * source has no "empty" (the UDP packet does not carry it, which made this show "total --").
 */
private fun totalPercent(status: DeviceStatus): Double? {
    val distance = status.cm ?: return null
    if (distance < 0) return null
    return ((TANK_TOTAL_CM - distance) / TANK_TOTAL_CM * 100.0).coerceIn(0.0, 100.0)
}

private const val TANK_TOTAL_CM = 100.0

private data class Readout(val status: DeviceStatus?, val error: String?)

private fun keep(previous: Readout, next: Readout): Readout {
    if (next.status != null) return next
    val dropped = next.error?.contains("end of stream", ignoreCase = true) == true
    return if (dropped && previous.status != null) previous else next
}

private suspend fun readOrUdp(api: DeviceApi, url: String, role: String): Readout {
    val http = read(api, url)
    if (http.status != null) return http
    val live = UdpLive.recent(role, 8_000L).firstNotNullOfOrNull { it.toStatus() } ?: return http
    return Readout(live, null)
}

private suspend fun read(api: DeviceApi, url: String): Readout = withContext(Dispatchers.IO) {
    runCatching { Readout(api.status(url), null) }.getOrElse { Readout(null, it.message ?: "no reply") }
}
