package com.karpus.tankalarm.ui

import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.padding
import androidx.compose.material3.Card
import androidx.compose.material3.CardDefaults
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.ui.Modifier
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import com.karpus.tankalarm.data.DeviceFinder
import com.karpus.tankalarm.data.DeviceStatus
import com.karpus.tankalarm.data.KnownMacs

/** Where the app found the device and what it says about itself. Pure display. */
@Composable
fun DeviceDetails(name: String, role: String, url: String, status: DeviceStatus?, hit: DeviceFinder.Hit?) {
    val ip = url.removePrefix("http://").substringBefore(":").substringBefore("/")
    val liveMac = KnownMacs.normalize(status?.mac)
    val macText = when {
        liveMac != null -> KnownMacs.pretty(liveMac) + (KnownMacs.lookup(liveMac)?.let { " (${it.what})" } ?: "")
        hit?.mac != null -> hit.mac + (hit.macNote?.let { " ($it)" } ?: "")
        else -> null
    }
    val found = when {
        hit == null -> "saved address"
        !hit.reachable -> "${hit.source}, MAC match"
        hit.confirmed -> "${hit.source}, MAC match"
        else -> "${hit.source}, role only (no MAC in HTTP status)"
    }
    val rows = listOfNotNull(
        "Address used" to ip,
        status?.ip?.takeIf { it.isNotBlank() && it != ip }?.let { "Device says its IP is" to it },
        status?.hotspot?.takeIf { it.isNotBlank() }?.let { "Hotspot address" to it },
        status?.mode?.takeIf { it.isNotBlank() }?.let { "Mode" to it },
        macText?.let { "MAC" to it },
        "Found by" to found,
        if (status?.mode == "udp-only" || hit?.reachable == false) {
            "Note" to "HTTP is not reachable from this network (the board is probably in another subnet, e.g. 192.168.50.x because DHCP failed). Readings come from its UDP broadcasts."
        } else null,
        (status?.fw ?: hit?.fw)?.let { "Firmware" to it },
        (status?.rssi ?: hit?.rssi)?.let { "Wi-Fi signal" to "$it dBm" },
    )
    Card(
        modifier = Modifier.fillMaxWidth(),
        colors = CardDefaults.cardColors(containerColor = Color.White),
    ) {
        Column(Modifier.padding(12.dp), verticalArrangement = Arrangement.spacedBy(4.dp)) {
            Text("$name details", fontWeight = FontWeight.Bold, style = MaterialTheme.typography.titleSmall)
            rows.forEach { (label, value) ->
                Row(Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.spacedBy(8.dp)) {
                    Text(label, color = Color(0xFF37515C), fontSize = 13.sp, modifier = Modifier.weight(0.4f))
                    Text(value, color = Color(0xFF102027), fontSize = 13.sp, modifier = Modifier.weight(0.6f))
                }
            }
            Text("Looks for these MACs", color = Color(0xFF37515C), fontSize = 12.sp, fontWeight = FontWeight.Bold)
            KnownMacs.forRole(role).forEach { e ->
                Text("${KnownMacs.pretty(e.hex)}  ${e.what}", color = Color(0xFF37515C), fontSize = 11.sp)
            }
        }
    }
}

