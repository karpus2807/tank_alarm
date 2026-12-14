package com.karpus.tankalarm.data

import android.content.Context
import android.net.ConnectivityManager
import android.util.Log
import okhttp3.OkHttpClient
import okhttp3.Request
import org.json.JSONObject
import java.io.File
import java.net.DatagramPacket
import java.net.DatagramSocket
import java.net.Inet4Address
import java.net.InetSocketAddress
import java.net.SocketTimeoutException
import java.util.concurrent.TimeUnit
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.async
import kotlinx.coroutines.awaitAll
import kotlinx.coroutines.coroutineScope
import kotlinx.coroutines.delay
import kotlinx.coroutines.withContext

/**
 * Finds the tank and the alarm by MAC address, whatever IP they were given.
 *
 * Sources, all run together, best proof wins:
 *  1. UDP on port 5005. Both boards put their MACs ("mac", "lan", "wifi") in every packet,
 *     so a packet from a MAC in [KnownMacs] is a match with no further work.
 *  2. Direct HTTP probes of addresses worth trying first: the saved addresses, both
 *     hotspot addresses, the LAN fall-back addresses, and (best effort) any IP the
 *     kernel ARP table pairs with a known MAC. Android 10+ hides that table, so ARP is
 *     only a bonus, never required.
 *  3. A sweep of the phone's /24 (port 5005) if either board is still missing.
 * An HTTP status that carries a MAC (newer alarm firmware) is a MAC match. An older
 * status without one is matched by "role" only and is marked as not MAC confirmed.
 */
class DeviceFinder(context: Context) {
    private val app = context.applicationContext
    private val probe = OkHttpClient.Builder()
        .connectTimeout(250, TimeUnit.MILLISECONDS)
        .readTimeout(400, TimeUnit.MILLISECONDS)
        .callTimeout(700, TimeUnit.MILLISECONDS)
        .build()

    /**
     * [confirmed] is true when a known MAC was seen. [mac] / [macNote] name it.
     * [source] says how it was found. [macs] keeps the old text field.
     */
    data class Hit(
        val role: String,
        val url: String,
        val macs: String,
        val confirmed: Boolean,
        val ip: String = "",
        val mac: String? = null,
        val macNote: String? = null,
        val source: String = "",
        val fw: String? = null,
        val rssi: Int? = null,
        val mode: String? = null,
        val reachable: Boolean = true,
    )

    suspend fun find(): List<Hit> = withContext(Dispatchers.IO) {
        val prefix = lanPrefix()
        val found = linkedMapOf<String, Hit>()
        coroutineScope {
            val udp = async { listenUdp() }
            val direct = async { probeKnownAddresses() }
            direct.await().forEach { consider(found, it) }
            val udpHits = udp.await()
            udpHits.groupBy { it.role }.forEach { (role, hits) ->
                val ordered = hits.sortedByDescending { prefix != null && it.url.startsWith("http://$prefix.") }
                var reached = false
                for (hit in ordered) {
                    val body = get("${hit.url}/api/status") ?: continue
                    val checked = classify(body, ipOf(hit.url), fromUdp = false, source = "UDP packet + HTTP") ?: continue
                    if (checked.role != role) continue
                    consider(found, hit.copy(confirmed = true, fw = checked.fw ?: hit.fw, rssi = checked.rssi ?: hit.rssi, mode = checked.mode ?: hit.mode, source = "UDP packet + HTTP"))
                    reached = true
                    break
                }
                if (!reached) {
                    // The MAC proves the board is on this network, but HTTP does not get through
                    // (typically it is in another subnet, e.g. the tank's 192.168.50.50 fall-back).
                    ordered.firstOrNull()?.let { consider(found, it.copy(reachable = false, source = "UDP broadcast (HTTP not reachable)")) }
                }
            }
        }
        if (found.size < 2) {
            sweepLan().forEach { consider(found, it) }
        }
        found.values.toList()
    }

    /** Keep the better of two hits for one role: a MAC match beats a role-only match. */
    private fun consider(found: MutableMap<String, Hit>, hit: Hit) {
        val old = found[hit.role]
        fun score(h: Hit) = (if (h.reachable) 2 else 0) + (if (h.confirmed) 1 else 0)
        if (old == null || score(hit) > score(old)) found[hit.role] = hit
        Log.d("DeviceFinder", "hit ${hit.role} ${hit.url} confirmed=${hit.confirmed} reachable=${hit.reachable} via ${hit.source}")
    }

    private fun ipOf(url: String): String = url.removePrefix("http://").substringBefore(":").substringBefore("/")

    private suspend fun listenUdp(): List<Hit> {
        UdpLive.start(app)
        val deadline = System.currentTimeMillis() + 5000
        while (System.currentTimeMillis() < deadline) {
            if (UdpLive.recent("tank").isNotEmpty() && UdpLive.recent("alarm").isNotEmpty()) break
            delay(200)
        }
        return (UdpLive.recent("tank") + UdpLive.recent("alarm")).map { p ->
            val entry = KnownMacs.lookup(p.macHex)
            Hit(
                role = p.role,
                url = "http://${p.ip}:5005",
                macs = p.macHex ?: "",
                confirmed = true,
                ip = p.ip,
                mac = p.macHex?.let { KnownMacs.pretty(it) },
                macNote = entry?.what,
                source = "UDP broadcast",
                fw = p.json.optString("fw").ifBlank { null },
                mode = p.json.optString("mode").ifBlank { null },
            )
        }
    }

    /** Addresses worth one quick HTTP probe before any sweep. */
    private suspend fun probeKnownAddresses(): List<Hit> = coroutineScope {
        val saved = app.getSharedPreferences("links", Context.MODE_PRIVATE)
        val tries = linkedMapOf<String, String>() // ip -> why
        fun add(ip: String?, why: String) {
            if (!ip.isNullOrBlank() && ip !in tries) tries[ip] = why
        }
        arpCandidates().forEach { add(it, "ARP table") }
        saved.getString("tank", null)?.let { add(ipOf(it), "saved address") }
        saved.getString("alarm", null)?.let { add(ipOf(it), "saved address") }
        add("192.168.4.1", "tank hotspot address")
        add("192.168.5.1", "alarm hotspot address")
        add("192.168.50.50", "tank LAN fall-back address")
        add("192.168.50.51", "alarm LAN fall-back address")
        tries.entries.chunked(8).flatMap { chunk ->
            chunk.map { (ip, why) ->
                async(Dispatchers.IO) {
                    val body = get("http://$ip:5005/api/status") ?: return@async null
                    classify(body, ip, fromUdp = false, source = "HTTP probe: $why")
                }
            }.awaitAll().filterNotNull()
        }
    }

    /**
     * Best effort. /proc/net/arp lists IP and MAC for neighbours on Android 9 and older.
     * From Android 10 the file is empty for apps, so this just returns nothing there.
     */
    private fun arpCandidates(): List<String> = try {
        File("/proc/net/arp").readLines().drop(1).mapNotNull { line ->
            val parts = line.trim().split(Regex("\\s+"))
            if (parts.size >= 4 && KnownMacs.roleOf(parts[3]) != null) parts[0] else null
        }
    } catch (_: Exception) {
        emptyList()
    }

    private suspend fun sweepLan(): List<Hit> = coroutineScope {
        val prefix = lanPrefix() ?: return@coroutineScope emptyList()
        val hits = mutableListOf<Hit>()
        (1..254).chunked(8).forEach { hosts ->
            hits += hosts.map { host ->
                async(Dispatchers.IO) {
                    val ip = "$prefix.$host"
                    val body = get("http://$ip:5005/api/status") ?: return@async null
                    classify(body, ip, fromUdp = false, source = "subnet sweep")
                }
            }.awaitAll().filterNotNull()
            if (hits.any { it.role == "tank" } && hits.any { it.role == "alarm" }) return@coroutineScope hits
        }
        hits
    }

    private fun get(url: String): String? = try {
        val request = Request.Builder().url(url).build()
        probe.newCall(request).execute().use { response ->
            if (!response.isSuccessful) null else response.body?.string()
        }
    } catch (_: Exception) {
        null
    }

    private fun classify(json: String, ip: String, fromUdp: Boolean, source: String): Hit? {
        val obj = try {
            val start = json.indexOf('{')
            val end = json.lastIndexOf('}')
            if (start < 0 || end <= start) return null
            JSONObject(json.substring(start, end + 1))
        } catch (_: Exception) {
            return null
        }
        // "ap" in the HTTP status is the hotspot IP, so it is not a MAC field.
        val seen = listOf("mac", "lan", "wifi", "apmac", "btmac", "ethmac")
            .mapNotNull { KnownMacs.normalize(obj.optString(it)) }
        val matched = seen.mapNotNull { KnownMacs.lookup(it) }
        val role = when {
            matched.any { it.role == "tank" } -> "tank"
            matched.any { it.role == "alarm" } -> "alarm"
            obj.optString("role") == "tank" -> "tank"
            obj.optString("role") == "alarm" -> "alarm"
            else -> return null
        }
        val mine = matched.filter { it.role == role }
        val confirmed = mine.isNotEmpty()
        if (fromUdp && !confirmed) return null
        val macs = if (confirmed) mine.map { it.hex }.distinct().joinToString(" ") else "not in HTTP status"
        // Prefer the chip's own Wi-Fi MAC ("mac") as the one to show.
        val shown = obj.optString("mac").let { KnownMacs.normalize(it) }?.takeIf { KnownMacs.roleOf(it) == role }
            ?: mine.firstOrNull()?.hex
        return Hit(
            role = role,
            url = "http://$ip:5005",
            macs = macs,
            confirmed = confirmed,
            ip = ip,
            mac = shown?.let { KnownMacs.pretty(it) },
            macNote = shown?.let { KnownMacs.lookup(it)?.what },
            source = source,
            fw = obj.optString("fw").ifBlank { null },
            rssi = if (obj.has("rssi") && !obj.isNull("rssi")) obj.optInt("rssi").takeIf { it < 0 } else null,
            mode = obj.optString("mode").ifBlank { null },
        )
    }

    private fun lanPrefix(): String? {
        val cm = app.getSystemService(ConnectivityManager::class.java) ?: return null
        val props = cm.getLinkProperties(cm.activeNetwork) ?: return null
        val ip = props.linkAddresses.firstOrNull { it.address is Inet4Address && !it.address.isLoopbackAddress }
            ?.address?.hostAddress ?: return null
        val parts = ip.split(".")
        if (parts.size != 4) return null
        return parts.take(3).joinToString(".")
    }
}

