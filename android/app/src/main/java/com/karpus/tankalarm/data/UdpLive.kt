package com.karpus.tankalarm.data

import android.content.Context
import android.net.wifi.WifiManager
import android.util.Log
import org.json.JSONObject
import java.net.DatagramPacket
import java.net.DatagramSocket
import java.net.InetSocketAddress
import java.net.SocketTimeoutException
import java.util.concurrent.ConcurrentHashMap

/**
 * Always-on listener for the boards' own UDP packets on port 5005.
 *
 * Why it exists: a board can be on the home LAN at layer 2 but in another subnet (the tank
 * falls back to 192.168.50.50 when DHCP does not answer). Its broadcasts still reach the
 * phone, but HTTP to it does not. A packet with a known MAC is proof the board is there,
 * and the tank's packet carries cm / pct / level, so the app can still show the reading.
 */
object UdpLive {
    private const val TAG = "UdpLive"

    class Packet(val role: String, val ip: String, val json: JSONObject, val macHex: String?, val at: Long)

    private val latest = ConcurrentHashMap<String, Packet>()
    @Volatile private var thread: Thread? = null

    fun start(context: Context) {
        synchronized(this) {
            if (thread?.isAlive == true) return
            val app = context.applicationContext
            thread = Thread({ loop(app) }, "udp-live").apply {
                isDaemon = true
                start()
            }
        }
    }

    /** Packets for [role] heard in the last [maxAgeMs], newest first. */
    fun recent(role: String, maxAgeMs: Long = 20_000L): List<Packet> {
        val now = System.currentTimeMillis()
        return latest.values.filter { it.role == role && now - it.at <= maxAgeMs }.sortedByDescending { it.at }
    }

    private fun loop(app: Context) {
        while (!Thread.currentThread().isInterrupted) {
            val wifi = app.getSystemService(WifiManager::class.java)
            val lock = wifi?.createMulticastLock("tank-alarm-live")
            lock?.setReferenceCounted(false)
            val socket = DatagramSocket(null)
            try {
                lock?.acquire()
                socket.reuseAddress = true
                socket.broadcast = true
                socket.soTimeout = 1000
                socket.bind(InetSocketAddress(5005))
                Log.d(TAG, "listening on udp 5005")
                val buf = ByteArray(1500)
                while (!Thread.currentThread().isInterrupted) {
                    val packet = DatagramPacket(buf, buf.size)
                    try {
                        socket.receive(packet)
                    } catch (_: SocketTimeoutException) {
                        continue
                    }
                    val ip = packet.address?.hostAddress ?: continue
                    take(String(packet.data, 0, packet.length, Charsets.UTF_8), ip)
                }
            } catch (e: Exception) {
                Log.d(TAG, "udp listener error: $e")
            } finally {
                socket.close()
                if (lock?.isHeld == true) lock.release()
            }
            try {
                Thread.sleep(2000)
            } catch (_: InterruptedException) {
                return
            }
        }
    }

    private fun take(text: String, ip: String) {
        val obj = try {
            val s = text.indexOf('{')
            val e = text.lastIndexOf('}')
            if (s < 0 || e <= s) return
            JSONObject(text.substring(s, e + 1))
        } catch (_: Exception) {
            return
        }
        val matched = listOf("mac", "lan", "wifi", "apmac", "btmac", "ethmac")
            .mapNotNull { KnownMacs.lookup(obj.optString(it)) }
        val role = when {
            matched.any { it.role == "tank" } -> "tank"
            matched.any { it.role == "alarm" } -> "alarm"
            else -> return
        }
        val mine = matched.filter { it.role == role }
        val shown = KnownMacs.normalize(obj.optString("mac"))?.takeIf { KnownMacs.roleOf(it) == role } ?: mine.first().hex
        latest["$role@$ip"] = Packet(role, ip, obj, shown, System.currentTimeMillis())
    }
}

/** The tank's UDP packet as a readout. The alarm's hello has no readings, so it gives null. */
fun UdpLive.Packet.toStatus(): DeviceStatus? {
    if (role != "tank") return null
    fun num(key: String): Double? = if (json.has(key) && !json.isNull(key)) json.optDouble(key) else null
    fun whole(key: String): Int? = if (json.has(key) && !json.isNull(key)) json.optInt(key) else null
    return DeviceStatus(
        role = "tank",
        mode = "udp-only",
        ip = ip,
        hotspot = "",
        cm = num("cm")?.takeUnless { it < 0 },
        rawCm = null,
        percent = num("pct")?.takeUnless { it < 0 },
        level = whole("lvl"),
        stable = whole("ok"),
        muted = null,
        link = null,
        boardC = null,
        mac = macHex,
    )
}

