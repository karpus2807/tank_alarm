package com.karpus.tankalarm.data

/**
 * Every MAC address the tank board and the alarm board can show on a network,
 * written down once. Hex only, 12 characters, upper case.
 *
 * Sources:
 *  - firmware/shared/network.h: TANK_MAC, ALARM_MAC, TANK_WIFI_MAC, ALARM_WIFI_MAC.
 *    These four are what the boards put in their UDP packets ("mac", "lan", "wifi").
 *  - esptool over USB: the chips' own Wi-Fi station MACs.
 *  - nmcli scan: the tank hotspot BSSID.
 *  - Derived: the ESP-IDF rules for the other interfaces of the same chip.
 */
object KnownMacs {
    data class Entry(val hex: String, val role: String, val what: String)

    val ALL: List<Entry> = listOf(
        // Tank: ESP32-S3 + W5500. Chip has two universal MACs, so the hotspot and the
        // Ethernet MAC are the locally administered twins (first byte | 0x02).
        Entry("68EE8F4B2EF8", "tank", "Wi-Fi station (chip MAC, read over USB)"),
        Entry("6AEE8F4B2EF8", "tank", "Hotspot 'tank' (BSSID seen in a Wi-Fi scan)"),
        Entry("68EE8F4B2EF9", "tank", "Bluetooth (derived: station + 1)"),
        Entry("6AEE8F4B2EF9", "tank", "Ethernet MAC, variant (derived)"),
        Entry("6EEE8F4B2EF9", "tank", "W5500 Ethernet (seen on the LAN)"),
        Entry("0254414E4B01", "tank", "LAN MAC in firmware (TANK_MAC), sent in UDP"),
        Entry("14C19FC8E058", "tank", "Wi-Fi MAC in firmware (TANK_WIFI_MAC), sent in UDP"),
        // Alarm: ESP32 DevKit V1 + W5500. Chip has four universal MACs: +0 station, +1 hotspot, +2 Bluetooth, +3 Ethernet.
        Entry("007007E1BCD4", "alarm", "Wi-Fi station (chip MAC, ALARM_WIFI_MAC)"),
        Entry("007007E1BCD5", "alarm", "Hotspot 'alarm' (derived: station + 1)"),
        Entry("007007E1BCD6", "alarm", "Bluetooth (derived: station + 2)"),
        Entry("007007E1BCD7", "alarm", "Internal Ethernet MAC, unused (derived: station + 3)"),
        Entry("02414C524D01", "alarm", "W5500 LAN MAC programmed in firmware (ALARM_MAC)"),
    )

    private val byHex: Map<String, Entry> = ALL.associateBy { it.hex }

    /** "aa:bb:cc:dd:ee:ff", "AABBCCDDEEFF", "aa-bb-..." -> "AABBCCDDEEFF", or null. */
    fun normalize(raw: String?): String? {
        if (raw.isNullOrBlank()) return null
        val hex = raw.filter { it.isDigit() || it in 'a'..'f' || it in 'A'..'F' }.uppercase()
        return if (hex.length >= 12) hex.take(12) else null
    }

    fun lookup(raw: String?): Entry? = normalize(raw)?.let { byHex[it] }

    fun roleOf(raw: String?): String? = lookup(raw)?.role

    fun forRole(role: String): List<Entry> = ALL.filter { it.role == role }

    fun pretty(hex: String): String = hex.chunked(2).joinToString(":")
}

