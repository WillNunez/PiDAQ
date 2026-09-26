package com.willnunez.nd2trackdash

data class TelemetryData(
    val rpm: Float = 0f,
    val speedKmh: Float = 0f,
    val speedMph: Float = 0f,
    val throttlePct: Float = 0f,
    val coolantC: Float = 0f,
    val volts: Float = 0f,
    val lap: Int = 1,
    val lapTimeSec: Float = 0f,
    val bestLapTimeSec: Float = 0f,
    val satellites: Int = 0,
    val beacon: Int = 0,
    val lastReceivedEpochMs: Long = 0L
) {
    fun formatLapTime(sec: Float): String {
        if (sec <= 0f) return "--:--"
        val mins = (sec / 60).toInt()
        val remainder = sec % 60
        return String.format("%d:%04.1f", mins, remainder)
    }

    fun isConnected(): Boolean {
        return System.currentTimeMillis() - lastReceivedEpochMs < 3000L
    }
}
