package fr.seatalk.pilote

import android.Manifest
import android.annotation.SuppressLint
import android.app.Activity
import android.bluetooth.BluetoothAdapter
import android.content.Intent
import android.content.pm.PackageManager
import android.graphics.Color
import android.graphics.drawable.GradientDrawable
import android.media.AudioAttributes
import android.media.AudioManager
import android.media.ToneGenerator
import android.os.Build
import android.os.Bundle
import android.os.Handler
import android.os.Looper
import android.os.SystemClock
import android.os.VibrationAttributes
import android.os.VibrationEffect
import android.os.Vibrator
import android.view.View
import android.view.WindowManager
import android.widget.Button
import android.widget.TextView

/**
 * Pilot remote. The app is only a keypad and a display:
 * ALL the safety rules live in the firmware (AUTO mode checked from the 84, one key at a
 * time, confirmation, Standby always available).
 * The app also greys out keys that would be refused, to avoid surprises.
 */
class MainActivity : Activity(), BleLink.Listener {

    companion object {
        private const val REQ_PERMS = 1
        private const val REQ_BT_ON = 2
        private const val STALE_MS = 3000L      // no P line for 3 s: state unknown
        private const val PENDING_MS = 4000L    // no answer from the module after 4 s
        private const val MIN_GAP_MS = 1100L    // the firmware requires 1 s between keys
        private const val LOG_LINES = 60
        private const val TEXT_PREFIX = "TXT_"     // words shown on the head (9A datagram)
        private const val ALARM_REPEAT_MS = 15000L  // vibrate again while an alarm lasts
    }

    private lateinit var link: BleLink
    private val ui = Handler(Looper.getMainLooper())

    private lateinit var dot: View
    private lateinit var statusText: TextView
    private lateinit var modeText: TextView
    private lateinit var staleText: TextView
    private lateinit var courseText: TextView
    private lateinit var headingText: TextView
    private lateinit var rudderText: TextView
    private lateinit var rudderView: RudderView
    private lateinit var messageText: TextView
    private lateinit var alarmText: TextView
    private lateinit var logText: TextView
    private lateinit var keys: Map<PilotKey, Button>

    private var state: PilotState? = null
    private var stateAt = 0L
    private var pending: PilotKey? = null
    private var pendingAt = 0L
    private var lastSendAt = 0L
    private val log = ArrayDeque<String>()
    private var shownAlarms: List<String> = emptyList()
    private var alarmVibratedAt = 0L
    private var alarmMuted = false   // sound muted by a tap on the banner, until the alarms change
    private var tone: ToneGenerator? = null

    private val tick = object : Runnable {
        override fun run() {
            refresh()
            ui.postDelayed(this, 300)
        }
    }

    // ------------------------------------------------------------------ lifecycle

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        setContentView(R.layout.activity_main)
        window.addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON)

        dot = findViewById(R.id.dot)
        statusText = findViewById(R.id.status)
        modeText = findViewById(R.id.mode)
        staleText = findViewById(R.id.stale)
        courseText = findViewById(R.id.course)
        headingText = findViewById(R.id.heading)
        rudderText = findViewById(R.id.rudderText)
        rudderView = findViewById(R.id.rudder)
        messageText = findViewById(R.id.message)
        alarmText = findViewById(R.id.alarm)
        alarmText.setOnClickListener {
            alarmMuted = true
            tone?.stopTone()
            alarmText.text = alarmBannerText(shownAlarms)
        }
        logText = findViewById(R.id.log)
        keys = mapOf(
            PilotKey.MINUS1 to findViewById(R.id.m1),
            PilotKey.PLUS1 to findViewById(R.id.p1),
            PilotKey.MINUS10 to findViewById(R.id.m10),
            PilotKey.PLUS10 to findViewById(R.id.p10),
            PilotKey.STANDBY to findViewById(R.id.standby),
            PilotKey.AUTO to findViewById(R.id.auto),
            PilotKey.TACK_PORT to findViewById(R.id.tackPort),
            PilotKey.TACK_STBD to findViewById(R.id.tackStbd),
        )

        for (k in listOf(PilotKey.MINUS1, PilotKey.PLUS1, PilotKey.MINUS10, PilotKey.PLUS10, PilotKey.STANDBY)) {
            keys.getValue(k).setOnClickListener { press(k) }
        }
        // AUTO: long press required, against accidental presses.
        keys.getValue(PilotKey.AUTO).setOnClickListener {
            showMessage(getString(R.string.hold_auto), R.color.info)
        }
        keys.getValue(PilotKey.AUTO).setOnLongClickListener {
            press(PilotKey.AUTO)
            true
        }
        // Auto Tack (70° at once): long press too.
        for (k in listOf(PilotKey.TACK_PORT, PilotKey.TACK_STBD)) {
            keys.getValue(k).setOnClickListener { showMessage(getString(R.string.hold_tack), R.color.info) }
            keys.getValue(k).setOnLongClickListener {
                press(k)
                true
            }
        }

        findViewById<Button>(R.id.rescan).setOnClickListener {
            if (hasPerms()) link.rescan() else askPerms()
        }
        findViewById<TextView>(R.id.logToggle).setOnClickListener { v ->
            val show = logText.visibility != View.VISIBLE
            logText.visibility = if (show) View.VISIBLE else View.GONE
            (v as TextView).setText(if (show) R.string.log_shown else R.string.log_hidden)
        }

        link = BleLink(this, this)
    }

    override fun onStart() {
        super.onStart()
        ui.post(tick)
        if (hasPerms()) startLink() else askPerms()
    }

    override fun onStop() {
        super.onStop()
        tone?.release()
        tone = null
        ui.removeCallbacks(tick)
        link.stop()
    }

    // ------------------------------------------------------------------ permissions

    private fun neededPerms(): Array<String> =
        if (Build.VERSION.SDK_INT >= 31) {
            arrayOf(Manifest.permission.BLUETOOTH_SCAN, Manifest.permission.BLUETOOTH_CONNECT)
        } else {
            arrayOf(Manifest.permission.ACCESS_FINE_LOCATION)
        }

    private fun hasPerms() = neededPerms().all { checkSelfPermission(it) == PackageManager.PERMISSION_GRANTED }

    private fun askPerms() = requestPermissions(neededPerms(), REQ_PERMS)

    override fun onRequestPermissionsResult(requestCode: Int, permissions: Array<out String>, results: IntArray) {
        super.onRequestPermissionsResult(requestCode, permissions, results)
        if (requestCode != REQ_PERMS) return
        if (hasPerms()) {
            startLink()
        } else {
            showMessage(getString(R.string.need_bt_permission), R.color.bad)
        }
    }

    @SuppressLint("MissingPermission")
    private fun startLink() {
        if (!link.bluetoothOn()) {
            @Suppress("DEPRECATION")
            startActivityForResult(Intent(BluetoothAdapter.ACTION_REQUEST_ENABLE), REQ_BT_ON)
            return
        }
        link.start()
    }

    @Deprecated("Deprecated in Java")
    override fun onActivityResult(requestCode: Int, resultCode: Int, data: Intent?) {
        @Suppress("DEPRECATION")
        super.onActivityResult(requestCode, resultCode, data)
        if (requestCode == REQ_BT_ON && link.bluetoothOn()) link.start()
    }

    // ------------------------------------------------------------------ keys

    private fun press(k: PilotKey) {
        if (link.status != BleLink.Status.CONNECTED) {
            showMessage(getString(R.string.not_connected), R.color.bad)
            vibrate(longArrayOf(0, 80, 60, 80))
            return
        }
        if (k != PilotKey.STANDBY && !keyAllowed(k)) return
        vibrate(longArrayOf(0, 30))
        if (!link.send(k.command)) {
            showMessage(getString(R.string.ble_write_failed), R.color.bad)
            return
        }
        val now = SystemClock.elapsedRealtime()
        pending = k
        pendingAt = now
        lastSendAt = now
        addLog("> ${k.command}")
        showMessage(getString(R.string.sending, k.label), R.color.info)
        refresh()
    }

    /** Same logic as the firmware: a key is enabled only if it would be accepted. */
    private fun keyAllowed(k: PilotKey): Boolean {
        if (link.status != BleLink.Status.CONNECTED) return false
        if (k == PilotKey.STANDBY) return true
        val s = state ?: return false
        val now = SystemClock.elapsedRealtime()
        if (now - stateAt > STALE_MS) return false
        if (pending != null) return false
        if (now - lastSendAt < MIN_GAP_MS) return false
        return if (k == PilotKey.AUTO) !s.auto else s.auto
    }

    // ------------------------------------------------------------------ BLE

    override fun onStatus(status: BleLink.Status, detail: String) {
        statusText.text = when (status) {
            BleLink.Status.CONNECTED -> getString(R.string.st_connected_module)
            BleLink.Status.OFF ->
                if (detail.isNotEmpty()) getString(R.string.st_bt_off_detail, detail) else getString(R.string.st_bt_off)
            else -> detail.replaceFirstChar { it.uppercase() }
        }
        val color = when (status) {
            BleLink.Status.CONNECTED -> 0xFF3BAA62.toInt()
            BleLink.Status.SCANNING, BleLink.Status.CONNECTING -> 0xFFC98A1B.toInt()
            else -> 0xFFC23B32.toInt()
        }
        (dot.background.mutate() as GradientDrawable).setColor(color)
        if (status != BleLink.Status.CONNECTED) pending = null
        refresh()
    }

    override fun onLine(line: String) {
        when (val e = Protocol.parseLine(line)) {
            is Event.State -> {
                state = e.state
                stateAt = SystemClock.elapsedRealtime()
            }
            is Event.Sent -> {
                addLog(line)
                showMessage(getString(R.string.sent_waiting, pending?.label ?: getString(R.string.key_generic)), R.color.info)
            }
            is Event.Confirmed -> {
                addLog(line)
                pending = null
                showMessage(getString(R.string.confirmed, e.text), R.color.ok)
                vibrate(longArrayOf(0, 40))
            }
            is Event.Alert -> {
                addLog(line)
                pending = null
                showMessage(getString(R.string.alert, e.text), R.color.bad)
                vibrate(longArrayOf(0, 400, 150, 400, 150, 400), alarm = true)
                beep()
            }
            is Event.Refused -> {
                addLog(line)
                pending = null
                showMessage(getString(R.string.refused, e.text), R.color.warn)
                vibrate(longArrayOf(0, 120, 80, 120))
            }
            is Event.Aborted -> {
                addLog(line)
                pending = null
                showMessage(getString(R.string.aborted, e.text), R.color.bad)
                vibrate(longArrayOf(0, 300, 120, 300))
            }
            is Event.Info -> {
                addLog(line)
                if (e.text.startsWith(Protocol.TX_RESEND)) {
                    pendingAt = SystemClock.elapsedRealtime()  // still waiting, give it time
                    showMessage(getString(R.string.standby_resend, e.text.removePrefix(Protocol.TX_RESEND).trim()), R.color.warn)
                    vibrate(longArrayOf(0, 150, 100, 150), alarm = true)
                } else if (e.text.startsWith(Protocol.BUTTON_PRESSED)) {
                    showMessage(getString(R.string.button_pressed), R.color.warn)
                } else if (e.text.startsWith(Protocol.APP_WRITE_FAILED)) {
                    pending = null
                    showMessage(getString(R.string.not_paired), R.color.warn)
                }
            }
            Event.Other -> Unit
        }
        refresh()
    }

    // ------------------------------------------------------------------ display

    private fun refresh() {
        val now = SystemClock.elapsedRealtime()
        if (pending != null && now - pendingAt > PENDING_MS) {
            pending = null
            showMessage(getString(R.string.no_reply), R.color.warn)
        }
        val s = state
        val fresh = s != null && now - stateAt <= STALE_MS
        if (s != null && fresh) {
            modeText.text = if (s.auto) "AUTO" else "STANDBY"
            courseText.text = if (s.auto) "${s.courseText}°" else "---°"
            headingText.text = "%03d°".format(s.heading)
            rudderText.text = when {
                s.rudder > 0 -> getString(R.string.rudder_stbd, s.rudder)
                s.rudder < 0 -> getString(R.string.rudder_port, -s.rudder)
                else -> "0°"
            }
            rudderView.rudder = s.rudder
            staleText.text = ""
        } else {
            modeText.text = "----"
            courseText.text = "---°"
            headingText.text = "---°"
            rudderText.text = "--"
            rudderView.rudder = null
            staleText.text = if (link.status == BleLink.Status.CONNECTED) getString(R.string.no_pilot_data) else ""
        }
        showAlarms(if (s != null && fresh) s.alarms else emptyList(), now)
        for ((k, b) in keys) {
            val ok = keyAllowed(k)
            b.isEnabled = ok
            b.alpha = if (ok) 1f else 0.35f
        }
        // AUTO is enabled only when engaging the pilot is allowed.
        keys.getValue(PilotKey.AUTO).isEnabled = link.status == BleLink.Status.CONNECTED &&
            keyAllowed(PilotKey.AUTO)
    }

    /** Red banner with the pilot alarms; vibrates when they appear or change, then every 15 s. */
    private fun showAlarms(alarms: List<String>, now: Long) {
        if (alarms.isEmpty()) {
            if (shownAlarms.isNotEmpty()) tone?.stopTone()
            alarmText.visibility = View.GONE
            shownAlarms = alarms
            alarmMuted = false
            return
        }
        if (alarms != shownAlarms) {
            // Only a NEW alarm restarts the sound at once. An alarm that goes away (e.g. the
            // SS bit cleared by Standby while DRIVE_STOPPED lasts 3 s more) just updates the text.
            val isNew = alarms.any { it !in shownAlarms }
            shownAlarms = alarms
            if (isNew) {
                alarmMuted = false
                alarmVibratedAt = 0L
            }
            alarmText.text = alarmBannerText(alarms)
            alarmText.visibility = View.VISIBLE
        }
        if (now - alarmVibratedAt >= ALARM_REPEAT_MS) {
            alarmVibratedAt = now
            if (alarms.all { it.startsWith(TEXT_PREFIX) }) {
                // only a message from the head (e.g. STARTUP): one short buzz, no sound
                vibrate(longArrayOf(0, 120, 80, 120), alarm = true)
                alarmVibratedAt = Long.MAX_VALUE / 2  // not repeated
            } else {
                vibrate(longArrayOf(0, 600, 200, 600, 200, 600), alarm = true)
                if (!alarmMuted) beep()
            }
        }
    }

    private fun alarmBannerText(alarms: List<String>): String {
        val words = alarms.filter { it.startsWith(TEXT_PREFIX) }.map { it.removePrefix(TEXT_PREFIX) }
        val others = alarms.filter { !it.startsWith(TEXT_PREFIX) }
        val lines = ArrayList<String>()
        if (others.isNotEmpty()) lines.add(getString(R.string.alarm_title))
        others.mapTo(lines) { alarmLabel(it) }
        if (words.isNotEmpty()) lines.add(getString(R.string.alarm_head_text, words.joinToString(" ")))
        if (others.isNotEmpty()) {
            lines.add(getString(if (alarmMuted) R.string.alarm_muted else R.string.alarm_tap_to_mute))
        }
        return lines.joinToString("\n")
    }

    /** Three short beeps on the alarm stream (its volume is the phone's "alarm" volume). */
    private fun beep() {
        val t = tone ?: try {
            ToneGenerator(AudioManager.STREAM_ALARM, ToneGenerator.MAX_VOLUME).also { tone = it }
        } catch (e: RuntimeException) {
            return  // no audio available
        }
        t.startTone(ToneGenerator.TONE_CDMA_HIGH_PBX_SS, 1500)
    }

    private fun alarmLabel(token: String): String {
        val unconfirmed = token.endsWith("?")
        val id = token.removeSuffix("?")
        val res = when (id) {
            "DRIVE_STOPPED" -> R.string.alarm_DRIVE_STOPPED
            "CALIBRATION_REQUIRED" -> R.string.alarm_CALIBRATION_REQUIRED
            "AUTO_REL_ERROR" -> R.string.alarm_AUTO_REL_ERROR
            "OFF_COURSE" -> R.string.alarm_OFF_COURSE
            "WIND_SHIFT" -> R.string.alarm_WIND_SHIFT
            "NO_DATA" -> R.string.alarm_NO_DATA
            "LARGE_XTE" -> R.string.alarm_LARGE_XTE
            "AUTO_REL" -> R.string.alarm_AUTO_REL
            else -> 0
        }
        val text = if (res != 0) getString(res) else getString(R.string.alarm_unknown, id)
        return if (unconfirmed) getString(R.string.alarm_unconfirmed, text) else text
    }

    private fun showMessage(text: String, colorRes: Int) {
        messageText.text = Protocol.wholeDegrees(text)
        (messageText.background.mutate() as GradientDrawable).setColor(getColor(colorRes))
        messageText.setTextColor(Color.WHITE)
    }

    private fun addLog(line: String) {
        log.addLast(line)
        while (log.size > LOG_LINES) log.removeFirst()
        logText.text = log.joinToString("\n")
    }

    /**
     * alarm = true tags the vibration as an alarm: some phones (Xiaomi HyperOS in particular)
     * drop untagged app vibrations depending on the touch feedback settings.
     */
    private fun vibrate(pattern: LongArray, alarm: Boolean = false) {
        val v = getSystemService(Vibrator::class.java) ?: return
        if (!v.hasVibrator()) return
        val effect = VibrationEffect.createWaveform(pattern, -1)
        when {
            alarm && Build.VERSION.SDK_INT >= 33 ->
                v.vibrate(effect, VibrationAttributes.createForUsage(VibrationAttributes.USAGE_ALARM))
            alarm -> {
                val attrs = AudioAttributes.Builder().setUsage(AudioAttributes.USAGE_ALARM).build()
                @Suppress("DEPRECATION")
                v.vibrate(effect, attrs)
            }
            else -> v.vibrate(effect)
        }
    }
}
