package fr.seatalk.pilote

import android.annotation.SuppressLint
import android.bluetooth.BluetoothAdapter
import android.bluetooth.BluetoothDevice
import android.bluetooth.BluetoothGatt
import android.bluetooth.BluetoothGattCallback
import android.bluetooth.BluetoothGattCharacteristic
import android.bluetooth.BluetoothGattDescriptor
import android.bluetooth.BluetoothManager
import android.bluetooth.BluetoothProfile
import android.bluetooth.le.ScanCallback
import android.bluetooth.le.ScanFilter
import android.bluetooth.le.ScanResult
import android.bluetooth.le.ScanSettings
import android.content.Context
import android.os.Build
import android.os.Handler
import android.os.Looper
import android.os.ParcelUuid
import java.util.UUID

/**
 * BLE link to the ESP32 ("Nordic UART Service").
 * Every callback to the app is delivered on the main (UI) thread.
 * The Bluetooth permissions must be granted before calling start().
 */
@SuppressLint("MissingPermission")
class BleLink(private val ctx: Context, private val listener: Listener) {

    interface Listener {
        fun onStatus(status: Status, detail: String)
        fun onLine(line: String)
    }

    enum class Status { OFF, SCANNING, CONNECTING, CONNECTED, DISCONNECTED }

    companion object {
        val SERVICE: UUID = UUID.fromString("6E400001-B5A3-F393-E0A9-E50E24DCCA9E")
        val RX: UUID = UUID.fromString("6E400002-B5A3-F393-E0A9-E50E24DCCA9E")   // phone -> ESP32
        val TX: UUID = UUID.fromString("6E400003-B5A3-F393-E0A9-E50E24DCCA9E")   // ESP32 -> phone
        val CCCD: UUID = UUID.fromString("00002902-0000-1000-8000-00805f9b34fb")
        private const val PREFS = "ble"
        private const val KEY_ADDR = "address"
        private const val RECONNECT_MS = 2000L
        private const val SCAN_TIMEOUT_MS = 15000L
    }

    private val main = Handler(Looper.getMainLooper())
    private val adapter: BluetoothAdapter? =
        (ctx.getSystemService(Context.BLUETOOTH_SERVICE) as BluetoothManager).adapter
    private var gatt: BluetoothGatt? = null
    private var rxChar: BluetoothGattCharacteristic? = null
    private var wanted = false          // the user wants to be connected
    private var scanning = false
    private val assembler = LineAssembler()

    var status = Status.OFF
        private set

    private fun setStatus(s: Status, detail: String = "") {
        status = s
        main.post { listener.onStatus(s, detail) }
    }

    fun bluetoothOn(): Boolean = adapter?.isEnabled == true

    /** Starts (or restarts) the connection: remembered device, otherwise a scan. */
    fun start() {
        wanted = true
        if (gatt != null || scanning) return
        val a = adapter ?: return setStatus(Status.OFF, ctx.getString(R.string.st_no_bt_hw))
        if (!a.isEnabled) return setStatus(Status.OFF, ctx.getString(R.string.st_bt_disabled))
        val saved = ctx.getSharedPreferences(PREFS, Context.MODE_PRIVATE).getString(KEY_ADDR, null)
        if (saved != null && BluetoothAdapter.checkBluetoothAddress(saved)) {
            connect(a.getRemoteDevice(saved))
        } else {
            scan()
        }
    }

    /** Forgets the remembered device and scans again. */
    fun rescan() {
        ctx.getSharedPreferences(PREFS, Context.MODE_PRIVATE).edit().remove(KEY_ADDR).apply()
        closeGatt()
        start()
    }

    fun stop() {
        wanted = false
        main.removeCallbacksAndMessages(null)
        stopScan()
        closeGatt()
        setStatus(Status.OFF)
    }

    /** Sends a command line (appends \n). Returns false if not connected. */
    fun send(line: String): Boolean {
        val g = gatt ?: return false
        val c = rxChar ?: return false
        if (status != Status.CONNECTED) return false
        val data = (line + "\n").toByteArray()
        return if (Build.VERSION.SDK_INT >= 33) {
            g.writeCharacteristic(c, data, BluetoothGattCharacteristic.WRITE_TYPE_DEFAULT) ==
                android.bluetooth.BluetoothStatusCodes.SUCCESS
        } else {
            @Suppress("DEPRECATION")
            c.writeType = BluetoothGattCharacteristic.WRITE_TYPE_DEFAULT
            @Suppress("DEPRECATION")
            c.value = data
            @Suppress("DEPRECATION")
            g.writeCharacteristic(c)
        }
    }

    // ---------------------------------------------------------------- scan

    private val scanCb = object : ScanCallback() {
        override fun onScanResult(callbackType: Int, result: ScanResult) {
            if (!scanning) return
            stopScan()
            ctx.getSharedPreferences(PREFS, Context.MODE_PRIVATE).edit()
                .putString(KEY_ADDR, result.device.address).apply()
            connect(result.device)
        }

        override fun onScanFailed(errorCode: Int) {
            scanning = false
            setStatus(Status.DISCONNECTED, ctx.getString(R.string.st_scan_failed, errorCode))
            retryLater()
        }
    }

    private fun scan() {
        val scanner = adapter?.bluetoothLeScanner ?: return
        scanning = true
        setStatus(Status.SCANNING, ctx.getString(R.string.st_scanning))
        val filter = ScanFilter.Builder().setServiceUuid(ParcelUuid(SERVICE)).build()
        val settings = ScanSettings.Builder().setScanMode(ScanSettings.SCAN_MODE_LOW_LATENCY).build()
        scanner.startScan(listOf(filter), settings, scanCb)
        main.postDelayed({
            if (scanning) {
                stopScan()
                setStatus(Status.DISCONNECTED, ctx.getString(R.string.st_not_found))
                retryLater()
            }
        }, SCAN_TIMEOUT_MS)
    }

    private fun stopScan() {
        if (!scanning) return
        scanning = false
        try {
            adapter?.bluetoothLeScanner?.stopScan(scanCb)
        } catch (_: Exception) {
        }
    }

    // ---------------------------------------------------------------- connection

    private fun connect(device: BluetoothDevice) {
        setStatus(Status.CONNECTING, ctx.getString(R.string.st_connecting))
        gatt = device.connectGatt(ctx, false, gattCb, BluetoothDevice.TRANSPORT_LE)
    }

    private fun closeGatt() {
        rxChar = null
        gatt?.let {
            try {
                it.disconnect()
                it.close()
            } catch (_: Exception) {
            }
        }
        gatt = null
    }

    private fun retryLater() {
        if (!wanted) return
        main.postDelayed({ if (wanted && gatt == null && !scanning) start() }, RECONNECT_MS)
    }

    private val gattCb = object : BluetoothGattCallback() {
        override fun onConnectionStateChange(g: BluetoothGatt, st: Int, newState: Int) {
            if (newState == BluetoothProfile.STATE_CONNECTED) {
                setStatus(Status.CONNECTING, ctx.getString(R.string.st_preparing))
                main.post { g.requestMtu(247) }
            } else if (newState == BluetoothProfile.STATE_DISCONNECTED) {
                main.post {
                    if (gatt === g) {
                        closeGatt()
                        setStatus(Status.DISCONNECTED, ctx.getString(R.string.st_retry))
                        retryLater()
                    } else {
                        g.close()
                    }
                }
            }
        }

        override fun onMtuChanged(g: BluetoothGatt, mtu: Int, st: Int) {
            main.post { g.discoverServices() }
        }

        override fun onServicesDiscovered(g: BluetoothGatt, st: Int) {
            val svc = g.getService(SERVICE)
            val tx = svc?.getCharacteristic(TX)
            val rx = svc?.getCharacteristic(RX)
            if (tx == null || rx == null) {
                main.post {
                    setStatus(Status.DISCONNECTED, ctx.getString(R.string.st_not_seatalk))
                    rescan()
                }
                return
            }
            rxChar = rx
            g.setCharacteristicNotification(tx, true)
            val d = tx.getDescriptor(CCCD) ?: return
            main.post {
                if (Build.VERSION.SDK_INT >= 33) {
                    g.writeDescriptor(d, BluetoothGattDescriptor.ENABLE_NOTIFICATION_VALUE)
                } else {
                    @Suppress("DEPRECATION")
                    d.value = BluetoothGattDescriptor.ENABLE_NOTIFICATION_VALUE
                    @Suppress("DEPRECATION")
                    g.writeDescriptor(d)
                }
            }
        }

        override fun onDescriptorWrite(g: BluetoothGatt, d: BluetoothGattDescriptor, st: Int) {
            if (st == BluetoothGatt.GATT_SUCCESS) {
                setStatus(Status.CONNECTED, ctx.getString(R.string.st_connected))
            } else {
                setStatus(Status.CONNECTING, ctx.getString(R.string.st_subscribe_refused, st))
            }
        }

        override fun onCharacteristicWrite(g: BluetoothGatt, c: BluetoothGattCharacteristic, st: Int) {
            if (st != BluetoothGatt.GATT_SUCCESS) {
                // Typically: not paired yet. Android then shows the PIN prompt.
                main.post { listener.onLine("# ${Protocol.APP_WRITE_FAILED} (code $st)") }
            }
        }

        // Android 13+
        override fun onCharacteristicChanged(g: BluetoothGatt, c: BluetoothGattCharacteristic, value: ByteArray) {
            handle(value)
        }

        // Android < 13
        @Deprecated("Deprecated in Java")
        override fun onCharacteristicChanged(g: BluetoothGatt, c: BluetoothGattCharacteristic) {
            @Suppress("DEPRECATION")
            if (Build.VERSION.SDK_INT < 33) handle(c.value ?: return)
        }
    }

    private fun handle(value: ByteArray) {
        val lines = assembler.feed(value)
        if (lines.isEmpty()) return
        main.post { for (l in lines) listener.onLine(l) }
    }
}
