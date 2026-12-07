package ua.cada.controller.net

import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.Job
import kotlinx.coroutines.SupervisorJob
import kotlinx.coroutines.cancelAndJoin
import kotlinx.coroutines.delay
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.asStateFlow
import kotlinx.coroutines.isActive
import kotlinx.coroutines.launch
import kotlinx.coroutines.sync.Mutex
import kotlinx.coroutines.sync.withLock
import kotlinx.coroutines.withContext
import ua.cada.controller.proto.CadaAction
import ua.cada.controller.proto.CadaCmdFrame
import ua.cada.controller.proto.CadaProto
import ua.cada.controller.proto.CadaSource
import ua.cada.controller.proto.CadaTelemFrame
import java.net.DatagramPacket
import java.net.DatagramSocket
import java.net.InetAddress
import java.net.SocketTimeoutException
import java.util.concurrent.atomic.AtomicLong

data class CadaLinkSnapshot(
    val connected: Boolean = false,
    val lastTelem: CadaTelemFrame? = null,
    val txPackets: Long = 0,
    val rxPackets: Long = 0,
    val rxCrcErrors: Long = 0,
    val avgRttMs: Float = 0f,
    val lastError: String? = null
)

class CadaUdpClient(
    private val clockMs: () -> Long = { System.nanoTime() / 1_000_000L }
) {
    private val scope = CoroutineScope(SupervisorJob() + Dispatchers.IO)
    private val txMutex = Mutex()
    private val seqCounter = AtomicLong((System.nanoTime() ushr 12) and 0x3FFF_FFFFL)

    @Volatile private var socket: DatagramSocket? = null
    @Volatile private var targetAddress: InetAddress? = null
    @Volatile private var targetPort: Int = CadaProto.DEFAULT_UDP_PORT
    @Volatile private var t0Ms: Long = 0L
    @Volatile private var lastRxRelMs: Long = -1_000L
    @Volatile private var lastUiAliveMs: Long = 0L

    @Volatile private var throttlePermille: Short = 0
    @Volatile private var steerPermille: Short = 0
    @Volatile private var camTiltDeg: Byte = 0
    @Volatile private var cmdFlags: UByte = 0u

    private var txJob: Job? = null
    private var rxJob: Job? = null

    private val _snapshot = MutableStateFlow(CadaLinkSnapshot())
    val snapshot: StateFlow<CadaLinkSnapshot> = _snapshot.asStateFlow()

    suspend fun start(
        host: String,
        port: Int = CadaProto.DEFAULT_UDP_PORT,
        heartbeatMs: Long = CadaProto.HEARTBEAT_PERIOD_MS
    ) {
        stop(sendSafeDisarm = false)
        withContext(Dispatchers.IO) {
            val addr = try {
                InetAddress.getByName(host)
            } catch (e: Exception) {
                _snapshot.value = CadaLinkSnapshot(connected = false, lastError = e.message ?: "Invalid host")
                return@withContext
            }
            val sock = try {
                DatagramSocket().apply {
                    soTimeout = 100
                }
            } catch (e: Exception) {
                _snapshot.value = CadaLinkSnapshot(connected = false, lastError = e.message ?: "Socket error")
                return@withContext
            }
            targetAddress = addr
            targetPort = port
            socket = sock
            t0Ms = clockMs()
            lastUiAliveMs = 0L
            lastRxRelMs = -1_000L
            _snapshot.value = CadaLinkSnapshot()

            txJob = scope.launch {
                while (isActive) {
                    val cur = relMs()
                    if ((cur - lastUiAliveMs) > 250L) {
                        throttlePermille = 0
                        steerPermille = 0
                    }
                    sendInternal(CadaAction.HEARTBEAT, throttlePermille, steerPermille)
                    val curSnap = _snapshot.value
                    if (curSnap.connected && (cur - lastRxRelMs) > 400L) {
                        _snapshot.value = curSnap.copy(connected = false)
                    }
                    delay(heartbeatMs)
                }
            }

            rxJob = scope.launch {
                val buf = ByteArray(128)
                while (isActive) {
                    val activeSock = socket ?: break
                    try {
                        val pkt = DatagramPacket(buf, buf.size)
                        activeSock.receive(pkt)
                        val decoded = CadaTelemFrame.decode(pkt.data, pkt.length)
                        if (decoded != null) {
                            val nowRel = relMs()
                            lastRxRelMs = nowRel
                            val echoMs = decoded.echoClientMs.toLong()
                            val rtt = (nowRel - echoMs).coerceAtLeast(0L).toFloat()
                            val prev = _snapshot.value
                            val nextRx = prev.rxPackets + 1L
                            val nextAvg = if (nextRx == 1L) rtt else (0.85f * prev.avgRttMs + 0.15f * rtt)
                            _snapshot.value = prev.copy(
                                connected = true,
                                lastTelem = decoded,
                                rxPackets = nextRx,
                                avgRttMs = nextAvg
                            )
                        } else {
                            val prev = _snapshot.value
                            _snapshot.value = prev.copy(rxCrcErrors = prev.rxCrcErrors + 1L)
                        }
                    } catch (_: SocketTimeoutException) {
                        // Expected every 100 ms when idle
                    } catch (_: Exception) {
                        break
                    }
                }
            }
        }
    }

    fun notifyUiAlive() {
        lastUiAliveMs = relMs()
    }

    fun setDrive(
        throttle: Int,
        steer: Int,
        camTilt: Int = 0,
        flags: UByte = 0u
    ) {
        throttlePermille = throttle.coerceIn(-CadaProto.PWM_PERMILLE_MAX, CadaProto.PWM_PERMILLE_MAX).toShort()
        steerPermille = steer.coerceIn(-CadaProto.PWM_PERMILLE_MAX, CadaProto.PWM_PERMILLE_MAX).toShort()
        camTiltDeg = camTilt.coerceIn(-45, 45).toByte()
        cmdFlags = flags
        lastUiAliveMs = relMs()
    }

    suspend fun sendAction(
        action: CadaAction,
        throttle: Int = throttlePermille.toInt(),
        steer: Int = steerPermille.toInt()
    ) {
        throttlePermille = throttle.coerceIn(-CadaProto.PWM_PERMILLE_MAX, CadaProto.PWM_PERMILLE_MAX).toShort()
        steerPermille = steer.coerceIn(-CadaProto.PWM_PERMILLE_MAX, CadaProto.PWM_PERMILLE_MAX).toShort()
        lastUiAliveMs = relMs()
        val bursts = if (action == CadaAction.ESTOP || action == CadaAction.DISARM) 3 else 1
        repeat(bursts) {
            sendInternal(action, throttlePermille, steerPermille)
        }
    }

    /**
     * Immediate lifecycle safety cutoff (ON_STOP / onCleared):
     * Does NOT depend on viewModelScope; transmits 3 DISARM frames on a dedicated IO thread
     * before closing the UDP socket so the rover disarms in < 5 ms without waiting for MJPEG timeout.
     */
    fun disarmAndStopImmediate() {
        throttlePermille = 0
        steerPermille = 0
        txJob?.cancel()
        txJob = null
        rxJob?.cancel()
        rxJob = null

        val sock = socket
        val addr = targetAddress
        val port = targetPort
        socket = null

        if (sock != null && addr != null && !sock.isClosed) {
            val flagsSnap = cmdFlags
            val tiltSnap = camTiltDeg
            val t = Thread {
                try {
                    repeat(3) {
                        val seq = seqCounter.incrementAndGet().toUInt()
                        val frame = CadaCmdFrame(
                            seq = seq,
                            clientMs = relMs().toUInt(),
                            action = CadaAction.DISARM,
                            source = CadaSource.OPERATOR,
                            throttlePermille = 0,
                            steerPermille = 0,
                            camTiltDeg = tiltSnap,
                            flags = flagsSnap
                        )
                        val wire = frame.encode()
                        sock.send(DatagramPacket(wire, wire.size, addr, port))
                    }
                } catch (_: Exception) {
                } finally {
                    runCatching { sock.close() }
                }
            }
            t.isDaemon = true
            t.start()
            runCatching { t.join(50L) }
        } else {
            runCatching { sock?.close() }
        }
        _snapshot.value = _snapshot.value.copy(connected = false)
    }

    suspend fun stop(sendSafeDisarm: Boolean = true) {
        if (sendSafeDisarm && socket != null) {
            throttlePermille = 0
            steerPermille = 0
            repeat(3) {
                runCatching { sendInternal(CadaAction.DISARM, 0, 0) }
            }
        }
        txJob?.cancelAndJoin()
        txJob = null
        socket?.close()
        socket = null
        rxJob?.cancelAndJoin()
        rxJob = null
        _snapshot.value = _snapshot.value.copy(connected = false)
    }

    private fun relMs(): Long = (clockMs() - t0Ms).coerceAtLeast(0L)

    private suspend fun sendInternal(action: CadaAction, thr: Short, steer: Short) {
        txMutex.withLock {
            val sock = socket ?: return
            val addr = targetAddress ?: return
            val seq = seqCounter.incrementAndGet().toUInt()
            val frame = CadaCmdFrame(
                seq = seq,
                clientMs = relMs().toUInt(),
                action = action,
                source = CadaSource.OPERATOR,
                throttlePermille = thr,
                steerPermille = steer,
                camTiltDeg = camTiltDeg,
                flags = cmdFlags
            )
            val wire = frame.encode()
            withContext(Dispatchers.IO) {
                runCatching {
                    sock.send(DatagramPacket(wire, wire.size, addr, targetPort))
                }.onSuccess {
                    val prev = _snapshot.value
                    _snapshot.value = prev.copy(txPackets = prev.txPackets + 1L)
                }
            }
        }
    }
}
