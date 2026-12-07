package ua.cada.controller.video

import android.graphics.BitmapFactory
import androidx.compose.ui.graphics.ImageBitmap
import androidx.compose.ui.graphics.asImageBitmap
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
import java.io.ByteArrayOutputStream
import java.net.HttpURLConnection
import java.net.URL

data class MjpegVideoState(
    val connected: Boolean = false,
    val frame: ImageBitmap? = null,
    val fps: Float = 0f,
    val framesDecoded: Long = 0L
)

class MjpegStreamReader {
    private val scope = CoroutineScope(SupervisorJob() + Dispatchers.IO)
    private var streamJob: Job? = null
    @Volatile private var activeConn: HttpURLConnection? = null

    private val _state = MutableStateFlow(MjpegVideoState())
    val state: StateFlow<MjpegVideoState> = _state.asStateFlow()

    suspend fun start(streamUrl: String) {
        stop()
        streamJob = scope.launch {
            val chunk = ByteArray(16 * 1024)
            val accum = ByteArrayOutputStream(128 * 1024)
            var fpsFrames = 0
            var fpsWindowStart = System.nanoTime() / 1_000_000L

            while (isActive) {
                var conn: HttpURLConnection? = null
                try {
                    conn = (URL(streamUrl).openConnection() as HttpURLConnection).apply {
                        connectTimeout = 1500
                        readTimeout = 2000
                        useCaches = false
                    }
                    activeConn = conn
                    conn.connect()
                    _state.value = _state.value.copy(connected = true)
                    accum.reset()

                    conn.inputStream.use { input ->
                        while (isActive) {
                            val n = input.read(chunk)
                            if (n <= 0) break
                            accum.write(chunk, 0, n)

                            var raw = accum.toByteArray()
                            while (true) {
                                val soi = findMarker(raw, 0, 0xFF, 0xD8)
                                if (soi < 0) {
                                    if (raw.size > 4) {
                                        accum.reset()
                                        accum.write(raw, raw.size - 2, 2)
                                    }
                                    break
                                }
                                val eoi = findMarker(raw, soi + 2, 0xFF, 0xD9)
                                if (eoi < 0) {
                                    if (soi > 0) {
                                        accum.reset()
                                        accum.write(raw, soi, raw.size - soi)
                                    }
                                    if (accum.size() > 2 * 1024 * 1024) {
                                        accum.reset()
                                    }
                                    break
                                }
                                val jpegEnd = eoi + 2
                                val bmp = BitmapFactory.decodeByteArray(raw, soi, jpegEnd - soi)
                                if (bmp != null) {
                                    fpsFrames++
                                    val nowMs = System.nanoTime() / 1_000_000L
                                    var curFps = _state.value.fps
                                    if (nowMs - fpsWindowStart >= 500L) {
                                        curFps = fpsFrames * 1000f / (nowMs - fpsWindowStart).toFloat()
                                        fpsFrames = 0
                                        fpsWindowStart = nowMs
                                    }
                                    val prev = _state.value
                                    _state.value = prev.copy(
                                        connected = true,
                                        frame = bmp.asImageBitmap(),
                                        fps = curFps,
                                        framesDecoded = prev.framesDecoded + 1L
                                    )
                                }

                                accum.reset()
                                if (jpegEnd < raw.size) {
                                    accum.write(raw, jpegEnd, raw.size - jpegEnd)
                                }
                                raw = accum.toByteArray()
                            }
                        }
                    }
                } catch (_: Exception) {
                    _state.value = _state.value.copy(connected = false)
                    delay(500L)
                } finally {
                    if (activeConn === conn) {
                        activeConn = null
                    }
                    runCatching { conn?.disconnect() }
                }
            }
        }
    }

    fun stopImmediate() {
        streamJob?.cancel()
        streamJob = null
        val conn = activeConn
        activeConn = null
        if (conn != null) {
            scope.launch { runCatching { conn.disconnect() } }
        }
        _state.value = _state.value.copy(connected = false)
    }

    suspend fun stop() {
        val conn = activeConn
        activeConn = null
        if (conn != null) {
            scope.launch { runCatching { conn.disconnect() } }
        }
        streamJob?.cancelAndJoin()
        streamJob = null
        _state.value = _state.value.copy(connected = false)
    }

    companion object {
        internal fun findMarker(buf: ByteArray, startIdx: Int, b0: Int, b1: Int): Int {
            val end = buf.size - 1
            var i = startIdx
            while (i < end) {
                if ((buf[i].toInt() and 0xFF) == b0 && (buf[i + 1].toInt() and 0xFF) == b1) {
                    return i
                }
                i++
            }
            return -1
        }
    }
}
