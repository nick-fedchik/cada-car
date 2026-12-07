package ua.cada.controller

import android.view.KeyEvent
import kotlinx.coroutines.delay
import kotlinx.coroutines.runBlocking
import org.junit.Assume.assumeTrue
import org.junit.Assert.assertArrayEquals
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test
import ua.cada.controller.input.GamepadMapper
import ua.cada.controller.net.CadaUdpClient
import ua.cada.controller.proto.CadaAction
import ua.cada.controller.proto.CadaCmdFrame
import ua.cada.controller.proto.CadaFsmState
import ua.cada.controller.proto.CadaProto
import ua.cada.controller.proto.CadaSource
import ua.cada.controller.proto.CadaSurface
import ua.cada.controller.proto.CadaTelemFrame
import ua.cada.controller.video.MjpegStreamReader
import java.io.File

class CadaProtoVectorTest {

    private fun hexToBytes(hex: String): ByteArray {
        check(hex.length % 2 == 0)
        return ByteArray(hex.length / 2) { idx ->
            hex.substring(idx * 2, idx * 2 + 2).toInt(16).toByte()
        }
    }

    private fun parseFieldMap(spec: String): Map<String, String> =
        spec.split(",").associate { kv ->
            val parts = kv.split("=")
            parts[0] to parts[1]
        }

    @Test
    fun crc16CcittMatchesStandardVector() {
        val ascii = "123456789".encodeToByteArray()
        assertEquals(0x29B1, CadaProto.crc16Ccitt(ascii))
    }

    @Test
    fun goldenVectorsMatchC11BitForBit() {
        val dirPath = System.getProperty("cada.vectors.dir") ?: "../tests/vectors"
        val dir = File(dirPath)
        assertTrue("Golden vectors directory missing: ${dir.absolutePath}", dir.isDirectory)

        val manifest = File(dir, "manifest.tsv")
        assertTrue("manifest.tsv missing", manifest.isFile)

        var cmdCount = 0
        var telemCount = 0

        manifest.readLines().forEach { line ->
            if (line.isBlank() || line.startsWith("#")) return@forEach
            val cols = line.split("\t")
            assertEquals("Malformed manifest row: $line", 5, cols.size)
            val kind = cols[0]
            val filename = cols[1]
            val fields = parseFieldMap(cols[2])
            val expectedHex = cols[3]
            val expectedCrc = cols[4].removePrefix("0x").toInt(16)

            val binBytes = File(dir, filename).readBytes()
            assertArrayEquals("Binary file vs manifest hex mismatch for $filename", hexToBytes(expectedHex), binBytes)

            when (kind) {
                "CMD" -> {
                    assertEquals(CadaProto.CMD_FRAME_SIZE, binBytes.size)
                    val calcCrc = CadaProto.crc16Ccitt(binBytes, 0, CadaProto.CMD_FRAME_SIZE - 2)
                    assertEquals(expectedCrc, calcCrc)

                    val decoded = CadaCmdFrame.decode(binBytes)
                    assertNotNull("Failed to decode $filename", decoded)
                    decoded!!

                    assertEquals(fields.getValue("seq").toUInt(), decoded.seq)
                    assertEquals(fields.getValue("client_ms").toUInt(), decoded.clientMs)
                    assertEquals(fields.getValue("action").toInt(), decoded.action.code)
                    assertEquals(fields.getValue("source").toInt(), decoded.source.code)
                    assertEquals(fields.getValue("thr").toShort(), decoded.throttlePermille)
                    assertEquals(fields.getValue("steer").toShort(), decoded.steerPermille)
                    assertEquals(fields.getValue("tilt").toByte(), decoded.camTiltDeg)
                    assertEquals(fields.getValue("flags").toUByte(), decoded.flags)

                    val reencoded = decoded.encode()
                    assertArrayEquals("Kotlin re-encode must match C11 byte-for-byte ($filename)", binBytes, reencoded)

                    // Flipping any payload bit must invalidate CRC-16
                    val corrupted = binBytes.clone()
                    corrupted[8] = (corrupted[8].toInt() xor 0x01).toByte()
                    assertNull(CadaCmdFrame.decode(corrupted))
                    cmdCount++
                }

                "TELEM" -> {
                    assertEquals(CadaProto.TELEM_FRAME_SIZE, binBytes.size)
                    val calcCrc = CadaProto.crc16Ccitt(binBytes, 0, CadaProto.TELEM_FRAME_SIZE - 2)
                    assertEquals(expectedCrc, calcCrc)

                    val decoded = CadaTelemFrame.decode(binBytes)
                    assertNotNull("Failed to decode $filename", decoded)
                    decoded!!

                    assertEquals(fields.getValue("seq").toUInt(), decoded.seq)
                    assertEquals(fields.getValue("uptime_ms").toUInt(), decoded.uptimeMs)
                    assertEquals(fields.getValue("echo_ms").toUInt(), decoded.echoClientMs)
                    assertEquals(CadaFsmState.fromCode(fields.getValue("state").toInt()), decoded.fsmState)
                    assertEquals(CadaSource.fromCode(fields.getValue("src").toInt()), decoded.activeSource)
                    assertEquals(fields.getValue("fault").toUShort(), decoded.faultFlags)
                    assertEquals(fields.getValue("thr").toShort(), decoded.appliedThrottlePermille)
                    assertEquals(fields.getValue("steer").toShort(), decoded.appliedSteerPermille)
                    assertEquals(fields.getValue("vsys").toUShort(), decoded.vsysMv)
                    assertEquals(fields.getValue("isys").toShort(), decoded.isysMa)
                    assertEquals(fields.getValue("rssi").toByte(), decoded.rssiDbm)
                    assertEquals(CadaSurface.fromCode(fields.getValue("surf").toInt()), decoded.surfaceClass)
                    assertEquals(fields.getValue("perr").toUShort(), decoded.protoErrCount)
                    assertEquals(fields.getValue("rf").toUShort(), decoded.rangeFrontMm)
                    assertEquals(fields.getValue("rr").toUShort(), decoded.rangeRearMm)
                    assertEquals(fields.getValue("pulses").toUInt(), decoded.wheelPulses)
                    assertEquals(fields.getValue("temp").toShort(), decoded.tempDeciC)
                    assertEquals(fields.getValue("sflags").toUShort(), decoded.statusFlags)

                    val reencoded = decoded.encode()
                    assertArrayEquals("Kotlin re-encode must match C11 byte-for-byte ($filename)", binBytes, reencoded)

                    val corrupted = binBytes.clone()
                    corrupted[24] = (corrupted[24].toInt() xor 0x80).toByte()
                    assertNull(CadaTelemFrame.decode(corrupted))
                    telemCount++
                }
            }
        }

        assertEquals(6, cmdCount)
        assertEquals(4, telemCount)
    }

    @Test
    fun gamepadMapperAppliesDeadzoneAndButtons() {
        assertEquals(0, GamepadMapper.applyDeadzonePermille(0.10f, deadzone = 0.12f))
        assertEquals(0, GamepadMapper.applyDeadzonePermille(-0.11f, deadzone = 0.12f))
        assertEquals(1000, GamepadMapper.applyDeadzonePermille(1.0f, deadzone = 0.12f))
        assertEquals(-1000, GamepadMapper.applyDeadzonePermille(-1.0f, deadzone = 0.12f))
        assertEquals(600, GamepadMapper.combineThrottleAxes(leftStickY = -0.648f, deadzone = 0.12f))
        assertEquals(CadaAction.ESTOP, GamepadMapper.mapKeyDownToAction(KeyEvent.KEYCODE_BUTTON_B))
        assertEquals(CadaAction.ARM, GamepadMapper.mapKeyDownToAction(KeyEvent.KEYCODE_BUTTON_R1))
    }

    @Test
    fun mjpegMarkerScannerFindsSoiAndEoi() {
        val sample = byteArrayOf(0x11, 0x22, 0xFF.toByte(), 0xD8.toByte(), 0xAA.toByte(), 0xFF.toByte(), 0xD9.toByte())
        assertEquals(2, MjpegStreamReader.findMarker(sample, 0, 0xFF, 0xD8))
        assertEquals(5, MjpegStreamReader.findMarker(sample, 4, 0xFF, 0xD9))
    }

    @Test
    fun kotlinUdpClientDrivesLiveC11Simulator() = runBlocking {
        val simPath = System.getProperty("cada.sim.bin") ?: "../build-gcc/cada_sim"
        val simFile = File(simPath)
        assumeTrue("C11 cada_sim binary required for live UDP round-trip test", simFile.canExecute())

        val proc = ProcessBuilder(
            simFile.absolutePath,
            "--bind", "127.0.0.1",
            "--port", "14510",
            "--ctrl-port", "14511",
            "--duration-ms", "3000",
            "--quiet"
        ).redirectErrorStream(true).start()

        val client = CadaUdpClient()
        try {
            delay(150L)
            client.start("127.0.0.1", 14510)
            delay(220L)
            assertTrue(client.snapshot.value.connected)

            client.sendAction(CadaAction.ARM, 0, 0)
            delay(150L)
            assertEquals(CadaFsmState.ARMED, client.snapshot.value.lastTelem?.fsmState)

            client.sendAction(CadaAction.START, 500, -250)
            repeat(5) {
                client.setDrive(500, -250)
                delay(70L)
            }
            val runningTelem = client.snapshot.value.lastTelem
            assertNotNull(runningTelem)
            assertEquals(CadaFsmState.RUNNING, runningTelem!!.fsmState)
            assertEquals(500.toShort(), runningTelem.appliedThrottlePermille)
            assertEquals((-250).toShort(), runningTelem.appliedSteerPermille)

            client.disarmAndStopImmediate()
            assertEquals(0L, client.snapshot.value.rxCrcErrors)
        } finally {
            proc.destroy()
            proc.waitFor()
        }
    }
}
