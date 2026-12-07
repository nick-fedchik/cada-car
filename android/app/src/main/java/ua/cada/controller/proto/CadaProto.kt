package ua.cada.controller.proto

import java.nio.ByteBuffer
import java.nio.ByteOrder

/**
 * Pure Kotlin binary wire codec mirrored 1:1 with `include/cada_proto.h` (no JNI/NDK).
 * All multi-byte fields are unsigned/signed little-endian; CRC is CRC-16/CCITT-FALSE.
 */
object CadaProto {
    const val MAGIC_CMD: Int = 0x4344
    const val MAGIC_TELEM: Int = 0x4354
    const val PROTO_VERSION: Int = 1
    const val MSG_CMD: Int = 1
    const val MSG_TELEM: Int = 2

    const val CMD_FRAME_SIZE: Int = 24
    const val TELEM_FRAME_SIZE: Int = 48

    const val DEFAULT_UDP_PORT: Int = 4210
    const val HEARTBEAT_PERIOD_MS: Long = 100L
    const val PWM_PERMILLE_MAX: Int = 1000

    const val FAULT_NONE: Int = 0
    const val FAULT_ESTOP: Int = 1 shl 0
    const val FAULT_DEADMAN: Int = 1 shl 1
    const val FAULT_OVERCURRENT: Int = 1 shl 2
    const val FAULT_UNDERVOLT: Int = 1 shl 3
    const val FAULT_I2C_INA: Int = 1 shl 4

    const val CMD_FLAG_HEADLIGHT: Int = 1 shl 0
    const val CMD_FLAG_GUARD: Int = 1 shl 1

    const val STATUS_INA_OK: Int = 1 shl 0
    const val STATUS_OLED_OK: Int = 1 shl 1
    const val STATUS_GUARD_ALERT: Int = 1 shl 2
    const val STATUS_CHARGING: Int = 1 shl 3
    const val STATUS_BARRIER_FRONT: Int = 1 shl 4
    const val STATUS_BARRIER_REAR: Int = 1 shl 5
    const val STATUS_STEER_HOLD_LIM: Int = 1 shl 6

    fun crc16Ccitt(data: ByteArray, offset: Int = 0, length: Int = data.size - offset): Int {
        var crc = 0xFFFF
        for (i in offset until (offset + length)) {
            crc = crc xor ((data[i].toInt() and 0xFF) shl 8)
            repeat(8) {
                crc = if ((crc and 0x8000) != 0) {
                    ((crc shl 1) xor 0x1021) and 0xFFFF
                } else {
                    (crc shl 1) and 0xFFFF
                }
            }
        }
        return crc and 0xFFFF
    }

    fun formatFaultFlags(flags: Int): String {
        if (flags == 0) return "Немає"
        val items = mutableListOf<String>()
        if ((flags and FAULT_ESTOP) != 0) items += "ESTOP"
        if ((flags and FAULT_DEADMAN) != 0) items += "DEADMAN"
        if ((flags and FAULT_OVERCURRENT) != 0) items += "КЗ/СТРУМ"
        if ((flags and FAULT_UNDERVOLT) != 0) items += "РОЗРЯД"
        if ((flags and FAULT_I2C_INA) != 0) items += "INA226"
        return items.joinToString(" | ")
    }
}

enum class CadaAction(val code: Int) {
    HEARTBEAT(0),
    ARM(1),
    DISARM(2),
    START(3),
    STOP(4),
    ESTOP(5),
    CLEAR_FAULT(6);

    companion object {
        fun fromCode(code: Int): CadaAction? = entries.firstOrNull { it.code == code }
    }
}

enum class CadaSource(val code: Int) {
    OPERATOR(0),
    AUTOPILOT(1),
    DOCKING(2);

    companion object {
        fun fromCode(code: Int): CadaSource? = entries.firstOrNull { it.code == code }
    }
}

enum class CadaFsmState(val code: Int, val labelUk: String) {
    INIT(0, "ІНІЦІАЛІЗАЦІЯ"),
    DISARMED(1, "РОЗЗБРОЄНО"),
    ARMED(2, "УЗБРОЄНО"),
    RAMP_UP(3, "РОЗГІН"),
    RUNNING(4, "РУХ"),
    RAMP_DOWN(5, "ГАЛЬМУВАННЯ"),
    FAULT_LOCKOUT(6, "БЛОКУВАННЯ АВАРІЇ");

    companion object {
        fun fromCode(code: Int): CadaFsmState =
            entries.firstOrNull { it.code == code } ?: FAULT_LOCKOUT
    }
}

enum class CadaSurface(val code: Int, val labelUk: String) {
    UNKNOWN(0, "невідомо"),
    TILE(1, "плитка"),
    LAMINATE(2, "ламінат"),
    CARPET(3, "килим"),
    SLIP(4, "пробуксовка");

    companion object {
        fun fromCode(code: Int): CadaSurface =
            entries.firstOrNull { it.code == code } ?: UNKNOWN
    }
}

data class CadaCmdFrame(
    val seq: UInt,
    val clientMs: UInt,
    val action: CadaAction,
    val source: CadaSource = CadaSource.OPERATOR,
    val throttlePermille: Short = 0,
    val steerPermille: Short = 0,
    val camTiltDeg: Byte = 0,
    val flags: UByte = 0u,
    val reserved: UShort = 0u
) {
    fun encode(): ByteArray {
        val out = ByteArray(CadaProto.CMD_FRAME_SIZE)
        val buf = ByteBuffer.wrap(out).order(ByteOrder.LITTLE_ENDIAN)
        buf.putShort(CadaProto.MAGIC_CMD.toShort())
        buf.put(CadaProto.PROTO_VERSION.toByte())
        buf.put(CadaProto.MSG_CMD.toByte())
        buf.putInt(seq.toInt())
        buf.putInt(clientMs.toInt())
        buf.put(action.code.toByte())
        buf.put(source.code.toByte())
        buf.putShort(throttlePermille)
        buf.putShort(steerPermille)
        buf.put(camTiltDeg)
        buf.put(flags.toByte())
        buf.putShort(0) // reserved is canonically zeroed on wire
        val crc = CadaProto.crc16Ccitt(out, 0, CadaProto.CMD_FRAME_SIZE - 2)
        buf.putShort(crc.toShort())
        return out
    }

    companion object {
        fun decode(wire: ByteArray): CadaCmdFrame? {
            if (wire.size != CadaProto.CMD_FRAME_SIZE) return null
            val buf = ByteBuffer.wrap(wire).order(ByteOrder.LITTLE_ENDIAN)
            val magic = buf.short.toInt() and 0xFFFF
            val version = buf.get().toInt() and 0xFF
            val msgType = buf.get().toInt() and 0xFF
            if (magic != CadaProto.MAGIC_CMD ||
                version != CadaProto.PROTO_VERSION ||
                msgType != CadaProto.MSG_CMD
            ) {
                return null
            }
            val seq = buf.int.toUInt()
            val clientMs = buf.int.toUInt()
            val actCode = buf.get().toInt() and 0xFF
            val srcCode = buf.get().toInt() and 0xFF
            val thr = buf.short
            val steer = buf.short
            val tilt = buf.get()
            val flags = buf.get().toUByte()
            val reserved = buf.short.toUShort()
            val wireCrc = buf.short.toInt() and 0xFFFF
            val calcCrc = CadaProto.crc16Ccitt(wire, 0, CadaProto.CMD_FRAME_SIZE - 2)
            if (wireCrc != calcCrc) return null

            val action = CadaAction.fromCode(actCode) ?: return null
            val source = CadaSource.fromCode(srcCode) ?: return null
            return CadaCmdFrame(
                seq = seq,
                clientMs = clientMs,
                action = action,
                source = source,
                throttlePermille = thr,
                steerPermille = steer,
                camTiltDeg = tilt,
                flags = flags,
                reserved = reserved
            )
        }
    }
}

data class CadaTelemFrame(
    val seq: UInt,
    val uptimeMs: UInt,
    val echoClientMs: UInt,
    val fsmState: CadaFsmState,
    val activeSource: CadaSource,
    val faultFlags: UShort,
    val appliedThrottlePermille: Short,
    val appliedSteerPermille: Short,
    val vsysMv: UShort,
    val isysMa: Short,
    val rssiDbm: Byte,
    val surfaceClass: CadaSurface,
    val protoErrCount: UShort,
    val rangeFrontMm: UShort,
    val rangeRearMm: UShort,
    val wheelPulses: UInt,
    val tempDeciC: Short,
    val statusFlags: UShort,
    val reserved: UShort = 0u
) {
    fun encode(): ByteArray {
        val out = ByteArray(CadaProto.TELEM_FRAME_SIZE)
        val buf = ByteBuffer.wrap(out).order(ByteOrder.LITTLE_ENDIAN)
        buf.putShort(CadaProto.MAGIC_TELEM.toShort())
        buf.put(CadaProto.PROTO_VERSION.toByte())
        buf.put(CadaProto.MSG_TELEM.toByte())
        buf.putInt(seq.toInt())
        buf.putInt(uptimeMs.toInt())
        buf.putInt(echoClientMs.toInt())
        buf.put(fsmState.code.toByte())
        buf.put(activeSource.code.toByte())
        buf.putShort(faultFlags.toShort())
        buf.putShort(appliedThrottlePermille)
        buf.putShort(appliedSteerPermille)
        buf.putShort(vsysMv.toShort())
        buf.putShort(isysMa)
        buf.put(rssiDbm)
        buf.put(surfaceClass.code.toByte())
        buf.putShort(protoErrCount.toShort())
        buf.putShort(rangeFrontMm.toShort())
        buf.putShort(rangeRearMm.toShort())
        buf.putInt(wheelPulses.toInt())
        buf.putShort(tempDeciC)
        buf.putShort(statusFlags.toShort())
        buf.putShort(0) // reserved is canonically zeroed on wire
        val crc = CadaProto.crc16Ccitt(out, 0, CadaProto.TELEM_FRAME_SIZE - 2)
        buf.putShort(crc.toShort())
        return out
    }

    companion object {
        fun decode(wire: ByteArray, length: Int = wire.size): CadaTelemFrame? {
            if (length != CadaProto.TELEM_FRAME_SIZE || wire.size < length) return null
            val buf = ByteBuffer.wrap(wire, 0, length).order(ByteOrder.LITTLE_ENDIAN)
            val magic = buf.short.toInt() and 0xFFFF
            val version = buf.get().toInt() and 0xFF
            val msgType = buf.get().toInt() and 0xFF
            if (magic != CadaProto.MAGIC_TELEM ||
                version != CadaProto.PROTO_VERSION ||
                msgType != CadaProto.MSG_TELEM
            ) {
                return null
            }
            val seq = buf.int.toUInt()
            val uptimeMs = buf.int.toUInt()
            val echoClientMs = buf.int.toUInt()
            val stateCode = buf.get().toInt() and 0xFF
            val srcCode = buf.get().toInt() and 0xFF
            val faultFlags = buf.short.toUShort()
            val thr = buf.short
            val steer = buf.short
            val vsysMv = buf.short.toUShort()
            val isysMa = buf.short
            val rssiDbm = buf.get()
            val surfCode = buf.get().toInt() and 0xFF
            val protoErr = buf.short.toUShort()
            val rangeFront = buf.short.toUShort()
            val rangeRear = buf.short.toUShort()
            val pulses = buf.int.toUInt()
            val tempDeciC = buf.short
            val statusFlags = buf.short.toUShort()
            val reserved = buf.short.toUShort()
            val wireCrc = buf.short.toInt() and 0xFFFF
            val calcCrc = CadaProto.crc16Ccitt(wire, 0, CadaProto.TELEM_FRAME_SIZE - 2)
            if (wireCrc != calcCrc) return null

            if (stateCode > CadaFsmState.FAULT_LOCKOUT.code) return null
            val src = CadaSource.fromCode(srcCode) ?: return null
            return CadaTelemFrame(
                seq = seq,
                uptimeMs = uptimeMs,
                echoClientMs = echoClientMs,
                fsmState = CadaFsmState.fromCode(stateCode),
                activeSource = src,
                faultFlags = faultFlags,
                appliedThrottlePermille = thr,
                appliedSteerPermille = steer,
                vsysMv = vsysMv,
                isysMa = isysMa,
                rssiDbm = rssiDbm,
                surfaceClass = CadaSurface.fromCode(surfCode),
                protoErrCount = protoErr,
                rangeFrontMm = rangeFront,
                rangeRearMm = rangeRear,
                wheelPulses = pulses,
                tempDeciC = tempDeciC,
                statusFlags = statusFlags,
                reserved = reserved
            )
        }
    }
}
