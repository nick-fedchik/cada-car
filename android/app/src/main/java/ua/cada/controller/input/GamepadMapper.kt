package ua.cada.controller.input

import android.view.KeyEvent
import ua.cada.controller.proto.CadaAction
import ua.cada.controller.proto.CadaProto
import kotlin.math.abs
import kotlin.math.roundToInt

/**
 * Pure Kotlin gamepad axis & button mapper for Bluetooth HID (GamePro MG680)
 * and USB-OTG XInput/DirectInput controllers (Logitech F310).
 */
object GamepadMapper {

    fun applyDeadzonePermille(axisValue: Float, deadzone: Float = 0.12f): Int {
        val dz = deadzone.coerceIn(0.02f, 0.45f)
        val clamped = axisValue.coerceIn(-1f, 1f)
        val mag = abs(clamped)
        if (mag <= dz) return 0
        val scaled = (mag - dz) / (1f - dz)
        val signed = if (clamped < 0f) -scaled else scaled
        return (signed * CadaProto.PWM_PERMILLE_MAX.toFloat())
            .roundToInt()
            .coerceIn(-CadaProto.PWM_PERMILLE_MAX, CadaProto.PWM_PERMILLE_MAX)
    }

    fun combineThrottleAxes(
        leftStickY: Float,
        gasTrigger: Float = 0f,
        brakeTrigger: Float = 0f,
        deadzone: Float = 0.12f
    ): Int {
        val triggerNet = gasTrigger.coerceIn(0f, 1f) - brakeTrigger.coerceIn(0f, 1f)
        val raw = if (abs(triggerNet) > abs(leftStickY)) {
            triggerNet
        } else {
            -leftStickY // Android MotionEvent AXIS_Y is negative when pushed forward
        }
        return applyDeadzonePermille(raw, deadzone)
    }

    fun mapKeyDownToAction(keyCode: Int): CadaAction? = when (keyCode) {
        KeyEvent.KEYCODE_BUTTON_A -> CadaAction.START
        KeyEvent.KEYCODE_BUTTON_B -> CadaAction.ESTOP
        KeyEvent.KEYCODE_BUTTON_X -> CadaAction.STOP
        KeyEvent.KEYCODE_BUTTON_Y -> CadaAction.CLEAR_FAULT
        KeyEvent.KEYCODE_BUTTON_L1 -> CadaAction.DISARM
        KeyEvent.KEYCODE_BUTTON_R1 -> CadaAction.ARM
        else -> null
    }
}
