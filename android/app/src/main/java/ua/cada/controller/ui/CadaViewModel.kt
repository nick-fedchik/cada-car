package ua.cada.controller.ui

import androidx.lifecycle.ViewModel
import androidx.lifecycle.viewModelScope
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.asStateFlow
import kotlinx.coroutines.launch
import ua.cada.controller.net.CadaLinkSnapshot
import ua.cada.controller.net.CadaUdpClient
import ua.cada.controller.proto.CadaAction
import ua.cada.controller.proto.CadaProto
import ua.cada.controller.video.MjpegStreamReader
import ua.cada.controller.video.MjpegVideoState

data class ControllerSettings(
    val roverIp: String = "192.168.4.1",
    val udpPort: Int = CadaProto.DEFAULT_UDP_PORT,
    val cameraPort: Int = 81,
    val cameraPath: String = "/stream",
    val deadzone: Float = 0.12f
) {
    val mjpegUrl: String
        get() = "http://$roverIp:$cameraPort$cameraPath"
}

data class DriveUiState(
    val settings: ControllerSettings = ControllerSettings(),
    val throttlePermille: Int = 0,
    val steerPermille: Int = 0,
    val camTiltDeg: Int = 0,
    val headlightOn: Boolean = false,
    val guardModeOn: Boolean = false,
    val gamepadName: String? = null
)

class CadaViewModel : ViewModel() {
    private val udpClient = CadaUdpClient()
    private val mjpegReader = MjpegStreamReader()

    private val _uiState = MutableStateFlow(DriveUiState())
    val uiState: StateFlow<DriveUiState> = _uiState.asStateFlow()

    val linkSnapshot: StateFlow<CadaLinkSnapshot> = udpClient.snapshot
    val videoState: StateFlow<MjpegVideoState> = mjpegReader.state

    fun connectSession() {
        val cfg = _uiState.value.settings
        viewModelScope.launch {
            udpClient.start(cfg.roverIp, cfg.udpPort)
            mjpegReader.start(cfg.mjpegUrl)
        }
    }

    fun onForegroundPauseSafety() {
        _uiState.value = _uiState.value.copy(throttlePermille = 0, steerPermille = 0)
        udpClient.disarmAndStopImmediate()
        mjpegReader.stopImmediate()
    }

    fun notifyUiAlive() {
        udpClient.notifyUiAlive()
    }

    fun onGamepadDisconnected() {
        val cur = _uiState.value
        _uiState.value = cur.copy(throttlePermille = 0, steerPermille = 0, gamepadName = null)
        pushDriveState(0, 0, cur.camTiltDeg, cur.headlightOn, cur.guardModeOn)
    }

    fun updateSettings(newSettings: ControllerSettings) {
        _uiState.value = _uiState.value.copy(settings = newSettings)
        connectSession()
    }

    fun setGamepadName(name: String?) {
        _uiState.value = _uiState.value.copy(gamepadName = name)
    }

    fun setDriveVector(throttlePermille: Int, steerPermille: Int) {
        val t = throttlePermille.coerceIn(-CadaProto.PWM_PERMILLE_MAX, CadaProto.PWM_PERMILLE_MAX)
        val s = steerPermille.coerceIn(-CadaProto.PWM_PERMILLE_MAX, CadaProto.PWM_PERMILLE_MAX)
        val cur = _uiState.value
        _uiState.value = cur.copy(throttlePermille = t, steerPermille = s)
        pushDriveState(t, s, cur.camTiltDeg, cur.headlightOn, cur.guardModeOn)
    }

    fun toggleHeadlight() {
        val cur = _uiState.value
        val next = !cur.headlightOn
        _uiState.value = cur.copy(headlightOn = next)
        pushDriveState(cur.throttlePermille, cur.steerPermille, cur.camTiltDeg, next, cur.guardModeOn)
    }

    fun toggleGuardMode() {
        val cur = _uiState.value
        val next = !cur.guardModeOn
        _uiState.value = cur.copy(guardModeOn = next)
        pushDriveState(cur.throttlePermille, cur.steerPermille, cur.camTiltDeg, cur.headlightOn, next)
    }

    fun triggerAction(action: CadaAction) {
        if (action == CadaAction.STOP || action == CadaAction.ESTOP || action == CadaAction.DISARM) {
            _uiState.value = _uiState.value.copy(throttlePermille = 0, steerPermille = 0)
        }
        val cur = _uiState.value
        viewModelScope.launch {
            udpClient.sendAction(action, cur.throttlePermille, cur.steerPermille)
        }
    }

    private fun pushDriveState(
        thr: Int,
        steer: Int,
        tilt: Int,
        headlight: Boolean,
        guard: Boolean
    ) {
        var flags = 0
        if (headlight) flags = flags or CadaProto.CMD_FLAG_HEADLIGHT
        if (guard) flags = flags or CadaProto.CMD_FLAG_GUARD
        udpClient.setDrive(thr, steer, tilt, flags.toUByte())
    }

    override fun onCleared() {
        udpClient.disarmAndStopImmediate()
        mjpegReader.stopImmediate()
        super.onCleared()
    }
}
