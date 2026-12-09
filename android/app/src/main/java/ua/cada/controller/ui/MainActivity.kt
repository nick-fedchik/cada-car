package ua.cada.controller.ui

import android.content.Context
import android.hardware.input.InputManager
import android.os.Bundle
import android.view.InputDevice
import android.view.KeyEvent
import android.view.MotionEvent
import androidx.activity.ComponentActivity
import androidx.activity.compose.setContent
import androidx.activity.viewModels
import androidx.compose.foundation.Canvas
import androidx.compose.foundation.Image
import androidx.compose.foundation.background
import androidx.compose.foundation.gestures.detectDragGestures
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.Spacer
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.height
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.size
import androidx.compose.foundation.layout.width
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.material3.AlertDialog
import androidx.compose.material3.Button
import androidx.compose.material3.ButtonDefaults
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.OutlinedButton
import androidx.compose.material3.OutlinedTextField
import androidx.compose.material3.Surface
import androidx.compose.material3.Text
import androidx.compose.material3.TextButton
import androidx.compose.material3.darkColorScheme
import androidx.compose.runtime.Composable
import androidx.compose.runtime.DisposableEffect
import androidx.compose.runtime.LaunchedEffect
import androidx.compose.runtime.collectAsState
import kotlinx.coroutines.delay
import kotlinx.coroutines.isActive
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.geometry.Offset
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.graphics.drawscope.Stroke
import androidx.compose.ui.input.pointer.pointerInput
import androidx.compose.ui.layout.ContentScale
import androidx.lifecycle.compose.LocalLifecycleOwner
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import androidx.lifecycle.Lifecycle
import androidx.lifecycle.LifecycleEventObserver
import ua.cada.controller.input.GamepadMapper
import ua.cada.controller.net.CadaLinkSnapshot
import ua.cada.controller.proto.CadaAction
import ua.cada.controller.proto.CadaFsmState
import ua.cada.controller.proto.CadaProto
import ua.cada.controller.video.MjpegVideoState
import kotlin.math.roundToInt

class MainActivity : ComponentActivity() {
    private val viewModel: CadaViewModel by viewModels()

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        setContent {
            MaterialTheme(colorScheme = darkColorScheme()) {
                val uiState by viewModel.uiState.collectAsState()
                val linkSnap by viewModel.linkSnapshot.collectAsState()
                val videoState by viewModel.videoState.collectAsState()
                val lifecycleOwner = LocalLifecycleOwner.current

                DisposableEffect(lifecycleOwner) {
                    val observer = LifecycleEventObserver { _, event ->
                        when (event) {
                            Lifecycle.Event.ON_START -> viewModel.connectSession()
                            Lifecycle.Event.ON_STOP -> viewModel.onForegroundPauseSafety()
                            else -> Unit
                        }
                    }
                    lifecycleOwner.lifecycle.addObserver(observer)
                    onDispose { lifecycleOwner.lifecycle.removeObserver(observer) }
                }

                /* Main-thread UI liveness pulse: if UI freezes > 250 ms, UDP client auto-zeros drive */
                LaunchedEffect(Unit) {
                    while (isActive) {
                        viewModel.notifyUiAlive()
                        delay(80L)
                    }
                }

                /* Immediate safety zeroing when Bluetooth / USB-OTG gamepad disconnects */
                DisposableEffect(Unit) {
                    val inputMgr = getSystemService(Context.INPUT_SERVICE) as InputManager
                    val listener = object : InputManager.InputDeviceListener {
                        override fun onInputDeviceAdded(deviceId: Int) = Unit
                        override fun onInputDeviceChanged(deviceId: Int) = Unit
                        override fun onInputDeviceRemoved(deviceId: Int) {
                            viewModel.onGamepadDisconnected()
                        }
                    }
                    inputMgr.registerInputDeviceListener(listener, null)
                    onDispose { inputMgr.unregisterInputDeviceListener(listener) }
                }

                CadaCockpitScreen(
                    uiState = uiState,
                    linkSnap = linkSnap,
                    videoState = videoState,
                    onDriveChange = viewModel::setDriveVector,
                    onAction = viewModel::triggerAction,
                    onToggleHeadlight = viewModel::toggleHeadlight,
                    onToggleGuard = viewModel::toggleGuardMode,
                    onSaveSettings = viewModel::updateSettings
                )
            }
        }
    }

    override fun onGenericMotionEvent(event: MotionEvent): Boolean {
        val isGamepad = (event.source and InputDevice.SOURCE_JOYSTICK) == InputDevice.SOURCE_JOYSTICK ||
            (event.source and InputDevice.SOURCE_GAMEPAD) == InputDevice.SOURCE_GAMEPAD
        if (isGamepad && event.action == MotionEvent.ACTION_MOVE) {
            viewModel.setGamepadName(event.device?.name ?: "HID Gamepad")
            val dz = viewModel.uiState.value.settings.deadzone
            val steer = GamepadMapper.applyDeadzonePermille(
                event.getAxisValue(MotionEvent.AXIS_X),
                dz
            )
            val thr = GamepadMapper.combineThrottleAxes(
                leftStickY = event.getAxisValue(MotionEvent.AXIS_Y),
                gasTrigger = event.getAxisValue(MotionEvent.AXIS_GAS),
                brakeTrigger = event.getAxisValue(MotionEvent.AXIS_BRAKE),
                deadzone = dz
            )
            viewModel.setDriveVector(thr, steer)
            return true
        }
        return super.onGenericMotionEvent(event)
    }

    override fun onKeyDown(keyCode: Int, event: KeyEvent): Boolean {
        val isGamepad = (event.source and InputDevice.SOURCE_GAMEPAD) == InputDevice.SOURCE_GAMEPAD ||
            (event.source and InputDevice.SOURCE_JOYSTICK) == InputDevice.SOURCE_JOYSTICK
        if (isGamepad && event.repeatCount == 0) {
            val mapped = GamepadMapper.mapKeyDownToAction(keyCode)
            if (mapped != null) {
                viewModel.setGamepadName(event.device?.name ?: "HID Gamepad")
                viewModel.triggerAction(mapped)
                return true
            }
        }
        return super.onKeyDown(keyCode, event)
    }
}

@Composable
private fun CadaCockpitScreen(
    uiState: DriveUiState,
    linkSnap: CadaLinkSnapshot,
    videoState: MjpegVideoState,
    onDriveChange: (Int, Int) -> Unit,
    onAction: (CadaAction) -> Unit,
    onToggleHeadlight: () -> Unit,
    onToggleGuard: () -> Unit,
    onSaveSettings: (ControllerSettings) -> Unit
) {
    var showSettings by remember { mutableStateOf(false) }
    val telem = linkSnap.lastTelem
    val fsmState = telem?.fsmState ?: CadaFsmState.DISARMED

    Surface(modifier = Modifier.fillMaxSize(), color = Color(0xFF0E1318)) {
        Box(modifier = Modifier.fillMaxSize()) {
            // Layer 1: Live ESP32-CAM MJPEG stream
            val frame = videoState.frame
            if (frame != null) {
                Image(
                    bitmap = frame,
                    contentDescription = "Потік камери ESP32-CAM",
                    contentScale = ContentScale.Fit,
                    modifier = Modifier.fillMaxSize()
                )
            } else {
                Box(
                    modifier = Modifier.fillMaxSize(),
                    contentAlignment = Alignment.Center
                ) {
                    Text(
                        text = "Очікування відеопотоку MJPEG (${uiState.settings.mjpegUrl})",
                        color = Color(0xFF7D8B99),
                        fontSize = 14.sp
                    )
                }
            }

            // Layer 2: Top Telemetry HUD Bar
            Column(
                modifier = Modifier
                    .fillMaxWidth()
                    .align(Alignment.TopCenter)
                    .background(Color(0xB80B1015))
                    .padding(horizontal = 14.dp, vertical = 8.dp)
            ) {
                Row(
                    modifier = Modifier.fillMaxWidth(),
                    verticalAlignment = Alignment.CenterVertically,
                    horizontalArrangement = Arrangement.SpaceBetween
                ) {
                    val stateColor = when (fsmState) {
                        CadaFsmState.RUNNING, CadaFsmState.RAMP_UP -> Color(0xFF1EA352)
                        CadaFsmState.ARMED, CadaFsmState.RAMP_DOWN -> Color(0xFFD68F18)
                        CadaFsmState.FAULT_LOCKOUT -> Color(0xFFD92626)
                        else -> Color(0xFF2D6CA2)
                    }
                    Box(
                        modifier = Modifier
                            .background(stateColor, RoundedCornerShape(6.dp))
                            .padding(horizontal = 10.dp, vertical = 4.dp)
                    ) {
                        Text(
                            text = fsmState.labelUk,
                            color = Color.White,
                            fontWeight = FontWeight.Bold,
                            fontSize = 13.sp
                        )
                    }

                    val vsysStr = telem?.let { String.format("%.2f В", it.vsysMv.toInt() / 1000.0) } ?: "-- В"
                    val isysStr = telem?.let { "${it.isysMa} мА" } ?: "-- мА"
                    val rssiStr = telem?.let { "${it.rssiDbm} дБм" } ?: "-- дБм"
                    val distStr = telem?.let { "${it.rangeFrontMm}/${it.rangeRearMm} мм" } ?: "--/-- мм"

                    Text(
                        text = "Зв'язок: ${if (linkSnap.connected) "ОК (${linkSnap.avgRttMs.roundToInt()} мс)" else "ВТРАЧЕНО"}  |  " +
                            "V_SYS: $vsysStr  |  I_SYS: $isysStr  |  RSSI: $rssiStr  |  П/З: $distStr",
                        color = Color(0xFFE6EDF3),
                        fontSize = 12.sp
                    )

                    OutlinedButton(onClick = { showSettings = true }) {
                        Text("Мережа", fontSize = 12.sp)
                    }
                }

                if (telem != null && telem.faultFlags.toInt() != 0) {
                    Spacer(modifier = Modifier.height(4.dp))
                    Text(
                        text = "АКТИВНЕ БЛОКУВАННЯ: ${CadaProto.formatFaultFlags(telem.faultFlags.toInt())} — потрібен явний СКИД АВАРІЇ -> УЗБРОЇТИ -> ПУСК",
                        color = Color(0xFFFF6B6B),
                        fontWeight = FontWeight.Bold,
                        fontSize = 12.sp
                    )
                }
            }

            // Layer 3: Left & Right Virtual Thumbsticks + Center Command Deck
            Row(
                modifier = Modifier
                    .fillMaxWidth()
                    .align(Alignment.BottomCenter)
                    .padding(horizontal = 18.dp, vertical = 14.dp),
                verticalAlignment = Alignment.Bottom,
                horizontalArrangement = Arrangement.SpaceBetween
            ) {
                VirtualAxisPad(
                    label = "ТЯГА ${(uiState.throttlePermille / 10)}%",
                    verticalOnly = true,
                    onValueChange = { norm ->
                        onDriveChange(
                            (norm * CadaProto.PWM_PERMILLE_MAX).roundToInt(),
                            uiState.steerPermille
                        )
                    }
                )

                Column(
                    horizontalAlignment = Alignment.CenterHorizontally,
                    modifier = Modifier
                        .weight(1f)
                        .padding(horizontal = 14.dp)
                ) {
                    Button(
                        onClick = { onAction(CadaAction.ESTOP) },
                        colors = ButtonDefaults.buttonColors(containerColor = Color(0xFFD61F1F)),
                        modifier = Modifier
                            .fillMaxWidth()
                            .height(52.dp)
                    ) {
                        Text(
                            text = "АВАРІЙНИЙ СТОП (ESTOP)",
                            fontWeight = FontWeight.ExtraBold,
                            fontSize = 15.sp,
                            color = Color.White
                        )
                    }

                    Spacer(modifier = Modifier.height(8.dp))

                    Row(horizontalArrangement = Arrangement.spacedBy(6.dp)) {
                        Button(onClick = { onAction(CadaAction.ARM) }) { Text("УЗБРОЇТИ", fontSize = 11.sp) }
                        Button(onClick = { onAction(CadaAction.START) }) { Text("ПУСК", fontSize = 11.sp) }
                        Button(onClick = { onAction(CadaAction.STOP) }) { Text("СТОП", fontSize = 11.sp) }
                    }

                    Spacer(modifier = Modifier.height(4.dp))

                    Row(horizontalArrangement = Arrangement.spacedBy(6.dp)) {
                        OutlinedButton(onClick = { onAction(CadaAction.DISARM) }) { Text("РОЗЗБРОЇТИ", fontSize = 11.sp) }
                        OutlinedButton(onClick = { onAction(CadaAction.CLEAR_FAULT) }) { Text("СКИД", fontSize = 11.sp) }
                    }

                    Spacer(modifier = Modifier.height(6.dp))

                    Row(
                        verticalAlignment = Alignment.CenterVertically,
                        horizontalArrangement = Arrangement.spacedBy(10.dp)
                    ) {
                        TextButton(onClick = onToggleHeadlight) {
                            Text(if (uiState.headlightOn) "Фара: УВІМК" else "Фара: ВИМК", fontSize = 11.sp)
                        }
                        TextButton(onClick = onToggleGuard) {
                            Text(if (uiState.guardModeOn) "Варта: УВІМК" else "Варта: ВИМК", fontSize = 11.sp)
                        }
                        Text(
                            text = uiState.gamepadName?.let { "Геймпад: $it" } ?: "Сенсорні стіки",
                            color = Color(0xFF9BA7B4),
                            fontSize = 11.sp
                        )
                    }
                }

                VirtualAxisPad(
                    label = "КЕРМО ${(uiState.steerPermille / 10)}%",
                    verticalOnly = false,
                    onValueChange = { norm ->
                        onDriveChange(
                            uiState.throttlePermille,
                            (norm * CadaProto.PWM_PERMILLE_MAX).roundToInt()
                        )
                    }
                )
            }
        }
    }

    if (showSettings) {
        SettingsDialog(
            initial = uiState.settings,
            onDismiss = { showSettings = false },
            onConfirm = {
                showSettings = false
                onSaveSettings(it)
            }
        )
    }
}

@Composable
private fun VirtualAxisPad(
    label: String,
    verticalOnly: Boolean,
    onValueChange: (Float) -> Unit
) {
    var knobOffset by remember { mutableStateOf(Offset.Zero) }

    Column(horizontalAlignment = Alignment.CenterHorizontally) {
        Text(text = label, color = Color(0xFFD0D7DE), fontSize = 12.sp, fontWeight = FontWeight.SemiBold)
        Spacer(modifier = Modifier.height(4.dp))
        Canvas(
            modifier = Modifier
                .size(136.dp)
                .pointerInput(verticalOnly) {
                    val radius = (minOf(size.width, size.height) / 2f).coerceAtLeast(1f)
                    detectDragGestures(
                        onDragEnd = {
                            knobOffset = Offset.Zero
                            onValueChange(0f)
                        },
                        onDragCancel = {
                            knobOffset = Offset.Zero
                            onValueChange(0f)
                        },
                        onDrag = { change, dragAmount ->
                            change.consume()
                            val nextX = if (verticalOnly) 0f else (knobOffset.x + dragAmount.x).coerceIn(-radius, radius)
                            val nextY = if (verticalOnly) (knobOffset.y + dragAmount.y).coerceIn(-radius, radius) else 0f
                            knobOffset = Offset(nextX, nextY)
                            val norm = if (verticalOnly) (-nextY / radius) else (nextX / radius)
                            onValueChange(norm.coerceIn(-1f, 1f))
                        }
                    )
                }
        ) {
            val center = Offset(size.width / 2f, size.height / 2f)
            val maxR = size.minDimension / 2f - 14.dp.toPx()
            drawCircle(
                color = Color(0x5516202A),
                radius = maxR + 10.dp.toPx(),
                center = center
            )
            drawCircle(
                color = Color(0x994A6B8A),
                radius = maxR + 10.dp.toPx(),
                center = center,
                style = Stroke(width = 2.dp.toPx())
            )
            drawCircle(
                color = Color(0xCC3B82F6),
                radius = 22.dp.toPx(),
                center = Offset(
                    x = center.x + (knobOffset.x / (size.minDimension / 2f)) * maxR,
                    y = center.y + (knobOffset.y / (size.minDimension / 2f)) * maxR
                )
            )
        }
    }
}

@Composable
private fun SettingsDialog(
    initial: ControllerSettings,
    onDismiss: () -> Unit,
    onConfirm: (ControllerSettings) -> Unit
) {
    var ip by remember { mutableStateOf(initial.roverIp) }
    var udpPort by remember { mutableStateOf(initial.udpPort.toString()) }
    var camPort by remember { mutableStateOf(initial.cameraPort.toString()) }

    AlertDialog(
        onDismissRequest = onDismiss,
        title = { Text("Параметри з'єднання з шасі CaDA") },
        text = {
            Column(verticalArrangement = Arrangement.spacedBy(8.dp)) {
                OutlinedTextField(
                    value = ip,
                    onValueChange = { ip = it.trim() },
                    label = { Text("IP-адреса ESP32 / симулятора") }
                )
                Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
                    OutlinedTextField(
                        value = udpPort,
                        onValueChange = { udpPort = it.filter(Char::isDigit) },
                        label = { Text("UDP порт") },
                        modifier = Modifier.width(130.dp)
                    )
                    OutlinedTextField(
                        value = camPort,
                        onValueChange = { camPort = it.filter(Char::isDigit) },
                        label = { Text("MJPEG порт") },
                        modifier = Modifier.width(130.dp)
                    )
                }
            }
        },
        confirmButton = {
            Button(
                onClick = {
                    onConfirm(
                        initial.copy(
                            roverIp = ip.ifBlank { "192.168.4.1" },
                            udpPort = udpPort.toIntOrNull() ?: CadaProto.DEFAULT_UDP_PORT,
                            cameraPort = camPort.toIntOrNull() ?: 81
                        )
                    )
                }
            ) {
                Text("Зберегти")
            }
        },
        dismissButton = {
            TextButton(onClick = onDismiss) {
                Text("Скасувати")
            }
        }
    )
}
