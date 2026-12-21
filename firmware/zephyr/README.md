# Прошивки CaDA Rover на базі Zephyr RTOS (підготовлена архітектура міграції)

Цей каталог виділено для наступного етапу розвитку прошивок ровера — перенесення бортового шару з **ESP-IDF / FreeRTOS** (`firmware/freertos/`) на **Zephyr RTOS** (`west` + Kconfig + Devicetree).

## Архітектурний принцип спільного ядра

Вся бізнес-логіка безпеки, протокол UDP, драйвери датчиків I²C, варта, класифікатор поверхні та паркування на док-станцію написані чистим C11 без жодної прив'язки до ОС і зберігаються у спільних каталогах:

- `include/` — бінарний протокол (`cada_proto.h`) та публічні заголовки модулів;
- `core/` — реалізація автомата безпеки (`cada_fsm.c`), драйверів I²C (`cada_i2c_drivers.c`), тихої варти (`cada_guard.c`), паркування (`cada_docking.c`) і класифікатора (`cada_surface_ml.c`);
- `firmware/common/` — спільні заголовки апаратної розпіновки (`board_pins.h`), стану виконання (`rover_runtime.h`) та протоколу UART2 до камери (`cam_protocol.h`).

Тому каталоги `firmware/freertos/` та `firmware/zephyr/` містять **лише тонкий OS-залежний адаптер** (планувальник потоків, Devicetree / периферія, мережеві сокети й сторожовий таймер).

## Карта відповідності підсистем FreeRTOS → Zephyr

**Таблиця 1. Карта відповідності підсистем FreeRTOS та Zephyr RTOS**

| Підсистема ровера | Поточна реалізація (`firmware/freertos/`) | Цільовий API (`firmware/zephyr/`) |
| :--- | :--- | :--- |
| Цикл безпеки 200 Гц (5 мс) | `xTaskCreatePinnedToCore(..., 1)` + `vTaskDelayUntil` | `K_THREAD_DEFINE` + `k_timer` / `k_sleep(K_MSEC(5))` |
| Сторожовий таймер (300 мс) | ESP-IDF TWDT (`esp_task_wdt_*`) | Zephyr Watchdog API (`wdt_install_timeout` + `wdt_feed`) |
| ШІМ 20 кГц 10 біт (MX1508) | ESP-IDF LEDC (`driver/ledc.h`) | Zephyr PWM API (`pwm_set_dt`, вузол `ledc0` у Devicetree) |
| Сервопривід SG-90 (50 Гц) | ESP-IDF LEDC | Zephyr PWM API (`pwm_set_pulse_dt`) |
| Переривання INA226 ALE (GPIO34) | `gpio_isr_handler_add` (`IRAM_ATTR`) | `gpio_add_callback` (`GPIO_INT_EDGE_FALLING`) |
| Шина I²C 400 кГц (GPIO21/22) | `driver/i2c_master.h` | Zephyr I2C API (`i2c_write_read_dt`, вузол `i2c0`) |
| Тахометр SS41F (GPIO39) | ESP-IDF PCNT | Zephyr Sensor / QDEC або GPIO edge counter |
| Wi-Fi AP + UDP :4210 | `esp_wifi` + lwIP BSD sockets | Zephyr Wi-Fi management (`net_mgmt`) + `zsock_*` |
| UART2 до ESP32-CAM (GPIO16/17) | `driver/uart.h` | Zephyr UART API (`uart_irq_callback_set`, `uart2`) |

## Склад каталогу

- `esp32_rover/` — каркас ходової прошивки для ESP32-DOWD-V3 (`CMakeLists.txt`, `prj.conf`, `boards/esp32_devkitc_wroom.overlay`, `src/main.c`);
- `esp32_cam/` — каркас оптичної прошивки для ESP32-CAM (`CMakeLists.txt`, `prj.conf`, `src/main.c`).

## Планова збірка через `west`

```bash
west build -b esp32_devkitc/esp32/procpu firmware/zephyr/esp32_rover
west flash
```
