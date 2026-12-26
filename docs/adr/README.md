# Реєстр архітектурних рішень (ADR)

> **Принцип ведення:** кожен ADR є **атомарним** — один короткий документ фіксує рівно одне прийняте інженерне рішення, розглянуті альтернативи, наслідки та трасування до кодифікованих вимог ([`../requirements/README.md`](../requirements/README.md)). Перспективні ідеї поза активним обсягом не оформлюються як ADR — вони зберігаються у [`../../VISION.md`](../../VISION.md) (розділ Stakeholder Ideas).

## Чинні архітектурні рішення

**Таблиця 1. Реєстр чинних атомарних архітектурних рішень (ADR-001..ADR-010)**

| Код | Атомарне рішення | Статус | Трасування |
| :---: | :--- | :---: | :--- |
| [ADR-001](ADR-001-wifi-esp32-replaces-proprietary-2g4.md) | Заміна штатної плати 2,4 ГГц на контролер ESP32 із Wi-Fi | Прийнято (PoC-1) | STK-01, SYS-01, HW-01 |
| [ADR-002](ADR-002-retain-3s-nimh-with-mt3608-5v-rail.md) | Збереження батареї 3S Ni-MH (3,6 В) і живлення логіки через MT3608 (5,00 В) із джампером JP1 | Прийнято (PoC-1) | STK-02, SYS-02, HW-02, HW-04, HW-07 |
| [ADR-003](ADR-003-two-floor-fr4-m25-idc-mechanical-stack.md) | Двоярусний розбірний конструктив на платах FR4, стійках M2,5 та шлейфах IDC | Прийнято (KiCad 11) | STK-07, SYS-08, HW-03, HW-05, HW-08, HW-09 |
| [ADR-004](ADR-004-ina226-high-side-shunt-and-alert-cutoff.md) | Вимірювання струму на INA226 у розрив плюсової шини з апаратним перериванням ALE | Прийнято (PoC-1) | STK-02, STK-03, SYS-03, SW-05, HW-06 |
| [ADR-005](ADR-005-compiled-c11-kotlin-no-python-runtime.md) | Компільований програмний стек C11 + чистий Kotlin без Python у робочому контурі | Прийнято (`ctest`) | STK-05, STK-09, SYS-04, SW-01, SW-07..09 |
| [ADR-006](ADR-006-binary-udp-protocol-24-48-crc16.md) | Бінарний протокол Wi-Fi UDP (24 / 48 байтів) із CRC-16 та пульсом 100 мс | Прийнято (`ctest`) | STK-01, STK-09, SYS-04, SW-03, SW-07, SW-09 |
| [ADR-007](ADR-007-fail-closed-fsm-and-watchdog.md) | Автомат безпеки (Fail-Closed), захист керма F130 та сторожовий таймер 300 мс | Прийнято (PoC-1) | STK-03, SYS-05, SYS-06, SW-04..06 |
| [ADR-008](ADR-008-os-free-core-with-freertos-to-zephyr-layout.md) | OS-free ядро C11 і розділення прошивок на FreeRTOS та Zephyr RTOS | Прийнято (`ctest`) | STK-10, SYS-08, SW-01, SW-02, SW-10 |
| [ADR-009](ADR-009-kicad11-headless-kipy-cad-pipeline.md) | Нативний конвеєр проєктування схем і плат у KiCad 11 (`kipy` + `kicad11-cli`) | Прийнято (6/6 проєктів) | STK-08, SYS-10, HW-10 |
| [ADR-010](ADR-010-front-esp32c3-coprocessor-4pin-uart-bridge.md) | Двоповерховий носовий стек FB1 (радар) + FB2 (ESP32-CAM) та 5-жильний міст із енергозбереженням камери (v2.0) | Прийнято (SHR v2.0) | SHR-07, SHR-11, SHR-13, SHR-15, SYS-08, SYS-11..14, HW-13, SW-11 |

Повна зведена специфікація системи за цими рішеннями наведена у [`../system-architecture-spec.md`](../system-architecture-spec.md).
