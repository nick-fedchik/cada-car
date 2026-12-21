# Реєстр архітектурних рішень проєкту

> **Призначення каталогу:** збереження обґрунтованих архітектурних рішень (англ. *Architecture Decision Records*, ADR) зі структурними схемами та діаграмами взаємодії вузлів платформи CaDA
> **Принцип ведення:** кожне суттєве інженерне рішення щодо живлення, шин даних, мов розробки, механізмів безпеки чи конвеєра машинного зору фіксується окремим записом із розглянутими альтернативами та наслідками

---

## Перелік чинних архітектурних рішень

| Номер | Назва рішення | Статус | Дата | Ключова сфера |
| :---: | :--- | :---: | :---: | :--- |
| [ADR-001](ADR-001-two-floor-power-and-bus-architecture.md) | Двостековий багатоповерховий конструктив живлення 3S Ni-MH, шина I²C на вісім адрес та безконтактна док-станція | Прийнято | 2026-12-07 (оновл. 2026-12-21) | Апаратна архітектура, живлення, шлейфи IDC |
| [ADR-002](ADR-002-compiled-c-kotlin-stack-and-udp-protocol.md) | Компільований програмний стек (C, C++, чистий Kotlin) без Python у контурі та бінарний протокол UDP | Прийнято | 2026-12-07 | Мови розробки, мережевий протокол |
| [ADR-003](ADR-003-sdl2-imgui-c2-and-ampere-video-pipeline.md) | Стаціонарна приладова панель на SDL2 + Dear ImGui + ImPlot та графічний конвеєр NVIDIA Ampere | Прийнято | 2026-12-07 | Робоче місце оператора C2, машинний зір |
| [ADR-004](ADR-004-esp32-dual-core-safety-fsm-and-watchdog.md) | Двоядерний розподіл задач на ESP32, скінченний автомат безпечної зупинки та сторожовий контур | Прийнято | 2026-12-07 | Бортова прошивка реального часу, безпека |
| [ADR-005](ADR-005-hybrid-edge-ai-and-safety-admission-gate.md) | Гібридна обробка сигналів, шлюз допуску команд і фізичні межі застосування нейромереж | Прийнято | 2026-12-07 | Аналіз даних датчиків, навігація, варта |

---

## Загальна структурна схема всієї системи

![Чотирирівнева апаратно-програмна схема платформи CaDA](img/cada-system-architecture.png)

*Рис. 1. Чотирирівнева апаратно-програмна схема платформи CaDA*

```mermaid
flowchart TB
    subgraph MOB["Мобільний термінал (Android 8+ / ChromeOS)"]
        S22["Samsung Galaxy S22<br/>Чистий Kotlin + Jetpack Compose"]
        GP_MOB["Геймпад Bluetooth або USB-C OTG<br/>GamePro MG680 чи Logitech F310"]
        GP_MOB --> S22
    end

    subgraph LAB["Стаціонарний вузол лабораторії (NVIDIA Ampere)"]
        C2["Приладова панель C2 та пульт cada_ctl<br/>C / C++: SDL2 + OpenGL 3 + Dear ImGui + ImPlot"]
        TRT["Відеоконвеєр GPU (SM 8.6 та SM 8.7)<br/>nvJPEG → TensorRT FP16 → CUDA-OpenGL Interop"]
        GP_LAB["Геймпад F310 або MG680"]
        GP_LAB --> C2
        TRT --> C2
    end

    WIFI(("Радіоканал Wi-Fi 2,4 ГГц<br/>Бінарний UDP 24/48 Б + CRC-16 + MJPEG"))
    S22 <--> WIFI
    C2 <--> WIFI
    WIFI --> TRT

    subgraph CAR["Двостековий бортовий конструктив шасі CaDA (M2,5 у Lego + шлейфи IDC)"]
        subgraph FL2["Основний стек 70 × 50 мм — Плата № 2: обчислення та датчики"]
            ESP["U6: ESP32-DOWD-V3 + джампер JP1<br/>Ядро 0: Wi-Fi | Ядро 1: Автомат безпеки C"]
            I2C["Шина I²C (400 кГц, 3,3 В)<br/>LSM6DS3, HW-127, VL53L0X № 2 (0x31), HDC1080, OLED"]
            WAKE["Дискретні та аналогові датчики<br/>SS41F (PCNT), RCWL-0516, SR-505, GY-MAX4466"]
            ESP <--> I2C
            WAKE --> ESP
        end

        subgraph FRT["Передній стек 60 × 40 мм — Плати F1 та F2: оптика (шлейфи XP2 + XF1)"]
            CAM["U16: ESP32-CAM + серво SG-90<br/>UART2 (330 Ом) + двожильне +5V_CAM (Ж12+Ж13)"]
            FSENS["Носові вузли I²C та світло<br/>VL53L0X № 1 (0x30), APDS-9960 (0x39), фари HL1/HL2"]
        end

        subgraph FL1["Основний стек 70 × 50 мм — Плата № 1: живлення, мости та док-станція"]
            BAT["Батарея 3S Ni-MH (3,6 В) + SA1 + XS1"]
            INA["U1: INA226 (0x41)<br/>Двонапрямний шунт + лінія INA_ALERT"]
            BST["2 × MT3608 (5,00 В) + 5 × 470 мкФ Low ESR"]
            DRV["2 × MX1508 («Солдер»)<br/>Тяга 260SC (паралельно) та кермо F130"]
            WPT["Індуктивний вхід XS2 + 1N5819 + R1"]
            BAT --> INA
            WPT --> INA
            INA --> BST
            INA --> DRV
        end

        BST -- "XP1: +5V_LOGIC" --> ESP
        BST -- "XP2 (Ж12+Ж13): +5V_CAM" --> CAM
        INA -- "XP1: I²C + INA_ALERT (≤ 10 мс)" --> ESP
        ESP -- "XP1: 4 × ШІМ 20 кГц" --> DRV
        ESP <-- "XP1 → XP2 → XF1: UART2, I²C, ШІМ" --> CAM
        ESP <--> FSENS
    end

    WIFI <--> ESP
    CAM -. "Потік MJPEG" .-> WIFI
```

---

## Пов'язані документи репозиторію

* [`../../VISION.md`](../../VISION.md) — цільове інженерне бачення платформи.
* [`../../ROADMAP.md`](../../ROADMAP.md) — дорожня карта проєкту та план випробувань першої фази.
* [`../software-and-c2-memo.md`](../software-and-c2-memo.md) — зведене програмне та архітектурне мемо.
* [`../protocol-and-cada-ctl.md`](../protocol-and-cada-ctl.md) — специфікація бінарного протоколу Wi-Fi UDP та консольного пульта `cada_ctl`.
* [`../hardware.md`](../hardware.md), [`../wiring-and-layout-poc.md`](../wiring-and-layout-poc.md) та [`../wiring-and-layout.md`](../wiring-and-layout.md) — апаратна специфікація, настільний стенд PoC-1 і чистові двосторонні монтажні схеми бортових стеків.
* [`../stock-chassis.md`](../stock-chassis.md) та [`../wireless-docking.md`](../wireless-docking.md) — початковий стан донорського шасі й інженерний розрахунок індуктивної підзарядки.
