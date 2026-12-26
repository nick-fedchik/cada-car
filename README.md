# Автономна система керування мобільним шасі CaDA

> **Автор проєкту:** Микола Федчик  
> **Об'єкт модернізації:** радіокероване автомобільне шасі CaDA (модель плати SY-C51001R-DL) без штатного пульта передавача  
> **Призначення репозиторію:** конструкторська документація, принципові електричні схеми та двосторонні макетні плати у KiCad 11 (`kicad11-cli` + `kipy`), бортове та клієнтське програмне забезпечення  
> **Інженерний підхід:** наскрізне проєктування DIY-ровера за адаптованими практиками ASPICE, ISO 26262 та ISO/SAE 21434

Коли до рук потрапляє справне механічне шасі іграшкового автомобіля CaDA 2,4 ГГц без рідного пульта, відтворювати закритий радіопротокол недоцільно. Натомість це шасі перетворюється на відкриту дослідницьку платформу на базі ESP32 з керуванням по Wi-Fi, лазерно-інерціальною навігацією та індуктивною підзарядкою.

---

## Стан реалізації проєкту

**Про що цей проєкт.** Ми будуємо керований і поступово автономний міні-ровер (масштаб 1:14, живлення 3,6 В) із розділеною силовою та обчислювальною електронікою на двоповерховому стеку макетних плат FR4. Паралельно репозиторій слугує живим прикладом системної автомобільної інженерії — від вимог і схем до аналізу безпеки та кібербезпеки.

**Що вже готово (віхи M0–M2):**
* **Апаратна частина на папері й у САПР:** обстежено штатне шасі CaDA, двигуни (260SC і F130) та геометрію рами; розроблено 6 нативних проєктів схем і двосторонніх плат у **KiCad 11** (чотириплатна бортова конфігурація BB1, BB2, FB1, FB2; 0 помилок ERC/DRC і 0 нерозведених кіл).
* **Програмний стек:** написано переносне ядро безпеки на C11 (`core/`), прошивку ESP32 на FreeRTOS із заділом під Zephyr RTOS (`firmware/`), консольний пульт `cada_ctl` і мобільний додаток для Android на Kotlin (`android/`). Хостові автотести проходять (`ctest` 3/3).
* **Перший живий тест (PoC-1):** на безпайковому настільному стенді з вивішеними колесами вже перевірено керування обома двигунами по Wi-Fi UDP, захист упорів керма та аварійну зупинку при обриві зв'язку.
* **Інженерна база:** оформлено вимоги, архітектурні рішення (ADR), управлінські плани, комплект Automotive Safety (ISO 26262, QM + навчальний ASIL A) і Cybersecurity (ISO/SAE 21434, CAL 1).

**Що далі (віхи M3–M5):** паяння та поплатне тестування обох стеків із перевіркою мультиметром, складання на шасі, замір затримок аварійного відсікання логічним аналізатором (Raspberry Pi Pico / Pico 2 + LogicTracer) і ходові заїзди на підлозі.

**Де читати подробиці:**
* ідея проєкту та плани розвитку — [`VISION.md`](VISION.md) і [`ROADMAP.md`](ROADMAP.md);
* управлінський порядок, інструменти та стратегія тестів — [`docs/plans/README.md`](docs/plans/README.md);
* схеми плат, розпіновка та інструкції збірки — [`docs/wiring-and-layout.md`](docs/wiring-and-layout.md) і [`docs/board-assembly-and-unit-testing.md`](docs/board-assembly-and-unit-testing.md);
* безпека й кібербезпека (включно з правилами електробезпеки) — [`docs/safety/README.md`](docs/safety/README.md), [`docs/pre-power-multimeter-checklist.md`](docs/pre-power-multimeter-checklist.md) і [`docs/cybersecurity/README.md`](docs/cybersecurity/README.md);
* збірка утиліт і пульта — [`tools/README.md`](tools/README.md) та [`docs/protocol-and-cada-ctl.md`](docs/protocol-and-cada-ctl.md).

---

## Структура вихідного коду

**Таблиця 1. Структура вихідного коду репозиторію**

| Каталог | Призначення |
| :--- | :--- |
| [`include/`](include/) та [`core/`](core/) | Спільне OS-free ядро C11 (протокол UDP, автомат безпеки, драйвери I²C, варта, докінг, INT8-класифікатор) — використовується в обох RTOS і на хості |
| [`firmware/common/`](firmware/common/) | Спільні для всіх ОС заголовки бортових прошивок (`board_pins.h`, `rover_runtime.h`, `cam_protocol.h`) |
| [`firmware/freertos/`](firmware/freertos/) | Поточні прошивки ESP-IDF / FreeRTOS (`esp32_rover/`, `esp32_cam/`) |
| [`firmware/zephyr/`](firmware/zephyr/) | Підготовлений каркас під майбутню міграцію на Zephyr RTOS (`esp32_rover/`, `esp32_cam/`) |
| [`client/`](client/) | POSIX UDP клієнтська бібліотека `libcada_client` (heartbeat 100 мс, буфери телеметрії, CSV) |
| [`tools/`](tools/) | Консольний пульт [`cada_ctl`](tools/README.md), програмний імітатор шасі `cada_sim` та скрипт навчання ваг `train_surface_int8.py` |
| [`android/`](android/) | Мобільний пульт керування мовою Kotlin (Jetpack Compose, Android 8.0+) |
| [`c2/`](c2/README.md) | Зарезервоване місце (плейсхолдер) для майбутньої графічної панелі оператора Linux після збирання заліза |
| [`tests/`](tests/) | Модульні та інтеграційні тести CTest + бінарні golden-вектори протоколу |
| [`cmake/`](cmake/) | Toolchain-файли крос-компіляції (`aarch64`, `armv7l`) |
| [`docs/`](docs/) та [`schematics/`](schematics/) | Інженерна документація та нативні проєкти схем і плат KiCad 11 |

---

## Структура документації та схем у репозиторії

* [`VISION.md`](VISION.md) — інженерне бачення, принципи безпеки та перелік ідей власника на майбутнє (Stakeholder Ideas).
* [`docs/requirements/README.md`](docs/requirements/README.md) — кодифіковані вимоги (`STK`, `SYS`, `SW`, `HW`) та матриця трасування.
* [`docs/system-architecture-spec.md`](docs/system-architecture-spec.md) — System Architecture Specification (System, HW і SW Spec по прийнятих і перевірених рішеннях).
* [`docs/adr/README.md`](docs/adr/README.md) — реєстр атомарних архітектурних рішень (`ADR-001..ADR-009`).
* [`ROADMAP.md`](ROADMAP.md) — актуальний поетапний план робіт і чеклист приймальних випробувань.
* [`docs/plans/README.md`](docs/plans/README.md) — управлінські та інженерні плани проєкту (ProjectPlan, EngineeringPlan із Tool Criteria Evaluation / TQR, Master TestPlan).
* [`docs/aspice-development-guide.md`](docs/aspice-development-guide.md) — прикладний гід із розробки за V-моделлю ASPICE на прикладі CaDA Rover (послідовність робіт, віхи M0..M5, плюси та мінуси).
* [`docs/safety/README.md`](docs/safety/README.md) — комплект Automotive Safety за ISO 26262 (tailored: QM + навчальний ASIL A, SafetyPlan, HARA, FSC/TSC, FMEA/FTA, DFAR, SW-SEooC, Safety Case та SAR).
* [`docs/cybersecurity/README.md`](docs/cybersecurity/README.md) — мінімальний комплект Automotive Cybersecurity за ISO/SAE 21434 (tailored CAL 1: CybersecurityPlan, Item & CIL, TARA, CSR, Verification Case та CAR).
* [`docs/protocol-and-cada-ctl.md`](docs/protocol-and-cada-ctl.md) — побайтова специфікація протоколу Wi-Fi UDP та довідник консольного пульта `cada_ctl`.
* [`docs/stock-chassis.md`](docs/stock-chassis.md) — інженерне обстеження штатної плати приймача SY-C51001R-DL (2,4 ГГц), розводки тумблера живлення SPDT і пускових струмів двигунів 260SC та F130.
* [`docs/hardware.md`](docs/hardware.md) — апаратна специфікація донорського шасі, двостекової механічної надбудови на стійках M2,5 і шлейфах IDC та розподілу адрес двопровідної послідовної шини обміну даними (англ. *Inter-Integrated Circuit*, I²C).
* [`docs/wiring-and-layout-poc.md`](docs/wiring-and-layout-poc.md) — перші настільні безпайкові випробування Proof of Concept (стенд PoC-1: перевірка керування двигунами 260SC і F130 командами по Wi-Fi UDP із контролем струму через INA226).
* [`docs/wiring-and-layout.md`](docs/wiring-and-layout.md) — принципові та двосторонні монтажні схеми плат FR4 70 × 50 мм і 60 × 40 мм, окремі таблиці розпіновки XP1/XF1/XP2 та всіх 30 виводів ESP32.
* [`docs/board-assembly-and-unit-testing.md`](docs/board-assembly-and-unit-testing.md) — інструкції по збірці та автономному поплатному тестуванню кожної плати окремо (ASPICE HWE.4).
* [`docs/pre-power-multimeter-checklist.md`](docs/pre-power-multimeter-checklist.md) — методика передпускової інструментальної перевірки мультиметром UNI-T UT136B+ (КЗ, підтяжки I²C, калібрування MT3608 5,00 В).
* [`docs/system-integration-and-testing.md`](docs/system-integration-and-testing.md) — збірка перевірених плат на шасі, інтеграційне тестування (ASPICE SYS.4) та системні приймальні випробування (ASPICE SYS.5).
* [`docs/esp32-cam-flashing-guideline.md`](docs/esp32-cam-flashing-guideline.md) — окрема інструкція первинного прошивання камери ESP32-CAM через FT232RL, підняття Wi-Fi мережі та оновлення OTA.
* [`docs/wireless-docking.md`](docs/wireless-docking.md) — проєктування безконтактної індуктивної док-станції, розрахунок баластного опору для збірки 3S Ni-MH і алгоритм паркування за струмом шунта INA226.
* [`docs/glossary.md`](docs/glossary.md) — словник технічних скорочень, англомовних абревіатур та літерних позиційних позначень на електричних схемах.
* [`schematics/`](schematics/) — нативні проєкти електричних схем і двосторонніх макетних плат для **KiCad 11** (`kicad11-cli` + headless Python IPC API `kipy`), проєктні бібліотеки [`schematics/libs/CadaCar.kicad_sym`](schematics/libs/CadaCar.kicad_sym) та [`schematics/libs/CadaCar.pretty/`](schematics/libs/CadaCar.pretty/) з витягнутими 3D-тілами (Extruded 3D Bodies), скрипти відтворюваної генерації [`schematics/build_cadacar_libs.py`](schematics/build_cadacar_libs.py), [`schematics/generate_cada_kicad11.py`](schematics/generate_cada_kicad11.py) та [`schematics/Makefile`](schematics/Makefile) (збірка, ERC/DRC/parity перевірка, експорт SVG/PDF/3D у `docs/kicad11/`, зниження версії до KiCad 10 та візуальний diff).

---

## Зовнішні першоджерела

* [Реєстраційна справа радіомодуля у базі FCC 2AAFASY-C51001](https://fccid.io/2AAFASY-C51001)
* [Експлуатаційний опис базової моделі CaDA C51001](https://www.cleancss.com/user-manuals/2AAFA/SY-C51001)

