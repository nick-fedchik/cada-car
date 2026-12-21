# Test Plan — зведений план тестування (ASPICE SWE.4–6, HWE.4, SYS.4–5)

> **Призначення Work Product:**  
> **Master Test Plan** об'єднує всі рівні правої гілки V-моделі ASPICE в єдину стратегію: що тестуємо, на якому стенді, якими приладами, які критерії входу/виходу та в якому конкретному документі лежать покрокові тест-кейси.

---

## 1. Рівні тестування (V-модель ASPICE)

**Таблиця 1. Рівні тестування проєкту за V-моделлю ASPICE**

| Рівень ASPICE | Об'єкт перевірки | Тестове середовище / прилади | Посилання на методику й тести | Поточний статус |
| :---: | :--- | :--- | :--- | :---: |
| **SWE.4** | Юніт-тести C11-модулів (`cada_proto.h`, `cada_fsm.c`, драйвери INA226/VL53L0X) | Хост Linux (`gcc 15.2.0`, `ctest`) | `tests/` (`proto_and_fsm`, `onboard_modules`) | **PASS (2/2)** |
| **SWE.5** | Інтеграція ПЗ: наземний клієнт + deadman + анти-replay | Хост Linux (`ctest`) | `tests/` (`client_and_deadman`) | **PASS (1/1)** |
| **HWE.2 / HWE.3** | Електрична й топологічна коректність 6 схем і плат | `kicad11-cli 11.0.0` | `make -C schematics verify` (0 ERC/DRC/unrouted/parity/off-grid vias) | **PASS (6/6)** |
| **HWE.4** | Автономна перевірка кожної спаяної плати до збирання стеків | Мультиметр, ЛБЖ / АКБ 3S Ni-MH, розімкнений JP1 | [`../pre-power-multimeter-checklist.md`](../pre-power-multimeter-checklist.md), [`../board-assembly-and-unit-testing.md`](../board-assembly-and-unit-testing.md) | **Заплановано (M3)** |
| **SYS.4** | Системна інтеграція: зібрані стеки, FTTI, шина I²C, ШІМ 20 кГц, переривання `INA_ALERT → GPIO34`, DoS/биті UDP | Зібране шасі (вивішені колеса), **Raspberry Pi Pico / Pico 2 + LogicTracer (3,3 В)**, `cada_ctl` | [`../system-integration-and-testing.md`](../system-integration-and-testing.md), CS-V-02/03 (`../cybersecurity/03-cybersecurity-concept-and-controls.md`) | **Заплановано (M4)** |
| **SYS.5** | Приймальні випробування авто на підлозі (Qualification) | Повністю зібраний CaDA Rover, пульт `cada_ctl` / Android | TC-01..TC-05 у [`../../ROADMAP.md`](../../ROADMAP.md) | **Заплановано (M5)** |

---

## 2. Критерії входу, зупинки та виходу (Entry / Suspension / Exit Criteria)

* **Критерій входу в HWE.4 (M3):** усі 6 плат пройшли `make -C schematics verify` без помилок; виконано передпускову прозвонку мультиметром на КЗ; джампер JP1 розімкнений до калібрування MT3608 на 5,00 В.
* **Критерій входу в SYS.4 (M4):** усі плати пройшли автономні стендові тести HWE.4; у `firmware/freertos/esp32_rover/main/rover_main.c` закрито Finding-01 (`WIFI_AUTH_WPA2_PSK`).
* **Критерій негайної зупинки (Suspension):** будь-яка аномалія живлення (+5V поза 4,90–5,10 В), нагрів MX1508/MT3608 або несанкціонований рух коліс при старті ESP32 негайно зупиняє тест до усунення дефекту (SUP.9).
* **Критерій виходу (Exit, M5):**
  1. 100 % проходження `ctest` (3/3) і `make -C schematics verify` (6/6).
  2. Інструментально зафіксовані в LogicTracer таймінги безпеки: `INA_ALERT → ШІМ = 0` ≤ 10 мс, `deadman` ≤ 300 мс, ШІМ = 20 кГц, I²C0 = 400 кГц без залипань SDA.
  3. 100 % проходження приймальних сценаріїв TC-01..TC-05 та перевірок кібербезпеки CS-V-01..03.

---

## 3. Політика регресійного тестування

* Будь-яка правка в `include/` або `core/` вимагає негайного прогону `ctest --test-dir build --output-on-failure`.
* Будь-яка правка в `schematics/generate_cada_kicad11.py` вимагає повного `make -C schematics verify`.
* Будь-яка зміна розпіновки або таймінгів у `firmware/freertos/esp32_rover` вимагає повторного контрольного заміру на вивішених колесах (SYS.4) перед ходовими заїздами.
