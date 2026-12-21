# 07. SAR — Safety Assessment Report (ISO 26262-2, Clause 6.4.12)

> **Призначення Work Product (ISO 26262-2, Clause 6.4.12 / WP-2-6.5.5):**  
> **SAR (Functional Safety Assessment Report)** — підсумковий висновок незалежної оцінки функціональної безпеки. Він відповідає на головне запитання перед випуском системи в експлуатацію: *«чи достатньо зібраних доказів у Safety Case, щоб вважати цілі безпеки SG-01..SG-04 досягнутими на заявленому рівні (QM / ASIL A tailored)?»*.  
> Стандарт передбачає три можливі вердикти: **Accepted** (допущено), **Conditional** (умовно допущено для поточного етапу з переліком відкритих пунктів), **Rejected** (повернуто на доопрацювання).

---

## 1. Ідентифікація оцінки

* **Об'єкт оцінки:** CaDA Rover (проєкт `cada-car`, гілка `main`).
* **Цільовий етап:** перехід між віхою **M2** (верифікація проєкту ПЗ і плат) та **M3** (фізична збірка плат, Фаза 2).
* **Охоплення:** HARA, FSC/TSC, FMEA/FTA, DFAR, SW-SEooC (`core/cada_fsm.c`), 6 проєктів KiCad 11, хост-тести `ctest`.
* **Рівень незалежності оцінки:** I1 (tailored для ASIL A: автоматизовані перевірки KiCad/ctest + незалежне рев'ю артефактів).

---

## 2. Матриця критеріїв оцінки (Assessment Checklist)

**Таблиця 1. Матриця критеріїв оцінки функціональної безпеки (SAR)**

| № | Критерій ISO 26262 | Доказ / артефакт | Статус (M2) | Коментар |
| :-: | :--- | :--- | :---: | :--- |
| 1 | Наявність Safety Plan та визначений tailoring | `docs/safety/SafetyPlan.md` | **PASS** | Чітко зафіксовано QM + навчальний ASIL A та ворота M0..M5 |
| 2 | Повнота Item Definition, HARA та цілей безпеки SG-01..04 | `docs/safety/01-item-definition-and-hara.md` | **PASS** | Покрито рух, перевантаження струмом, перенапругу MT3608 і втрату зв'язку |
| 3 | Узгодженість FSC/TSC і розподіл на HW/SW | `docs/safety/02-functional-and-technical-safety-concept.md` | **PASS** | Усі SG мають трасування до FSR/TSR і числових FTTI |
| 4 | Виконання аналізів безпеки (FMEA, FTA, DFAR) | `03-safety-analysis-fmea-and-fta.md`, `05-dfar-dependent-failure-analysis.md` | **PASS** | Спільні ресурси (+5V, I²C0, ESP32, XP1) мають незалежні бар'єри |
| 5 | Верифікація схем і плат (HWE.2/HWE.3) | `make -C schematics verify` | **PASS** | 0 ERC, 0 DRC, 0 unrouted, 0 parity, 0 off-grid vias на всіх 6 платах |
| 6 | Верифікація ПЗ та SW-SEooC (SWE.4/SWE.5) | `ctest` (3/3 PASS), `06-sw-seooc-cada-fsm.md` | **PASS** | C11 `-Werror`, 0 `malloc`, підтверджені AoU-01..05, AoU-07 |
| 7 | Стендові вимірювання плат і калібрування MT3608 (HWE.4) | `pre-power-multimeter-checklist.md`, `board-assembly-and-unit-testing.md` | **OPEN (M3)** | Заплановано на Фазу 2 після пайки Плати № 1 і № 2 |
| 8 | Інструментальне підтвердження FTTI на зібраному шасі (SYS.4/SYS.5) | `system-integration-and-testing.md` (Pico + LogicTracer), TC-01..TC-05 | **OPEN (M4–M5)** | Підтвердити `INA_ALERT → GPIO34` ≤ 10 мс і deadman ≤ 300 мс на реальному залізі |

---

## 3. Підсумковий вердикт (Pre-Release M2)

**Вердикт:** **CONDITIONAL (умовно схвалено для початку фізичної збірки плат Фази 2).**

* Проєктна документація, схеми KiCad 11 і базовий код безпеки `core/cada_fsm.c` готові до монтажу й безпайкових/стендових випробувань.
* **Умови переведення вердикту в ACCEPTED (віха M5):**
  1. Пройти передпускову перевірку мультиметром та відкалібрувати MT3608 на 5,00 В із розімкненим джампером JP1 (критерій № 7).
  2. Зафіксувати логічним аналізатором (Pico / Pico 2 + LogicTracer) фактичний час реакції `INA_ALERT → ШІМ = 0` (≤ 10 мс) і таймера deadman (≤ 300 мс) та закрити заїзди TC-01..TC-05 (критерій № 8).
  3. Закрити AoU-06 (`WIFI_AUTH_WPA2_PSK` у `rover_main.c`) відповідно до CAR (`../cybersecurity/04-car-cybersecurity-assessment-report.md`).
