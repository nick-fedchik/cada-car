# Automotive Cybersecurity — мінімальний комплект за ISO/SAE 21434 (tailored)

> **Автор проєкту:** Микола Федчик  
> **Об'єкт:** Wi-Fi контур керування, телеметрії та оновлення прошивки шасі CaDA Rover (ESP32-DOWD-V3 + пульти `cada_ctl` / Android)  
> **Призначений рівень забезпечення (CAL):** **CAL 1** *(мінімальний базовий рівень кібербезпеки для локальної домашньої платформи з бездротовим інтерфейсом Wi-Fi 2,4 ГГц)*  
> **Мета комплекту:** на живому прикладі нашого авто показати, для чого існує кожен базовий робочий продукт (Work Product) стандарту **ISO/SAE 21434:2021**, що в ньому міститься, і одразу застосувати ті захисні заходи, які реально мають сенс для нашого шасі.

---

## Чим ISO/SAE 21434 доповнює ISO 26262 та ASPICE

**Таблиця 1. Порівняння ролей ASPICE, ISO 26262 та ISO/SAE 21434 у проєкті**

| Стандарт | Від чого захищає / що впорядковує | Приклад у CaDA Rover |
| :--- | :--- | :--- |
| **ASPICE** | Якість процесу інженерії та трасованість | STK/SYS/SW/HW → KiCad 11 / C11 → `ctest` / LogicTracer |
| **ISO 26262 (Safety)** | Випадкові апаратні й системні відмови без злого наміру | Обрив Wi-Fi, заклинювання 260SC, перенапруга MT3608 → FAULT_LOCKOUT |
| **ISO/SAE 21434 (Cybersecurity)** | **Навмисні атаки** зловмисника через інтерфейси системи | Підключення до незахищеного Wi-Fi AP, підміна UDP-пакетів керування, несанкціонована заливка OTA, DoS-флуд |

На стику стандартів діє принцип **Safety-Cybersecurity Co-Engineering**: наприклад, успішна DoS-атака на Wi-Fi не повинна викликати небезпечний рух — наш контур безпеки (таймер втрати зв'язку 300 мс) переводить таку атаку в безпечний стан FAULT_LOCKOUT.

### Про терміни CAL та CIL

У самому стандарті ISO/SAE 21434 (Додаток E) рівень суворості інженерних заходів кібербезпеки називається **CAL** (*Cybersecurity Assurance Level*, рівні CAL 1–4 — аналог ASIL у ISO 26262). Абревіатура **CIL** (*Cybersecurity Interface / Implementation List*) широко використовується в OEM/Tier-1 практиці як зведений реєстр зовнішніх інтерфейсів, активів, контролюючих заходів і зон відповідальності (на основі CIA — *Cybersecurity Interface Agreement*, Clause 7). У цьому комплекті ми застосовуємо обидва поняття: призначаємо мінімальний **CAL 1** і ведемо практичний **CIL** для кожного інтерфейсу CaDA Rover.

---

## Мінімальний набір Work Products у `docs/cybersecurity/`

**Таблиця 2. Мінімальний набір робочих продуктів Automotive Cybersecurity**

| Файл | Work Products ISO/SAE 21434 | Для чого потрібен і що містить |
| :--- | :--- | :--- |
| [`CybersecurityPlan.md`](CybersecurityPlan.md) | **Cybersecurity Plan (Clause 6, WP-06-02)** | Керуючий план кібербезпеки: адаптація під CAL 1, ролі, графік по віхах, правила роботи із секретами та SBOM. |
| [`01-item-and-cil.md`](01-item-and-cil.md) | **Item Definition (WP-09-01)** + **CIL** *(Cybersecurity Interface & Implementation List)* | Описує межі системи, усі цифрові активи (ключі Wi-Fi, прошивка, UDP-канал), зовнішні інтерфейси атаки та розподіл відповідальності. |
| [`02-tara.md`](02-tara.md) | **TARA (Clause 15: WP-15-01..08)** | Систематичний аналіз загроз і ризиків: від активів і сценаріїв шкоди до шляхів атаки, оцінки складності, матриці ризику (1–5), рішень щодо ризику та цілей кібербезпеки CSG-01..04. |
| [`03-cybersecurity-concept-and-controls.md`](03-cybersecurity-concept-and-controls.md) | **Cybersecurity Concept (WP-09-03)** + **Verification & Cybersecurity Case (WP-10-02, WP-11-01)** | Конкретні технічні вимоги CSR-01..06, які реально застосовуються в репозиторії (примусовий WPA2-PSK без секретів у Git, захищений парсинг C11 і анти-replay, безпечний OTA у DISARMED, SBOM), і чеклист їхньої перевірки. |
| [`04-car-cybersecurity-assessment-report.md`](04-car-cybersecurity-assessment-report.md) | **CAR — Cybersecurity Assessment Report (WP-06-04)** | Незалежний підсумковий звіт оцінки кібербезпеки (вердикт Conditional на етапі M2, Finding-01 по `rover_main.c` та критерії релізу). |

---

**Пов'язані документи:** [`../safety/README.md`](../safety/README.md), [`../aspice-development-guide.md`](../aspice-development-guide.md), [`../protocol-and-cada-ctl.md`](../protocol-and-cada-ctl.md), [`../esp32-cam-flashing-guideline.md`](../esp32-cam-flashing-guideline.md).
