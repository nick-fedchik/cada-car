# Automotive Safety — інженерний комплект за ISO 26262 (tailored)

> **Автор проєкту:** Микола Федчик  
> **Об'єкт:** автономна кіберфізична платформа на базі шасі CaDA 3,6 В (ESP32-DOWD-V3 + 2 × MX1508 + INA226 + MT3608 + 3S Ni-MH)  
> **Призначений рівень безпеки:** **QM** (для базового руху та телеметрії) + **мінімальний навчальний ASIL A (tailored)** для контуру аварійного відсікання струму й безпечної зупинки (`Fail-Closed`).  
> **Важливе застереження:** CaDA Rover є домашньою дослідницькою платформою (маса ~0,6 кг, напруга 3,6 В), а не серійним дорожнім автомобілем і не підлягає формальній сертифікації ISO 26262. Методологія ISO 26262:2018 застосовується тут як компактний практичний інженерний каркас для системного аналізу небезпек, механізмів захисту й доказової верифікації.

---

## Чому обрано QM + мінімальний ASIL A (tailored)

За матрицею оцінки ризиків **HARA** (ISO 26262-3: тяжкість **S**, частота впливу **E**, керованість **C**):

* більшість подій руху легкого шасі на рівній підлозі кімнати мають тяжкість **S0** (без травм) або **S1** (легкий контакт) за доброї керованості **C1–C2**, що за таблицею ISO 26262 класифікується як **QM** (*Quality Management* — достатньо стандартної інженерної дисципліни ASPICE);
* найвищий клас ризиків (`S1 + E4 + C3`) — це **прихований електричний перегрів або коротке замикання** у приміщенні (заблокований двигун `260SC`/`F130`, наскрізний струм H-мосту), де оператор може не встигнути зреагувати до появи диму чи пошкодження вузлів. За таблицею 4 ISO 26262-3 це поєднання відповідає **ASIL B**.

Проєкт свідомо застосовує для цього контуру обсяг заходів ASIL A. Це відступ від стандарту, зумовлений навчальним масштабом платформи, тому відповідність ASIL B не заявляється.

Для цього вузького контуру ми застосовуємо цілі безпеки **SG-01..SG-04** та апаратно-програмні бар'єри з часом реакції **FTTI** (`≤ 10 мс` по струму, `≤ 300 мс` по втраті зв'язку). Відкриті пункти перелічено в SAR.

---

## Склад комплекту документів Automotive Safety (`docs/safety/`)

**Таблиця 1. Склад комплекту документів Automotive Safety за ISO 26262**

| Документ | Частина ISO 26262 | Зміст |
| :--- | :---: | :--- |
| [`SafetyPlan.md`](SafetyPlan.md) | Part 2 (Management) | Керуючий **Safety Plan** — ролі, адаптація (tailoring), графік робіт по віхах M0..M5 та підтверджувальні заходи |
| [`01-item-definition-and-hara.md`](01-item-definition-and-hara.md) | Part 3 (Concept Phase) | Визначення об'єкта (Item Definition), аналіз небезпек і ризиків **HARA** (H-01..H-06), цілі безпеки SG-01..SG-04 та безпечний стан (Safe State) |
| [`02-functional-and-technical-safety-concept.md`](02-functional-and-technical-safety-concept.md) | Part 3 & Part 4 | Функціональна (FSC, FSR-01..06) і технічна (TSC, TSR-01..08) концепції безпеки, розподіл механізмів на HW та SW, інтервали FTTI |
| [`03-safety-analysis-fmea-and-fta.md`](03-safety-analysis-fmea-and-fta.md) | Part 9 (Safety Analyses) | Аналіз видів і наслідків відмов **FMEA** для реальних вузлів CaDA Rover та якісне дерево відмов **FTA** |
| [`04-safety-verification-and-case.md`](04-safety-verification-and-case.md) | Part 2, 4, 5, 6 | План верифікації безпеки та **Safety Case** — трасування доказів до `ctest`, KiCad 11, мультиметра й логічного аналізатора Pico + LogicTracer |
| [`05-dfar-dependent-failure-analysis.md`](05-dfar-dependent-failure-analysis.md) | Part 9, Clause 7 | **DFAR** — аналіз залежних відмов (CCF/CF/FFI) для спільного живлення +5V, шини I²C0, Ядер 0/1 ESP32 та шлейфа XP1 |
| [`06-sw-seooc-cada-fsm.md`](06-sw-seooc-cada-fsm.md) | Part 10, Clause 9 | **SW-SEooC (SWEooC)** — специфікація повторно використовуваного ядра `core/cada_fsm.c` і припущення використання (AoU-01..07) |
| [`07-sar-safety-assessment-report.md`](07-sar-safety-assessment-report.md) | Part 2, Clause 6.4.12 | **SAR** — звіт незалежної оцінки функціональної безпеки (статус Conditional на етапі M2 та умови релізу M5) |

---

**Пов'язані документи:** [`../aspice-development-guide.md`](../aspice-development-guide.md), [`../cybersecurity/README.md`](../cybersecurity/README.md), [`../requirements/README.md`](../requirements/README.md), [`../system-architecture-spec.md`](../system-architecture-spec.md), [`../system-integration-and-testing.md`](../system-integration-and-testing.md).
