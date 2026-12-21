# Управлінські та інженерні плани проєкту (`docs/plans/`)

> Єдина точка входу до п'яти ключових планів проєкту CaDA Rover за підходами **ASPICE 4.0**, **ISO 26262** (tailored QM + ASIL A) та **ISO/SAE 21434** (tailored CAL 1).

**Таблиця 1. Зведений перелік управлінських та інженерних планів проєкту**

| План | Стандарт / процес | Що регламентує |
| :--- | :---: | :--- |
| [`ProjectPlan.md`](ProjectPlan.md) | ASPICE MAN.3, MAN.5, SUP.1/8/9/10 | Межі проєкту, віхи M0..M5, критерії виходу, проєктні ризики, управління конфігурацією, змінами й дефектами |
| [`EngineeringPlan.md`](EngineeringPlan.md) | ASPICE SWE/HWE, ISO 26262-8 (Clause 11) | Загальний порядок SW/HW-інженерії, стандарти кодування C11 і KiCad 11, **Tool Criteria Evaluation (TI/TD → TCL)** та **Tool Qualification Report (TQR)** |
| [`TestPlan.md`](TestPlan.md) | ASPICE SWE.4–6, HWE.4, SYS.4–5 | Зведена стратегія тестування (Master Test Plan): рівні V-моделі, стенди, мультиметр, Pico / Pico 2 + LogicTracer, критерії входу й виходу |
| [`../safety/SafetyPlan.md`](../safety/SafetyPlan.md) | ISO 26262-2 | Керуючий план функціональної безпеки (ролі I0/I1, tailoring, графік Safety Gates і SAR) |
| [`../cybersecurity/CybersecurityPlan.md`](../cybersecurity/CybersecurityPlan.md) | ISO/SAE 21434 (Clause 6) | Керуючий план кібербезпеки (CAL 1, секрети поза Git, SBOM, моніторинг вразливостей і CAR) |

---

**Пов'язані документи:** [`../../VISION.md`](../../VISION.md), [`../../ROADMAP.md`](../../ROADMAP.md), [`../aspice-development-guide.md`](../aspice-development-guide.md).
