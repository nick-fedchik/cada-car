# Вимоги проєкту CaDA Rover

Цей каталог містить кодифіковані вимоги чотирьох рівнів, побудовані зверху вниз без зайвої формальності. До активного обсягу входять лише реальні вимоги власника та прийняті інженерні рішення; перспективні задуми винесено окремо у розділ Stakeholder Ideas файлу [`VISION.md`](../../VISION.md).

## Ієрархія та правила кодифікації

| Префікс | Рівень вимог | Документ | З чим трасується |
| :---: | :--- | :--- | :--- |
| **STK-xx** | Стейкхолдерські вимоги (власника) | [`stakeholder-requirements.md`](stakeholder-requirements.md) | Мета проєкту (`VISION.md`) |
| **SYS-xx** | Системні вимоги | [`system-requirements.md`](system-requirements.md) | `STK-xx` → `SW-xx` / `HW-xx` |
| **SW-xx** | Софтверні вимоги | [`software-requirements.md`](software-requirements.md) | `SYS-xx` → код, ADR, `ctest` / Gradle |
| **HW-xx** | Хардверні вимоги | [`hardware-requirements.md`](hardware-requirements.md) | `SYS-xx` → KiCad 11, ADR, мультиметр |

## Наскрізна матриця трасування

| Стейкхолдер | Системні | Софтверні | Хардверні | Архітектурні рішення (ADR) |
| :--- | :--- | :--- | :--- | :--- |
| **STK-01** Відновлення керування по Wi-Fi | SYS-01, SYS-04 | SW-01, SW-03, SW-06, SW-07, SW-08, SW-09 | HW-01, HW-05, HW-09 | ADR-001, ADR-006 |
| **STK-02** Безпечне живлення 3S Ni-MH | SYS-02, SYS-03 | SW-04, SW-05 | HW-01, HW-02, HW-04, HW-06, HW-07 | ADR-002, ADR-004 |
| **STK-03** Безпечна зупинка в приміщенні | SYS-03, SYS-05, SYS-06 | SW-04, SW-05, SW-06 | HW-05, HW-06 | ADR-004, ADR-007 |
| **STK-04** Безпека для домашніх тварин | SYS-07 | — | HW-01 | — |
| **STK-05** Без Python у робочому контурі | SYS-04, SYS-08 | SW-01, SW-02, SW-03, SW-07, SW-08, SW-09, SW-10 | — | ADR-005, ADR-006 |
| **STK-06** Настільний PoC перед паянням | SYS-09 | SW-08, SW-10 | HW-04, HW-07 | — |
| **STK-07** Двоярусний розбірний конструктив | SYS-02, SYS-08 | SW-01, SW-02, SW-10 | HW-03, HW-05, HW-08, HW-09 | ADR-003 |
| **STK-08** Проєктування в KiCad 11 | SYS-10 | — | HW-10 | ADR-009 |
| **STK-09** Пульти Linux та Android | SYS-04 | SW-01, SW-03, SW-07, SW-08, SW-09 | — | ADR-005, ADR-006 |
| **STK-10** Міграція FreeRTOS → Zephyr | SYS-08 | SW-01, SW-02, SW-10 | — | ADR-008 |

Повну технічну специфікацію прийнятих і перевірених рішень наведено у [`../system-architecture-spec.md`](../system-architecture-spec.md).
