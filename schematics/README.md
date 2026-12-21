# Проєкти електричних схем і плат KiCad 11 (`schematics/`)

Цей каталог є **єдиним джерелом істини** для всіх електричних схем і двосторонніх макетних плат FR4 проєкту CaDA Rover (стек **KiCad 11**: `kicad11-cli` + headless Python IPC API `kipy`).

Оскільки GitHub не рендерить файли `.kicad_sch` та `.kicad_pcb` напряму у Markdown, команда `make verify` автоматично проганяє ERC, DRC та `--schematic-parity` і експортує готові векторні `.svg` та `.pdf` у каталог [`../docs/kicad11/`](../docs/kicad11/), на які посилається документація.

## 6 канонічних проєктів (1-в-1 відповідність із `docs/kicad11/` і документами)

**Таблиця 1. Шість канонічних проєктів KiCad 11 та їхнє призначення**

| Проєкт у `schematics/` та `docs/kicad11/` | Склад | Де використовується |
| :--- | :--- | :--- |
| **`stock-chassis/`** | Принципова схема штатної плати SY-C51001R-DL | [`docs/stock-chassis.md`](../docs/stock-chassis.md) |
| **`poc-bench/`** | Принципова схема настільного стенда PoC-1 (Wi-Fi тест моторів) | [`docs/wiring-and-layout-poc.md`](../docs/wiring-and-layout-poc.md) |
| **`floor2-esp32-sensors/`** | Схема + плата FR4 70 × 50 мм — Верхній ярус основного стека (Плата № 2) | [`docs/wiring-and-layout.md`](../docs/wiring-and-layout.md) |
| **`floor1-power-drives/`** | Схема + плата FR4 70 × 50 мм — Нижній силовий ярус (Плата № 1) | [`docs/wiring-and-layout.md`](../docs/wiring-and-layout.md) |
| **`front-f2-camera/`** | Схема + плата FR4 60 × 40 мм — Верхній оптичний ярус (Плата F2) | [`docs/wiring-and-layout.md`](../docs/wiring-and-layout.md) |
| **`front-f1-sensors/`** | Схема + плата FR4 60 × 40 мм — Нижній сенсорний ярус (Плата F1) | [`docs/wiring-and-layout.md`](../docs/wiring-and-layout.md) |

## Інструменти та команди збірки

- `libs/CadaCar.kicad_sym` та `libs/CadaCar.pretty/` — проєктні бібліотеки символів і посадкових місць FR4 2,54 мм (генеруються скриптом `build_cadacar_libs.py`).
- `generate_cada_kicad11.py` — відтворюваний headless-генератор усіх 6 проєктів через `kipy`.
- `export_views.py` — запуск ERC, DRC (`--schematic-parity --exit-code-violations`) та нормалізований експорт масштабованих SVG/PDF у `../docs/kicad11/`.

```bash
# Перегенерувати бібліотеки, усі 6 проєктів і перевірити ERC/DRC/parity
make -C schematics all

# Лише перевірка та переекспорт SVG/PDF у docs/kicad11/
make -C schematics verify

# За потреби: експорт копії, сумісної зі стабільним KiCad 10
make -C schematics downgrade-kicad10
```
