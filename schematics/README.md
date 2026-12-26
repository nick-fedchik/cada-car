# Проєкти електричних схем і плат KiCad 11 (`schematics/`)

Цей каталог є **єдиним джерелом істини** для всіх електричних схем і двосторонніх макетних плат FR4 проєкту CaDA Rover (стек **KiCad 11**: `kicad11-cli` + headless Python IPC API `kipy`).

Оскільки GitHub не рендерить файли `.kicad_sch` та `.kicad_pcb` напряму у Markdown, команда `make verify` автоматично проганяє ERC, DRC та `--schematic-parity` і експортує готові векторні `.svg` та `.pdf` у каталог [`../docs/kicad11/`](../docs/kicad11/), на які посилається документація.

## 5 канонічних проєктів (1-в-1 відповідність із `docs/kicad11/` і документами)

**Таблиця 1. Канонічні проєкти KiCad 11 та їхнє призначення**

| Проєкт у `schematics/` та `docs/kicad11/` | Склад | Де використовується |
| :--- | :--- | :--- |
| **`stock-chassis/`** | Принципова схема штатної плати SY-C51001R-DL | [`docs/stock-chassis.md`](../docs/stock-chassis.md) |
| **`poc-bench/`** | Принципова схема настільного стенда PoC-1 (Wi-Fi тест моторів) | [`docs/wiring-and-layout-poc.md`](../docs/wiring-and-layout-poc.md) |
| **`bb1-power-drives/`** | BB1: схема + плата FR4 50 × 70 мм — кормовий 1-й ярус (живлення та привід) | [`docs/wiring-and-layout.md`](../docs/wiring-and-layout.md) |
| **`bb2-esp32-sensors/`** | BB2: схема + плата FR4 50 × 70 мм — кормовий 2-й ярус (ESP32, навігація, міст XP2) | [`docs/wiring-and-layout.md`](../docs/wiring-and-layout.md) |
| **`fb1-sensors/`** | FB1: схема + плата FR4 40 × 60 мм — носовий 1-й ярус (радар RCWL-0516, далекомір, фари) | [`docs/wiring-and-layout.md`](../docs/wiring-and-layout.md) |
| **`fb2-camera/`** | FB2: схема + плата FR4 40 × 60 мм — носовий 2-й ярус (ESP32-CAM) | [`docs/wiring-and-layout.md`](../docs/wiring-and-layout.md) |

Аркуш А4 кожної плати в PCB Editor має два види: ліворуч — фізична плата зверху, праворуч — дзеркальний вигляд знизу (креслення на `Dwgs.User`, `Cmts.User`, `Eco*.User`, `User.5..9`; не впливає на мідь і DRC). Нижні шари плати за замовчуванням вимкнені; той самий набір шарів — пресет «CaDA: вигляд зверху + знизу».

## Інструменти та команди збірки

- `libs/CadaCar.kicad_sym` та `libs/CadaCar.pretty/` — проєктні бібліотеки символів і посадкових місць FR4 2,54 мм (генеруються скриптом `build_cadacar_libs.py`).
- `generate_cada_kicad11.py` — відтворюваний headless-генератор усіх 5 проєктів через `kipy`.
- `export_views.py` — запуск ERC, DRC (`--schematic-parity --exit-code-violations`) та нормалізований експорт масштабованих SVG/PDF у `../docs/kicad11/`.

```bash
# Перегенерувати бібліотеки, усі 5 проєктів і перевірити ERC/DRC/parity
make -C schematics all

# Лише перевірка та переекспорт SVG/PDF у docs/kicad11/
make -C schematics verify

# За потреби: експорт копії, сумісної зі стабільним KiCad 10
make -C schematics downgrade-kicad10
```
