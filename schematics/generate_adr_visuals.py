#!/usr/bin/env python3
"""Генератор архітектурних блок-схем PNG (240 DPI) для каталогу docs/adr/img/ проєкту CaDA Car."""

from pathlib import Path
import matplotlib.pyplot as plt
import matplotlib.patches as patches

plt.rcParams["font.sans-serif"] = ["DejaVu Sans"]
plt.rcParams["axes.unicode_minus"] = False

REPO_DIR = Path(__file__).resolve().parents[1]
OUT_DIR = REPO_DIR / "docs" / "adr" / "img"


def draw_card(ax, x, y, w, h, title, body_lines, header_bg, border_color, body_bg="#FFFFFF", title_fs=9.1, body_fs=7.6):
    card = patches.FancyBboxPatch(
        (x, y), w, h,
        boxstyle="round,pad=0.0,rounding_size=0.18",
        linewidth=1.6, edgecolor=border_color, facecolor=body_bg, zorder=2
    )
    ax.add_patch(card)

    hh = 0.64
    header = patches.FancyBboxPatch(
        (x, y + h - hh), w, hh,
        boxstyle="round,pad=0.0,rounding_size=0.18",
        linewidth=1.2, edgecolor=border_color, facecolor=header_bg, zorder=3
    )
    ax.add_patch(header)

    ax.text(
        x + w / 2.0, y + h - hh / 2.0, title,
        ha="center", va="center", fontsize=title_fs, fontweight="bold", color="#FFFFFF", zorder=4
    )

    body_text = "\n".join(body_lines)
    ax.text(
        x + 0.26, y + h - hh - 0.22, body_text,
        ha="left", va="top", fontsize=body_fs, color="#1E293B", linespacing=1.40, zorder=4
    )


def arrow(ax, x1, y1, x2, y2, label="", color="#334155", style="-|>", lw=1.7, lx=0.0, ly=0.28, fs=7.4):
    ax.annotate(
        "", xy=(x2, y2), xytext=(x1, y1),
        arrowprops=dict(arrowstyle=style, color=color, lw=lw, shrinkA=3, shrinkB=3),
        zorder=5
    )
    if label:
        mx, my = (x1 + x2) / 2.0 + lx, (y1 + y2) / 2.0 + ly
        ax.text(
            mx, my, label, ha="center", va="center", fontsize=fs, fontweight="bold", color=color,
            bbox=dict(boxstyle="round,pad=0.20", facecolor="#FFFFFF", edgecolor=color, lw=0.9),
            zorder=6
        )


def generate_system_architecture():
    fig, ax = plt.subplots(figsize=(21.0, 11.4), dpi=240)
    ax.set_xlim(0, 23.2)
    ax.set_ylim(0, 11.6)
    ax.axis("off")
    fig.patch.set_facecolor("#F8FAFC")

    ax.text(
        11.6, 11.10,
        "Чотирирівнева апаратно-програмна схема платформи CaDA (ADR-001 .. ADR-003)",
        ha="center", va="center", fontsize=14.0, fontweight="bold", color="#0F172A"
    )

    # Ліва колонка: x = 0.4 .. 9.5 (ширина 9.1)
    draw_card(
        ax, 0.4, 7.25, 9.1, 3.35,
        "Рівень 3: Стаціонарна станція C2 та вузол Jetson",
        [
            "• Машини: AORUS-5-SE (RTX 3070, SM 8.6, Ubuntu 26 Wayland)",
            "  та Jetson AGX Orin J501 (SM 8.7, Ubuntu 22.04, лінія eno1)",
            "• Оболонка C / C++: SDL2 + OpenGL 3 + Dear ImGui + ImPlot",
            "• Клієнтське ядро: libcada_client + заголовок cada_proto.h (C11)",
            "• Тракт GPU: nvJPEG → TensorRT → CUDA-GL Interop (у відеопам'яті)",
            "• Резерв CPU: libturbojpeg; геймпади F310 та MG680"
        ],
        header_bg="#1D4ED8", border_color="#1E40AF", body_bg="#EFF6FF"
    )

    draw_card(
        ax, 0.4, 4.05, 9.1, 2.55,
        "Рівень 4: Мобільний термінал (Samsung Galaxy S22)",
        [
            "• Чистий Kotlin + Jetpack Compose (без NDK та прошарку JNI)",
            "• Дзеркальний бінарний кодек кадрів UDP (ByteBuffer + CRC-16)",
            "• Керування: Bluetooth-геймпад MG680 або USB-C OTG (F310)",
            "• Прийом потокового відео MJPEG і живої телеметрії живлення"
        ],
        header_bg="#0F766E", border_color="#115E59", body_bg="#F0FDFA"
    )

    draw_card(
        ax, 0.4, 0.75, 9.1, 2.45,
        "Програмна імітація Фази 0.5 (без радіодеталей)",
        [
            "• Імітатор шасі cada_sim (C) зі справжнім ядром cada_fsm.c",
            "• Консольний пульт-демон cada_ctl (C, пакет присутності 100 мс)",
            "• Перевірка втрати зв'язку, просідання V_SYS та INA_ALERT"
        ],
        header_bg="#475569", border_color="#334155", body_bg="#F1F5F9"
    )

    # Центральна шина Wi-Fi / UDP: x = 10.35 .. 12.85 (ширина 2.50)
    wifi_box = patches.FancyBboxPatch(
        (10.35, 0.95), 2.50, 9.65,
        boxstyle="round,pad=0.0,rounding_size=0.2",
        linewidth=1.8, edgecolor="#7C3AED", facecolor="#F5F3FF", linestyle="--", zorder=2
    )
    ax.add_patch(wifi_box)
    wifi_lines = [
        "Мережева шина",
        "Wi-Fi 2,4 ГГц",
        "та localhost",
        "",
        "• Дейтаграми UDP",
        "• Сума CRC-16",
        "• Цикл 100 мс",
        "• Відсічка 300 мс",
        "• Відео MJPEG",
        "",
        "Точка доступу:",
        "TL-WN722N",
        "або роутер"
    ]
    ax.text(
        11.60, 5.78, "\n".join(wifi_lines),
        ha="center", va="center", fontsize=8.1, fontweight="bold", color="#4C1D95", linespacing=1.38, zorder=4
    )

    # Права колонка: x = 13.70 .. 22.80 (ширина 9.1)
    draw_card(
        ax, 13.70, 6.20, 9.1, 4.40,
        "Рівень 2: Плата № 2 (+25 мм) — обчислення та датчики",
        [
            "• Контролер U6: ESP32-DOWD-V3 (Ядро 0: Wi-Fi | Ядро 1: цикл C)",
            "• Шунтування входу VIN (08F): локальні 100–220 мкФ + 100 нФ",
            "• Шина I²C (400 кГц, 3,3 В): LSM6DS3 (0x6A), HW-127 (0x0D/0x1E),",
            "  2 × VL53L0X (0x30, 0x31), APDS-9960 (0x39), HDC1080 (0x40),",
            "  екран локальної діагностики OLED 0,96 дюйма (0x3C)",
            "• Дискретні лінії: радар RCWL-0516, ІЧ SR-505, Холл SS41F (GPIO39)",
            "• Модуль U16: ESP32-CAM + серво SG-90 (UART2 330 Ом + буфер 5V)"
        ],
        header_bg="#0369A1", border_color="#075985", body_bg="#F0F9FF"
    )

    draw_card(
        ax, 13.70, 0.75, 9.1, 4.15,
        "Рівень 1: Плата № 1 (+10 мм) — живлення та силові мости",
        [
            "• Збірка GB1: 3S Ni-MH 3,6 В (3,15–4,45 В) + тумблер SA1",
            "• Вимірювач U1: INA226 (0x41) — двонапрямний шунт + INA_ALERT",
            "• Перетворювачі: MT3608 № 1 (+5V_LOGIC) та MT3608 № 2 (+5V_CAM)",
            "• Енергобуфери Плати № 1: п'ять конденсаторів 470 мкФ Low ESR",
            "• Драйвери: MX1508 № 1 (паралельно → 260SC), MX1508 № 2 (→ F130)",
            "• Індуктивний приймач XS2 (5 В) + 1N5819 + баласт R1 у V_SYS"
        ],
        header_bg="#B45309", border_color="#92400E", body_bg="#FFFBEB"
    )

    # Стрілки до центральної мережевої шини
    arrow(ax, 9.50, 8.90, 10.35, 8.90, "", color="#4C1D95", style="<->")
    arrow(ax, 9.50, 5.30, 10.35, 5.30, "", color="#4C1D95", style="<->")
    arrow(ax, 9.50, 1.95, 10.35, 1.95, "", color="#475569", style="<->")
    arrow(ax, 12.85, 8.40, 13.70, 8.40, "", color="#4C1D95", style="<->")

    # Міжповерховий коридор y = 4.90 .. 6.20 (висота 1.30)
    arrow(ax, 15.4, 4.90, 15.4, 6.20, "+5V_LOGIC, +5V_CAM", color="#B91C1C", style="-|>", lx=0.0, ly=0.0)
    arrow(ax, 18.3, 6.20, 18.3, 4.90, "4 × ШІМ 20 кГц", color="#0F766E", style="-|>", lx=0.0, ly=0.0)
    arrow(ax, 21.1, 4.90, 21.1, 6.20, "I²C + INA_ALERT", color="#1D4ED8", style="<->", lx=0.0, ly=0.0)

    OUT_DIR.mkdir(parents=True, exist_ok=True)
    out_path = OUT_DIR / "cada-system-architecture.png"
    fig.savefig(out_path, bbox_inches="tight", pad_inches=0.20)
    plt.close(fig)
    print(f"Saved: {out_path}")


def generate_dualcore_safety_gate():
    fig, ax = plt.subplots(figsize=(21.5, 10.4), dpi=240)
    ax.set_xlim(0, 23.6)
    ax.set_ylim(0, 10.8)
    ax.axis("off")
    fig.patch.set_facecolor("#F8FAFC")

    ax.text(
        11.8, 10.32,
        "Двоядерне керування ESP32, шлюз допуску команд і контур аварійного відсікання (ADR-004, ADR-005)",
        ha="center", va="center", fontsize=13.5, fontweight="bold", color="#0F172A"
    )

    # Ліва колонка: x = 0.4 .. 6.7 (ширина 6.3)
    draw_card(
        ax, 0.4, 5.85, 6.3, 3.90,
        "Ядро 0 (PRO_CPU): радіоканал і черги",
        [
            "• Драйвер Wi-Fi та стек lwIP (2,4 ГГц)",
            "• Прийом кадрів UDP + перевірка CRC-16",
            "• Телеметрія кожні 100 мс та оновлення OTA",
            "• Джерела векторів наміру (тяга, кермо):",
            "  1) пульт оператора (панель C2 або S22)",
            "  2) зовнішній автопілот Jetson (TensorRT)",
            "  3) локальний захід на док-станцію"
        ],
        header_bg="#4338CA", border_color="#3730A3", body_bg="#EEF2FF"
    )

    draw_card(
        ax, 0.4, 0.55, 6.3, 4.45,
        "Датчики, буфер та оцінка покриття",
        [
            "• Шина I²C (400 кГц): LSM6DS3, HW-127,",
            "  2 × VL53L0X (0x30, 0x31), INA226 (0x41)",
            "• Апаратний лічильник PCNT ← Холл SS41F",
            "• Статичний кільцевий буфер відліків у C",
            "• Чиста C-модель INT8 (15–30 КБ без C++):",
            "  плитка / ламінат / килим / буксування",
            "• Тиха варта: збіг І (RCWL-0516 та SR-505)",
            "  → пробудження камери ESP32-CAM"
        ],
        header_bg="#0F766E", border_color="#115E59", body_bg="#F0FDFA"
    )

    # Центральна колонка: x = 8.2 .. 15.8 (ширина 7.6; коридор зліва 1.5)
    draw_card(
        ax, 8.2, 4.25, 7.6, 5.50,
        "Ядро 1 (APP_CPU): шлюз безпеки cada_fsm.c",
        [
            "Уніфікований вектор наміру проходить 5 бар'єрів:",
            "1. Свіжість зв'язку: пауза пакетів <= 300 мс",
            "2. Напруга 3S Ni-MH: V_SYS >= 3,15 В (поріг 100 мс)",
            "3. Відсутність клину: I < 0,80 А (ALERT неактивний)",
            "4. Вільна дистанція за далекомірами VL53L0X",
            "5. Обмеження градієнта ШІМ: не швидше 250 %/с",
            "",
            "• Будь-яка відмова → миттєвий стан FAULT_LOCKOUT",
            "• Вихід із блокування: CLEAR_FAULT → ARM → START"
        ],
        header_bg="#0369A1", border_color="#075985", body_bg="#F0F9FF"
    )

    draw_card(
        ax, 8.2, 0.55, 7.6, 2.60,
        "Сторожовий контур задач (TWDT поверх MWDT)",
        [
            "• Таймаут циклу Ядра 1: 300 мс (CONFIG_ESP_TASK_WDT_PANIC=y)",
            "• Спливання таймауту → примусове скидання чипа ESP32",
            "• Порти GPIO25–27, 33 переходять у вхідний режим Hi-Z →",
            "  стягувальні резистори за специфікацією MX1508 (+ опц. зовнішні)"
        ],
        header_bg="#475569", border_color="#334155", body_bg="#F1F5F9"
    )

    # Права колонка: x = 17.4 .. 23.2 (ширина 5.8; коридор зліва 1.6)
    draw_card(
        ax, 17.4, 6.15, 5.8, 3.60,
        "Захист від клину у IRAM_ATTR",
        [
            "• Вихід ALERT (ALE) на порт GPIO34",
            "  (активний низький, підтяжка 10 кОм)",
            "• Поріг компаратора INA226: 0,80 А",
            "• Скидання 4 каналів LEDC у нуль",
            "  за час <= 10 мс без очікування",
            "  чергової транзакції шини I²C"
        ],
        header_bg="#B91C1C", border_color="#991B1B", body_bg="#FEF2F2"
    )

    draw_card(
        ax, 17.4, 0.55, 5.8, 4.15,
        "Виконавчий силовий рівень",
        [
            "• Блок LEDC: 4 канали ШІМ 20 кГц",
            "• Драйвер MX1508 № 1 (обидва мости",
            "  паралельно) → тяговий двигун 260SC",
            "• Драйвер MX1508 № 2 → кермо F130",
            "• Нейтральний вибіг: IN1 = 0, IN2 = 0",
            "• Закриття мостів стягувальними",
            "  резисторами MX1508 при скиданні"
        ],
        header_bg="#B45309", border_color="#92400E", body_bg="#FFFBEB"
    )

    # Стрілки у просторих коридорах
    arrow(ax, 6.70, 7.75, 8.20, 7.75, "Черга", color="#4338CA", lx=0.0, ly=0.32)
    arrow(ax, 6.70, 4.60, 8.20, 4.60, "Відліки", color="#0F766E", lx=0.0, ly=0.32)
    arrow(ax, 12.00, 4.25, 12.00, 3.15, "Скидання TWDT", color="#475569", lx=0.0, ly=0.0)
    arrow(ax, 15.80, 4.55, 17.40, 3.90, "ШІМ", color="#0369A1", lx=0.0, ly=0.34)
    arrow(ax, 20.30, 6.15, 20.30, 4.70, "Нуль ШІМ (<= 10 мс)", color="#B91C1C", lx=0.0, ly=0.0)
    arrow(ax, 17.40, 7.75, 15.80, 7.75, "Блокування", color="#B91C1C", lx=0.0, ly=0.32)
    arrow(ax, 15.80, 1.85, 17.40, 1.85, "Hi-Z → спад", color="#475569", lx=0.0, ly=0.32)

    out_path = OUT_DIR / "cada-esp32-dualcore-safety-gate.png"
    fig.savefig(out_path, bbox_inches="tight", pad_inches=0.20)
    plt.close(fig)
    print(f"Saved: {out_path}")


if __name__ == "__main__":
    generate_system_architecture()
    generate_dualcore_safety_gate()
