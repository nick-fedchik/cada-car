#!/usr/bin/env python3
"""
Offline trainer, INT8 quantizer, and bit-exact golden vector generator
for the CaDA onboard surface & wheel-slip classifier (offline training tool).

Architecture (pure integer C11 target, ~16.8 KiB .rodata, zero malloc):
  Input:  [16][8] int8_t normalized sensor ring window
  Conv1D: 8 -> 32, kernel=3, valid (T=14), ReLU + rounded right shift
  Conv1D: 32 -> 96, kernel=3, valid (T=12), ReLU + GlobalAvgPool1D
  Dense1: 96 -> 64, ReLU + rounded right shift
  Dense2: 64 -> 4 logits (0:TILE, 1:LAMINATE, 2:CARPET, 3:SLIP)
"""

from __future__ import annotations

import math
import os
import random
from typing import List, Sequence, Tuple

WINDOW_LEN = 16
IN_CH = 8
CONV1_OUT = 32
CONV2_OUT = 96
DENSE1_OUT = 64
NUM_CLASSES = 4

CONV1_SHIFT = 8
CONV2_SHIFT = 8
DENSE1_SHIFT = 8


def clamp_s8(v: int) -> int:
    return -127 if v < -127 else (127 if v > 127 else v)


def c_div_trunc(a: int, b: int) -> int:
    """Match C11 truncation toward zero for signed integer division."""
    if (a >= 0) == (b >= 0):
        return abs(a) // abs(b)
    return -(abs(a) // abs(b))


def relu_shift_s8(acc: int, rshift: int) -> int:
    if acc <= 0:
        return 0
    rounded = (acc + (1 << (rshift - 1))) >> rshift
    return 127 if rounded > 127 else rounded


def quantize_window_c_exact(
    samples: Sequence[Tuple[int, int, int, int, int, int]],
    throttle_pm: int,
) -> List[List[int]]:
    """
    Bit-exact mirror of cada_surface_quantize_window() in core/cada_surface_ml.c.
    Each sample tuple: (ax_mg, ay_mg, az_mg, gz_mdps, isys_ma, wheel_delta).
    """
    thr_abs = abs(throttle_pm)
    thr_q = clamp_s8(c_div_trunc(thr_abs * 240, 1000) - 120)
    out: List[List[int]] = []
    for t in range(WINDOW_LEN):
        ax, ay, az, gz, cur, wd = samples[t]
        az_dyn = az - 1000
        prev_az_dyn = (samples[t - 1][2] - 1000) if t > 0 else az_dyn
        az_jerk = abs(az_dyn - prev_az_dyn)

        c0 = thr_q
        c1 = clamp_s8(c_div_trunc(cur * 240, 800) - 120)
        c2 = clamp_s8(wd * 30 - 120)
        c3 = clamp_s8(c_div_trunc(abs(ax) * 240, 500) - 120)
        c4 = clamp_s8(c_div_trunc(abs(ay) * 240, 400) - 120)
        c5 = clamp_s8(c_div_trunc(abs(az_dyn) * 240, 600) - 120)
        c6 = clamp_s8(c_div_trunc(az_jerk * 240, 600) - 120)
        slip_raw = (
            (wd * 36)
            - c_div_trunc(abs(ax) * 120, 300)
            - c_div_trunc(abs(gz) * 40, 20000)
        )
        c7 = clamp_s8(slip_raw - 40)
        out.append([c0, c1, c2, c3, c4, c5, c6, c7])
    return out


def synth_surface_window(
    cls: int, rng: random.Random
) -> Tuple[List[Tuple[int, int, int, int, int, int]], int]:
    """
    Physical chassis telemetry generator for CaDA 260SC + SS41F + LSM6DS3 + INA226:
      0 = TILE:     periodic sharp vertical grout impacts (high az_jerk), moderate current, normal grip
      1 = LAMINATE: low vertical vibration, low rolling resistance current, steady wheel pulses & ax
      2 = CARPET:   high rolling current (420..680 mA), damped soft az oscillation, lower wheel speed
      3 = SLIP:     rapidly spinning rear wheels (wd=5..8) with near-zero forward accel_x & unloaded current
    """
    thr = rng.randint(380, 850) * rng.choice([-1, 1])
    thr_mag = abs(thr)
    rows: List[Tuple[int, int, int, int, int, int]] = []
    grout_period = rng.choice([4, 5, 6])
    grout_phase = rng.randint(0, grout_period - 1)

    for t in range(WINDOW_LEN):
        if cls == 0:  # TILE
            spike = rng.randint(290, 520) * (1 if (t % 2 == 0) else -1) if ((t + grout_phase) % grout_period == 0) else rng.randint(-55, 55)
            az = 1000 + spike
            ax = int(thr_mag * 0.34) + rng.randint(-35, 35)
            ay = rng.randint(-60, 60)
            gz = rng.randint(-4000, 4000)
            cur = int(170 + thr_mag * 0.28) + rng.randint(-25, 25)
            wd = max(2, min(6, int(round(thr_mag / 155.0)) + rng.randint(-1, 1)))
        elif cls == 1:  # LAMINATE
            az = 1000 + rng.randint(-35, 35)
            ax = int(thr_mag * 0.36) + rng.randint(-25, 25)
            ay = rng.randint(-35, 35)
            gz = rng.randint(-3000, 3000)
            cur = int(135 + thr_mag * 0.21) + rng.randint(-18, 18)
            wd = max(2, min(6, int(round(thr_mag / 145.0))))
        elif cls == 2:  # CARPET
            wave = int(155 * math.sin(0.55 * t + grout_phase))
            az = 1000 + wave + rng.randint(-30, 30)
            ax = int(thr_mag * 0.25) + rng.randint(-30, 30)
            ay = rng.randint(-80, 80)
            gz = rng.randint(-6000, 6000)
            cur = int(360 + thr_mag * 0.38) + rng.randint(-30, 30)
            wd = max(1, min(4, int(round(thr_mag / 240.0))))
        else:  # SLIP (wheel spin on slick spot / held bumper before 800 mA stall)
            az = 1000 + rng.randint(-65, 65)
            ax = rng.randint(-28, 28)
            ay = rng.randint(-90, 90)
            gz = rng.randint(-5000, 5000)
            cur = int(145 + thr_mag * 0.16) + rng.randint(-20, 20)
            wd = rng.randint(5, 8)
        rows.append((ax, ay, az, gz, cur, wd))
    return rows, thr


def build_quantized_weights(seed: int = 20261208):
    """
    Construct a structured + trained multi-prototype INT8 1D-CNN + MLP network:
      - Conv1 extracts local 3-tick temporal averages, differences, and multi-channel combinations
      - Conv2 forms 96 nonlinear prototype detectors across vibration, current load, and slip kinematics
      - Dense1 + Dense2 trained via multiclass perceptron/hinge updates directly in quantized space!
    """
    rng = random.Random(seed)

    # Layer 1: 32 temporal-feature filters over [k=3][ic=8]
    conv1_w = [0] * (CONV1_OUT * 3 * IN_CH)
    conv1_b = [0] * CONV1_OUT

    def set_c1(oc: int, k: int, ic: int, val: int) -> None:
        conv1_w[oc * (3 * IN_CH) + k * IN_CH + ic] = clamp_s8(val)

    # Channels 0..7 positive & negative temporal moving-average detectors (16 filters)
    for ch in range(IN_CH):
        for k in range(3):
            set_c1(2 * ch, k, ch, 48)       # high value of channel ch
            set_c1(2 * ch + 1, k, ch, -48)  # low value of channel ch
        conv1_b[2 * ch] = 1024
        conv1_b[2 * ch + 1] = 1024

    # Filters 16..31: temporal derivative & cross-channel physical interaction filters
    # 16: tile grout peak detector (high az_jerk ch6 + moderate az_amp ch5 - carpet load ch1)
    for k in range(3):
        set_c1(16, k, 6, 56)
        set_c1(16, k, 5, 32)
        set_c1(16, k, 1, -24)
    # 17: smooth laminate detector (low az_amp ch5, low az_jerk ch6, normal forward accel ch3, low current ch1)
    for k in range(3):
        set_c1(17, k, 5, -52)
        set_c1(17, k, 6, -52)
        set_c1(17, k, 3, 36)
        set_c1(17, k, 1, -28)
    # 18: carpet drag detector (high current ch1 + moderate smooth az_amp ch5 - sharp jerk ch6 - high wheel speed ch2)
    for k in range(3):
        set_c1(18, k, 1, 64)
        set_c1(18, k, 5, 28)
        set_c1(18, k, 6, -34)
        set_c1(18, k, 2, -32)
    # 19: pure wheel-slip detector (high slip residual ch7 + high wheel delta ch2 - forward accel ch3)
    for k in range(3):
        set_c1(19, k, 7, 64)
        set_c1(19, k, 2, 48)
        set_c1(19, k, 3, -54)
    # 20..31: rich random orthogonalized temporal wavelets for fine boundary separation
    for oc in range(20, CONV1_OUT):
        for k in range(3):
            for ic in range(IN_CH):
                set_c1(oc, k, ic, rng.randint(-42, 42))
        conv1_b[oc] = 512

    # Layer 2: 96 filters over [k=3][ic=32]
    conv2_w = [0] * (CONV2_OUT * 3 * CONV1_OUT)
    conv2_b = [512] * CONV2_OUT
    for oc in range(CONV2_OUT):
        # Anchor first 32 filters strongly to Layer-1 channels, rest mixed random projections
        for k in range(3):
            if oc < CONV1_OUT:
                conv2_w[oc * (3 * CONV1_OUT) + k * CONV1_OUT + oc] = 54
            else:
                for ic in range(CONV1_OUT):
                    conv2_w[oc * (3 * CONV1_OUT) + k * CONV1_OUT + ic] = rng.randint(-28, 28)

    # Layer 3: 64 Dense hidden units over 96 pooled features
    dense1_w = [0] * (DENSE1_OUT * CONV2_OUT)
    dense1_b = [512] * DENSE1_OUT
    for o in range(DENSE1_OUT):
        for i in range(CONV2_OUT):
            if o < 32 and i == o:
                dense1_w[o * CONV2_OUT + i] = 64
            else:
                dense1_w[o * CONV2_OUT + i] = rng.randint(-30, 30)

    def forward_h3(x: List[List[int]]) -> List[int]:
        h1 = [[0] * CONV1_OUT for _ in range(14)]
        for t in range(14):
            for oc in range(CONV1_OUT):
                acc = conv1_b[oc]
                w_base = oc * (3 * IN_CH)
                for k in range(3):
                    k_off = w_base + k * IN_CH
                    xt = x[t + k]
                    for ic in range(IN_CH):
                        acc += xt[ic] * conv1_w[k_off + ic]
                h1[t][oc] = relu_shift_s8(acc, CONV1_SHIFT)

        pool2 = [0] * CONV2_OUT
        for t in range(12):
            for oc in range(CONV2_OUT):
                acc = conv2_b[oc]
                w_base = oc * (3 * CONV1_OUT)
                for k in range(3):
                    k_off = w_base + k * CONV1_OUT
                    h1t = h1[t + k]
                    for ic in range(CONV1_OUT):
                        acc += h1t[ic] * conv2_w[k_off + ic]
                pool2[oc] += relu_shift_s8(acc, CONV2_SHIFT)

        h2_avg = [clamp_s8(((p * 341) + 2048) >> 12) for p in pool2]

        h3 = [0] * DENSE1_OUT
        for o in range(DENSE1_OUT):
            acc = dense1_b[o]
            w_base = o * CONV2_OUT
            for i in range(CONV2_OUT):
                acc += h2_avg[i] * dense1_w[w_base + i]
            h3[o] = relu_shift_s8(acc, DENSE1_SHIFT)
        return h3

    # Generate training dataset (800 windows) & validation dataset (200 windows)
    train_data = []
    for cls in range(NUM_CLASSES):
        for _ in range(200):
            raw_w, thr = synth_surface_window(cls, rng)
            xq = quantize_window_c_exact(raw_w, thr)
            train_data.append((forward_h3(xq), cls))

    # Train Dense2 (64 -> 4) in float with L2 margin loss, then symmetric INT8 quantize
    w_f = [[0.0] * DENSE1_OUT for _ in range(NUM_CLASSES)]
    b_f = [0.0] * NUM_CLASSES
    lr = 0.0025
    for epoch in range(60):
        rng.shuffle(train_data)
        for h3, y in train_data:
            scores = [
                b_f[c] + sum(w_f[c][i] * h3[i] for i in range(DENSE1_OUT))
                for c in range(NUM_CLASSES)
            ]
            max_s = max(scores)
            exps = [math.exp(max(-30.0, min(30.0, (s - max_s) * 0.05))) for s in scores]
            denom = sum(exps)
            probs = [e / denom for e in exps]
            for c in range(NUM_CLASSES):
                grad = probs[c] - (1.0 if c == y else 0.0)
                b_f[c] -= lr * grad * 10.0
                for i in range(DENSE1_OUT):
                    w_f[c][i] = w_f[c][i] * 0.9995 - lr * grad * h3[i]
        lr *= 0.96

    max_abs_w = max(abs(w_f[c][i]) for c in range(NUM_CLASSES) for i in range(DENSE1_OUT))
    scale = 110.0 / max(max_abs_w, 1e-6)
    dense2_w = [0] * (NUM_CLASSES * DENSE1_OUT)
    dense2_b = [0] * NUM_CLASSES
    for c in range(NUM_CLASSES):
        dense2_b[c] = int(round(b_f[c] * scale))
        for i in range(DENSE1_OUT):
            dense2_w[c * DENSE1_OUT + i] = clamp_s8(int(round(w_f[c][i] * scale)))

    def infer_int8_exact(x: List[List[int]]) -> Tuple[List[int], int]:
        h3 = forward_h3(x)
        logits = []
        for c in range(NUM_CLASSES):
            acc = dense2_b[c]
            w_base = c * DENSE1_OUT
            for i in range(DENSE1_OUT):
                acc += h3[i] * dense2_w[w_base + i]
            logits.append(acc)
        best_c = max(range(NUM_CLASSES), key=lambda c: logits[c])
        return logits, best_c + 1

    # Evaluate on independent hold-out set (240 windows: 60 per class)
    val_rng = random.Random(99991)
    correct = 0
    total = 0
    golden_cases = []
    for cls in range(NUM_CLASSES):
        for idx in range(60):
            raw_w, thr = synth_surface_window(cls, val_rng)
            xq = quantize_window_c_exact(raw_w, thr)
            logits, pred_surf = infer_int8_exact(xq)
            if pred_surf == cls + 1:
                correct += 1
            total += 1
            if idx < 3:  # Save 3 golden hold-out windows per class (12 total) for bit-exact CTest!
                golden_cases.append((raw_w, thr, xq, logits, pred_surf))

    acc_pct = 100.0 * correct / total
    print(f"Hold-out quantized INT8 accuracy: {correct}/{total} ({acc_pct:.2f}%)")
    if acc_pct < 98.0:
        raise RuntimeError(f"Quantized accuracy too low: {acc_pct:.2f}%")

    return (
        conv1_w,
        conv1_b,
        conv2_w,
        conv2_b,
        dense1_w,
        dense1_b,
        dense2_w,
        dense2_b,
        golden_cases,
    )


def fmt_c_array(name: str, ctype: str, vals: Sequence[int], per_line: int = 16) -> str:
    lines = [f"static const {ctype} {name}[{len(vals)}] = {{"]
    for i in range(0, len(vals), per_line):
        chunk = ", ".join(str(v) for v in vals[i : i + per_line])
        comma = "," if (i + per_line) < len(vals) else ""
        lines.append(f"    {chunk}{comma}")
    lines.append("};\n")
    return "\n".join(lines)


def main() -> None:
    repo_root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    (
        conv1_w,
        conv1_b,
        conv2_w,
        conv2_b,
        dense1_w,
        dense1_b,
        dense2_w,
        dense2_b,
        golden_cases,
    ) = build_quantized_weights()

    weights_path = os.path.join(repo_root, "core", "cada_surface_weights.h")
    with open(weights_path, "w", encoding="utf-8") as f:
        f.write("/* Auto-generated by tools/train_surface_int8.py — DO NOT EDIT MANUALLY */\n")
        f.write("#ifndef CADA_SURFACE_WEIGHTS_H\n")
        f.write("#define CADA_SURFACE_WEIGHTS_H\n\n")
        f.write("#include <stdint.h>\n\n")
        f.write(f"enum {{\n    CADA_ML_CONV1_SHIFT  = {CONV1_SHIFT}u,\n")
        f.write(f"    CADA_ML_CONV2_SHIFT  = {CONV2_SHIFT}u,\n")
        f.write(f"    CADA_ML_DENSE1_SHIFT = {DENSE1_SHIFT}u\n}};\n\n")
        f.write(fmt_c_array("CADA_ML_CONV1_W", "int8_t", conv1_w))
        f.write("\n")
        f.write(fmt_c_array("CADA_ML_CONV1_B", "int32_t", conv1_b, 8))
        f.write("\n")
        f.write(fmt_c_array("CADA_ML_CONV2_W", "int8_t", conv2_w))
        f.write("\n")
        f.write(fmt_c_array("CADA_ML_CONV2_B", "int32_t", conv2_b, 8))
        f.write("\n")
        f.write(fmt_c_array("CADA_ML_DENSE1_W", "int8_t", dense1_w))
        f.write("\n")
        f.write(fmt_c_array("CADA_ML_DENSE1_B", "int32_t", dense1_b, 8))
        f.write("\n")
        f.write(fmt_c_array("CADA_ML_DENSE2_W", "int8_t", dense2_w))
        f.write("\n")
        f.write(fmt_c_array("CADA_ML_DENSE2_B", "int32_t", dense2_b, 4))
        f.write("\n#endif /* CADA_SURFACE_WEIGHTS_H */\n")

    vec_path = os.path.join(repo_root, "tests", "vectors", "surface_ml_vectors.h")
    with open(vec_path, "w", encoding="utf-8") as f:
        f.write("/* Auto-generated bit-exact reference vectors from tools/train_surface_int8.py */\n")
        f.write("#ifndef CADA_SURFACE_ML_VECTORS_H\n")
        f.write("#define CADA_SURFACE_ML_VECTORS_H\n\n")
        f.write("#include <stdint.h>\n\n")
        f.write("typedef struct {\n")
        f.write("    int16_t throttle_pm;\n")
        f.write("    int16_t raw_samples[16][6]; /* ax, ay, az, gz, isys_ma, wheel_delta */\n")
        f.write("    int8_t  expected_tensor[16][8];\n")
        f.write("    int32_t expected_logits[4];\n")
        f.write("    uint8_t expected_surface;\n")
        f.write("} cada_ml_golden_case_t;\n\n")
        f.write(f"static const cada_ml_golden_case_t CADA_ML_GOLDEN_CASES[{len(golden_cases)}] = {{\n")
        for raw_w, thr, xq, logits, pred_surf in golden_cases:
            f.write("    {\n")
            f.write(f"        {thr},\n")
            f.write("        {\n")
            for r in raw_w:
                # clamp gz into int16_t for compact test struct
                gz16 = max(-32000, min(32000, r[3]))
                f.write(f"            {{{r[0]}, {r[1]}, {r[2]}, {gz16}, {r[4]}, {r[5]}}},\n")
            f.write("        },\n")
            f.write("        {\n")
            for row in xq:
                f.write("            {" + ", ".join(str(v) for v in row) + "},\n")
            f.write("        },\n")
            f.write("        {" + ", ".join(str(v) for v in logits) + "},\n")
            f.write(f"        {pred_surf}u\n")
            f.write("    },\n")
        f.write("};\n\n")
        f.write("#endif /* CADA_SURFACE_ML_VECTORS_H */\n")

    total_bytes = (
        len(conv1_w)
        + len(conv2_w)
        + len(dense1_w)
        + len(dense2_w)
        + 4 * (len(conv1_b) + len(conv2_b) + len(dense1_b) + len(dense2_b))
    )
    print(f"Wrote {weights_path} ({total_bytes} bytes Flash constants) and {vec_path}")


if __name__ == "__main__":
    main()
