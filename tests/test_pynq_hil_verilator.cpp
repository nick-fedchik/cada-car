#undef NDEBUG

#include "Vcada_hil_axi.h"
#include "verilated.h"

extern "C" {
#include "cada_fsm.h"
#include "cada_proto.h"
#include "rover_runtime.h"
}

#include <cassert>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <memory>

namespace {

class AxiHilBench {
public:
    AxiHilBench() : dut_(std::make_unique<Vcada_hil_axi>()) {
        dut_->aclk = 0;
        dut_->aresetn = 0;
        dut_->s_axi_awid = 0;
        dut_->s_axi_awaddr = 0;
        dut_->s_axi_awlen = 0;
        dut_->s_axi_awburst = 1;
        dut_->s_axi_awvalid = 0;
        dut_->s_axi_wdata = 0;
        dut_->s_axi_wstrb = 0xF;
        dut_->s_axi_wlast = 1;
        dut_->s_axi_wvalid = 0;
        dut_->s_axi_bready = 1;
        dut_->s_axi_arid = 0;
        dut_->s_axi_araddr = 0;
        dut_->s_axi_arlen = 0;
        dut_->s_axi_arburst = 1;
        dut_->s_axi_arvalid = 0;
        dut_->s_axi_rready = 1;
        dut_->pwm_drv_in1 = 0;
        dut_->pwm_drv_in2 = 0;
        dut_->pwm_str_in3 = 0;
        dut_->pwm_str_in4 = 0;
        dut_->sw = 0;
        dut_->btns = 0;
        dut_->eval();

        for (int i = 0; i < 8; ++i) {
            tick10ns();
        }
        dut_->aresetn = 1;
        for (int i = 0; i < 4; ++i) {
            tick10ns();
        }
    }

    void set_pwm_duties(const cada_pwm_outputs_t &pwm) {
        pwm_ = pwm;
    }

    // Advance 1 cycle at 100 MHz (10 ns), driving 20 kHz (5000-cycle) 10-bit LEDC PWM
    // and simulating ESP32 GPIO34 falling-edge IRAM ISR + GPIO39 PCNT Hall counter.
    void step_closed_loop(cada_rover_runtime_t *rt, uint32_t *pcnt_pulses) {
        const uint32_t phase = static_cast<uint32_t>(cycle_ % 5000ULL);
        const uint32_t scale_in1 = (static_cast<uint32_t>(pwm_.drv_in1_duty) * 5000u) / 1023u;
        const uint32_t scale_in2 = (static_cast<uint32_t>(pwm_.drv_in2_duty) * 5000u) / 1023u;
        const uint32_t scale_in3 = (static_cast<uint32_t>(pwm_.str_in3_duty) * 5000u) / 1023u;
        const uint32_t scale_in4 = (static_cast<uint32_t>(pwm_.str_in4_duty) * 5000u) / 1023u;

        dut_->pwm_drv_in1 = (phase < scale_in1) ? 1 : 0;
        dut_->pwm_drv_in2 = (phase < scale_in2) ? 1 : 0;
        dut_->pwm_str_in3 = (phase < scale_in3) ? 1 : 0;
        dut_->pwm_str_in4 = (phase < scale_in4) ? 1 : 0;

        const uint8_t prev_alert_n = dut_->ina_alert_n;
        const uint8_t prev_hall = dut_->hall_pulse_o;

        tick10ns();

        // Model ESP32 IRAM_ATTR GPIO34 negative-edge ISR (< 2 us hardware reaction)
        if (prev_alert_n == 1 && dut_->ina_alert_n == 0 && rt != nullptr) {
            cada_rover_latch_overcurrent_isr(rt);
            std::memset(&pwm_, 0, sizeof(pwm_));
        }

        // Model ESP32 hardware PCNT rising-edge counter on GPIO39
        if (prev_hall == 0 && dut_->hall_pulse_o == 1 && pcnt_pulses != nullptr) {
            (*pcnt_pulses)++;
        }
    }

    uint32_t axi_read32(uint32_t addr, uint8_t *out_resp = nullptr) {
        dut_->s_axi_araddr = addr;
        dut_->s_axi_arvalid = 1;
        dut_->eval();
        int guard = 0;
        while (true) {
            const bool ar_rdy = dut_->s_axi_arready != 0;
            tick10ns();
            if (ar_rdy) {
                dut_->s_axi_arvalid = 0;
                dut_->eval();
                break;
            }
            assert(++guard < 64);
        }

        while (!dut_->s_axi_rvalid) {
            tick10ns();
            assert(++guard < 128);
        }
        const uint32_t val = dut_->s_axi_rdata;
        if (out_resp != nullptr) {
            *out_resp = dut_->s_axi_rresp;
        }
        tick10ns();
        return val;
    }

    void axi_write32(uint32_t addr, uint32_t val, uint8_t *out_resp = nullptr) {
        dut_->s_axi_awaddr = addr;
        dut_->s_axi_awvalid = 1;
        dut_->s_axi_wdata = val;
        dut_->s_axi_wstrb = 0xF;
        dut_->s_axi_wlast = 1;
        dut_->s_axi_wvalid = 1;

        int guard = 0;
        bool aw_done = false;
        bool w_done = false;
        while (!(aw_done && w_done)) {
            const bool aw_rdy = dut_->s_axi_awready != 0;
            const bool w_rdy = dut_->s_axi_wready != 0;
            tick10ns();
            if (aw_rdy) {
                aw_done = true;
                dut_->s_axi_awvalid = 0;
            }
            if (w_rdy) {
                w_done = true;
                dut_->s_axi_wvalid = 0;
            }
            assert(++guard < 64);
        }

        while (!dut_->s_axi_bvalid) {
            tick10ns();
            assert(++guard < 128);
        }
        if (out_resp != nullptr) {
            *out_resp = dut_->s_axi_bresp;
        }
        tick10ns();
    }

    const Vcada_hil_axi *dut() const { return dut_.get(); }

private:
    void tick10ns() {
        dut_->aclk = 0;
        dut_->eval();
        dut_->aclk = 1;
        dut_->eval();
        ++cycle_;
    }

    std::unique_ptr<Vcada_hil_axi> dut_;
    uint64_t cycle_ = 0;
    cada_pwm_outputs_t pwm_{0, 0, 0, 0};
};

void send_rover_cmd(cada_rover_runtime_t *rt,
                    uint32_t seq,
                    uint32_t now_ms,
                    cada_action_t action,
                    int16_t thr_pm,
                    int16_t str_pm) {
    cada_cmd_frame_t cmd{};
    cmd.seq = seq;
    cmd.client_ms = now_ms;
    cmd.action = static_cast<uint8_t>(action);
    cmd.source = static_cast<uint8_t>(CADA_SRC_OPERATOR);
    cmd.throttle_permille = thr_pm;
    cmd.steer_permille = str_pm;
    cmd.cam_tilt_deg = 0;
    cmd.flags = 0u;
    uint8_t wire[CADA_CMD_FRAME_SIZE];
    cada_cmd_encode(&cmd, wire);
    const bool ok = cada_fsm_on_udp_packet(&rt->fsm, wire, sizeof(wire), now_ms);
    assert(ok);
}

} // namespace

int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);

    AxiHilBench hil;

    // 1. Verify AXI3 ID register ("CADA") and 4 KiB DECERR protection
    uint8_t resp = 0xFF;
    const uint32_t id = hil.axi_read32(0x40000000u, &resp);
    assert(id == 0x43414441u && resp == 0u);
    (void)hil.axi_read32(0x40001000u, &resp);
    assert(resp == 3u); // AXI_RESP_DECERR

    // Speed up Hall synthesizer for closed-loop verification so pulses accumulate within 40 ms
    hil.axi_write32(0x40000028u, 0x00400000u, &resp);
    assert(resp == 0u);

    // 2. Initialize C11 rover runtime, pass self-check -> DISARMED -> ARMED -> RUNNING
    cada_rover_runtime_t rt;
    cada_rover_runtime_init(&rt, 0u);
    uint32_t pcnt_pulses = 0u;
    uint32_t seq = 1u;

    auto step_sensors_and_pl = [&](uint32_t now_ms) {
        if ((now_ms % 5u) == 0u) {
            cada_board_sensors_t sens{};
            sens.now_ms = now_ms;
            sens.ina226_ok = true;
            sens.vsys_mv = 3850u;
            sens.isys_ma = 280;
            sens.ina_alert_low = (hil.dut()->ina_alert_n == 0);
            sens.rcwl_motion = (hil.dut()->rcwl_out_o != 0);
            sens.pir_motion = (hil.dut()->pir_out_o != 0);
            sens.wheel_pulses = pcnt_pulses;
            sens.range_front_mm = 1200u;
            sens.range_rear_mm = 1200u;
            cada_rover_core1_step(&rt, &sens, nullptr);
            hil.set_pwm_duties(rt.last_pwm);
        }
        // 1 ms = 100,000 cycles of 100 MHz Zynq PL clock
        for (uint32_t c = 0u; c < 100000u; ++c) {
            hil.step_closed_loop(&rt, &pcnt_pulses);
        }
    };

    // t=0..5 ms: INIT -> DISARMED self-check
    step_sensors_and_pl(0u);
    step_sensors_and_pl(5u);
    assert(rt.fsm.state == CADA_STATE_DISARMED);

    // Arm & start forward drive (800 permille throttle, -400 steer), run 40 ms @ 100 MHz
    // Table 1 invariant: establish fresh heartbeat stream first, then send explicit ARM
    send_rover_cmd(&rt, seq++, 8u, CADA_ACT_HEARTBEAT, 0, 0);
    send_rover_cmd(&rt, seq++, 10u, CADA_ACT_ARM, 0, 0);
    step_sensors_and_pl(10u);
    assert(rt.fsm.state == CADA_STATE_ARMED);

    send_rover_cmd(&rt, seq++, 15u, CADA_ACT_START, 800, -400);
    for (uint32_t t = 15u; t < 55u; ++t) {
        if ((t % 20u) == 0u) {
            send_rover_cmd(&rt, seq++, t, CADA_ACT_HEARTBEAT, 800, -400);
        }
        step_sensors_and_pl(t);
    }
    assert(rt.fsm.state == CADA_STATE_RAMP_UP || rt.fsm.state == CADA_STATE_RUNNING);

    const uint32_t drv_duty = hil.axi_read32(0x40000014u);
    const uint16_t drv1_cnt = static_cast<uint16_t>(drv_duty & 0xFFFFu);
    const uint16_t drv2_cnt = static_cast<uint16_t>((drv_duty >> 16) & 0xFFFFu);
    assert(drv1_cnt > 400u && drv2_cnt == 0u);
    assert(pcnt_pulses > 0u);
    assert(hil.axi_read32(0x40000020u) == 0u); // Zero H-bridge shoot-through!

    // 3. Inject hardware overcurrent via AXI CTRL_REG[0] -> INA_ALERT_N falls -> ISR cuts PWM!
    hil.axi_write32(0x40000004u, 0x00000013u); // ocp_alert_inject + hall_en + irq_en_cutoff
    for (uint32_t t = 55u; t < 61u; ++t) {
        step_sensors_and_pl(t);
    }

    const uint32_t status_ocp = hil.axi_read32(0x4000000Cu);
    const uint32_t ocp_cutoff_cycles = hil.axi_read32(0x4000001Cu);
    assert((status_ocp & 0x02u) != 0u); // cutoff_done == 1
    // Requirement (Issue #6, #10): hardware overcurrent cutoff <= 10 ms (1,000,000 cycles @ 100 MHz)
    assert(ocp_cutoff_cycles <= 1000000u);
    assert(rt.fsm.state == CADA_STATE_FAULT_LOCKOUT);
    assert((rt.fsm.fault_flags & CADA_FAULT_OVERCURRENT) != 0u);

    // 4. Clear OCP in PL & rover, re-arm, start motion, then drop Wi-Fi packets and measure 300 ms Dead-Man cutoff!
    hil.axi_write32(0x40000004u, 0x00000012u); // release ina_alert_n
    hil.axi_write32(0x40000008u, 0x00000001u); // clear_latches
    step_sensors_and_pl(65u);
    send_rover_cmd(&rt, seq++, 70u, CADA_ACT_CLEAR_FAULT, 0, 0);
    step_sensors_and_pl(70u);
    assert(rt.fsm.state == CADA_STATE_DISARMED);

    send_rover_cmd(&rt, seq++, 73u, CADA_ACT_HEARTBEAT, 0, 0);
    send_rover_cmd(&rt, seq++, 75u, CADA_ACT_ARM, 0, 0);
    step_sensors_and_pl(75u);
    assert(rt.fsm.state == CADA_STATE_ARMED);
    send_rover_cmd(&rt, seq++, 80u, CADA_ACT_START, 700, 0);
    for (uint32_t t = 80u; t < 110u; ++t) {
        if ((t % 20u) == 0u) {
            send_rover_cmd(&rt, seq++, t, CADA_ACT_HEARTBEAT, 700, 0);
        }
        step_sensors_and_pl(t);
    }
    assert((hil.axi_read32(0x40000014u) & 0xFFFFu) > 300u);

    // Send one final heartbeat at t = 110 ms, immediately arm PL deadman stopwatch, and stop packets!
    send_rover_cmd(&rt, seq++, 110u, CADA_ACT_HEARTBEAT, 700, 0);
    hil.axi_write32(0x40000008u, 0x00000002u); // arm_deadman_watch at t = 110 ms
    for (uint32_t t = 110u; t < 425u; ++t) {
        step_sensors_and_pl(t);
    }

    const uint32_t status_dm = hil.axi_read32(0x4000000Cu);
    const uint32_t dm_cutoff_cycles = hil.axi_read32(0x4000001Cu);
    const double dm_cutoff_ms = static_cast<double>(dm_cutoff_cycles) / 100000.0;
    assert((status_dm & 0x02u) != 0u);
    // Dead-man timeout is 300 ms sampled on 5 ms Core-1 tick (+0.1 ms PL quiet window) -> <= 310 ms
    assert(dm_cutoff_cycles >= 29500000u && dm_cutoff_cycles <= 31000000u);
    assert(rt.fsm.state == CADA_STATE_FAULT_LOCKOUT);
    assert((rt.fsm.fault_flags & CADA_FAULT_DEADMAN) != 0u);
    assert(hil.axi_read32(0x40000020u) == 0u);

    std::printf(
        "PASS: PYNQ-Z1 Verilator closed-loop HIL verified | OCP cutoff = %u cycles (%.3f us <= 10 ms) | "
        "Dead-man cutoff = %u cycles (%.2f ms) | Hall pulses = %u | Shoot-through = 0\n",
        ocp_cutoff_cycles,
        static_cast<double>(ocp_cutoff_cycles) * 0.01,
        dm_cutoff_cycles,
        dm_cutoff_ms,
        pcnt_pulses);
    return 0;
}
