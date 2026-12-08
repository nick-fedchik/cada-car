// SPDX-License-Identifier: MIT
`timescale 1ns/1ps
`default_nettype none

/*
 * CaDA Rover Cycle-Accurate Hardware-in-the-Loop (HIL) AXI3 Core for PYNQ-Z1 (XC7Z020)
 * Clock domain: Zynq FCLK_CLK0 = 100 MHz (10 ns resolution), M_AXI_GP0 4 KiB aperture 0x4000_0000..0x4000_0FFF
 *
 * Register Map:
 *   0x00 ID_REG            (RO) : 32'h4341_4441 ("CADA")
 *   0x04 CTRL_REG          (RW) : [0] ocp_alert_inject (pulls ina_alert_n low & arms cutoff stopwatch)
 *                                 [1] hall_auto_en (synthesizes SS41F wheel pulses from net drive duty)
 *                                 [2] rcwl_inject (drives JA[6] -> ESP32 GPIO35)
 *                                 [3] pir_inject  (drives JA[7] -> ESP32 GPIO32)
 *                                 [4] irq_en_cutoff_done
 *                                 [5] irq_en_shoot_through
 *   0x08 CMD_REG           (WO) : [0] clear_latches (resets shoot-through & cutoff stopwatch)
 *                                 [1] arm_deadman_watch (arms cutoff stopwatch without INA_ALERT)
 *   0x0C STATUS_REG        (RO) : [0] pwm_any_high, [1] cutoff_done, [2] shoot_drv_latched,
 *                                 [3] shoot_str_latched, [4] ina_alert_n, [5] hall_pulse_o,
 *                                 [9:8] sw_sync, [13:10] btns_sync, [31:16] pwm_window_seq
 *   0x10 CYCLE_CNT_REG     (RO) : 32-bit free-running 100 MHz counter
 *   0x14 DRV_DUTY_REG      (RO) : {drv_in2_duty[15:0], drv_in1_duty[15:0]} over PWM_WINDOW_CYCLES
 *   0x18 STR_DUTY_REG      (RO) : {str_in4_duty[15:0], str_in3_duty[15:0]} over PWM_WINDOW_CYCLES
 *   0x1C CUTOFF_CYCLES_REG (RO) : Latched 100 MHz cycles from trigger to final non-zero PWM cycle
 *   0x20 SHOOT_CNT_REG     (RO) : Total clock cycles with illegal H-bridge shoot-through (IN1&IN2 or IN3&IN4)
 *   0x24 HALL_CNT_REG      (RO) : Total rising edges emitted on hall_pulse_o (SS41F odometer)
 *   0x28 HALL_STEP_REG     (RW) : Accumulator gain per 20 kHz window (default 32'd258 -> ~24 Hz @ 100% duty)
 */
module cada_hil_axi #(
    parameter integer ID_WIDTH          = 12,
    parameter integer PWM_WINDOW_CYCLES = 5000, // 50 us = 1 period of 20 kHz PWM @ 100 MHz
    parameter integer PWM_QUIET_CYCLES  = 5500  // > 1 full 20 kHz period of continuous zero = cutoff complete
) (
    input  wire                  aclk,
    input  wire                  aresetn,

    input  wire [ID_WIDTH-1:0]   s_axi_awid,
    input  wire [31:0]           s_axi_awaddr,
    input  wire [3:0]            s_axi_awlen,
    input  wire [1:0]            s_axi_awburst,
    input  wire                  s_axi_awvalid,
    output reg                   s_axi_awready,

    input  wire [31:0]           s_axi_wdata,
    input  wire [3:0]            s_axi_wstrb,
    input  wire                  s_axi_wlast,
    input  wire                  s_axi_wvalid,
    output reg                   s_axi_wready,

    output reg  [ID_WIDTH-1:0]   s_axi_bid,
    output reg  [1:0]            s_axi_bresp,
    output reg                   s_axi_bvalid,
    input  wire                  s_axi_bready,

    input  wire [ID_WIDTH-1:0]   s_axi_arid,
    input  wire [31:0]           s_axi_araddr,
    input  wire [3:0]            s_axi_arlen,
    input  wire [1:0]            s_axi_arburst,
    input  wire                  s_axi_arvalid,
    output reg                   s_axi_arready,

    output reg  [ID_WIDTH-1:0]   s_axi_rid,
    output reg  [31:0]           s_axi_rdata,
    output reg  [1:0]            s_axi_rresp,
    output wire                  s_axi_rlast,
    output reg                   s_axi_rvalid,
    input  wire                  s_axi_rready,

    // ESP32 20 kHz H-bridge PWM inputs (Pmod JA[3:0])
    input  wire                  pwm_drv_in1,
    input  wire                  pwm_drv_in2,
    input  wire                  pwm_str_in3,
    input  wire                  pwm_str_in4,

    // Synthesized plant sensor outputs to ESP32 (Pmod JA[7:4])
    output wire                  ina_alert_n,
    output reg                   hall_pulse_o,
    output wire                  rcwl_out_o,
    output wire                  pir_out_o,

    // PYNQ-Z1 local UI & interrupt
    input  wire [1:0]            sw,
    input  wire [3:0]            btns,
    output wire [3:0]            leds,
    output reg                   irq
);
    localparam [1:0] AXI_RESP_OKAY   = 2'b00;
    localparam [1:0] AXI_RESP_DECERR = 2'b11;

    function addr_in_4k_window(input [19:0] page_addr, input [1:0] byte_off);
        begin
            // Valid word-aligned address inside Zynq M_AXI_GP0 0x4000_0000 .. 0x4000_0FFC
            addr_in_4k_window = (page_addr == 20'h40000) && (byte_off == 2'b00);
        end
    endfunction

    function [31:0] axi_next_addr(
        input [31:0] addr,
        input [1:0]  burst,
        input [3:0]  burst_len
    );
        begin
            case (burst)
                2'b00:   axi_next_addr = addr;
                2'b10:   axi_next_addr = (addr & ~{26'd0, burst_len, 2'b11}) |
                                         ((addr + 32'd4) & {26'd0, burst_len, 2'b11});
                default: axi_next_addr = addr + 32'd4;
            endcase
        end
    endfunction

    // 2-FF synchronizers for asynchronous ESP32 PWM pins & PYNQ switches/buttons
    reg [3:0] pwm_meta = 4'b0000, pwm_sync = 4'b0000;
    reg [1:0] sw_meta  = 2'b00,   sw_sync  = 2'b00;
    reg [3:0] btn_meta = 4'b0000, btn_sync = 4'b0000;

    always @(posedge aclk) begin
        if (!aresetn) begin
            pwm_meta <= 4'b0000;
            pwm_sync <= 4'b0000;
            sw_meta  <= 2'b00;
            sw_sync  <= 2'b00;
            btn_meta <= 4'b0000;
            btn_sync <= 4'b0000;
        end else begin
            pwm_meta <= {pwm_str_in4, pwm_str_in3, pwm_drv_in2, pwm_drv_in1};
            pwm_sync <= pwm_meta;
            sw_meta  <= sw;
            sw_sync  <= sw_meta;
            btn_meta <= btns;
            btn_sync <= btn_meta;
        end
    end

    wire drv1_s = pwm_sync[0];
    wire drv2_s = pwm_sync[1];
    wire str3_s = pwm_sync[2];
    wire str4_s = pwm_sync[3];
    wire pwm_any_high = |pwm_sync;

    // Control registers
    reg [31:0] ctrl_reg       = 32'h0000_0002; // hall_auto_en = 1 by default
    reg [31:0] hall_step_reg  = 32'd258;
    reg        cmd_clr_pulse  = 1'b0;
    reg        cmd_dm_pulse   = 1'b0;
    reg        prev_ocp_inj   = 1'b0;

    assign ina_alert_n = ~ctrl_reg[0];
    assign rcwl_out_o  = ctrl_reg[2];
    assign pir_out_o   = ctrl_reg[3];

    // Free-running 100 MHz counter
    reg [31:0] cycle_count = 32'd0;
    always @(posedge aclk) begin
        if (!aresetn)
            cycle_count <= 32'd0;
        else
            cycle_count <= cycle_count + 32'd1;
    end

    // 20 kHz PWM window duty integration
    reg [15:0] win_cnt        = 16'd0;
    reg [15:0] acc_drv1       = 16'd0;
    reg [15:0] acc_drv2       = 16'd0;
    reg [15:0] acc_str3       = 16'd0;
    reg [15:0] acc_str4       = 16'd0;
    reg [15:0] drv1_duty_reg  = 16'd0;
    reg [15:0] drv2_duty_reg  = 16'd0;
    reg [15:0] str3_duty_reg  = 16'd0;
    reg [15:0] str4_duty_reg  = 16'd0;
    reg [15:0] pwm_window_seq = 16'd0;
    reg        win_done_pulse = 1'b0;

    always @(posedge aclk) begin
        if (!aresetn) begin
            win_cnt        <= 16'd0;
            acc_drv1       <= 16'd0;
            acc_drv2       <= 16'd0;
            acc_str3       <= 16'd0;
            acc_str4       <= 16'd0;
            drv1_duty_reg  <= 16'd0;
            drv2_duty_reg  <= 16'd0;
            str3_duty_reg  <= 16'd0;
            str4_duty_reg  <= 16'd0;
            pwm_window_seq <= 16'd0;
            win_done_pulse <= 1'b0;
        end else begin
            if ({16'd0, win_cnt} + 32'd1 >= PWM_WINDOW_CYCLES) begin
                drv1_duty_reg  <= acc_drv1 + {15'd0, drv1_s};
                drv2_duty_reg  <= acc_drv2 + {15'd0, drv2_s};
                str3_duty_reg  <= acc_str3 + {15'd0, str3_s};
                str4_duty_reg  <= acc_str4 + {15'd0, str4_s};
                pwm_window_seq <= pwm_window_seq + 16'd1;
                win_cnt        <= 16'd0;
                acc_drv1       <= 16'd0;
                acc_drv2       <= 16'd0;
                acc_str3       <= 16'd0;
                acc_str4       <= 16'd0;
                win_done_pulse <= 1'b1;
            end else begin
                win_cnt        <= win_cnt + 16'd1;
                acc_drv1       <= acc_drv1 + {15'd0, drv1_s};
                acc_drv2       <= acc_drv2 + {15'd0, drv2_s};
                acc_str3       <= acc_str3 + {15'd0, str3_s};
                acc_str4       <= acc_str4 + {15'd0, str4_s};
                win_done_pulse <= 1'b0;
            end
        end
    end

    // H-bridge shoot-through detector (MX1508 illegal IN1&IN2 or IN3&IN4 overlap)
    reg        shoot_drv_latched = 1'b0;
    reg        shoot_str_latched = 1'b0;
    reg [31:0] shoot_cnt_reg     = 32'd0;

    always @(posedge aclk) begin
        if (!aresetn || cmd_clr_pulse) begin
            shoot_drv_latched <= 1'b0;
            shoot_str_latched <= 1'b0;
            shoot_cnt_reg     <= 32'd0;
        end else begin
            if (drv1_s && drv2_s)
                shoot_drv_latched <= 1'b1;
            if (str3_s && str4_s)
                shoot_str_latched <= 1'b1;
            if ((drv1_s && drv2_s) || (str3_s && str4_s))
                shoot_cnt_reg <= shoot_cnt_reg + 32'd1;
        end
    end

    // 10-nanosecond safety cutoff stopwatch (measures exact delay to final high PWM cycle)
    reg        watch_armed        = 1'b0;
    reg        cutoff_done        = 1'b0;
    reg [31:0] watch_elapsed      = 32'd0;
    reg [31:0] last_nonzero_cycle = 32'd0;
    reg [31:0] quiet_cnt          = 32'd0;
    reg [31:0] cutoff_cycles_reg  = 32'd0;

    wire ocp_rising = ctrl_reg[0] && !prev_ocp_inj;

    always @(posedge aclk) begin
        if (!aresetn) begin
            prev_ocp_inj       <= 1'b0;
            watch_armed        <= 1'b0;
            cutoff_done        <= 1'b0;
            watch_elapsed      <= 32'd0;
            last_nonzero_cycle <= 32'd0;
            quiet_cnt          <= 32'd0;
            cutoff_cycles_reg  <= 32'd0;
        end else begin
            prev_ocp_inj <= ctrl_reg[0];
            if (cmd_clr_pulse) begin
                watch_armed        <= 1'b0;
                cutoff_done        <= 1'b0;
                watch_elapsed      <= 32'd0;
                last_nonzero_cycle <= 32'd0;
                quiet_cnt          <= 32'd0;
                cutoff_cycles_reg  <= 32'd0;
            end else if (ocp_rising || cmd_dm_pulse) begin
                watch_armed        <= 1'b1;
                cutoff_done        <= 1'b0;
                watch_elapsed      <= 32'd1;
                last_nonzero_cycle <= pwm_any_high ? 32'd1 : 32'd0;
                quiet_cnt          <= pwm_any_high ? 32'd0 : 32'd1;
            end else if (watch_armed && !cutoff_done) begin
                watch_elapsed <= watch_elapsed + 32'd1;
                if (pwm_any_high) begin
                    last_nonzero_cycle <= watch_elapsed + 32'd1;
                    quiet_cnt          <= 32'd0;
                end else if (quiet_cnt >= (PWM_QUIET_CYCLES - 32'd1)) begin
                    cutoff_done       <= 1'b1;
                    watch_armed       <= 1'b0;
                    cutoff_cycles_reg <= last_nonzero_cycle;
                end else begin
                    quiet_cnt <= quiet_cnt + 32'd1;
                end
            end
        end
    end

    // Dynamic SS41F Hall wheel pulse synthesizer: 16-cycle shift-and-add after each 5000-cycle PWM window
    // Avoids single-cycle 32x16 DSP cascade so FCLK0 easily closes timing above 100 MHz on XC7Z020-1.
    reg [15:0] hall_mcand     = 16'd0;
    reg [31:0] hall_mstep     = 32'd0;
    reg [31:0] hall_prod_acc  = 32'd0;
    reg [4:0]  hall_mul_rem   = 5'd0;
    reg        hall_apply_p   = 1'b0;
    reg [31:0] hall_phase     = 32'd0;
    reg [31:0] hall_cnt_reg   = 32'd0;
    reg        prev_hall_msb  = 1'b0;

    always @(posedge aclk) begin
        if (!aresetn || cmd_clr_pulse) begin
            hall_mcand    <= 16'd0;
            hall_mstep    <= 32'd0;
            hall_prod_acc <= 32'd0;
            hall_mul_rem  <= 5'd0;
            hall_apply_p  <= 1'b0;
            hall_phase    <= 32'd0;
            hall_cnt_reg  <= 32'd0;
            hall_pulse_o  <= 1'b0;
            prev_hall_msb <= 1'b0;
        end else begin
            hall_apply_p <= 1'b0;
            if (!ctrl_reg[1]) begin
                hall_mul_rem <= 5'd0;
                hall_pulse_o <= 1'b0;
            end else if (win_done_pulse) begin
                hall_mcand    <= (drv1_duty_reg >= drv2_duty_reg)
                               ? (drv1_duty_reg - drv2_duty_reg)
                               : (drv2_duty_reg - drv1_duty_reg);
                hall_mstep    <= hall_step_reg;
                hall_prod_acc <= 32'd0;
                hall_mul_rem  <= 5'd16;
            end else if (hall_mul_rem != 5'd0) begin
                if (hall_mcand[0])
                    hall_prod_acc <= hall_prod_acc + hall_mstep;
                hall_mcand   <= {1'b0, hall_mcand[15:1]};
                hall_mstep   <= {hall_mstep[30:0], 1'b0};
                hall_mul_rem <= hall_mul_rem - 5'd1;
                if (hall_mul_rem == 5'd1)
                    hall_apply_p <= 1'b1;
            end else if (hall_apply_p) begin
                hall_phase    <= hall_phase + hall_prod_acc;
                hall_pulse_o  <= hall_phase[29];
                prev_hall_msb <= hall_phase[29];
                if (hall_phase[29] && !prev_hall_msb)
                    hall_cnt_reg <= hall_cnt_reg + 32'd1;
            end
        end
    end

    assign leds = {shoot_drv_latched | shoot_str_latched, cutoff_done, ctrl_reg[0], pwm_any_high};

    always @(posedge aclk) begin
        if (!aresetn)
            irq <= 1'b0;
        else
            irq <= (ctrl_reg[4] && cutoff_done) ||
                   (ctrl_reg[5] && (shoot_drv_latched || shoot_str_latched));
    end

    // AXI3 Write FSM (decoupled AW/W + WSTRB + burst + 4 KiB DECERR)
    reg                aw_active  = 1'b0;
    reg [ID_WIDTH-1:0] aw_id_q    = {ID_WIDTH{1'b0}};
    reg [31:0]         aw_addr_q  = 32'd0;
    reg [3:0]          aw_len_q   = 4'd0;
    reg [1:0]          aw_burst_q = 2'b01;
    reg                aw_err_q   = 1'b0;
    reg                w_buffered = 1'b0;
    reg [31:0]         w_data_q   = 32'd0;
    reg [3:0]          w_strb_q   = 4'd0;
    reg                w_last_q   = 1'b0;

    wire aw_fire = s_axi_awvalid && s_axi_awready;
    wire w_fire  = s_axi_wvalid  && s_axi_wready;

    task apply_reg_write(
        input [31:0] addr,
        input [31:0] data,
        input [3:0]  strb
    );
        begin
            if (addr_in_4k_window(addr[31:12], addr[1:0]) && addr[11:6] == 6'd0) begin
                case (addr[5:2])
                    4'h1: begin
                        if (strb[0]) ctrl_reg[7:0]   <= data[7:0];
                        if (strb[1]) ctrl_reg[15:8]  <= data[15:8];
                        if (strb[2]) ctrl_reg[23:16] <= data[23:16];
                        if (strb[3]) ctrl_reg[31:24] <= data[31:24];
                    end
                    4'h2: begin
                        if (strb[0]) begin
                            cmd_clr_pulse <= data[0];
                            cmd_dm_pulse  <= data[1];
                        end
                    end
                    4'hA: begin
                        if (strb[0]) hall_step_reg[7:0]   <= data[7:0];
                        if (strb[1]) hall_step_reg[15:8]  <= data[15:8];
                        if (strb[2]) hall_step_reg[23:16] <= data[23:16];
                        if (strb[3]) hall_step_reg[31:24] <= data[31:24];
                    end
                    default: ;
                endcase
            end
        end
    endtask

    always @(posedge aclk) begin
        if (!aresetn) begin
            s_axi_awready <= 1'b1;
            s_axi_wready  <= 1'b1;
            s_axi_bvalid  <= 1'b0;
            s_axi_bid     <= {ID_WIDTH{1'b0}};
            s_axi_bresp   <= AXI_RESP_OKAY;
            aw_active     <= 1'b0;
            aw_err_q      <= 1'b0;
            w_buffered    <= 1'b0;
            ctrl_reg      <= 32'h0000_0002;
            hall_step_reg <= 32'd258;
            cmd_clr_pulse <= 1'b0;
            cmd_dm_pulse  <= 1'b0;
        end else begin
            cmd_clr_pulse <= 1'b0;
            cmd_dm_pulse  <= 1'b0;
            if (s_axi_bvalid && s_axi_bready) begin
                s_axi_bvalid  <= 1'b0;
                s_axi_awready <= 1'b1;
                s_axi_wready  <= 1'b1;
            end

            if (aw_fire && w_fire) begin
                apply_reg_write(s_axi_awaddr, s_axi_wdata, s_axi_wstrb);
                if (s_axi_wlast) begin
                    s_axi_awready <= 1'b0;
                    s_axi_wready  <= 1'b0;
                    s_axi_bid     <= s_axi_awid;
                    s_axi_bresp   <= addr_in_4k_window(s_axi_awaddr[31:12], s_axi_awaddr[1:0]) ? AXI_RESP_OKAY : AXI_RESP_DECERR;
                    s_axi_bvalid  <= 1'b1;
                end else begin
                    aw_active     <= 1'b1;
                    aw_id_q       <= s_axi_awid;
                    aw_len_q      <= s_axi_awlen;
                    aw_burst_q    <= s_axi_awburst;
                    aw_err_q      <= !addr_in_4k_window(s_axi_awaddr[31:12], s_axi_awaddr[1:0]);
                    aw_addr_q     <= axi_next_addr(s_axi_awaddr, s_axi_awburst, s_axi_awlen);
                    s_axi_awready <= 1'b0;
                    s_axi_wready  <= 1'b1;
                end
            end else if (aw_fire && w_buffered) begin
                apply_reg_write(s_axi_awaddr, w_data_q, w_strb_q);
                w_buffered <= 1'b0;
                if (w_last_q) begin
                    s_axi_awready <= 1'b0;
                    s_axi_wready  <= 1'b0;
                    s_axi_bid     <= s_axi_awid;
                    s_axi_bresp   <= addr_in_4k_window(s_axi_awaddr[31:12], s_axi_awaddr[1:0]) ? AXI_RESP_OKAY : AXI_RESP_DECERR;
                    s_axi_bvalid  <= 1'b1;
                end else begin
                    aw_active     <= 1'b1;
                    aw_id_q       <= s_axi_awid;
                    aw_len_q      <= s_axi_awlen;
                    aw_burst_q    <= s_axi_awburst;
                    aw_err_q      <= !addr_in_4k_window(s_axi_awaddr[31:12], s_axi_awaddr[1:0]);
                    aw_addr_q     <= axi_next_addr(s_axi_awaddr, s_axi_awburst, s_axi_awlen);
                    s_axi_awready <= 1'b0;
                    s_axi_wready  <= 1'b1;
                end
            end else if (aw_fire) begin
                aw_active     <= 1'b1;
                aw_id_q       <= s_axi_awid;
                aw_addr_q     <= s_axi_awaddr;
                aw_len_q      <= s_axi_awlen;
                aw_burst_q    <= s_axi_awburst;
                aw_err_q      <= 1'b0;
                s_axi_awready <= 1'b0;
            end else if (w_fire && aw_active) begin
                apply_reg_write(aw_addr_q, s_axi_wdata, s_axi_wstrb);
                if (s_axi_wlast) begin
                    aw_active    <= 1'b0;
                    s_axi_wready <= 1'b0;
                    s_axi_bid    <= aw_id_q;
                    s_axi_bresp  <= (aw_err_q || !addr_in_4k_window(aw_addr_q[31:12], aw_addr_q[1:0])) ? AXI_RESP_DECERR : AXI_RESP_OKAY;
                    s_axi_bvalid <= 1'b1;
                end else begin
                    aw_err_q  <= aw_err_q || !addr_in_4k_window(aw_addr_q[31:12], aw_addr_q[1:0]);
                    aw_addr_q <= axi_next_addr(aw_addr_q, aw_burst_q, aw_len_q);
                end
            end else if (w_fire && !aw_active) begin
                w_buffered   <= 1'b1;
                w_data_q     <= s_axi_wdata;
                w_strb_q     <= s_axi_wstrb;
                w_last_q     <= s_axi_wlast;
                s_axi_wready <= 1'b0;
            end
        end
    end

    // AXI3 Read FSM
    reg [3:0]  rd_beats_left = 4'd0;
    reg [3:0]  rd_len_q      = 4'd0;
    reg [31:0] rd_addr_q     = 32'd0;
    reg [1:0]  rd_burst_q    = 2'b01;

    assign s_axi_rlast = (rd_beats_left == 4'd0);

    wire [31:0] status_word = {
        pwm_window_seq,
        2'b00,
        btn_sync,
        sw_sync,
        2'b00,
        hall_pulse_o,
        ina_alert_n,
        shoot_str_latched,
        shoot_drv_latched,
        cutoff_done,
        pwm_any_high
    };

    function [31:0] read_reg_mux(input [31:0] addr);
        begin
            if (!addr_in_4k_window(addr[31:12], addr[1:0]) || addr[11:6] != 6'd0) begin
                read_reg_mux = 32'h0000_0000;
            end else begin
                case (addr[5:2])
                    4'h0: read_reg_mux = 32'h4341_4441; // "CADA"
                    4'h1: read_reg_mux = ctrl_reg;
                    4'h3: read_reg_mux = status_word;
                    4'h4: read_reg_mux = cycle_count;
                    4'h5: read_reg_mux = {drv2_duty_reg, drv1_duty_reg};
                    4'h6: read_reg_mux = {str4_duty_reg, str3_duty_reg};
                    4'h7: read_reg_mux = cutoff_cycles_reg;
                    4'h8: read_reg_mux = shoot_cnt_reg;
                    4'h9: read_reg_mux = hall_cnt_reg;
                    4'hA: read_reg_mux = hall_step_reg;
                    default: read_reg_mux = 32'h0000_0000;
                endcase
            end
        end
    endfunction

    wire [31:0] next_rd_addr = axi_next_addr(rd_addr_q, rd_burst_q, rd_len_q);

    always @(posedge aclk) begin
        if (!aresetn) begin
            s_axi_arready <= 1'b1;
            s_axi_rvalid  <= 1'b0;
            s_axi_rid     <= {ID_WIDTH{1'b0}};
            s_axi_rdata   <= 32'd0;
            s_axi_rresp   <= AXI_RESP_OKAY;
            rd_beats_left <= 4'd0;
            rd_len_q      <= 4'd0;
            rd_addr_q     <= 32'd0;
            rd_burst_q    <= 2'b01;
        end else begin
            if (s_axi_arvalid && s_axi_arready) begin
                s_axi_arready <= 1'b0;
                s_axi_rid     <= s_axi_arid;
                s_axi_rdata   <= read_reg_mux(s_axi_araddr);
                s_axi_rresp   <= addr_in_4k_window(s_axi_araddr[31:12], s_axi_araddr[1:0]) ? AXI_RESP_OKAY : AXI_RESP_DECERR;
                s_axi_rvalid  <= 1'b1;
                rd_beats_left <= s_axi_arlen;
                rd_len_q      <= s_axi_arlen;
                rd_addr_q     <= s_axi_araddr;
                rd_burst_q    <= s_axi_arburst;
            end else if (s_axi_rvalid && s_axi_rready) begin
                if (rd_beats_left == 4'd0) begin
                    s_axi_rvalid  <= 1'b0;
                    s_axi_arready <= 1'b1;
                end else begin
                    rd_beats_left <= rd_beats_left - 4'd1;
                    rd_addr_q     <= next_rd_addr;
                    s_axi_rdata   <= read_reg_mux(next_rd_addr);
                    s_axi_rresp   <= addr_in_4k_window(next_rd_addr[31:12], next_rd_addr[1:0]) ? AXI_RESP_OKAY : AXI_RESP_DECERR;
                end
            end
        end
    end
endmodule

`default_nettype wire
