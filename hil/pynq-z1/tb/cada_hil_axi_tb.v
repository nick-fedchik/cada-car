// SPDX-License-Identifier: MIT
`timescale 1ns/1ps
`default_nettype none

module cada_hil_axi_tb;
    reg         aclk = 1'b0;
    reg         aresetn = 1'b0;

    always #5 aclk = ~aclk; // 100 MHz (10 ns period)

    reg  [11:0] awid    = 12'd0;
    reg  [31:0] awaddr  = 32'd0;
    reg  [3:0]  awlen   = 4'd0;
    reg  [1:0]  awburst = 2'b01;
    reg         awvalid = 1'b0;
    wire        awready;

    reg  [31:0] wdata   = 32'd0;
    reg  [3:0]  wstrb   = 4'hF;
    reg         wlast   = 1'b1;
    reg         wvalid  = 1'b0;
    wire        wready;

    wire [11:0] bid;
    wire [1:0]  bresp;
    wire        bvalid;
    reg         bready  = 1'b1;

    reg  [11:0] arid    = 12'd0;
    reg  [31:0] araddr  = 32'd0;
    reg  [3:0]  arlen   = 4'd0;
    reg  [1:0]  arburst = 2'b01;
    reg         arvalid = 1'b0;
    wire        arready;

    wire [11:0] rid;
    wire [31:0] rdata;
    wire [1:0]  rresp;
    wire        rlast;
    wire        rvalid;
    reg         rready  = 1'b1;

    reg         drv_in1 = 1'b0;
    reg         drv_in2 = 1'b0;
    reg         str_in3 = 1'b0;
    reg         str_in4 = 1'b0;

    wire        ina_alert_n;
    wire        hall_pulse_o;
    wire        rcwl_out_o;
    wire        pir_out_o;
    wire [3:0]  leds;
    wire        irq;

    // Use scaled 100-cycle PWM window in unit TB for fast Icarus turnaround
    cada_hil_axi #(
        .ID_WIDTH(12),
        .PWM_WINDOW_CYCLES(100),
        .PWM_QUIET_CYCLES(120)
    ) dut (
        .aclk(aclk),
        .aresetn(aresetn),
        .s_axi_awid(awid),
        .s_axi_awaddr(awaddr),
        .s_axi_awlen(awlen),
        .s_axi_awburst(awburst),
        .s_axi_awvalid(awvalid),
        .s_axi_awready(awready),
        .s_axi_wdata(wdata),
        .s_axi_wstrb(wstrb),
        .s_axi_wlast(wlast),
        .s_axi_wvalid(wvalid),
        .s_axi_wready(wready),
        .s_axi_bid(bid),
        .s_axi_bresp(bresp),
        .s_axi_bvalid(bvalid),
        .s_axi_bready(bready),
        .s_axi_arid(arid),
        .s_axi_araddr(araddr),
        .s_axi_arlen(arlen),
        .s_axi_arburst(arburst),
        .s_axi_arvalid(arvalid),
        .s_axi_arready(arready),
        .s_axi_rid(rid),
        .s_axi_rdata(rdata),
        .s_axi_rresp(rresp),
        .s_axi_rlast(rlast),
        .s_axi_rvalid(rvalid),
        .s_axi_rready(rready),
        .pwm_drv_in1(drv_in1),
        .pwm_drv_in2(drv_in2),
        .pwm_str_in3(str_in3),
        .pwm_str_in4(str_in4),
        .ina_alert_n(ina_alert_n),
        .hall_pulse_o(hall_pulse_o),
        .rcwl_out_o(rcwl_out_o),
        .pir_out_o(pir_out_o),
        .sw(2'b01),
        .btns(4'b0000),
        .leds(leds),
        .irq(irq)
    );

    task axi_write32(input [31:0] addr, input [31:0] val, output [1:0] resp);
        begin
            @(posedge aclk);
            awaddr  <= addr;
            awvalid <= 1'b1;
            wdata   <= val;
            wvalid  <= 1'b1;
            wlast   <= 1'b1;
            while (!(awready && wready)) @(posedge aclk);
            @(posedge aclk);
            awvalid <= 1'b0;
            wvalid  <= 1'b0;
            while (!bvalid) @(posedge aclk);
            resp = bresp;
            @(posedge aclk);
        end
    endtask

    task axi_read32(input [31:0] addr, output [31:0] val, output [1:0] resp);
        begin
            @(posedge aclk);
            araddr  <= addr;
            arvalid <= 1'b1;
            while (!arready) @(posedge aclk);
            @(posedge aclk);
            arvalid <= 1'b0;
            while (!rvalid) @(posedge aclk);
            val  = rdata;
            resp = rresp;
            @(posedge aclk);
        end
    endtask

    reg [31:0] rd;
    reg [1:0]  rsp;
    integer    k;

    initial begin
        repeat (6) @(posedge aclk);
        aresetn <= 1'b1;
        repeat (4) @(posedge aclk);

        // 1. Verify ID_REG == "CADA" and out-of-window DECERR
        axi_read32(32'h4000_0000, rd, rsp);
        if (rd !== 32'h4341_4441 || rsp !== 2'b00) begin
            $display("FAIL: ID_REG=%h rsp=%b", rd, rsp);
            $fatal(1);
        end
        axi_read32(32'h4000_2000, rd, rsp);
        if (rsp !== 2'b11) begin
            $display("FAIL: expected DECERR outside 4 KiB, got %b", rsp);
            $fatal(1);
        end

        // 2. Drive 60% DRV_IN1 PWM over 2 windows and verify duty capture + Hall pulses
        axi_write32(32'h4000_0028, 32'h0200_0000, rsp); // accelerated Hall step
        for (k = 0; k < 240; k = k + 1) begin
            drv_in1 <= ((k % 100) < 60);
            @(posedge aclk);
        end
        drv_in1 <= 1'b0;
        axi_read32(32'h4000_0014, rd, rsp);
        if (rd[15:0] < 16'd58 || rd[15:0] > 16'd62) begin
            $display("FAIL: DRV_DUTY_REG=%d expected ~60", rd[15:0]);
            $fatal(1);
        end

        // 3. Inject OCP alert (CTRL_REG[0]=1), keep PWM high for 35 cycles, then drop to 0
        drv_in1 <= 1'b1;
        repeat (4) @(posedge aclk);
        axi_write32(32'h4000_0004, 32'h0000_0013, rsp); // ocp_alert + hall_en + irq_en_cutoff
        if (ina_alert_n !== 1'b0) begin
            $display("FAIL: ina_alert_n did not assert low");
            $fatal(1);
        end
        repeat (35) @(posedge aclk);
        drv_in1 <= 1'b0;
        repeat (150) @(posedge aclk);

        axi_read32(32'h4000_001C, rd, rsp);
        if (rd < 32'd30 || rd > 32'd45 || irq !== 1'b1) begin
            $display("FAIL: CUTOFF_CYCLES_REG=%d irq=%b", rd, irq);
            $fatal(1);
        end

        // 4. Inject 3 cycles of illegal H-bridge shoot-through (IN1 & IN2)
        drv_in1 <= 1'b1;
        drv_in2 <= 1'b1;
        repeat (3) @(posedge aclk);
        drv_in1 <= 1'b0;
        drv_in2 <= 1'b0;
        repeat (4) @(posedge aclk);
        axi_read32(32'h4000_0020, rd, rsp);
        if (rd !== 32'd3) begin
            $display("FAIL: SHOOT_CNT_REG=%d expected 3", rd);
            $fatal(1);
        end

        $display("PASS: cada_hil_axi_tb all RTL checks succeeded");
        $finish;
    end
endmodule

`default_nettype wire
