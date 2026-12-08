# PYNQ-Z1 Rev.C (XC7Z020-1CLG400C) OpenXC7 Constraints for CaDA HIL Testbench
set_property -dict { PACKAGE_PIN R14 IOSTANDARD LVCMOS33 } [get_ports {leds[0]}]
set_property -dict { PACKAGE_PIN P14 IOSTANDARD LVCMOS33 } [get_ports {leds[1]}]
set_property -dict { PACKAGE_PIN N16 IOSTANDARD LVCMOS33 } [get_ports {leds[2]}]
set_property -dict { PACKAGE_PIN M14 IOSTANDARD LVCMOS33 } [get_ports {leds[3]}]
set_property -dict { PACKAGE_PIN M20 IOSTANDARD LVCMOS33 } [get_ports {sw[0]}]
set_property -dict { PACKAGE_PIN M19 IOSTANDARD LVCMOS33 } [get_ports {sw[1]}]
set_property -dict { PACKAGE_PIN D19 IOSTANDARD LVCMOS33 } [get_ports {btns[0]}]
set_property -dict { PACKAGE_PIN D20 IOSTANDARD LVCMOS33 } [get_ports {btns[1]}]
set_property -dict { PACKAGE_PIN L20 IOSTANDARD LVCMOS33 } [get_ports {btns[2]}]
set_property -dict { PACKAGE_PIN L19 IOSTANDARD LVCMOS33 } [get_ports {btns[3]}]

# PMOD JA[3:0] <- ESP32 20 kHz H-Bridge PWM (GPIO25, GPIO26, GPIO27, GPIO33 via 330 Ohm)
set_property -dict { PACKAGE_PIN Y18 IOSTANDARD LVCMOS33 PULLDOWN TRUE } [get_ports {ja_pwm_in[0]}]
set_property -dict { PACKAGE_PIN Y19 IOSTANDARD LVCMOS33 PULLDOWN TRUE } [get_ports {ja_pwm_in[1]}]
set_property -dict { PACKAGE_PIN Y16 IOSTANDARD LVCMOS33 PULLDOWN TRUE } [get_ports {ja_pwm_in[2]}]
set_property -dict { PACKAGE_PIN Y17 IOSTANDARD LVCMOS33 PULLDOWN TRUE } [get_ports {ja_pwm_in[3]}]

# PMOD JA[7:4] -> ESP32 Sensor Inputs (INA_ALERT_N -> GPIO34, HALL -> GPIO39, RCWL -> GPIO35, PIR -> GPIO32)
set_property -dict { PACKAGE_PIN U18 IOSTANDARD LVCMOS33 } [get_ports {ja_hil_out[0]}]
set_property -dict { PACKAGE_PIN U19 IOSTANDARD LVCMOS33 } [get_ports {ja_hil_out[1]}]
set_property -dict { PACKAGE_PIN W18 IOSTANDARD LVCMOS33 } [get_ports {ja_hil_out[2]}]
set_property -dict { PACKAGE_PIN W19 IOSTANDARD LVCMOS33 } [get_ports {ja_hil_out[3]}]

# ChipKIT UART1 (D0 RX, D1 TX -> /dev/ttyPS1) & I2C0 (/dev/i2c-0)
set_property -dict { PACKAGE_PIN T14 IOSTANDARD LVCMOS33 PULLUP TRUE } [get_ports {ck_uart_rx}]
set_property -dict { PACKAGE_PIN U12 IOSTANDARD LVCMOS33 } [get_ports {ck_uart_tx}]
set_property -dict { PACKAGE_PIN P16 IOSTANDARD LVCMOS33 PULLUP TRUE } [get_ports {ck_scl}]
set_property -dict { PACKAGE_PIN P15 IOSTANDARD LVCMOS33 PULLUP TRUE } [get_ports {ck_sda}]
