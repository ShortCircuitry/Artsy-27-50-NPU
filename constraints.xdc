## 100 MHz clock
set_property -dict { PACKAGE_PIN R2  IOSTANDARD SSTL135 } [get_ports clk]
create_clock -add -name sys_clk_pin -period 10.000 -waveform {0 5} [get_ports clk]
set_property INTERNAL_VREF 0.675 [get_iobanks 34]

## Push buttons active high
## BTN0=G15, BTN1=K16, BTN2=J16, BTN3=H13
set_property -dict { PACKAGE_PIN G15 IOSTANDARD LVCMOS33 } [get_ports rst_btn];# button 0
set_property -dict { PACKAGE_PIN K16 IOSTANDARD LVCMOS33 } [get_ports btn_start];# button 1
set_property -dict { PACKAGE_PIN J16 IOSTANDARD LVCMOS33 } [get_ports btn_stop];# button 2
set_property -dict { PACKAGE_PIN H13 IOSTANDARD LVCMOS33 } [get_ports btn_loop];# button 3

## Switches
## SW0=H14, SW1=H18, SW2=G18, SW3=M5
set_property -dict { PACKAGE_PIN H14 IOSTANDARD LVCMOS33 } [get_ports {sw_act_mode[0]}];# switch 0
set_property -dict { PACKAGE_PIN H18 IOSTANDARD LVCMOS33 } [get_ports {sw_act_mode[1]}];# switch 1
set_property -dict { PACKAGE_PIN G18 IOSTANDARD LVCMOS33 } [get_ports {sw_shift_q[0]}];# switch 2
set_property -dict { PACKAGE_PIN M5  IOSTANDARD LVCMOS33 } [get_ports {sw_shift_q[1]}];# switch 3

## LEDs (LD2-LD5)
## LD2=E18, LD3=F13, LD4=E13, LD5=H15
set_property -dict { PACKAGE_PIN E18 IOSTANDARD LVCMOS33 } [get_ports {led[0]}];# LED 2 run_active
set_property -dict { PACKAGE_PIN F13 IOSTANDARD LVCMOS33 } [get_ports {led[1]}];# LED 3 loop_en
set_property -dict { PACKAGE_PIN E13 IOSTANDARD LVCMOS33 } [get_ports {led[2]}];# LED 4 done_pulse
set_property -dict { PACKAGE_PIN H15 IOSTANDARD LVCMOS33 } [get_ports {led[3]}];# LED 5 err_flag

## USB-UART TX (FPGA -> PC)
set_property -dict { PACKAGE_PIN R12 IOSTANDARD LVCMOS33 } [get_ports uart_tx_stub]

## Async inputs / status outputs 
set_false_path -from [get_ports {rst_btn btn_start btn_stop btn_loop sw_act_mode[*] sw_shift_q[*]}]
set_false_path -to [get_ports {led[*] uart_tx_stub}]
