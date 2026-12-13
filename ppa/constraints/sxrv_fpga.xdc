# 150 MHz on the SX-RV scaffold clocks, for the open Xilinx 7-series flow.
# nextpnr-xilinx reads XDC-style constraints; the period is the only thing the FPGA
# experiments depend on, the pin constraints are for a future Arty-class bring-up.
create_clock -name clk_i -period 6.667 [get_ports clk_i]

# Bring-up pinout is deliberately absent: the board is not chosen yet, and a wrong pin
# constraint is worse than none. Add a board file before programming real hardware.
