# Minimal timing constraints for bt_servo_top standalone test

# 50MHz system clock on port clk
create_clock -name {sys_clk} -period 20.000 [get_ports {clk}]

# Treat asynchronous control/serial inputs as false paths to avoid misleading timing checks
set_false_path -from [get_ports {rst_n}]
set_false_path -from [get_ports {bt_state}]
set_false_path -from [get_ports {bt_rxd}]

# Optional: relax outputs driven by UART/servo (external devices not timing-related)
# set_false_path -to [get_ports {bt_txd}]
# set_false_path -to [get_ports {servo_pwm}]