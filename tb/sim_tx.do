# Script chay mo phong tu dong module parallel_serial_tx tren Questa
if {[file exists work]} {
    vdel -lib work -all
}
vlib work
vmap work work

vlog -work work ../rtl/parallel_serial_tx.v
vlog -work work ./tb_parallel_serial_tx.v

vsim -voptargs="+acc" work.tb_parallel_serial_tx

add wave -divider "System & Control"
add wave -radix binary   /tb_parallel_serial_tx/clk
add wave -radix binary   /tb_parallel_serial_tx/rst_n
add wave -radix binary   /tb_parallel_serial_tx/en_delta_update
add wave -radix binary   /tb_parallel_serial_tx/tx_start
add wave -radix hex      /tb_parallel_serial_tx/lane_dirty
add wave -radix binary   /tb_parallel_serial_tx/tx_busy
add wave -radix binary   /tb_parallel_serial_tx/tx_done

add wave -divider "Internal FSM"
add wave -radix unsigned /tb_parallel_serial_tx/u_dut/state
add wave -radix unsigned /tb_parallel_serial_tx/u_dut/bit_cnt

add wave -divider "RIS Output Bus (16 Lanes)"
add wave -radix hex      /tb_parallel_serial_tx/sdata_out
add wave -radix hex      /tb_parallel_serial_tx/sclk_out
add wave -radix binary   /tb_parallel_serial_tx/latch_out

add wave -divider "Detail: Lane 0 vs Lane 15 (Delta Check)"
add wave -radix binary   {/tb_parallel_serial_tx/sclk_out[0]}
add wave -radix binary   {/tb_parallel_serial_tx/sdata_out[0]}
add wave -radix binary   {/tb_parallel_serial_tx/sclk_out[15]}
add wave -radix binary   {/tb_parallel_serial_tx/sdata_out[15]}

run -all
wave zoom full