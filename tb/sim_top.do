# Script chay mo phong khep kin toan he thong ris_ctrl_top tren Questa
if {[file exists work]} {
    vdel -lib work -all
}
vlib work
vmap work work

vlog -work work ../rtl/host_if_spi.v
vlog -work work ../rtl/codebook_mem.v
vlog -work work ../rtl/delta_detector.v
vlog -work work ../rtl/main_fsm.v
vlog -work work ../rtl/clk_gate_ctrl.v
vlog -work work ../rtl/parallel_serial_tx.v
vlog -work work ../rtl/ris_ctrl_top.v
vlog -work work ./tb_ris_ctrl_top.v

vsim -voptargs="+acc" work.tb_ris_ctrl_top

add wave -divider "System & Parallel Control"
add wave -radix binary   /tb_ris_ctrl_top/clk
add wave -radix binary   /tb_ris_ctrl_top/rst_n
add wave -radix binary   /tb_ris_ctrl_top/cfg_start
add wave -radix unsigned /tb_ris_ctrl_top/pattern_id
add wave -radix binary   /tb_ris_ctrl_top/en_delta_update
add wave -radix binary   /tb_ris_ctrl_top/en_clk_gating
add wave -radix binary   /tb_ris_ctrl_top/busy
add wave -radix binary   /tb_ris_ctrl_top/done
add wave -radix binary   /tb_ris_ctrl_top/oe_n

add wave -divider "SPI Slave Interface"
add wave -radix binary   /tb_ris_ctrl_top/spi_cs_n
add wave -radix binary   /tb_ris_ctrl_top/spi_sclk
add wave -radix binary   /tb_ris_ctrl_top/spi_mosi

add wave -divider "Internal FSM, Delta & Gated Clock"
add wave -radix unsigned /tb_ris_ctrl_top/u_dut/fsm_state
add wave -radix hex      /tb_ris_ctrl_top/u_dut/lane_dirty
add wave -radix unsigned /tb_ris_ctrl_top/u_dut/dirty_count
add wave -radix binary   /tb_ris_ctrl_top/u_dut/tx_clk_req
add wave -radix binary   /tb_ris_ctrl_top/u_dut/clk_tx_en
add wave -divider "RIS External Bus (16 Lanes)"
add wave -radix hex      /tb_ris_ctrl_top/sdata_out
add wave -radix hex      /tb_ris_ctrl_top/sclk_out
add wave -radix binary   /tb_ris_ctrl_top/latch_out

run -all
wave zoom full