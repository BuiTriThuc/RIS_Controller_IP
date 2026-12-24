# ============================================================================
# File        : ris_ctrl_top.sdc
# Description : Rang buoc thoi gian (Timing Constraints) cho Cyclone V @ 50 MHz
# ============================================================================

# 1. Dinh nghia xung nhip he thong chinh 50 MHz (chu ky 20.0 ns)
create_clock -name clk_50m -period 20.000 [get_ports {clk}]

# 2. Tu dong tinh do bat dinh xung nhip (clock uncertainty) cua chip Cyclone V
derive_clock_uncertainty

# 3. Dat False Path cho reset bat dong bo, tin hieu SPI (da dong bo 2-FF) va nut/cong tac
set_false_path -from [get_ports {rst_n}]
set_false_path -from [get_ports {spi_sclk spi_cs_n spi_mosi}]
set_false_path -from [get_ports {cfg_start cfg_mode pattern_id[*] en_delta_update en_clk_gating}]

# 4. Rang buoc tre ngo ra co ban cho bus dieu khien RIS va tin hieu trang thai
set_output_delay -clock clk_50m -max 2.0 [get_ports {sdata_out[*] sclk_out[*] latch_out oe_n busy done}]
set_output_delay -clock clk_50m -min 0.0 [get_ports {sdata_out[*] sclk_out[*] latch_out oe_n busy done}]