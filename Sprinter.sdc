derive_pll_clocks
derive_clock_uncertainty

# core specific constraints

# Every register of the Z80 changes on cen_p or cen_n only, and these never come on two neighbouring clocks (at 21 MHz
# they alternate every 2 clocks of 84 MHz), so a path between two of its registers has two clocks.
set_multicycle_path -setup -from [get_registers {*|Z80:cpu|*}] -to [get_registers {*|Z80:cpu|*}] 2
set_multicycle_path -hold  -from [get_registers {*|Z80:cpu|*}] -to [get_registers {*|Z80:cpu|*}] 1

# Records of sound stand still for a whole sample (4.6 us) after the toggle that announces them; the board's words are
# only heard with HQ off and change as rarely. Audio settings are static.
set clk_sys_n {emu|pll|pll_inst|altera_pll_i|general[0].gpll~PLL_OUTPUT_COUNTER|divclk}
set clk_aud_n {emu|pll|pll_inst|altera_pll_i|general[1].gpll~PLL_OUTPUT_COUNTER|divclk}
set_false_path -from [get_clocks $clk_sys_n] -to [get_clocks $clk_aud_n]
