// The Sprinter's PLD: bus and accelerator (pld), video (pld_video), keyboard, mouse and sound (pld_io).

module pld_top
(
	input  logic        clk,            // 84 MHz
	input  logic        por,
	input  logic        game,           // configuration Game
	output logic        ce_f,
	output logic  [2:0] ct,

	output logic        cen_p, cen_n,
	input  logic        nreset,
	output logic        reset_out, int_x,
	input  logic [15:0] a,
	input  logic  [7:0] di,
	output logic  [7:0] dout,
	output logic        d_oe,
	input  logic        nio, nrd, nwr, nmr, nrf, nm1,
	output logic        nwait,

	output logic        mc_type, double_cas, blk_c, we_out,
	output logic [11:0] row, col,
	output logic  [1:0] mca,
	input  logic [15:0] mdi,
	output logic [15:0] mdo, mdo_d,

	output logic        cs_rom, cs_cash, cs_isa, cs_fast,
	output logic [17:14] ra,

	output logic [11:0] ma,
	output logic        wr_awg, wr_dwg, rd_kmps, wr_port, turbo,
	input  logic [15:0] md_in,
	output logic  [7:0] dcpp,

	input  logic        turbo_inv,      // the turbo switch from the menu
	input  logic        kbd_clk, kbd_dat, tape, mouse,
	input  logic        sync_h, sync_v,
	output logic        tape_out, blank, pix_ce,
	output logic [15:0] va,
	output logic  [3:0] v_we,
	output logic [31:0] v_d,
	input  logic [31:0] v_q,
	output logic  [3:0] lvl_a, lvl_b, lvl_c,
	input  logic        reset_mute,
	output logic [15:0] dac,
	output logic        dac_l, dac_r, dac_step, blaster,
	output logic  [4:0] dac_rate,
	output logic        beeper,
	output logic signed [15:0] audio_l, audio_r
);

logic        ce_r, kb_reset, turbo_hand, cas, mc_write, nres, niom, niowr, typ0, acc_dir1, sp_scr, sp_sa, scr128, vram_wr_n;
logic        intt, vga_switch, copy_h;
logic  [5:0] vct, cth, bct;
logic  [8:0] ctv;
logic  [6:0] ctf;
logic  [7:0] keys, kemps, ay_do, g_line, all_mode, page_lo, border, hold, rgmod, di_q;
logic  [9:0] ga, mouse_x, mouse_y;
logic [15:0] ao;
assign ct       = vct[2:0];
assign tape_out = border[3];
always_ff @(posedge clk) di_q <= di;

pld bus
(
	.clk, .por, .game, .ce_r, .ce_f, .ct(bct), .ct5_clr(copy_h), .clk_z80(), .cen_p, .cen_n, .nreset, .reset_out, .a, .di, .dout, .d_oe,
	.nio, .nrd, .nwr, .nmr, .nrf, .nm1, .nwait, .turbo_hand(turbo_hand ^ turbo_inv), .kb_reset,
	.ras(), .cas, .nwe(), .mc_type, .mc_begin(), .mc_end(), .double_cas, .blk_c, .we_out, .we_out_d(), .rfc(),
	.row, .col, .mca, .mdi, .mdo, .mdo_d, .cs_rom, .cs_cash, .cs_isa, .cs_fast, .xacs(), .ra,
	.ma, .wr_awg, .wr_dwg, .rd_kmps, .wr_port, .turbo, .md_in, .keys, .kemps, .ay_do,
	.dcpp, .niom, .niowr, .ao, .ga, .graf(), .sp_scr, .sp_sa, .scr128, .vram_wr_n, .g_line, .all_mode,
	.nres, .mc_write, .typ0, .acc_dir1, .page_lo
);

pld_video video
(
	.clk, .ce_r, .ce_f, .por, .game, .nreset, .nres, .ct(vct), .cth, .ctv, .ctf, .sync_h, .sync_v, .hold,
	.wr_n(vram_wr_n), .cas, .ga, .ao(ao[9:0]), .mdo, .double_cas, .zx_sa(sp_sa),
	.zx_screen(sp_scr & ~(a[13] & ~g_line[7]) & ~g_line[6] & (game ? all_mode[3] : ~all_mode[0])), .zxs(g_line[5:0]), .scr128,
	.mode_page(rgmod[0]), .screen_off(rgmod[2]), .border(border[2:0]), .intt, .va, .v_we, .v_d, .v_q, .pix_ce, .blank, .copy_h
);

pld_io io
(
	.clk, .ce_r, .por, .game, .nreset, .nres, .ct(vct), .cth, .ctv8(ctv[8]), .intt, .a, .di, .di_q, .nio, .nwr, .nm1, .niom, .niowr,
	.dcpp, .typ0, .page(page_lo), .mdo, .mc_write, .cas, .acc_dir1, .key_int_ena(all_mode[0] & (all_mode[3] | game)),
	.kbd_clk, .kbd_dat, .tape, .mouse, .keys, .kemps, .ay_do, .turbo_hand, .vga_switch, .kb_reset, .int_x,
	.border, .hold, .rgmod, .mouse_x, .mouse_y, .reset_mute, .lvl_a, .lvl_b, .lvl_c, .dac, .dac_l, .dac_r, .dac_step, .dac_rate, .blaster,
	.audio_l, .audio_r
);

assign beeper = border[4] & ~game;

endmodule
