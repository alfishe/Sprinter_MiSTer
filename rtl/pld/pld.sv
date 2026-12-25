// The Sprinter's PLD (EP1K30), configuration Standard. pld_dcp describes the rules of the transcription.
//
// Ports, paging, memory cycle, waits, accelerator, resets. pld_top adds video, sound, keyboard and mouse. CT also runs in
// the video block; its lock to the sync clears CT5 through ct5_clr.

module pld
(
	input  logic        clk,            // 84 MHz
	input  logic        por,            // not configured: all registers at their power-up values
	input  logic        game,           // configuration Game, not Standard: one cell of the port table here
	output logic        ce_r,           // the clk on which registers of the rising / falling 42 MHz edge update
	output logic        ce_f,
	output logic  [5:0] ct,
	input  logic        ct5_clr,        // may stay open

	// CPU
	output logic        clk_z80, cen_p, cen_n,
	input  logic        nreset,
	output logic        reset_out,
	input  logic [15:0] a,
	input  logic  [7:0] di,
	output logic  [7:0] dout,
	output logic        d_oe,
	input  logic        nio, nrd, nwr, nmr, nrf, nm1,
	output logic        nwait,
	input  logic        turbo_hand,     // the F12 switch
	input  logic        kb_reset,

	// RAM slot. row is final at CT 0, col / bank decisions one 42 MHz clock before the DRAM's /CAS
	output logic        ras, cas, nwe, mc_type, mc_begin, mc_end, double_cas, blk_c, we_out, we_out_d, rfc,
	output logic [11:0] row, col,
	output logic  [1:0] mca,
	input  logic [15:0] mdi,
	output logic [15:0] mdo, mdo_d,

	// ROM, fast RAM
	output logic        cs_rom, cs_cash, cs_isa, xacs, cs_fast,
	output logic [17:14] ra,

	// board: latches on the MA lines, device data
	output logic [11:0] ma,
	output logic        wr_awg, wr_dwg, rd_kmps, wr_port, turbo,
	input  logic [15:0] md_in,
	input  logic  [7:0] keys, kemps, ay_do, // readable registers of the blocks to come

	// to the blocks to come
	output logic  [7:0] dcpp,
	output logic        niom, niowr,
	output logic [15:0] ao,
	output logic  [9:0] ga,
	output logic        graf, sp_scr, sp_sa, scr128,
	output logic        vram_wr_n,      // MC_WRITE or transparent byte
	output logic  [7:0] g_line, all_mode,
	output logic        nres, mc_write, typ0, acc_dir1,
	output logic  [7:0] page_lo
);

logic [7:0] di_q;
always_ff @(posedge clk) begin
	di_q <= di;
	ce_r <= por | ce_f;
end
assign ce_f = ~ce_r;

logic       ct_hi;
logic [5:0] ct_q;
assign ct = {ct_q[5] & ~(ct5_clr === 1'b1), ct_q[4:0]};
always_ff @(posedge clk)
	if (por) {ct_q, ct_hi} <= '0;
	else begin
		ct_q <= ct;
		if (ce_r) begin
			case (ct[2:0])
				3'd0:       ct_q[2:0] <= 3'd1;
				3'd1:       ct_q[2:0] <= 3'd2;
				3'd2, 3'd3: ct_q[2:0] <= 3'd4;
				3'd4:       ct_q[2:0] <= 3'd5;
				3'd5:       ct_q[2:0] <= 3'd6;
				default:    ct_q[2:0] <= 3'd0;
			endcase
			ct_hi <= ct[0] & ct[2];
			if (ct_hi) ct_q[5:3] <= ct[5:3] + 3'd1;
		end
	end

logic        ccontinue, acc_on, blk_mem, dos, nwait_dcp, wait_n, niomm, hdd_data, hdd_flip;
logic        cs_ram, ram, blk_r, v_ram, pn4q, glisser, glisser_d;
logic  [7:0] acc_do, cell_do, acc_dir, hddr;
logic [11:0] page;
logic  [3:0] typ;
assign typ0     = typ[0];
assign acc_dir1 = acc_dir[1];
assign page_lo  = page[7:0];

pld_dcp dcp
(
	.clk, .ce_r, .ce_f, .por, .game, .nreset, .nres, .ct(ct[2:0]), .ct4(ct[4]), .ccontinue, .acc_on, .double_cas, .blk_mem,
	.turbo_hand, .dos, .g_line, .a(ao), .di, .di_q, .md(acc_do), .nio, .nrd, .nwr, .nmr, .nrf, .nm1,
	.ras, .cas, .mc_end, .mc_begin, .mc_type, .mc_write, .ma, .mca, .row, .col, .blk_c,
	.clk_z80, .cen_p, .cen_n, .turbo, .nwait(nwait_dcp), .niom, .niomm, .dcpp, .dout(cell_do), .page, .typ,
	.wr_awg, .wr_dwg, .hdd_data, .hdd_flip, .cs_ram, .ram, .blk_r, .v_ram, .pn4q, .scr128,
	.ga, .graf, .sp_scr, .sp_sa, .rfc_o(rfc)
);

pld_accel accel
(
	.clk, .ce_r, .ce_f, .por, .nreset, .cen_p, .ct(ct[2:0]), .ras, .cas, .mc_end, .mc_type, .ccontinue,
	.ai(a), .di, .di_q, .ao, .dout(acc_do), .nio, .nrd, .nwr, .nmr, .nrf, .nm1, .niom, .dcp(dcpp),
	.mdi, .mdo, .mdo_d, .g_line, .glisser, .glisser_d, .acc_on, .acc_ena(all_mode[0]), .double_cas, .acc_dir,
	.hddr, .hdd_flip
);

pld_mem mem
(
	.clk, .ce_r, .por, .nreset, .kb_reset, .reset_out, .ct4(ct[4]), .ct5(ct[5]), .a, .di_q,
	.nio, .nrd, .nwr, .nmr, .nrf, .nm1, .turbo, .blk_r, .v_ram, .pn4q, .ram, .mc_write, .mc_type, .ras,
	.niom, .niomm, .hdd_data, .hdd_flip, .glisser, .glisser_d, .dcpp, .cell_do, .page, .typ, .acc_do,
	.dos, .blk_mem, .all_mode, .cs_rom, .cs_cash, .cs_isa, .cs_fast, .xacs, .ra, .wait_n, .we_out, .we_out_d, .nwe,
	.md_in, .hddr, .wr_port, .rd_kmps, .keys, .kemps, .ay_do, .niowr, .dout, .d_oe
);

assign nwait     = nwait_dcp & wait_n;
assign vram_wr_n = mc_write | (glisser & page[3] & page[7:4] == 4'b0101);

endmodule
