// Sprinter PLD: ROM, fast RAM and ISA decoding, their waits, TR-DOS switch, resets, CPU data bus. Transcribed from
// SP2_ACEX.TDF (UPDATE = 1), rules in pld_dcp.sv.

module pld_mem
(
	input  logic        clk,
	input  logic        ce_r,
	input  logic        por,
	input  logic        nreset,
	input  logic        kb_reset,       // 0 = Ctrl+Alt+Del
	output logic        reset_out,      // the PLD pulls /RESET
	input  logic        ct4, ct5,

	input  logic [15:0] a,
	input  logic  [7:0] di_q,
	input  logic        nio, nrd, nwr, nmr, nrf, nm1,

	// from pld_dcp and pld_accel
	input  logic        turbo, blk_r, v_ram, pn4q, ram, mc_write, mc_type, ras, niom, niomm,
	input  logic        hdd_data, hdd_flip, glisser, glisser_d,
	input  logic  [7:0] dcpp,
	input  logic  [7:0] cell_do,
	input  logic [11:0] page,
	input  logic  [3:0] typ,
	input  logic  [7:0] acc_do,
	output logic        dos,
	output logic        blk_mem,
	output logic  [7:0] all_mode,

	output logic        cs_rom, cs_cash, cs_isa, xacs,
	output logic        cs_fast,        // fast RAM alone: /CS_CASH also serves ISA, the board tells them apart by RA16
	output logic [17:14] ra,
	output logic        wait_n,         // WAIT_ROM & WAIT_ORIG

	output logic        we_out,         // 0 = this slot writes RAM
	output logic        we_out_d,       // the same, one 42 MHz clock earlier
	output logic        nwe,

	input  logic [15:0] md_in,          // device data during a port access
	output logic  [7:0] hddr,
	output logic        wr_port,        // CPU data go to the MD bus
	output logic        rd_kmps,

	// readable registers of the other PLD blocks
	input  logic  [7:0] keys,           // KEY/KEMS with TYPE0 = 0
	input  logic  [7:0] kemps,
	input  logic  [7:0] ay_do,

	output logic        niowr,          // ends a port write, one clock after /WR fell
	output logic  [7:0] dout,
	output logic        d_oe
);

logic niowr_r, niord_r;
assign niowr = nio | niowr_r;
wire  niord = nio | niord_r;
logic nmr_q, niowr_q, niord_q, nfetch_q, nmw_q, niomm_z, hclk_q;
wire  fetch = ~(nm1 | nmr);
wire  nmw   = nwr | nmr;
wire  hclk  = nwr & (nrd | niomm);
always_ff @(posedge clk)
	{nmr_q, niowr_q, niord_q, nfetch_q, nmw_q, niomm_z, hclk_q} <= {nmr, niowr, niord, ~fetch, nmw, niomm, hclk};
wire  mr_fall  = ~nmr & nmr_q;
wire  iowr     = niowr & ~niowr_q;
wire  iord     = niord & ~niord_q;

// ---- reset: at power-on and after a write to page A0 the PLD holds /RESET for up to 3 periods of CT4
logic [1:0] srst_q;
logic       ct4_q, res_r, isa_pg_a, srst_set_q;
wire        srst_set = nreset & (nmw & ~nmw_q ? isa_pg_a : srst_set_q);
wire  [1:0] srst = srst_set ? 2'd3 : (~ct4 & ct4_q) ? (srst_q == 2'd3 ? 2'd2 : {1'b0, srst_q[1]}) : srst_q;
assign reset_out = ~res_r;
always_ff @(posedge clk) begin
	ct4_q <= ct4;
	if (por) begin
		srst_q <= 2'd3;
		{res_r, isa_pg_a, srst_set_q} <= '0;
	end else begin
		srst_q     <= srst;
		srst_set_q <= srst_set;
		if (ce_r) begin
			res_r    <= kb_reset & srst == 2'd0;
			isa_pg_a <= blk_r & a[14] & a[15] & page[7:4] == 4'hA;
		end
	end
end

// ---- registers
logic       sys_ena2, a_5c, a_7b, dcp_8f, dcp_1b, dcp_fx, dcp_c3;
logic       nsys_q, sys_pg_q, cash_q, dos_q;
logic [7:0] rom_rg_q, isa_q, all_q;
wire        nsys   = nreset & (iowr & sys_ena2 ? ~a[6] : nsys_q);
wire  [7:0] rom_rg = ~nreset ? 8'h00 : iowr & (dcp_8f | (~nsys_q & a_5c)) ? di_q : rom_rg_q;
wire        sys_pg = nreset & (rom_rg[4] | (iowr & sys_ena2 & ~di_q[1] ? di_q[0] : sys_pg_q));
wire        cash_on = nreset & (iord & a_7b ? a[7] : cash_q);
wire  [7:0] isa_port = iowr & blk_r & dcp_fx ? di_q : isa_q;
assign      all_mode = ~nreset ? 8'hFF : iowr & dcp_c3 ? di_q : all_q;
assign      dos = ~nreset | (fetch & nfetch_q ? (~(pn4q & a[13:8] == 6'b111101) & dos_q) | a[14] | a[15] : dos_q);

always_ff @(posedge clk) begin
	if (por) begin
		{niowr_r, niord_r, all_q, dos_q} <= '1;
		{sys_ena2, a_5c, a_7b, dcp_8f, dcp_1b, dcp_fx, dcp_c3, nsys_q, sys_pg_q, cash_q, rom_rg_q, isa_q} <= '0;
	end else begin
		{nsys_q, rom_rg_q, sys_pg_q, cash_q, isa_q, all_q, dos_q} <= {nsys, rom_rg, sys_pg, cash_on, isa_port, all_mode, dos};
		niowr_r <= niowr;
		niord_r <= niord;
		if (ce_r) begin
			niowr_r  <= nwr | nio;
			niord_r  <= nrd | nio;
			sys_ena2 <= {a[7], a[5:0]} == 7'b0111100;
			a_5c     <= a[7:0] == 8'h5C;
			a_7b     <= a[6:0] == 7'h7B;
			dcp_8f   <= dcpp == 8'h8F;
			dcp_1b   <= dcpp == 8'h1B;
			dcp_fx   <= dcpp[7:4] == 4'hF;
			dcp_c3   <= dcpp == 8'hC3;
		end
	end
end

// ---- who answers a memory cycle
wire  isa_a20  = niowr | ~dcp_1b;
wire  pre_isa  = isa_port[7:4] != 4'b1101 | ~blk_r | ~a[14] | ~a[15];
wire  pre_rom  = nsys | a[14] | a[15] | cash_on;
wire  pre_cash = a[14] | a[15] | ~cash_on;
logic isa_l, rom_l, cash_l;
assign cs_isa  = nmr | (mr_fall ? ~nrf | pre_isa : isa_l);
assign cs_rom  = nmr | (mr_fall ? ~nrf | pre_rom | ~pre_cash : rom_l);
wire   cs_casht;
assign cs_fast  = cs_casht;
assign cs_casht = nmr | (mr_fall ? ~nrf | ~pre_rom | pre_cash : cash_l);
assign cs_cash = cs_casht & cs_isa & isa_a20;
assign blk_mem = ~pre_rom | ~pre_cash | ~pre_isa;
always_comb
	case ({pre_rom, pre_cash})
		2'b00: ra = 4'b1000;
		2'b01: ra = {rom_rg[3] ^ ~sys_pg, rom_rg[2:0]};
		2'b10: ra = {2'b01, rom_rg[1:0]};
		2'b11: ra = {~pre_isa, 1'b0, isa_port[2:1]};
	endcase

logic xacs_q;                                     // write strobe for the ROM
wire  xacs_w = ~nmw & nmw_q ? ~rom_rg[4] | a[14] | a[15] : xacs_q;
assign xacs = xacs_w | ~(~nmr & rom_rg[4]);

// ---- waits
logic [2:0] wt_r;
logic       wt_done;
wire        wait_romx = cs_rom & cs_isa;
wire        wait_orig = nmr | ct5 | all_mode[2] | (~(v_ram & a[14] & a[15]) & ~(a[14] & ~a[15])) | turbo;
assign wait_n = (wait_romx | wt_done) & wait_orig;
always_ff @(posedge clk) begin
	{isa_l, rom_l, cash_l, xacs_q} <= {cs_isa, cs_rom, cs_casht, xacs};
	if (por) begin
		{isa_l, rom_l, cash_l, xacs_q} <= '1;
		{wt_r, wt_done} <= '0;
	end else begin
		if (wait_romx) wt_done <= 1'b0;
		if (ce_r) begin
			wt_done <= ~wait_romx & wt_r == 3'd0;
			wt_r    <= wait_romx ? 3'd4 : wt_r == 3'd0 ? 3'd0 : wt_r - 3'd1;
		end
	end
end

// ---- RAM writes
wire   video_pg = page[7:4] == 4'b0101;
wire   nmwr     = mc_write | ram | blk_mem;
assign we_out   = nmwr | (video_pg & (page[2] | (page[3] & glisser)));
assign we_out_d = nmwr | (video_pg & (page[2] | (page[3] & glisser_d)));
logic  nwe_q, mc_type_r;
assign nwe      = ~nreset | nwe_q;
assign wr_port  = ~(nio | nwr) & mc_type_r;
assign rd_kmps  = niom | nrd | typ != 4'd7;
always_ff @(posedge clk) begin
	if (por) {nwe_q, mc_type_r} <= 2'b10;
	else begin
		nwe_q <= nwe;
		if (ce_r) begin
			nwe_q     <= we_out | ras;
			mc_type_r <= mc_type;
		end
		if (~nreset) nwe_q <= 1'b1;
	end
end

// ---- CPU data bus
logic [7:0] hddr_q, mdp, mdp_q;
logic       nwr_ras, ras_z, niom_z;
wire        nwr_r = ras & ~ras_z ? nwr : nwr_ras;
// /IO and /WR end together: the enable is the one before that
assign hddr = hclk & ~hclk_q & hdd_data & ~niom_z ? (nwr_r ? md_in[15:8] : di_q) : hddr_q;
assign mdp  = ~(niomm & ~niomm_z) ? mdp_q : typ[0] ? md_in[15:8] : hdd_flip & hdd_data ? hddr_q : md_in[7:0];
always_ff @(posedge clk) begin
	ras_z  <= ras;
	niom_z <= niom;
	if (por) {hddr_q, mdp_q, nwr_ras} <= '0;
	else     {hddr_q, mdp_q, nwr_ras} <= {hddr, mdp, nwr_r};
end

logic [7:0] pdd;
always_comb
	case (typ[2:1])
		2'b11: pdd = mdp;
		2'b10: pdd = typ[0] ? kemps : keys;
		2'b01: pdd = typ[0] ? ay_do : cell_do;
		2'b00: pdd = 8'hFF;
	endcase
assign dout = nio ? acc_do : pdd;
assign d_oe = ~(niord | dcpp[7:4] == 4'd0 | dcpp[7:4] == 4'd3) | ~(nmr | nrd | blk_mem);

endmodule
