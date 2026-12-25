// Sprinter PLD: accelerator and the data path between CPU and RAM. Transcribed from ACCELER.TDF, rules in pld_dcp.sv.
//
// LD r,r with equal registers selects a mode; the next memory data cycle is then repeated, one slot each, while the CPU
// waits. All CPU data pass through here: DO latches read data, MDO holds write data, AA is the address of the slot.
//
// Left out: STATE_EI, RETN, XMDH, ACC_TIME (no load). The buffer's two halves are equal, so it is 8 bits wide here.
//
// di_q is the CPU data bus one clk ago: the opcode registers take it when /MREQ ends.

module pld_accel
(
	input  logic        clk,
	input  logic        ce_r,
	input  logic        ce_f,
	input  logic        por,
	input  logic        nreset,
	input  logic        cen_p,          // rising edge of CLK_Z80
	input  logic  [2:0] ct,

	input  logic        ras, cas, mc_end, mc_type,
	output logic        ccontinue,

	input  logic [15:0] ai,
	input  logic  [7:0] di,
	input  logic  [7:0] di_q,
	output logic [15:0] ao,
	output logic  [7:0] dout,
	input  logic        nio, nrd, nwr, nmr, nrf, nm1, niom,
	input  logic  [7:0] dcp,

	input  logic [15:0] mdi,            // RAM data, valid before the middle of CT 6
	output logic [15:0] mdo,
	output logic [15:0] mdo_d,          // what mdo takes next: write data for the SDRAM
	output logic  [7:0] g_line,
	output logic        glisser,
	output logic        glisser_d,
	output logic        acc_on,
	input  logic        acc_ena,
	output logic        double_cas,
	output logic  [7:0] acc_dir,

	input  logic  [7:0] hddr,
	input  logic        hdd_flip
);

wire ct0 = ct[0], ct1 = ct[1], ct2 = ct[2];
wire _unused = &{1'b0, ras};

logic nmr_q, nm1_q, wr_c7, wr_c7_q;
always_ff @(posedge clk) {nmr_q, nm1_q, wr_c7_q} <= {nmr, nm1, wr_c7};
wire  mr_end = nmr & ~nmr_q;                       // clock of the opcode registers
wire  m1_end = nm1 & ~nm1_q;

// ---- opcodes
logic       m1m_q, prf_q, ed_q, reti_q, inout_q, blk_d, blk_q, mode_ena, mode3_z, rg_ena;
logic [2:0] fn_q, mode_q;
logic       mode3_q;
logic [7:0] rgacc_q;
wire        m1m  = nreset & m1m_q;
wire        op   = mr_end & m1m;
wire        prf  = op ? di_q == 8'hCB | di_q == 8'hDD | di_q == 8'hED | di_q == 8'hFD : prf_q;
wire        ed   = op ? di_q == 8'hED : ed_q;
wire        reti = op ? ed_q & di_q == 8'h4D : reti_q;
wire        inout_cmd = nio & (op ? (di_q == 8'hD3 | di_q == 8'hDB) & ~prf_q : inout_q);
wire  [2:0] fn   = op ? {3{di_q[7:6] == 2'b10 & ~prf_q}} & ~di_q[5:3] : fn_q;
logic [2:0] mode;
assign      mode = ~nreset | ~acc_ena ? 3'd0 : mr_end & mode_ena ? di_q[2:0] : mode_q;
wire        mode3 = nreset & ~mode3_z & (mr_end & mode_ena | mode3_q);
wire        blk   = ~nreset | ~mode3 | (m1_end ? blk_d : blk_q);    // ACC_BLK. mode3 lasts under a T-state: always 1
wire  [7:0] rgacc = mr_end & rg_ena ? di_q : rgacc_q;

always_comb
	case (mode)
		3'd1:    acc_dir = 8'b00100101;            // LD C,C  fill
		3'd2:    acc_dir = 8'b00001001;            // LD D,D  the next operand is the length
		3'd3:    acc_dir = 8'b00010101;            // LD E,E  fill down
		3'd4:    acc_dir = 8'b01000001;            // LD H,H  two bytes
		3'd5:    acc_dir = 8'b00100111;            // LD L,L  copy
		3'd7:    acc_dir = 8'b00010111;            // LD A,A  copy down
		default: acc_dir = 8'b00000000;
	endcase
wire [7:0] dir = acc_dir;
assign acc_on = dir[0];

always_ff @(posedge clk) begin
	if (por) begin
		{m1m_q, prf_q, ed_q, reti_q, inout_q, blk_d, mode_ena, mode3_z, mode3_q, rg_ena, fn_q, mode_q, rgacc_q} <= '0;
		blk_q <= 1'b1;
	end else begin
		{prf_q, ed_q, reti_q, inout_q, fn_q, mode_q, mode3_q, blk_q, rgacc_q} <=
			{prf, ed, reti, inout_cmd, fn, mode, mode3, blk, rgacc};
		m1m_q <= nreset & (cen_p ? ~nm1 : m1m);
		if (cen_p) begin
			mode3_z  <= mode3;
			mode_ena <= ~nm1 & ~prf & di[7:6] == 2'b01 & di[5:3] == di[2:0];
			rg_ena   <= nm1 & nrf & dir[3];
			blk_d    <= (nio & blk) | (~blk & reti);
		end
	end
end

// ---- steps of a repeated access
logic acc_go_q, acc_go_1, acc_end_q, start_r, step_r, inc_n, dcp_c4, dcp_c7, niom_r, alt_q;
wire  start   = nmr | ~nm1 | ~nrf | ~blk | ~dir[0] | mc_type;
wire  acc_go  = nmr | ~nm1 | acc_go_q;
wire  acc_end = ~nm1 | acc_end_q;
wire  acc_c   = ~acc_go & step_r;
wire  alt     = nreset & (wr_c7 & ~wr_c7_q | alt_q);
assign double_cas = dir[6] & ~start;
assign ccontinue  = acc_end;

logic  [7:0] acc_cnt, agr_q, xcnt, xagr;
logic  [9:0] aagr;
wire   [7:0] agr = nreset ? agr_q : 8'h00;
wire  [15:0] xsum = {xcnt, xagr} + {6'd0, aagr};
wire         x_ena = ~wr_c7 | (dir[1] & acc_c);
assign g_line = agr;

always_ff @(posedge clk) begin
	if (por) begin
		{start_r, step_r, inc_n, dcp_c4, dcp_c7, niom_r, wr_c7, alt_q, acc_go_1} <= '0;
		{acc_cnt, agr_q, xcnt, xagr, aagr, ao} <= '0;
		{acc_go_q, acc_end_q} <= '1;
	end else begin
		{acc_go_q, acc_end_q, alt_q, agr_q} <= {acc_go, acc_end, alt, agr};
		if (ce_r) begin
			start_r  <= start;
			step_r   <= (ct0 & ~nrd) | (ct1 & ~nwr);
			dcp_c4   <= dcp[7:4] == 4'hC & dcp[2:0] == 3'd4;
			inc_n    <= niom | nwr | ~dcp_c4;
			dcp_c7   <= dcp[7:4] == 4'hC & dcp[2:0] == 3'd7;
			niom_r   <= ~niom;
			wr_c7    <= niom | niom_r | nwr | ~dcp_c7;
			acc_go_1 <= acc_go;
			if (ct1) acc_go_q <= cas | start;
			if (~acc_go & acc_go_1) acc_end_q <= acc_cnt == 8'd1 | ~dir[2];
			if (~inc_n | (dir[4] & ~acc_go & acc_go_1)) agr_q <= start_r ? di : agr + 8'd1;
			if (start | (acc_c & dir[2])) acc_cnt <= start_r ? rgacc : acc_cnt - 8'd1;
			if (x_ena) begin
				if (start_r) begin
					aagr         <= {ai[9:8], di};
					{xcnt, xagr} <= {2'b00, ai[15:10], 8'h00};
				end else
					{xcnt, xagr} <= xsum;
			end
			if (start | (dir[5] & ~cas & (acc_go | (acc_go_1 & dir[6])))) ao <= start_r ? ai : ao + 16'd1;
		end
		if (nmr | ~nm1) acc_go_q  <= 1'b1;
		if (~nm1)       acc_end_q <= 1'b1;
		if (~nreset)    agr_q     <= 8'h00;
	end
end

// ---- buffer: 256 bytes, registered inputs and output
logic [7:0] buffer[0:255];
initial for (int i = 0; i < 256; i++) buffer[i] = 8'h00;
logic [7:0] ram_q, q, b_dr, b_wa, b_ra, xmd;
logic       ram_wr, b_wr;
wire  [7:0] ram_adr = alt ? xcnt : acc_cnt;
always_ff @(posedge clk) begin
	if (ce_r & b_wr) buffer[b_wa] <= b_dr;
	ram_q <= buffer[b_ra];
end

// ---- data
logic        hi, mcf;
logic  [7:0] do_q;
wire   [7:0] md   = hi ? mdi[15:8] : mdi[7:0];
wire         c1f  = inout_cmd & do_q == 8'h1F & ~nmr & ~nrd;   // IN / OUT (1F): that is the SIO inside the CPU chip
wire   [7:0] mdox = mc_end & hdd_flip ? hddr : di;
wire   [7:0] mdoy = dir[6] ? hddr : di;
logic  [7:0] mdox_q, mdoy_q;
assign dout      = c1f ? 8'h07 : do_q;
assign glisser_d = dir[1] ? &q : &di;
assign mdo_d     = ~cas ? mdo : nio & dir[1] ? {q, q} : {mdoy_q, mdox_q};

always_ff @(posedge clk) begin
	if (por) {ram_wr, b_wr, b_dr, b_wa, b_ra, q, hi, mcf, do_q, mdox_q, mdoy_q, mdo, glisser, xmd} <= '0;
	else begin
		do_q <= dout;
		if (ce_r) begin
			ram_wr <= ~nrd & ~acc_go & ct0 & dir[1];
			{b_wr, b_wa, b_ra, b_dr} <= {ram_wr, ram_adr, ram_adr, xmd};
			q      <= b_wr & b_wa == b_ra ? b_dr : ram_q;
			if (ct1 & ct2) hi <= ao[0];
			{mdoy_q, mdox_q} <= {mdoy, mdox};
			mdo     <= mdo_d;
			glisser <= glisser_d;
		end
		if (ce_f) begin
			mcf <= mc_end;
			if (mc_end & ~mcf) do_q <= md;
			case (fn[1:0])
				2'd0: xmd <= md;
				2'd1: xmd <= md | q;
				2'd2: xmd <= md ^ q;
				2'd3: xmd <= md & q;
			endcase
		end
	end
end

endmodule
