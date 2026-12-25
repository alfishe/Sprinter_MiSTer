// Sprinter PLD: port table, page registers, memory cycle, waits, CPU clock. Transcribed from DCP.TDF (UPDATE = 1).
//
// Signals keep the names of the source in lower case; a leading slash became "n".
//
// clk is 84 MHz. ce_r / ce_f mark the clk on which a register of the rising / falling edge of the PLD's 42 MHz clock
// updates. Rules of the transcription, the same in every pld_*.sv file:
//  - a register with an asynchronous set or clear is a wire with the forced value on top of the stored one (x = f(x_q));
//    the last lines of its always block store the forced value too: a clock edge during the set or clear does nothing;
//  - a register clocked by a CPU strobe takes its new value in the clk in which the strobe changes. Bus data are those
//    of the clk before (di_q), so the bus needs no hold time;
//  - por puts back the power-up state, for a new configuration of the PLD.
//
// Left out: CLK84 / CTZ, KP11_MIX, RD_KP11, HDD_W (no load), TEST_R / RA (unused with UPDATE = 1), NMI_ENA (always 1).
//
// col, blk_c and we_c are for the SDRAM: the DRAM column and the decision to access, one 42 MHz clock early.

module pld_dcp
(
	input  logic        clk,
	input  logic        ce_r,
	input  logic        ce_f,
	input  logic        por,
	input  logic        game,           // the Game configuration; known 300 clk before por ends
	input  logic        nreset,
	output logic        nres,           // power-on preset, 0 until the first CT0

	input  logic  [2:0] ct,
	input  logic        ct4,            // REFRESH
	input  logic        ccontinue,
	input  logic        acc_on,
	input  logic        double_cas,
	input  logic        blk_mem,
	input  logic        turbo_hand,
	input  logic        dos,
	input  logic  [7:0] g_line,

	input  logic [15:0] a,              // from the accelerator's address register
	input  logic  [7:0] di,
	input  logic  [7:0] di_q,
	input  logic  [7:0] md,             // read data latched by the accelerator block
	input  logic        nio, nrd, nwr, nmr, nrf, nm1,

	output logic        ras, cas, mc_end, mc_begin, mc_type, mc_write,
	output logic [11:0] ma,
	output logic  [1:0] mca,
	output logic [11:0] row, col,
	output logic        blk_c,

	output logic        clk_z80, cen_p, cen_n,
	output logic        turbo,
	output logic        nwait,

	output logic        niom, niomm,
	output logic  [7:0] dcpp,
	output logic  [7:0] dout,
	output logic [11:0] page,
	output logic  [3:0] typ,
	output logic        wr_awg, wr_dwg,
	output logic        hdd_data, hdd_flip,

	output logic        cs_ram, ram, blk_r, v_ram, pn4q, scr128,
	output logic  [9:0] ga,
	output logic        graf, sp_scr, sp_sa,
	output logic        rfc_o
);

wire ct0 = ct[0], ct1 = ct[1], ct2 = ct[2];

wire  niowr = nio | nwr | ~nm1;
logic nio_q, nmr_q, niowr_q;                    // strobes one clk ago
always_ff @(posedge clk) {nio_q, nmr_q, niowr_q} <= {nio, nmr, niowr};

// ---- clocks
logic clk21, tgl, turbo_z, starting;
logic [5:0] pg3;
wire  clk_z80_d = (clk21 & turbo) | (tgl & ~turbo);
assign cen_p = ce_f & clk_z80_d & ~clk_z80;
assign cen_n = ce_f & ~clk_z80_d & clk_z80;
logic tb_sw;
wire  turbo_z_v = ~nreset | turbo_z;

always_ff @(posedge clk) begin
	if (por) begin
		{nres, clk21, tgl, clk_z80, turbo} <= '0;
		turbo_z <= 1'b1;
	end else begin
		if (ce_r) begin
			if (ct0) nres <= 1'b1;
			clk21 <= ~(ct0 ^ ct2);
			tgl   <= tgl ^ (~ct2 & ct1);
			turbo <= turbo_z_v;
		end
		if (ce_f) clk_z80 <= clk_z80_d;
		turbo_z <= ~nreset | (cen_p & ~nrf ? tb_sw & turbo_hand : turbo_z);
	end
end

// ---- CPU requests
logic mem_rw_q, io_rw_q, io_rwm_q, iorw1_q, iorw2_q, mc_rq;
wire  mem_rw = nmr | (nmr_q ? ~nrf | blk_mem : mem_rw_q);
wire  io_rw  = ~nm1 | io_rw_q;
wire  io_rwm = (nio & ~io_rw) | (~nio & nio_q ? ~nm1 : io_rwm_q);
wire  iorw1  = nio | iorw1_q;
wire  iorw2  = nio | iorw2_q;

always_ff @(posedge clk) begin
	if (por) {mem_rw_q, io_rw_q, io_rwm_q, iorw1_q, iorw2_q, mc_rq} <= 6'b111110;
	else begin
		mem_rw_q <= mem_rw;
		io_rwm_q <= io_rwm;
		io_rw_q  <= ce_r ? nio : io_rw;
		iorw1_q  <= ce_r ? io_rw : iorw1;
		iorw2_q  <= ce_r ? iorw1 : iorw2;
		if (ce_f) mc_rq <= (mem_rw & iorw2) | (nrd & nwr);
		if (~nm1) io_rw_q <= 1'b1;
		if (nio)  {iorw1_q, iorw2_q} <= '1;
	end
end

// ---- memory slot
logic mc_begin_q, mc_end_q, mc_type_q, mc_write_q, ras_q, cas_q, rft_q, rfc, ct4_q, graf_x;
wire  idle = nmr & nio;
assign mc_begin = idle | mc_begin_q;
assign mc_end   = ~idle & mc_end_q;
assign mc_type  = ~nres | mc_type_q;
assign mc_write = ~nres | mc_write_q;
assign ras      = ~nres | ras_q;
assign cas      = ~nres | cas_q;
wire   rft      = ~rfc | (rft_q & ~(ct4 & ~ct4_q));
assign blk_c    = (graf_x ^ graf) & ~mc_type;
assign rfc_o    = rfc;

always_ff @(posedge clk) begin
	ct4_q <= ct4;
	if (por) begin
		{mc_begin_q, mc_type_q, mc_write_q, ras_q, cas_q, rft_q} <= '1;
		{mc_end_q, rfc, graf} <= '0;
	end else begin
		mc_begin_q <= mc_begin;
		mc_end_q   <= mc_end;
		mc_type_q  <= mc_type;
		mc_write_q <= mc_write;
		ras_q      <= ras;
		cas_q      <= cas;
		rft_q      <= rft;
		if (ce_r) begin
			if (ct1 & ct2) begin
				mc_begin_q <= mc_rq;
				mc_type_q  <= mc_rq | mc_end;
				mc_write_q <= mc_rq | cs_ram | nwr | mc_end;
				rfc        <= ~mc_rq | rft;
			end
			if (ct0 & ct2) begin
				if (~mc_begin & ccontinue & ~blk_c) mc_end_q <= 1'b1;
				graf <= graf_x;
			end
			if (~ct1 & ~(ct0 ^ mc_type) & (~mc_type | ~rfc)) ras_q <= ct2;
			if (~ct1 & (ct0 ^ mc_type) & (~mc_type | ~rfc))  cas_q <= ct2 | blk_c;
		end
		if (idle)  {mc_begin_q, mc_end_q} <= 2'b10;
		if (~nres) {mc_type_q, mc_write_q, ras_q, cas_q} <= '1;
	end
end

// ---- table: 256 x 16, registered inputs and outputs. The upper half of the block RAM keeps the power-up contents
// of the low bytes. The high bytes are never written: MEM_D takes them from the output
logic [7:0] table_lo[0:511];
logic [7:0] table_hi[0:255];
initial begin
	$readmemh("rtl/pld/dcp_table_lo.hex", table_lo);
	$readmemh("rtl/pld/dcp_table_hi.hex", table_hi);
end
logic  [7:0] pgs, war, rar, dr;
logic        mem_wr_q, wr_r, mw1, mw2;
logic [15:0] q, ram_q;
wire         mem_wr = ~nio & mem_wr_q;
logic  [8:0] init_a = 0;                               // while por: copies the upper half down
logic  [7:0] init_wa;
logic        init_we = 0;
wire         t_we = por ? init_we : ce_r & wr_r;
wire   [8:0] t_wa = {1'b0, por ? init_wa : war};
wire   [7:0] t_d  = ~por ? dr : game & init_wa == 8'hEE ? 8'h41 : ram_q[7:0];   // Game: the BIOS returns to the program
wire   [8:0] t_ra = por ? init_a : {1'b0, rar};
always_ff @(posedge clk) begin
	if (t_we) table_lo[t_wa] <= t_d;
	ram_q[7:0]  <= table_lo[t_ra];
	ram_q[15:8] <= table_hi[rar];
end
always_ff @(posedge clk) begin
	init_a  <= por ? {1'b1, init_a[7:0] + 8'd1} : 9'h100;
	init_wa <= init_a[7:0];
	init_we <= por & init_a[8];
	if (por) begin
		{mem_wr_q, wr_r, mw1, mw2, war, rar, dr, q} <= '0;
	end else begin
		mem_wr_q <= mem_wr;
		if (ce_r) begin
			mw1 <= mc_end & ~nwr;
			mw2 <= mw1;
			if (ct1) mem_wr_q <= dcpp[7] & dcpp[6] & starting & mw2;
			{wr_r, war, rar, dr} <= {mem_wr, pgs, pgs, di};
			q <= {ram_q[15:8], wr_r & war == rar ? dr : ram_q[7:0]};
		end
		if (nio) mem_wr_q <= 1'b0;
	end
end
assign dout = q[7:0];
assign page = q[11:0];
assign typ  = q[15:12];
assign graf_x = q[7:4] == 4'b0101;


// ---- internal code of the port
logic [7:0] dcpp_q, dd_q;
logic       dcp_res, mc_end_r;
wire        dc_run = mc_end & dcp_res;
assign      dcpp = dc_run ? dcpp_q : 8'h00;
wire  [7:0] dd   = dc_run ? dd_q : 8'h00;
always_ff @(posedge clk) begin
	if (por) {dcpp_q, dd_q, dcp_res, mc_end_r} <= '0;
	else begin
		dcpp_q <= dcpp;
		dd_q   <= dd;
		if (ce_r) begin
			dcp_res  <= starting & ~nio & nm1;
			mc_end_r <= mc_end;
			if (~mc_end_r & dc_run) begin
				dcpp_q <= md;
				dd_q   <= &md[7:4] ? {2'b11, pg3} : md;
			end
		end
	end
end

// ---- registers written through ports
logic [7:0] cnf_q, sc_q, pn_q;
logic       arom16_q, tb_sw_q, sys_q, sys_ena, sc_ena, pn_ena;
wire  iowr  = niowr & ~niowr_q;                    // the end of the write
wire  [7:0] cnf    = ~nreset ? 8'h00 : iowr & sys_ena & di_q[2] ? di_q : cnf_q;
wire        arom16 = nreset & (iowr & sys_ena & ~di_q[1] ? di_q[0] : arom16_q);
assign      tb_sw  = ~nreset | (iowr & sys_ena & di_q[1] ? di_q[0] : tb_sw_q);
wire        sys    = nreset & (iowr & sys_ena ? ~a[6] : sys_q);
wire  [7:0] sc     = ~nreset | cnf[6] ? 8'h00 : iowr & sc_ena ? di_q : sc_q;
wire  [7:0] pn_w   = iowr & pn_ena ? di_q : pn_q;
wire  [7:0] pn;
assign pn[4:0] = ~nreset | cnf[5]  ? 5'd0 : pn_w[4:0];
assign pn[5]   = ~nreset | (cnf[5] & ~cnf[7]) ? 1'b0 : pn_w[5];    // two clears in the source; the compiler ORs them
assign pn[7:6] = ~nreset | ~cnf[7] ? 2'd0 : pn_w[7:6];

always_ff @(posedge clk) begin
	if (por) begin
		{cnf_q, sc_q, pn_q, arom16_q, sys_q, sys_ena, sc_ena, pn_ena} <= '0;
		tb_sw_q <= 1'b1;
	end else begin
		{cnf_q, sc_q, pn_q, arom16_q, sys_q, tb_sw_q} <= {cnf, sc, pn, arom16, sys, tb_sw};
		if (ce_r) begin
			sys_ena <= dcpp[7:4] == 4'hC & dcpp[2:0] == 3'd6;
			sc_ena  <= dcpp[7:4] == 4'hC & dcpp[2:0] == 3'd0;
			pn_ena  <= dcpp[7:4] == 4'hC & dcpp[2:0] == 3'd1;
		end
	end
end
assign blk_r  = sc[4];
assign v_ram  = pn[2];
assign scr128 = pn[3];
assign pn4q   = pn[4];

// ---- pages
wire  [1:0] spr = ~{2{sc[1]}} & {dos, pn[4] | ~dos};
wire        sc_l = ~(sc[0] & sys);
assign      pg3 = {~pn[7], 1'b1, (sc[4] & ~cnf[7]) | (cnf[7] & pn[6]), pn[2:0]};
wire  [5:0] pg0 = {2'b10, sc[0] | ~sys, arom16 & sc_l, (spr[1] & sc_l) | ~sys, (spr[0] & sc_l) | ~sys};
logic [5:0] mpgs;
always_comb
	case (a[15:14])
		2'd0:    mpgs = pg0;
		2'd1:    mpgs = 6'h29;                         // E9
		2'd2:    mpgs = 6'h2A;                         // EA
		default: mpgs = pg3;
	endcase

logic starting_q;                                  // 1 after the first port read
assign starting = nreset & (starting_q | (~nio & ~nrd));
always_ff @(posedge clk) begin
	starting_q <= ~por & starting;
	if (por) pgs <= 8'h00;
	else if (ce_f) begin
		if (nio & ~(&a[15:14] & ~starting)) pgs <= {2'b11, mpgs};
		else if (mc_end)                    pgs <= dd;
		else                                pgs <= 8'h00;
	end
end

assign ram    = ~(a[14] | a[15] | (sc[0] & sys));
assign cs_ram = nmr | ram | ~nrf;

// ---- address for the DRAM and, between accesses, for the latches of the board
logic  [1:0] ma_ct;
logic  [2:0] hdd_a;
logic        niomm_q, niomx_q, niomy_q, niomz_q, niom_q, wr_tm9_q, wr_tm9_qq, awg_q, awg_c;
logic  [3:0] wt_ct_q;
logic        ports_x;
wire   niomx  = ~nres | niomx_q;
wire   niomy  = ~ports_x | niomy_q;
wire   niomz  = ~ports_x | niomz_q;
assign niomm  = ~nres | niomm_q;
assign niom   = nio | ~nm1 | niom_q;
wire   wr_tm9 = ~nres | wr_tm9_q;

assign ga  = graf ? {2'b10, g_line} : {2'b00, q[3:0], a[13:10]};
assign row = io_rw ? {1'b0, ga[3], ga[1:0], a[9:2]}
                   : {1'b0, cnf[4], pn[5], dos, nwr, a[15:14], a[6:5], a[13], a[7], a[2]};
assign col = io_rw ? {2'b00, ga[3:2], q[7:4], ga[7:4]} : {2'b00, cnf[4:3], 8'h40};
wire [11:0] ctl = io_rw ? {hdd_a, 5'd0, nwr, 1'b1, a[6:5]}
                        : {hdd_a, q[8:6], q[5:4] & ~{niomz, niomy}, nwr, q[2], a[6:5]};

always_ff @(posedge clk) begin
	if (por) {ma, ma_ct, mca, hdd_a} <= '0;
	else if (ce_r) begin
		if (clk21) begin
			ma    <= ma_ct[1] ? ctl : ma_ct[0] ? col : row;
			ma_ct <= ct2 & ~ct1 ? 2'd0 : ma_ct + 2'd1;
		end
		if (ct2 & ct1) mca <= a[1:0];
		case ({a[14], a[2:0]})
			4'd1, 4'd2, 4'd3, 4'd4, 4'd5: hdd_a <= a[2:0];
			4'd10, 4'd12: hdd_a <= 3'd6;
			4'd11, 4'd13: hdd_a <= 3'd7;
			default:      hdd_a <= 3'd0;
		endcase
	end
end

wire   awg   = ~awg_c | (awg_q & ~(wr_tm9_qq & ~wr_tm9));
assign wr_awg = awg;
assign wr_dwg = ~mc_begin;

// ---- device phase of a port access and its waits
wire [3:0] wt_ct = mc_end ? wt_ct_q : 4'd15;
wire   wt_0  = wt_ct == 4'd0;
wire   hdd_ena = q[7:5] == 3'b101;
logic  wt_0r, wt_1r, iow1, iow2, no_io_wait, q_data;
wire   iow2_v = ~no_io_wait | iow2;
logic [3:0] w_tab;
always_comb
	case (q[14:12])
		3'd0, 3'd1: w_tab = 4'd2;
		3'd2, 3'd3: w_tab = turbo ? 4'd4 : 4'd1;
		3'd4:       w_tab = turbo ? 4'd7 : 4'd1;
		3'd5:       w_tab = turbo ? 4'd7 : 4'd2;
		3'd6:       w_tab = 4'd7;
		default:    w_tab = 4'd10;
	endcase

always_ff @(posedge clk) begin
	wr_tm9_qq <= wr_tm9;
	if (por) begin
		{niomm_q, niomx_q, niomy_q, niomz_q, niom_q, wr_tm9_q, awg_q, wt_ct_q, iow2} <= '1;
		{ports_x, wt_0r, wt_1r, iow1, no_io_wait, awg_c, q_data, hdd_data} <= '0;
		no_io_wait <= 1'b1;
	end else begin
		{niomm_q, niomx_q, niomy_q, niomz_q, niom_q} <= {niomm, niomx, niomy, niomz, niom};
		{wr_tm9_q, awg_q, wt_ct_q, iow2} <= {wr_tm9, awg, wt_ct, iow2_v};
		if (ce_r) begin
			awg_c      <= awg;
			wt_0r      <= wt_0;
			wt_1r      <= wt_ct[3:1] == 3'd0;
			ports_x    <= dcpp[7:4] == 4'd2 | dcpp[7:4] == 4'd1;
			no_io_wait <= ~(a[7:5] == 3'b111 & a[2] & ~turbo & dos);
			iow2       <= iow1;
			q_data     <= q[11:8] == 4'd0;
			hdd_data   <= hdd_ena & q_data & ports_x;
			if (clk21) begin
				iow1     <= wt_0;
				wr_tm9_q <= ~ma_ct[1] | (~nio & ~ports_x);
				niomm_q  <= io_rw | ~mc_end | wt_0r;
				niomx_q  <= niomm;
				niomy_q  <= niomx | ~mc_end | wt_1r;
				niomz_q  <= (a[8] ^ nrd) | niomx | ~mc_end | wt_1r;
				niom_q   <= niomx & niom;
				wt_ct_q  <= niom ? w_tab : wt_0r ? 4'd0 : wt_ct - 4'd1;
			end
		end
		if (~nres)       {niomm_q, niomx_q, wr_tm9_q} <= '1;
		if (~ports_x)    {niomy_q, niomz_q} <= '1;
		if (nio | ~nm1)  niom_q  <= 1'b1;
		if (~mc_end)     wt_ct_q <= 4'd15;
		if (~no_io_wait) iow2    <= 1'b1;
	end
end
assign nwait = (io_rwm | iow2_v) & (mc_end | mem_rw | (~turbo & ~acc_on));

// ---- second half of a 16-bit transfer
logic hdd_flip_q, code2x, niom_z, dc_z;
assign hdd_flip = nreset & ~(dc_z & ~double_cas) &
                  (niom & ~niom_z & hdd_ena & code2x ? ~hdd_flip_q & q[11:8] == 4'd0 : hdd_flip_q);
always_ff @(posedge clk) begin
	{niom_z, dc_z} <= {niom, double_cas};
	if (por) {hdd_flip_q, code2x} <= '0;
	else begin
		hdd_flip_q <= hdd_flip;
		if (ce_r) code2x <= dcpp[7:4] == 4'd2;
	end
end

// ---- to the video
always_comb begin
	sp_scr = 1'b0;
	sp_sa  = 1'b0;
	case (a[15:14])
		2'd1: sp_scr = ~graf;
		2'd2: sp_sa  = pg3[1];
		2'd3: begin sp_scr = ~graf & pg3[5:2] == 4'b1101 & pg3[0]; sp_sa = pg3[1]; end
		default: ;
	endcase
end

endmodule
