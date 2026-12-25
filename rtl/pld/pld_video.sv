// Sprinter PLD: video. Transcribed from VIDEO2.TDF (MODE = SPRINTER, MOUSE = NO) and the sync part of SP2_ACEX.TDF; rules
// in pld_dcp.sv.
//
// Six accesses to the video RAM per 7 MHz pixel (VCM): picture byte, colour byte, a CPU write, a mode word, and the
// palette twice. The address register VLA changes on ce_r. The board's SRAM answers after more than half a period, so
// the PLD takes a picture byte in the middle of the next period; the block RAM here has it ready by then, and the
// capture registers update on the same edges as in the PLD.
//
// The Game configuration: every square is a picture of 320 x 256 points and 256 colours from any byte of a virtual screen
// of 1024 x 256. No source of it exists; this is a reconstruction from its programs' documentation and the pictures of
// GAME_00. A square with mode0[2] loads mode3 into a register when the beam leaves it: 15-point shifts in both directions of
// the grid from the next square on. A mode word is read for every pixel, in the same access.
//
// VRAM lanes: byte address 0 of a word is lane 3, 1 is lane 2, 2 is lane 1, 3 is lane 0.
//
// Left out: MS_X, MS_Y, MS_DAT (mouse pointer, not built in), V_CS, X_MODE_BOND (0), the LCELL chains that shape the
// SRAM's write strobe: a write is one clock with we set.

module pld_video
(
	input  logic        clk,
	input  logic        ce_r,
	input  logic        ce_f,
	input  logic        por,
	input  logic        nreset,
	input  logic        nres,           // DECODE./RES
	input  logic        game,           // the Game configuration's picture

	output logic  [5:0] ct,
	output logic  [5:0] cth,
	output logic  [8:0] ctv,
	output logic  [6:0] ctf,

	input  logic        sync_h, sync_v, // CTH5 and CTV8 of the MAX
	input  logic  [7:0] hold,

	// writes
	input  logic        wr_n,           // MC_WRITE or a transparent byte
	input  logic        cas,
	input  logic  [9:0] ga,
	input  logic  [9:0] ao,
	input  logic [15:0] mdo,
	input  logic        double_cas,
	input  logic        zx_sa,          // SP_SA
	input  logic        zx_screen,      // SP_SCR and not masked by the page of the line register
	input  logic  [5:0] zxs,            // G_LINE
	input  logic        scr128,
	input  logic        mode_page,      // RGMOD0
	input  logic  [2:0] border,

	output logic        intt,           // INT position, active low

	// video RAM, 64K x 32
	output logic [15:0] va,
	output logic  [3:0] v_we,
	output logic [31:0] v_d,
	input  logic [31:0] v_q,            // of the address of the clock before

	// for the picture
	output logic        pix_ce,         // v_q is a palette entry: a new 14 MHz pixel
	output logic        blank,
	output logic        copy_h          // clears CT5
);

wire ct0 = ct[0], ct1 = ct[1], ct2 = ct[2], ct3 = ct[3], ct4 = ct[4], ct5 = ct[5];

// ---- lock to the sync of the MAX; HOLD shifts the picture
logic       sinc_1, sinc_2, sinc_1m, sinc_2m, s1m_q, s2m_q, copy_v, ct4_q, ct5_q, cth5_q, ctv8_q;
logic [8:0] sh_q, sh;
always_comb begin
	sh = sh_q;
	if (ct4 & ~ct4_q)        sh[3:0] = sinc_1 ? hold[3:0] : (sh_q[3:0] + 4'd1) | {4{~sinc_1m}};
	if (cth[5] & ~cth5_q)    sh[8:4] = sinc_2 ? {hold[7:4], 1'b0} : (sh_q[8:4] + 5'd1) | {5{~sinc_2m}};
end

// ---- counters
logic [5:0] ct_q, cth_q;
logic [8:0] ctv_q;
logic       ct_e, cth_e, ctv_e;
assign ct  = {ct_q[5] & ~copy_h, ct_q[4:0]};
assign cth = copy_h ? 6'd50 : cth_q;
assign ctv = copy_v ? 9'h122 : ctv_q;
always_ff @(posedge clk) begin
	{ct4_q, ct5_q, cth5_q, ctv8_q} <= {ct4, ct5, cth[5], ctv[8]};
	if (por) begin
		{ct_q, cth_q, ctv_q, ctf, ct_e, cth_e, ctv_e, sh_q} <= '0;
		{sinc_1, sinc_2, sinc_1m, sinc_2m, s1m_q, s2m_q, copy_h, copy_v} <= '0;
		cth_q <= 6'd50;                                // the compiler gave the counters their load values
		ctv_q <= 9'h122;
	end else begin
		sh_q  <= sh;
		ct_q  <= ct;
		cth_q <= cth;
		ctv_q <= ctv;
		if (ctv[8] & ~ctv8_q) ctf <= ctf + 7'd1;
		if (ce_r) begin
			case (ct[2:0])
				3'd0:       ct_q[2:0] <= 3'd1;
				3'd1:       ct_q[2:0] <= 3'd2;
				3'd2, 3'd3: ct_q[2:0] <= 3'd4;
				3'd4:       ct_q[2:0] <= 3'd5;
				3'd5:       ct_q[2:0] <= 3'd6;
				default:    ct_q[2:0] <= 3'd0;
			endcase
			ct_e  <= ct0 & ct2;
			cth_e <= &ct[5:2] & ct0;
			ctv_e <= &ct[5:2] & ct0 & cth == 6'd48;
			if (ct_e)  ct_q[5:3] <= ct[5:3] + 3'd1;
			if (cth_e) cth_q <= cth == 6'd55 ? 6'd0 : cth + 6'd1;
			if (ctv_e) ctv_q <= ctv == 9'd319 ? 9'd0 : ctv + 9'd1;
			if (ct[2:0] == 3'd1 & ct3) {sinc_1, sinc_2} <= {sync_h, sync_v};
			sinc_1m <= ~&sh[3:0];
			sinc_2m <= ~&sh[8:5];
			s1m_q   <= sinc_1m;
			s2m_q   <= sinc_2m;
			copy_h  <= ~sinc_1m & s1m_q;
			copy_v  <= ~sinc_2m & s2m_q;
		end
		if (~nres) {sinc_1, sinc_2} <= 2'b00;
	end
end

// ---- CPU writes wait here for their access
logic        wr, wr_r, mxwe_q, double_q, v_we_n;
logic [17:0] vxa;
logic [15:0] vxd;
logic        e_wrd;
wire         e_wr = wr | ~(ga[9] | zx_screen) | ~wr_r;
wire         mxwe = e_wr & (~v_we_n | mxwe_q);
always_ff @(posedge clk)
	if (por) begin
		{wr, wr_r, mxwe_q, e_wrd, double_q, vxa, vxd} <= '0;
		wr <= 1'b1;
	end else begin
		mxwe_q <= mxwe;
		if (~nreset)   wr <= 1'b1;
		else if (ce_f) wr <= wr_n | cas;
		if (ce_r) begin
			wr_r  <= wr;
			e_wrd <= e_wr;
			if (~e_wr) begin
				double_q <= double_cas;
				vxa <= ga[9] ? {ga[7:0], ao} : {ao[7:0], zxs[4:1], zxs[0] ^ zx_sa ^ ga[3], ga[2:0], ao[9:8]};
			end
			if (~e_wrd) vxd <= mdo;
		end
	end

// ---- mode word of the square and addresses made from it
logic [7:0] mode0, mode1, mode2, mode3;
logic [2:0] vcm;
logic       wr_pic, wr_col, wr_mode, lwr_pic, lwr_col;
wire  [2:0] m_ctv = mode2[2] ? {mode2[1], ctv[2:1]} : ctv[2:0];
wire  [2:0] m_ct  = mode2[2] ? {mode2[0], ~ct[5:4]} : {ct[5], ~ct[4:3]};
logic [17:0] sva, sva_d;

// Game: the grid. gx and gy are the place in it of the pixel after this one, g_sub and g_row the place in its square of the
// pixel whose mode word was read last
logic  [7:0] grid;
logic signed [10:0] gx1;
logic  [9:0] gy1;
logic  [8:0] gx, gy;
logic  [2:0] g_sub, g_row;
wire   [9:0] g_col  = {mode0[1:0], mode1} + 10'(g_sub);
wire   [7:0] g_line = mode2 + 8'(g_row);
wire         g_bord = mode0[7:5] == 3'b111;
always_ff @(posedge clk) begin
	gx1 <= $signed({2'b00, cth, ct[5:3]}) - 11'sd7 + $signed({7'd0, grid[3:0]});
	gx  <= gx1 < 0 ? 9'(gx1 + 11'sd448) : gx1 >= 11'sd448 ? 9'(gx1 - 11'sd448) : gx1[8:0];
	gy1 <= {1'b0, ctv} + 10'(grid[7:4]);
	gy  <= gy1 >= 10'd320 ? 9'(gy1 - 10'd320) : gy1[8:0];
	if (por) {grid, g_sub, g_row} <= '0;
	else if (ce_r) begin
		if (vcm == 3'd3) {g_sub, g_row} <= {gx[2:0], gy[2:0]};
		if (vcm == 3'd5 & mode0[2] & g_sub == 3'd7) grid <= mode3;
	end
end

always_comb begin
	sva_d[9:6] = mode0[3:0];
	if (game) sva_d = {g_line, g_col[9:2], ~g_col[1:0]};
	else if (~mode0[4]) begin                              // graphics
		sva_d[17:13] = mode1[7:3];
		{sva_d[12:10], sva_d[5:0]} = {m_ctv, mode1[2:0], m_ct};
	end else if (vcm[2]) begin                        // text: attribute
		sva_d[17:13] = mode2[7:3];
		{sva_d[12:10], sva_d[5:0]} = {mode2[2:0], scr128, 3'b110, ~mode0[7:6]};
	end else begin                                    // text: picture
		sva_d[17:13] = mode1[7:3];
		{sva_d[12:10], sva_d[5:0]} = {mode1[2:0], scr128, mode0[7:6], ctv[2], ~ctv[1:0]};
	end
end

logic [17:0] vla;
logic  [7:0] brva;
logic  [2:0] rbrva;
logic        tsn_w3;
assign va  = vla[17:2];
assign v_d = {vxd[7:0], vxd[15:8], vxd[7:0], vxd[15:8]};
wire   [3:0] lanes = double_q ? (vxa[1] ? 4'b0011 : 4'b1100) : 4'b1000 >> vxa[1:0];
logic  [3:0] lanes_r;
assign v_we = {4{~v_we_n}} & lanes_r;                 // in the first half of the period only

always_ff @(posedge clk)
	if (por) begin
		{vcm, sva, vla, mode0, mode1, mode2, mode3, lanes_r} <= '0;
		{wr_pic, wr_col, wr_mode, lwr_pic, lwr_col} <= '0;
		{v_we_n, tsn_w3} <= 2'b11;
	end else begin
		if (ce_f) v_we_n <= 1'b1;
		if (ce_r) begin
			case (ct[2:0])
				3'd6:    vcm <= 3'd5;
				3'd0:    vcm <= 3'd1;
				3'd1:    vcm <= 3'd4;
				3'd2:    vcm <= 3'd3;
				3'd4:    vcm <= 3'd2;
				default: vcm <= 3'd0;
			endcase
			sva     <= sva_d;
			lanes_r <= lanes;
			{wr_pic, wr_col, wr_mode, v_we_n, tsn_w3} <= 5'b11111;
			case (vcm[1:0])
				2'd0: begin
					vla    <= {brva, 5'b11111, rbrva, 2'b00};
					tsn_w3 <= 1'b0;
				end
				2'd1: begin
					vla    <= sva;
					wr_pic <= ~vcm[2];
					wr_col <= vcm[2];
				end
				2'd2: begin
					vla    <= vxa;
					v_we_n <= mxwe;
				end
				2'd3: begin
					vla     <= game ? {mode_page, gx[8:3], 3'b111, gy[8:3], 2'b00} : {mode_page, cth, ct5, 2'b11, ctv[8:3], 2'b00};
					wr_pic  <= mode0[5];
					wr_mode <= ~game & ~(ct[5:3] == 3'd7) & ~(ct4 & ct3 & ~mode0[5]);
				end
			endcase
			lwr_pic <= wr_pic;
			lwr_col <= wr_col;
			if (~wr_mode) {mode0, mode1, mode2, mode3} <= v_q;
		end
	end

// ---- picture
logic [31:0] d_pic;
logic  [1:0] sel;
logic  [7:0] sr, dcol_q, d_picx;
logic        intt_q, bord, inttx, bord_pic, x_text, x_wide, ld_a, ld_b;
logic  [1:0] x_mode;
logic  [7:0] brva_d;
logic        rb10_q;
logic  [1:0] rb98_q;
always_comb
	case (sel)
		2'd0: d_picx = d_pic[7:0];
		2'd1: d_picx = d_pic[15:8];
		2'd2: d_picx = d_pic[23:16];
		2'd3: d_picx = d_pic[31:24];
	endcase
wire  [7:0] dcol = blank ? 8'h00 : dcol_q;
wire        ld_pic = mode0[5] ? ld_a : ld_b;
wire        col_end = ce_r & ~lwr_col;                // LWR_COL rises: it is low for one period
assign intt  = ct5 & ~ct5_q ? ~(inttx & ctv[2:0] == 3'd7) : intt_q;
assign rbrva = {bord | rb10_q, rb98_q & {2{~bord}}};
always_comb
	if (x_wide)   brva_d = dcol;
	else if (ct2) brva_d = {4'd0, dcol[7:4]};
	else          brva_d = {4'd0, dcol[3:0]};

always_ff @(posedge clk)
	if (por) begin
		{d_pic, sel, sr, dcol_q, bord, inttx, bord_pic, x_text, x_wide, x_mode, ld_a, ld_b, brva, rb10_q, rb98_q} <= '0;
		{blank, intt_q} <= 2'b00;
	end else begin
		dcol_q <= dcol;
		{rb10_q, rb98_q} <= rbrva;
		if (ce_f) d_pic <= v_q;
		intt_q <= intt;
		if (ce_r) begin
			sel  <= vla[1:0];
			ld_a <= ct[5:3] == 3'd0;
			ld_b <= ct[4:2] == 3'd0;
			if (~lwr_pic) sr <= ld_pic ? d_picx : {sr[6:0], 1'b0};
			if (~wr_pic)  bord_pic <= mode0[7:4] == 4'hF;
			if (col_end) begin
				if (~blank) dcol_q <= bord_pic ? {2'b00, border, border} : d_picx;   // a clear that ends here still wins
				bord   <= mode0[7:4] == 4'hF;
				blank  <= bord & mode0[3] & mode0[2];
				inttx  <= bord & mode0[3] & mode0[2] & mode0[0];
				x_mode <= mode0[7:6];
				x_text <= mode0[4];
				x_wide <= mode0[4] | mode0[5];
				if (game) begin
					dcol_q <= g_bord ? {2'b00, border, border} : d_picx;
					bord   <= g_bord;
					blank  <= g_bord & mode0[3] & mode0[2];
					inttx  <= g_bord & mode0[3] & mode0[2] & mode0[0];
					{x_text, x_wide} <= 2'b01;
				end
			end
			brva <= brva_d;
			if (~bord) {rb10_q, rb98_q} <= x_text ? {1'b1, ctf[4] & ~blank, sr[7]} : {1'b0, x_mode};
		end
	end

assign pix_ce = ce_r & ~tsn_w3;

endmodule
