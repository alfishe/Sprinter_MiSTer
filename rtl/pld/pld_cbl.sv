// Sprinter PLD: Covox, Covox-Blaster and the sum with the AY. Transcribed from the sound part of SP2_ACEX.TDF.
//
// Port code 88 without mode bit 7 is a plain 8-bit DAC. The Blaster plays a ring of 256 samples: cnt is the place it
// plays from, wa the place it writes to. cnt[6] falling (every 128 samples) raises the interrupt; that also moves wa to
// the half that is not playing. The accelerator can fill the buffer through page FD, 16 bits at a time.
// In 16-bit mode the first byte waits in cbd for the second one; samples are signed there and offset binary otherwise.
//
// The board shifts chs to a TDA1543 (I2S, 218.75 kHz): the word loaded in the second half of the 4-character frame goes
// out with WS = 0, the left channel. audio_l and audio_r are the same words in parallel.

module pld_cbl
(
	input  logic        clk,
	input  logic        ce_r,
	input  logic        por,
	input  logic        nreset,
	input  logic        reset_mute,     // 1: after /RESET the Blaster is silent until its next mode write. The chip has no such
	                                    // thing: /RESET leaves the mode, and the old buffer plays on until the BIOS comes to it
	input  logic  [5:0] ct,
	input  logic  [1:0] cth,

	input  logic        nio, nm1, niowr,
	input  logic  [7:0] dcpp,           // code of the port access
	input  logic  [7:0] page,
	input  logic [15:8] a,
	input  logic  [7:0] di, di_q,
	input  logic [15:0] mdo,            // data on their way to memory; [15:8] and [7:0] are the byte of an 8-bit write
	input  logic        mc_write, cas,
	input  logic        acc_dir1,       // the accelerator writes to memory

	input  logic  [9:0] ay_l, ay_r,

	output logic        blaster,        // mode bit 7
	output logic        half,           // the half being played is not the one being written
	output logic        ncbl_int,       // interrupt request, active low, until its acknowledge
	output logic        ncbl_int_p,     // the same without a request made in this clk
	output logic [15:0] dac,            // for the HQ output: the sample register, offset binary,
	output logic        dac_l, dac_r,   // the clk in which each side takes it (dac_r ends a period),
	output logic        dac_step,       // the Blaster moves on to the next sample,
	output logic  [4:0] dac_rate,       // which lasts dac_rate + 1 periods
	output logic signed [15:0] audio_l,
	output logic signed [15:0] audio_r
);

// ---- mode
logic [7:0] xx, xx_q;
logic       sel88, sel89, niowr_q;
wire iowr_end = niowr & ~niowr_q;
assign xx = iowr_end & sel89 ? di_q : xx_q;
always_ff @(posedge clk) begin
	niowr_q <= niowr;
	if (por) begin
		xx_q <= '0;
		{sel88, sel89} <= '0;
	end else begin
		if (ce_r) begin
			sel88 <= dcpp == 8'h88;
			sel89 <= dcpp == 8'h89;
		end
		xx_q <= xx;
	end
end
wire stereo = xx[6], mode16 = xx[5], int_ena = xx[4];
assign blaster = xx[7];

// ---- place being played: 218.75 kHz / (rate + 1). A mode written in the clk of a step counts from the next one
logic [4:0] rate, ctx, ctx_q;
logic [7:0] cnt, cnt_q;
logic       cth1_q, int_q, cnt6_q;
always_comb
	case (xx_q[3:0])
		4'd0, 4'd10: rate = 5'd13;
		4'd1, 4'd11: rate = 5'd9;
		4'd8:        rate = 5'd27;
		4'd9:        rate = 5'd19;
		4'd12:       rate = 5'd6;
		4'd13:       rate = 5'd4;
		4'd14:       rate = 5'd3;
		4'd15:       rate = 5'd1;
		default:     rate = 5'd0;
	endcase

wire cth1_fall = ~cth[1] & cth1_q;
assign ctx = ~cth1_fall ? ctx_q : ctx_q == 0 ? rate : ctx_q - 5'd1;
always_comb begin
	cnt = cnt_q;
	if (cth1_fall & ctx_q == 0 & xx_q[7]) cnt = cnt_q + (xx_q[6] ? 8'd2 : 8'd1);
	if (~blaster) cnt = '0;
	ncbl_int_p = int_q | ~(int_ena & (nio | nm1));
	ncbl_int = (int_q & ~(cnt6_q & ~cnt[6])) | ~(int_ena & (nio | nm1));
end
always_ff @(posedge clk) begin
	cth1_q <= cth[1];
	if (por) begin
		{ctx_q, cnt_q, cnt6_q} <= '0;
		int_q <= 1'b1;
	end else begin
		ctx_q  <= ctx;
		cnt_q  <= cnt;
		cnt6_q <= cnt[6];
		int_q  <= ncbl_int;
	end
end

// ---- writes: by the CPU, or by the accelerator at the end of its /CAS
logic       fd_q, mw_q, wr_q, wae_q, sel_ch;
logic [7:0] wa, wa_q, cbd, cbd_q;
wire  fd     = fd_q & int_ena & acc_dir1;
wire  mw     = mw_q | ~nreset;
wire  wr     = (sel88 & ~niowr) | (fd & ~mw);
wire  wr_end = wr_q & ~wr;
wire  wae_o  = mode16 & wae_q;                      // before the end of this write
wire  wae_n  = ~ncbl_int | (wr_end ? ~wae_o : wae_q);
wire  wae    = mode16 & wae_n;                      // the next byte is the first of a pair
always_comb begin
	wa = wr_end & ~wae_o ? wa_q + 8'd1 : wa_q;
	if (~ncbl_int) wa = {~cnt[7], 7'd0};
	if (~(blaster & int_ena)) wa = '0;
	cbd = wr_end & wae_o ? mdo[7:0] : cbd_q;
	if (~mode16) cbd = '0;
end
assign half = cnt[7] ^ wa[7];

always_ff @(posedge clk)
	if (por) begin
		{fd_q, wr_q, wa_q, cbd_q} <= '0;
		{mw_q, wae_q} <= 2'b11;
	end else begin
		fd_q  <= ce_r ? page == 8'hFD & int_ena & acc_dir1 : fd;
		mw_q  <= ce_r ? mc_write | cas | ~nreset : mw;
		wr_q  <= wr;
		wae_q <= wae_n;
		wa_q  <= wa;
		cbd_q <= cbd;
	end

// ---- buffer, then the sample register
logic [15:0] ram[0:255];
logic [15:0] q0, q, r, r_v, r_n;
logic        r_ena;
wire  [7:0] ram_wa = ({8{~int_ena}} & ~a) ^ wa;
wire  [7:0] ram_ra = {cnt[7:1], stereo ? sel_ch : cnt[0]};
wire [15:0] ram_d  = {mdo[15] ^ mode16, mdo[14:8], cbd};
wire        ram_we = wr & ~wae;
initial for (int i = 0; i < 256; i++) ram[i] = '0;
always_ff @(posedge clk)
	if (ce_r) begin
		if (ram_we) ram[ram_wa] <= ram_d;
		q0 <= ram_we & ram_wa == ram_ra ? ram_d : ram[ram_ra];
	end

logic quiet;
always_ff @(posedge clk)
	if (por | (iowr_end & sel89)) quiet <= 1'b0;
	else if (~nreset & reset_mute) quiet <= 1'b1;
assign r_v = nreset ? r : 16'h8000;
assign r_n = r_ena & nreset & ~(quiet & blaster) ? blaster ? q : {di, 8'd0} : r_v;     // at ce_r

// ---- sum. chs loads the left word half way through cth = 2, the right one at the end of cth = 3
logic        cth0_q, chs_q;
wire  [10:0] full = {cth0_q ? ay_r : ay_l, 1'b0};
wire signed [15:0] chs = {{1'b0, full} + {1'b1, r_n[15:5]}, r_n[4:1]};
wire         ct2_rise = ce_r & (ct[2:0] == 3'd2 | ct[2:0] == 3'd3);
wire         chs_d = cth[1] & (cth[0] | ~ct[5]);
assign dac      = r_n;
assign dac_l    = ce_r & chs_q & ~chs_d &  cth[1];
assign dac_r    = ce_r & chs_q & ~chs_d & ~cth[1];
assign dac_step = cth1_fall & ctx_q == 0 & blaster;
assign dac_rate = rate;
always_ff @(posedge clk)
	if (por) begin
		{q, cth0_q, chs_q, sel_ch, r_ena} <= '0;
		r <= 16'h8000;
		{audio_l, audio_r} <= '0;
	end else begin
		r <= r_v;
		if (ce_r) begin
			q      <= q0;
			r_ena  <= blaster | wr;
			r      <= r_n;
			cth0_q <= cth[0];
			chs_q  <= chs_d;
		end
		if (ct2_rise) sel_ch <= {cth[0], ct[5:3]} == 4'd15;
		if (ce_r & chs_q & ~chs_d) begin
			if (cth[1]) audio_l <= chs;
			else        audio_r <= chs;
		end
	end

endmodule
