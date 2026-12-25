// Sprinter PLD: AY-3-8910 and the beeper. Transcribed from AY.TDF.
//
// A small processor: a program of 64 steps in the memory of the chip's registers runs once per 4 character clocks
// (4.57 us, 218.75 kHz) and does what a real AY does in 8 clocks at 1.75 MHz. A step takes three clocks of 42 MHz:
//   ccc[1:0] = 00  fetch the step (80 + ccc[7:2]) and store the result of the last one
//              01  the CPU's write (registers 0-F)
//              1x  read the register or counter that the step names; bits 7-5 of the step are the operation:
//     000 set the flags     001 load     010 decrement, store     011 use the value: channel 1-3, noise, envelope,
//     mixer, shape          110 store if the counter had run out     111 take the flags from /RESET or a new envelope
// Each channel level goes through a table to a linear value, sums run over the program: A + B left, C + B right.

module pld_ay
(
	input  logic       clk,
	input  logic       ce_r,
	input  logic       por,             // at least 34 clk
	input  logic       nreset,
	input  logic [8:0] ay_t,            // CTH[2:0], CT[5:0]
	input  logic       d_wr, a_wr,      // write strobes of data and address, active low, registered at ce_r
	input  logic       a_wr_d,          // what a_wr becomes at ce_r
	input  logic [7:0] d,
	input  logic       beeper,
	output logic [7:0] dout,            // the selected register, up to date within one step
	output logic [3:0] lvl_a, lvl_b, lvl_c, // levels of the channels before the table, for the HQ output
	output logic [9:0] ch_l, ch_r       // sums; complete while ay_t[7:2] is 0, cleared at its end
);

logic [8:0] ccc;
logic [7:0] bd, bd_q, adr, ax, di, op, dat, q0;
logic       bwr, aax0, f_r1, f1_q, f2_q, dat_wr, c, sub, sub1, c7, at0, at1;
logic       cx, cx_q, cxx, cxx_q, set, x_ena, is_dec, flag;
logic [3:0] amp, aa, gf;
logic [3:1] out, outs;
logic [5:0] x;
logic       outsx, mix, sh_q, bp, o1x, o2x, o3x, o1y, o3y, ena_l0, ena_l, ena_r0, ena_r, clr_n;
logic [3:0] dqx, dqx_q;
logic [16:0] sh, sh_r;
logic [5:0] va, va_q;                   // {stopped, step, half step}
logic       va_ena, x_we, gf_we, bblk, ablk, binv;
logic [8:0] cs;
logic [10:0] lx, lx_q, rx, rx_q;

wire coarse = adr[3:0] == 4'd1 | adr[3:0] == 4'd3 | adr[3:0] == 4'd5;     // registers without the upper bits
wire [7:0] bd_m = {{3{~coarse & adr[3:0] != 4'd6}}, ~coarse, 4'hF};
assign bd = bd_q & bd_m;

// ---- a write to register 13 restarts the envelope
wire f1 = f_r1 & f1_q;
wire f_res = f_r1 & f2_q;
wire tick7 = ce_r & ay_t[7] & ~ccc[7];

// ---- memory
logic we;
always_comb
	casez (ccc[1:0])
		2'b00:   begin ax = {2'b10, ccc[7:2]}; we = 1'b0; di = dat; end
		2'b01:   begin ax = {4'd0, adr[3:0]};  we = ~bwr; di = bd;  end
		default: begin ax = {3'd0, op[4:0]};   we = op[7:5] == 3'b010 | (op[7:5] == 3'b110 & cxx); di = dat; end
	endcase

(* ramstyle = "no_rw_check" *) logic [7:0] ram[0:255];
initial $readmemh("rtl/pld/ay_table.hex", ram);
logic [4:0] ini;                        // registers and counters go back to their first values with por
wire  [7:0] ini_d = ini[4] ? ini == 5'h1D ? 8'h01 : ini == 5'h1E ? 8'h00 : 8'hFF : ini == 5'h07 ? 8'hFF : 8'h00;
wire        ram_we = por | (ce_r & we);
wire  [7:0] ram_a = por ? {3'd0, ini} : ax;
wire  [7:0] ram_d = por ? ini_d : di;
always_ff @(posedge clk) begin
	ini <= ini + 5'd1;
	if (ram_we) ram[ram_a] <= ram_d;
	if (ce_r) q0 <= ram_we ? ram_d : ram[ram_a];
	if (por) {q0, op} <= '0;
	else if (ce_r) op <= q0;
end

// ---- steps
wire c1 = ccc[1];
wire use_v = c1 & op[7:5] == 3'b011;
wire mix_a = (out[1] | x[0]) & (x[3] | sh[0]);
wire mix_b = (out[2] | x[1]) & (x[4] | sh[0]);
wire mix_c = (out[3] | x[2]) & (x[5] | sh[0]);
assign cx  = cx_q | set;
assign cxx = cxx_q | set;
assign va  = f_res ? va_q : 6'd0;
assign sh  = nreset ? sh_r : '1;
assign dqx = sh_q ? 4'd0 : dqx_q | {bp, bp, 1'b0, bp};      // noise step: only the beeper, level 13
assign lx  = clr_n ? lx_q : '0;
assign rx  = clr_n ? rx_q : '0;
assign ch_l = lx[10:1];
assign ch_r = rx[10:1];

always_ff @(posedge clk)
	if (por) begin
		{ccc, bd_q, bwr, adr, aax0, f1_q, f2_q, dout} <= '0;
		f_r1 <= 1'b1;
		{dat, c, dat_wr, sub, sub1, c7, at0, x_ena, is_dec, flag, set} <= '0;
		{cx_q, cxx_q, sh_r} <= '1;
		{amp, aa, gf, out, outs, x, outsx, mix, sh_q, bp, dqx_q, va_q, va_ena, x_we, gf_we, bblk, ablk, binv} <= '0;
		{o1x, o2x, o3x, o1y, o3y, ena_l0, ena_l, ena_r0, ena_r, cs, lx_q, rx_q} <= '0;
		{lvl_a, lvl_b, lvl_c} <= '0;
		{clr_n, at1} <= 2'b11;
	end else begin
		bd_q  <= bd;
		{f1_q, f2_q} <= tick7 ? {f_r1, f1} : {f1, f_res};
		cx_q  <= cx;
		cxx_q <= cxx;
		va_q  <= va;
		sh_r  <= sh;
		dqx_q <= dqx;
		lx_q  <= lx;
		rx_q  <= rx;
		if (ce_r) begin
			ccc <= ay_t;
			if (c1) {bd_q, bwr} <= {d & bd_m, d_wr};
			if (a_wr_d & ~a_wr) begin
				adr  <= d;
				aax0 <= d[3:0] == 4'd13;
			end
			f_r1 <= ~aax0 | bwr;
			if (ccc[1:0] == 2'b00) dout <= op;

			// value and flags
			set    <= c1 & op[7:5] == 3'b000;
			x_ena  <= c1 & (op[7:5] == 3'b010 | op[7:5] == 3'b111);
			is_dec <= op[7:5] == 3'b010;
			flag   <= op[0] ? ~nreset : ~f_res;
			at0    <= op[0];
			if (x_ena) begin
				cx_q  <= set | (is_dec ? dat == 0 & cx : flag);
				cxx_q <= set | (is_dec ? (dat == 0 & cxx) | (c & at0) : flag);
			end
			dat_wr <= c1 ? op[6] : 1'b1;
			at1    <= ~dat_wr;
			sub1   <= ~op[5];
			c7     <= op[7];
			sub    <= sub1 | (c & c7);
			if (at1) {c, dat} <= {1'b0, op} - 9'(sub);
			amp <= (dat[3:0] | {4{dat[4]}}) & (aa | {4{~dat[4]}});

			// use of the value
			outs[1] <= use_v & op[2:0] == 3'd1;
			outs[2] <= use_v & op[2:0] == 3'd2;
			outs[3] <= use_v & op[2:0] == 3'd3;
			outsx   <= use_v & (op[2:1] == 2'b01 | (~op[2] & op[0]));
			sh_q    <= use_v & op[2:0] == 3'd4;
			va_ena  <= use_v & op[2:0] == 3'd5 & ~bblk & cx;
			x_we    <= use_v & op[2:0] == 3'd6;
			gf_we   <= use_v & op[2:0] == 3'd7;
			for (int i = 1; i < 4; i++) if (outs[i]) out[i] <= cx ^ out[i];
			mix <= op[1] ? op[0] ? mix_c : mix_b : mix_a;
			if (outs[1]) lvl_a <= amp & {4{mix}};
			if (outs[2]) lvl_b <= amp & {4{mix}};
			if (outs[3]) lvl_c <= amp & {4{mix}};
			if (outsx) dqx_q <= sh_q ? 4'd0 : (amp & {4{mix}}) | {bp, bp, 1'b0, bp};
			bp <= sh_q & beeper;
			if (sh_q & cxx) sh_r <= {sh[3] ^ sh[0], sh[16:1]} | {17{~nreset}};
			if (va_ena & f_res) va_q <= va + 6'd1;
			if (x_we)  x  <= dat[5:0];
			if (gf_we) gf <= dat[3:0];

			// envelope: hold at the end, zero after one period, every second period reversed
			bblk <= va[5] & (gf[0] | ~gf[3]);
			ablk <= va[5] & ~gf[3];
			binv <= va[5] & gf[3] & (gf[1] ^ gf[0]);
			aa   <= (va[4:1] ^ {4{binv ^ ~gf[2]}}) & {4{~ablk}};

			// sums
			case (dqx)
				4'd15: cs <= 9'd360;  4'd14: cs <= 9'd255;  4'd13: cs <= 9'd180;  4'd12: cs <= 9'd127;
				4'd11: cs <= 9'd90;   4'd10: cs <= 9'd64;   4'd9:  cs <= 9'd45;   4'd8:  cs <= 9'd32;
				4'd7:  cs <= 9'd22;   4'd6:  cs <= 9'd16;   4'd5:  cs <= 9'd11;   4'd4:  cs <= 9'd8;
				4'd3:  cs <= 9'd6;    4'd2:  cs <= 9'd4;    4'd1:  cs <= 9'd2;    4'd0:  cs <= 9'd0;
			endcase
			o1x <= outs[1];
			o2x <= outs[2] | sh_q;
			o3x <= outs[3];
			o1y <= outs[1] | o1x;
			o3y <= outs[3] | o3x;
			{ena_l, ena_l0} <= {ena_l0, outs[1] | o1y | o2x | outs[2]};
			{ena_r, ena_r0} <= {ena_r0, outs[3] | o3y | o2x | outs[2]};
			clr_n <= ccc[7:2] != 0;
			if (ena_l & clr_n) lx_q <= lx + 11'(cs);
			if (ena_r & clr_n) rx_q <= rx + 11'(cs);
		end
	end

endmodule
