// ZXM-MoonSound: YMF278B (OPL4) with 2 MB wave ROM and 1 MB sample RAM on the ZX-bus.
//
//   C4, C6  write: FM register select, array 0 / 1; read: status
//   C5, C7  FM data of the register selected last
//   7E, 7F  wave register select and data; writes only with NEW2
//
// The synthesis runs at 21 MHz (clk / 4, the same PLL). Accesses go through a queue, so the bus never waits: a program sees
// BUSY until its writes are done, as on the chip. The /IRQ of the timers does not reach the slot.

module moonsound
#(
	parameter logic [4:0] RAM = 5'd8    // sample RAM in 128 KB
)
(
	input  logic        clk,            // 84 MHz
	input  logic        clk_opl,        // 21 MHz
	input  logic        reset,

	// ZX-bus, strobes of one clock
	input  logic  [7:0] a,
	input  logic  [7:0] d,
	input  logic        rd, wr,
	output logic  [7:0] q,

	output logic signed [17:0] out_l, out_r,
	output logic        late,           // for the test bench: a sample came too late

	output logic        mem_req, mem_we,
	output logic [21:0] mem_a,
	output logic  [7:0] mem_d,
	output logic  [4:0] mem_slot,
	input  logic        mem_ack,
	input  logic [15:0] mem_q
);

wire sel_fm = a[7:2] == 6'b110001;
wire sel_wv = a[7:1] == 7'b0111111;

// ---- queue: {read, wave, A1, A0, data}
(* ramstyle = "MLAB, no_rw_check" *) logic [11:0] fifo[0:31];
logic [5:0] wp = 0, wp_o = 0, rp = 0, rp_s = 0;
wire        put = (wr & (sel_fm | sel_wv)) | (rd & sel_wv & a[0]);        // a program may read the status without end
logic       st_rd = 0;                  // turns with each read of the status
always_ff @(posedge clk) begin
	if (put) begin
		fifo[wp[4:0]] <= {rd, sel_wv, a[1:0], d};
		wp <= wp + 6'd1;
	end
	if (rd & sel_fm & ~a[0]) st_rd <= ~st_rd;
	rp_s <= rp;
	if (reset) wp <= '0;
end

// ---- 21 MHz
logic        rst = 1;
logic [16:0] fm_acc = 0;
logic [13:0] wv_acc = 0;
logic        fm_tick, wv_tick;
always_ff @(posedge clk_opl) begin
	rst     <= reset;
	wp_o    <= wp;
	fm_tick <= fm_acc >= 17'd83125 - 17'd196;           // 33868800 / 684 Hz
	fm_acc  <= fm_acc >= 17'd83125 - 17'd196 ? fm_acc + 17'd196 - 17'd83125 : fm_acc + 17'd196;
	wv_tick <= wv_acc >= 14'd10000 - 14'd21;            // 44100 Hz
	wv_acc  <= wv_acc >= 14'd10000 - 14'd21 ? wv_acc + 14'd21 - 14'd10000 : wv_acc + 14'd21;
end

logic  [8:0] fm_a;
logic        fm_wr, wv_wr, wv_rd;
logic  [7:0] wv_a, w_d, fm_q, fm_st, wv_q;
logic        new2, fm_ready, fm_v, wv_busy, wv_v;
logic  [5:0] mix_fm;
logic signed [15:0] fm_l, fm_r;
logic signed [20:0] wv_l, wv_r;
opl3 fm
(
	.clk(clk_opl), .reset(rst), .smp_tick(fm_tick), .wr(fm_wr), .wr_addr(fm_a), .wr_data(w_d), .rd_addr(fm_a), .rd_data(fm_q),
	.status(fm_st), .newm(), .new2, .ready(fm_ready), .out_a(fm_l), .out_b(fm_r), .out_valid(fm_v)
);
opl4_wave wave
(
	.clk(clk_opl), .reset(rst), .smp_tick(wv_tick), .ram_chunks(RAM), .reg_wr(wv_wr), .reg_rd(wv_rd), .reg_addr(wv_a), .reg_wdata(w_d),
	.reg_rdata(wv_q), .busy(wv_busy), .mix_fm, .mem_req, .mem_we, .mem_addr(mem_a), .mem_wdata(mem_d), .mem_slot, .mem_ack, .mem_rdata(mem_q),
	.out_l(wv_l), .out_r(wv_r), .out_valid(wv_v), .late, .idle()
);

// One entry in two clocks; the wave data port waits for a header load or a memory access
logic [11:0] e;
logic        e_v = 0;
wire         hold = (e[10] & e[8] & (wv_busy | wv_wr | wv_rd)) | ~fm_ready | fm_wr;
logic  [1:0] st_rq = 0;
logic        st2 = 0, seen2 = 0;        // status bit 1, once after NEW2 is set for the first time
logic [12:0] busy_n = 0, load_n = 0;    // times of the chip's BUSY and LD in clocks of 21 MHz
wire         mem_reg = wv_a >= 8'd3 & wv_a <= 8'd6;
always_ff @(posedge clk_opl) begin
	{fm_wr, wv_wr, wv_rd} <= '0;
	st_rq <= {st_rq[0], st_rd};
	if (^st_rq) st2 <= 1'b0;
	if (busy_n != 0) busy_n <= busy_n - 13'd1;
	if (load_n != 0) load_n <= load_n - 13'd1;
	if (~e_v) begin
		e   <= fifo[rp[4:0]];
		e_v <= rp != wp_o;
		if (rp != wp_o) rp <= rp + 6'd1;
	end else if (~hold) begin
		e_v <= 1'b0;
		casez ({e[11:10], e[8]})
			3'b000: begin fm_a <= {e[9], e[7:0]}; busy_n <= 13'd35; end
			3'b001: begin
				fm_wr  <= 1'b1;
				w_d    <= e[7:0];
				busy_n <= 13'd35;                                // 56 clocks of the chip
				if (fm_a == 9'h105 & e[1] & ~seen2) {st2, seen2} <= 2'b11;
			end
			3'b010: if (new2) begin wv_a <= e[7:0]; busy_n <= 13'd55; end
			3'b011: if (new2) begin
				wv_wr  <= 1'b1;
				w_d    <= e[7:0];
				busy_n <= mem_reg ? 13'd18 : 13'd55;
				if (wv_a >= 8'h08 & wv_a <= 8'h1F) load_n <= 13'd6300;   // 300 us
			end
			3'b111: begin
				wv_rd <= 1'b1;
				if (mem_reg) busy_n <= 13'd24;
			end
			default: ;
		endcase
	end
	if (rst) begin
		{rp, e_v, st2, seen2, busy_n, load_n, fm_a, wv_a} <= '0;
	end
end

// ---- what the ports show
logic  [7:0] fm_qs, wv_qs, st_s;
logic        bz;
always_ff @(posedge clk_opl) begin
	fm_qs <= fm_q;
	wv_qs <= wv_q;
	bz    <= busy_n != 0 | wv_busy | e_v | ~fm_ready;
	st_s  <= fm_st | {6'd0, load_n != 0 | st2, 1'b0};
end
always_ff @(posedge clk)
	if (sel_fm)      q <= a[0] ? fm_qs : st_s | {7'd0, bz | wp != rp_s};
	else if (sel_wv) q <= a[0] ? wv_qs : 8'hFF;
	else             q <= 8'hFF;

// ---- mix: a full-scale FM operator is as loud as a full-scale wave sample
function automatic logic signed [20:0] gain8(input logic signed [20:0] x, input logic [2:0] i);
	logic signed [22:0] x3;
	x3 = 23'(x) + (23'(x) <<< 1);
	case (i)
		3'd0: gain8 = x;
		3'd1: gain8 = 21'(x3 >>> 2);
		3'd2: gain8 = 21'(x >>> 1);
		3'd3: gain8 = 21'(x3 >>> 3);
		3'd4: gain8 = 21'(x >>> 2);
		3'd5: gain8 = 21'(x3 >>> 4);
		3'd6: gain8 = 21'(x >>> 3);
		default: gain8 = '0;
	endcase
endfunction
function automatic logic signed [17:0] sat18(input logic signed [21:0] v);
	logic signed [19:0] h;
	h     = 20'(v >>> 2);
	sat18 = h > 20'sd131071 ? 18'sd131071 : h < -20'sd131072 ? -18'sd131072 : 18'(h);
endfunction
logic signed [20:0] f_l, f_r, w_l, w_r;
always_ff @(posedge clk_opl) begin
	if (fm_v) begin
		f_l <= gain8(21'(fm_l) <<< 3, mix_fm[2:0]);
		f_r <= gain8(21'(fm_r) <<< 3, mix_fm[5:3]);
	end
	if (wv_v) {w_l, w_r} <= {wv_l, wv_r};
	out_l <= sat18(22'(f_l) + 22'(w_l));
	out_r <= sat18(22'(f_r) + 22'(w_r));
	if (rst) {f_l, f_r, w_l, w_r, out_l, out_r} <= '0;
end

endmodule
