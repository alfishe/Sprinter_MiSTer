// Sprinter PLD: PS/2 receiver and ZX keyboard matrix. Transcribed from KBD.TDF; pld_dcp describes the rules.
//
// A frame shifts into kb_d at the falling edges of the keyboard clock. kb_ct is held at 7 while that clock is low and
// counts down once per video line, so it runs out about 0.45 ms after the last bit. The steps of the count:
//   4 -> 3   modifiers, F12 and Ctrl+Alt+Del look at the code
//   3, 2     the code is looked up in the table: {row, bit}, or a second key (CAPS SHIFT, SYMBOL SHIFT) with bits 7-6 = 0;
//            the bit in the matrix row is cleared or set
//   1, 0     prefix E0, prefix F0 (release) are remembered for the next code
// The table and the matrix share one memory: codes at 00-FF, the 8 rows at 101rrr11.

module pld_kbd
(
	input  logic        clk,
	input  logic        ce_r,
	input  logic        por,            // at least 10 clk

	input  logic        line,           // CTH5, rises once per video line
	input  logic        kbd_cc, kbd_dd, // keyboard clock and data as sampled from the XA pins
	input  logic        nrf,            // step of the lookup
	input  logic        nio,            // a port is being read or written
	input  logic [15:8] a,
	input  logic        int_ena,

	output logic  [5:0] kbo,            // columns of the rows that A15-A8 select, valid 16 clocks of 42 MHz after nio
	output logic        kb_reset,       // 0: Ctrl+Alt+Del
	output logic        kb_f12,         // 0 for two lines when F12 is pressed
	output logic        kb_ctrl, kb_alt, kb_sh,
	output logic        kb_int          // rises when a code is complete
);

logic clk_k, cc_q, shift_clk, ct_is0, ct_is1, ct_is2, k_clk, tbl, nio_r;
logic [2:0] kb_ct, kb_ct_q;
logic [1:0] rxa;
logic [10:0] kb_d;
logic kb_off, kb_ext;

wire [7:0] code = kb_d[8:1];

// ---- registers of the 42 MHz clock, and clocks made from it
always_ff @(posedge clk) begin
	if (por) {clk_k, cc_q, shift_clk, ct_is0, ct_is1, ct_is2, k_clk, tbl, nio_r} <= '0;
	else if (ce_r) begin
		clk_k     <= line;
		cc_q      <= kbd_cc;
		shift_clk <= ~kbd_cc;
		ct_is0    <= kb_ct == 0;
		ct_is1    <= kb_ct == 1;
		ct_is2    <= kb_ct == 2;
		k_clk     <= nrf;
		tbl       <= nio & rxa == 0;
		nio_r     <= nio;
	end
end
wire k_tick = ce_r & line & ~clk_k;         // these two lead registers whose data are stable around them
wire r_tick = ce_r & nrf & ~k_clk;

// ---- receiver
assign kb_ct = cc_q ? kb_ct_q : 3'd7;
always_ff @(posedge clk)
	if (por) kb_ct_q <= 3'd7;
	else kb_ct_q <= k_tick & cc_q & kb_ct != 0 ? kb_ct - 3'd1 : kb_ct;

wire ct4_3  = k_tick & kb_ct == 3'd4;       // bit 2 of the count falls
always_ff @(posedge clk)
	if (por) begin
		kb_d <= '0;
		{kb_off, kb_ext, kb_ctrl, kb_alt, kb_sh} <= '0;
	end else begin
		if (ce_r & ~kbd_cc & ~shift_clk) kb_d <= {kbd_dd, kb_d[10:1]};
		if (ce_r & kb_ct == 0 & ~ct_is0 & ~kb_ext) kb_off <= code == 8'hF0;
		if (ce_r & kb_ct == 1 & ~ct_is1) kb_ext <= code == 8'hE0;
		if (ct4_3) begin
			if (code == 8'h14) kb_ctrl <= ~kb_off;
			if (code == 8'h11) kb_alt  <= ~kb_off;
			if (code == 8'h12 | code == 8'h59) kb_sh <= ~kb_off;
		end
	end

logic f12_q, res_q, int_q;
assign kb_int   = int_q | ~int_ena;
assign kb_f12   = f12_q | kb_ct == 1;
assign kb_reset = res_q | ct_is1;
always_ff @(posedge clk)
	if (por) {f12_q, res_q, int_q} <= 3'b111;
	else begin
		f12_q <= ct4_3 ? ~(code == 8'h07 & ~kb_off) : kb_f12;
		res_q <= ct4_3 ? ~(code == 8'h71 & ~kb_off & kb_ctrl & kb_alt) : kb_reset;
		int_q <= ce_r & int_ena ? kb_ct == 0 : kb_int;
	end

// ---- the memory. While the PLD is not configured the matrix is cleared (all keys up)
(* ramstyle = "no_rw_check" *) logic [7:0] ram[0:255];
initial $readmemh("rtl/pld/kbd_table.hex", ram);
logic [7:0] ka, kd;
logic [5:0] kdx, kdxx;
logic [7:0] kdd, kdd_q;
logic [2:0] kb_ma, kb_ma_q, clr;

wire  [2:0] kdca = nio_r ? kdd[5:3] : kb_ma;
always_comb
	if (~tbl) ka = {3'b101, kdca, 2'b11};
	else      ka = &kdd[7:6] ? code : {6'b110000, kdd[7:6]};

wire       kd_we = ~k_clk & ct_is2 & rxa == 2'd3;
wire       ram_we = por | (ce_r & kd_we);
wire [7:0] ram_a = por ? {3'b101, clr, 2'b11} : ka;
wire [7:0] ram_d = por ? 8'hFF : {2'b11, kdx};
always_ff @(posedge clk) begin
	clr <= clr + 3'd1;
	if (ram_we) ram[ram_a] <= ram_d;
	if (por | ce_r) kd <= ram_we ? ram_d : ram[ram_a];
end

// ---- lookup
assign kdd = {kdd_q[7:6] | {2{kb_ct[2]}}, kdd_q[5:0]};
wire [1:0] rxa_n = kb_ct[2:1] != 2'b01 & rxa == 0 ? 2'd0 : {rxa[0], ~rxa[1]};
always_ff @(posedge clk)
	if (por) begin
		{rxa, kdx, kdxx} <= '0;
		kdd_q <= 8'hC0;
	end else begin
		kdd_q <= kdd;
		if (r_tick) begin
			rxa <= rxa_n;
			if (rxa_n[0] & ~rxa[0]) begin
				kdd_q <= kd;
				for (int i = 0; i < 6; i++) kdxx[i] <= kd[2:0] != 3'(i);
			end
			if (rxa_n[1] & ~rxa[1]) kdx <= kb_off ? kd[5:0] | ~kdxx : kd[5:0] & kdxx;
		end
	end

// ---- port read: the rows with a 0 in A15-A8 are ANDed one after another
logic mxa, act_q;
wire  act = act_q & ~nio;
logic [5:0] kbd_q;
assign kbo   = act ? kbd_q : 6'h3F;
assign kb_ma = nio_r ? 3'd0 : kb_ma_q;
always_ff @(posedge clk)
	if (por) begin
		{mxa, act_q} <= '0;
		kbd_q   <= 6'h3F;
		kb_ma_q <= '0;
	end else begin
		act_q   <= act | (ce_r & ~nio & kb_ma == 3'd3);
		kbd_q   <= ce_r & act ? kbo & (kd[5:0] | {6{mxa}}) : kbo;
		kb_ma_q <= ce_r & ~nio_r ? kb_ma + 3'd1 : kb_ma;
		if (ce_r) mxa <= a[{1'b1, kb_ma}];
	end

endmodule
