// General Sound with 2 MB: a Z80 at 12 MHz, 32 KB ROM, four 8-bit DACs with 6-bit volumes, interrupt at 37.5 kHz.
//
// Memory of the card's CPU: 0000 ROM, 4000 the first half of RAM page 1, 8000 the 32 KB page of port 0 (0 = ROM, 1-63 =
// RAM). A read of 6000-7FFF loads DAC A9-A8. The ROM and the half page at 4000, where the firmware keeps its variables,
// its stack and the sample buffers, are block RAM. The other 1.98 MB are in the DDR3 behind a cache (gs_mem.sv).
//
// 84 MHz / 7 is the card's 12 MHz. While the DDR3 makes the CPU wait, its missed T-states are counted, and it makes up
// for them at 21 MHz: the program runs as with the zero-wait memory of the card, within a microsecond. The interrupt
// comes from its own divider.
//
// Flags as on the card: bit 7 (data) is one for both directions, bit 0 is the command flag.

module gs
#(
	parameter ROM = "rtl/isa/gs105b.hex"
)
(
	input  logic        clk,            // 84 MHz
	input  logic        reset,          // power-on: everything

	// ZX-bus, strobes of one clock
	input  logic  [7:0] a,
	input  logic  [7:0] d,
	input  logic        rd, wr,
	output logic  [7:0] q,

	output logic signed [14:0] out_l, out_r,   // DACs 0 + 1 and 2 + 3

	output logic [20:0] mem_a,
	output logic  [7:0] mem_d,
	output logic        mem_rd, mem_wr, // held until mem_ack
	input  logic        mem_ack,
	input  logic  [7:0] mem_q
);

// ---- host side
wire sel_bb = a == 8'hBB, sel_b3 = a == 8'hB3, sel_33 = a == 8'h33;
logic       f_data = 0, f_cmd = 0;
logic [7:0] cmd = 0, din = 0, dout = 0;
always_comb
	if (sel_bb)      q = {f_data, 6'h3F, f_cmd};
	else if (sel_b3) q = dout;
	else             q = 8'hFF;

// ---- reset of the CPU: held for some T-states
logic [8:0] rst_cnt = '1;
wire        rst = rst_cnt != 0;
always_ff @(posedge clk)
	if (reset | (wr & sel_33 & d[7])) rst_cnt <= '1;
	else if (rst)                     rst_cnt <= rst_cnt - 9'd1;

// ---- CPU clock
logic  [2:0] div = 0;
logic  [9:0] owed = 0;                  // T-states the CPU is behind
logic  [2:0] since = 0;                 // clocks since the last enable
logic        half = 0;                  // the next enable is cen_n
logic        cen_p = 0, cen_n = 0;
logic        stall;
wire         tick = div == 3'd6;
wire         go_p = ~half & owed != 0 & since >= 3'd1 & ~stall;
wire         go_n =  half & since >= (owed != 0 ? 3'd1 : 3'd2) & ~stall;
always_ff @(posedge clk) begin
	div   <= tick ? 3'd0 : div + 3'd1;
	cen_p <= go_p;
	cen_n <= go_n;
	if (go_p | go_n) begin
		half  <= go_p;
		since <= '0;
	end else if (since != '1) since <= since + 3'd1;
	if (reset) owed <= '0;
	else if (tick & ~go_p & owed != '1) owed <= owed + 10'd1;
	else if (go_p & ~tick) owed <= owed - 10'd1;
end

logic [15:0] adr;
logic  [7:0] cpu_do, cpu_di;
logic        mreq, iorq, crd, cwr, m1, int_f = 0, nmi_f = 0;
Z80 cpu
(
	.clk, .cen_p, .cen_n,
	.data_in(cpu_di), .data_out(cpu_do), .adr, .mreq, .iorq, .rd(crd), .wr(cwr),
	.data_z(), .adr_z(), .controls_z(), .rfsh(), .p_m1(m1), .halt(),
	.p_wait(1'b0), .p_int(int_f), .nmi(nmi_f), .reset(rst), .busrq(1'b0), .busack()
);

// ---- interrupt: 320 T-states of 12 MHz
logic [11:0] int_cnt = 0;
wire         int_now = int_cnt == 12'd2239;
always_ff @(posedge clk) begin
	int_cnt <= int_now | reset ? 12'd0 : int_cnt + 12'd1;
	if (int_now)            int_f <= 1'b1;
	if ((iorq & m1) | rst)  int_f <= 1'b0;
	nmi_f <= ~rst & ((wr & sel_33 & d[6]) | (nmi_f & ~(cen_p | cen_n)));
end

// ---- the card's bus, one clock behind the CPU
logic [15:0] ad;
logic  [7:0] dq;
logic        mr_q = 0, mw_q = 0, ir_q = 0, iw_q = 0;    // the cycle is on
logic        mr_z = 0, ir_z = 0, iw_z = 0;
always_ff @(posedge clk) begin
	ad   <= adr;
	dq   <= cpu_do;
	mr_q <= mreq & crd;
	mw_q <= mreq & cwr;
	ir_q <= iorq & crd & ~m1;
	iw_q <= iorq & cwr;
	{mr_z, ir_z, iw_z} <= {mr_q, ir_q, iw_q};
end
wire io_wr  = iw_q & ~iw_z;
wire io_end = (ir_z & ~ir_q) | (iw_z & ~iw_q);           // the flags change at the end of a cycle

logic  [5:0] page = 0;
wire   [5:0] pg   = ad[15] ? page : {5'd0, ad[14]};
wire  [20:0] la   = {pg, ad[15] & ad[14], ad[13:0]};
wire         is_rom = la[20:15] == 6'd0;
wire         is_ram = la[20:14] == 7'd2;
wire         is_ext = ~is_rom & ~is_ram;

// ---- block RAM
(* ramstyle = "M10K, no_rw_check" *) logic [7:0] rom[0:32767];
(* ramstyle = "M10K, no_rw_check" *) logic [7:0] ram[0:16383];
initial $readmemh(ROM, rom);
logic [7:0] rom_q, ram_q;
always_ff @(posedge clk) rom_q <= rom[la[14:0]];
always_ff @(posedge clk) begin
	if (mw_q & is_ram) ram[la[13:0]] <= dq;
	ram_q <= ram[la[13:0]];
end

// ---- DDR3: the CPU stops until the answer
logic       done = 0;
logic [7:0] ext_q;
assign mem_a  = la;
assign mem_d  = dq;
assign mem_rd = mr_q & is_ext & ~done;
assign mem_wr = mw_q & is_ext & ~done;
assign stall  = (mem_rd | mem_wr) & ~rst;
always_ff @(posedge clk) begin
	if (~mr_q & ~mw_q) done <= 1'b0;
	else if (mem_ack)  done <= 1'b1;
	if (mem_ack) ext_q <= mem_q;
end

logic [7:0] io_q;
always_comb
	case (ad[3:0])
		4'h1:    io_q = cmd;
		4'h2:    io_q = din;
		4'h4:    io_q = {f_data, 6'h3F, f_cmd};
		default: io_q = 8'hFF;
	endcase
always_ff @(posedge clk)
	cpu_di <= ir_q ? io_q : ~mr_q ? 8'hFF : is_rom ? rom_q : is_ram ? ram_q : ext_q;

// ---- registers
logic signed [7:0] ch[0:3];
logic        [5:0] vol[0:3];
always_ff @(posedge clk) begin
	if (io_wr)
		case (ad[3:0])
			4'h0: page <= dq[5:0];
			4'h3: dout <= dq;
			4'h6, 4'h7, 4'h8, 4'h9: vol[2'(ad[1:0] + 2'd2)] <= dq[5:0];
			default: ;
		endcase
	if (io_end)
		case (ad[3:0])
			4'h2: f_data <= 1'b0;
			4'h3: f_data <= 1'b1;
			4'h5: f_cmd  <= 1'b0;
			4'hA: f_data <= ~page[0];
			4'hB: f_cmd  <= vol[0][5];
			default: ;
		endcase
	if (rd & sel_b3) f_data <= 1'b0;
	if (wr & sel_b3) {f_data, din} <= {1'b1, d};
	if (wr & sel_bb) {f_cmd, cmd}  <= {1'b1, d};
	if (mr_z & ~mr_q & ad_z[15:13] == 3'b011) ch[ad_z[9:8]] <= {~cpu_di[7], cpu_di[6:0]};
	if (rst) page <= '0;
	if (reset) begin
		{f_data, f_cmd, cmd, din, dout} <= '0;
		for (int i = 0; i < 4; i++) {ch[i], vol[i]} <= '0;
	end
end
logic [15:0] ad_z;
always_ff @(posedge clk) ad_z <= ad;

// ---- DACs: one multiplier in turn
logic  [1:0] n = 0, n_q = 0;
logic signed [14:0] p;
logic signed [13:0] lev[0:3];
always_ff @(posedge clk) begin
	n      <= n + 2'd1;
	n_q    <= n;
	p      <= ch[n] * $signed({1'b0, vol[n]});
	lev[n_q] <= p[13:0];
	out_l  <= lev[0] + lev[1];
	out_r  <= lev[2] + lev[3];
end

endmodule
