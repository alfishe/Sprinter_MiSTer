// Sector buffers of the four drives, 2 KB each: 16-bit words on the ATA side, bytes on the other. Two byte lanes, 8 M10K.

module ide_buf
(
	input  logic        clk,

	input  logic [11:0] a_addr,
	input  logic        a_we,
	input  logic [15:0] a_din,
	output logic [15:0] a_q,

	input  logic [12:0] b_addr,
	input  logic        b_we,
	input  logic  [7:0] b_din,
	output logic  [7:0] b_q
);

logic [7:0] qb0, qb1;
logic       lane;
always_ff @(posedge clk) lane <= b_addr[0];
assign b_q = lane ? qb1 : qb0;

ide_lane lo(.clk, .a_addr, .a_we, .a_din(a_din[7:0]),  .a_q(a_q[7:0]),  .b_addr(b_addr[12:1]), .b_we(b_we & ~b_addr[0]), .b_din, .b_q(qb0));
ide_lane hi(.clk, .a_addr, .a_we, .a_din(a_din[15:8]), .a_q(a_q[15:8]), .b_addr(b_addr[12:1]), .b_we(b_we &  b_addr[0]), .b_din, .b_q(qb1));

endmodule

module ide_lane
(
	input  logic        clk,
	input  logic [11:0] a_addr,
	input  logic        a_we,
	input  logic  [7:0] a_din,
	output logic  [7:0] a_q,
	input  logic [11:0] b_addr,
	input  logic        b_we,
	input  logic  [7:0] b_din,
	output logic  [7:0] b_q
);

(* ramstyle = "M10K, no_rw_check" *) logic [7:0] mem[0:4095] /*verilator public*/;

always @(posedge clk) begin
	if (a_we) mem[a_addr] <= a_din;
	a_q <= mem[a_addr];
end
always @(posedge clk) begin
	if (b_we) mem[b_addr] <= b_din;
	b_q <= mem[b_addr];
end

endmodule
