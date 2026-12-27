// Three users of the core's DDR3 port, all with bursts of one word of 8 bytes. A user holds rd or we until its busy is low
// for a clock and has one read on its way at most. Fixed order: 0 first.

module ddr_arb
(
	input  logic        clk,

	input  logic  [2:0] rd, we,
	output logic  [2:0] busy, ready,
	input  logic [2:0][28:0] a,
	input  logic [2:0][63:0] d,
	input  logic [2:0][7:0] be,
	output logic [63:0] q,

	input  logic        DDRAM_BUSY,
	output logic  [7:0] DDRAM_BURSTCNT,
	output logic [28:0] DDRAM_ADDR,
	input  logic [63:0] DDRAM_DOUT,
	input  logic        DDRAM_DOUT_READY,
	output logic        DDRAM_RD = 0,
	output logic [63:0] DDRAM_DIN,
	output logic  [7:0] DDRAM_BE,
	output logic        DDRAM_WE = 0
);

// The next command is loaded when the last one is gone
wire        free = ~(DDRAM_RD | DDRAM_WE) | ~DDRAM_BUSY;
wire  [2:0] want = rd | we;
wire  [1:0] n    = want[0] ? 2'd0 : want[1] ? 2'd1 : 2'd2;
wire        go   = free & |want;
assign busy = ~(3'(go) << n);

always_ff @(posedge clk)
	if (free) begin
		DDRAM_RD   <= go & rd[n];
		DDRAM_WE   <= go & we[n];
		DDRAM_ADDR <= a[n];
		DDRAM_DIN  <= d[n];
		DDRAM_BE   <= be[n];
	end
assign DDRAM_BURSTCNT = 8'd1;

// Answers come in the order of the reads
logic [1:0] who[0:3];
logic [1:0] wp = 0, rp = 0;
always_ff @(posedge clk) begin
	if (go & rd[n]) begin who[wp] <= n; wp <= wp + 2'd1; end
	if (DDRAM_DOUT_READY) rp <= rp + 2'd1;
end
always_ff @(posedge clk) begin
	ready <= 3'(DDRAM_DOUT_READY) << who[rp];
	q     <= DDRAM_DOUT;
end

endmodule
