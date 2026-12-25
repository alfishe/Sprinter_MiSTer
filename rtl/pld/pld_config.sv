// Loading of the PLD's configuration. The ROM's loader shifts the bitstream out through memory writes, one bit each,
// 59,215 x 8 of them. The bitstream is counted and hashed, not executed: the hash selects what the core does.
//
// Until the end of the stream the PLD is held at its power-up state (por), the CPU runs at 14 MHz, and its chip selects
// CS0 / CS1 choose ROM (pages C-F) and fast RAM. Afterwards the PLD makes a reset by itself.

module pld_config
(
	input  logic        clk,
	input  logic        reload,         // power-on, reset button, port code 2E
	input  logic        fast_start,     // take Standard without loading; not after code 2E, a program may load its own
	input  logic        code_2e,

	input  logic        nmr, nwr,
	input  logic  [7:0] d,

	output logic        por,
	output logic        game,           // which configuration: Game, otherwise Standard
	output logic        unknown,
	output logic        cen14_p, cen14_n
);

localparam logic [18:0] WRITES = 19'd473720;

logic [18:0] count = 0;
logic [31:0] hash = 32'h811C9DC5;
wire  [31:0] x = hash ^ {24'd0, d_q};
logic        wr_q = 0, fold = 0, active = 1, last = 0;
logic  [7:0] d_q;
logic        by_program = 0, soft_q = 0;
logic  [8:0] hold = '1;                             // the table of the PLD is restored meanwhile
wire         wr = ~nmr & ~nwr;
assign       por = active | hold != 0;

always_ff @(posedge clk) begin
	wr_q <= wr;
	fold <= 1'b0;
	last <= 1'b0;
	if (code_2e) by_program <= 1'b1;
	else if (reload & ~soft_q) by_program <= 1'b0;
	soft_q <= reload & (code_2e | soft_q);
	if (reload) begin
		{active, count, hold} <= {1'b1, 19'd0, 9'h1FF};
		hash <= 32'h811C9DC5;
	end else begin
		if (hold != 0) hold <= hold - 9'd1;
		if (active) begin
			if (fast_start & ~by_program) {active, game, unknown} <= 3'b000;
			else begin
				if (wr & ~wr_q) {d_q, fold} <= {d, 1'b1};
				if (fold) begin                        // FNV-1a: x * 01000193h
					hash  <= x + (x << 1) + (x << 4) + (x << 7) + (x << 8) + (x << 24);
					count <= count + 19'd1;
					last  <= count == WRITES - 19'd1;
				end
				if (last) begin
					active  <= 1'b0;
					hold    <= '1;                  // the table once more, now that the configuration is known
					game    <= hash == 32'hC0FA3055;
					unknown <= hash != 32'hC0FA3055 & hash != 32'hFC0928F2 & hash != 32'h29641AB3;
				end
			end
		end
	end
end

logic [2:0] div = 0;                                // 84 / 6
always_ff @(posedge clk) div <= div == 3'd5 ? 3'd0 : div + 3'd1;
assign cen14_p = div == 3'd0;
assign cen14_n = div == 3'd3;

endmodule
