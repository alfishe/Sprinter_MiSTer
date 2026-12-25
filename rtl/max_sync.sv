// Sync generator of the MAX (SP2_MAX.TDF): 14 MHz, 16 x 56 clocks per line, 320 or 312 lines. Runs from power-on; the PLD
// follows it through sync_h and sync_v.
module max_sync
(
	input  logic       clk,             // 84 MHz
	input  logic       lines_312,
	output logic       ce14,
	output logic [9:0] h = 0,           // {CTH, CT}: 0-895
	output logic [8:0] v = 0,
	output logic       hs = 0, vs = 0,
	output logic       sync_h, sync_v
);
logic [2:0] div = 0;
assign ce14   = div == 3'd5;
assign sync_h = h[9];
assign sync_v = v[8];
wire   ht_d   = h[9:6] == 4'b1101;

always_ff @(posedge clk) begin
	div <= ce14 ? 3'd0 : div + 3'd1;
	if (ce14) begin
		h[3:0] <= h[3:0] + 4'd1;
		if (h[3:0] == 4'd15) begin
			hs     <= ht_d;
			h[9:4] <= hs & h[5:4] == 2'd3 ? 6'd0 : h[9:4] + 6'd1;
			if (ht_d & ~hs) begin
				vs <= v[8:2] == 7'b1001111 | (v[8:2] == 7'b1001101 & lines_312);
				v  <= vs & v[1:0] == 2'd3 ? 9'd0 : v + 9'd1;
			end
		end
	end
end
endmodule
