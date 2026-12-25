// One AY channel level to its exact amplitude, unsigned Q1.31. Tables: 0 the Sprinter's own (its PLD has a linear DAC and
// this table), 1 AY-3-8910, 2 YM2149 (from the HQ audio of the ZX Spectrum core).

module ay_dac
(
	input  logic        clk,
	input  logic  [1:0] mode,
	input  logic  [3:0] level,
	output logic [31:0] value
);
always_ff @(posedge clk)
	case (mode)
		2'd0: case (level)
			4'd0: value <= 32'h00000000; 4'd1: value <= 32'h00B60B61; 4'd2: value <= 32'h016C16C1; 4'd3: value <= 32'h02222222;
			4'd4: value <= 32'h02D82D83; 4'd5: value <= 32'h03E93E94; 4'd6: value <= 32'h05B05B06; 4'd7: value <= 32'h07D27D28;
			4'd8: value <= 32'h0B60B60B; 4'd9: value <= 32'h10000000; 4'd10: value <= 32'h16C16C17; 4'd11: value <= 32'h20000000;
			4'd12: value <= 32'h2D27D27D; 4'd13: value <= 32'h40000000; 4'd14: value <= 32'h5AAAAAAB; 4'd15: value <= 32'h7FFFFFFF;
		endcase
		2'd1: case (level)
			4'd0: value <= 32'h00000000; 4'd1: value <= 32'h01478148; 4'd2: value <= 32'h01D981DA; 4'd3: value <= 32'h02B202B2;
			4'd4: value <= 32'h03EE03EE; 4'd5: value <= 32'h05D485D5; 4'd6: value <= 32'h08418842; 4'd7: value <= 32'h0DBE0DBE;
			4'd8: value <= 32'h10341034; 4'd9: value <= 32'h1A3D1A3D; 4'd10: value <= 32'h25672567; 4'd11: value <= 32'h2FB92FB9;
			4'd12: value <= 32'h3F0B3F0B; 4'd13: value <= 32'h51525152; 4'd14: value <= 32'h671D671D; 4'd15: value <= 32'h7FFFFFFF;
		endcase
		default: case (level)
			4'd0: value <= 32'h00000000; 4'd1: value <= 32'h00FD00FD; 4'd2: value <= 32'h01C981CA; 4'd3: value <= 32'h02900290;
			4'd4: value <= 32'h03CD03CD; 4'd5: value <= 32'h052B852C; 4'd6: value <= 32'h07778778; 4'd7: value <= 32'h09F489F5;
			4'd8: value <= 32'h0E380E38; 4'd9: value <= 32'h13019302; 4'd10: value <= 32'h1B141B14; 4'd11: value <= 32'h23FB23FB;
			4'd12: value <= 32'h33413341; 4'd13: value <= 32'h44684468; 4'd14: value <= 32'h61066106; 4'd15: value <= 32'h7FFFFFFF;
		endcase
	endcase
endmodule
