// The keyboard cable. hps_io changes the data together with the rising clock edge; a keyboard holds them for some
// microseconds after it. The SIO of the CPU chip samples at that edge, the PLD at the falling one, so the data are delayed.
//
// The data output of hps_io is 0 from power-on to the end of the first frame: hidden until the first clock pulse.
//
// hps_io starts the next frame 4.5 bits after the last clock pulse, and the decoder of the PLD needs 8 video lines
// (512 us) to digest a code: PS2DIV must give bits of 120 us or more (5600 with 84 MHz: 133 us).

module ps2_line
(
	input  logic clk,                   // 84 MHz
	input  logic clk_i, dat_i,
	output logic clk_o, dat_o
);

logic       dat_q, dat_d = 1'b1, started = 1'b0;
logic [9:0] cnt;
assign dat_o = dat_d | ~started;
always_ff @(posedge clk) begin
	clk_o <= clk_i;
	if (clk_o & ~clk_i) started <= 1'b1;
	dat_q <= dat_i;
	if (dat_q != dat_i) cnt <= '1;      // 12 us
	else if (cnt != 0)  cnt <= cnt - 10'd1;
	else                dat_d <= dat_q;
end

endmodule
