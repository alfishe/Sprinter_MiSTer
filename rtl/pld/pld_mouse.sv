// Sprinter PLD: serial mouse as Kempston mouse counters. Transcribed from MOUSE.TDF.
//
// A receiver for 1200 baud, 7 data bits, no parity, one or more stop bits. It samples once per video line (15.625 kHz),
// 13 samples a bit; every edge of the line restarts the bit counter. rg fills with ones, the start bit runs down to
// rg[0] and marks a complete character: rg[7] is its bit 6, the mark of the first character of a packet.

module pld_mouse
(
	input  logic       clk,
	input  logic       ce_r,
	input  logic       por,
	input  logic       line,            // CTH5, rises once per video line
	input  logic       mouse_d,

	output logic [9:0] out_x,
	output logic [9:0] out_y,
	output logic [1:0] out_k            // {left, right}, 1 = pressed
);

logic       clk_k, d_q;
logic [3:0] ct_q;
logic [9:0] rg;
logic [1:0] state;
logic [3:0] rgk;                        // bits 7-6 of Y and X

wire        tick = ce_r & line & ~clk_k;
wire  [3:0] ct   = mouse_d ^ ~d_q ? ct_q : 4'd0;
wire  [9:0] dx   = {{2{rgk[1]}}, rgk[1:0], rg[6:1]};
wire  [9:0] dy   = {{2{rgk[3]}}, rgk[3:2], rg[6:1]};

always_ff @(posedge clk)
	if (por) begin
		{clk_k, d_q} <= '0;
		ct_q  <= '0;
		rg    <= '0;
		state <= '0;
		{out_k, rgk} <= '0;
		out_x <= '0;
		out_y <= '0;
	end else begin
		if (ce_r) clk_k <= line;
		ct_q <= ct;
		if (tick) begin
			d_q  <= mouse_d;
			ct_q <= mouse_d ^ ~d_q ? ct == 4'd12 ? 4'd0 : ct + 4'd1 : 4'd0;
			if (~rg[0])            rg <= '1;
			else if (ct == 4'd4)   rg <= {mouse_d, rg[9:1]};
			if (~rg[0]) begin
				state <= {state[0], rg[7]};
				if (rg[7]) {out_k, rgk} <= rg[6:1];
				if (~rg[7] & state == 2'd1) out_x <= out_x + dx;
				if (~rg[7] & state == 2'd2) out_y <= out_y + dy;
			end
		end
	end

endmodule
