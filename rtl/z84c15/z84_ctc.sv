// Z84C15 CTC: four channels (Zilog PS0181).
//
// Registers are accessed on cen_n (stb), the system clock is counted on cen_p. TRG inputs must be synchronous to clk.
// Requests that arrive while nM1 is low wait until it rises: the chain does not change during an acknowledge.

module z84_ctc
(
	input  logic       clk,
	input  logic       cen_p,
	input  logic       nPOR,       // only power-on clears the vector
	input  logic       nRESET,
	input  logic       nM1,

	input  logic       wr_stb,
	input  logic [1:0] addr,
	input  logic [7:0] din,
	output logic [7:0] dout,

	input  logic [3:0] trg,
	output logic [3:0] zcto,       // one clk wide, together with cen_p for timers

	output logic [3:0] ip,
	input  logic [3:0] ack,        // clear the request
	output logic [4:0] vector      // bits 7-3
);

logic [7:0] down[4];
logic [3:0] awaiting;
assign dout = down[addr];

always_ff @(posedge clk) begin
	if (~nPOR) vector <= '0;
	else if (wr_stb && addr == 0 && ~din[0] && ~awaiting[0]) vector <= din[7:3];
end

genvar i;
generate for (i = 0; i < 4; i++) begin : gen
	z84_ctc_ch ch
	(
		.clk, .cen_p, .nRESET, .nM1,
		.wr(wr_stb && addr == i), .din, .down(down[i]),
		.trg(trg[i]), .zc(zcto[i]), .ip(ip[i]), .ack(ack[i]), .awaiting(awaiting[i])
	);
end endgenerate

endmodule


module z84_ctc_ch
(
	input  logic       clk,
	input  logic       cen_p,
	input  logic       nRESET,
	input  logic       nM1,
	input  logic       wr,
	input  logic [7:0] din,
	output logic [7:0] down,       // 0 = 256
	input  logic       trg,
	output logic       zc,
	output logic       ip,
	input  logic       ack,
	output logic       awaiting    // the next write is the time constant
);

// Control word: 7 interrupt enable, 6 counter mode, 5 prescaler 256, 4 rising edge, 3 timer starts on the trigger,
// 2 a time constant follows, 1 reset
logic [7:0] ctl;
logic [7:0] tc;
logic       running;
logic       wait_trg;
logic [7:0] pre;                   // clocks since the last timer step
logic       late;                  // request held back by nM1

wire  act = trg ~^ ctl[4];
logic act_d;
wire  edge_hit = act & ~act_d;

wire timer_step   = cen_p & running & ~wait_trg & ~ctl[6] & (pre >= (ctl[5] ? 8'd255 : 8'd15));
wire counter_step = running & ~wait_trg & ctl[6] & edge_hit;
wire step         = timer_step | counter_step;

assign zc = step & (down == 8'd1);

always_ff @(posedge clk) begin
	act_d <= act;

	if (~nRESET) begin
		ctl      <= 8'h03;
		tc       <= '0;
		down     <= '0;
		pre      <= '0;
		{awaiting, running, wait_trg, ip, late} <= '0;
	end
	else begin
		if (cen_p) pre <= timer_step ? 8'd0 : pre + 8'd1;
		if (step)  down <= zc ? tc : down - 8'd1;
		if (wait_trg & edge_hit) begin
			wait_trg <= 1'b0;
			pre      <= '0;
		end

		if (nM1 & late) begin
			ip   <= 1'b1;
			late <= 1'b0;
		end
		if (ack) ip <= 1'b0;
		if (zc & ctl[7]) begin
			if (nM1) ip   <= 1'b1;
			else     late <= 1'b1;
		end

		if (wr) begin
			if (awaiting) begin
				tc       <= din;
				awaiting <= 1'b0;
				if (~running) begin
					running  <= 1'b1;
					down     <= din;
					ctl[1]   <= 1'b0;
					wait_trg <= ~ctl[6] & ctl[3];
					pre      <= '0;
				end
			end
			else if (din[0]) begin
				ctl <= din;
				if (din[1]) begin
					running  <= 1'b0;
					wait_trg <= 1'b0;
				end
				else if (ctl[6] != din[6]) pre <= '0;
				if (din[2]) awaiting <= 1'b1;
				if (~din[7]) begin
					ip   <= 1'b0;
					late <= 1'b0;
				end
			end
		end
	end
end

endmodule
