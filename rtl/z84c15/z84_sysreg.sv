// Z84C15 system control registers (PS0182 p. 316-321): SCRP at EE selects the register behind SCDP at EF, F4 is the
// interrupt priority. Only power-on restores them; /RESET leaves them alone.

module z84_sysreg
(
	input  logic        clk,
	input  logic        nPOR,
	input  logic        wr_stb,
	input  logic  [7:0] addr,
	input  logic  [7:0] din,
	output logic  [7:0] dout,

	input  logic        window,    // power-on window: WCR reads FF
	output logic  [7:0] wcr,
	output logic  [7:0] mwbr,
	output logic        wcr_wr,
	output logic  [2:0] priority_sel,

	input  logic  [3:0] a_hi,      // A[15:12]
	output logic        nCS0,
	output logic        nCS1
);

logic [7:0] scrp, csbr, mcr;

assign wcr_wr = wr_stb && addr == 8'hEF && scrp == 8'd0;

always_ff @(posedge clk) begin
	if (~nPOR) begin
		scrp         <= '0;
		wcr          <= '0;
		mwbr         <= 8'hF0;
		csbr         <= 8'hFF;
		mcr          <= 8'h01;
		priority_sel <= '0;
	end
	else if (wr_stb) begin
		case (addr)
			8'hEE: scrp <= din;
			8'hEF:
				case (scrp)
					8'd0: wcr  <= din;
					8'd1: mwbr <= din;
					8'd2: csbr <= din;
					8'd3: mcr  <= din;
					default: ;
				endcase
			8'hF4: priority_sel <= din[2:0];
			default: ;
		endcase
	end
end

always_comb begin
	dout = 8'hFF;
	if (addr == 8'hEE) dout = scrp;
	if (addr == 8'hEF)
		case (scrp)
			8'd0: dout = window ? 8'hFF : wcr;
			8'd1: dout = mwbr;
			8'd2: dout = csbr;
			8'd3: dout = mcr;
			default: ;
		endcase
end

assign nCS0 = ~(mcr[0] & (a_hi <= csbr[3:0]));
assign nCS1 = ~(mcr[1] & (a_hi <= csbr[7:4]) & (a_hi > csbr[3:0]));

endmodule
