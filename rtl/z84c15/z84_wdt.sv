// Z84C15 watchdog (PS0182 p. 316-317): WDTMR at F0, WDTCR at F1.
//
// WDTMR: 7 enable, 6-5 period 2^(16 + 2n) clocks. WDTCR: 4E clears the count, B1 stops it once WDTMR bit 7 is 0.
// nWDTOUT stays low from the timeout until the count is cleared.

module z84_wdt
(
	input  logic       clk,
	input  logic       cen_p,
	input  logic       nPOR,
	input  logic       wr_mr,
	input  logic       wr_cr,
	input  logic [7:0] din,
	output logic [7:0] wdtmr,
	output logic       nWDTOUT
);

logic        run;
logic [22:0] cnt;                  // bit 22 is 2^22, the longest period
wire  [22:0] period = 23'd1 << (5'd16 + {2'b0, wdtmr[6:5], 1'b0});

always_ff @(posedge clk) begin
	if (~nPOR) begin
		wdtmr   <= 8'hFB;
		run     <= 1'b1;
		cnt     <= '0;
		nWDTOUT <= 1'b1;
	end
	else begin
		if (cen_p & run & nWDTOUT) begin
			cnt <= cnt + 1'd1;
			if (cnt + 1'd1 >= period) nWDTOUT <= 1'b0;
		end
		if (wr_mr) begin
			wdtmr <= din;
			if (din[7] & ~wdtmr[7]) begin
				run     <= 1'b1;
				cnt     <= '0;
				nWDTOUT <= 1'b1;
			end
		end
		if (wr_cr) begin
			if (din == 8'h4E) begin
				cnt     <= '0;
				nWDTOUT <= 1'b1;
			end
			if (din == 8'hB1 & ~wdtmr[7]) run <= 1'b0;
		end
	end
end

endmodule
