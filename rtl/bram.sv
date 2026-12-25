// Single-port block RAM, 64K x 8, registered input and output data; a write returns the old byte
module bram64k
(
	input  logic        clk,
	input  logic        we,
	input  logic [15:0] a,
	input  logic  [7:0] d,
	output logic  [7:0] q
);
(* ramstyle = "M10K, no_rw_check" *) logic [7:0] m[0:65535];
always_ff @(posedge clk) begin
	if (we) m[a] <= d;
	q <= m[a];
end
endmodule
