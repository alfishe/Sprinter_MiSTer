// The two ISA-8 slots of the board and the ZX-bus adapter in slot 1.
//
// A slot is seen through window 3 on pages D0, D2 (memory of slot 1, 2) and D4, D6 (ports of slot 1, 2). The PLD gives
// RA17 = 1, RA16 = 0, RA15 = ports, RA14 = slot; the decoder DD7 makes the strobes from them. A write to code 1B clocks
// the latch DD6: bits 0-5 = SA14-SA19, 6 = AEN, 7 = RESET DRV. The latch has no reset; it starts at 0 here.
//
// The adapter hands every port cycle of its slot to the ZX-bus. An empty slot reads FF.

module isa_bus
(
	input  logic        clk,
	input  logic        power_on,
	input  logic        slot1_on,       // the adapter is in slot 1

	// CPU side, active low
	input  logic        cs_isa, cs_cash,
	input  logic [17:14] ra,
	input  logic [13:0] a,
	input  logic  [7:0] d,
	input  logic        nrd, nwr,
	output logic        rd_sel,         // the slots drive the data bus
	output logic  [7:0] q,

	// ZX-bus of the adapter: one clock at the end of a cycle, address and data still stand
	output logic  [7:0] zx_a,
	output logic  [7:0] zx_d,
	output logic        zx_rd, zx_wr,   // a cycle ended
	output logic        zx_reset,       // RESET DRV
	input  logic  [7:0] zx_q            // for zx_a, FF when no card answers
);

// /CS_CASH falls without the ISA select and with /MREQ high only for the latch
logic [7:0] latch = 0;
wire        sel   = ~cs_isa & ra[17] & ~ra[16];
wire        clk6  = ~cs_cash & cs_isa & ~nwr & ~ra[16];
logic       rd_q = 0, wr_q = 0;
wire        port1 = ra[15] & ~ra[14] & slot1_on & ~latch[6];

always_ff @(posedge clk) begin
	if (power_on)  latch <= '0;
	else if (clk6) latch <= d;

	rd_q  <= sel & port1 & ~nrd & ~zx_reset;
	wr_q  <= sel & port1 & ~nwr & ~zx_reset;
	if (sel) zx_a <= a[7:0];
	if (sel & ~nwr) zx_d <= d;
	q     <= port1 & ~zx_reset ? zx_q : 8'hFF;
end
// The ends of the strobes: a flag may change only when the CPU has its data
assign zx_rd    = rd_q & (~sel | nrd);
assign zx_wr    = wr_q & (~sel | nwr);
assign zx_reset = latch[7];
assign rd_sel   = sel & ~nrd;

endmodule
