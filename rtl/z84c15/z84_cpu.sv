// Z84C15 CPU: the silicon-derived Z80 (z80/) with the chip's programmed waits, active-low pins.
//
// One T-state is a cen_p strobe followed by a cen_n strobe.

module z84_cpu
(
	input  logic         clk,
	input  logic         cen_p,
	input  logic         cen_n,
	input  logic         nPOR,
	input  logic         nRESET,

	output logic  [15:0] A,
	input  logic   [7:0] DI,
	output logic   [7:0] DO,
	output logic         nM1,
	output logic         nMREQ,
	output logic         nIORQ,
	output logic         nRD,
	output logic         nWR,
	output logic         nRFSH,
	output logic         nHALT,
	output logic         nBUSACK,
	input  logic         nWAIT,
	input  logic         nINT,
	input  logic         nNMI,
	input  logic         nBUSRQ,

	input  logic         onchip,     // A[7:0] is an on-chip port
	input  logic   [7:0] wcr,
	input  logic   [7:0] mwbr,
	input  logic         wcr_wr,
	output logic         window,
	output logic         ext_phase
);

wire mreq, iorq, rd, wr, rfsh, m1, halt, busack;
wire wait_n, inta_hold;

assign nMREQ   = ~mreq;
assign nIORQ   = ~iorq | inta_hold;
assign nRD     = ~rd;
assign nWR     = ~wr;
assign nRFSH   = ~rfsh;
assign nM1     = ~m1;
assign nHALT   = ~halt;
assign nBUSACK = ~busack;

// The CPU looks at /NMI only with its enables: a pulse between them is kept until the next one
logic nmi_seen;
always_ff @(posedge clk) nmi_seen <= ~(cen_p | cen_n) & (~nNMI | nmi_seen);

Z80 cpu
(
	.clk, .cen_p, .cen_n,
	.data_in(DI),
	.data_out(DO),
	.adr(A),
	.mreq, .iorq, .rd, .wr,
	.data_z(), .adr_z(), .controls_z(),
	.rfsh,
	.p_m1(m1),
	.halt,
	.p_wait(~wait_n),
	.p_int(~nINT),
	.nmi(~nNMI | nmi_seen),
	.reset(~(nRESET & nPOR)),
	.busrq(~nBUSRQ),
	.busack
);

z84_wait waits
(
	.clk, .cen_n, .nPOR, .nRESET,
	.nM1, .nMREQ, .nIORQ(~iorq), .nRFSH, .A, .DI, .onchip,
	.wcr, .mwbr, .wcr_wr,
	.nWAIT, .cpu_wait_n(wait_n), .inta_hold, .ext_phase, .window
);

endmodule
