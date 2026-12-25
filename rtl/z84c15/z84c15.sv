// Zilog Z84C15 (IPC): Z80 CPU, wait-state generator, CTC, SIO, PIO, watchdog, chip selects, interrupt chain.
//
// On-chip ports, decoded by A7-A0 only: 10-13 CTC, 18-1B SIO, 1C-1F PIO, EE/EF system control, F0/F1 watchdog,
// F4 interrupt priority. cen_p / cen_n are the rising / falling edge of the CPU clock. All inputs must be synchronous
// to clk. nPOR is power-on: it restores the system registers and starts the wait generator's 15-M1 window, which
// nRESET does not.

module z84c15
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

	output logic         nCS0,
	output logic         nCS1,
	output logic         nWDTOUT,

	input  logic   [3:0] TRG,
	output logic   [3:0] ZCTO,

	input  logic   [1:0] RxD,        // 0 = channel A, 1 = channel B
	input  logic   [1:0] RxC,
	input  logic   [1:0] TxC,
	output logic   [1:0] TxD,
	output logic   [1:0] nRTS,
	output logic   [1:0] nDTR,

	input  logic   [7:0] PA_in,
	output logic   [7:0] PA_out,
	output logic   [7:0] PA_oe,
	input  logic   [7:0] PB_in,
	output logic   [7:0] PB_out,
	output logic   [7:0] PB_oe,

	input  logic         IEI,
	output logic         IEO,

	output logic         onchip,     // the address is an on-chip port: the board must not answer the I/O cycle
	output logic         vector_oe,  // the chip supplies the vector of this INTA cycle
	output logic         ext_phase   // the wait generator looks at nWAIT
);

wire nreset_i = nRESET & nPOR;

// ---- port decode. A register access happens once, on the first cen_n of the I/O cycle
always_comb
	casez (A[7:0])
		8'b0001_00??: onchip = 1'b1;   // CTC
		8'b0001_1???: onchip = 1'b1;   // SIO, PIO
		8'hEE, 8'hEF, 8'hF0, 8'hF1, 8'hF4: onchip = 1'b1;
		default: onchip = 1'b0;
	endcase

wire  io     = ~nIORQ & nM1;
wire  inta   = ~nIORQ & ~nM1;
logic io_done, inta_done;
always_ff @(posedge clk) begin
	if (~nreset_i) {io_done, inta_done} <= '0;
	else begin
		if (~io)        io_done <= 1'b0;
		else if (cen_n) io_done <= 1'b1;
		if (~inta)      inta_done <= 1'b0;
		else if (cen_n) inta_done <= 1'b1;
	end
end
wire stb      = io & cen_n & ~io_done & onchip;
wire rd_stb   = stb & ~nRD;
wire wr_stb   = stb & ~nWR;
wire inta_stb = inta & cen_n & ~inta_done;

wire sel_ctc = A[7:2] == 6'b0001_00;
wire sel_sio = A[7:2] == 6'b0001_10;
wire sel_pio = A[7:2] == 6'b0001_11;

// ---- CPU
logic [7:0] cpu_di, rd_data;
logic [7:0] wcr, mwbr;
logic       wcr_wr, window;
logic       int_chip;

z84_cpu cpu
(
	.clk, .cen_p, .cen_n, .nPOR, .nRESET,
	.A, .DI(cpu_di), .DO, .nM1, .nMREQ, .nIORQ, .nRD, .nWR, .nRFSH, .nHALT, .nBUSACK,
	.nWAIT, .nINT(nINT & ~int_chip), .nNMI, .nBUSRQ,
	.onchip, .wcr, .mwbr, .wcr_wr, .window, .ext_phase
);

// ---- registers
logic [7:0] sys_do, ctc_do, sio_do, pio_do, wdtmr;
logic [2:0] prio;

z84_sysreg sysreg
(
	.clk, .nPOR, .wr_stb, .addr(A[7:0]), .din(DO), .dout(sys_do),
	.window, .wcr, .mwbr, .wcr_wr, .priority_sel(prio),
	.a_hi(A[15:12]), .nCS0, .nCS1
);

z84_wdt wdt
(
	.clk, .cen_p, .nPOR, .wr_mr(wr_stb && A[7:0] == 8'hF0), .wr_cr(wr_stb && A[7:0] == 8'hF1), .din(DO), .wdtmr, .nWDTOUT
);

logic [3:0] ctc_ip, ctc_ack, sio_ip;
logic [1:0] pio_ip, pio_ack;
logic [4:0] ctc_vec;
logic [7:0] sio_vec[4], pio_vec[2];
logic       sio_reti;
logic [1:0] sio_reset;

z84_ctc ctc
(
	.clk, .cen_p, .nPOR, .nRESET(nreset_i), .nM1,
	.wr_stb(wr_stb & sel_ctc), .addr(A[1:0]), .din(DO), .dout(ctc_do),
	.trg(TRG), .zcto(ZCTO), .ip(ctc_ip), .ack(ctc_ack), .vector(ctc_vec)
);

z84_sio sio
(
	.clk, .nRESET(nreset_i), .nM1,
	.rd_stb(rd_stb & sel_sio), .wr_stb(wr_stb & sel_sio), .addr(A[1:0]), .din(DO), .dout(sio_do),
	.rxd(RxD), .rxc(RxC), .txc(TxC), .txd(TxD), .nRTS, .nDTR,
	.ip(sio_ip), .vector(sio_vec), .reti_cmd(sio_reti), .ch_reset(sio_reset)
);

z84_pio pio
(
	.clk, .nRESET(nreset_i), .nM1,
	.wr_stb(wr_stb & sel_pio), .addr(A[1:0]), .din(DO), .dout(pio_do),
	.pa_in(PA_in), .pa_out(PA_out), .pa_oe(PA_oe), .pb_in(PB_in), .pb_out(PB_out), .pb_oe(PB_oe),
	.ip(pio_ip), .ack(pio_ack), .vector(pio_vec)
);

// ---- interrupt chain. Sources: 0-3 CTC, 4-7 SIO, 8-9 PIO; the priority register orders the three devices
logic [9:0] ip, ius;
assign ip = {pio_ip, sio_ip, ctc_ip};

localparam logic [19:0] DEV = {2'd2, 2'd2, {4{2'd1}}, {4{2'd0}}};   // device of each source

logic [2:0] req, srv;              // per device: CTC, SIO, PIO
logic [3:0] src[3];                // its highest request that no service blocks
logic [3:0] isv[3];                // its highest service

always_comb begin
	{req, srv} = '0;
	src = '{4'd0, 4'd0, 4'd0};
	isv = '{4'd0, 4'd0, 4'd0};
	for (int i = 9; i >= 0; i--) begin
		if (ip[i]) begin
			req[DEV[2*i +: 2]] = 1'b1;
			src[DEV[2*i +: 2]] = i[3:0];
		end
		if (ius[i]) begin
			srv[DEV[2*i +: 2]] = 1'b1;
			isv[DEV[2*i +: 2]] = i[3:0];
			req[DEV[2*i +: 2]] = 1'b0;      // blocks itself and everything after it; a higher source may set it again
		end
	end
end

logic [1:0] order[3];
always_comb
	case (prio)
		3'd0:       order = '{2'd0, 2'd1, 2'd2};
		3'd1:       order = '{2'd1, 2'd0, 2'd2};
		3'd2, 3'd6: order = '{2'd0, 2'd2, 2'd1};
		3'd3, 3'd7: order = '{2'd2, 2'd1, 2'd0};
		3'd4:       order = '{2'd2, 2'd0, 2'd1};
		default:    order = '{2'd1, 2'd2, 2'd0};
	endcase

logic       hit, any_srv;
logic [3:0] hit_src, srv_src;
always_comb begin
	hit     = 1'b0;
	any_srv = 1'b0;
	hit_src = '0;
	srv_src = '0;
	for (int k = 0; k < 3; k++) begin
		if (~any_srv & ~hit & req[order[k]]) begin
			hit     = 1'b1;
			hit_src = src[order[k]];
		end
		if (~any_srv & srv[order[k]]) begin
			any_srv = 1'b1;
			srv_src = isv[order[k]];
		end
	end
end

assign int_chip = IEI & hit;
assign IEO      = IEI & ~hit & ~any_srv;

logic [7:0] vec;
always_comb
	if (hit_src < 4)      vec = {ctc_vec, hit_src[1:0], 1'b0};
	else if (hit_src < 8) vec = sio_vec[hit_src[1:0]];
	else                  vec = pio_vec[hit_src[0]];

wire ack = inta_stb & int_chip;
assign ctc_ack = (ack && hit_src < 4)  ? (4'd1 << hit_src[1:0]) : 4'd0;
assign pio_ack = (ack && hit_src >= 8) ? (2'd1 << hit_src[0])   : 2'd0;

// RETI is recognised on the bus: ED 4D as the two M1 cycles of one instruction
typedef enum logic [1:0] {OP, AFTER_CB, AFTER_ED, AFTER_XY} op_state_t;
op_state_t  op;
logic       m1_d;
logic [7:0] m1_byte;
wire        m1_fetch = ~nM1 & ~nMREQ;
wire        m1_end   = m1_d & ~m1_fetch;
wire        reti     = m1_end & (op == AFTER_ED) & (m1_byte == 8'h4D);

always_ff @(posedge clk) begin
	m1_d <= m1_fetch;
	if (m1_fetch) m1_byte <= cpu_di;
	if (~nreset_i) op <= OP;
	else if (inta | ~nHALT) op <= OP;
	else if (m1_end) begin
		op <= OP;
		if (op == OP || op == AFTER_XY)
			case (m1_byte)
				8'hCB: if (op == OP) op <= AFTER_CB;       // DD CB d op: the last byte is not an M1
				8'hED: op <= AFTER_ED;
				8'hDD, 8'hFD: op <= AFTER_XY;
				default: ;
			endcase
	end
end

logic [3:0] sio_srv;
always_comb
	casez (ius[7:4])
		4'b???1: sio_srv = 4'b0001;
		4'b??10: sio_srv = 4'b0010;
		4'b?100: sio_srv = 4'b0100;
		4'b1000: sio_srv = 4'b1000;
		default: sio_srv = 4'b0000;
	endcase

always_ff @(posedge clk) begin
	if (~nreset_i) begin
		ius       <= '0;
		vector_oe <= 1'b0;
		rd_data   <= 8'hFF;
	end
	else begin
		if (reti & any_srv) ius[srv_src] <= 1'b0;
		if (sio_reti)       ius[7:4]     <= ius[7:4] & ~sio_srv;
		// A channel reset also ends that channel's service
		if (sio_reset[0]) ius[5:4] <= 2'b00;
		if (sio_reset[1]) ius[7:6] <= 2'b00;

		if (ack) begin
			ius[hit_src] <= 1'b1;
			rd_data      <= vec;
			vector_oe    <= 1'b1;
		end
		else if (~inta) vector_oe <= 1'b0;

		if (rd_stb)
			rd_data <= sel_ctc ? ctc_do : sel_sio ? sio_do : sel_pio ? pio_do : A[7:0] == 8'hF0 ? wdtmr : sys_do;
	end
end

assign cpu_di = (vector_oe | (io & onchip)) ? rd_data : DI;

endmodule
