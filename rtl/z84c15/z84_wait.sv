// Z84C15 wait-state generator (PS0182 p. 318-320).
//
// Drives the WAIT_n input of T80pa, which samples it on cen_n in T2 and adds one T-state per low sample. Order inside
// one bus cycle: programmed waits, then the external nWAIT, then the RETI extension, which depends on the fetched byte.
//
// Cycle      Programmed waits
// M1         WCR[3:2] inside the MWBR range, plus WCR[4]
// memory     WCR[3:2] inside the MWBR range
// I/O        0/2/4/6 by WCR[1:0], none for the on-chip ports
// INTA       0/2/4/6 by WCR[7:6] before IORQ, plus WCR[5] after it
// M1 after ED: byte 4D 0/0/2/4 by WCR[7:6], any other byte 1 when WCR[7] is set
//
// From power-on WCR acts as FF for 15 M1 cycles, or until it is written.

module z84_wait
(
	input  logic        clk,
	input  logic        cen_n,
	input  logic        nPOR,
	input  logic        nRESET,

	input  logic        nM1,
	input  logic        nMREQ,
	input  logic        nIORQ,      // of the CPU, before the INTA delay
	input  logic        nRFSH,
	input  logic [15:0] A,
	input  logic  [7:0] DI,
	input  logic        onchip,     // A[7:0] is an on-chip port

	input  logic  [7:0] wcr,
	input  logic  [7:0] mwbr,
	input  logic        wcr_wr,     // one clock: WCR is being written

	input  logic        nWAIT,      // external
	output logic        cpu_wait_n,
	output logic        inta_hold,  // keep the external IORQ high in the daisy-chain part of INTA
	output logic        ext_phase,  // the external nWAIT is being looked at
	output logic        window      // power-on window: WCR reads FF
);

logic [3:0] m1_left;
logic [7:0] w;
assign window = |m1_left;
assign w      = window ? 8'hFF : wcr;

wire mem  = ~nMREQ & nRFSH;
wire m1   = mem & ~nM1;
wire inta = ~nIORQ & ~nM1;
wire io   = ~nIORQ & nM1;

wire       in_range = (A[15:12] <= mwbr[7:4]) && (A[15:12] >= mwbr[3:0]);
wire [1:0] mem_w    = in_range ? w[3:2] : 2'd0;
wire [2:0] chain_w  = {w[7:6], 1'b0};

logic [2:0] prog;
always_comb begin
	if (mem)       prog = {1'b0, mem_w} + {2'b0, m1 & w[4]};
	else if (inta) prog = chain_w + {2'b0, w[5]};
	else if (io)   prog = onchip ? 3'd0 : {w[1:0], 1'b0};
	else           prog = 3'd0;
end

logic after_ed;
logic [2:0] tail;
always_comb begin
	tail = 3'd0;
	if (m1 & after_ed) begin
		if (DI == 8'h4D) tail = w[7] ? (w[6] ? 3'd4 : 3'd2) : 3'd0;
		else             tail = {2'b0, w[7]};
	end
end

logic       io_t1;     // an I/O cycle has passed the clock edge of its first T-state
logic       done;      // the cycle has left T2
logic       ext_ok;    // the external wait is over
logic [2:0] cnt;       // programmed waits given
logic [2:0] tcnt;      // extension waits given

wire sample    = cen_n & ~done & (mem | inta | (io & io_t1));
wire prog_wait = cnt < prog;
assign ext_phase  = ~prog_wait & ~ext_ok & ~done & (mem | inta | (io & io_t1));
wire tail_wait = tcnt < tail;

assign cpu_wait_n = ~(prog_wait | (~ext_ok & ~nWAIT) | tail_wait);
assign inta_hold  = inta & (cnt < chain_w);

always_ff @(posedge clk) begin
	if (~nRESET | ~nPOR) begin
		{io_t1, done, ext_ok, cnt, tcnt, after_ed} <= '0;
	end
	else begin
		if (~(mem | inta | io)) begin
			{io_t1, done, ext_ok, cnt, tcnt} <= '0;
		end
		else if (cen_n) begin
			if (io) io_t1 <= 1'b1;
			if (sample) begin
				if (prog_wait) cnt <= cnt + 1'd1;
				else if (ext_ok | nWAIT) begin
					ext_ok <= 1'b1;
					if (tail_wait) tcnt <= tcnt + 1'd1;
					else begin
						done <= 1'b1;
						if (m1) after_ed <= ~after_ed & (DI == 8'hED) & (|w[7:6]) & (m1_left != 1);
					end
				end
			end
		end
	end

	if (~nPOR) m1_left <= 4'd15;
	else if (wcr_wr) begin
		m1_left  <= '0;
		after_ed <= 1'b0;
	end
	else if (nRESET & sample & cpu_wait_n & m1 & window) m1_left <= m1_left - 1'd1;
end

endmodule
