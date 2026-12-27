// RAM of the General Sound in the DDR3: a read cache of 256 lines of 8 bytes, direct mapped, and one posted write.
// A write goes to the DDR3 and into its line, if the cache has it: the firmware changes the sign of all samples in place.
// The DDR3 region is 2 MB from 30000000h.

module gs_mem
(
	input  logic        clk,

	input  logic [20:0] a,
	input  logic  [7:0] d,
	input  logic        rd, wr,         // held until ack
	output logic        ack = 0,        // one clock, with q
	output logic  [7:0] q,

	input  logic        DDRAM_BUSY,
	output logic  [7:0] DDRAM_BURSTCNT,
	output logic [28:0] DDRAM_ADDR,
	input  logic [63:0] DDRAM_DOUT,
	input  logic        DDRAM_DOUT_READY,
	output logic        DDRAM_RD = 0,
	output logic [63:0] DDRAM_DIN,
	output logic  [7:0] DDRAM_BE,
	output logic        DDRAM_WE = 0
);

(* ramstyle = "M10K, no_rw_check" *) logic [7:0][7:0] line[0:255];
(* ramstyle = "M10K, no_rw_check" *) logic [10:0] tag[0:255];      // valid, A20-A11
initial for (int i = 0; i < 256; i++) tag[i] = '0;

typedef enum logic [1:0] {IDLE, LOOK, STORE, WAIT_D} state_t;
state_t      state = IDLE;
logic [20:0] r;
logic [63:0] line_q;
logic [10:0] tag_q;
logic  [7:0] r_d;
wire         hit   = tag_q == {1'b1, r[20:11]};
wire         fill  = state == WAIT_D & DDRAM_DOUT_READY;
wire         store = state == STORE & hit;
wire   [7:0] idx   = state == IDLE ? a[10:3] : r[10:3];
logic  [7:0] be;
logic [63:0] line_d;
assign be     = fill ? 8'hFF : store ? 8'd1 << r[2:0] : 8'd0;
assign line_d = fill ? DDRAM_DOUT : {8{r_d}};
always @(posedge clk) begin                         // not always_ff: the array has initial contents
	if (fill) tag[idx] <= {1'b1, r[20:11]};
	tag_q <= tag[idx];
end
always_ff @(posedge clk) begin
	for (int i = 0; i < 8; i++) if (be[i]) line[idx][i] <= line_d[i * 8 +: 8];
	line_q <= line[idx];
end

assign DDRAM_BURSTCNT = 8'd1;
always_ff @(posedge clk) begin
	ack <= 1'b0;
	if (~DDRAM_BUSY) {DDRAM_RD, DDRAM_WE} <= '0;
	case (state)
		IDLE:                                              // line_q and tag_q are of this address in LOOK
			if (~ack & ~DDRAM_WE) begin
				r   <= a;
				r_d <= d;
				if (wr) begin
					DDRAM_WE   <= 1'b1;
					DDRAM_ADDR <= {4'b0011, 7'd0, a[20:3]};
					DDRAM_DIN  <= {8{d}};
					DDRAM_BE   <= 8'd1 << a[2:0];
					state      <= STORE;
				end else if (rd) state <= LOOK;
			end
		LOOK:
			if (hit) begin
				q     <= line_q[{r[2:0], 3'b000} +: 8];
				ack   <= rd;
				state <= IDLE;
			end else begin
				DDRAM_RD   <= 1'b1;
				DDRAM_ADDR <= {4'b0011, 7'd0, r[20:3]};
				DDRAM_BE   <= '1;
				state      <= WAIT_D;
			end
		STORE: begin
			ack   <= wr;
			state <= IDLE;
		end
		WAIT_D:
			if (DDRAM_DOUT_READY) begin
				q     <= DDRAM_DOUT[{r[2:0], 3'b000} +: 8];
				ack   <= rd;
				state <= IDLE;
			end
		default: state <= IDLE;
	endcase
end

endmodule
