// The battery of the DS12887A: its 128 bytes in the first sector of an image file.
//
// A mounted file is read at once; `busy` holds the machine until that is done, so that the BIOS finds its settings. A
// changed byte is written back a second after the last change. Bytes 128-135 are a signature: a file without it (an
// empty one) is not loaded, only written.

module cmos_file #(
	parameter CLK_HZ = 84000000
)(
	input  logic        clk,

	input  logic        img_mounted, img_readonly,
	input  logic [63:0] img_size,
	output logic        sd_rd, sd_wr,
	input  logic        sd_ack,
	input  logic [13:0] sd_buff_addr,
	input  logic  [7:0] sd_buff_dout,
	output logic  [7:0] sd_buff_din,
	input  logic        sd_buff_wr,

	output logic  [6:0] nv_addr,
	output logic        nv_we,
	output logic  [7:0] nv_din,
	input  logic  [7:0] nv_dout,        // two clocks after nv_addr
	input  logic        nv_dirty,
	output logic        nv_saved,

	output logic        busy
);

localparam logic [63:0] MAGIC = "SPRTCMOS";
function automatic logic [7:0] magic(input logic [2:0] n);
	magic = MAGIC[63 - 8 * n -: 8];
endfunction

typedef enum logic [2:0] {IDLE, READ, READING, LOAD, COPY, WRITE, WRITING} state_t;
state_t             state = IDLE;
logic               present = 0, writable = 0, ack_q = 0, good = 0;
logic         [7:0] n = 0;
logic         [1:0] w = 0;
logic [$clog2(CLK_HZ + 1)-1:0] quiet = 0;
logic [$clog2(2 * CLK_HZ + 1)-1:0] limit = 0;

(* ramstyle = "no_rw_check, MLAB" *) logic [7:0] buffer[0:127];
logic [7:0] buf_q;
wire  [6:0] buf_a = state == LOAD ? n[6:0] : sd_buff_addr[6:0];
wire        host_we = sd_ack & sd_buff_wr & state == READING;
wire        copy_we = state == COPY & w == 2'd3;
always_ff @(posedge clk) begin
	if (host_we & sd_buff_addr[13:7] == 0) buffer[sd_buff_addr[6:0]] <= sd_buff_dout;
	else if (copy_we)                      buffer[n[6:0]] <= nv_dout;
	buf_q <= buffer[buf_a];
end
always_ff @(posedge clk)
	sd_buff_din <= sd_buff_addr[8:7] == 0 ? buffer[sd_buff_addr[6:0]] : sd_buff_addr[8:3] == 6'h10 ? magic(sd_buff_addr[2:0]) : 8'h00;

assign nv_addr = n[6:0];
assign nv_din  = buf_q;
assign nv_we   = state == LOAD & w == 2'd3 & good;
assign busy    = limit != 0;

always_ff @(posedge clk) begin
	ack_q    <= sd_ack;
	nv_saved <= 1'b0;
	if (limit != 0) limit <= limit - 1'd1;
	quiet <= ~nv_dirty | state != IDLE ? '0 : quiet + 1'd1;
	w <= state == LOAD | state == COPY ? w + 2'd1 : 2'd0;
	case (state)
		IDLE: begin
			n <= '0;
			if (nv_dirty & present & writable & quiet >= CLK_HZ - 1) begin
				state    <= COPY;
				nv_saved <= 1'b1;               // a change from here on is a new one
			end
		end
		READ: begin
			sd_rd <= 1'b1;
			good  <= 1'b1;
			if (sd_ack) {state, sd_rd} <= {READING, 1'b0};
		end
		READING: begin
			if (sd_buff_wr & sd_buff_addr[13:3] == 11'h10 & sd_buff_dout != magic(sd_buff_addr[2:0])) good <= 1'b0;
			if (ack_q & ~sd_ack) state <= LOAD;
		end
		LOAD: if (w == 2'd3) begin
			n <= n + 8'd1;
			if (n == 8'd127) {state, limit} <= {IDLE, {$bits(limit){1'b0}}};
		end
		COPY: if (w == 2'd3) begin
			n <= n + 8'd1;
			if (n == 8'd127) state <= WRITE;
		end
		WRITE: begin
			sd_wr <= 1'b1;
			if (sd_ack) {state, sd_wr} <= {WRITING, 1'b0};
		end
		default: if (ack_q & ~sd_ack) state <= IDLE;
	endcase
	if (img_mounted) begin
		present  <= img_size >= 512;
		writable <= ~img_readonly;
		sd_wr    <= 1'b0;
		sd_rd    <= 1'b0;
		if (img_size >= 512) begin
			state <= READ;
			limit <= ($bits(limit))'(2 * CLK_HZ);
		end else state <= IDLE;
	end
end

initial {sd_rd, sd_wr, nv_saved} = '0;

endmodule
