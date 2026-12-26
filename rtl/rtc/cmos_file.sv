// The battery of the DS12887A: its 128 bytes in the first sector of an image file.
//
// A mounted file is read at once; `busy` holds the machine until that is done, so that the BIOS finds its settings.
// Bytes 128-135 are a signature: a file without it (an empty one) is not loaded, only written.
//
// A second after a write of the machine the bytes are compared with those of the file, and only a difference is written
// back. The BIOS writes FFh and then the old value to byte 7Fh before each access, some hundred times a second while a
// program shows the time. So the comparison and the copy need a millisecond without a write, and a write ends them.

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
	input  logic        nv_dirty, nv_write,
	output logic        nv_saved,

	output logic        busy
);

localparam logic [63:0] MAGIC = "SPRTCMOS";
function automatic logic [7:0] magic(input logic [2:0] n);
	magic = MAGIC[63 - 8 * n -: 8];
endfunction

typedef enum logic [3:0] {IDLE, READ, READING, LOAD, COPY, WRITE, WRITING, CHECK} state_t;
state_t             state = IDLE;
logic               present = 0, writable = 0, ack_q = 0, good = 0;
logic               pending = 0;            // a write of the machine that has not been compared yet
logic               stale = 0;              // buffer[] is not what the file has
logic         [7:0] n = 0;
logic         [1:0] w = 0;
logic [$clog2(CLK_HZ + 1)-1:0] quiet = 0;
logic [$clog2(2 * CLK_HZ + 1)-1:0] limit = 0;
logic [$clog2(CLK_HZ / 1000 + 1)-1:0] calm = 0;   // clocks since the last write

(* ramstyle = "no_rw_check, MLAB" *) logic [7:0] buffer[0:127];
logic [7:0] buf_q;
wire  [6:0] buf_a = state == LOAD | state == CHECK ? n[6:0] : sd_buff_addr[6:0];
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
	calm <= nv_write ? '0 : calm == CLK_HZ / 1000 ? calm : calm + 1'd1;
	if (nv_dirty) pending <= 1'b1;
	quiet <= ~pending | state != IDLE ? '0 : quiet == CLK_HZ - 1 ? quiet : quiet + 1'd1;
	w <= state == LOAD | state == CHECK | state == COPY ? w + 2'd1 : 2'd0;
	case (state)
		IDLE: begin
			n <= '0;
			if (pending & present & writable & quiet >= CLK_HZ - 1 & calm == CLK_HZ / 1000 & ~nv_write) begin
				state    <= stale ? COPY : CHECK;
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
			stale <= ~good;
			if (n == 8'd127) {state, limit} <= {IDLE, {$bits(limit){1'b0}}};
		end
		CHECK: if (nv_write) state <= IDLE;
		else if (w == 2'd3) begin
			n <= n + 8'd1;
			if (nv_dout != buf_q) {state, n} <= {COPY, 8'd0};
			else if (n == 8'd127) {state, pending} <= {IDLE, 1'b0};
		end
		COPY: begin
			stale <= 1'b1;
			if (nv_write) state <= IDLE;
			else if (w == 2'd3) begin
				n <= n + 8'd1;
				if (n == 8'd127) {state, pending} <= {WRITE, 1'b0};
			end
		end
		WRITE: begin
			sd_wr <= 1'b1;
			if (sd_ack) {state, sd_wr} <= {WRITING, 1'b0};
		end
		default: if (ack_q & ~sd_ack) {state, stale} <= {IDLE, 1'b0};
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
