// The two floppy drives: a disk image as a turning track of MFM bytes.
//
// The image holds sector data only, so the track around it is made up here: gaps, address marks, ID fields and CRCs of
// the format that belongs to the size of the file.
//   1474560 bytes      80 x 2 x 18 x 512, 500 kbit/s, 12500 byte cells a turn
//    737280 bytes      80 x 2 x  9 x 512, 250 kbit/s,  6250 byte cells a turn
//   any other size up to 86 cylinders: TR-DOS, 80 x 2 x 16 x 256, 250 kbit/s, sectors in the order 1 9 2 10 ..., H = 0;
//                      a file cut short reads as zeros past its end
//
// Both sides of the cylinder under the head are held in block RAM. If a command needs data that is not there yet, the
// disk waits (the turn stops), so a slow host never shows as a lost byte or a missed sector.
//
// Host side: two slots of hps_io, 512-byte blocks, a whole side in one request, written sectors go back at once.
// Set WIDE to the value hps_io has.

module fdd_image #(
	parameter HALF_CELL = 1344,         // clocks in 16 us, a byte cell at 500 kbit/s
	parameter WIDE = 0
)(
	input  logic        clk,

	// host
	input  logic  [1:0] img_mounted,
	input  logic        img_readonly,
	input  logic [63:0] img_size,
	output logic [31:0] sd_lba,         // for both slots
	output logic  [5:0] sd_blk_cnt,
	output logic  [1:0] sd_rd, sd_wr,
	input  logic  [1:0] sd_ack,
	input  logic [13-WIDE:0] sd_buff_addr,
	input  logic [8*WIDE+7:0] sd_buff_dout,
	output logic [8*WIDE+7:0] sd_buff_din,
	input  logic        sd_buff_wr,

	// drive connector, active high
	input  logic        motor,          // motor on and a drive selected
	input  logic        drive,
	input  logic        side,
	input  logic        step, dirc,
	output logic        tr00, ip, wprt,

	// controller
	input  logic        hd,             // data separator and write clock: 0 = 250, 1 = 500 kbit/s
	input  logic        need, stepping,
	output logic        cell_end,
	output logic  [7:0] raw,
	output logic        mark_id, mark_data,
	output logic  [4:0] geo_spt,
	output logic  [1:0] geo_n,
	output logic  [6:0] geo_cyl,
	output logic        geo_ok,
	input  logic        we, w_done,
	input  logic  [4:0] w_sec,
	input  logic  [8:0] w_ofs,
	input  logic  [7:0] w_byte
);

function automatic [15:0] crc16(input [15:0] c, input [7:0] d);
	integer i;
	begin
		crc16 = c ^ {d, 8'h00};
		for (i = 0; i < 8; i = i + 1) crc16 = crc16[15] ? {crc16[14:0], 1'b0} ^ 16'h1021 : {crc16[14:0], 1'b0};
	end
endfunction

localparam [1:0] G_NONE = 2'd0, G_TRD = 2'd1, G_DD = 2'd2, G_HD = 2'd3;

// ---- media
logic  [1:0] geo  [0:1];
logic        ro   [0:1];
logic [12:0] size [0:1];                // in 256-byte units, up to 5760
logic  [6:0] cyl  [0:1];
logic  [1:0] mnt_q;
logic  [1:0] swap;                      // one clock: another disk in the drive

integer k;
always @(posedge clk) begin
	mnt_q <= img_mounted;
	swap  <= mnt_q & ~img_mounted;
	for (k = 0; k < 2; k = k + 1) if (img_mounted[k]) begin
		ro[k]   <= img_readonly;
		size[k] <= img_size[20:8] + {12'd0, |img_size[7:0]};
		if (img_size == 64'd1474560)      geo[k] <= G_HD;
		else if (img_size == 64'd737280)  geo[k] <= G_DD;
		else if (img_size != 64'd0 & img_size <= 64'd704512) geo[k] <= G_TRD;
		else geo[k] <= G_NONE;
	end
	if (step & motor) begin
		if (dirc) begin
			if (cyl[drive] != 7'd86) cyl[drive] <= cyl[drive] + 7'd1;
		end else if (cyl[drive] != 7'd0) cyl[drive] <= cyl[drive] - 7'd1;
	end
end
initial begin
	{geo[0], geo[1], ro[0], ro[1], size[0], size[1], cyl[0], cyl[1], mnt_q, swap} = '0;
end

wire [1:0] g       = geo[drive];
wire       disk    = motor & g != G_NONE;
wire       is_trd  = g == G_TRD;
wire       is_hd   = g == G_HD;
wire       on_disk = disk & (cyl[drive] < 7'd80 | is_trd);
wire       match   = on_disk & hd == is_hd;

assign tr00    = motor & cyl[drive] == 7'd0;
assign wprt    = disk & ro[drive];
assign geo_cyl = cyl[drive];
assign geo_spt = is_hd ? 5'd18 : is_trd ? 5'd16 : 5'd9;
assign geo_n   = is_trd ? 2'd1 : 2'd2;
assign geo_ok  = match;

// ---- the turn
logic [13:0] pos;                       // 0 to 12499, half cells of 250 kbit/s
logic [11:0] div;
logic        have;                      // the data of this side is in the RAM
wire         run  = ~(need & on_disk & ~have);
wire         half = run & div == HALF_CELL - 1;
wire         wrap = pos == 14'd12499;

always @(posedge clk) begin
	if (run) div <= half ? 12'd0 : div + 12'd1;
	if (half) pos <= wrap ? 14'd0 : pos + 14'd1;
	ip <= disk & pos < 14'd250;         // 4 ms
end
initial begin
	pos = 14'd0;
	div = 12'd0;
end

// ---- the track. `o` counts the cells of a sector from its first sync byte; `pre` is the part before sector 1
logic        pre, tail;
logic  [7:0] pcnt;
logic  [9:0] o;
logic  [4:0] slot;
logic [13:0] lpos;                      // cells done since the index
logic [15:0] crc;
logic  [1:0] lgeo;
logic  [7:0] ram_q;
wire  [13:0] ltarget = is_hd ? pos : {1'b0, pos[13:1]};
wire         behind  = lpos != ltarget; // after a change of the format the track is run through quickly
wire         lcell   = half & (is_hd | pos[0]);

wire   [9:0] slot_len = is_trd ? 10'd388 : is_hd ? 10'd682 : 10'd658;
wire   [9:0] d_end    = is_trd ? 10'd316 : 10'd572;        // the first CRC byte of the data
wire   [7:0] pre_len  = is_trd ? 8'd10 : 8'd146;
wire   [7:0] sector   = is_trd ? {4'd0, slot[0], slot[3:1]} + 8'd1 : {3'd0, slot} + 8'd1;
wire         in_data  = ~pre & ~tail & o >= 10'd60 & o < d_end;
wire   [9:0] d_ofs    = o - 10'd60;

logic  [7:0] b;                         // the byte of the cell the head is on
always_comb begin
	b = 8'h4E;
	if (tail) b = 8'h4E;
	else if (pre) begin
		if (~is_trd) begin
			if (pcnt >= 8'd80 & pcnt < 8'd92) b = 8'h00;
			else if (pcnt >= 8'd92 & pcnt < 8'd95) b = 8'hC2;
			else if (pcnt == 8'd95) b = 8'hFC;
		end
	end
	else if (o < 10'd12) b = 8'h00;
	else if (o < 10'd15) b = 8'hA1;
	else if (o < 10'd22) case (o[2:0])
		3'd7:    b = 8'hFE;
		3'd0:    b = {1'b0, cyl[drive]};
		3'd1:    b = {7'd0, side & ~is_trd};
		3'd2:    b = sector;
		3'd3:    b = {6'd0, geo_n};
		3'd4:    b = crc[15:8];
		default: b = crc[7:0];
	endcase
	else if (o < 10'd44) b = 8'h4E;
	else if (o < 10'd56) b = 8'h00;
	else if (o < 10'd59) b = 8'hA1;
	else if (o == 10'd59) b = 8'hFB;
	else if (o < d_end) b = ram_q;
	else if (o == d_end) b = crc[15:8];
	else if (o == d_end + 10'd1) b = crc[7:0];
end

wire crc_run = (o >= 10'd12 & o < 10'd20) | (o >= 10'd56 & o < d_end);
wire advance = lgeo == g & behind;

always @(posedge clk) begin
	cell_end  <= half & (hd | pos[0]);
	raw       <= match ? b : {pos[5:0], 2'b01} ^ {pos[13:6]};   // no lock: noise
	mark_id   <= match & ~behind & lcell & ~pre & ~tail & o == 10'd15;
	mark_data <= match & ~behind & lcell & ~pre & ~tail & o == 10'd59;

	lgeo <= g;
	if (lgeo != g | (half & wrap)) begin
		lpos <= 14'd0;
		pre  <= 1'b1;
		tail <= 1'b0;
		pcnt <= 8'd0;
		o    <= 10'd0;
		slot <= 5'd0;
	end else if (advance) begin
		lpos <= lpos + 14'd1;
		if (pre) begin
			pcnt <= pcnt + 8'd1;
			if (pcnt == pre_len - 8'd1) pre <= 1'b0;
		end else if (~tail) begin
			if (o == slot_len - 10'd1) begin
				o    <= 10'd0;
				slot <= slot + 5'd1;
				if (slot == geo_spt - 5'd1) tail <= 1'b1;
			end else o <= o + 10'd1;
			if (o == 10'd11 | o == 10'd55) crc <= 16'hFFFF;
			else if (crc_run) crc <= crc16(crc, b);
		end
	end
end
initial begin
	{lpos, pcnt, o, slot, lgeo, tail, cell_end, mark_id, mark_data} = '0;
	pre = 1'b1;
end

// ---- the cylinder in block RAM: 36 blocks of 512 bytes, side 1 from block 18
function automatic [5:0] block_of(input s, input [4:0] sec, input trd);
	block_of = (s ? 6'd18 : 6'd0) + (trd ? {2'd0, sec[4:1]} : {1'b0, sec});
endfunction

wire  [4:0] rsec  = sector[4:0] - 5'd1;
wire [14:0] raddr = {block_of(side, rsec, is_trd), is_trd ? rsec[0] : d_ofs[8], d_ofs[7:0]};
logic [14:0] baddr;
logic        bwe;
logic  [7:0] bdata;
always @(posedge clk) begin
	bwe   <= we & have & ~ro[drive];
	bdata <= w_byte;
	baddr <= we ? {block_of(side, w_sec, is_trd), is_trd ? w_sec[0] : w_ofs[8], w_ofs[7:0]} : raddr;
end

logic  [5:0] xblk;                      // first block of the transfer
logic        xrd;                       // the transfer fills the RAM
logic        xdrv;
logic [12:0] xpos;                      // its place in the file, in 256-byte units
wire         ack   = sd_ack[xdrv];
wire  [13:0] haddr = 14'(WIDE ? {sd_buff_addr, 1'b0} : {1'b0, sd_buff_addr});
wire  [14:0] aaddr = {xblk + {1'b0, haddr[13:9]}, haddr[8:0]};
wire         past  = {1'b0, xpos} + {8'd0, haddr[13:8]} >= {1'b0, size[xdrv]};
wire         awr   = sd_buff_wr & ack & xrd;

generate
	if (WIDE) begin : g_wide
		wire [7:0] q0, q1, r0, r1;
		logic      lane;
		always @(posedge clk) lane <= baddr[0];
		fdd_ram r_lo(.clk, .a_addr(aaddr[14:1]), .a_d(past ? 8'd0 : sd_buff_dout[7:0]), .a_we(awr), .a_q(q0),
			.b_addr(baddr[14:1]), .b_d(bdata), .b_we(bwe & ~baddr[0]), .b_q(r0));
		fdd_ram r_hi(.clk, .a_addr(aaddr[14:1]), .a_d(past ? 8'd0 : sd_buff_dout[8*WIDE+7:8*WIDE]), .a_we(awr), .a_q(q1),
			.b_addr(baddr[14:1]), .b_d(bdata), .b_we(bwe & baddr[0]), .b_q(r1));
		assign sd_buff_din = {q1, q0};
		assign ram_q = lane ? r1 : r0;
	end else begin : g_byte
		fdd_ram #(15, 18432) r(.clk, .a_addr(aaddr), .a_d(past ? 8'd0 : sd_buff_dout[7:0]), .a_we(awr), .a_q(sd_buff_din),
			.b_addr(baddr), .b_d(bdata), .b_we(bwe), .b_q(ram_q));
	end
endgenerate

// ---- host transfers
logic  [6:0] tcyl;                      // what the RAM holds
logic        tdrv;
logic  [1:0] valid;
logic [35:0] dirty;
logic        dirty_any;
logic  [5:0] dblk;
logic  [2:0] xst;
logic        xside, xvoid;
logic  [5:0] mblk;                      // block of the last written byte

assign have = valid[side] & tdrv == drive & tcyl == cyl[drive];

localparam [2:0] X_IDLE = 3'd0, X_PICK = 3'd1, X_LBA = 3'd2, X_REQ = 3'd3, X_ACK = 3'd4;

always_comb begin
	dblk = 6'd0;
	for (int i = 35; i >= 0; i = i - 1) if (dirty[i]) dblk = i[5:0];
end

// the first block of a side: track number * blocks of a side
wire  [1:0] tg     = geo[xdrv];
wire  [7:0] track  = {tcyl, xside};
wire [11:0] tr8    = {1'b0, track, 3'd0};
wire [11:0] tr9    = tr8 + {4'd0, track};
wire [11:0] tbase  = tg == G_TRD ? tr8 : tg == G_DD ? tr9 : {tr9[10:0], 1'b0};

always @(posedge clk) begin
	dirty_any <= |dirty;
	if (we & have) mblk <= block_of(side, w_sec, is_trd);

	case (xst)
		X_IDLE: begin
			xvoid <= 1'b0;
			if (dirty_any) begin
				xdrv <= tdrv;
				xst  <= X_PICK;
			end else if (on_disk & ~stepping) begin
				xdrv  <= drive;
				xrd   <= 1'b1;
				xside <= valid[side] ? ~side : side;
				if (tdrv != drive | tcyl != cyl[drive]) begin
					// a write of this clock goes out first
					if (~(|dirty) & ~w_done & ~we) begin
						tdrv  <= drive;
						tcyl  <= cyl[drive];
						valid <= 2'b00;
					end
				end else if (valid != 2'b11) xst <= X_LBA;
			end
		end
		X_PICK: begin
			xrd   <= 1'b0;
			xblk  <= dblk;
			xside <= dblk >= 6'd18;
			xst   <= dirty_any ? X_LBA : X_IDLE;
			dirty[dblk] <= 1'b0;
		end
		X_LBA: begin
			if (xrd) begin
				xblk       <= xside ? 6'd18 : 6'd0;
				sd_lba     <= {20'd0, tbase};
				sd_blk_cnt <= tg == G_TRD ? 6'd7 : tg == G_DD ? 6'd8 : 6'd17;
				xpos       <= {tbase, 1'b0};
			end else begin
				sd_lba     <= {20'd0, tbase} + {26'd0, xblk - (xside ? 6'd18 : 6'd0)};
				sd_blk_cnt <= 6'd0;
			end
			xst <= X_REQ;
		end
		X_REQ: begin
			if (xrd) sd_rd[xdrv] <= 1'b1; else sd_wr[xdrv] <= 1'b1;
			if (ack) begin
				{sd_rd, sd_wr} <= 4'd0;
				xst <= X_ACK;
			end
		end
		X_ACK: if (~ack) begin
			if (xrd & ~xvoid) valid[xside] <= 1'b1;
			xst <= X_IDLE;
		end
		default: xst <= X_IDLE;
	endcase

	if (w_done & have & ~ro[drive]) begin
		dirty[mblk] <= 1'b1;
		dirty_any   <= 1'b1;
	end

	if (swap[tdrv]) begin
		valid <= 2'b00;
		dirty <= 36'd0;
		dirty_any <= 1'b0;
		xvoid <= 1'b1;
		// a block of the old disk that still waits for the host must not get into the new file
		if (~xrd & ~ack & xst != X_ACK) begin
			sd_wr <= 2'b00;
			xst   <= X_IDLE;
		end
	end
end
initial begin
	{sd_rd, sd_wr, tcyl, tdrv, valid, dirty, dirty_any, xst, xvoid, xrd, xdrv, mblk} = '0;
end

endmodule

module fdd_ram #(parameter AW = 14, parameter DEPTH = 9216)
(
	input  logic          clk,
	input  logic [AW-1:0] a_addr, b_addr,
	input  logic    [7:0] a_d, b_d,
	input  logic          a_we, b_we,
	output logic    [7:0] a_q, b_q
);
(* ramstyle = "no_rw_check" *) logic [7:0] mem [0:DEPTH-1];
always @(posedge clk) begin
	if (a_we) mem[a_addr] <= a_d;
	a_q <= mem[a_addr];
end
always @(posedge clk) begin
	if (b_we) mem[b_addr] <= b_d;
	b_q <= mem[b_addr];
end
endmodule
