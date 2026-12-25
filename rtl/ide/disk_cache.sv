// Read cache between the IDE controller and hps_io: four blocks of 16 sectors (8 KB), shared by the four image slots.
//
// The HPS answers a request after milliseconds. A real drive has the next sectors in its buffer, and programs count on
// that: Don't Blink reads its music in the frame interrupt, and the sound buffer of the Blaster lasts for 2.9 ms.
//
// To the controller this module looks like hps_io (c_*). A read is served from the cache, sector by sector; a missing
// block is fetched whole. When a program reads a block in order, the next block is fetched before it is asked for.
// A write goes straight through and drops the blocks it touches. A changed image drops all blocks of its slot.
// The least recently used block makes room.

module disk_cache
(
	input  logic        clk,

	input  logic [31:0] c_lba,
	input  logic  [5:0] c_blk_cnt,      // sectors - 1, five sectors at most
	input  logic  [3:0] c_rd, c_wr,
	output logic  [3:0] c_ack,
	output logic [13:0] c_buff_addr,
	output logic  [7:0] c_buff_dout,
	output logic        c_buff_wr,

	input  logic  [3:0] img_mounted,
	input  logic [63:0] img_size,

	output logic [31:0] sd_lba,         // data to write go from the controller to hps_io directly
	output logic  [5:0] sd_blk_cnt,
	output logic  [3:0] sd_rd, sd_wr,
	input  logic  [3:0] sd_ack,
	input  logic [13:0] sd_buff_addr,
	input  logic  [7:0] sd_buff_dout,
	input  logic        sd_buff_wr
);

function automatic logic [1:0] enc(input logic [3:0] v);
	enc = v[0] ? 2'd0 : v[1] ? 2'd1 : v[2] ? 2'd2 : {2{v[3]}};
endfunction

logic [31:0] blocks[4];                 // sectors in the image
initial for (int i = 0; i < 4; i++) blocks[i] = '0;

// ---- the blocks
logic  [3:0] valid = '0;
logic  [1:0] slot[4], age[4];
logic [27:0] tag[4];
logic  [4:0] nxt[4];                    // the sector that would go on in order
logic  [3:0] ahead = '0;                // fetched before it was asked for
initial for (int i = 0; i < 4; i++) begin slot[i] = '0; age[i] = 2'(i); tag[i] = '0; nxt[i] = '1; end

logic  [1:0] victim;
always_comb begin
	victim = '0;
	for (int i = 0; i < 4; i++) if (age[i] == 2'd3) victim = 2'(i);
	for (int i = 3; i >= 0; i--) if (~valid[i]) victim = 2'(i);
end

// ---- the request of the controller
typedef enum logic [3:0] {S_IDLE, S_LOOK, S_HIT, S_COPY, S_NEXT, S_END, S_WR, S_WR2, S_WRITE} st_t;
st_t         st = S_IDLE;
logic  [1:0] r_slot = '0, b = '0;
logic [31:0] r_lba = '0;
logic [27:0] r_last = '0;                // the block of the last sector
logic  [5:0] left = '0;
logic  [4:0] k = '0;                    // sector of the request
logic  [8:0] pos = '0;
logic  [3:0] ack = '0, hit = '0;
logic        gone = 1'b0;               // the image was changed meanwhile
logic        seen = 1'b0, look_ok = 1'b0;
logic  [1:0] tail = '0;

// ---- the fetch
typedef enum logic [1:0] {F_IDLE, F_CALC, F_REQ, F_DATA} fst_t;
fst_t        fst = F_IDLE;
logic  [1:0] f_bank = '0, f_slot = '0;
logic [27:0] f_tag = '0;
logic [31:0] f_rem = '0;
logic        f_bad = 1'b0;
logic  [3:0] f_rd = '0;
logic        pf = 1'b0, pf_look = 1'b0, pf_in = 1'b0;      // the next block, wanted
logic  [1:0] pf_slot = '0;
logic [27:0] pf_tag = '0;
wire         f_free  = fst == F_IDLE & ~|sd_ack;
wire         miss_go = st == S_HIT & ~|hit & look_ok & f_free & ~gone & (|ack | c_rd[r_slot]);
wire         pf_go   = pf & pf_look & ~pf_in & f_free & (st == S_IDLE | st == S_COPY & victim != b | st == S_END);
wire  [27:0] tag_1   = r_lba[31:4] + 28'd1;

wire         writing = st == S_WRITE;
assign sd_rd      = f_rd;
assign sd_wr      = writing ? c_wr : 4'd0;
assign sd_lba     = writing ? c_lba : {f_tag, 4'd0};
assign sd_blk_cnt = writing ? c_blk_cnt : |f_rem[31:4] ? 6'd15 : {2'd0, f_rem[3:0] - 4'd1};

// ---- 32 KB: hps_io writes, the controller reads
(* ramstyle = "M10K, no_rw_check" *) logic [7:0] mem[0:32767];
logic        cv = 1'b0;
logic [13:0] ca = '0;
always_ff @(posedge clk) begin
	if (fst == F_DATA & sd_buff_wr & sd_ack[f_slot]) mem[{f_bank, sd_buff_addr[12:0]}] <= sd_buff_dout;
	c_buff_dout <= mem[{b, r_lba[3:0], pos}];
end
assign c_ack       = writing ? sd_ack : ack;
assign c_buff_addr = writing ? sd_buff_addr : ca;
assign c_buff_wr   = cv;

always_ff @(posedge clk) begin
	cv <= st == S_COPY;
	ca <= {k, pos};
	for (int i = 0; i < 4; i++) hit[i] <= valid[i] & slot[i] == r_slot & tag[i] == r_lba[31:4];
	pf_in <= 1'b0;
	for (int i = 0; i < 4; i++) if (valid[i] & slot[i] == pf_slot & tag[i] == pf_tag) pf_in <= 1'b1;
	pf_look <= pf & fst == F_IDLE;      // compared while nothing was on its way
	if (pf & pf_look & pf_in) pf <= 1'b0;

	// ---- fetch a block
	case (fst)
		F_IDLE:
			if (miss_go | pf_go) begin
				f_bank         <= victim;
				f_slot         <= miss_go ? r_slot : pf_slot;
				f_tag          <= miss_go ? r_lba[31:4] : pf_tag;
				f_bad          <= 1'b0;
				valid[victim]  <= 1'b0;
				slot[victim]   <= miss_go ? r_slot : pf_slot;
				tag[victim]    <= miss_go ? r_lba[31:4] : pf_tag;
				nxt[victim]    <= miss_go ? 5'h1F : 5'd0;
				ahead[victim]  <= ~miss_go;
				if (pf_go) pf  <= 1'b0;
				for (int i = 0; i < 4; i++) if (age[i] < age[victim]) age[i] <= age[i] + 2'd1;
				age[victim]    <= 2'd0;
				fst            <= F_CALC;
			end
		F_CALC: begin
			f_rem <= blocks[f_slot] - {f_tag, 4'd0};
			fst   <= F_REQ;
			f_rd[f_slot] <= 1'b1;
		end
		F_REQ:
			if (sd_ack[f_slot]) begin
				f_rd <= '0;
				fst  <= F_DATA;
			end
		F_DATA:
			if (~sd_ack[f_slot]) begin
				if (~f_bad) valid[f_bank] <= 1'b1;
				fst <= F_IDLE;
			end
	endcase

	// ---- serve the controller
	case (st)
		S_IDLE: begin
			k    <= '0;
			gone <= 1'b0;
			seen <= 1'b0;
			r_lba <= c_lba;
			left  <= c_blk_cnt;
			if (|c_rd) begin
				r_slot <= enc(c_rd);
				st     <= S_LOOK;
			end else if (|c_wr) begin
				r_slot <= enc(c_wr);
				st     <= S_WR;
			end
		end
		S_LOOK: begin
			look_ok <= fst == F_IDLE;
			st      <= S_HIT;
		end
		S_HIT:
			if (~|ack & ~c_rd[r_slot]) st <= S_IDLE;            // taken back
			else if (|hit | (gone & |ack)) begin                // half of the request is out already: finish it with anything
				b           <= enc(hit);
				ack[r_slot] <= 1'b1;
				pos         <= '0;
				st          <= S_COPY;
				if (|hit) begin
					for (int i = 0; i < 4; i++) if (age[i] < age[enc(hit)]) age[i] <= age[i] + 2'd1;
					age[enc(hit)] <= 2'd0;
				end
			end else st <= S_LOOK;
		S_COPY: begin
			pos <= pos + 9'd1;
			if (&pos) st <= S_NEXT;
		end
		S_NEXT: begin
			if (~gone) begin
				nxt[b] <= {1'b0, r_lba[3:0]} + 5'd1;
				if (nxt[b] == {1'b0, r_lba[3:0]} & (ahead[b] | |r_lba[3:2]) & {tag_1, 4'd0} < blocks[r_slot]) begin
					pf      <= 1'b1;
					pf_look <= 1'b0;
					pf_slot <= r_slot;
					pf_tag  <= tag_1;
				end
			end
			r_lba <= r_lba + 32'd1;
			k     <= k + 5'd1;
			left  <= left - 6'd1;
			tail  <= '0;
			st    <= left == 0 ? S_END : S_LOOK;
		end
		S_END: begin
			tail <= tail + 2'd1;
			if (tail == 2'd1) ack <= '0;
			if (&tail) st <= S_IDLE;
		end
		// a write waits for the fetch that is on its way, so that no old sector comes in behind it
		S_WR: begin
			r_last <= 28'((r_lba + {26'd0, left}) >> 4);
			if (~c_wr[r_slot]) st <= S_IDLE;
			else if (f_free) st <= S_WR2;
		end
		S_WR2: begin
			for (int i = 0; i < 4; i++)
				if (slot[i] == r_slot & (tag[i] == r_lba[31:4] | tag[i] == r_last)) valid[i] <= 1'b0;
			st <= S_WRITE;
		end
		S_WRITE:
			if (sd_ack[r_slot]) seen <= 1'b1;
			else if (seen | ~c_wr[r_slot]) st <= S_IDLE;
		default: st <= S_IDLE;
	endcase

	for (int i = 0; i < 4; i++)
		if (img_mounted[i]) begin
			blocks[i] <= |img_size[63:41] ? '1 : img_size[40:9] + 32'(|img_size[8:0]);
			for (int j = 0; j < 4; j++) if (slot[j] == 2'(i)) valid[j] <= 1'b0;
			if (pf_slot == 2'(i)) pf <= 1'b0;
			if (r_slot == 2'(i)) gone <= 1'b1;
			if (f_slot == 2'(i)) begin
				f_bad <= 1'b1;
				if (fst == F_CALC | fst == F_REQ) begin          // not taken yet: take it back
					f_rd <= '0;
					fst  <= F_IDLE;
				end
			end
		end
end

endmodule
