// Both ATA channels of the Sprinter: four drives, each a hard disk or an ATAPI CD-ROM, over hps_io image slots.
//
//   slot  0 primary master   1 primary slave   2 secondary master   3 secondary slave
//
// One engine serves all four. A drive raises BSY by itself when its command register is written or a data block is
// through, and queues an event; the engine takes the events one at a time, with the drive's state (ctx) and task file
// in working registers, and writes them back when the drive is ready for its host again. The task file of a busy drive
// is closed to the host, so there is nothing to arbitrate. Every drive has its own 2 KB buffer: four disk sectors
// (READ fetches four at a time, READ / WRITE MULTIPLE goes up to four) or one CD block.
//
// Addresses: LBA28 and CHS; the default geometry is 16 heads, 63 sectors. A CD image is an ISO (2048-byte blocks) or a
// raw one-track dump (2352-byte frames, mode 1 or mode 2 form 1), told by the sync pattern at its start.
// hps_io: WIDE = 0, BLKSZ = 2 (512 bytes). sd_lba, sd_blk_cnt and sd_buff_din are common to the four slots, because
// one request is out at a time.

module ide
	import ide_rom_pkg::*;
(
	input  logic        clk,
	input  logic        reset,          // /RESET of the IDE connectors

	// from max_ctl; a strobe ends in the clock after its address does
	input  logic        ide2,           // XHD2, the primary channel (code 2B); 0 is XHD1, the secondary (2A)
	input  logic        ata_cs1,
	input  logic        ata_cs3,
	input  logic  [2:0] ata_reg,
	input  logic        ata_rd,
	input  logic        ata_wr,
	input  logic [15:0] din,
	output logic [15:0] dout,

	// image slots
	input  logic  [3:0] cd,             // the slot is a CD-ROM drive, present with and without a disc
	input  logic  [3:0] img_mounted,
	input  logic        img_readonly,
	input  logic [63:0] img_size,
	output logic [31:0] sd_lba,
	output logic  [5:0] sd_blk_cnt,
	output logic  [3:0] sd_rd,
	output logic  [3:0] sd_wr,
	input  logic  [3:0] sd_ack,
	input  logic [13:0] sd_buff_addr,
	input  logic  [7:0] sd_buff_dout,
	output logic  [7:0] sd_buff_din,
	input  logic        sd_buff_wr,

	output logic        active          // an image is being read or written, for the LED
);

//------------------------------------------------------------------------
// Registers of the four drives
//------------------------------------------------------------------------
localparam logic [2:0] R_DATA = 3'd0, R_ERR = 3'd1, R_CNT = 3'd2, R_SN = 3'd3, R_CL = 3'd4, R_CH = 3'd5, R_DEV = 3'd6,
                       R_CMD = 3'd7;
localparam logic [7:0] E_ABRT = 8'h04, E_IDNF = 8'h10;

logic  [7:0] r_feat[4], r_cnt[4], r_sn[4], r_cl[4], r_ch[4], r_dev[4], r_cmd[4], r_err[4];
logic  [3:0] bsy = 4'hF, drdy = 4'h0, dsc = 4'h0, drq = 4'h0, err = 4'h0;
logic  [3:0] dir_in = 4'h0;             // the data block goes to the host
logic  [9:0] pos[4], last[4];           // word in the buffer, last word of the block
logic  [1:0] sel = 2'b00;               // DEV of each channel
logic  [1:0] srst = 2'b00;
logic  [3:0] present = 4'h0;            // a drive is on the cable
logic  [3:0] disc = 4'h0;               // an image is in it

localparam logic [1:0] EV_CMD = 2'd0, EV_IN = 2'd1, EV_OUT = 2'd2, EV_RST = 2'd3;
logic  [3:0] ev = 4'h0;                 // the drive waits for the engine
logic  [1:0] ev_kind[4];
logic  [3:0] kill = 4'h0;               // reset meanwhile: what the engine is doing for the drive no longer counts
logic        hard = 1'b1;               // the last reset was the machine's

logic  [7:0] status[4];                 // the other bits mean nothing while BSY is on
always_comb for (int i = 0; i < 4; i++) status[i] = bsy[i] ? 8'h80 : {1'b0, drdy[i], 1'b0, dsc[i], drq[i], 2'b00, err[i]};

//------------------------------------------------------------------------
// The host side
//------------------------------------------------------------------------
wire         ch  = ~ide2;
wire   [1:0] hs  = {ch, sel[ch]};       // the selected drive
wire   [1:0] ho  = {ch, ~sel[ch]};
wire         one = present[hs] | present[ho];
wire   [1:0] hr  = present[hs] ? hs : ho;   // a missing drive's registers are answered by the other one
logic [15:0] buf_q;
logic        stb_q = 1'b0, wr_q, s_ch, s_cs1, s_cs3;
logic  [2:0] s_reg;
logic [15:0] din_1, din_2;
wire         stb      = ata_rd | ata_wr;
wire         stb_end  = stb_q & ~stb;
wire   [1:0] ss       = {s_ch, sel[s_ch]};
wire         xfer     = stb_end & s_cs1 & s_reg == R_DATA & present[ss] & drq[ss];
wire         xfer_in  = xfer & ~wr_q &  dir_in[ss];
wire         xfer_out = xfer &  wr_q & ~dir_in[ss];

logic  [7:0] reg_q;
always_comb begin
	reg_q = 8'hFF;
	if (ata_cs3) begin
		if (ata_reg == R_DEV) reg_q = present[hs] ? status[hs] : 8'h00;
		if (ata_reg == R_CMD) reg_q = {2'b11, ~r_dev[hr][3:0], ~sel[ch], sel[ch]};
	end else case (ata_reg)
		R_ERR:   reg_q = r_err[hr];
		R_CNT:   reg_q = r_cnt[hr];
		R_SN:    reg_q = r_sn[hr];
		R_CL:    reg_q = r_cl[hr];
		R_CH:    reg_q = r_ch[hr];
		R_DEV:   reg_q = r_dev[hr];
		R_CMD:   reg_q = present[hs] ? status[hs] : 8'h00;
		default: ;
	endcase
end

// DD7 is pulled down on the board, the other lines float high: an empty channel reads as not busy
always_ff @(posedge clk) begin
	if (~one)                                             dout <= 16'hFF7F;
	else if (~(ata_cs1 & ~ata_cs3 & ata_reg == R_DATA))   dout <= {8'hFF, reg_q};
	else if (~present[hs])                                dout <= 16'hFF7F;
	else                                                  dout <= drq[hs] & dir_in[hs] ? buf_q : 16'hFFFF;
end

always_ff @(posedge clk) begin
	stb_q <= stb;
	din_1 <= din;
	din_2 <= din_1;
	if (stb & ~stb_q) begin
		wr_q  <= ata_wr;
		s_ch  <= ch;
		s_cs1 <= ata_cs1 & ~ata_cs3;
		s_cs3 <= ata_cs3 & ~ata_cs1;
		s_reg <= ata_reg;
	end
end

//------------------------------------------------------------------------
// Images
//------------------------------------------------------------------------
logic  [3:0] mnt = 4'hF, cd_q = 4'h0;   // a mount to look at; the first one finds the empty slots
logic [31:0] m_size[4] = '{4{32'd0}};   // in 16-byte units
logic  [3:0] m_ro = 4'h0;

//------------------------------------------------------------------------
// The engine: a drive's state outside its registers
//------------------------------------------------------------------------
localparam logic [2:0] PH_ONCE = 3'd0, PH_READ = 3'd1, PH_WRITE = 3'd2, PH_SKIP = 3'd3, PH_PACKET = 3'd4, PH_REPLY = 3'd5,
                       PH_BLOCKS = 3'd6;
typedef struct packed {
	logic        cd, ro, raw, mode2;
	logic [26:0] cap;                   // 512-byte sectors, or CD blocks
	logic [13:0] dcyl;                  // cylinders of the default geometry
	logic [15:0] cyl;                   // the current one
	logic  [4:0] heads;
	logic  [7:0] spt;
	logic  [2:0] mult;                  // SET MULTIPLE, 0 = off
	logic  [2:0] phase;                 // what the data block belongs to
	logic        multi;                 // READ / WRITE MULTIPLE
	logic [26:0] lba;                   // the next sector or block; a CD's head position
	logic [26:0] left;                  // still to go
	logic  [2:0] bufs;                  // sectors waiting in the buffer
	logic  [2:0] chunk;                 // sectors in the DRQ block
	logic  [9:0] bpos;                  // the next word of the buffer
	logic [11:0] fill;                  // CD: bytes waiting in the buffer
	logic [15:0] limit;                 // CD: the host's byte count
	logic  [3:0] key;
	logic  [7:0] asc;
	logic  [1:0] ascq;
	logic        ua, tray, lock;
} ctx_t;

localparam int CW = $bits(ctx_t);
(* ramstyle = "MLAB, no_rw_check" *) logic [CW-1:0] ctx[0:3];
ctx_t        w;
logic        ctx_we;
logic  [1:0] d = 2'd0;
always_ff @(posedge clk) if (ctx_we) ctx[d] <= w;
wire  [CW-1:0] ctx_q = ctx[d];

// working copy of the task file, and the status to leave behind
logic  [7:0] t_feat, t_cnt, t_sn, t_cl, t_ch, t_dev, t_cmd, t_err;
logic        o_drdy, o_dsc, o_drq, o_err, o_in;
logic  [9:0] o_last;
logic        keep;                      // leave the registers alone: a disc was changed, the drive goes on
logic  [1:0] kind;
logic        mounting;

typedef enum logic [5:0] {
	S_IDLE, S_LOAD, S_GO, S_DONE,
	S_MNT, S_MNT_DIV, S_MNT_CYL, S_PROBE, S_BLOCKS, S_BLOCKS2, S_DISC, S_RESET,
	S_CMD, S_CHS, S_MUL1, S_MUL2, S_MUL3, S_MUL4, S_CHECK, S_START, S_VERIFY,
	S_FETCH, S_CHUNK, S_NEXT, S_NEXT2, S_WRITTEN, S_PARAM, S_PARAM2, S_PARAM3,
	S_PKT, S_EXEC, S_RANGE, S_RANGE2, S_RAW, S_RAW2, S_CFETCHED, S_CCHUNK,
	S_MSF, S_MSF1, S_MSF2, S_SEG, S_SEG1, S_SEG2, S_SEG3, S_FILLED,
	S_IO, S_IO_ACK, S_IO_WAIT
} state_t;
state_t      st = S_IDLE, io_ret;

// multiplier and divider
logic [26:0] mx;
logic [12:0] my;
logic [39:0] mp;
always_ff @(posedge clk) mp <= mx * my;

logic [31:0] dn;                        // dividend, then quotient
logic [12:0] dd, dr;
logic  [5:0] dc = 6'd0;
wire  [13:0] ds = {dr, dn[31]};
wire         dge = ds >= {1'b0, dd};

// image transfer
logic        io_wr;
logic  [8:0] io_skip;                   // bytes of the first sector that are not wanted
logic  [2:0] io_cnt;                    // sectors - 1
logic [31:0] io_lba;
wire         io_on = st == S_IO || st == S_IO_ACK || st == S_IO_WAIT;
assign sd_lba     = io_lba;
assign sd_blk_cnt = {3'd0, io_cnt};
assign active     = |sd_rd | |sd_wr | |sd_ack;

// the byte side of the buffer
logic [10:0] ba, h_a;
logic  [7:0] bd, h_d, bq;
logic        bwe, h_we;
wire  [14:0] h_at = {1'b0, sd_buff_addr} - {6'd0, io_skip};
always_ff @(posedge clk) begin
	h_we <= sd_buff_wr & sd_ack[d] & io_on & ~io_wr & h_at[14:11] == 4'd0;
	h_a  <= h_at[10:0];
	h_d  <= sd_buff_dout;
end
assign sd_buff_din = bq;

ide_buf ram
(
	.clk,
	.a_addr({xfer_out ? ss : hs, xfer_out ? pos[ss] : pos[hs]}), .a_we(xfer_out), .a_din(din_2), .a_q(buf_q),
	.b_addr({d, h_we ? h_a : io_on ? sd_buff_addr[10:0] : ba}), .b_we(h_we | bwe), .b_din(h_we ? h_d : bd), .b_q(bq)
);

// packet replies
logic  [N_SEG-1:0] seg;
logic  [9:0] ra, rq;
logic [11:0] blen;                      // bytes made so far
logic  [7:0] sum, vb;
logic        vlast, zfill, zpage;
logic  [1:0] segpos;
logic [31:0] va, vb32;                  // two addresses or capacities
logic [15:0] alloc;
logic  [7:0] dlen;
logic        cva, cvb, cvab;            // to be turned into MSF; with the 2 seconds of the lead-in
logic  [7:0] cdb[0:11];
logic  [3:0] n;
logic [26:0] p_lba, p_rem;
logic [31:0] p_cnt;
logic        p_far;                     // the start or the count does not even fit
logic  [2:0] op;
localparam logic [2:0] OP_READ = 3'd0, OP_WRITE = 3'd1, OP_VERIFY = 3'd2, OP_IDENT = 3'd3;

ide_rom rom(.clk, .a(ra), .q(rq));

logic  [7:0] var_q;
always_comb case (rq[4:0])
	V_SLOT:    var_q = {6'b001100, d};
	V_DCYL_L:  var_q = w.dcyl[7:0];
	V_DCYL_H:  var_q = {2'b00, w.dcyl[13:8]};
	V_CYL_L:   var_q = w.cyl[7:0];
	V_CYL_H:   var_q = w.cyl[15:8];
	V_HEADS:   var_q = {3'd0, w.heads};
	V_SPT:     var_q = w.spt;
	V_MULT:    var_q = {5'd0, w.mult};
	V_MULT_ON: var_q = {7'd0, |w.mult};
	V_VA0:     var_q = va[7:0];
	V_VA1:     var_q = va[15:8];
	V_VA2:     var_q = va[23:16];
	V_VA3:     var_q = va[31:24];
	V_VB0:     var_q = vb32[7:0];
	V_VB1:     var_q = vb32[15:8];
	V_VB2:     var_q = vb32[23:16];
	V_VB3:     var_q = vb32[31:24];
	V_KEY:     var_q = {4'd0, w.key};
	V_ASC:     var_q = w.asc;
	V_ASCQ:    var_q = {6'd0, w.ascq};
	V_DLEN_L:  var_q = dlen;
	V_MEDIUM:  var_q = w.tray ? 8'h71 : disc[d] ? 8'h01 : 8'h70;
	V_MODE:    var_q = w.mode2 ? 8'd2 : 8'd1;
	V_SUBFMT:  var_q = cdb[3];
	V_TRK_CTL: var_q = cdb[3] == 8'd3 && cdb[6] == 8'd1 ? 8'h14 : 8'h00;
	V_TRK:     var_q = cdb[3] == 8'd3 && cdb[6] == 8'd1 ? 8'h01 : 8'h00;
	default:   var_q = 8'h00;
endcase

wire [26:0] rem    = w.cap - w.lba;     // from the next sector to the end
wire        at_end = w.lba >= w.cap;
wire  [2:0] block  = w.multi ? w.mult : 3'd1;
wire [15:0] lim    = w.limit[15:1] == 15'd0 || w.limit == 16'hFFFF ? 16'hFFFE : {w.limit[15:1], 1'b0};
wire        ready  = disc[d] & ~w.tray;

function automatic logic [2:0] min3(input logic [2:0] a, input logic [2:0] b);
	min3 = a < b ? a : b;
endfunction
function automatic logic [2:0] cap4(input logic [26:0] v);
	cap4 = |v[26:2] ? 3'd4 : v[2:0];
endfunction
function automatic logic [1:0] first(input logic [3:0] v);
	first = v[0] ? 2'd0 : v[1] ? 2'd1 : v[2] ? 2'd2 : 2'd3;
endfunction

// the last word of n sectors, counted from 0
function automatic logic [9:0] sect_end(input logic [2:0] n4);
	sect_end = {n4[1:0] - 2'd1, 8'hFF};
endfunction

// ways to leave a drive
task leave(input logic e, input logic [7:0] code);  // ready, with or without an error
	o_drq <= 1'b0; o_drdy <= 1'b1; o_dsc <= ~w.cd; o_err <= e;
	if (e) t_err <= code;
	st <= S_DONE;
endtask
task block_io(input logic to_host, input logic [9:0] lastw);
	o_drq <= 1'b1; o_drdy <= 1'b1; o_dsc <= ~w.cd; o_err <= 1'b0; o_in <= to_host; o_last <= lastw;
	st <= S_DONE;
endtask
task good;                              // a packet command is through
	t_cnt <= 8'd3;
	leave(1'b0, 8'h00);
endtask
task check(input logic [3:0] key, input logic [7:0] asc, input logic [1:0] ascq);
	w.key <= key; w.asc <= asc; w.ascq <= ascq;
	t_cnt <= 8'd3;
	leave(1'b1, {key, 4'h0});
endtask
task divide(input logic [31:0] a, input logic [12:0] b);
	dn <= a; dd <= b; dr <= 13'd0; dc <= 6'd32;
endtask
// the task file after a sector: the address moves on, the count goes down
task advance;
	w.lba  <= w.lba + 27'd1;
	w.left <= w.left - 27'd1;
	t_cnt  <= w.left[7:0] - 8'd1;
	if (t_dev[6]) {t_dev[3:0], t_ch, t_cl, t_sn} <= {1'b0, w.lba} + 28'd1;
	else if (t_sn != w.spt) t_sn <= t_sn + 8'd1;
	else begin
		t_sn <= 8'd1;
		if ({1'b0, t_dev[3:0]} + 5'd1 != w.heads) t_dev[3:0] <= t_dev[3:0] + 4'd1;
		else begin
			t_dev[3:0]   <= 4'd0;
			{t_ch, t_cl} <= {t_ch, t_cl} + 16'd1;
		end
	end
endtask

wire [1:0] srst_on  = {2{stb_end & wr_q & s_cs3 & s_reg == R_DEV & din_2[2]}}  & {s_ch, ~s_ch};
wire [1:0] srst_off = {2{stb_end & wr_q & s_cs3 & s_reg == R_DEV & ~din_2[2]}} & {s_ch, ~s_ch};
logic      reset_q = 1'b1;

always_ff @(posedge clk) begin
	ctx_we <= 1'b0;
	bwe    <= 1'b0;
	if (dc != 6'd0) begin
		dc <= dc - 6'd1;
		dn <= {dn[30:0], dge};
		dr <= dge ? ds[12:0] - dd : ds[12:0];
	end

	//--------------------------------------------------------------------
	// The engine
	//--------------------------------------------------------------------
	case (st)
	S_IDLE: begin
		{o_drq, o_err, o_in, keep, io_wr, zfill, zpage} <= '0;
		{o_drdy, o_dsc} <= 2'b00;
		mounting <= |mnt;
		seg      <= '0;
		blen     <= 12'd0;
		sum      <= 8'd0;
		segpos   <= 2'd0;
		n        <= 4'd0;
		ba       <= 11'd0;
		io_skip  <= 9'd0;
		{cva, cvb, cvab} <= 3'b000;
		if (|mnt) begin
			d              <= first(mnt);
			mnt[first(mnt)] <= 1'b0;
			st             <= S_LOAD;
		end else if (|ev) begin
			d             <= first(ev);
			ev[first(ev)] <= 1'b0;
			if (ev_kind[first(ev)] == EV_RST) kill[first(ev)] <= 1'b0;
			st            <= S_LOAD;
		end
	end
	S_LOAD: begin
		w      <= ctx_q;
		kind   <= ev_kind[d];
		t_feat <= r_feat[d];
		t_cnt  <= r_cnt[d];
		t_sn   <= r_sn[d];
		t_cl   <= r_cl[d];
		t_ch   <= r_ch[d];
		t_dev  <= r_dev[d];
		t_cmd  <= r_cmd[d];
		t_err  <= r_err[d];
		st     <= S_GO;
	end
	S_GO:
		if (mounting) st <= S_MNT;
		else case (kind)
			EV_RST:  begin
				if (hard) begin {w.key, w.asc, w.ascq, w.lock} <= '0; w.lba <= 27'd0; end
				st <= S_RESET;
			end
			EV_CMD:  begin t_err <= 8'h00; w.bpos <= 10'd0; w.multi <= 1'b0; st <= S_CMD; end
			default: st <= S_NEXT;
		endcase
	S_DONE: begin
		ctx_we <= 1'b1;
		if (~keep) begin
			w.bpos <= o_last + 10'd1;
			if (~kill[d]) begin
				r_cnt[d]  <= t_cnt;
				r_sn[d]   <= t_sn;
				r_cl[d]   <= t_cl;
				r_ch[d]   <= t_ch;
				r_dev[d]  <= t_dev;
				r_err[d]  <= t_err;
				bsy[d]    <= 1'b0;
				drdy[d]   <= o_drdy;
				dsc[d]    <= o_dsc;
				drq[d]    <= o_drq;
				err[d]    <= o_err;
				dir_in[d] <= o_in;
				pos[d]    <= w.bpos;
				last[d]   <= o_last;
			end
		end
		st <= S_IDLE;
	end

	// ---- an image came or went, or the slot changed its kind
	S_MNT: begin
		w.ro <= m_ro[d];
		if (cd_q[d]) begin
			keep <= present[d] & w.cd;
			if (~(present[d] & w.cd)) begin
				// not a CD drive until now: nothing of its state means anything
				w      <= '0;
				w.cd   <= 1'b1;
				bsy[d] <= 1'b1;
				drq[d] <= 1'b0;
			end
			present[d] <= 1'b1;
			if (m_size[d][31:7] == 25'd0) begin
				if (disc[d]) {w.ua, w.tray} <= {present[d] & w.cd, present[d] & w.cd};
				disc[d] <= 1'b0;
				st      <= present[d] & w.cd ? S_DONE : S_RESET;
			end else begin
				io_lba <= 32'd0; io_cnt <= 3'd0; io_ret <= S_PROBE;
				st     <= S_IO;
			end
		end else begin
			w       <= '0;
			w.ro    <= m_ro[d];
			w.cap   <= m_size[d][31:5];
			bsy[d]  <= 1'b1;
			drq[d]  <= 1'b0;
			disc[d]    <= |m_size[d][31:5];
			present[d] <= |m_size[d][31:5];
			divide({5'd0, m_size[d][31:5]}, 13'd1008);
			st      <= S_MNT_DIV;
		end
	end
	S_MNT_DIV: if (dc == 6'd0) begin
		w.dcyl <= dn > 32'd16383 ? 14'd16383 : dn == 32'd0 ? 14'd1 : dn[13:0];
		st     <= S_RESET;
	end
	// a raw frame starts with 00 FF x 10 00, address, mode
	S_PROBE: begin
		if (ba == 11'd0) w.raw <= 1'b1;
		if (ba >= 11'd1 && ba <= 11'd12 && bq != (ba == 11'd1 || ba == 11'd12 ? 8'h00 : 8'hFF)) w.raw <= 1'b0;
		w.mode2 <= bq[1:0] == 2'd2;
		ba      <= ba + 11'd1;
		if (ba == 11'd16) st <= S_BLOCKS;
	end
	S_BLOCKS: begin
		w.mode2 <= w.mode2 & w.raw;
		divide(m_size[d], 13'd147);     // 2352 / 16
		st      <= S_BLOCKS2;
	end
	S_BLOCKS2: if (dc == 6'd0) begin
		w.cap <= w.raw ? dn[26:0] : {2'b00, m_size[d][31:7]};
		st    <= S_DISC;
	end
	S_DISC: begin
		disc[d] <= 1'b1;
		w.ua    <= 1'b1;
		w.tray  <= 1'b0;
		w.lba   <= 27'd0;
		st      <= keep ? S_DONE : S_RESET;
	end

	// ---- power-on, reset, EXECUTE DEVICE DIAGNOSTIC
	S_RESET: begin
		if (mounting & ~kill[d]) ev[d] <= 1'b0;               // whatever was asked of the old image
		w.mult       <= 3'd0;
		w.heads      <= 5'd16;
		w.spt        <= 8'd63;
		w.cyl        <= {2'b00, w.dcyl};
		{t_cnt, t_sn, t_err} <= {3{8'd1}};
		{t_ch, t_cl} <= w.cd ? 16'hEB14 : 16'h0000;
		t_dev        <= 8'h00;
		{o_drdy, o_dsc} <= {2{~w.cd}};  // a packet device is not ready until it is spoken to
		st           <= S_DONE;
	end

	// ---- commands
	S_CMD:
		if (w.cd) casez (t_cmd)
			8'h08: begin                                      // DEVICE RESET
				{w.key, w.asc, w.ascq, w.lock} <= '0;
				{t_cnt, t_sn, t_err}  <= {3{8'd1}};
				{t_ch, t_cl} <= 16'hEB14;
				t_dev        <= {3'b000, t_dev[4], 4'h0};
				st           <= S_DONE;
			end
			8'hA0:                                            // PACKET; no DMA
				if (t_feat[0]) leave(1'b1, E_ABRT);
				else begin
					w.limit <= {t_ch, t_cl};
					w.phase <= PH_PACKET;
					t_cnt   <= 8'd1;
					block_io(1'b0, 10'd5);
				end
			8'hA1: begin seg <= G_IDENTP; w.phase <= PH_ONCE; st <= S_SEG; end
			8'hE0, 8'hE1, 8'hE2, 8'hE3, 8'hE6, 8'hEF: leave(1'b0, 8'h00);
			8'hE5: begin t_cnt <= 8'hFF; leave(1'b0, 8'h00); end
			default: begin                                    // disk commands: the signature says what this is
				{t_cnt, t_sn} <= {2{8'd1}};
				{t_ch, t_cl}  <= 16'hEB14;
				leave(1'b1, E_ABRT);
			end
		endcase else casez (t_cmd)
			8'h20, 8'h21, 8'hC4: begin op <= OP_READ;  w.multi <= t_cmd[7]; w.phase <= PH_READ; st <= S_CHS; end
			8'h30, 8'h31, 8'hC5: begin op <= OP_WRITE; w.multi <= t_cmd[7]; w.phase <= PH_WRITE; st <= S_CHS; end
			8'h40, 8'h41:        begin op <= OP_VERIFY; st <= S_CHS; end
			8'h50:                                            // FORMAT TRACK: the table is taken, nothing is done
				if (w.ro) leave(1'b1, E_ABRT);
				else begin w.phase <= PH_SKIP; block_io(1'b0, 10'd255); end
			8'h91: st <= S_PARAM;
			8'hC6:
				if (t_cnt > 8'd4 || t_cnt == 8'd3) leave(1'b1, E_ABRT);
				else begin w.mult <= t_cnt[2:0]; leave(1'b0, 8'h00); end
			8'hEC: begin
				op      <= OP_IDENT;
				w.phase <= PH_ONCE;
				mx      <= {11'd0, w.cyl};
				my      <= {8'd0, w.heads};
				vb32    <= {5'd0, w.cap};
				seg     <= G_IDENT;
				st      <= S_MUL1;
			end
			8'hE5: begin t_cnt <= 8'hFF; leave(1'b0, 8'h00); end
			8'b0001_????, 8'b0111_????,                       // RECALIBRATE, SEEK
			8'hE0, 8'hE1, 8'hE2, 8'hE3, 8'hE6,                // power
			8'hE7, 8'hEA, 8'hEF: leave(1'b0, 8'h00);          // FLUSH CACHE, SET FEATURES
			default: leave(1'b1, E_ABRT);
		endcase

	// ---- disk: the address
	S_CHS: begin
		w.left <= {18'd0, t_cnt == 8'd0, t_cnt};
		mx     <= {11'd0, t_ch, t_cl};
		my     <= {8'd0, w.heads};
		w.lba  <= {t_dev[2:0], t_ch, t_cl, t_sn};
		if ((w.multi && w.mult == 3'd0) || (op == OP_WRITE && w.ro)) leave(1'b1, E_ABRT);
		else if (t_dev[6]) begin
			if (t_dev[3]) leave(1'b1, E_IDNF);
			else st <= S_CHECK;
		end
		else if (t_sn == 8'd0 || t_sn > w.spt || {1'b0, t_dev[3:0]} >= w.heads) leave(1'b1, E_IDNF);
		else st <= S_MUL1;
	end
	S_MUL1: st <= S_MUL2;
	S_MUL2: begin
		mx <= mp[26:0] + (op == OP_IDENT ? 27'd0 : {23'd0, t_dev[3:0]});
		my <= {5'd0, w.spt};
		st <= S_MUL3;
	end
	S_MUL3: st <= S_MUL4;
	S_MUL4: begin
		va <= mp[31:0];
		if (op == OP_IDENT) st <= S_SEG;
		else begin
			w.lba <= mp[26:0] + {19'd0, t_sn} - 27'd1;
			// more than 27 bits: past the end of anything
			if (|mp[39:27]) leave(1'b1, E_IDNF);
			else st <= S_CHECK;
		end
	end
	S_CHECK:
		if (at_end) leave(1'b1, E_IDNF);
		else st <= S_START;
	S_START: case (op)
		OP_READ:  st <= S_FETCH;
		OP_WRITE: begin
			w.chunk <= min3(block, cap4(w.left));
			block_io(1'b0, sect_end(min3(block, cap4(w.left))));
		end
		default:  st <= S_VERIFY;
	endcase
	S_VERIFY:
		if (w.left == 27'd0) leave(1'b0, 8'h00);
		else if (at_end) leave(1'b1, E_IDNF);
		else advance;

	// ---- disk: up to four sectors into the buffer, a DRQ block at a time to the host
	S_FETCH:
		if (at_end) leave(1'b1, E_IDNF);
		else begin
			w.bufs <= min3(cap4(w.left), cap4(rem));
			w.bpos <= 10'd0;
			io_cnt <= min3(cap4(w.left), cap4(rem)) - 3'd1;
			io_lba <= {5'd0, w.lba};
			io_ret <= S_CHUNK;
			st     <= S_IO;
		end
	S_CHUNK: begin
		w.chunk <= min3(block, w.bufs);
		block_io(1'b1, w.bpos + sect_end(min3(block, w.bufs)));
	end

	// ---- a data block is through
	S_NEXT: case (w.phase)
		PH_READ:
			if (w.chunk != 3'd0) begin
				advance;
				w.chunk <= w.chunk - 3'd1;
				w.bufs  <= w.bufs - 3'd1;
			end
			else if (w.left == 27'd0) leave(1'b0, 8'h00);
			else st <= w.bufs == 3'd0 ? S_FETCH : S_CHUNK;
		PH_WRITE:
			if (at_end) leave(1'b1, E_IDNF);
			else begin
				w.bufs <= min3(w.chunk, cap4(rem));
				io_cnt <= min3(w.chunk, cap4(rem)) - 3'd1;
				io_lba <= {5'd0, w.lba};
				io_wr  <= 1'b1;
				io_ret <= S_WRITTEN;
				st     <= S_IO;
			end
		PH_PACKET: st <= S_PKT;
		PH_REPLY:
			if (w.fill != 12'd0) st <= S_CCHUNK;
			else good;
		PH_BLOCKS:                      // READ: the disc may have been changed under it
			if (w.ua) begin w.ua <= 1'b0; check(4'h6, 8'h28, 2'd0); end
			else if (w.fill != 12'd0) st <= S_CCHUNK;
			else if (w.left != 27'd0) st <= S_RAW;
			else good;
		default: leave(1'b0, 8'h00);
	endcase
	S_WRITTEN:
		if (w.bufs != 3'd0) begin
			advance;
			w.bufs  <= w.bufs - 3'd1;
			w.chunk <= w.chunk - 3'd1;
		end
		else if (w.left == 27'd0) leave(1'b0, 8'h00);
		else if (w.chunk != 3'd0) leave(1'b1, E_IDNF);  // the block went past the end
		else begin w.bpos <= 10'd0; st <= S_START; op <= OP_WRITE; end

	// ---- INITIALIZE DEVICE PARAMETERS
	S_PARAM: begin
		mx <= {22'd0, {1'b0, t_dev[3:0]} + 5'd1};
		my <= {5'd0, t_cnt};
		if (t_cnt == 8'd0) leave(1'b1, E_ABRT);
		else begin
			w.heads <= {1'b0, t_dev[3:0]} + 5'd1;
			w.spt   <= t_cnt;
			st      <= S_PARAM2;
		end
	end
	S_PARAM2: begin
		n <= n + 4'd1;
		if (n == 4'd1) begin divide({5'd0, w.cap}, mp[12:0]); st <= S_PARAM3; end
	end
	S_PARAM3: if (dc == 6'd0) begin
		w.cyl <= |dn[31:16] ? 16'hFFFF : dn[15:0];
		leave(1'b0, 8'h00);
	end

	// ---- PACKET: the 12 bytes out of the buffer, then the command
	S_PKT: begin
		ba <= ba + 11'd1;
		n  <= n + 4'd1;
		if (n != 4'd0) cdb[n - 4'd1] <= bq;
		if (n == 4'd12) st <= S_EXEC;
	end
	S_EXEC: begin
		w.phase <= PH_REPLY;
		n       <= 4'd0;
		alloc   <= {cdb[7], cdb[8]};
		p_lba   <= {cdb[2][2:0], cdb[3], cdb[4], cdb[5]};
		p_far   <= |cdb[2][7:3];
		p_cnt   <= {16'd0, cdb[7], cdb[8]};
		va      <= 32'd0;
		vb32    <= {5'd0, w.cap};
		if (cdb[0] != 8'h03) {w.key, w.asc, w.ascq} <= '0;
		if (w.ua && cdb[0] != 8'h03 && cdb[0] != 8'h12 && cdb[0] != 8'h4A) begin
			w.ua <= 1'b0;               // a new disc: told once
			check(4'h6, 8'h28, 2'd0);
		end else case (cdb[0])
		8'h03: begin                                          // REQUEST SENSE
			if (w.ua) {w.key, w.asc, w.ascq} <= {4'h6, 8'h28, 2'd0};
			w.ua  <= 1'b0;
			alloc <= {8'd0, cdb[4]};
			seg   <= G_SENSE;
			st    <= S_SEG;
		end
		8'h12: begin alloc <= {8'd0, cdb[4]}; seg <= G_INQ; st <= S_SEG; end
		8'h4A: begin seg <= G_EVENT; st <= S_SEG; end         // GET EVENT STATUS: none
		8'h1B: begin                                          // START STOP UNIT
			if (cdb[4][1:0] == 2'b10 && w.lock) check(4'h5, 8'h53, 2'd2);
			else begin
				if (cdb[4][1:0] == 2'b10) w.tray <= 1'b1;
				if (cdb[4][1:0] == 2'b11 && w.tray) {w.tray, w.ua, w.lba} <= {1'b0, disc[d], 27'd0};
				good;
			end
		end
		8'h1E: begin w.lock <= cdb[4][0]; good; end           // PREVENT ALLOW MEDIUM REMOVAL
		8'h35, 8'hBB: good;                                   // SYNCHRONIZE CACHE, SET CD SPEED
		8'h1A, 8'h5A: begin                                   // MODE SENSE
			if (~cdb[0][6]) alloc <= {8'd0, cdb[4]};
			zpage <= cdb[2][7:6] == 2'd1;                     // nothing can be changed
			seg   <= cdb[0][6] ? G_MS10 : G_MS6;
			dlen  <= cdb[0][6] ? 8'd6 : 8'd3;
			case (cdb[2][5:0])
			6'h01:   begin seg <= (cdb[0][6] ? G_MS10 : G_MS6) | G_PG01; dlen <= cdb[0][6] ? 8'd14 : 8'd11; end
			6'h0D:   begin seg <= (cdb[0][6] ? G_MS10 : G_MS6) | G_PG0D; dlen <= cdb[0][6] ? 8'd14 : 8'd11; end
			6'h2A:   begin seg <= (cdb[0][6] ? G_MS10 : G_MS6) | G_PG2A; dlen <= cdb[0][6] ? 8'd26 : 8'd23; end
			6'h3F:   begin
				seg  <= (cdb[0][6] ? G_MS10 : G_MS6) | G_PG01 | G_PG0D | G_PG2A;
				dlen <= cdb[0][6] ? 8'd42 : 8'd39;
			end
			default: ;
			endcase
			st <= S_SEG;
		end
		8'h00, 8'h25, 8'h28, 8'h2B, 8'h42, 8'h43, 8'h44, 8'h45, 8'h47, 8'h48, 8'h4B, 8'h4E, 8'hA5, 8'hA8, 8'hBE:
			if (~ready) check(4'h2, 8'h3A, w.tray ? 2'd2 : 2'd1);
			else case (cdb[0])
			8'h25: begin                                      // READ CAPACITY
				va    <= {5'd0, w.cap - 27'd1};
				alloc <= 16'd0;
				seg   <= G_CAP;
				st    <= S_SEG;
			end
			8'h28: st <= S_RANGE;                             // READ (10)
			8'hA8, 8'hA5: begin p_cnt <= {cdb[6], cdb[7], cdb[8], cdb[9]}; st <= S_RANGE; end
			8'hBE: begin                                      // READ CD: the user data only
				p_cnt <= {8'd0, cdb[6], cdb[7], cdb[8]};
				if (cdb[9] != 8'h10 || cdb[10][2:0] != 3'd0) check(4'h5, 8'h24, 2'd0);
				else if (cdb[1][4:2] != 3'd0 && cdb[1][4:2] != (w.mode2 ? 3'd4 : 3'd2)) check(4'h5, 8'h64, 2'd0);
				else st <= S_RANGE;
			end
			8'h2B, 8'h44, 8'h45: st <= S_RANGE;               // SEEK, READ HEADER, PLAY AUDIO
			8'h42: begin                                      // READ SUB-CHANNEL
				dlen <= 8'd0;
				seg  <= G_SUB;
				{cva, cvb, cvab} <= {3{cdb[1][1] & cdb[3] == 8'd1 & cdb[2][6]}};
				va   <= {5'd0, at_end ? w.cap - 27'd1 : w.lba};
				vb32 <= {5'd0, at_end ? w.cap - 27'd1 : w.lba};
				if (cdb[2][6]) begin
					dlen <= cdb[3] == 8'd1 ? 8'd12 : 8'd20;
					seg  <= G_SUB | (cdb[3] == 8'd1 ? G_SUB1 : G_SUB23);
				end
				if (cdb[2][6] && (cdb[3] == 8'd0 || cdb[3] > 8'd3)) check(4'h5, 8'h24, 2'd0);
				else if ({cdb[7], cdb[8]} == 16'd0) good;
				else st <= S_MSF;
			end
			8'h43: begin                                      // READ TOC; the format may be in the control byte
				if (cdb[1][1]) va <= 32'h0000_0200;
				cvb  <= cdb[1][1];
				cvab <= 1'b1;
				st   <= S_MSF;
				case (cdb[2][3:0] != 4'd0 ? cdb[2][3:0] : {2'b00, cdb[9][7:6]})
				4'd0: begin
					dlen <= cdb[6] == 8'hAA ? 8'd10 : 8'd18;
					seg  <= cdb[6] == 8'hAA ? G_TOC | G_TOCAA : G_TOC | G_TOC1 | G_TOCAA;
					if (cdb[6] > 8'd1 && cdb[6] != 8'hAA) check(4'h5, 8'h24, 2'd0);
				end
				4'd1: begin dlen <= 8'd10; seg <= G_TOC | G_TOC1; end
				4'd2: begin dlen <= 8'd46; seg <= G_TOC | G_TOCF; cvb <= 1'b1; end
				default: check(4'h5, 8'h24, 2'd0);
				endcase
			end
			8'h47:                                            // PLAY AUDIO MSF
				if ({cdb[3], cdb[4], cdb[5]} == {cdb[6], cdb[7], cdb[8]}) good;
				else if ({cdb[3], cdb[4], cdb[5]} != 24'hFFFFFF && {cdb[6], cdb[7], cdb[8]} < {cdb[3], cdb[4], cdb[5]})
					check(4'h5, 8'h24, 2'd0);
				else check(4'h5, 8'h64, 2'd0);
			8'h48:   check(4'h5, cdb[4] == 8'd1 ? 8'h64 : 8'h24, 2'd0);   // PLAY AUDIO TRACK INDEX
			8'h4B:   check(4'h5, 8'h2C, 2'd0);                // PAUSE / RESUME: nothing plays
			default: good;                                    // TEST UNIT READY, STOP PLAY
			endcase
		default: check(4'h5, 8'h20, 2'd0);
		endcase
	end
	S_RANGE: begin
		va <= {5'd0, p_lba};
		w.bpos <= 10'd0;
		if (cdb[0] != 8'h2B && cdb[0] != 8'h44 && p_cnt == 32'd0) good;
		else if ((cdb[0] == 8'h45 || cdb[0] == 8'hA5) && {cdb[2], p_lba[23:0]} == 32'hFFFFFFFF)
			check(4'h5, 8'h64, 2'd0);
		else if (p_far || p_lba >= w.cap) check(4'h5, 8'h21, 2'd0);
		else case (cdb[0])
			8'h2B: begin w.lba <= p_lba; good; end
			8'h44: begin seg <= G_HDR; cva <= cdb[1][1]; cvab <= 1'b1; st <= S_MSF; end
			8'h45, 8'hA5: check(4'h5, 8'h64, 2'd0);           // the one track is data
			default: begin p_rem <= w.cap - p_lba; st <= S_RANGE2; end
		endcase
	end
	S_RANGE2: begin
		if (|p_cnt[31:27] || p_cnt[26:0] > p_rem) check(4'h5, 8'h21, 2'd0);
		else begin
			w.lba   <= p_lba;
			w.left  <= p_cnt[26:0];
			w.phase <= PH_BLOCKS;
			st      <= S_RAW;
		end
	end
	S_RAW: begin
		mx     <= w.lba;
		my     <= 13'd2352;
		w.bpos <= 10'd0;
		n      <= n + 4'd1;                                   // the block's place in a raw image
		if (at_end) check(4'h3, 8'h11, 2'd0);
		else if (~w.raw) begin
			io_lba <= {3'd0, w.lba, 2'b00}; io_cnt <= 3'd3; io_ret <= S_CFETCHED;
			st     <= S_IO;
		end
		else if (n[1:0] == 2'd2) begin
			n  <= 4'd0;
			va <= mp[31:0] + (w.mode2 ? 32'd24 : 32'd16);
			st <= S_RAW2;
		end
	end
	S_RAW2: begin
		io_lba  <= {9'd0, va[31:9]};
		io_skip <= va[8:0];
		io_cnt  <= va[8:0] == 9'd0 ? 3'd3 : 3'd4;
		io_ret  <= S_CFETCHED;
		st      <= S_IO;
	end
	S_CFETCHED: begin
		w.lba  <= w.lba + 27'd1;
		w.left <= w.left - 27'd1;
		w.fill <= 12'd2048;
		st     <= S_CCHUNK;
	end
	// as much as the host takes in one go
	S_CCHUNK: begin
		t_cnt <= 8'd2;
		if ({4'd0, w.fill} > lim) begin
			{t_ch, t_cl} <= lim;
			w.fill       <= w.fill - lim[11:0];
			block_io(1'b1, w.bpos + lim[10:1] - 10'd1);
		end else begin
			{t_ch, t_cl} <= {4'd0, w.fill};
			w.fill       <= 12'd0;
			block_io(1'b1, w.bpos + w.fill[10:1] + {9'd0, w.fill[0]} - 10'd1);
		end
	end

	// ---- frames to minutes, seconds, frames
	S_MSF:
		if (cva | cvb) begin
			divide((cva ? va : vb32) + (cvab ? 32'd150 : 32'd0), 13'd75);
			st <= S_MSF1;
		end
		else st <= S_SEG;
	S_MSF1: if (dc == 6'd0) begin
		if (cva) va[7:0] <= dr[7:0]; else vb32[7:0] <= dr[7:0];
		divide(dn, 13'd60);
		st <= S_MSF2;
	end
	S_MSF2: if (dc == 6'd0) begin
		if (cva) va[31:8] <= {8'd0, dn[7:0], dr[7:0]}; else vb32[31:8] <= {8'd0, dn[7:0], dr[7:0]};
		if (cva) begin cva <= 1'b0; cvab <= 1'b0; end         // the second one is relative
		else cvb <= 1'b0;
		st <= S_MSF;
	end

	// ---- replies: the chosen segments one after the other
	S_SEG: begin
		ra     <= seg_start(seg);
		seg    <= seg & (seg - 1'b1);
		segpos <= 2'd0;
		st     <= S_SEG1;
		if (seg == '0) begin
			if (w.phase == PH_ONCE && blen != 12'd512) begin zfill <= 1'b1; st <= S_SEG3; vb <= 8'h00; end
			else st <= S_FILLED;
		end
	end
	S_SEG1: st <= S_SEG2;
	S_SEG2: begin
		vb    <= zpage && segpos[1] && blen >= (cdb[0][6] ? 12'd8 : 12'd4) ? 8'h00 :
		         rq[8] ? var_q : rq[7:0];
		vlast <= rq[9];
		st    <= S_SEG3;
	end
	S_SEG3: begin
		ba   <= blen[10:0];
		bd   <= vb;
		bwe  <= 1'b1;
		sum  <= sum + vb;
		blen <= blen + 12'd1;
		ra   <= ra + 10'd1;
		if (~segpos[1]) segpos <= segpos + 2'd1;
		if (~zfill) st <= vlast ? S_SEG : S_SEG1;
		else begin
			// words 88 to 254 are zero; 255 is the signature and the checksum
			vb <= blen == 12'd509 && ~w.cd ? 8'hA5 : blen == 12'd510 && ~w.cd ? 8'd0 - (sum + vb) : 8'h00;
			if (blen == 12'd511) st <= S_FILLED;
		end
	end
	S_FILLED:
		if (w.phase == PH_ONCE) block_io(1'b1, 10'd255);
		else begin
			w.left <= 27'd0;
			w.bpos <= 10'd0;
			w.fill <= alloc != 16'd0 && alloc < {4'd0, blen} ? alloc[11:0] : blen;
			if (cdb[0] == 8'h03) {w.key, w.asc, w.ascq} <= '0;
			st     <= S_CCHUNK;
		end

	// ---- one request to hps_io. It goes out only after the acknowledge of the one before is over. If the image is
	//      changed before it is taken, it is taken back: the sector was meant for the old image.
	S_IO:
		if (mnt[d]) begin
			if (mounting | ~w.cd) st <= S_IDLE;
			else begin w.left <= 27'd0; check(4'h6, 8'h28, 2'd0); end
		end
		else if (~|sd_ack) begin
			if (io_wr) sd_wr[d] <= 1'b1; else sd_rd[d] <= 1'b1;
			st <= S_IO_ACK;
		end
	S_IO_ACK:
		if (sd_ack[d] | mnt[d]) begin
			sd_rd <= 4'h0;
			sd_wr <= 4'h0;
			st    <= sd_ack[d] ? S_IO_WAIT : S_IO;
		end
	S_IO_WAIT: if (~sd_ack[d] & ~h_we) begin ba <= 11'd0; n <= 4'd0; st <= io_ret; end
	default: st <= S_IDLE;
	endcase

	//--------------------------------------------------------------------
	// The host: after the engine, so that a reset has the last word
	//--------------------------------------------------------------------
	if (xfer_in | xfer_out) begin
		pos[ss] <= pos[ss] + 10'd1;
		if (pos[ss] == last[ss]) begin
			drq[ss]     <= 1'b0;
			bsy[ss]     <= 1'b1;
			ev[ss]      <= 1'b1;
			ev_kind[ss] <= wr_q ? EV_OUT : EV_IN;
		end
	end
	if (stb_end & wr_q & s_cs1) begin
		if (s_reg == R_DEV) sel[s_ch] <= din_2[4];
		for (int u = 0; u < 2; u++) if (~bsy[{s_ch, u[0]}]) case (s_reg)
			R_ERR:   r_feat[{s_ch, u[0]}] <= din_2[7:0];
			R_CNT:   r_cnt[{s_ch, u[0]}]  <= din_2[7:0];
			R_SN:    r_sn[{s_ch, u[0]}]   <= din_2[7:0];
			R_CL:    r_cl[{s_ch, u[0]}]   <= din_2[7:0];
			R_CH:    r_ch[{s_ch, u[0]}]   <= din_2[7:0];
			R_DEV:   r_dev[{s_ch, u[0]}]  <= din_2[7:0];
			R_CMD:
				// EXECUTE DEVICE DIAGNOSTIC is for both drives
				if (present[{s_ch, u[0]}] & (u[0] == sel[s_ch] | din_2[7:0] == 8'h90)) begin
					r_cmd[{s_ch, u[0]}]   <= din_2[7:0];
					bsy[{s_ch, u[0]}]     <= 1'b1;
					drq[{s_ch, u[0]}]     <= 1'b0;
					err[{s_ch, u[0]}]     <= 1'b0;
					ev[{s_ch, u[0]}]      <= 1'b1;
					ev_kind[{s_ch, u[0]}] <= din_2[7:0] == 8'h90 ? EV_RST : EV_CMD;
					if (din_2[7:0] == 8'h90) begin hard <= 1'b0; sel[s_ch] <= 1'b0; end
				end
			default: ;
		endcase
	end

	reset_q <= reset;
	for (int c = 0; c < 2; c++) begin
		if (srst_on[c] | reset) begin
			srst[c] <= ~reset;
			sel[c]  <= 1'b0;
			for (int u = 0; u < 2; u++) begin
				bsy[{c[0], u[0]}]  <= 1'b1;
				drq[{c[0], u[0]}]  <= 1'b0;
				err[{c[0], u[0]}]  <= 1'b0;
				ev[{c[0], u[0]}]   <= 1'b0;
				kill[{c[0], u[0]}] <= 1'b1;
			end
		end
		else if ((srst_off[c] & srst[c]) | reset_q) begin
			srst[c] <= 1'b0;
			hard    <= reset_q;
			for (int u = 0; u < 2; u++) begin
				ev[{c[0], u[0]}]      <= 1'b1;
				ev_kind[{c[0], u[0]}] <= EV_RST;
			end
		end
	end

	cd_q <= cd;
	for (int i = 0; i < 4; i++) begin
		if (img_mounted[i]) begin
			mnt[i]    <= 1'b1;
			m_ro[i]   <= img_readonly;
			m_size[i] <= |img_size[63:36] ? 32'hFFFFFFFF : img_size[35:4];
		end
		if (cd[i] != cd_q[i]) mnt[i] <= 1'b1;
	end
end

endmodule
