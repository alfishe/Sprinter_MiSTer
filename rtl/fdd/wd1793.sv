// ====================================================================
//
//  WD1793 (KR1818VG93) floppy disk controller
//
//  Command decoding and the register file follow wd1793.sv of the ZX-Spectrum core:
//  Copyright (C) 2007,2008 Viacheslav Slavinsky
//  Copyright (C) 2016 Sorgelig
//
//  This program is free software; you can redistribute it and/or modify it
//  under the terms of the GNU General Public License as published by the Free
//  Software Foundation; either version 2 of the License, or (at your option)
//  any later version.
//
//  This program is distributed in the hope that it will be useful, but WITHOUT
//  ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or
//  FITNESS FOR A PARTICULAR PURPOSE.  See the GNU General Public License for
//  more details.
//
//  You should have received a copy of the GNU General Public License along
//  with this program; if not, write to the Free Software Foundation, Inc.,
//  51 Franklin Street, Fifth Floor, Boston, MA 02110-1301 USA.
//
// ====================================================================
//
// The chip works on the byte stream of a turning track (fdd_image.sv): it looks for address marks, checks the ID field
// and the CRC, and takes or gives one byte per byte cell, whether the CPU is ready or not.

module wd1793 #(
	parameter UNIT = 42000,             // clocks in 0.5 ms: the timer unit at a chip clock of 2 MHz
	parameter HOLD = 1512               // clocks a command with nothing to do stays busy (18 us)
)(
	input  logic        clk,
	input  logic        mr,             // master reset, active high
	input  logic        fast,           // chip clock: 0 = 1 MHz, 1 = 2 MHz

	input  logic        rd, wr,         // strobes, active high; a write is taken at the end of the strobe
	input  logic  [1:0] a,
	input  logic  [7:0] din,
	output logic  [7:0] dout,           // latched at the start of rd
	output logic        drq, intrq,

	output logic        step,           // one clock
	output logic        dirc,           // 1 = to the center
	output logic        hld,
	output logic        rg, wg,
	input  logic        hlt, ready, tr00, ip, wprt,  // active high
	input  logic        fm,             // single density selected: no MFM mark is recognized

	// the track under the head
	input  logic        cell_end,       // a byte cell has just passed
	input  logic  [7:0] raw,            // its byte
	input  logic        mark_id, mark_data,          // the byte is an address mark after A1 A1 A1
	output logic        need,           // the command needs the sector data of this track
	output logic        stepping,       // a Type I command is moving the head

	// write side: a byte of sector `w_sec` (from 0), and the end of the sector
	input  logic  [4:0] geo_spt,
	input  logic  [1:0] geo_n,
	input  logic  [6:0] geo_cyl,        // cylinder under the head
	input  logic        geo_ok,         // the medium takes a format at this density
	output logic        we, w_done,
	output logic  [4:0] w_sec,
	output logic  [8:0] w_ofs,
	output logic  [7:0] w_byte
);

function automatic [15:0] crc16(input [15:0] c, input [7:0] d);
	integer i;
	begin
		crc16 = c ^ {d, 8'h00};
		for (i = 0; i < 8; i = i + 1) crc16 = crc16[15] ? {crc16[14:0], 1'b0} ^ 16'h1021 : {crc16[14:0], 1'b0};
	end
endfunction
localparam [15:0] CRC_A1 = 16'hCDB4;    // the CRC after A1 A1 A1

localparam [4:0]
	S_IDLE    = 5'd0,  S_HOLD    = 5'd1,  S_DONE    = 5'd2,  S_T1_LOOP = 5'd3,
	S_T1_STEP = 5'd4,  S_T1_RATE = 5'd5,  S_T1_VER  = 5'd6,  S_SETTLE  = 5'd7,
	S_HLT     = 5'd8,  S_SEARCH  = 5'd9,  S_DAM     = 5'd10, S_RD      = 5'd11,
	S_RD_CRC  = 5'd12, S_WR_GAP  = 5'd13, S_WR      = 5'd14, S_WR_CRC  = 5'd15,
	S_RADR    = 5'd16, S_LAST    = 5'd17, S_RT_IP   = 5'd18, S_RT      = 5'd19,
	S_WT_IP   = 5'd20, S_WT      = 5'd21;

logic  [4:0] state;
logic  [7:0] cmd, tr, sr, dr;
logic        st1;                       // the status register has its Type I form
logic        crcerr, seekerr, rnf, lost, rectype, wperr;
logic        irq_now;                   // I3: INTRQ stays until the next Force Interrupt
logic  [2:0] irq_on;
wire         busy = state != S_IDLE;

wire is_t1  = ~cmd[7];
wire is_wr  = cmd[7:5] == 3'b101;
wire is_ra  = cmd[7:4] == 4'hC;
wire is_rt  = cmd[7:4] == 4'hE;
wire is_wt  = cmd[7:4] == 4'hF;

// bus
logic rd_q, wr_q, ip_q, ready_q;
logic [1:0] a_q;
logic [7:0] d_q;
wire  rd_start = rd & ~rd_q;
wire  wr_end   = wr_q & ~wr;
wire  ip_edge  = ip & ~ip_q;
wire  force_cmd = d_q[7:4] == 4'hD;
wire  wr_cmd   = wr_end & a_q == 2'd0;
wire  wr_dr    = wr_end & a_q == 2'd3;
wire  rd_dr    = rd_start & a == 2'd3;

wire [7:0] status = st1 ? {~ready, wprt, hld & hlt, seekerr, crcerr, tr00, ip, busy}
                        : {~ready, wperr, rectype, rnf, crcerr, lost, drq, busy};

// chip timer: units of 0.5 ms at 2 MHz, 1 ms at 1 MHz
logic [16:0] presc;
logic  [4:0] units;
wire  [17:0] presc_nx = presc + (fast ? 18'd2 : 18'd1);
wire         unit_end = presc_nx >= 2 * UNIT;
wire         tmr_end  = unit_end & units == 5'd1;

function automatic [4:0] rate(input [1:0] r);
	case (r)
		2'd0: rate = 5'd6;
		2'd1: rate = 5'd12;
		2'd2: rate = 5'd20;
		default: rate = 5'd30;
	endcase
endfunction

// ID field reader: runs under every search
logic  [2:0] id_cnt;                    // 1-6: the byte the head is on
logic  [7:0] id_c, id_h, id_r;
logic  [1:0] id_n;
logic [15:0] crc;
wire  [15:0] crc_nx = crc16(crc, raw);
wire         m_id   = cell_end & mark_id   & ~fm;
wire         m_data = cell_end & mark_data & ~fm;
wire         id_end = cell_end & id_cnt == 3'd6;
wire         id_ok  = crc_nx == 16'h0000;

logic  [2:0] revs;                      // index pulses in this search
logic  [3:0] idle_ip;
logic  [9:0] cnt;
logic [10:0] hold;
wire   [9:0] len = 10'd128 << id_n;     // 128 to 512; 1024 does not occur on the supported media
wire         id_match = id_c == tr & id_r == sr & (~cmd[1] | id_h == {7'd0, cmd[3]});
logic        ra_run;

// write track
logic        wt_first, wt_crc2, wt_lit, wt_sync, wt_id, wt_dat, wt_have;
logic  [1:0] wt_i;
logic  [7:0] wt_r;
logic        wt_good;
wire   [7:0] new_b = wr_dr ? d_q : drq ? 8'h00 : dr;       // a byte the CPU did not bring is written as zero

assign rg   = state == S_SEARCH | state == S_DAM | state == S_RD | state == S_RD_CRC | state == S_RADR | state == S_RT;
assign wg   = state == S_WR | state == S_WR_CRC | state == S_WT;
assign need = (state == S_DAM) | (state == S_RD) | (state == S_RD_CRC) | (state == S_WR_GAP) | wg |
              (state == S_RT) | (state == S_RT_IP) | (state == S_WT_IP);
assign stepping = state == S_T1_LOOP | state == S_T1_STEP | state == S_T1_RATE;

always_ff @(posedge clk) begin
	rd_q <= rd;
	wr_q <= wr;
	ip_q <= ip;
	ready_q <= ready;
	step <= 1'b0;
	we <= 1'b0;
	w_done <= 1'b0;
	if (wr) begin
		a_q <= a;
		d_q <= din;
	end

	if (rd_start) case (a)
		2'd0: dout <= status;
		2'd1: dout <= tr;
		2'd2: dout <= sr;
		2'd3: dout <= dr;
	endcase

	// timer
	if (unit_end) begin
		presc <= 17'd0;
		if (units != 5'd0) units <= units - 5'd1;
	end else presc <= presc_nx[16:0];

	// ID reader and CRC
	if (cell_end) begin
		crc <= (mark_id | mark_data) ? crc16(CRC_A1, raw) : crc_nx;
		if (id_cnt != 3'd0) id_cnt <= id_cnt == 3'd6 ? 3'd0 : id_cnt + 3'd1;
		case (id_cnt)
			3'd1: id_c <= raw;
			3'd2: id_h <= raw;
			3'd3: id_r <= raw;
			3'd4: id_n <= raw[1:0];
			default:;
		endcase
		if (m_id & state != S_WT) id_cnt <= 3'd1;   // under Write Track the old track is gone
	end

	// interrupts
	if (rd_start & a == 2'd0 & ~irq_now) intrq <= 1'b0;
	if ((irq_on[0] & ready & ~ready_q) | (irq_on[1] & ~ready & ready_q) | (irq_on[2] & ip_edge)) intrq <= 1'b1;

	// DR: the CPU side. A new byte of the disk in the same clock comes later in this block and wins
	if (rd_dr | wr_dr) drq <= 1'b0;
	if (wr_dr) dr <= d_q;
	if (wr_end & ~busy) begin
		if (a_q == 2'd1) tr <= d_q;
		if (a_q == 2'd2) sr <= d_q;
	end

	if (ip_edge) revs <= revs + 3'd1;

	// the head is lifted after 15 turns without a command
	if (busy | ~hld) idle_ip <= 4'd0;
	else if (ip_edge) begin
		idle_ip <= idle_ip + 4'd1;
		if (idle_ip == 4'd14) hld <= 1'b0;
	end

	case (state)
		S_IDLE:;

		S_HOLD: if (hold == 11'd0) state <= S_DONE; else hold <= hold - 11'd1;

		S_DONE: begin
			state <= S_IDLE;
			intrq <= 1'b1;
		end

		// ---- Type I
		S_T1_LOOP:
			if (tr == dr) begin
				// 255 pulses and no TR00: a Restore gives up
				if (cmd[7:4] == 4'h0) begin
					seekerr <= cmd[2];
					state   <= S_DONE;
				end else state <= S_T1_VER;
			end else begin
				dirc  <= dr > tr;
				state <= S_T1_STEP;
			end
		S_T1_STEP:
			if (tr00 & ~dirc) begin
				tr    <= 8'h00;
				state <= S_T1_VER;
			end else begin
				step  <= 1'b1;
				if (cmd[7:5] == 3'd0) tr <= dirc ? tr + 8'd1 : tr - 8'd1;
				units <= rate(cmd[1:0]);
				presc <= 17'd0;
				state <= S_T1_RATE;
			end
		S_T1_RATE: if (tmr_end) state <= cmd[7:5] == 3'd0 ? S_T1_LOOP : S_T1_VER;
		S_T1_VER:
			if (cmd[2]) begin
				hld   <= 1'b1;
				units <= 5'd30;
				presc <= 17'd0;
				state <= S_SETTLE;
			end else begin
				hold  <= HOLD[10:0];
				state <= S_HOLD;
			end

		S_SETTLE: if (tmr_end) state <= S_HLT;
		S_HLT: if (hlt) begin
			revs   <= 3'd0;
			id_cnt <= 3'd0;
			ra_run <= 1'b0;
			if (is_wr & wprt) begin
				wperr <= 1'b1;
				state <= S_DONE;
			end
			else if (is_wt) state <= S_WT_IP;
			else if (is_rt) state <= S_RT_IP;
			else if (is_ra) state <= S_RADR;
			else state <= S_SEARCH;
		end

		// ---- the ID search of a verify, Read Sector and Write Sector
		S_SEARCH: begin
			if (id_end & (is_t1 ? id_c == tr : id_match)) begin
				crcerr <= ~id_ok;
				cnt    <= 10'd0;
				if (id_ok) state <= is_t1 ? S_DONE : is_wr ? S_WR_GAP : S_DAM;
			end
			if (ip_edge & revs == 3'd4) begin
				if (is_t1) seekerr <= 1'b1; else rnf <= 1'b1;
				state <= S_DONE;
			end
		end

		S_DAM: if (cell_end) begin
			cnt <= cnt + 10'd1;
			if (m_data) begin
				rectype <= raw == 8'hF8;
				cnt     <= 10'd0;
				state   <= S_RD;
			end else if (cnt == 10'd43) state <= S_SEARCH;
		end
		S_RD: if (cell_end) begin
			dr  <= raw;
			drq <= 1'b1;
			if (drq & ~rd_dr) lost <= 1'b1;
			cnt <= cnt + 10'd1;
			if (cnt == len - 10'd1) begin
				cnt   <= 10'd0;
				state <= S_RD_CRC;
			end
		end
		S_RD_CRC: if (cell_end) begin
			cnt <= cnt + 10'd1;
			if (cnt[0]) begin
				revs <= 3'd0;
				if (crc_nx != 16'h0000) begin
					crcerr <= 1'b1;
					state  <= S_DONE;
				end else if (cmd[4]) begin
					sr    <= sr + 8'd1;
					state <= S_SEARCH;
				end else state <= S_DONE;
			end
		end

		// ---- Write Sector: the cells after the ID field are 22 of gap, 12 of sync, 3 x A1, the mark
		S_WR_GAP: if (cell_end) begin
			cnt <= cnt + 10'd1;
			if (cnt == 10'd1) drq <= 1'b1;
			if (cnt == 10'd9 & drq & ~wr_dr) begin
				lost  <= 1'b1;
				drq   <= 1'b0;
				state <= S_DONE;
			end
			if (cnt == 10'd37) begin
				we     <= 1'b1;
				w_sec  <= sr[4:0] - 5'd1;
				w_ofs  <= 9'd0;
				w_byte <= new_b;
				drq    <= 1'b1;
				cnt    <= 10'd1;
				state  <= S_WR;
			end
		end
		S_WR: if (cell_end) begin
			cnt <= cnt + 10'd1;
			if (cnt == len) begin
				cnt   <= 10'd0;
				state <= S_WR_CRC;
			end else begin
				we     <= 1'b1;
				w_ofs  <= cnt[8:0];
				w_byte <= new_b;
				if (drq & ~wr_dr) lost <= 1'b1;
				drq    <= cnt != len - 10'd1;
			end
		end
		S_WR_CRC: if (cell_end) begin
			cnt <= cnt + 10'd1;
			if (cnt == 10'd1) begin
				w_done <= 1'b1;
				revs   <= 3'd0;
				if (cmd[4]) begin
					sr    <= sr + 8'd1;
					state <= S_SEARCH;
				end else state <= S_DONE;
			end
		end

		// ---- Read Address: the next ID field, whatever it is
		S_RADR: begin
			if (m_id) ra_run <= 1'b1;
			else if (ra_run & cell_end) begin
				dr  <= raw;
				drq <= 1'b1;
				if (drq & ~rd_dr) lost <= 1'b1;
				if (id_end) begin
					sr     <= id_c;
					crcerr <= ~id_ok;
					state  <= S_LAST;
				end
			end
			if (ip_edge & revs == 3'd4 & ~ra_run) begin
				rnf   <= 1'b1;
				state <= S_DONE;
			end
		end
		S_LAST: if (cell_end) state <= S_DONE;

		// ---- Read Track, Write Track: from index to index
		S_RT_IP: if (ip_edge) state <= S_RT;
		S_RT: begin
			if (cell_end) begin
				dr  <= raw;
				drq <= 1'b1;
				if (drq & ~rd_dr) lost <= 1'b1;
			end
			if (ip_edge) state <= S_DONE;
		end
		S_WT_IP: if (ip_edge) begin
			{wt_crc2, wt_lit, wt_sync, wt_id, wt_dat, wt_have} <= 6'd0;
			if (drq & ~wr_dr) begin
				lost  <= 1'b1;
				drq   <= 1'b0;
				state <= S_DONE;
			end else state <= S_WT;
		end
		S_WT: begin
			if (cell_end) begin
				if (wt_crc2) wt_crc2 <= 1'b0;
				else begin
					if (drq & ~wr_dr) lost <= 1'b1;
					drq     <= 1'b1;
					wt_lit  <= 1'b0;
					wt_sync <= 1'b0;
					if (wt_dat) begin
						// a sector the image has: its data goes there
						we     <= wt_good;
						w_sec  <= wt_r[4:0] - 5'd1;
						w_ofs  <= cnt[8:0];
						w_byte <= new_b == 8'hF5 ? 8'hA1 : new_b == 8'hF6 ? 8'hC2 : new_b;
						cnt    <= cnt + 10'd1;
						if (new_b == 8'hF7) begin   // the CRC in the middle of the data: a broken sector
							we      <= 1'b0;
							wt_crc2 <= 1'b1;
							wt_lit  <= 1'b1;
						end
						if (cnt == len - 10'd1 | new_b == 8'hF7) begin
							wt_dat <= 1'b0;
							w_done <= wt_good;
						end
					end else if (~wt_lit & new_b == 8'hF7) begin
						wt_crc2 <= 1'b1;
						wt_lit  <= 1'b1;
						wt_have <= wt_id;
						wt_id   <= 1'b0;
					end else if (~wt_lit & new_b == 8'hF5) wt_sync <= 1'b1;
					else if (wt_sync & new_b == 8'hFE) begin
						wt_id   <= 1'b1;
						wt_i    <= 2'd0;
						wt_have <= 1'b0;
						wt_good <= geo_ok & ~fm;
					end else if (wt_sync & new_b[7:2] == 6'b111110) begin
						wt_dat  <= wt_have;
						wt_have <= 1'b0;
						cnt     <= 10'd0;
					end else if (wt_id) begin
						wt_i <= wt_i + 2'd1;
						case (wt_i)
							2'd0: if (new_b != {1'b0, geo_cyl}) wt_good <= 1'b0;
							2'd1:;
							2'd2: begin
								wt_r <= new_b;
								if (new_b == 8'd0 | new_b > {3'd0, geo_spt}) wt_good <= 1'b0;
							end
							2'd3: begin
								id_n <= new_b[1:0];
								if (new_b != {6'd0, geo_n}) wt_good <= 1'b0;
							end
						endcase
					end
				end
			end
			if (ip_edge) begin
				w_done <= wt_dat & wt_good;
				drq    <= 1'b0;
				state  <= S_DONE;
			end
		end
		default: state <= S_IDLE;
	endcase

	// ---- commands
	if (wr_cmd & force_cmd) begin
		if (busy) begin
			if (state == S_WR | state == S_WR_CRC | (state == S_WT & wt_dat & wt_good)) w_done <= 1'b1;
		end else begin
			st1 <= 1'b1;
			{crcerr, seekerr} <= 2'b00;
		end
		state   <= S_IDLE;
		drq     <= 1'b0;
		step    <= 1'b0;
		we      <= 1'b0;
		irq_on  <= d_q[2:0];
		irq_now <= d_q[3];
		if (d_q[3])       intrq <= 1'b1;
		else if (~irq_now) intrq <= 1'b0;            // as every write of a command; the one of D8 needs one more
	end
	else if (wr_cmd & ~busy) begin
		cmd    <= d_q;
		drq    <= 1'b0;
		irq_on <= 3'd0;
		if (~irq_now) intrq <= 1'b0;
		{crcerr, seekerr, rnf, lost, rectype, wperr} <= 6'd0;
		st1 <= ~d_q[7];
		if (~d_q[7]) begin
			hld <= d_q[3];
			casez (d_q[6:4])
				3'b000: begin
					tr    <= 8'hFF;
					dr    <= 8'h00;
					state <= S_T1_LOOP;
				end
				3'b001: state <= S_T1_LOOP;
				default: begin
					if (d_q[6]) dirc <= ~d_q[5];
					if (d_q[4]) tr <= (d_q[6] ? ~d_q[5] : dirc) ? tr + 8'd1 : tr - 8'd1;
					state <= S_T1_STEP;
				end
			endcase
		end else if (~ready) begin
			hold  <= HOLD[10:0];
			state <= S_HOLD;
		end else begin
			hld   <= 1'b1;
			units <= 5'd30;
			presc <= 17'd0;
			state <= d_q[2] ? S_SETTLE : S_HLT;
			if (d_q[7:4] == 4'hF) begin
				// Write Track asks for its first byte at once
				if (wprt) begin
					wperr <= 1'b1;
					hold  <= HOLD[10:0];
					state <= S_HOLD;
				end else drq <= 1'b1;
			end
		end
	end

	if (mr) begin
		// the Restore the chip runs after a reset ends at once: the drive is not selected while the head is up
		state <= S_HOLD;
		hold  <= HOLD[10:0];
		cmd   <= 8'h03;
		tr    <= 8'h00;
		sr    <= 8'h01;
		dr    <= 8'h00;
		st1   <= 1'b1;
		{hld, dirc, drq, intrq, irq_now} <= 5'd0;
		irq_on <= 3'd0;
		{crcerr, seekerr, rnf, lost, rectype, wperr} <= 6'd0;
		{step, we, w_done} <= {2'b00, state == S_WR};
	end
end

endmodule
