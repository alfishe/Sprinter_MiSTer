// Z84C15 SIO, asynchronous mode only (Zilog Z80 SIO technical manual). addr: bit 1 channel B, bit 0 control.
//
// Not built: synchronous modes, SDLC, CRC, external/status interrupts (CTS, DCD and SYNC read inactive).
// Clock and data inputs must be synchronous to clk.

module z84_sio
(
	input  logic       clk,
	input  logic       nRESET,
	input  logic       nM1,

	input  logic       rd_stb,
	input  logic       wr_stb,
	input  logic [1:0] addr,
	input  logic [7:0] din,
	output logic [7:0] dout,

	input  logic [1:0] rxd,        // 0 = channel A, 1 = channel B
	input  logic [1:0] rxc,
	input  logic [1:0] txc,
	output logic [1:0] txd,
	output logic [1:0] nRTS,
	output logic [1:0] nDTR,

	output logic [3:0] ip,         // A receive, A transmit, B receive, B transmit: the order on the chain
	output logic [7:0] vector[4],
	output logic       reti_cmd,   // "return from interrupt" written to channel A
	output logic [1:0] ch_reset    // channel reset command
);

logic [7:0] d[2];
logic [7:0] wr2;
logic       sav;                   // WR1 bit 2 of channel B: status affects vector
logic [1:0] sav_ch, special, rx_ip, tx_ip, reti;
logic [7:0] wr2_ch[2];

assign wr2 = wr2_ch[1];
assign sav = sav_ch[1];
assign reti_cmd = reti[0];

// Requests are frozen during M1, from the clock after its start: a character completed on that edge still counts
logic [3:0] ip_held;
logic       m1_q;
assign ip = m1_q ? ip_held : {tx_ip[1], rx_ip[1], tx_ip[0], rx_ip[0]};
always_ff @(posedge clk) begin
	m1_q    <= ~nM1;
	ip_held <= nRESET ? ip : 4'd0;
end

function automatic logic [7:0] vec(input logic [7:0] base, input logic status, input logic [2:0] code);
	vec = status ? {base[7:4], code, base[0]} : base;
endfunction
assign vector[0] = vec(wr2, sav, {2'b11, special[0]});
assign vector[1] = vec(wr2, sav, 3'b100);
assign vector[2] = vec(wr2, sav, {2'b01, special[1]});
assign vector[3] = vec(wr2, sav, 3'b000);

wire [7:0] rr2 = rx_ip[0] ? vector[0] : tx_ip[0] ? vector[1] : rx_ip[1] ? vector[2] : tx_ip[1] ? vector[3] : vec(wr2, sav, 3'b011);

genvar i;
generate for (i = 0; i < 2; i++) begin : ch
	z84_sio_ch c
	(
		.clk, .nRESET,
		.rd(rd_stb && addr[1] == i), .wr(wr_stb && addr[1] == i), .control(addr[0]), .din, .dout(d[i]),
		.rr2, .int_pending(i == 0 && (|rx_ip || |tx_ip)),
		.rxd(rxd[i]), .rxc(rxc[i]), .txc(txc[i]), .txd(txd[i]), .nRTS(nRTS[i]), .nDTR(nDTR[i]),
		.wr2(wr2_ch[i]), .sav(sav_ch[i]), .rx_ip(rx_ip[i]), .tx_ip(tx_ip[i]), .special(special[i]), .reti(reti[i]), .ch_reset(ch_reset[i])
	);
end endgenerate

assign dout = d[addr[1]];

endmodule


module z84_sio_ch
(
	input  logic       clk,
	input  logic       nRESET,
	input  logic       rd,
	input  logic       wr,
	input  logic       control,
	input  logic [7:0] din,
	output logic [7:0] dout,
	input  logic [7:0] rr2,
	input  logic       int_pending,

	input  logic       rxd,
	input  logic       rxc,
	input  logic       txc,
	output logic       txd,
	output logic       nRTS,
	output logic       nDTR,

	output logic [7:0] wr2,
	output logic       sav,
	output logic       rx_ip,
	output logic       tx_ip,
	output logic       special,
	output logic       reti,
	output logic       ch_reset
);

// ---- write registers
logic [2:0] ptr;
logic [7:0] wr1, wr3, wr4, wr5;
wire  [2:0] cmd      = din[5:3];
wire        wr_ctl   = wr & control;
wire        wr0      = wr_ctl & (ptr == 0);
wire        rst      = ~nRESET | ch_reset;
assign      ch_reset = wr0 & (cmd == 3'd3);
assign      reti     = wr0 & (cmd == 3'd7);
assign      sav      = wr1[2];
assign      nRTS     = ~wr5[1];
assign      nDTR     = ~wr5[7];

always_ff @(posedge clk) begin
	if (~nRESET) wr2 <= '0;
	else if (wr_ctl && ptr == 3'd2) wr2 <= din;   // survives a channel reset

	if (rst) begin
		ptr <= '0;
		{wr1, wr3, wr4, wr5} <= '0;
	end
	else if (control & (rd | wr)) begin
		ptr <= wr0 ? din[2:0] : 3'd0;
		if (wr)
			case (ptr)
				3'd1: wr1 <= din;
				3'd3: wr3 <= din;
				3'd4: wr4 <= din;
				3'd5: wr5 <= din;
				default: ;
			endcase
	end
end

// ---- clock divider, shared by both directions
wire       async    = |wr4[3:2];
wire       par_en   = wr4[0];
wire       par_even = wr4[1];
logic [6:0] div_m1;                // clocks per bit - 1
always_comb
	case (wr4[7:6])
		2'd0: div_m1 = 7'd0;
		2'd1: div_m1 = 7'd15;
		2'd2: div_m1 = 7'd31;
		2'd3: div_m1 = 7'd63;
	endcase

function automatic logic [3:0] bits(input logic [1:0] sel);
	case (sel)
		2'd0: bits = 4'd5;
		2'd1: bits = 4'd7;
		2'd2: bits = 4'd6;
		2'd3: bits = 4'd8;
	endcase
endfunction

logic rxc_d, txc_d;
always_ff @(posedge clk) {rxc_d, txc_d} <= {rxc, txc};
wire rx_tick = rxc & ~rxc_d;
wire tx_tick = ~txc & txc_d;

// ---- receiver
typedef enum logic [1:0] {RX_IDLE, RX_START, RX_DATA, RX_STOP} rx_state_t;
rx_state_t  rx_state;
logic [6:0] rx_cnt;
logic [3:0] rx_left;
logic [8:0] rx_sh;
logic       rx_armed;              // the line has been high since the last character

wire  [3:0] rx_bits  = bits(wr3[7:6]);
wire  [3:0] rx_total = rx_bits + {3'd0, par_en};
wire        rx_sample = rx_tick & (rx_cnt == 0);
wire        rx_done   = rx_sample & (rx_state == RX_STOP);
wire  [8:0] rx_right  = rx_sh >> (4'd9 - rx_total);
wire  [8:0] rx_ones   = 9'h1FF << rx_total;
wire  [7:0] rx_char   = rx_right[7:0] | rx_ones[7:0];    // a short character carries its parity bit, then ones
wire        rx_par    = par_en & ((^rx_right) == par_even);

always_ff @(posedge clk) begin
	if (rst | ~wr3[0] | ~async) begin
		rx_state <= RX_IDLE;
		rx_cnt   <= '0;
		rx_armed <= 1'b0;
	end
	else begin
		// the level counts without a clock: a keyboard gives none between its frames
		if (rx_state == RX_IDLE & rxd) rx_armed <= 1'b1;
		if (rx_tick) begin
			if (rx_cnt != 0) rx_cnt <= rx_cnt - 1'd1;
			case (rx_state)
				RX_IDLE:
					if (~rxd & rx_armed) begin
						rx_left <= rx_total;
						if (div_m1 == 0) rx_state <= RX_DATA;
						else begin
							rx_state <= RX_START;
							rx_cnt   <= (div_m1 >> 1);
						end
					end
				RX_START:
					if (rx_sample) begin
						if (rxd) rx_state <= RX_IDLE;          // a spike is not a start bit
						else     rx_state <= RX_DATA;
						rx_cnt   <= div_m1;
					end
				RX_DATA:
					if (rx_sample) begin
						rx_sh   <= {rxd, rx_sh[8:1]};
						rx_left <= rx_left - 1'd1;
						rx_cnt  <= div_m1;
						if (rx_left == 1) rx_state <= RX_STOP;
					end
				RX_STOP:
					if (rx_sample) begin
						rx_state <= RX_IDLE;
						rx_armed <= rxd;
					end
			endcase
		end
	end
end

// ---- receive FIFO: three characters with their error flags
logic [7:0] fifo[3];
logic [2:0] f_ovr, f_par, f_frm;
logic [1:0] count;
logic [7:0] last;
logic       ovr, par;              // RR1 latches, cleared by Error Reset
wire        frm = (count != 0) & f_frm[0];
wire  [1:0] rx_mode = wr1[4:3];
wire        hold = (rx_mode == 2'd1) & (ovr | frm);
wire        pop  = rd & ~control & (count != 0) & ~hold;
wire        err_reset = wr0 & (cmd == 3'd6);

logic first_armed, first_ip;
wire  [1:0] n = count - {1'b0, pop};       // characters left after this clock's read

always_ff @(posedge clk) begin
	if (rst) begin
		count <= '0;
		last  <= 8'hFF;
		{f_ovr, f_par, f_frm, ovr, par, first_armed, first_ip} <= '0;
	end
	else begin
		if (err_reset) begin
			ovr      <= 1'b0;
			par      <= 1'b0;
			f_frm[0] <= 1'b0;
		end

		if (rd & ~control) begin
			first_ip <= 1'b0;
			if (count != 0) last <= fifo[0];
		end
		if (pop) begin
			fifo[0] <= fifo[1];
			fifo[1] <= fifo[2];
			f_ovr   <= {1'b0, f_ovr[2:1]};
			f_par   <= {1'b0, f_par[2:1]};
			f_frm   <= {1'b0, f_frm[2:1]};
			count   <= count - 1'd1;
			if (count > 1) begin
				if (f_ovr[1]) ovr <= 1'b1;
				if (f_par[1]) par <= 1'b1;
			end
		end

		if (rx_done) begin
			if (n == 2'd3) begin
				// The new character replaces the newest one and carries the overrun flag
				fifo[2]  <= rx_char;
				f_ovr[2] <= 1'b1;
				f_par[2] <= rx_par;
				f_frm[2] <= ~rxd;
			end
			else begin
				fifo[n]  <= rx_char;
				f_ovr[n] <= 1'b0;
				f_par[n] <= rx_par;
				f_frm[n] <= ~rxd;
				count    <= n + 1'd1;
				if (n == 0 && rx_par) par <= 1'b1;
				if (first_armed && rx_mode == 2'd1) begin
					first_armed <= 1'b0;
					first_ip    <= 1'b1;
				end
			end
		end

		if ((wr_ctl && ptr == 3'd1 && din[4:3] == 2'd1) || (wr0 && cmd == 3'd4)) first_armed <= 1'b1;
	end
end

// Mode 1: first character or an error; 2: every character, parity errors are special; 3: every character
assign special = (rx_mode != 0) & (ovr | frm | (par & (rx_mode == 2'd2)));
always_comb
	case (rx_mode)
		2'd0: rx_ip = 1'b0;
		2'd1: rx_ip = first_ip | special;
		default: rx_ip = count != 0;
	endcase

// ---- transmitter
logic [7:0] tx_buf;
logic       tx_full, tx_busy;
logic [7:0] tx_cnt;                // clocks left in the bit
logic [3:0] tx_left;
logic [9:0] tx_sh;                 // start, data, parity; ones follow as stop bits
logic       tx_line;
wire  [3:0] tx_bits = bits(wr5[6:5]);
wire  [7:0] tx_data = tx_buf & (8'hFF >> (4'd8 - tx_bits));
wire        tx_par  = (^tx_data) ^ ~par_even;
wire  [7:0] stop_m1 = wr4[3:2] == 2'd1 ? {1'b0, div_m1} :
                      wr4[3:2] == 2'd2 ? {1'b0, div_m1} + {2'b0, div_m1[6:1]} + 8'd1 : {div_m1, 1'b1};
wire        tx_load = tx_tick & tx_full & wr5[3] & async & (~tx_busy | (tx_cnt == 0 & tx_left == 0));

assign txd = tx_line & ~wr5[4];

always_ff @(posedge clk) begin
	if (rst) begin
		{tx_full, tx_busy, tx_ip} <= '0;
		tx_line <= 1'b1;
		tx_cnt  <= '0;
		tx_left <= '0;
	end
	else begin
		if (tx_tick & tx_busy) begin
			if (tx_cnt != 0) tx_cnt <= tx_cnt - 1'd1;
			else if (tx_left != 0) begin
				tx_line <= tx_left == 1 ? 1'b1 : tx_sh[0];
				tx_sh   <= {1'b1, tx_sh[9:1]};
				tx_left <= tx_left - 1'd1;
				tx_cnt  <= tx_left == 1 ? stop_m1 : {1'b0, div_m1};
			end
			else tx_busy <= 1'b0;
		end
		if (tx_load) begin
			tx_busy <= 1'b1;
			tx_line <= 1'b0;
			tx_cnt  <= {1'b0, div_m1};
			tx_sh   <= par_en ? ((10'h3FF << (tx_bits + 1'd1)) | ({9'd0, tx_par} << tx_bits) | {2'd0, tx_data})
			                  : ((10'h3FF << tx_bits) | {2'd0, tx_data});
			tx_left <= tx_bits + {3'd0, par_en} + 4'd1;   // data, parity, stop
			tx_full <= 1'b0;
			if (wr1[1]) tx_ip <= 1'b1;
		end
		if (wr0 && cmd == 3'd5) tx_ip <= 1'b0;
		if (wr & ~control) begin
			tx_buf  <= din;
			tx_full <= 1'b1;
			tx_ip   <= 1'b0;
		end
		if (wr_ctl && ptr == 3'd1 && ~din[1]) tx_ip <= 1'b0;
	end
end

// ---- read registers
logic brk, underrun;
always_ff @(posedge clk) begin
	if (rst) begin
		brk      <= 1'b0;
		underrun <= 1'b1;
	end
	else begin
		if (rxd) brk <= 1'b0;
		else if (rx_done && rx_right == 0) brk <= 1'b1;
		if (wr0 && din[7:6] == 2'd3) underrun <= 1'b0;
	end
end

always_comb begin
	if (~control) dout = (count != 0) ? fifo[0] : last;
	else
		case (ptr)
			3'd0: dout = {brk, underrun, 3'b000, ~tx_full, int_pending, count != 0};
			3'd1: dout = {1'b0, frm, ovr, par, 3'b000, ~tx_busy & ~tx_full};
			3'd2: dout = rr2;
			default: dout = 8'h00;
		endcase
end

endmodule
