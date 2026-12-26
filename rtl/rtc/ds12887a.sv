// DS12887A clock and CMOS RAM.
//
// Multiplexed Intel bus: `as` carries the address, `rd` and `wr` the data; all are levels, active high, and din must
// hold during as and wr. `dout` is good two clocks after the end of `as`.
//
// The clock counts in binary, 24 hours; the registers show it in the format register B asks for (BCD or binary, 12 or
// 24 hours). Register 32h is the century. The host sets the clock with the RTC bus of hps_io until the machine sets it
// itself.
//
// The nv port is for a file with the battery-backed contents (128 bytes): on a write the clock registers, C and D are
// skipped. `nv_dirty` rises when the machine changes a stored byte; nv_saved clears it. The port may work during reset.

module ds12887a #(
	parameter CLK_HZ = 84000000
)(
	input  logic        clk,
	input  logic        reset,          // /RESET pin: interrupt enables and flags only

	input  logic        as, rd, wr,
	input  logic  [7:0] din,
	output logic  [7:0] dout,
	output logic        irq,

	input  logic [64:0] rtc,            // hps_io RTC: BCD, bit 64 toggles with a new value

	input  logic  [6:0] nv_addr,
	input  logic        nv_we,
	input  logic  [7:0] nv_din,
	output logic  [7:0] nv_dout,        // two clocks after nv_addr
	output logic        nv_dirty,
	output logic        nv_write,       // the machine writes a stored byte, also with the same value
	input  logic        nv_saved
);

function automatic [7:0] to_bcd(input [6:0] v);
	logic [6:0] r;
	logic [3:0] t;
	integer i;
	begin
		r = v;
		t = 4'd0;
		for (i = 0; i < 9; i = i + 1) if (r >= 7'd10) begin
			r = r - 7'd10;
			t = t + 4'd1;
		end
		to_bcd = {t, r[3:0]};
	end
endfunction
function automatic [6:0] from_bcd(input [7:0] v);
	from_bcd = {v[7:4], 3'b000} + {2'b00, v[7:4], 1'b0} + {3'b000, v[3:0]};
endfunction

// ---- bus
logic [6:0] addr;
logic       as_q, wr_q, rd_q;
logic [7:0] wdata;
wire        wr_end = wr_q & ~wr;
wire        rd_end = rd_q & ~rd;
wire        is_time = addr == 7'h00 | addr == 7'h02 | addr == 7'h04 | (addr >= 7'h06 & addr <= 7'h09) | addr == 7'h32;
assign      nv_write = wr_end & ~is_time & addr != 7'h0C & addr != 7'h0D;

// ---- registers
logic [6:0] sec, min, year, cent;
logic [4:0] hour, day;
logic [3:0] month;
logic [2:0] dow;                        // 1 = Sunday
logic [7:0] al_s, al_m, al_h;
logic [6:0] ra;                         // DV, RS
logic [7:0] rb;                         // SET PIE AIE UIE SQWE DM 24/12 DSE
logic       pf, af, uf;
wire        dm      = rb[2];
wire        h24     = rb[1];
wire        halted  = rb[7] | ra[6:5] == 2'b11;
assign      irq     = (pf & rb[6]) | (af & rb[5]) | (uf & rb[4]);

// ---- 32768 Hz, and the second made of it
logic [27:0] acc;
wire  [27:0] acc_nx = acc + 28'd32768;
logic        x32;
logic [14:0] div;                       // the divider chain: a second
logic [14:0] pdiv;                      // the periodic output has its own count: a set clock does not move it
always @(posedge clk) begin
	x32 <= acc_nx >= CLK_HZ;
	acc <= acc_nx >= CLK_HZ ? acc_nx - CLK_HZ[27:0] : acc_nx;
end
wire tick = x32 & ~halted & div == 15'd32767;
wire uip  = ~halted & div >= 15'd32760; // 8 periods: 244 us

// the periodic rate: 1 and 2 are 256 and 128 Hz, 3 to 15 are 8192 to 2 Hz
logic pe;
always_comb case (ra[3:0])
	4'd0:    pe = 1'b0;
	4'd1:    pe = &pdiv[6:0];
	4'd2:    pe = &pdiv[7:0];
	4'd3:    pe = &pdiv[1:0];
	4'd4:    pe = &pdiv[2:0];
	4'd5:    pe = &pdiv[3:0];
	4'd6:    pe = &pdiv[4:0];
	4'd7:    pe = &pdiv[5:0];
	4'd8:    pe = &pdiv[6:0];
	4'd9:    pe = &pdiv[7:0];
	4'd10:   pe = &pdiv[8:0];
	4'd11:   pe = &pdiv[9:0];
	4'd12:   pe = &pdiv[10:0];
	4'd13:   pe = &pdiv[11:0];
	4'd14:   pe = &pdiv[12:0];
	default: pe = &pdiv[13:0];
endcase

// ---- formats
wire  [4:0] h12   = hour == 5'd0 ? 5'd12 : hour > 5'd12 ? hour - 5'd12 : hour;
wire  [6:0] h_out = h24 ? {2'b00, hour} : {2'b00, h12};
logic [6:0] tv;
always_comb case (addr)
	7'h00:   tv = sec;
	7'h02:   tv = min;
	7'h04:   tv = h_out;
	7'h06:   tv = {4'd0, dow};
	7'h07:   tv = {2'd0, day};
	7'h08:   tv = {3'd0, month};
	7'h09:   tv = year;
	default: tv = cent;
endcase
wire  [7:0] tf    = dm ? {1'b0, tv} : to_bcd(tv);
wire  [7:0] t_out = {tf[7] | (addr == 7'h04 & ~h24 & hour >= 5'd12), tf[6:0]};

wire  [7:0] w_h   = h24 ? wdata : {1'b0, wdata[6:0]};
wire  [7:0] w_f   = addr == 7'h04 ? w_h : wdata;
wire  [6:0] wv    = dm ? w_f[6:0] : from_bcd(w_f);
wire  [6:0] w_hr  = h24 ? wv : (wv == 7'd12 ? 7'd0 : wv) + (wdata[7] ? 7'd12 : 7'd0);

// alarms are compared in the format of the registers; 11xxxxxx matches always
wire  [7:0] now_s = dm ? {1'b0, sec} : to_bcd(sec);
wire  [7:0] now_m = dm ? {1'b0, min} : to_bcd(min);
wire  [7:0] now_h = (dm ? {1'b0, h_out} : to_bcd(h_out)) | {~h24 & hour >= 5'd12, 7'd0};
wire        alarm = (&al_s[7:6] | al_s == now_s) & (&al_m[7:6] | al_m == now_m) & (&al_h[7:6] | al_h == now_h);

wire        leap  = year[1:0] == 2'd0 & (year != 7'd0 | cent[1:0] == 2'd0);
logic [4:0] mdays;
always_comb case (month)
	4'd2:    mdays = leap ? 5'd29 : 5'd28;
	4'd4, 4'd6, 4'd9, 4'd11: mdays = 5'd30;
	default: mdays = 5'd31;
endcase

// ---- RAM
(* ramstyle = "no_rw_check" *) logic [7:0] ram [0:127];
logic [7:0] ram_q, nv_q;
logic [6:0] nv_a;
wire        ram_we = wr_end & addr >= 7'h0E & addr != 7'h32;
always @(posedge clk) begin
	if (ram_we) ram[addr] <= wdata;
	ram_q <= ram[addr];
end
always @(posedge clk) begin
	if (nv_we & nv_addr >= 7'h0E & nv_addr != 7'h32) ram[nv_addr] <= nv_din;
	nv_q <= ram[nv_addr];
end
always @(posedge clk) begin
	nv_a <= nv_addr;
	case (nv_a)
		7'h01:   nv_dout <= al_s;
		7'h03:   nv_dout <= al_m;
		7'h05:   nv_dout <= al_h;
		7'h0A:   nv_dout <= {1'b0, ra};
		7'h0B:   nv_dout <= rb;
		7'h00, 7'h02, 7'h04, 7'h06, 7'h07, 7'h08, 7'h09, 7'h0C, 7'h0D, 7'h32: nv_dout <= 8'h00;
		default: nv_dout <= nv_q;
	endcase
end

logic host_q, host_new, owned, upd;
always @(posedge clk) begin
	as_q <= as;
	wr_q <= wr;
	rd_q <= rd;
	if (as) addr  <= din[6:0];
	if (wr) wdata <= din;

	if (~rd) case (addr)
		7'h01:   dout <= al_s;
		7'h03:   dout <= al_m;
		7'h05:   dout <= al_h;
		7'h0A:   dout <= {uip, ra};
		7'h0B:   dout <= rb;
		7'h0C:   dout <= {irq, pf, af, uf, 4'h0};
		7'h0D:   dout <= 8'h80;
		default: dout <= is_time ? t_out : ram_q;
	endcase

	// reading C clears the flags that were read
	if (rd_end & addr == 7'h0C) begin
		if (dout[6]) pf <= 1'b0;
		if (dout[5]) af <= 1'b0;
		if (dout[4]) uf <= 1'b0;
	end

	// ---- the clock
	if (ra[6:5] == 2'b11) begin
		div  <= 15'd16384;              // the first update comes half a second after the release
		pdiv <= 15'd0;
	end else if (x32) begin
		pdiv <= pdiv + 15'd1;
		if (pe) pf <= 1'b1;
		if (~halted) div <= div + 15'd1;
	end
	upd <= tick;
	if (tick) begin
		sec <= sec + 7'd1;
		if (sec >= 7'd59) begin
			sec <= 7'd0;
			min <= min + 7'd1;
			if (min >= 7'd59) begin
				min  <= 7'd0;
				hour <= hour + 5'd1;
				if (hour >= 5'd23) begin
					hour <= 5'd0;
					dow  <= dow == 3'd7 ? 3'd1 : dow + 3'd1;
					day  <= day + 5'd1;
					if (day >= mdays) begin
						day   <= 5'd1;
						month <= month + 4'd1;
						if (month >= 4'd12) begin
							month <= 4'd1;
							year  <= year + 7'd1;
							if (year >= 7'd99) begin
								year <= 7'd0;
								cent <= cent >= 7'd99 ? 7'd0 : cent + 7'd1;
							end
						end
					end
				end
			end
		end
	end
	if (upd) begin
		uf <= 1'b1;
		if (alarm) af <= 1'b1;
	end

	// ---- the host
	host_q <= rtc[64];
	if (host_q != rtc[64]) host_new <= 1'b1;
	if (host_new & ~tick) begin
		host_new <= 1'b0;
		if (~owned & ~halted & rtc[47:40] < 8'h70) begin   // years 70-99: a host without the time, it stands in 1970
			sec   <= from_bcd(rtc[7:0]);
			min   <= from_bcd(rtc[15:8]);
			hour  <= 5'(from_bcd(rtc[23:16]));
			day   <= 5'(from_bcd(rtc[31:24]));
			month <= 4'(from_bcd(rtc[39:32]));
			year  <= from_bcd(rtc[47:40]);
			dow   <= rtc[50:48] + 3'd1;
			cent  <= 7'd20;
		end
	end

	// ---- writes
	if (wr_end) begin
		case (addr)
			7'h00: sec   <= wv;
			7'h01: al_s  <= wdata;
			7'h02: min   <= wv;
			7'h03: al_m  <= wdata;
			7'h04: hour  <= w_hr[4:0];
			7'h05: al_h  <= wdata;
			7'h06: dow   <= wv[2:0];
			7'h07: day   <= wv[4:0];
			7'h08: month <= wv[3:0];
			7'h09: year  <= wv;
			7'h0A: ra    <= wdata[6:0];
			7'h0B: begin
				rb <= wdata;
				if (wdata[7] & ~rb[7]) rb[4] <= 1'b0;   // SET clears UIE
			end
			7'h32: cent  <= wv;
			default:;
		endcase
		if (is_time) owned <= 1'b1;
	end
	if (nv_saved) nv_dirty <= 1'b0;
	if (nv_write) nv_dirty <= 1'b1;
	if (nv_we) case (nv_addr)
		7'h01: al_s <= nv_din;
		7'h03: al_m <= nv_din;
		7'h05: al_h <= nv_din;
		7'h0A: ra   <= nv_din[6:0];
		7'h0B: rb   <= {1'b0, nv_din[6:0]};
		default:;
	endcase

	if (reset) begin
		rb[6:3] <= 4'd0;
		{pf, af, uf} <= 3'd0;
	end
end

integer i;
initial begin
	for (i = 0; i < 128; i = i + 1) ram[i] = 8'h00;
	{sec, min, hour, al_s, al_m, al_h, pf, af, uf, acc, x32, div, pdiv} = '0;
	{as_q, wr_q, rd_q, addr, host_q, host_new, owned, upd, nv_dirty} = '0;
	day = 5'd1;
	month = 4'd1;
	year = 7'd0;
	cent = 7'd20;
	dow = 3'd7;                         // 1 January 2000 was a Saturday
	ra = 7'h26;
	rb = 8'h02;
end

endmodule
