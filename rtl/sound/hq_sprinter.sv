// HQ audio: the pipeline of the ZX Spectrum core behind the sources of the Sprinter's PLD.
//
// clk_sys side: the levels of the three AY channels, the PCM sample of each side and the beeper, once per sample of the
// board (218.75 kHz, 384 clocks of 84 MHz). What the CPU writes straight to the Covox or the beeper may change inside a
// sample: these are averaged over it instead of being caught once, so their edges keep their exact times.
// clk_aud side: 56 MHz from the same PLL, 256 clocks a sample.

module hq_sprinter
(
	input  logic        clk_sys, clk_aud, reset,

	input  logic  [3:0] lvl_a, lvl_b, lvl_c,
	input  logic [15:0] dac,            // offset binary
	input  logic        dac_l, dac_r,   // the board takes the left / right sample; dac_r ends the period
	input  logic        dac_step,       // a new Blaster sample from the next period on, for dac_rate + 1 periods
	input  logic  [4:0] dac_rate,
	input  logic        blaster,        // dac switches between the sides: take the samples as they are
	input  logic        beeper,
	input  logic signed [20:0] card_l, card_r,  // cards in the ISA slots, 32768 = as loud as a full-scale Blaster

	input  logic        smooth,         // straight lines between Blaster samples instead of steps
	input  logic  [1:0] dac_table,      // 0 Sprinter, 1 AY, 2 YM
	input  logic  [1:0] stereo,         // 0 ABC, 1 ACB, 2 mono, 3 board
	input  logic  [2:0] voicing,
	input  logic        punch, fir, dc_filter,
	input  logic  [3:0] room,

	output logic signed [15:0] out_l, out_r
);

// ---- one record a sample
logic signed [15:0] s_now, s_left, now_l, now_r, was_l, was_r;
logic        [15:0] ph, inc;
logic               step;
logic signed [16:0] d_l, d_r;
logic signed [33:0] ip_l, ip_r;
logic signed [24:0] acc, c_l, c_r;
logic         [8:0] acc_b, c_b;
logic signed [29:0] acc_cl, acc_cr, c_cl, c_cr;
logic        [11:0] c_lvl;
logic               tgl = 0;
assign s_now = {~dac[15], dac[14:0]};
// Steps of a slow sample rate leave images of the bass between half the rate and 20 kHz, where no later filter may cut.
// A line from the last sample to this one over the periods of a sample weakens them by the square of f / rate.
always_comb
	case (dac_rate)                                    // 65536 / periods
		5'd13: inc = 16'd4681;   5'd9: inc = 16'd6554;   5'd27: inc = 16'd2341;  5'd19: inc = 16'd3277;
		5'd6:  inc = 16'd9362;   5'd4: inc = 16'd13107;  5'd3:  inc = 16'd16384; 5'd1:  inc = 16'd32768;
		default: inc = 16'd0;
	endcase
assign d_l = 17'(now_l) - 17'(was_l);
assign d_r = 17'(now_r) - 17'(was_r);
function automatic logic signed [24:0] x384_f(input logic signed [33:0] v);   // v is 65536 x a sample
	x384_f = 25'((36'(v) + (36'(v) <<< 1)) >>> 9);
endfunction
function automatic logic signed [24:0] x384(input logic signed [15:0] v);
	x384 = 25'($signed({v, 8'd0})) + 25'($signed({v, 7'd0}));
endfunction
always_ff @(posedge clk_sys) begin
	if (dac_l) s_left <= s_now;
	step   <= (step | dac_step) & blaster;
	if (dac_r) begin
		step <= dac_step & blaster;
		if (step | ~blaster) begin
			{was_l, was_r} <= {now_l, now_r};
			{now_l, now_r} <= {s_left, s_now};
			ph <= '0;
		end else ph <= ph + inc;
	end
	ip_l <= 34'($signed({was_l, 16'd0})) + 34'(d_l * $signed({1'b0, ph}));
	ip_r <= 34'($signed({was_r, 16'd0})) + 34'(d_r * $signed({1'b0, ph}));
	if (dac_r) begin
		tgl   <= ~tgl;
		c_l   <= ~blaster ? acc : smooth ? x384_f(ip_l) : x384(s_left);
		c_r   <= ~blaster ? acc : smooth ? x384_f(ip_r) : x384(s_now);
		c_b   <= acc_b;
		c_lvl <= {lvl_a, lvl_b, lvl_c};
		acc   <= 25'(s_now);
		acc_b <= 9'(beeper);
		{c_cl, c_cr}     <= {acc_cl, acc_cr};
		{acc_cl, acc_cr} <= {30'(card_l), 30'(card_r)};
	end else begin
		acc   <= acc + 25'(s_now);
		acc_cl <= acc_cl + 30'(card_l);
		acc_cr <= acc_cr + 30'(card_r);
		if (acc_b != '1) acc_b <= acc_b + 9'(beeper);
	end
end

// ---- to clk_aud: the record stands still for a whole sample after its toggle
(* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED" *) logic [2:0] t_s;
logic         [1:0] rst_s = '1;
logic         [7:0] n;
logic               fresh, ce, ce_gen;
logic signed [30:0] pcm_l, pcm_r;
logic         [8:0] beep;
logic        [11:0] lvl;
wire rst = rst_s[1];
wire take = t_s[2] ^ t_s[1];
always_ff @(posedge clk_aud) begin
	rst_s <= {rst_s[0], reset};
	t_s   <= {t_s[1:0], tgl};
	fresh <= take;
	if (take) begin
		{beep, lvl} <= {c_b, c_lvl};
		pcm_l <= 31'(c_l) + 31'(c_cl);
		pcm_r <= 31'(c_r) + 31'(c_cr);
		n <= '0;
	end else if (n != '1) n <= n + 8'd1;
	ce_gen <= fresh;
	ce     <= n[3:0] == 0 & (fresh | n[7:4] != 0);
end

// ---- AY: DAC, stereo, DC blocker, 20 kHz FIR, voicing, punch, room
logic        [31:0] da, db, dc, mix_l, mix_r, room_l, room_r;
logic signed [31:0] dc_l, dc_r, fir_l, fir_r, vo_l, vo_r, pu_l, pu_r, ay_l, ay_r;
logic signed [31:0] dcf_ql, dcf_qr, fir_ql, fir_qr;
logic               fir_v, fir_qv, ay_v;
// without the DC filter its usual mean, a quarter, goes out instead; the master has a DC filter of its own
assign dc_l  = dc_filter ? dcf_ql : $signed(mix_l) - 32'sh0400_0000;
assign dc_r  = dc_filter ? dcf_qr : $signed(mix_r) - 32'sh0400_0000;
assign fir_v = fir ? fir_qv : ce_gen;
assign fir_l = fir ? fir_ql : dc_l;
assign fir_r = fir ? fir_qr : dc_r;
ay_dac dac_a (.clk(clk_aud), .mode(dac_table), .level(lvl[11:8]), .value(da));
ay_dac dac_b (.clk(clk_aud), .mode(dac_table), .level(lvl[7:4]),  .value(db));
ay_dac dac_c (.clk(clk_aud), .mode(dac_table), .level(lvl[3:0]),  .value(dc));
ay_stereo_mixer mixer
(
	.clk(clk_aud), .ce(ce_gen), .stereo_mode(stereo), .ch_a(da), .ch_b(db), .ch_c(dc), .out_left(mix_l), .out_right(mix_r)
);
ay_dc_filter dcf_l (.clk(clk_aud), .ce(ce_gen), .reset(rst), .in_sample(mix_l), .out_sample(dcf_ql));
ay_dc_filter dcf_r (.clk(clk_aud), .ce(ce_gen), .reset(rst), .in_sample(mix_r), .out_sample(dcf_qr));
ay_fir_decimator firl
	(.clk(clk_aud), .ce_in(ce_gen), .reset(rst), .in_sample(dc_l), .out_valid(fir_qv), .out_sample(fir_ql));
ay_fir_decimator firr
	(.clk(clk_aud), .ce_in(ce_gen), .reset(rst), .in_sample(dc_r), .out_valid(), .out_sample(fir_qr));

logic [105:0] v_sr;                     // voicing takes up to 72 clocks, punch 18, room 5
always_ff @(posedge clk_aud) begin
	v_sr <= rst ? '0 : {v_sr[104:0], fir_v};
	ay_v <= v_sr[105];
	if (v_sr[105]) {ay_l, ay_r} <= {room_l, room_r};
end
ay_voicing voice
(
	.clk(clk_aud), .ce(fir_v), .reset(rst), .preset(voicing), .in_left(fir_l), .in_right(fir_r), .out_left(vo_l), .out_right(vo_r)
);
ay_punch_enhancer punch_i
(
	.clk(clk_aud), .ce(v_sr[74]), .reset(rst), .enable(punch), .preset(1'b0), .in_left(vo_l), .in_right(vo_r),
	.out_left(pu_l), .out_right(pu_r)
);
ay_room_crossfeed room_i
(
	.clk(clk_aud), .ce(v_sr[98]), .reset(rst), .enable(room != 0), .room_level(room), .in_left(pu_l), .in_right(pu_r),
	.out_left(room_l), .out_right(room_r)
);

hq_mix master
(
	.clk(clk_aud), .reset(rst), .ce, .ce_gen, .ay_valid(ay_v), .ay_l, .ay_r, .pcm_l, .pcm_r, .beep, .out_l, .out_r
);

endmodule
