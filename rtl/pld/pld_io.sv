// Sprinter PLD: keyboard, mouse, AY, Covox-Blaster and the registers and multiplexers around them (SP2_ACEX.TDF).
//
// Rules of the transcription: pld_dcp. di must keep the byte of a write until one 42 MHz clock after /WR: the AY latches
// it there. The pins kbd_clk .. mouse must be synchronous to clk; they are sampled every 0.57 us, like the XA latch.

module pld_io
(
	input  logic        clk,            // 84 MHz
	input  logic        ce_r,
	input  logic        por,            // at least 34 clk
	input  logic        game,           // the Game configuration has no AY, beeper and mouse
	input  logic        nreset,
	input  logic        nres,           // DECODE./RES

	input  logic  [5:0] ct,
	input  logic  [5:0] cth,
	input  logic        ctv8,
	input  logic        intt,           // SVIDEO.INTT, rises for the frame interrupt

	// CPU bus and the decoder
	input  logic [15:0] a,              // the CPU's address, not the accelerator's
	input  logic  [7:0] di, di_q,
	input  logic        nio, nwr, nm1,
	input  logic        niom, niowr,
	input  logic  [7:0] dcpp,
	input  logic        typ0,           // bit 0 of the port table's type
	input  logic  [7:0] page,
	input  logic [15:0] mdo,
	input  logic        mc_write, cas,
	input  logic        acc_dir1,
	input  logic        key_int_ena,    // ALL_MODE bits 0 and 3

	// board
	input  logic        kbd_clk, kbd_dat,       // PS/2
	input  logic        tape,
	input  logic        mouse,                  // serial, 1 = idle

	// port reads
	output logic  [7:0] keys,           // KEY/KEMS: matrix, tape or Kempston mouse
	output logic  [7:0] kemps,
	output logic  [7:0] ay_do,

	output logic        turbo_hand,     // F12 toggles; 1 after /RESET
	output logic        vga_switch,     // Shift+F12 toggles; 1 after /RESET
	output logic        kb_reset,       // 0: Ctrl+Alt+Del, about one line
	output logic        int_x,          // 1: /INT to the CPU
	output logic  [7:0] border,         // 2-0 colour, 3 tape out, 4 beeper
	output logic  [7:0] hold,           // place of the picture
	output logic  [7:0] rgmod,          // 0 screen page, 1 screen off
	output logic  [9:0] mouse_x, mouse_y,

	output logic  [3:0] lvl_a, lvl_b, lvl_c,
	input  logic        reset_mute,     // see pld_cbl
	output logic [15:0] dac,
	output logic        dac_l, dac_r, dac_step, blaster,
	output logic  [4:0] dac_rate,          // these for the HQ output, see pld_cbl
	output logic signed [15:0] audio_l, audio_r     // 218.75 kHz
);

// ---- registers behind ports
logic sel_border, sel_hold, sel_rgmod, niowr_q;
wire  iowr_end = niowr & ~niowr_q;
logic [7:0] border_q, hold_q, rgmod_q;
assign border = iowr_end & sel_border ? di_q : border_q;
assign hold   = ~nres   ? 8'h77 : iowr_end & sel_hold  ? di_q : hold_q;
assign rgmod  = ~nreset ? 8'h00 : iowr_end & sel_rgmod ? di_q : rgmod_q;
always_ff @(posedge clk) begin
	niowr_q <= niowr;
	if (por) begin
		{sel_border, sel_hold, sel_rgmod, border_q, rgmod_q} <= '0;
		hold_q  <= 8'h77;
	end else begin
		if (ce_r) begin
			sel_border <= {dcpp[7:4], dcpp[2:0]} == 7'b1100_010;
			sel_rgmod  <= {dcpp[7:4], dcpp[2:0]} == 7'b1100_101;
			sel_hold   <= dcpp == 8'hCB;
		end
		{border_q, hold_q, rgmod_q} <= {border, hold, rgmod};
	end
end

// ---- XA latch: slow inputs, taken at the end of CT 1 of every second slot
logic kbd_cc, kbd_dd, tape_in, mouse_d;
always_ff @(posedge clk)
	if (por) {kbd_cc, kbd_dd, tape_in, mouse_d} <= '0;
	else if (ce_r & ct[2:0] == 3'd1 & ~ct[3]) {kbd_cc, kbd_dd, tape_in, mouse_d} <= {kbd_clk, kbd_dat, tape, mouse};

// ---- keyboard
logic key_io, krf, kb_f12, kb_ctrl, kb_alt, kb_sh, kb_int;
logic [5:0] kbo;
always_ff @(posedge clk)
	if (por) {key_io, krf} <= '0;
	else if (ce_r) begin
		if (ct[2:1] == 2'b11) key_io <= nio | ~nm1;
		if (ct[0])            krf    <= ct[2] | ~key_io;
	end

pld_kbd kbd
(
	.clk, .ce_r, .por, .line(cth[5]), .kbd_cc, .kbd_dd, .nrf(krf), .nio(key_io), .a(a[15:8]), .int_ena(key_int_ena),
	.kbo, .kb_reset, .kb_f12, .kb_ctrl, .kb_alt, .kb_sh, .kb_int
);

logic f12_q, turbo_q, vga_q;
wire  f12 = kb_f12 & ~f12_q;                        // two lines after the key
assign turbo_hand = ~nreset | (turbo_q ^ (f12 & ~kb_sh & ~kb_ctrl & ~kb_alt));
assign vga_switch = ~nreset | (vga_q   ^ (f12 &  kb_sh & ~kb_ctrl & ~kb_alt));
always_ff @(posedge clk)
	if (por) {f12_q, turbo_q, vga_q} <= 3'b111;
	else     {f12_q, turbo_q, vga_q} <= {kb_f12, turbo_hand, vga_switch};

// ---- mouse
logic [1:0] mouse_k;
pld_mouse mouse_rx (.clk, .ce_r, .por, .line(cth[5]), .mouse_d, .out_x(mouse_x), .out_y(mouse_y), .out_k(mouse_k));

always_comb begin
	case ({a[10], a[8]})
		2'b01:   kemps = mouse_x[7:0];
		2'b11:   kemps = ~mouse_y[7:0];
		default: kemps = {6'h3F, ~mouse_k[0], ~mouse_k[1]};
	endcase
	if (game) kemps = 8'hFF;
end

// ---- AY
logic sel90, sel91, a_wr, d_wr;
logic [9:0] ay_l, ay_r, ch_l, ch_r;
logic [7:0] ay_q;
logic [3:0] ch_a, ch_b, ch_c;
assign ay_do = ay_q | {8{game}};
assign {ay_l, ay_r, lvl_a, lvl_b, lvl_c} = {ch_l, ch_r, ch_a, ch_b, ch_c} & {32{~game}};
wire  a_wr_d = niom | nwr | ~sel90;
always_ff @(posedge clk)
	if (por) {sel90, sel91, a_wr, d_wr} <= '0;
	else if (ce_r) begin
		sel90 <= dcpp == 8'h90;
		sel91 <= dcpp == 8'h91;
		a_wr  <= a_wr_d;
		d_wr  <= niom | nwr | ~sel91;
	end

pld_ay ay
(
	.clk, .ce_r, .por, .nreset, .ay_t({cth[2:0], ct}), .d_wr, .a_wr, .a_wr_d, .d(di), .beeper(border[4]),
	.dout(ay_q), .lvl_a(ch_a), .lvl_b(ch_b), .lvl_c(ch_c), .ch_l, .ch_r
);

// ---- Covox-Blaster
logic half, ncbl_int, ncbl_int_p;
pld_cbl cbl
(
	.clk, .ce_r, .por, .nreset, .reset_mute, .ct, .cth(cth[1:0]), .nio, .nm1, .niowr, .dcpp, .page, .a(a[15:8]), .di, .di_q, .mdo,
	.mc_write, .cas, .acc_dir1, .ay_l, .ay_r, .blaster, .half, .ncbl_int, .ncbl_int_p, .dac, .dac_l, .dac_r, .dac_step, .dac_rate,
	.audio_l, .audio_r
);

assign keys = typ0 ? kemps : {blaster ? half : kbo[5], tape_in, blaster & ctv8, kbo[4:0]};

// ---- interrupt: frame or keyboard byte, until acknowledged or 9 to 18 us long; Blaster until acknowledged. A pending
// Blaster interrupt holds the other one back
logic src_q, fr_q, iv1, iv2_q, cth2_q;
wire  src   = intt & kb_int;
wire  cth2r = cth[2] & ~cth2_q;
wire  iv2   = cth2r ? iv1 : iv2_q;
wire  inta  = ~(nio | nm1);
wire  req   = fr_q & ~(src & ~src_q);
wire  nfr   = inta | ~iv2 | req;                    // 0: requested
assign int_x = ~nfr | ~ncbl_int;
always_ff @(posedge clk) begin
	src_q  <= src;
	cth2_q <= cth[2];
	if (por) begin
		{iv1, iv2_q} <= '0;
		fr_q <= 1'b1;
	end else begin
		fr_q   <= nfr;
		iv2_q  <= iv2;
		if (cth2r) iv1 <= (inta | ~iv2_q | req) & ncbl_int_p;   // int_x before this edge
	end
end

endmodule
