// Sprinter 2000: CPU, PLD, memories and the glue of the board.
//
// The PLD sees the CPU's outputs CPU_OUT_DELAY clocks (11.9 ns each) after its clock edge, as on the board, where the
// chip's delay decides which memory slot an access gets.

module sprinter
#(
	parameter int CPU_OUT_DELAY = 1,    // 1 or more
	parameter logic [9:0] H0 = 10'd139, // the visible 704 x 288 in the counters of the sync generator:
	                                    // 640 x 256 and a border of 32 and 16
	parameter logic [8:0] V0 = 9'd29
)
(
	input  logic        clk,            // 84 MHz
	input  logic        power_on,       // framework reset: everything
	input  logic        reset,          // reset button
	input  logic        fast_start,
	input  logic        turbo_inv,
	output logic        configured, game, unknown,

	input  logic        rom_wr,         // ROM image, while power_on or reset is held
	input  logic [17:0] rom_wa,
	input  logic  [7:0] rom_wd,
	output logic        rom_busy,

	input  logic        kbd_clk, kbd_dat,   // PS/2 lines of hps_io
	input  logic [24:0] ps2_mouse,
	input  logic  [5:0] joystick,       // Kempston order: fire 2, fire, up, down, left, right
	input  logic        tape,
	output logic        tape_out,

	// images: 0, 1 floppy A, B; 2-5 IDE primary master, slave, secondary master, slave
	input  logic  [3:0] ide_cd,         // the IDE drive is a CD-ROM
	input  logic  [1:0] fdd_wprot,
	input  logic  [6:0] img_mounted,    // 6: CMOS
	input  logic        img_readonly,
	input  logic [63:0] img_size,
	output logic [31:0] fdd_lba, ide_lba,
	output logic  [5:0] fdd_blk_cnt, ide_blk_cnt,
	output logic  [6:0] sd_rd, sd_wr,
	input  logic  [6:0] sd_ack,
	input  logic [13:0] sd_buff_addr,
	input  logic  [7:0] sd_buff_dout,
	output logic  [7:0] fdd_buff_din, ide_buff_din, cmos_buff_din,
	input  logic        sd_buff_wr,
	output logic        led,

	input  logic [64:0] rtc,

	output logic        ce_pix, hsync, vsync, hblank, vblank, de,
	output logic  [7:0] r, g, b8,
	input  logic        clk_aud,        // 56 MHz, same PLL
	input  logic        hq_audio, pcm_smooth, ay_punch, ay_fir, ay_dc,
	input  logic  [1:0] ay_table, ay_stereo,
	input  logic  [2:0] ay_voicing,
	input  logic  [3:0] ay_room,
	output logic signed [15:0] audio_l, audio_r,

	input  logic        isa_adapter,    // the ZX-bus adapter is in ISA slot 1
	input  logic        gs_on,          // with a General Sound on it
	input  logic  [1:0] gs_level,       // 0, +6, -6, -12 dB
	input  logic        DDRAM_BUSY,
	output logic  [7:0] DDRAM_BURSTCNT,
	output logic [28:0] DDRAM_ADDR,
	input  logic [63:0] DDRAM_DOUT,
	input  logic        DDRAM_DOUT_READY,
	output logic        DDRAM_RD,
	output logic [63:0] DDRAM_DIN,
	output logic  [7:0] DDRAM_BE,
	output logic        DDRAM_WE,

	inout  wire  [15:0] SDRAM_DQ,
	output logic [12:0] SDRAM_A,
	output logic  [1:0] SDRAM_BA,
	output logic        SDRAM_DQML, SDRAM_DQMH, SDRAM_nCS, SDRAM_nCAS, SDRAM_nRAS, SDRAM_nWE, SDRAM_CKE, SDRAM_CLK
);

// ---- resets
logic        cmos_busy;
logic        por = 1, soft_reset, reset_out, sdram_ready;
logic  [9:0] rst_cnt = '1;
logic        reload;
always_ff @(posedge clk) begin
	reload <= power_on | reset | soft_reset | ~sdram_ready | cmos_busy;
	if (reload)            rst_cnt <= '1;
	else if (rst_cnt != 0) rst_cnt <= rst_cnt - 10'd1;
end
// The PLD starts at a fixed phase of the sync generator, so that the picture is always at the same place
logic        ce14, hs, vs, sync_h, sync_v, cfg_por;
logic  [9:0] h;
logic  [8:0] v;
always_ff @(posedge clk) if (cfg_por) por <= 1'b1; else if (ce14 & h[4:0] == 0) por <= 1'b0;
wire nreset     = rst_cnt == 0 & (por | ~reset_out);
assign configured = ~por;

// ---- keyboard and mouse: to the SIO of the CPU chip and to the PLD
logic kclk, kdat, mouse;
ps2_line keyboard (.clk, .clk_i(kbd_clk), .dat_i(kbd_dat), .clk_o(kclk), .dat_o(kdat));
ps2_to_msmouse serial_mouse (.clk, .reset(power_on), .ps2_mouse, .txd(mouse));

// ---- CPU. The counters of the chip get 875 kHz from the MAX
logic  [3:0] zcto;
logic        cen14_p, cen14_n, pcen_p, pcen_n, cen_p, cen_n;
assign cen_p = por ? cen14_p : pcen_p;
assign cen_n = por ? cen14_n : pcen_n;

logic [15:0] c_a;
logic  [7:0] c_do, cpu_di;
logic        c_m1, c_mr, c_io, c_rd, c_wr, c_rf, c_halt, c_cs0, c_cs1, onchip, vector_oe, nwait, nint;
z84c15 cpu
(
	.clk, .cen_p, .cen_n, .nPOR(~power_on), .nRESET(nreset),
	.A(c_a), .DI(cpu_di), .DO(c_do), .nM1(c_m1), .nMREQ(c_mr), .nIORQ(c_io), .nRD(c_rd), .nWR(c_wr), .nRFSH(c_rf),
	.nHALT(c_halt), .nBUSACK(), .nWAIT(por | nwait), .nINT(nint), .nNMI(1'b1), .nBUSRQ(1'b1),
	.nCS0(c_cs0), .nCS1(c_cs1), .nWDTOUT(),
	.TRG({zcto[2], {3{h[3]}}}), .ZCTO(zcto), .RxD({mouse, kdat}), .RxC({zcto[0], kclk}), .TxC({zcto[0], kclk}),
	.TxD(), .nRTS(), .nDTR(),
	.PA_in(8'hFF), .PA_out(), .PA_oe(), .PB_in(8'hFF), .PB_out(), .PB_oe(), .IEI(1'b1), .IEO(),
	.onchip, .vector_oe, .ext_phase()
);
assign nint = por | ~int_x;

typedef struct packed {logic [15:0] a; logic [7:0] d; logic m1, mr, io, rd, wr, rf, cs0, cs1;} bus_t;
bus_t pipe[0:CPU_OUT_DELAY];
assign pipe[0] = {c_a, c_do, c_m1, c_mr, c_io, c_rd, c_wr, c_rf, c_cs0, c_cs1};
genvar i;
generate
	for (i = 0; i < CPU_OUT_DELAY; i++) begin : dly
		always_ff @(posedge clk) pipe[i + 1] <= ~nreset ? {24'h0, 8'hFF} : pipe[i];
	end
endgenerate
bus_t b;
assign b = pipe[CPU_OUT_DELAY];

// ---- PLD
logic        ce_f, mc_type, blk_c, double_cas, we_n, cs_rom, cs_fast, cs_cash, cs_isa, wr_awg, pld_oe, int_x, pix_ce, lines_312, rd_kmps;
logic  [2:0] ct;
logic [11:0] ma, row, col;
logic  [1:0] mca;
logic [15:0] ram_q, mdo, mdo_d, md_in, va;
logic [17:14] ra;
logic  [7:0] pld_do, bus, dcpp;
logic  [3:0] v_we;
logic [31:0] v_d, v_q;
pld_top pld
(
	.clk, .por, .game, .ce_f, .ct, .cen_p(pcen_p), .cen_n(pcen_n), .nreset, .reset_out, .int_x,
	.a(b.a), .di(bus), .dout(pld_do), .d_oe(pld_oe), .nio(b.io), .nrd(b.rd), .nwr(b.wr), .nmr(b.mr), .nrf(b.rf), .nm1(b.m1), .nwait,
	.mc_type, .double_cas, .blk_c, .we_out(we_n), .row, .col, .mca, .mdi(ram_q), .mdo, .mdo_d,
	.cs_rom, .cs_cash, .cs_isa, .cs_fast, .ra, .ma, .wr_awg, .wr_dwg(), .rd_kmps, .wr_port(), .turbo(), .md_in, .dcpp,
	.turbo_inv, .kbd_clk(kclk), .kbd_dat(kdat), .tape, .mouse, .sync_h, .sync_v, .tape_out, .blank(), .pix_ce,
	.va, .v_we, .v_d, .v_q, .reset_mute(1'b1), .lvl_a, .lvl_b, .lvl_c, .dac, .dac_l, .dac_r, .dac_step, .dac_rate, .blaster, .beeper,
	.audio_l(board_l), .audio_r(board_r)
);

// ---- video RAM, sync and pixels
generate
	for (i = 0; i < 4; i++) begin : vram
		bram64k lane (.clk, .we(v_we[i]), .a(va), .d(v_d[i * 8 +: 8]), .q(v_q[i * 8 +: 8]));
	end
endgenerate
max_sync sync (.clk, .lines_312, .ce14, .h, .v, .hs, .vs, .sync_h, .sync_v);
logic [23:0] rgb;
assign ce_pix = ce14;
always_ff @(posedge clk) begin
	if (pix_ce) rgb <= v_q[31:8];
	if (por)    rgb <= '0;
	if (ce14) begin
		{r, g, b8} <= rgb;
		hsync <= hs;
		vsync <= vs;
		hblank <= ~(h >= H0 & h < H0 + 10'd704);
		vblank <= ~(v >= V0 & v < (lines_312 ? 9'd309 : V0 + 9'd288));
	end
end

logic  [2:0] ata_reg;
logic  [1:0] fdc_reg;
logic        ide2, ata_cs1, ata_cs3, ata_rd, ata_wr, fdc_rd, fdc_wr, pdos_wr, cmos_as, cmos_rd, cmos_wr, fdd_1440;
max_ctl max
(
	.clk, .ce_r(~ce_f), .reset(por | reload), .ma, .wr_awg, .soft_reset, .ata_reg, .fdc_reg, .ide2, .ata_cs1, .ata_cs3,
	.ata_rd, .ata_wr, .fdc_rd, .fdc_wr, .pdos_wr, .cmos_as, .cmos_rd, .cmos_wr, .fdd_1440, .lines_312
);

// ---- devices on the MD bus. MDO carries the CPU's byte on both halves, or a 16-bit disk word
logic [15:0] ide_q;
logic  [7:0] fdc_q, cmos_q;
logic  [1:0] fdd_led;
logic        intrq, drq, ide_active;
always_comb
	if (ata_rd)        md_in = ide_q;
	else if (fdc_rd)   md_in = {2{fdc_q}};
	else if (cmos_rd)  md_in = {2{cmos_q}};
	else if (~rd_kmps) md_in = {2{intrq, drq, joystick}};
	else               md_in = 16'hFFFF;

// The reset of the drives follows the power supply only: code 2E does not reach them
logic [31:0] ide_c_lba;
logic  [5:0] ide_c_blk_cnt;
logic  [3:0] ide_c_rd, ide_c_wr, ide_c_ack;
logic [13:0] ide_c_buff_addr;
logic  [7:0] ide_c_buff_dout;
logic        ide_c_buff_wr;
ide ide
(
	.clk, .reset(power_on | reset), .ide2, .ata_cs1, .ata_cs3, .ata_reg, .ata_rd, .ata_wr, .din(mdo), .dout(ide_q),
	.cd(ide_cd), .img_mounted(img_mounted[5:2]), .img_readonly, .img_size, .sd_lba(ide_c_lba), .sd_blk_cnt(ide_c_blk_cnt),
	.sd_rd(ide_c_rd), .sd_wr(ide_c_wr), .sd_ack(ide_c_ack), .sd_buff_addr(ide_c_buff_addr), .sd_buff_dout(ide_c_buff_dout), .sd_buff_din(ide_buff_din),
	.sd_buff_wr(ide_c_buff_wr), .active(ide_active)
);
disk_cache disk_cache
(
	.clk, .c_lba(ide_c_lba), .c_blk_cnt(ide_c_blk_cnt), .c_rd(ide_c_rd), .c_wr(ide_c_wr), .c_ack(ide_c_ack), .c_buff_addr(ide_c_buff_addr), .c_buff_dout(ide_c_buff_dout), .c_buff_wr(ide_c_buff_wr), .img_mounted(img_mounted[5:2]), .img_size,
	.sd_lba(ide_lba), .sd_blk_cnt(ide_blk_cnt), .sd_rd(sd_rd[5:2]), .sd_wr(sd_wr[5:2]), .sd_ack(sd_ack[5:2]), .sd_buff_addr,
	.sd_buff_dout, .sd_buff_wr
);
sprinter_fdd fdd
(
	.clk, .reset(por | reload), .fdc_reg, .fdc_rd, .fdc_wr, .pdos_wr, .fdd_1440, .din(mdo[7:0]), .dout(fdc_q), .intrq, .drq,
	.wprot(fdd_wprot), .led(fdd_led), .img_mounted(img_mounted[1:0]), .img_readonly, .img_size, .sd_lba(fdd_lba),
	.sd_blk_cnt(fdd_blk_cnt), .sd_rd(sd_rd[1:0]), .sd_wr(sd_wr[1:0]), .sd_ack(sd_ack[1:0]), .sd_buff_addr, .sd_buff_dout,
	.sd_buff_din(fdd_buff_din), .sd_buff_wr
);
ds12887a rtclock
(
	.clk, .reset(power_on), .as(cmos_as), .rd(cmos_rd), .wr(cmos_wr), .din(mdo[7:0]), .dout(cmos_q), .irq(), .rtc,
	.nv_addr, .nv_we, .nv_din, .nv_dout, .nv_dirty, .nv_write, .nv_saved
);
logic  [6:0] nv_addr;
logic  [7:0] nv_din, nv_dout;
logic        nv_we, nv_dirty, nv_write, nv_saved;
cmos_file battery
(
	.clk, .img_mounted(img_mounted[6]), .img_readonly, .img_size, .sd_rd(sd_rd[6]), .sd_wr(sd_wr[6]), .sd_ack(sd_ack[6]),
	.sd_buff_addr, .sd_buff_dout, .sd_buff_din(cmos_buff_din), .sd_buff_wr,
	.nv_addr, .nv_we, .nv_din, .nv_dout, .nv_dirty, .nv_write, .nv_saved, .busy(cmos_busy)
);
assign de  = ~hblank & ~vblank;
assign led = ide_active | |fdd_led;

pld_config cfg
(
	.clk, .reload, .code_2e(soft_reset), .fast_start, .nmr(b.mr | ~b.rf), .nwr(b.wr), .d(b.d), .por(cfg_por), .game, .unknown, .cen14_p, .cen14_n
);

// ---- memories. Before the configuration the CPU chip selects ROM pages C-F and fast RAM itself
wire         rom_sel  = por ? ~b.cs0 & ~b.mr & b.rf : ~cs_rom;
wire         fast_sel = por ? ~b.cs1 & ~b.mr & b.rf : ~cs_fast;
wire [17:0]  rom_a    = {por ? {2'b11, b.a[15:14]} : ra, b.a[13:0]};
wire [15:0]  fast_a   = {por ? b.a[15:14] : ra[15:14], b.a[13:0]};
logic  [7:0] rom_q, fast_q;

bram64k fastram (.clk, .we(fast_sel & ~b.wr), .a(fast_a), .d(b.d), .q(fast_q));

sdram sdram
(
	.clk, .init(1'b0), .ready(sdram_ready),
	.ce_f, .ct, .idle_slot(mc_type | por), .row(ma), .col, .ga2(col[8]), .lane(mca), .both(double_cas), .block(blk_c),
	.we_n, .d(mdo_d), .q(ram_q),
	.rom_rd(rom_sel & ~b.rd), .rom_a, .rom_q, .nrfsh(b.rf),
	.load_wr(rom_wr), .load_a(rom_wa), .load_d(rom_wd), .load_busy(rom_busy),
	.SDRAM_DQ, .SDRAM_A, .SDRAM_BA, .SDRAM_DQML, .SDRAM_DQMH, .SDRAM_nCS, .SDRAM_nCAS, .SDRAM_nRAS, .SDRAM_nWE, .SDRAM_CKE, .SDRAM_CLK
);

// ---- ISA slots. /RESET does not go to them: BIOS or program use RESET DRV. The reset button clears the card, too
logic        isa_rd, zx_rd, zx_wr, zx_reset, gs_reset;
logic  [7:0] isa_q, zx_a, zx_d, zx_q, gs_q;
isa_bus isa
(
	.clk, .power_on, .slot1_on(isa_adapter), .cs_isa(cs_isa | por), .cs_cash(cs_cash | por), .ra, .a(b.a[13:0]), .d(b.d), .nrd(b.rd), .nwr(b.wr),
	.rd_sel(isa_rd), .q(isa_q), .zx_a, .zx_d, .zx_rd, .zx_wr, .zx_reset, .zx_q
);
wire gs_in = isa_adapter & gs_on;
assign zx_q = gs_in ? gs_q : 8'hFF;
always_ff @(posedge clk) gs_reset <= power_on | reset | ~gs_in | zx_reset;
logic signed [14:0] gs_l, gs_r;
logic        [20:0] gm_a;
logic         [7:0] gm_d, gm_q;
logic               gm_rd, gm_wr, gm_ack;
gs gs
(
	.clk, .reset(gs_reset), .a(zx_a), .d(zx_d), .rd(zx_rd), .wr(zx_wr), .q(gs_q), .out_l(gs_l), .out_r(gs_r),
	.mem_a(gm_a), .mem_d(gm_d), .mem_rd(gm_rd), .mem_wr(gm_wr), .mem_ack(gm_ack), .mem_q(gm_q)
);
gs_mem gs_mem
(
	.clk, .a(gm_a), .d(gm_d), .rd(gm_rd), .wr(gm_wr), .ack(gm_ack), .q(gm_q),
	.DDRAM_BUSY, .DDRAM_BURSTCNT, .DDRAM_ADDR, .DDRAM_DOUT, .DDRAM_DOUT_READY, .DDRAM_RD, .DDRAM_DIN, .DDRAM_BE, .DDRAM_WE
);

// ---- CPU data bus. The CPU holds its data for a while after /WR, the PLD takes them there (PORT_Y, AY)
logic  [2:0] wr_hold;
logic  [7:0] wr_data;
always_ff @(posedge clk) begin
	wr_hold <= {wr_hold[1:0], ~b.wr};
	if (~b.wr) wr_data <= b.d;
end
always_comb
	if (~b.wr)                     bus = b.d;
	else if (|wr_hold & b.rd)      bus = wr_data;
	else if (pld_oe & ~por)        bus = pld_do;
	else if (rom_sel & ~b.rd)      bus = rom_q;
	else if (fast_sel & ~b.rd)     bus = fast_q;
	else if (isa_rd & ~por)        bus = isa_q;
	else                           bus = 8'hFF;
assign cpu_di = bus;

// ---- sound: the words of the board's DAC as they are, or the HQ pipeline
logic  [3:0] lvl_a, lvl_b, lvl_c;
logic [15:0] dac;
logic        dac_l, dac_r, dac_step, blaster, beeper;
logic  [4:0] dac_rate;
logic signed [15:0] board_l, board_r, hq_l, hq_r;
// The card at 0 dB: both DACs of a side at the full level are as loud as a full-scale Covox-Blaster
logic signed [16:0] card_l, card_r;
always_ff @(posedge clk)
	case (gs_level)
		2'd0: {card_l, card_r} <= {17'(gs_l) <<< 1, 17'(gs_r) <<< 1};
		2'd1: {card_l, card_r} <= {17'(gs_l) <<< 2, 17'(gs_r) <<< 2};
		2'd2: {card_l, card_r} <= {17'(gs_l), 17'(gs_r)};
		2'd3: {card_l, card_r} <= {17'(gs_l >>> 1), 17'(gs_r >>> 1)};
	endcase
// HQ off: the card's sample of this moment beside the board's words, new once a sample of the board
logic signed [15:0] raw_l, raw_r;
function automatic logic signed [15:0] add(input logic signed [15:0] x, input logic signed [16:0] y);
	logic signed [17:0] s;
	s   = 18'(x) + 18'(y >>> 1);
	add = s > 18'sd32767 ? 16'sh7FFF : s < -18'sd32768 ? 16'sh8000 : s[15:0];
endfunction
always_ff @(posedge clk) if (dac_r) {raw_l, raw_r} <= {add(board_l, card_l), add(board_r, card_r)};
hq_sprinter hq
(
	.clk_sys(clk), .clk_aud, .reset(power_on), .lvl_a, .lvl_b, .lvl_c, .dac, .dac_l, .dac_r, .dac_step, .dac_rate, .blaster, .beeper, .card_l, .card_r,
	.smooth(pcm_smooth), .dac_table(ay_table), .stereo(ay_stereo), .voicing(ay_voicing), .punch(ay_punch), .fir(ay_fir), .dc_filter(ay_dc),
	 .room(ay_room),
	.out_l(hq_l), .out_r(hq_r)
);
always_ff @(posedge clk_aud) {audio_l, audio_r} <= hq_audio ? {hq_l, hq_r} : {raw_l, raw_r};

endmodule
