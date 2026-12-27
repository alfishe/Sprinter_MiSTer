//============================================================================
//
//  Sprinter 2000 for MiSTer
//
//  This program is free software; you can redistribute it and/or modify it
//  under the terms of the GNU General Public License as published by the Free
//  Software Foundation; either version 3 of the License, or (at your option)
//  any later version.
//
//  This program is distributed in the hope that it will be useful, but WITHOUT
//  ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or
//  FITNESS FOR A PARTICULAR PURPOSE.  See the GNU General Public License for
//  more details.
//
//============================================================================

module emu
(
	`include "sys/emu_ports.vh"
);

assign ADC_BUS  = 'Z;
assign USER_OUT = '1;
assign {UART_RTS, UART_TXD, UART_DTR} = 0;
assign {SD_SCK, SD_MOSI, SD_CS} = 'Z;
assign DDRAM_CLK = clk_sys;

assign VGA_F1 = 0;
assign VGA_SCALER    = 0;
assign VGA_DISABLE   = 0;
assign HDMI_FREEZE   = 0;
assign HDMI_BLACKOUT = 0;
assign HDMI_BOB_DEINT = 0;

assign LED_POWER = 0;
assign LED_DISK  = 0;
assign BUTTONS   = 0;

`include "build_id.v"
localparam CONF_STR = {
	"Sprinter;;",
	"-;",
	"S0,IMGTRDIMA,Floppy A;",
	"S1,IMGTRDIMA,Floppy B;",
	"-;",
	"SC2,VHDIMGISO,IDE 1 master;",
	"SC3,VHDIMGISO,IDE 1 slave;",
	"SC4,ISOBINVHDIMG,IDE 2 master;",
	"SC5,ISOBINVHDIMG,IDE 2 slave;",
	"SC6,NVMSAV,CMOS;",
	"-;",

	"P1,Video;",
	"P1-;",
	"P1O[4:3],Aspect Ratio,Original,Full Screen,[ARC1],[ARC2];",
	"P1O[6:5],Scandoubler Fx,None,HQ2x,CRT 25%,CRT 50%;",
	"P1-;",
	"P1O[7],Vertical Crop,Auto,No;",
	"P1O[15:14],Scale,Narrower HV-Integer,Wider HV-Integer,V-Integer,Normal;",

	"P2,Audio;",
	"P2-;",
	"P2O[31:30],Stereo Mix,none,25%,50%,100%;",
	"P2-;",
	"P2O[16],HQ Audio,On,Off;",
	"D0P2O[17],HQ PCM Smoothing,On,Off;",
	"D0P2O[20:19],HQ AY Stereo,Sprinter,ABC,ACB,Mono;",
	"D0P2O[22:21],HQ AY DAC,Sprinter,AY8910,YM2149;",
	"D0P2O[23],HQ Punch,On,Off;",
	"D0P2O[24],HQ FIR,On,Off;",
	"D0P2O[25],HQ DC Filter,On,Off;",
	"D0P2O[29:26],HQ Room,9dB,Off,15dB,14dB,13dB,12dB,6dB,3dB,2dB,1dB;",
	"D0P2O[34:32],HQ Voicing,Classic,Flat,Headphones,Warm,TV,Small Speaker;",

	"P3,Drives;",
	"P3-;",
	"P3O[12],Floppy A,Writable,Protected;",
	"P3O[13],Floppy B,Writable,Protected;",
	"P3-;",
	"P3O[8],IDE 1 master,Hard disk,CD-ROM;",
	"P3O[9],IDE 1 slave,Hard disk,CD-ROM;",
	"P3O[10],IDE 2 master,CD-ROM,Hard disk;",
	"P3O[11],IDE 2 slave,Hard disk,CD-ROM;",

	"P4,Expansion;",
	"P4-;",
	"P4O[35],ISA Slot 1,ZX-Bus Adapter,Empty;",
	"D1P4O[36],General Sound,2 MB,Off;",
	"D2P4O[38:37],General Sound Level,0dB,+6dB,-6dB,-12dB;",
	"P4-;",
	"P4O[39],ISA Slot 2,MoonSound,Empty;",
	"D3P4O[41:40],MoonSound Level,0dB,+6dB,-6dB,-12dB;",
	"D3P4FC1,ROM,Load Wave ROM;",

	"-;",
	"FC0,ROM,Load BIOS;",
	"O[1],Fast start,Off,On;",
	"O[2],Turbo switch,On,Off;",
	"-;",
	"R[0],Reset and close OSD;",
	"J,Fire,Fire 2;",
	"V,v",`BUILD_DATE
};

wire   [1:0] buttons;
wire [127:0] status;
wire         ioctl_download, ioctl_wr, rom_busy, wave_busy;
wire  [15:0] ioctl_index;
wire  [26:0] ioctl_addr;
wire   [7:0] ioctl_dout;
wire         kbd_clk, kbd_dat;
wire  [24:0] ps2_mouse;
wire  [31:0] joystick_0;
wire  [64:0] RTC;

wire   [6:0] img_mounted, sd_rd, sd_wr, sd_ack;
wire         img_readonly, sd_buff_wr;
wire  [63:0] img_size;
wire  [31:0] fdd_lba, ide_lba;
wire   [5:0] fdd_blk_cnt, ide_blk_cnt;
wire  [13:0] sd_buff_addr;
wire   [7:0] sd_buff_dout, fdd_buff_din, ide_buff_din, cmos_buff_din;
wire  [31:0] sd_lba[7];
wire   [5:0] sd_blk_cnt[7];
wire   [7:0] sd_buff_din[7];
assign sd_lba[6]      = 32'd0;
assign sd_blk_cnt[6]  = 6'd0;
assign sd_buff_din[6] = cmos_buff_din;
genvar i;
generate
	for (i = 0; i < 6; i = i + 1) begin : slots
		assign sd_lba[i]      = i < 2 ? fdd_lba      : ide_lba;
		assign sd_blk_cnt[i]  = i < 2 ? fdd_blk_cnt  : ide_blk_cnt;
		assign sd_buff_din[i] = i < 2 ? fdd_buff_din : ide_buff_din;
	end
endgenerate

wire         forced_scandoubler;
wire  [21:0] gamma_bus;

hps_io #(.CONF_STR(CONF_STR), .PS2DIV(5600), .VDNUM(7)) hps_io
(
	.clk_sys,
	.HPS_BUS,
	.EXT_BUS(),
	.gamma_bus,
	.forced_scandoubler,

	.buttons,
	.status,
	.status_menumask({12'd0, status[39], status[35] | status[36], status[35], status[16]}),

	.ioctl_download,
	.ioctl_index,
	.ioctl_wr,
	.ioctl_addr,
	.ioctl_dout,
	.ioctl_wait(rom_busy | wave_busy),

	.ps2_kbd_clk_out(kbd_clk),
	.ps2_kbd_data_out(kbd_dat),
	.ps2_kbd_clk_in(1'b1),
	.ps2_kbd_data_in(1'b1),
	.ps2_mouse,
	.joystick_0,
	.RTC,

	.img_mounted,
	.img_readonly,
	.img_size,
	.sd_lba,
	.sd_blk_cnt,
	.sd_rd,
	.sd_wr,
	.sd_ack,
	.sd_buff_addr,
	.sd_buff_dout,
	.sd_buff_din,
	.sd_buff_wr
);

wire clk_sys, clk_aud, clk_opl, pll_locked;
pll pll
(
	.refclk(CLK_50M),
	.rst(0),
	.outclk_0(clk_sys),
	.outclk_1(clk_aud),
	.outclk_2(clk_opl),
	.locked(pll_locked)
);

// Without a BIOS there is nothing to run
reg  rom_loaded = 0;
wire rom_download  = ioctl_download & ioctl_index == 0;
wire wave_download = ioctl_download & (ioctl_index[5:0] == 1 | ioctl_index == 16'h40);   // menu or boot1.rom
always @(posedge clk_sys) if (rom_download) rom_loaded <= 1;

reg power_on = 1;
always @(posedge clk_sys) power_on <= RESET | ~pll_locked | rom_download | ~rom_loaded;

wire signed [15:0] audio_l, audio_r;
wire        configured, disk_led, ce_pix, hs, vs, hbl, vbl;
wire  [7:0] rx, gx, bx;
sprinter sprinter
(
	.clk(clk_sys),
	.power_on,
	.reset(status[0] | buttons[1]),
	.fast_start(status[1]),
	.turbo_inv(status[2]),
	.configured,
	.game(),
	.unknown(),

	.rom_wr(ioctl_wr & rom_download),
	.rom_wa(ioctl_addr[17:0]),
	.rom_wd(ioctl_dout),
	.rom_busy,

	.kbd_clk,
	.kbd_dat,
	.ps2_mouse,
	.joystick(joystick_0[5:0]),
	.tape(1'b0),
	.tape_out(),

	.ide_cd({status[11], ~status[10], status[9:8]}),
	.fdd_wprot(status[13:12]),
	.img_mounted, .img_readonly, .img_size,
	.fdd_lba, .ide_lba, .fdd_blk_cnt, .ide_blk_cnt, .sd_rd, .sd_wr, .sd_ack,
	.sd_buff_addr, .sd_buff_dout, .fdd_buff_din, .ide_buff_din, .cmos_buff_din, .sd_buff_wr,
	.led(disk_led),

	.rtc(RTC),

	.ce_pix, .hsync(hs), .vsync(vs), .hblank(hbl), .vblank(vbl), .de(), .r(rx), .g(gx), .b8(bx),

	.clk_aud,
	.hq_audio(~status[16]),
	.pcm_smooth(~status[17]),
	.ay_stereo(status[20:19] - 2'd1),       // 3 is the board's
	.ay_table(status[22:21]),
	.ay_punch(~status[23]),
	.ay_fir(~status[24]),
	.ay_dc(~status[25]),
	.ay_room(status[29:26] == 4'd0 ? 4'd5 : status[29:26] <= 4'd5 ? status[29:26] - 4'd1 : status[29:26]),
	.ay_voicing(status[34:32] == 3'd0 ? 3'd1 : status[34:32] == 3'd1 ? 3'd0 : status[34:32]),
	.audio_l,
	.audio_r,

	.isa_adapter(~status[35]),
	.gs_on(~status[36]),
	.gs_level(status[38:37]),
	.clk_opl,
	.ms_on(~status[39]),
	.ms_level(status[41:40]),
	.wave_load(wave_download),
	.wave_wr(ioctl_wr),
	.wave_a(ioctl_addr[20:0]),
	.wave_d(ioctl_dout),
	.wave_busy,
	.DDRAM_BUSY, .DDRAM_BURSTCNT, .DDRAM_ADDR, .DDRAM_DOUT, .DDRAM_DOUT_READY, .DDRAM_RD, .DDRAM_DIN, .DDRAM_BE, .DDRAM_WE,

	.SDRAM_DQ, .SDRAM_A, .SDRAM_BA, .SDRAM_DQML, .SDRAM_DQMH, .SDRAM_nCS, .SDRAM_nCAS, .SDRAM_nRAS, .SDRAM_nWE,
	.SDRAM_CKE, .SDRAM_CLK
);

assign CLK_VIDEO = clk_sys;
assign AUDIO_S   = 1;
assign AUDIO_L   = audio_l;
assign AUDIO_R   = audio_r;
assign AUDIO_MIX = status[31:30];
assign LED_USER  = ~configured | ioctl_download | disk_led;

wire [1:0] fx     = status[6:5];
wire       double = fx != 0 | forced_scandoubler;
wire       vga_de;
video_mixer #(.LINE_LENGTH(704), .GAMMA(1)) video_mixer
(
	.CLK_VIDEO, .CE_PIXEL, .ce_pix, .scandoubler(double), .hq2x(fx == 1), .gamma_bus,
	.R(rx), .G(gx), .B(bx), .HSync(hs), .VSync(vs), .HBlank(hbl), .VBlank(vbl),
	.HDMI_FREEZE, .freeze_sync(), .VGA_R, .VGA_G, .VGA_B, .VGA_VS, .VGA_HS, .VGA_DE(vga_de)
);
assign VGA_SL = {fx == 3, fx == 2};

// The window has 704 x 288 pixels, the picture 640 x 256. With 1080 or 2160 lines on HDMI 270 of them fill the screen in
// steps of 4 or 8 lines a pixel; any other factor would give regular lines different heights.
// The window is 704 / 728 of a 4:3 television's line
wire [1:0] ar   = status[4:3];
wire       crop = ~status[7] & (HDMI_HEIGHT == 1080 | HDMI_HEIGHT == 2160);
video_freak video_freak
(
	.CLK_VIDEO, .CE_PIXEL, .VGA_VS, .HDMI_WIDTH, .HDMI_HEIGHT, .VGA_DE, .VIDEO_ARX, .VIDEO_ARY,
	.VGA_DE_IN(vga_de),
	.ARX((!ar) ? 12'd352 : (ar - 12'd1)),
	.ARY((!ar) ? 12'd273 : 12'd0),
	.CROP_SIZE(~crop ? 12'd0 : double ? 12'd540 : 12'd270),
	.CROP_OFF(5'd0),
	.SCALE(status[15:14] == 0 ? 3'd2 : status[15:14] == 1 ? 3'd3 : status[15:14] == 2 ? 3'd1 : 3'd0)
);

endmodule
