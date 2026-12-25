// The floppy part of the Sprinter board: KR1818VG93, the drive latch (DD3), the parts of the MAX that clock the chip,
// and drives A and B.
//
// Drive latch, written by pdos_wr: bit 0 = drive B, bit 1 = no drive, bit 2 = /reset of the chip, bit 3 = HLT,
// bit 4 = side 0, bit 6 = single density. A machine reset clears it, so the chip stays in reset until the first write.
//   - HLD of the chip is the motor, its own READY, and the enable of the drive select: nothing answers with the head up
//   - bit 3 = 0 also pulls the index line, through a diode
//
// The bus strobes are levels, as max_ctl makes them; din must hold during the strobe. `dout` is good one clock after
// the start of fdc_rd. intrq and drq are bits 7 and 6 of port FF.

module sprinter_fdd #(
	parameter HALF_CELL = 1344,         // clocks in 16 us
	parameter UNIT = 42000,             // clocks in 0.5 ms
	parameter HOLD = 1512,
	parameter WIDE = 0                  // as in hps_io
)(
	input  logic        clk,
	input  logic        reset,

	input  logic  [1:0] fdc_reg,
	input  logic        fdc_rd, fdc_wr, pdos_wr,
	input  logic        fdd_1440,
	input  logic  [7:0] din,
	output logic  [7:0] dout,
	output logic        intrq, drq,

	input  logic  [1:0] wprot,          // write protect switch of each drive
	output logic  [1:0] led,            // drive in use

	input  logic  [1:0] img_mounted,
	input  logic        img_readonly,
	input  logic [63:0] img_size,
	output logic [31:0] sd_lba,
	output logic  [5:0] sd_blk_cnt,
	output logic  [1:0] sd_rd, sd_wr,
	input  logic  [1:0] sd_ack,
	input  logic [13-WIDE:0] sd_buff_addr,
	input  logic [8*WIDE+7:0] sd_buff_dout,
	output logic [8*WIDE+7:0] sd_buff_din,
	input  logic        sd_buff_wr
);

logic [6:0] latch;
logic [7:0] pdos_d;
logic       pdos_q;
always_ff @(posedge clk) begin
	pdos_q <= pdos_wr;
	if (pdos_wr) pdos_d <= din;
	if (reset) latch <= 7'd0;
	else if (pdos_q & ~pdos_wr) latch <= pdos_d[6:0];
end

wire drive = latch[0];
wire hlt   = latch[3];
wire side  = ~latch[4];

wire        hld, step, dirc, rg, wg, tr00, ip, wprt;
wire        need, stepping, cell_end, mark_id, mark_data, geo_ok, we, w_done;
wire  [7:0] raw, w_byte;
wire  [4:0] geo_spt, w_sec;
wire  [1:0] geo_n;
wire  [6:0] geo_cyl;
wire  [8:0] w_ofs;
wire        motor = hld & ~latch[1];

assign led = {motor & drive, motor & ~drive};

// The chip gets 2 MHz for a high density disk, and also from a step pulse to the next read or write
logic turbo;
always_ff @(posedge clk)
	if (reset | rg | wg) turbo <= 1'b0;
	else if (step) turbo <= 1'b1;

wire wp = wprt | (motor & wprot[drive]);

wd1793 #(.UNIT(UNIT), .HOLD(HOLD)) vg93
(
	.clk, .mr(~latch[2]), .fast(fdd_1440 | turbo),
	.rd(fdc_rd), .wr(fdc_wr), .a(fdc_reg), .din, .dout, .drq, .intrq,
	.step, .dirc, .hld, .rg, .wg, .hlt, .ready(hld), .tr00, .ip(ip | ~hlt), .wprt(wp), .fm(latch[6]),
	.cell_end, .raw, .mark_id, .mark_data, .need, .stepping,
	.geo_spt, .geo_n, .geo_cyl, .geo_ok, .we, .w_done, .w_sec, .w_ofs, .w_byte
);

fdd_image #(.HALF_CELL(HALF_CELL), .WIDE(WIDE)) drives
(
	.clk,
	.img_mounted, .img_readonly, .img_size, .sd_lba, .sd_blk_cnt, .sd_rd, .sd_wr, .sd_ack,
	.sd_buff_addr, .sd_buff_dout, .sd_buff_din, .sd_buff_wr,
	.motor, .drive, .side, .step, .dirc, .tr00, .ip, .wprt,
	.hd(fdd_1440), .need, .stepping, .cell_end, .raw, .mark_id, .mark_data,
	.geo_spt, .geo_n, .geo_cyl, .geo_ok, .we, .w_done, .w_sec, .w_ofs, .w_byte
);

endmodule
