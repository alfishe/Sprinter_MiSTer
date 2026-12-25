// The parts of the Sprinter's MAX EPM7128 that steer the devices, and the '374 latches in front of it. From SP2_MAX.TDF.
//
// The PLD puts a control word on the MA lines between memory accesses and strobes it with /WR_AWG:
//   ma[8:5] = HDD_C, ma[4:2] = FDD_C, ma[11:9] = ATA register, ma[1:0] = A6, A5 (WD1793 register)
// Every line below is decoded from the latched word; a strobe of a device starts one 42 MHz clock after its address.

module max_ctl
(
	input  logic        clk,
	input  logic        ce_r,
	input  logic        reset,          // /RESET of the MAX: power-on, reset button, code 2E
	input  logic [11:0] ma,
	input  logic        wr_awg,

	output logic        soft_reset,     // code 2E: everything from the start, PLD configuration included
	output logic  [2:0] ata_reg,
	output logic  [1:0] fdc_reg,
	output logic        ide2,           // which channel answers: 1 = XHD2 (code 2B), 0 = XHD1 (2A)
	output logic        ata_cs1, ata_cs3, ata_rd, ata_wr,
	output logic        fdc_rd, fdc_wr, pdos_wr,
	output logic        cmos_as, cmos_rd, cmos_wr,
	output logic        fdd_1440,
	output logic        lines_312
);

logic [11:0] ctl;
logic        awg_q, clk_d, clk_q;
logic        ide_on;                                // a reset and code 2F leave both channels off until one is chosen
wire   [3:0] hdd_c = ctl[8:5];
wire   [2:0] fdd_c = ctl[4:2];
assign ata_reg = ctl[11:9];
assign fdc_reg = ctl[1:0];

assign soft_reset = ~reset & hdd_c == 4'b1011 & fdd_c == 3'b000;
wire strobe  = hdd_c[0] | fdd_c[2];                // HDD_CLK before its register
wire hdd_clk = clk_d;
wire start   = clk_d & ~clk_q;

always_ff @(posedge clk) begin
	awg_q <= wr_awg;
	clk_q <= clk_d;
	if (reset) begin
		ctl   <= 12'h000;
		{awg_q, clk_d, clk_q} <= 3'b100;
		{ide_on, ide2, fdd_1440, lines_312} <= 4'b0010;
		{ata_cs1, ata_cs3, ata_rd, ata_wr, fdc_rd, fdc_wr, pdos_wr, cmos_as, cmos_rd, cmos_wr} <= '0;
	end else begin
		if (wr_awg & ~awg_q) ctl <= ma;
		if (ce_r) begin
			clk_d   <= strobe;
			ata_cs1 <= ide_on & hdd_c[3:1] == 3'b010;
			ata_cs3 <= ide_on & hdd_c[3:1] == 3'b110;
		end
		// latches written by codes 16, 17 (density), 2C, 2D (lines), 2A, 2B (IDE channel)
		if (hdd_c == 4'b0001 & fdd_c[2:1] == 2'b00) fdd_1440  <= fdd_c[0];
		if (hdd_c == 4'b1001 & fdd_c[2:1] == 2'b00) lines_312 <= fdd_c[0];
		if (hdd_c == 4'b0011 & fdd_c[2:1] == 2'b00) {ide_on, ide2} <= {1'b1, fdd_c[0]};
		if (hdd_c == 4'b1011 & fdd_c == 3'b001) ide_on <= 1'b0;
		if (start) begin
			ata_wr  <= hdd_c[2:0] == 3'b101 & ~fdd_c[1];
			ata_rd  <= hdd_c[2:0] == 3'b101 &  fdd_c[1];
			fdc_wr  <= hdd_c == 4'd0 & fdd_c[1:0] == 2'b00;
			fdc_rd  <= hdd_c == 4'd0 & fdd_c[1:0] == 2'b10;
			pdos_wr <= hdd_c == 4'd0 & fdd_c[1:0] == 2'b01;
			cmos_wr <= hdd_c == 4'b1110 & fdd_c[1:0] == 2'b01;
			cmos_as <= hdd_c == 4'b0110 & fdd_c[1:0] == 2'b01;
			cmos_rd <= hdd_c == 4'b1110 & fdd_c[1:0] == 2'b10;
		end
		if (~hdd_c[0]) {ata_wr, ata_rd} <= 2'b00;
		if (~fdd_c[2]) {fdc_wr, fdc_rd, pdos_wr, cmos_wr, cmos_as, cmos_rd} <= '0;
	end
end

endmodule
