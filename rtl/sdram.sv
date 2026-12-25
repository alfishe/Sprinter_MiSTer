// SDRAM for the Sprinter: 4 MB RAM in bank 0, 256 KB ROM in bank 1. 84 MHz, CAS latency 2, burst 1, auto precharge.
// Works with a 32 MB module or one 64 MB module: 13 row bits, 9 column bits.
//
// RAM follows the memory slot of the PLD (12 clocks, CT 0-6): ACTIVE leaves at the second clock of CT 0, READ or WRITE
// at the first of CT 2, read data are in q from the first clock of CT 5; the PLD takes them in the middle of CT 6.
// ROM is read at once when the CPU asks. A ROM cycle and a RAM slot never overlap: the PLD starts no slot for it.
//
// Refresh must not delay a ROM read (it has about 14 clocks at 21 MHz), so it goes where no request can follow within
// 7 clocks: at the start of the CPU's /RFSH and behind the read of a RAM slot. While the CPU does neither (reset),
// refresh is forced once several are owed.
//
// The command lines and SDRAM_DQ are registered; SDRAM_CLK is the inverted clock.

module sdram
(
	input  logic        clk,
	input  logic        init,           // start the power-up sequence
	output logic        ready,

	// RAM slot
	input  logic        ce_f,           // first clock of a 42 MHz period
	input  logic  [2:0] ct,
	input  logic        idle_slot,      // MC_TYPE
	input  logic [11:0] row,            // {-, GA3, GA1, GA0, A9-A2}, valid in CT 0
	input  logic [11:0] col,            // {-, -, GA3, GA2, page 7-4, GA7-4}, valid in the second half of CT 1
	input  logic        ga2,            // col[8] (GA2, for ports CNF3), but valid with the row
	input  logic  [1:0] lane,           // MCA
	input  logic        both,           // DOUBLE_CAS
	input  logic        block,          // BLK_C: /CAS does not come
	input  logic        we_n,
	input  logic [15:0] d,
	output logic [15:0] q,

	// ROM
	input  logic        rom_rd,
	input  logic [17:0] rom_a,
	output logic  [7:0] rom_q,
	input  logic        nrfsh,

	// ROM image, only while the machine is in reset
	input  logic        load_wr,
	input  logic [17:0] load_a,
	input  logic  [7:0] load_d,
	output logic        load_busy,

	inout  wire  [15:0] SDRAM_DQ,
	output logic [12:0] SDRAM_A,
	output logic  [1:0] SDRAM_BA,
	output logic        SDRAM_DQML,
	output logic        SDRAM_DQMH,
	output logic        SDRAM_nCS,
	output logic        SDRAM_nCAS,
	output logic        SDRAM_nRAS,
	output logic        SDRAM_nWE,
	output logic        SDRAM_CKE,
	output logic        SDRAM_CLK
);

localparam logic [2:0] NOP = 3'b111, ACT = 3'b011, RD = 3'b101, WR = 3'b100, PRE = 3'b010, REF = 3'b001, MRS = 3'b000;
localparam int         REFRESH = 640;              // 8192 rows in 64 ms: one per 656 clocks

logic  [2:0] cmd = NOP;
logic [15:0] dq_o, dq_i;
logic        dq_oe = 0;
assign SDRAM_DQ = dq_oe ? dq_o : 16'hZZZZ;
assign {SDRAM_nRAS, SDRAM_nCAS, SDRAM_nWE} = cmd;
assign SDRAM_nCS  = 1'b0;
assign SDRAM_CKE  = 1'b1;
assign SDRAM_DQML = SDRAM_A[11];                   // the modules have DQM on A11 / A12
assign SDRAM_DQMH = SDRAM_A[12];

// ---- start-up: 200 us, PRECHARGE ALL, 8 x REFRESH, MODE
logic [14:0] init_cnt = '1;
assign ready = init_cnt == 0;

// ---- refresh account
logic  [9:0] ref_cnt = 0;
logic  [3:0] owed = 0;
logic  [2:0] busy = 0;                              // clocks until the chip can take ACTIVE again
logic        nrfsh_q = 1;

typedef enum logic [2:0] {IDLE, RAM_RCD, RAM_CMD, ROM_RCD, ROM_CMD, LD_RCD, LD_CMD, RAM_PRE} state_t;
state_t      state = IDLE;
logic  [3:0] rd_ram = 0, rd_rom = 0;                // READ on its way: bit 3 = data are in dq_i
logic        rom_q1 = 0, load_p = 0, rom_lsb;
logic [17:0] la;
logic  [7:0] ld;
wire         slot    = ct == 3'd0 & ce_f & ~idle_slot;
wire         rom_go  = rom_rd & ~rom_q1;
logic        after_read;                            // the RAM slot has read and is done, the next one is 7 clocks away
assign       after_read = ct == 3'd4 & ce_f & rd_ram[2];
wire         ref_now = owed != 0 & busy == 0 & state == IDLE & ~slot & ~rom_go &
                       ((~nrfsh & nrfsh_q) | after_read | (owed >= 4'd6 & ~rom_rd & ct == 3'd0));
assign       load_busy = load_p | load_wr | ~ready;

always_ff @(posedge clk) begin
	cmd     <= NOP;
	dq_oe   <= 1'b0;
	dq_i    <= SDRAM_DQ;
	nrfsh_q <= nrfsh;
	rom_q1  <= rom_rd;
	rd_ram  <= {rd_ram[2:0], 1'b0};
	rd_rom  <= {rd_rom[2:0], 1'b0};
	if (busy != 0) busy <= busy - 3'd1;
	if (rd_ram[3]) q     <= dq_i;
	if (rd_rom[3]) rom_q <= rom_lsb ? dq_i[15:8] : dq_i[7:0];
	if (load_wr) {load_p, la, ld} <= {1'b1, load_a, load_d};

	if (ref_cnt == REFRESH - 1) begin
		ref_cnt <= 0;
		if (owed != 4'hF) owed <= owed + 4'd1;
	end else ref_cnt <= ref_cnt + 10'd1;

	if (init) init_cnt <= '1;
	else if (~ready) begin
		init_cnt <= init_cnt - 15'd1;
		SDRAM_BA <= 2'd0;
		state    <= IDLE;
		if (init_cnt == 15'd200) begin cmd <= PRE; SDRAM_A <= 13'h0400; end
		if (init_cnt < 15'd190 && init_cnt > 15'd20 && init_cnt[3:0] == 4'd0) cmd <= REF;
		if (init_cnt == 15'd6) begin cmd <= MRS; SDRAM_A <= 13'b000_1_00_010_0_000; end
	end else begin
		case (state)
			IDLE:
				if (slot) begin
					cmd      <= ACT;
					SDRAM_BA <= 2'd0;
					SDRAM_A  <= {1'b0, ga2, row[10:0]};
					state    <= RAM_RCD;
				end else if (rom_go) begin
					cmd      <= ACT;
					SDRAM_BA <= 2'd1;
					SDRAM_A  <= {5'd0, rom_a[17:10]};
					state    <= ROM_RCD;
				end else if (load_p & busy == 0 & owed < 4'd6) begin
					cmd      <= ACT;
					SDRAM_BA <= 2'd1;
					SDRAM_A  <= {5'd0, la[17:10]};
					state    <= LD_RCD;
				end else if (ref_now) begin
					cmd      <= REF;
					busy     <= 3'd6;
					owed     <= owed - (ref_cnt != REFRESH - 1);
				end
			RAM_RCD: if (ct == 3'd1 & ce_f) state <= RAM_CMD;
			RAM_CMD: begin                                 // second half of CT 1
				SDRAM_A <= {~we_n & ~(lane[0] | both), ~we_n & ~(~lane[0] | both), 2'b10, col[7:0], lane[1]};
				if (block)      ;                          // no access: the row closes a clock later (tRAS)
				else if (~we_n) begin
					cmd   <= WR;
					dq_o  <= d;
					dq_oe <= 1'b1;
				end else begin
					cmd    <= RD;
					rd_ram <= 4'b0001;
				end
				state <= block ? RAM_PRE : IDLE;
			end
			RAM_PRE: begin
				cmd   <= PRE;
				state <= IDLE;
			end
			ROM_RCD: state <= ROM_CMD;
			ROM_CMD: begin
				cmd     <= RD;
				SDRAM_A <= {4'b0010, rom_a[9:1]};
				rom_lsb <= rom_a[0];
				rd_rom  <= 4'b0001;
				state   <= IDLE;
			end
			LD_RCD: state <= LD_CMD;
			LD_CMD: begin
				cmd     <= WR;
				SDRAM_A <= {~la[0], la[0], 2'b10, la[9:1]};
				dq_o    <= {ld, ld};
				dq_oe   <= 1'b1;
				load_p  <= 1'b0;
				busy    <= 3'd4;
				state   <= IDLE;
			end
			default: state <= IDLE;
		endcase
	end
end

`ifdef VERILATOR
assign SDRAM_CLK = ~clk;
always_ff @(posedge clk) if (ready) begin
	assert (~(slot & (state != IDLE | busy != 0))) else $error("RAM slot while the SDRAM is busy");
	assert (~(rom_go & (state != IDLE | slot))) else $error("ROM read against a RAM slot");
	assert (~(rom_go & busy != 0)) else $error("ROM read against a refresh");
end
`else
altddio_out
#(
	.extend_oe_disable("OFF"), .intended_device_family("Cyclone V"), .invert_output("OFF"), .lpm_hint("UNUSED"),
	.lpm_type("altddio_out"), .oe_reg("UNREGISTERED"), .power_up_high("OFF"), .width(1)
)
sdramclk_ddr
(
	.datain_h(1'b0), .datain_l(1'b1), .outclock(clk), .dataout(SDRAM_CLK),
	.aclr(1'b0), .aset(1'b0), .oe(1'b1), .outclocken(1'b1), .sclr(1'b0), .sset(1'b0)
);
`endif

endmodule
