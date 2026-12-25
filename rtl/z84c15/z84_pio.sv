// Z84C15 PIO: two ports (Zilog Z80 PIO). addr: bit 1 port B, bit 0 control.
//
// The handshake pins are not built, so an input port reads its pins. In mode 3 the monitored inputs (direction 1,
// mask 0) request an interrupt when their AND / OR becomes true.

module z84_pio
(
	input  logic       clk,
	input  logic       nRESET,
	input  logic       nM1,

	input  logic       wr_stb,
	input  logic [1:0] addr,
	input  logic [7:0] din,
	output logic [7:0] dout,

	input  logic [7:0] pa_in,
	output logic [7:0] pa_out,
	output logic [7:0] pa_oe,
	input  logic [7:0] pb_in,
	output logic [7:0] pb_out,
	output logic [7:0] pb_oe,

	output logic [1:0] ip,
	input  logic [1:0] ack,
	output logic [7:0] vector[2]
);

logic [7:0] d[2];
assign dout = addr[0] ? 8'hFF : d[addr[1]];

z84_pio_port a
(
	.clk, .nRESET, .nM1, .wr(wr_stb & ~addr[1]), .control(addr[0]), .din, .dout(d[0]),
	.pin(pa_in), .out(pa_out), .oe(pa_oe), .ip(ip[0]), .ack(ack[0]), .vector(vector[0])
);

z84_pio_port b
(
	.clk, .nRESET, .nM1, .wr(wr_stb & addr[1]), .control(addr[0]), .din, .dout(d[1]),
	.pin(pb_in), .out(pb_out), .oe(pb_oe), .ip(ip[1]), .ack(ack[1]), .vector(vector[1])
);

endmodule


module z84_pio_port
(
	input  logic       clk,
	input  logic       nRESET,
	input  logic       nM1,
	input  logic       wr,
	input  logic       control,
	input  logic [7:0] din,
	output logic [7:0] dout,
	input  logic [7:0] pin,
	output logic [7:0] out,
	output logic [7:0] oe,
	output logic       ip,
	input  logic       ack,
	output logic [7:0] vector
);

logic [1:0] mode;                  // 0 output, 1 input, 2 bidirectional, 3 bit control
logic [7:0] dir;                   // mode 3: 1 = input
logic [7:0] mask;                  // 1 = not monitored
logic       ie, and_mode, high;
logic       dir_next, mask_next;   // the next control byte is the direction / the mask

always_comb begin
	case (mode)
		2'd0:    begin dout = out;                         oe = 8'hFF; end
		2'd3:    begin dout = (out & ~dir) | (pin & dir);  oe = ~dir;  end
		default: begin dout = pin;                         oe = 8'h00; end
	endcase
end

wire [7:0] monitored = dir & ~mask;
wire [7:0] active    = (high ? pin : ~pin) & monitored;
wire       cond      = (mode == 2'd3) & (|monitored) & (and_mode ? (active == monitored) : (|active));
logic      cond_d, late;

always_ff @(posedge clk) begin
	if (~nRESET) begin
		mode   <= 2'd1;
		dir    <= 8'hFF;
		mask   <= 8'hFF;
		out    <= '0;
		vector <= '0;
		{ie, and_mode, high, dir_next, mask_next, ip, cond_d, late} <= '0;
	end
	else begin
		cond_d <= cond;
		if (nM1 & late) begin
			ip   <= 1'b1;
			late <= 1'b0;
		end
		if (ack) ip <= 1'b0;
		if (cond & ~cond_d & ie) begin
			if (nM1) ip   <= 1'b1;
			else     late <= 1'b1;
		end

		if (wr & ~control) out <= din;
		if (wr & control) begin
			if (dir_next) begin
				dir      <= din;
				dir_next <= 1'b0;
			end
			else if (mask_next) begin
				mask      <= din;
				mask_next <= 1'b0;
			end
			else if (din[3:0] == 4'hF) begin
				mode     <= din[7:6];
				dir_next <= &din[7:6];
			end
			else if (din[3:0] == 4'h7 || din[3:0] == 4'h3) begin
				ie <= din[7];
				if (~din[7]) begin
					ip   <= 1'b0;
					late <= 1'b0;
				end
				if (din[2]) begin
					and_mode  <= din[6];
					high      <= din[5];
					mask_next <= din[4];
				end
			end
			else if (~din[0]) vector <= din;
		end
	end
end

endmodule
