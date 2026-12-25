// The mouse of hps_io as a two-button Microsoft serial mouse: 1200 baud, 7 data bits, no parity.
//
//   first byte   1 L R Y7 Y6 X7 X6      second   0 X5..X0      third   0 Y5..Y0        X right, Y down
//
// Characters have two stop bits, as the mouse sends them (40 packets a second); the receiver in the PLD loses the start
// bit of a character that follows after one. Movement adds up while a packet goes out, is sent in steps of up to 127
// and stops growing at 1023. A click shorter than a packet still gives a press and a release.

module ps2_to_msmouse #(parameter CLK_HZ = 84000000)
(
	input  logic        clk,
	input  logic        reset,
	input  logic [24:0] ps2_mouse,      // hps_io: [24] changes with every event, Y up
	output logic        txd             // 1 = idle, as at the receiver's input
);

localparam int BIT = CLK_HZ / 1200;

function automatic logic signed [11:0] limit(input logic signed [11:0] v, input logic signed [11:0] m);
	limit = v > m ? m : v < -m ? -m : v;
endfunction

logic               stb;
logic signed [11:0] x, y;               // not sent yet
logic         [1:0] btn, sent, rose, fell;      // {left, right}
logic        [29:0] sh;
logic         [4:0] left_bits;
logic [$clog2(BIT)-1:0] div;

wire                event_in = stb != ps2_mouse[24];
wire          [1:0] btn_in = {ps2_mouse[0], ps2_mouse[1]};
wire signed  [11:0] dx = limit(x, 12'sd127);
wire signed  [11:0] dy = limit(y, 12'sd127);
wire          [1:0] b  = (~sent & (btn | rose)) | (sent & btn & ~fell);
wire                go = left_bits == 0 & (x != 0 | y != 0 | b != sent);
wire signed  [11:0] xr = go ? x - dx : x;
wire signed  [11:0] yr = go ? y - dy : y;

// one character, bit 0 of the line first
function automatic logic [9:0] char7(input logic [6:0] c);
	char7 = {2'b11, c, 1'b0};
endfunction

always_ff @(posedge clk) begin
	stb <= ps2_mouse[24];
	if (reset) begin
		{x, y, btn, sent, rose, fell, left_bits, div} <= '0;
		sh <= '1;
	end else begin
		x <= event_in ? limit(xr + 12'(signed'({ps2_mouse[4], ps2_mouse[15:8]})),  12'sd1023) : xr;
		y <= event_in ? limit(yr - 12'(signed'({ps2_mouse[5], ps2_mouse[23:16]})), 12'sd1023) : yr;
		if (event_in) btn <= btn_in;
		rose <= (go ? 2'b00 : rose) | (event_in ? btn_in & ~btn : 2'b00);
		fell <= (go ? 2'b00 : fell) | (event_in ? btn & ~btn_in : 2'b00);
		if (go) begin
			sent      <= b;
			sh        <= {char7({1'b0, dy[5:0]}), char7({1'b0, dx[5:0]}), char7({1'b1, b, dy[7:6], dx[7:6]})};
			left_bits <= 5'd30;
			div       <= '0;
		end else if (left_bits != 0) begin
			div <= div + 1'd1;
			if (32'(div) == BIT - 1) begin
				div       <= '0;
				sh        <= {1'b1, sh[29:1]};
				left_bits <= left_bits - 5'd1;
			end
		end
	end
end
assign txd = left_bits == 0 | sh[0];

endmodule
