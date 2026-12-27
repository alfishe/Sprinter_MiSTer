// Sample memory of the OPL4 in the DDR3: 2 MB wave ROM, then the sample RAM; 4 MB from 30400000h.
//
// Every tone has two lines of 8 bytes, one for even and one for odd line addresses, and after each access the next line is
// read ahead, so a tone that plays on finds its samples here. Header loads and the memory data register are "tone" 31.
// Writes go to the DDR3 one at a time and drop all lines of the RAM. A read that hits does not wait for a line on its way.

module opl4_mem
(
	input  logic        clk,            // 84 MHz
	input  logic        rom_ok,         // a wave ROM was loaded; without it the ROM reads as silence

	// clk / 4 side: held until ack
	input  logic        req, we,
	input  logic [21:0] a,
	input  logic  [7:0] d,
	input  logic  [4:0] slot,
	output logic        ack = 0,        // until req falls
	output logic [15:0] q,

	output logic        m_rd = 0, m_we = 0,     // held while m_busy
	output logic [18:0] m_a,            // of 8 bytes
	output logic  [7:0] m_d,
	output logic  [2:0] m_byte,
	input  logic        m_busy,
	input  logic        m_ready,
	input  logic [63:0] m_q
);

(* ramstyle = "MLAB, no_rw_check" *) logic [63:0] line[0:63];
(* ramstyle = "MLAB, no_rw_check" *) logic [17:0] tag[0:63];
logic [63:0] valid = 0, is_ram = 0;

typedef enum logic [1:0] {IDLE, LOOK, HIT, AHEAD} state_t;
state_t      state = IDLE;
logic  [5:0] idx;                       // slot, A3
logic [18:0] la;                        // line looked up
logic [18:0] nxt;                       // line to read ahead
logic  [4:0] nxt_s;
logic        nxt_v = 0;
logic [17:0] tag_q;
logic        val_q;
logic [63:0] line_q;
logic  [5:0] f_idx;                     // line on its way
logic [18:0] f_la;
logic        fly = 0;
logic        look2 = 0;                 // tag_q is of idx

always_ff @(posedge clk) begin
	tag_q  <= tag[idx];
	val_q  <= valid[idx];
	line_q <= line[idx];
	if (m_ready) begin
		line[f_idx] <= m_q;
		tag[f_idx]  <= f_la[18:1];
	end
end
wire hit = val_q & tag_q == la[18:1];

always_ff @(posedge clk) begin
	if (~m_busy) {m_rd, m_we} <= '0;
	if (~req) ack <= 1'b0;
	look2 <= 1'b0;
	if (m_ready) begin
		fly           <= 1'b0;
		valid[f_idx]  <= 1'b1;
		is_ram[f_idx] <= f_la[18];
	end
	if (~rom_ok) valid <= valid & is_ram;           // another ROM is being loaded
	case (state)
		IDLE:
			if (req & ~ack) begin
				idx <= {slot, a[3]};
				la  <= a[21:3];
				if (we) begin
					if (~m_rd & ~m_we & ~fly) begin
						m_we   <= 1'b1;
						m_a    <= a[21:3];
						m_byte <= a[2:0];
						m_d    <= d;
						valid  <= valid & ~is_ram;
						nxt_v  <= 1'b0;
						ack    <= 1'b1;
					end
				end else if (~a[21] & ~rom_ok) begin
					q   <= 16'd0;
					ack <= 1'b1;
				end else state <= LOOK;
			end else if (nxt_v & ~fly & ~m_we) begin
				nxt_v <= 1'b0;
				idx   <= {nxt_s, nxt[0]};
				la    <= nxt;
				state <= AHEAD;
			end
		LOOK: begin                                     // again after each line that comes in
			look2 <= 1'b1;
			if (look2) begin
				if (hit) state <= HIT;
				else if (~fly & ~m_we & ~m_ready) begin
					m_rd         <= 1'b1;
					m_a          <= la;
					f_la         <= la;
					f_idx        <= idx;
					valid[idx]   <= 1'b0;
					fly          <= 1'b1;
				end
				if (m_ready) look2 <= 1'b0;
			end
		end
		HIT: begin
			q     <= line_q[{a[2:1], 4'b0000} +: 16];
			ack   <= 1'b1;
			nxt   <= la + 19'd1;
			nxt_s <= idx[5:1];
			nxt_v <= rom_ok | la[18];
			state <= IDLE;
		end
		AHEAD: begin
			look2 <= 1'b1;
			if (look2) begin
				if (~hit) begin
					m_rd       <= 1'b1;
					m_a        <= la;
					f_la       <= la;
					f_idx      <= idx;
					valid[idx] <= 1'b0;
					fly        <= 1'b1;
				end
				look2 <= 1'b0;
				state <= IDLE;
			end
		end
	endcase
end

endmodule
