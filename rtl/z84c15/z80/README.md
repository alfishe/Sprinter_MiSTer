# Z80 CPU

The Z80 of Andrey Titov (dr.Titus), <https://github.com/dr-Titus/z80-silicon-rtl>, commit `0ee2c53` (0.9.0-alpha):
RTL reconstructed by hand from the transistor netlist of the NMOS Z80. Licence: GPL-3.0 (`LICENSE`).

Changes:

- **One clock edge.** The original uses both edges of `clk`. Here every `posedge clk` is `clk` with `cen_p` and every
  `negedge clk` is `clk` with `cen_n`. A T-state is a `cen_p` followed by a `cen_n`.
- **CMOS `OUT (C),0`** writes `FF`, as the Z84C15 does; the NMOS chip writes `00`.
- **CMOS `LD A,I` / `LD A,R`** keep P/V = IFF2 when an interrupt is accepted right after them.

The logic is otherwise untouched, and so are the author's comments.
