# Sprinter 2000 for MiSTer

The Sprinter (Sp2000) of Peters Plus, St. Petersburg, is a computer of the late 1990s that grew out of the ZX Spectrum:
a Z84C15 at 21 MHz, 4 MB of RAM, 256 KB of video RAM and an Altera ACEX 1K30 that holds the whole chipset and is loaded
by the BIOS at power-on. It runs its own system, Estex DSS, and turns into a ZX Spectrum or a Pentagon in software.

This core needs an SDRAM module, 32 MB or larger.

## Status

DSS boots from a hard disk, a floppy or a CD. DOOM II, the demo Don't Blink, programs of the Game configuration and Pentagon 128 demos
(Across the Edge, Shock, Rage) run.

* Z84C15: Z80 CPU, CTC, SIO, PIO, watchdog, wait states; 3.5 and 21 MHz.
* 4 MB of RAM, 64 KB of fast RAM, 256 KB of video RAM.
* The PLD in its Standard configuration with the accelerator, and in the Game configuration. The core follows the one that
  the software loads.
* Video: 320 x 256 with 256 colours, 640 x 256 with 16 colours, text, the Spectrum screen; 312 or 320 lines.
* Sound: AY-3-8910, beeper, Covox, Covox-Blaster. *HQ Audio* in the menu adds oversampling and filters; switched
  off, the sound is that of the board.
* General Sound with 2 MB on a ZX-bus adapter in ISA slot 1, for `PROPLAY.EXE` and other programs that use the slot.
* MoonSound (OPL4: FM and 24 wave voices, 1 MB of sample RAM) in ISA slot 2. The wave ROM YRW801 is not included.
* Two floppy drives: 720 KB and 1.44 MB images, TRD.
* Two IDE channels with four hard disks or CD-ROMs.
* PS/2 keyboard, serial mouse (also as a Kempston mouse), Kempston joystick, clock and CMOS memory.

Not there:

* the TMK accelerator and the Sprinter 97 configurations;
* CD audio, CUE sheets;
* the memory contention of the Spectrum 128, +2 and +3: demos that count its clocks look wrong;
* other ISA cards, the printer, the modem port, the extended joystick protocol.

The Game configuration has no AY, no beeper and no mouse, as on the real machine.

## Setup

1. Copy the `.rbf` file from [releases](releases) to `_Computer` on the SD card.
2. Put `boot.rom` from the [release](https://github.com/alfishe/Sprinter_MiSTer/releases) into `games/Sprinter`; the
   machine does not start without it. It is BIOS 3.06 Hotfix 2. Other 256 KB images work too, but 3.04 does not boot
   DSS 1.71 from a hard disk.
3. For the wave voices of the MoonSound put its wave ROM YRW801 (2 MB, not in the release) into `games/Sprinter` as
   `boot1.rom`, or load it from the menu. Its FM part works without it.
4. Mount a system disk from the menu: a hard disk image, a floppy or a CD.
5. For the BIOS settings to survive, mount a file of 512 zero bytes with the extension `.nvm` as *CMOS*:
   `dd if=/dev/zero of=cmos.nvm bs=512 count=1`.

## Menu

| Entry | What it does |
|:--|:--|
| Floppy A, Floppy B | `.img`, `.ima` (720 KB, 1.44 MB), `.trd`. Programs with their own sector loader need their disk in drive A |
| IDE 1 / IDE 2, master and slave | hard disk: raw `.img` or fixed-size `.vhd`; CD-ROM: `.iso`, or a raw `.bin` with one data track |
| CMOS | the file with the BIOS settings |
| Video: Vertical Crop | 270 lines on 1080p and 2160p screens, so every line gets the same height |
| Audio | stereo mix, *HQ Audio* and its settings |
| Drives | hard disk or CD-ROM for each IDE slot (IDE 2 master is a CD-ROM by default), write protection of the floppies |
| Expansion | the ZX-bus adapter in ISA slot 1 with the General Sound, the MoonSound in slot 2, their levels, the wave ROM of the MoonSound. The cards are on by default |
| Load BIOS | another BIOS image for this session |
| Fast start | skips the loading of the PLD after power-on and reset |
| Turbo switch | the turbo switch of the board |

Spectrum models are chosen inside the machine, by the programs that start Spectrum software.

F12 opens the menu of MiSTer, so the machine's own turbo key (F12) has its place there: *Turbo switch*.

## Building

Quartus 17.0: open `Sprinter.qpf` and compile.

## Credits

* The Sprinter, its PLD and the first BIOS versions: Ivan Makarchenko (Ivan Mak) and Peters Plus.
* `boot.rom` of the release: BIOS 3.06 Hotfix 2, built from the public
  [sources](https://zxgit.org/Tolik-Trek/Sprinter-BIOS) of Anatoly Belyansky (Tolik-Trek), commit `c14a8c5`. It is not
  part of this repository and its licence is its author's.
* The chipset is transcribed from the published AHDL sources of the machine, in
  [Sprinter200x](https://github.com/SaymanNsk/Sprinter200x) (GPL-3.0) and
  [sprinter-computer](https://gitlab.com/sprinter-computer/hard).
* CPU: [z80-silicon-rtl](https://github.com/dr-Titus/z80-silicon-rtl) by Andrey Titov (dr.Titus), GPL-3.0, reconstructed
  from the transistor netlist of the Z80.
* General Sound: firmware 1.05b by Stinger, psb and Evgeny Muchkin,
  [gs-firmware](https://github.com/psbhlw/gs-firmware), with the shorter start-up test.
* MoonSound: `opl3.sv` and `opl4_wave.sv` by Molekula from [MSX_MiSTer](https://github.com/MiSTer-devel/MSX_MiSTer), GPL-3.0.
* Floppy controller: based on `wd1793.sv` by Viacheslav Slavinsky and Sorgelig.
* Framework: [MiSTer](https://github.com/MiSTer-devel/Template_MiSTer).

## Licence

GPL-3.0, see [LICENSE](LICENSE). Files of the framework and of other authors keep the notices in their headers.
