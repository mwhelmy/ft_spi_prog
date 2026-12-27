FT_SPI_PROG

Raw-MPSSE SPI NOR flash programmer for the FTDI FT232H / FT2232H, talking directly to FTD2XX.DLL. No LibMPSSE-SPI wrapper is used — the program builds MPSSE opcodes by hand and writes them straight to the device, which keeps the USB transfer overhead minimal and throughput as high as possible.

Version 2 — performance rewrite

A 4 MB file took ~82 s to program at the default 10 MHz clock in version 1, and only dropped to ~77 s at 30 MHz — barely moving despite tripling the SPI clock. That was the giveaway that clock speed was never the real bottleneck (the SPI bit-clock time for one 256-byte page is ~200 µs even at 10 MHz). Two actual causes, both fixed in v2:

The write-in-progress poll loop slept a fixed 5 ms between checks. A page program normally finishes in well under 1 ms, so on nearly every page the flash was already done before the code checked again — but it paid the 5 ms penalty regardless. 16,384 pages × 5 ms ≈ 82 s, which matches the measured total almost exactly; this was, for practical purposes, the entire bottleneck. Fixed by polling back-to-back with no artificial delay while waiting on a page program (mass erase, which takes seconds to minutes anyway, keeps a relaxed poll interval).
Each page program was ~10 separate FT_Write() calls (CS toggle, WREN, CS toggle, CS toggle, address header, data, CS toggle), each a distinct USB transaction with its own fixed overhead. These are now batched into a single buffer and sent as one FT_Write() per logical SPI transaction — the FTDI chip executes a queued MPSSE byte stream in order regardless of how many USB packets carried it, so this changes nothing electrically, only how many syscalls/USB round-trips it takes.

With these fixed, SPI clock speed (-c) is meaningful again, since the overhead that used to swamp it is gone.

Version 2.1 — fixed a regression and a usability gap found in 2.0
Programming got slower in 2.0 (~122 s vs. ~82 s in v1, for the same 4 MB file at 10 MHz) despite the changes above. Root cause: the low-level Recv() helper fell back to Sleep(1) whenever the FTDI queue was momentarily empty. In v1 this was harmless — the fixed 5 ms wait before each status poll had already given the device time to reply, so the queue was essentially never empty by the time Recv() checked. Once that 5 ms wait was removed in v2.0, Recv() started checking immediately after sending — before the device's 1-byte reply had any chance to arrive over USB — so it hit the empty-queue/Sleep(1) path on nearly every single poll. Windows' default timer resolution commonly makes Sleep(1) actually take ~15.6 ms, not 1 ms, so this ended up worse than the 5 ms delay it was meant to remove. Fixed by having Recv() busy-spin (no sleep) for a short bounded window — a 1–3 byte MPSSE reply normally arrives in well under a millisecond — and only falling back to Sleep(1) if nothing has arrived after a few milliseconds (genuinely unusual).
-b can now be combined with -e — FT_SPI_PROG.exe -e -b erases the chip, then immediately blank-checks it to confirm the erase actually worked. -b still works standalone too, as before; it's just no longer forced to be mutually exclusive with -e specifically (it remains mutually exclusive with -d and -p).
1. Get the FTDI D2XX driver files

Download the CDM / D2XX driver package from FTDI: https://ftdichip.com/drivers/d2xx-drivers/

From it you need three files, which are not included in this project (FTDI license terms) — copy them into a subfolder named ftdi next to FT_SPI_PROG.c:

ft_spi_flash\
  FT_SPI_PROG.c
  FT_SPI_PROG.vcxproj
  FT_SPI_PROG.sln
  ftdi\
    ftd2xx.h
    ftd2xx.lib     (amd64 version, for x64 build)
    ftd2xx.dll     (see renaming note below)

The .vcxproj already points its include/lib search paths at ftdi\.

Renaming note: in the driver download, the 64-bit DLL is named amd64\ftd2xx64.dll, but ftd2xx.lib (the import library you link against) expects to load a module literally named ftd2xx.dll — this is a known FTDI packaging quirk, not a typo. Take ftd2xx64.dll from the amd64\ folder and rename your copy to ftd2xx.dll. That renamed file must end up next to the built EXE (e.g. x64\Release\ftd2xx.dll) so Windows can find it at runtime — the DLL itself isn't needed for linking, only ftd2xx.h/ftd2xx.lib are, so Visual Studio won't copy it there for you automatically; copy it manually after each build, or add a post-build step that does it.

2. Build with Visual Studio 2019+
Open FT_SPI_PROG.sln in Visual Studio 2019 or newer.
Select configuration Release, platform x64.
Build (Ctrl+Shift+B). The EXE lands in x64\Release\FT_SPI_PROG.exe.

Or from a "Developer Command Prompt for VS 2019" (x64), command-line build:

msbuild FT_SPI_PROG.sln /p:Configuration=Release /p:Platform=x64

Make sure ftd2xx.dll is either next to the EXE or that the FTDI driver is installed (it registers the DLL for you).

3. Wiring

Standard FTDI MPSSE SPI pinout on the ADBUS header:

FT232H pin	Function	Flash pin
ADBUS0 (D0)	SCLK	SCK
ADBUS1 (D1)	MOSI	SI / DI
ADBUS2 (D2)	MISO	SO / DO
ADBUS3 (D3)	CS#	CS#
GND		GND
3V3 (from FT232H board or external)		VCC
4. Usage
FT_SPI_PROG.exe
FT_SPI_PROG.exe -e|-d|-p|-b [-v] [-a <start_address>] [-f <file.bin>] [-c <clock_hz>]

Flash size is never given on the command line — there is no -s flag. Every run reads the chip's JEDEC ID (0x9F) and decodes the capacity byte as size_in_bytes = 1 << capacity_byte, which is the convention used by essentially all mainstream SPI NOR vendors (Winbond, GigaDevice, ISSI, Macronix, Micron, Cypress/Spansion, ...).

Running the EXE with no arguments at all just opens the FTDI device, reads the JEDEC ID, prints the manufacturer/type/capacity and the decoded size, and exits — a quick way to confirm your wiring is correct before erasing/dumping/programming anything.

Each operation (erase, dump, program, verify, blank check) prints how long it took once it finishes.

Flag	Meaning
-e	Mass erase (chip erase)
-d	Dump flash to <file.bin>
-p	Program flash from <file.bin>
-b	Blank check: confirm every byte in range reads 0xFF. Can stand alone, or combine with -e to blank-check right after erasing.
-v	Verify flash against <file.bin>. Combined with -p, verifies right after programming. By itself (no -e/-d/-p/-b), just compares the flash's current contents to the file — no write happens. Requires -f either way.
-a <addr>	Optional start address, decimal or 0x hex (default 0)
-f <file.bin>	Required for -d, -p, and -v
-c <clock_hz>	Optional SPI clock, default 10000000 (10 MHz). Max ~30 MHz.

Examples:

FT_SPI_PROG.exe                                  # detect flash size / check wiring (ID only)
FT_SPI_PROG.exe -e                                # mass erase
FT_SPI_PROG.exe -e -b                              # mass erase, then confirm it came out blank
FT_SPI_PROG.exe -d -a 0 -f dump.bin               # dump whole chip
FT_SPI_PROG.exe -p -a 0 -f image.bin              # program whole chip
FT_SPI_PROG.exe -p -a 0x10000 -f app.bin           # program starting at an offset
FT_SPI_PROG.exe -p -f image.bin -v                # program, then verify readback
FT_SPI_PROG.exe -v -f image.bin                   # verify only - compare flash to file, no write
FT_SPI_PROG.exe -v -a 0x10000 -f app.bin           # verify only, at an offset
FT_SPI_PROG.exe -b                                 # blank check the whole chip
FT_SPI_PROG.exe -b -a 0x10000                      # blank check from an offset onward
FT_SPI_PROG.exe -d -f dump.bin -c 25000000         # dump at a faster 25 MHz clock
5. Redirecting output to a file / log

All progress, status, and timing messages go to stdout; errors go to stderr. Both are plain printf/fprintf calls, so normal shell redirection works:

bat
:: stdout only (progress, status, timing)
FT_SPI_PROG.exe -p -f image.bin -v > log.txt

:: stdout + stderr combined into one file (cmd.exe)
FT_SPI_PROG.exe -p -f image.bin -v > log.txt 2>&1
powershell
# PowerShell: redirect both streams
FT_SPI_PROG.exe -p -f image.bin -v *> log.txt

The EXE detects whether stdout is an interactive console or has been redirected (_isatty/_fileno), and adjusts how it prints progress accordingly:

Interactive console: progress updates in place on a single line (carriage-return \r), as you'd expect watching it run.
Redirected to a file or pipe: instead of writing raw \r bytes into the log, it prints a clean line only at each ~10% milestone, e.g.:
Programming 8388608 bytes from image.bin to 0x00000000...
  838860 / 8388608 bytes (10%)
  1677721 / 8388608 bytes (20%)
  ...
  8388608 / 8388608 bytes (100%)
Program complete.
Program took 12.481 seconds.

This keeps a log file readable instead of being full of control characters, while still telling you how far an operation got if it's interrupted partway through.

6. Exit codes
Code	Meaning
0	Success
1	File not found / could not open input or output file
2	Invalid command-line arguments / usage error
3	FTDI device not found / could not open or configure it
4	FTDI (D2XX) communication error (write/read failure)
5	Flash chip not detected (no/garbage response to JEDEC ID)
6	Flash operation timed out (erase/program WIP never cleared)
7	Start address out of range, or input file too large for the flash
8	File read/write error (distinct from "file not found")
9	Blank check failed (a non-0xFF byte was found)
10	Post-program verification failed (readback didn't match the file)
7. Notes / assumptions
Standard JEDEC SPI NOR command set is used: 0x06 WREN, 0x05 RDSR, 0x9F RDID, 0x0B/0x0C Fast Read, 0x02/0x12 Page Program, 0xC7 Chip Erase, 0xB7 Enter 4-Byte Address Mode.
Flashes larger than 16 MB (i.e. >128 Mbit), as reported by the JEDEC ID, are automatically switched to 4-byte addressing (0xB7 is sent once at startup, and the 4-byte read/program opcodes are used).
Page Program writes respect 256-byte page boundaries even when the start address isn't page-aligned.
-e is a full chip erase — there's no sector/block erase option in this build. Add one by sending 0x20 (4KB sector erase) or 0xD8 (64KB block erase) with an address if you need partial erase.
-v reads back flash starting at -a for the length of <file.bin> and compares it byte-for-byte against that file; it does not touch the rest of the chip. Combined with -p it runs immediately after programming (verifying what was just written). Used by itself, it doesn't program anything first - it just checks whatever is currently on the chip against the given file, which is handy for confirming a chip you programmed earlier (or received pre-programmed) still matches. On the first mismatch it reports the offset and the expected vs. actual byte and the process exits with code 10.
-b blank check reads from -a (default 0) to the end of the detected chip size and confirms every byte is 0xFF. On the first non-0xFF byte it reports the offset and value and exits with code 9. Combined with -e (-e -b), the blank check runs right after the erase finishes, as a single command to erase-and-confirm.
The program opens the first FTDI device (FT_Open(0, ...)), i.e. channel A on a multi-channel device. If you have several FTDI devices attached, use FT_ListDevices / FT_OpenEx to target a specific one.
Default SPI clock is a conservative 10 MHz for signal-integrity margin on jumper wires; raise it with -c once your wiring is solid (up to ~30 MHz).
Verified against the command sets of IS25LP04 (ISSI, 4 Mbit), W25Q64 (Winbond, 64 Mbit) and GD25B64 (GigaDevice, 64 Mbit) — all three use the opcodes above and the standard JEDEC capacity-byte size encoding.
