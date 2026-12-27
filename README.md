# FT_SPI_PROG

Raw-MPSSE SPI NOR flash programmer for the FTDI FT232H / FT2232H, talking
directly to `FTD2XX.DLL`. No LibMPSSE-SPI wrapper is used — the program
builds MPSSE opcodes by hand and writes them straight to the device, which
keeps the USB transfer overhead minimal and throughput as high as possible.

## 1. Get the FTDI D2XX driver files

Download the **CDM / D2XX driver package** from FTDI:
https://ftdichip.com/drivers/d2xx-drivers/

From it you need three files, which are **not included** in this project
(FTDI license terms) — copy them into a subfolder named `ftdi` next to
`FT_SPI_PROG.c`:

```
ft_spi_prog\
  FT_SPI_PROG.c
  FT_SPI_PROG.vcxproj
  FT_SPI_PROG.sln
  ftdi\
    ftd2xx.h
    ftd2xx.lib     (amd64 version, for x64 build)
    ftd2xx.dll     (copy next to the built EXE, or install the driver so it's on PATH)
```

The `.vcxproj` already points its include/lib search paths at `ftdi\`.

## 2. Build with Visual Studio 2019+

- Open `FT_SPI_PROG.sln` in Visual Studio 2019 or newer.
- Select configuration **Release**, platform **x64**.
- Build (Ctrl+Shift+B). The EXE lands in `x64\Release\FT_SPI_PROG.exe`.

Or from a "Developer Command Prompt for VS 2019" (x64), command-line build:

```
msbuild FT_SPI_PROG.sln /p:Configuration=Release /p:Platform=x64
```

Make sure `ftd2xx.dll` is either next to the EXE or that the FTDI driver is
installed (it registers the DLL for you).

## 3. Wiring

Standard FTDI MPSSE SPI pinout on the ADBUS header:

| FT232H pin | Function | Flash pin |
|---|---|---|
| ADBUS0 (D0) | SCLK | SCK |
| ADBUS1 (D1) | MOSI | SI / DI |
| ADBUS2 (D2) | MISO | SO / DO |
| ADBUS3 (D3) | CS# | CS# |
| GND | | GND |
| 3V3 (from FT232H board or external) | | VCC |

## 4. Usage

```
FT_SPI_PROG.exe
FT_SPI_PROG.exe -e|-d|-p [-a <start_address>] [-f <file.bin>] [-c <clock_hz>]
```

Flash size is **never** given on the command line — there is no `-s` flag.
Every run reads the chip's JEDEC ID (`0x9F`) and decodes the capacity byte
as `size_in_bytes = 1 << capacity_byte`, which is the convention used by
essentially all mainstream SPI NOR vendors (Winbond, GigaDevice, ISSI,
Macronix, Micron, Cypress/Spansion, ...).

Running the EXE with **no arguments at all** just opens the FTDI device,
reads the JEDEC ID, prints the manufacturer/type/capacity and the decoded
size, and exits — a quick way to confirm your wiring is correct before
erasing/dumping/programming anything.

| Flag | Meaning |
|---|---|
| `-e` | Mass erase (chip erase) |
| `-d` | Dump flash to `<file.bin>` |
| `-p` | Program flash from `<file.bin>` |
| `-a <addr>` | Optional start address, decimal or `0x` hex (default `0`) |
| `-f <file.bin>` | Required for `-d` / `-p` |
| `-c <clock_hz>` | Optional SPI clock, default `10000000` (10 MHz). Max ~30 MHz. |

Examples:

```
FT_SPI_PROG.exe                                  # detect flash size / check wiring (ID only)
FT_SPI_PROG.exe -e                                # mass erase
FT_SPI_PROG.exe -d -a 0 -f dump.bin               # dump whole chip
FT_SPI_PROG.exe -p -a 0 -f image.bin              # program whole chip
FT_SPI_PROG.exe -p -a 0x10000 -f app.bin           # program starting at an offset
FT_SPI_PROG.exe -d -f dump.bin -c 25000000         # dump at a faster 25 MHz clock
```

## 5. Exit codes

| Code | Meaning |
|---|---|
| 0 | Success |
| 1 | File not found / could not open input or output file |
| 2 | Invalid command-line arguments / usage error |
| 3 | FTDI device not found / could not open or configure it |
| 4 | FTDI (D2XX) communication error (write/read failure) |
| 5 | Flash chip not detected (no/garbage response to JEDEC ID) |
| 6 | Flash operation timed out (erase/program WIP never cleared) |
| 7 | Start address out of range, or input file too large for the flash |
| 8 | File read/write error (distinct from "file not found") |

## 6. Notes / assumptions

- Standard JEDEC SPI NOR command set is used: `0x06` WREN, `0x05` RDSR,
  `0x9F` RDID, `0x0B`/`0x0C` Fast Read, `0x02`/`0x12` Page Program, `0xC7`
  Chip Erase, `0xB7` Enter 4-Byte Address Mode.
- Flashes larger than 16 MB (i.e. >128 Mbit), as reported by the JEDEC ID,
  are automatically switched to 4-byte addressing (`0xB7` is sent once at
  startup, and the 4-byte read/program opcodes are used).
- Page Program writes respect 256-byte page boundaries even when the start
  address isn't page-aligned.
- `-e` is a full chip erase — there's no sector/block erase option in this
  build. Add one by sending `0x20` (4KB sector erase) or `0xD8` (64KB block
  erase) with an address if you need partial erase.
- The program opens the **first** FTDI device (`FT_Open(0, ...)`), i.e.
  channel A on a multi-channel device. If you have several FTDI devices
  attached, use `FT_ListDevices` / `FT_OpenEx` to target a specific one.
- Default SPI clock is a conservative 10 MHz for signal-integrity margin on
  jumper wires; raise it with `-c` once your wiring is solid (up to ~30 MHz).
- Verified against the command sets of IS25LP04 (ISSI, 4 Mbit), W25Q64
  (Winbond, 64 Mbit) and GD25B64 (GigaDevice, 64 Mbit) — all three use the
  opcodes above and the standard JEDEC capacity-byte size encoding.
