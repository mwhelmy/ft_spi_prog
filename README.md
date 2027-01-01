# FT_SPI_PROG

Raw-MPSSE SPI NOR flash programmer for the FTDI FT232H / FT2232H, talking
directly to `FTD2XX.DLL`. No LibMPSSE-SPI wrapper is used - the program
builds MPSSE opcodes by hand and writes them straight to the device, which
keeps the USB transfer overhead minimal and throughput as high as possible.

## 1. Get the FTDI D2XX driver files

Download the **CDM / D2XX driver package** from FTDI:
https://ftdichip.com/drivers/d2xx-drivers/

From it you need three files, copy them next to `FT_SPI_PROG.c`:

```
    ftd2xx.h
    ftd2xx.lib     (amd64 version, for x64 build)
    ftd2xx.dll     (see renaming note below)
```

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
FT_SPI_PROG.exe -c <clock_hz>
FT_SPI_PROG.exe -d -f <file.bin> [-a <start_address>] [-c <clock_hz>]
FT_SPI_PROG.exe -e|-b|-p|-v [-a <start_address>] [-f <file.bin>] [-c <clock_hz>]
FT_SPI_PROG.exe -e -b -p -v -f <file.bin> [-a <start_address>] [-c <clock_hz>]
```

Flash size is **never** given on the command line.
Every run reads the chip's JEDEC ID (`0x9F`) and decodes the capacity byte
as `size_in_bytes = 1 << capacity_byte`, which is the convention used by
essentially all mainstream SPI NOR vendors (Winbond, GigaDevice, ISSI,
Macronix, Micron, Cypress/Spansion, ...).

Running the EXE with **no arguments at all** just opens the FTDI device,
reads the JEDEC ID, prints the manufacturer/type/capacity and the decoded
size, and exits - a quick way to confirm your wiring is correct before
erasing/dumping/programming anything. `-c` on its own (no operation flag)
works the same way, just at the clock speed you give it - handy for
probing the chip at a specific speed before deciding what to do.

Each operation (erase, dump, program, verify, blank check) prints how long
it took once it finishes.

**`-e`, `-b`, `-p`, and `-v` can all be freely combined with each other in
any subset** - any one alone, any pair, three of them, or all four - and
whichever you select always run in this fixed order, regardless of the
order you type the flags in: **erase, then blank check, then program,
then verify**. `-d` is the one exception: it always stands alone, not
combined with any of `-e`/`-b`/`-p`/`-v`.

| Flag | Meaning |
|---|---|
| `-e` | Mass erase (chip erase) |
| `-d` | Dump flash to `<file.bin>`. Stands alone - not combined with `-e`/`-b`/`-p`/`-v`. |
| `-p` | Program flash from `<file.bin>`.  Requires `-f`|
| `-b` | Blank check: confirm every byte in range reads `0xFF` |
| `-v` | Verify flash against `<file.bin>`. With `-p` in the same run, verifies right after programming (reusing the already-loaded file, not re-reading it). Without `-p`, just compares the flash's current contents to the file - no write happens. Requires `-f` either way. |
| `-a <addr>` | Optional start address, decimal or `0x` hex (default `0`) |
| `-f <file.bin>` | Required for `-d`, `-p`, and `-v` |
| `-c <clock_hz>` | Optional SPI clock, default `10000000` (10 MHz). Max ~30 MHz. Can be used on its own with no operation selected. |

Examples:

```
FT_SPI_PROG.exe                                  # detect flash size / check wiring (ID only)
FT_SPI_PROG.exe -c 20000000                        # same, but probe at a specific clock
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
FT_SPI_PROG.exe -e -b -p -v -f image.bin           # full cycle: erase, blank check, program, verify
```

## 5. Redirecting output to a file / log

All progress, status, and timing messages go to stdout; errors go to
stderr. Both are plain `printf`/`fprintf` calls, so normal shell
redirection works:

```bat
:: stdout only (progress, status, timing)
FT_SPI_PROG.exe -p -f image.bin -v > log.txt

:: stdout + stderr combined into one file (cmd.exe)
FT_SPI_PROG.exe -p -f image.bin -v > log.txt 2>&1
```

```powershell
# PowerShell: redirect both streams
FT_SPI_PROG.exe -p -f image.bin -v *> log.txt
```

The EXE detects whether stdout is an interactive console or has been
redirected (`_isatty`/`_fileno`), and adjusts how it prints progress
accordingly:

- **Interactive console:** progress updates in place on a single line
  (carriage-return `\r`), as you'd expect watching it run.
- **Redirected to a file or pipe:** instead of writing raw `\r` bytes into
  the log, it prints a clean line only at each ~10% milestone, e.g.:

  ```
  Programming 8388608 bytes from image.bin to 0x00000000...
    838860 / 8388608 bytes (10%)
    1677721 / 8388608 bytes (20%)
    ...
    8388608 / 8388608 bytes (100%)
  Program complete.
  Program took 12.481 seconds.
  ```

This keeps a log file readable instead of being full of control
characters, while still telling you how far an operation got if it's
interrupted partway through.

## 6. Exit codes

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
| 9 | Blank check failed (a non-`0xFF` byte was found) |
| 10 | Post-program verification failed (readback didn't match the file) |

## 7. Notes / assumptions

- Standard JEDEC SPI NOR command set is used: `0x06` WREN, `0x05` RDSR,
  `0x9F` RDID, `0x0B`/`0x0C` Fast Read, `0x02`/`0x12` Page Program, `0xC7`
  Chip Erase, `0xB7` Enter 4-Byte Address Mode.
- Flashes larger than 16 MB (i.e. >128 Mbit), as reported by the JEDEC ID,
  are automatically switched to 4-byte addressing (`0xB7` is sent once at
  startup, and the 4-byte read/program opcodes are used).
- Page Program writes respect 256-byte page boundaries even when the start
  address isn't page-aligned.
- `-e` is a full chip erase - there's no sector/block erase option in this
  build.
- `-v` reads back flash starting at `-a` for the length of `<file.bin>` and
  compares it byte-for-byte against that file; it does not touch the rest
  of the chip. In the same run as `-p` it runs immediately after
  programming (verifying what was just written, using the file already
  loaded in memory rather than reading it twice). Without `-p`, it doesn't
  program anything first - it just checks whatever is currently on the
  chip against the given file. On the
  first mismatch it reports the offset and the expected vs. actual byte
  and the process exits with code 10.
- `-b` blank check reads from `-a` (default `0`) to the end of the
  detected chip size and confirms every byte is `0xFF`. On the first
  non-`0xFF` byte it reports the offset and value and exits with code 9.
- `-e`, `-b`, `-p`, and `-v` are fully combinable with each other - any
  subset of them can be given together in one run, and they always
  execute in the fixed order erase -> blank check -> program -> verify,
  no matter what order the flags appear in on the command line. For
  example, `-e -b -p -v -f image.bin` erases the chip, confirms it came
  out blank, programs it from `image.bin`, then verifies the result - all
  in a single command. `-d` is the only flag that can't join this group;
  it always runs by itself.
- `-c` can be given with no operation at all (just `FT_SPI_PROG.exe -c
  <clock_hz>`), to check the connection and read the JEDEC ID at a
  specific clock speed. `-a` and `-f` still require an actual operation to
  attach to, since neither means anything on their own.
- The program opens the **first** FTDI device (`FT_Open(0, ...)`), i.e.
  channel A on a multi-channel device. If you have several FTDI devices
  attached, use `FT_ListDevices` / `FT_OpenEx` to target a specific one.
- Default SPI clock is a conservative 10 MHz for signal-integrity margin on
  jumper wires; raise it with `-c` once your wiring is solid (up to ~30 MHz).
- Verified against the command sets of IS25LP04 (ISSI, 4 Mbit), W25Q64
  (Winbond, 64 Mbit), GD25B64 (GigaDevice, 64 Mbit) and MX25L25645 (Macronix 1 Gbit) - all four use the
  opcodes above and the standard JEDEC capacity-byte size encoding.

  ## 8. Test Cases

- Mass Erase and Blank check a `W25Q32BV` (4MB flash) @ 10MHz
  ```
  ********        FT_SPI_PROG - version 1.0.0 , April 2026 - by Michael W. Helmy        ********
  
  JEDEC ID: Manufacturer=0xEF  MemoryType=0x40  Capacity=0x16
  Detected flash size: 4194304 bytes (32.00 Mbit)
  Addressing: 3-byte, SPI clock target: 10000000 Hz
  Sending WREN + Chip Erase (0xC7)...
  Waiting for erase to complete (this can take tens of seconds)...
  Mass erase complete.
  Mass erase took 4.594 seconds.
  Blank-checking 4194304 bytes from 0x00000000...
    4194304 / 4194304 bytes
  Blank check PASSED: all 4194304 bytes are 0xFF.
  Blank check took 3.984 seconds.
  ```
- Program and Verify a 4MB binary file @ 10MHz
  ```
  ********        FT_SPI_PROG - version 1.0.0 , April 2026 - by Michael W. Helmy        ********

  JEDEC ID: Manufacturer=0xEF  MemoryType=0x40  Capacity=0x16
  Detected flash size: 4194304 bytes (32.00 Mbit)
  Addressing: 3-byte, SPI clock target: 10000000 Hz
  Programming 4194304 bytes from ..\Debug\flash_dump.bin to 0x00000000...
    4194304 / 4194304 bytes
  Program complete.
  Program took 18.594 seconds.
  Verifying 4194304 bytes against 0x00000000...
    4194304 / 4194304 bytes
  Verify PASSED: readback matches the input file.
  Verify took 4.000 seconds.
  ```
- Mass Erase, Blank Check, Program, and Verify `MX25L25645G` (1 Gbit) @ 10MHz
  ```
  ********        FT_SPI_PROG - version 1.0.0 , April 2026 - by Michael W. Helmy        ********

  JEDEC ID: Manufacturer=0xC2  MemoryType=0x20  Capacity=0x19
  Detected flash size: 33554432 bytes (256.00 Mbit)
  Addressing: 4-byte, SPI clock target: 10000000 Hz
  Sending WREN + Chip Erase (0xC7)...
  Waiting for erase to complete (this can take tens of seconds)...
  Mass erase complete.
  Mass erase took 83.468 seconds.
  Blank-checking 33554432 bytes from 0x00000000...
    33554432 / 33554432 bytes
  Blank check PASSED: all 33554432 bytes are 0xFF.
  Blank check took 32.282 seconds.
  Programming 33554432 bytes from dummy_test_data.bin to 0x00000000...
    33554432 / 33554432 bytes
  Program complete.
  Program took 106.593 seconds.
  Verifying 33554432 bytes against 0x00000000...
    33554432 / 33554432 bytes
  Verify PASSED: readback matches the input file.
  Verify took 32.235 seconds.
  ```

## 9. License

This project is licensed under the MIT License — see [LICENSE](LICENSE) for details.
