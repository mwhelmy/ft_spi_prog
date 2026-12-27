/*
 * FT_SPI_PROG.c
 *
 * Raw MPSSE SPI NOR flash programmer for FTDI FT232H / FT2232H.
 *
 * Talks directly to FTD2XX.DLL (D2XX driver) and hand-builds MPSSE
 * command bytes. Does NOT use FTDI's LibMPSSE-SPI wrapper, to keep the
 * byte stream minimal and the USB transfer throughput as high as possible.
 *
 * ===========================================================================
 * VERSION 2 - performance rewrite
 * ===========================================================================
 * Measurement on v1 (4 MB file): ~82 s to program at 10 MHz, ~77 s at 30 MHz.
 * Tripling the SPI clock barely moved the needle, which was the giveaway
 * that the SPI bit-clock time was never the bottleneck - the actual wire
 * time for a 256-byte page is ~200 us at 10 MHz, totally dwarfed by what
 * was actually costing time:
 *
 *   1. SpiWaitWIP() slept a fixed 5 ms between every "is it still busy?"
 *      poll. A page program typically finishes in well under 1 ms, so on
 *      nearly every page the flash was already done before the code even
 *      bothered to check again - but it paid the 5 ms penalty anyway.
 *      16384 pages x 5 ms = ~82 s, which lines up almost exactly with the
 *      measured total. This was, for all practical purposes, the entire
 *      bottleneck. Fixed by polling back-to-back with no artificial delay
 *      for page-program waits (mass erase, which completes in seconds to
 *      minutes anyway, keeps a relaxed poll interval - there's nothing to
 *      gain by hammering the bus there).
 *
 *   2. Each page program issued ~10 separate FT_Write() calls (CS toggle,
 *      WREN opcode, CS toggle, CS toggle, address header, page data, CS
 *      toggle), each a distinct USB transaction with its own fixed
 *      overhead. These are now batched: every logical SPI transaction
 *      (CS assert -> opcode/address/data -> CS deassert, and status polls)
 *      is built into one in-memory buffer and sent with a single
 *      FT_Write() call via a small CmdBuilder helper, regardless of how
 *      many MPSSE opcodes it contains - the FTDI chip executes the whole
 *      queued byte stream in order either way.
 *
 * Net effect: SPI clock speed (-c) now actually matters again, since the
 * fixed per-page overhead that used to swamp it has been removed.
 * ===========================================================================
 * VERSION 2.1 - fixed two issues found in 2.0
 * ===========================================================================
 *   1. Programming got SLOWER in 2.0 (122 s vs 82 s in 1.0 for the same
 *      4 MB file at 10 MHz) despite the changes above. Root cause: Recv()
 *      fell back to Sleep(1) whenever the FTDI queue was momentarily
 *      empty. In 1.0 this was harmless, because the fixed 5 ms wait
 *      before each poll had already given the device time to reply, so
 *      the queue was essentially never empty by the time Recv() checked.
 *      Once that 5 ms wait was removed in 2.0, Recv() started checking
 *      immediately after sending - before the device's 1-byte reply had
 *      any chance to arrive over USB - hitting the empty-queue/Sleep(1)
 *      path on nearly every poll. Windows' default timer resolution
 *      commonly makes Sleep(1) actually take ~15.6 ms, not 1 ms, so this
 *      ended up *worse* than the 5 ms delay it replaced. Fixed by having
 *      Recv() busy-spin (no sleep) for a short bounded window - a 1-3
 *      byte MPSSE reply normally arrives in well under a millisecond -
 *      and only falling back to Sleep(1) if genuinely nothing has
 *      arrived after a few milliseconds.
 *   2. -b (blank check) can now be combined with -e (mass erase): it runs
 *      the blank check immediately after the erase completes, to confirm
 *      the chip actually came out erased. -b still also works standalone,
 *      as before; it's just no longer forced to be mutually exclusive
 *      with -e specifically (it remains mutually exclusive with -d / -p).
 * ===========================================================================
 *
 * Build: Visual Studio 2019+ (see README.md). Requires ftd2xx.h / ftd2xx.lib
 * / ftd2xx.dll from the FTDI CDM/D2XX driver package (not redistributed here).
 *
 * Usage:
 *   FT_SPI_PROG.exe                                   -> autodetect / ID check only
 *   FT_SPI_PROG.exe -e|-d|-p|-b [-a <addr>] [-f <file>] [-c <clock_hz>]
 *   FT_SPI_PROG.exe -p -v -f <file> [-a <addr>] [-c <clock_hz>]  -> program, then verify
 *   FT_SPI_PROG.exe -v   -f <file> [-a <addr>] [-c <clock_hz>]  -> verify only (no programming)
 *
 *   (no args)      Open the FTDI device, read the flash's JEDEC ID (9Fh),
 *                  print manufacturer/device/size, and exit. No erase/
 *                  dump/program/blank-check/verify is performed. Use this
 *                  to confirm wiring.
 *   -e             Mass erase (chip erase). Flash size is auto-detected
 *                  from the JEDEC ID (capacity byte), no -s needed.
 *   -d             Dump flash contents to <file.bin>
 *   -p             Program flash from <file.bin>
 *   -b             Blank check: read the flash and confirm every byte is
 *                  0xFF (erased). Non-zero exit code if it isn't blank.
 *                  Can stand alone, or be combined with -e to blank-check
 *                  the chip right after erasing it.
 *   -v             Verify: read back flash starting at -a for the length
 *                  of <file.bin> and compare it against that file.
 *                  Combined with -p, this runs right after programming
 *                  (verifying what was just written). Used by itself
 *                  (no -e/-d/-p/-b), it just compares the flash's
 *                  current contents against <file.bin> without writing
 *                  anything - still requires -f.
 *   -a <addr>      Optional start address (decimal or 0x.. hex). Default 0.
 *   -f <file.bin>  Output file for -d; input file for -p and for -v.
 *   -c <clock_hz>  Optional SPI clock in Hz (default 10000000 = 10 MHz).
 *                  FT232H/FT2232H max practical SPI clock is ~30 MHz.
 *
 * Flash size is never taken from the command line: every operation reads
 * the JEDEC ID (9Fh) first and decodes the capacity byte as log2(bytes),
 * which is the convention used by essentially all mainstream SPI NOR
 * vendors (Winbond, GigaDevice, ISSI, Macronix, Micron, Spansion/Cypress...).
 *
 * Each operation (erase, dump, program, verify, blank check) prints how
 * long it took.
 *
 * Examples:
 *   FT_SPI_PROG.exe
 *   FT_SPI_PROG.exe -e
 *   FT_SPI_PROG.exe -d -a 0 -f dump.bin
 *   FT_SPI_PROG.exe -p -a 0 -f image.bin -v
 *   FT_SPI_PROG.exe -v -a 0 -f image.bin
 *   FT_SPI_PROG.exe -b
 *   FT_SPI_PROG.exe -e -b
 *
 * Exit codes:
 *   0  Success
 *   1  File not found / could not open input or output file
 *   2  Invalid command-line arguments / usage error
 *   3  FTDI device not found / could not open or configure it
 *   4  FTDI (D2XX) communication error (write/read failure)
 *   5  Flash chip not detected (no/garbage response to JEDEC ID)
 *   6  Flash operation timed out (erase/program WIP never cleared)
 *   7  Start address out of range, or input file too large for the flash
 *   8  File read/write error (distinct from "file not found")
 *   9  Blank check failed (a non-0xFF byte was found)
 *  10  Post-program verification failed (readback didn't match the file)
 */

 /* MSVC flags fopen/fread/etc. as "unsafe" and suggests the _s variants
    (fopen_s, etc). This program is also meant to build with other
    compilers (e.g. MinGW), so rather than rewrite every call site with
    MSVC-only _s functions, just silence the deprecation warning. Must be
    defined before any CRT header (stdio.h) is included. */
#define _CRT_SECURE_NO_WARNINGS

#include <windows.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <io.h>     /* _isatty, _fileno - used to detect output redirection */
#include "ftd2xx.h"

#define FT_SPI_PROG_VERSION "1.0.0"

    /* ------------------------------------------------------------------- */
    /* Exit codes                                                            */
    /* ------------------------------------------------------------------- */
#define EXIT_OK                     0
#define EXIT_ERR_FILE_NOT_FOUND     1
#define EXIT_ERR_ARGS               2
#define EXIT_ERR_FTDI_OPEN          3
#define EXIT_ERR_FTDI_IO            4
#define EXIT_ERR_FLASH_NOT_DETECTED 5
#define EXIT_ERR_TIMEOUT            6
#define EXIT_ERR_RANGE              7
#define EXIT_ERR_FILE_IO            8
#define EXIT_ERR_BLANK_CHECK_FAILED 9
#define EXIT_ERR_VERIFY_FAILED      10

/* ------------------------------------------------------------------- */
/* MPSSE opcodes (FTDI AN_108)                                          */
/* ------------------------------------------------------------------- */
#define MPSSE_SET_DATA_BITS_LOW   0x80
#define MPSSE_GET_DATA_BITS_LOW   0x81
#define MPSSE_SET_DATA_BITS_HIGH  0x82
#define MPSSE_GET_DATA_BITS_HIGH  0x83
#define MPSSE_DISABLE_CLK_DIV5    0x8A
#define MPSSE_ENABLE_CLK_DIV5     0x8B
#define MPSSE_ENABLE_3PHASE       0x8C
#define MPSSE_DISABLE_3PHASE      0x8D
#define MPSSE_ENABLE_ADAPTIVE     0x96
#define MPSSE_DISABLE_ADAPTIVE    0x97
#define MPSSE_SET_CLOCK_DIVISOR   0x86
#define MPSSE_SEND_IMMEDIATE      0x87
#define MPSSE_LOOPBACK_OFF        0x85

/* Data shift commands, MSB first */
#define MPSSE_WRITE_BYTES_NEG     0x11  /* clock bytes out, -ve edge  */
#define MPSSE_READ_BYTES_POS      0x20  /* clock bytes in,  +ve edge  */

/* ADBUS pin bit positions (standard FTDI SPI pinout) */
#define PIN_SK   0x01   /* ADBUS0 - SCLK */
#define PIN_DO   0x02   /* ADBUS1 - MOSI */
#define PIN_DI   0x04   /* ADBUS2 - MISO */
#define PIN_CS   0x08   /* ADBUS3 - CS#  */

/* ------------------------------------------------------------------- */
/* SPI NOR flash opcodes (JEDEC standard)                                */
/* ------------------------------------------------------------------- */
#define OPCODE_WREN        0x06
#define OPCODE_WRDI        0x04
#define OPCODE_RDSR        0x05
#define OPCODE_RDID        0x9F
#define OPCODE_FAST_READ   0x0B  /* 3-byte address + 1 dummy byte */
#define OPCODE_FAST_READ4  0x0C  /* 4-byte address + 1 dummy byte */
#define OPCODE_PP          0x02  /* page program, 3-byte address */
#define OPCODE_PP4         0x12  /* page program, 4-byte address */
#define OPCODE_CHIP_ERASE  0xC7
#define OPCODE_EN4B        0xB7
#define OPCODE_EX4B        0xE9

#define SR_WIP             0x01  /* write-in-progress bit of status register */

#define FLASH_PAGE_SIZE    256UL

/* JEDEC RDID capacity-byte decoding: size_in_bytes = 1 << capacity_byte.
   This is the convention used by Winbond, GigaDevice, ISSI, Macronix,
   Micron, Cypress/Spansion and most other mainstream SPI NOR vendors.
   Valid range covers 64 KB .. 4 GB devices. */
#define JEDEC_CAP_MIN      8
#define JEDEC_CAP_MAX      31

static DWORD g_clockHz = 10000000; /* default 10 MHz */

/* Set once at startup: 1 if stdout is an interactive console, 0 if it has
   been redirected to a file or piped into something else. Long-running
   operations use this to decide how to print progress (see ProgressUpdate
   below) - a live console gets an in-place "\r" updated line, a redirected
   file gets clean, newline-terminated milestone lines instead. */
static int g_isConsole = 1;

static void InitConsoleDetect(void)
{
    g_isConsole = _isatty(_fileno(stdout));
}

/* ------------------------------------------------------------------- */
/* Timing helpers                                                       */
/* ------------------------------------------------------------------- */
static ULONGLONG TimeNowMs(void)
{
    return GetTickCount64();
}

static void PrintElapsed(const char* label, ULONGLONG startMs)
{
    ULONGLONG endMs = TimeNowMs();
    double secs = (double)(endMs - startMs) / 1000.0;
    printf("%s took %.3f seconds.\n", label, secs);
}

/* ------------------------------------------------------------------- */
/* Progress printing (console-aware)                                    */
/* ------------------------------------------------------------------- */
/* On a real console: a single line updated in place with "\r", like
   before. When redirected to a file/pipe: "\r" would just be written
   as a literal, invisible control byte, so instead print a clean
   newline-terminated line only every ~10% to avoid flooding the log. */
typedef struct {
    int lastMilestone;
} ProgressState;

static void ProgressInit(ProgressState* ps)
{
    ps->lastMilestone = -1;
}

static void ProgressUpdate(ProgressState* ps, unsigned long done, unsigned long total)
{
    if (g_isConsole) {
        printf("\r  %lu / %lu bytes", done, total);
        fflush(stdout);
        return;
    }

    int pct = (total > 0) ? (int)(((unsigned long long)done * 100ULL) / total) : 100;
    int milestone = (pct / 10) * 10;
    if (milestone != ps->lastMilestone || done >= total) {
        printf("  %lu / %lu bytes (%d%%)\n", done, total, pct);
        fflush(stdout);
        ps->lastMilestone = milestone;
    }
}

/* Call once after the progress loop finishes. Only needed to terminate the
   in-place console line with a newline; a redirected log already ends each
   milestone with its own newline, so nothing extra is printed there. */
static void ProgressFinish(void)
{
    if (g_isConsole) {
        printf("\n");
    }
}

/* ------------------------------------------------------------------- */
/* Error helpers                                                        */
/* ------------------------------------------------------------------- */
static void Fail(int code, const char* msg)
{
    fprintf(stderr, "ERROR: %s\n", msg);
    exit(code);
}

static void FailFT(int code, const char* msg, FT_STATUS st)
{
    fprintf(stderr, "ERROR: %s (FT_STATUS=%d)\n", msg, (int)st);
    exit(code);
}

/* ------------------------------------------------------------------- */
/* Low level D2XX byte I/O                                              */
/* ------------------------------------------------------------------- */
static void Send(FT_HANDLE h, const BYTE* buf, DWORD len)
{
    DWORD written = 0;
    FT_STATUS st = FT_Write(h, (LPVOID)buf, len, &written);
    if (st != FT_OK) FailFT(EXIT_ERR_FTDI_IO, "FT_Write failed", st);
    if (written != len) Fail(EXIT_ERR_FTDI_IO, "FT_Write short write");
}

/* v2.0 regression: this used to fall back to Sleep(1) the instant the
   queue was empty. That was harmless in v1, where the *caller* (the old
   fixed 5 ms WIP poll interval) had already given the device plenty of
   time to respond before checking, so the queue was essentially always
   non-empty by the time Recv() looked. Once SpiWaitWIP's artificial delay
   was removed (see the v2 changelog above), Recv() started getting called
   immediately after Send() - before the device's tiny 1-3 byte reply had
   any chance to travel back over USB - so it hit the empty-queue branch on
   nearly every single poll. Windows' default timer resolution commonly
   makes Sleep(1) actually take ~15.6 ms, not 1 ms, so what looked like a
   harmless fallback turned into a *worse* per-poll penalty than the 5 ms
   delay v2 was trying to remove (hence programming getting slower, not
   faster). Fix: busy-spin checking the queue with no sleep at all for a
   short bounded window - a 1-3 byte MPSSE response normally arrives in
   well under a millisecond - and only fall back to Sleep(1) if nothing
   has shown up after a few milliseconds, which would be unusual. */
static void Recv(FT_HANDLE h, BYTE* buf, DWORD len)
{
    DWORD total = 0;
    DWORD spinStart = GetTickCount();
    while (total < len) {
        DWORD queued = 0;
        FT_STATUS st = FT_GetQueueStatus(h, &queued);
        if (st != FT_OK) FailFT(EXIT_ERR_FTDI_IO, "FT_GetQueueStatus failed", st);
        if (queued == 0) {
            if (GetTickCount() - spinStart > 5) {
                /* Genuinely unusual - the device hasn't replied in 5+ ms.
                   Stop busy-spinning and wait instead. */
                Sleep(1);
            }
            continue;
        }
        DWORD toRead = queued;
        if (toRead > (len - total)) toRead = len - total;
        DWORD got = 0;
        st = FT_Read(h, buf + total, toRead, &got);
        if (st != FT_OK) FailFT(EXIT_ERR_FTDI_IO, "FT_Read failed", st);
        total += got;
        spinStart = GetTickCount(); /* reset the spin budget for any remaining bytes */
    }
}

/* ------------------------------------------------------------------- */
/* MPSSE command batching (CmdBuilder)                                   */
/* ------------------------------------------------------------------- */
/* v1 issued a separate FT_Write() for every single MPSSE opcode (CS
   toggle, opcode byte, address bytes, data...) - a page program ended up
   as ~10 distinct USB transactions, each paying its own fixed overhead.
   The FTDI MPSSE engine just executes whatever byte stream it receives,
   in order, regardless of how many USB packets carried it - so an entire
   logical SPI transaction (CS low -> opcode/address/data -> CS high, or a
   status-register poll) can be assembled into one buffer and sent with a
   single FT_Write(). CmdBuilder does that assembly; CB_Flush() is the one
   point where bytes actually go out over USB (and, if any reads were
   queued, where the single matching Recv() happens). */
#define CMDBUF_MAX 512 /* largest real use: WREN + PP header+256B page ~= 290 bytes */

typedef struct {
    BYTE buf[CMDBUF_MAX];
    DWORD len;
    DWORD readLen; /* total bytes requested by any CB_ReadBytes() calls so far */
} CmdBuilder;

static void CB_Init(CmdBuilder* cb)
{
    cb->len = 0;
    cb->readLen = 0;
}

static void CB_Append(CmdBuilder* cb, const BYTE* data, DWORD n)
{
    if (cb->len + n > CMDBUF_MAX) {
        Fail(EXIT_ERR_FTDI_IO, "Internal error: MPSSE command buffer overflow");
    }
    memcpy(cb->buf + cb->len, data, n);
    cb->len += n;
}

static void CB_SetCS(CmdBuilder* cb, int assertLow)
{
    BYTE cmd[3];
    BYTE value = assertLow ? 0x00 : PIN_CS; /* CS active low */
    cmd[0] = MPSSE_SET_DATA_BITS_LOW;
    cmd[1] = value;
    cmd[2] = (PIN_SK | PIN_DO | PIN_CS); /* direction: SK,DO,CS outputs; DI input */
    CB_Append(cb, cmd, 3);
}

/* Queues "clock these bytes out" (we don't care what comes back on MISO). */
static void CB_WriteBytes(CmdBuilder* cb, const BYTE* data, DWORD n)
{
    if (n == 0) return;
    BYTE hdr[3];
    DWORD k = n - 1;
    hdr[0] = MPSSE_WRITE_BYTES_NEG;
    hdr[1] = (BYTE)(k & 0xFF);
    hdr[2] = (BYTE)((k >> 8) & 0xFF);
    CB_Append(cb, hdr, 3);
    CB_Append(cb, data, n);
}

/* Queues "clock N bytes in"; the actual returned data comes back via the
   readBufOut buffer passed to CB_Flush(), not through this buffer. */
static void CB_ReadBytes(CmdBuilder* cb, DWORD n)
{
    if (n == 0) return;
    BYTE hdr[4];
    DWORD k = n - 1;
    hdr[0] = MPSSE_READ_BYTES_POS;
    hdr[1] = (BYTE)(k & 0xFF);
    hdr[2] = (BYTE)((k >> 8) & 0xFF);
    hdr[3] = MPSSE_SEND_IMMEDIATE; /* flush now rather than waiting on the latency timer */
    CB_Append(cb, hdr, 4);
    cb->readLen += n;
}

/* WREN is CS-low, opcode, CS-high - queued as a unit so callers can chain
   it directly in front of the command it's enabling (erase/program)
   without a separate FT_Write() for it. */
static void CB_WriteEnable(CmdBuilder* cb)
{
    BYTE opcode = OPCODE_WREN;
    CB_SetCS(cb, 1);
    CB_WriteBytes(cb, &opcode, 1);
    CB_SetCS(cb, 0);
}

/* Sends the whole queued command buffer in a single FT_Write(), then - if
   any CB_ReadBytes() calls were queued - reads all of their combined
   output in a single Recv() call into readBufOut (must be large enough
   for cb->readLen bytes; pass NULL if nothing was queued to read). */
static void CB_Flush(FT_HANDLE h, CmdBuilder* cb, BYTE* readBufOut)
{
    if (cb->len > 0) {
        Send(h, cb->buf, cb->len);
    }
    if (cb->readLen > 0) {
        Recv(h, readBufOut, cb->readLen);
    }
}

/* ------------------------------------------------------------------- */
/* MPSSE / device init                                                  */
/* ------------------------------------------------------------------- */
static DWORD ClockDivisorFromHz(DWORD hz)
{
    /* After MPSSE_DISABLE_CLK_DIV5, base clock = 60 MHz on FT232H/FT2232H.
       Freq = 60MHz / ((1 + divisor) * 2)  =>  divisor = 60MHz/(2*Freq) - 1 */
    if (hz == 0) hz = 1000000;
    if (hz > 30000000) hz = 30000000;
    long div = (long)(60000000UL / (2UL * hz)) - 1;
    if (div < 0) div = 0;
    if (div > 0xFFFF) div = 0xFFFF;
    return (DWORD)div;
}

static FT_HANDLE OpenMPSSE(DWORD clockHz)
{
    FT_HANDLE h = NULL;
    FT_STATUS st;

    st = FT_Open(0, &h); /* first FTDI device / channel A */
    if (st != FT_OK) FailFT(EXIT_ERR_FTDI_OPEN, "FT_Open failed (no FT232H/FT2232H found at index 0?)", st);

    FT_ResetDevice(h);

    /* Purge buffers */
    FT_Purge(h, FT_PURGE_RX | FT_PURGE_TX);

    /* USB transfer sizes: bump for throughput */
    FT_SetUSBParameters(h, 65536, 65536);

    /* Disable event/error chars */
    FT_SetChars(h, 0, 0, 0, 0);

    /* Latency timer: lower = faster small-transfer turnaround */
    FT_SetLatencyTimer(h, 2);

    /* Required before entering MPSSE: reset bit mode, then set MPSSE mode */
    FT_SetBitMode(h, 0x00, 0x00);     /* reset */
    Sleep(5);
    FT_SetBitMode(h, 0x00, 0x02);     /* 0x02 = MPSSE mode */
    Sleep(5);

    st = FT_SetTimeouts(h, 5000, 5000);
    if (st != FT_OK) FailFT(EXIT_ERR_FTDI_OPEN, "FT_SetTimeouts failed", st);

    FT_Purge(h, FT_PURGE_RX | FT_PURGE_TX);

    /* Synchronise MPSSE: send a bogus opcode (0xAA) and expect "Bad Command" echo.
       This is the standard FTDI AN_135 synchronisation trick. */
    {
        BYTE bogus = 0xAA;
        BYTE resp[2];
        Send(h, &bogus, 1);
        Recv(h, resp, 2);
        if (resp[0] != 0xFA || resp[1] != 0xAA) {
            /* Not fatal on all cables/drivers, continue - some devices don't echo
               until the first real command is issued. */
        }
    }

    /* Configure clock: disable div-by-5 (60MHz base), disable adaptive clocking,
       disable 3-phase clocking (only needed for I2C), then set divisor. */
    {
        BYTE cfg[3];
        BYTE one = MPSSE_DISABLE_CLK_DIV5;
        Send(h, &one, 1);
        one = MPSSE_DISABLE_ADAPTIVE;
        Send(h, &one, 1);
        one = MPSSE_DISABLE_3PHASE;
        Send(h, &one, 1);

        DWORD div = ClockDivisorFromHz(clockHz);
        cfg[0] = MPSSE_SET_CLOCK_DIVISOR;
        cfg[1] = (BYTE)(div & 0xFF);
        cfg[2] = (BYTE)((div >> 8) & 0xFF);
        Send(h, cfg, 3);
    }

    /* Idle state: SK=0, DO=0, CS=1 (deasserted), DI input. ACBUS unused -> all input. */
    {
        BYTE low[3] = { MPSSE_SET_DATA_BITS_LOW,  PIN_CS, (PIN_SK | PIN_DO | PIN_CS) };
        BYTE high[3] = { MPSSE_SET_DATA_BITS_HIGH, 0x00, 0x00 };
        Send(h, low, 3);
        Send(h, high, 3);
    }

    {
        BYTE lb = MPSSE_LOOPBACK_OFF;
        Send(h, &lb, 1);
    }

    return h;
}

static void CloseMPSSE(FT_HANDLE h)
{
    FT_SetBitMode(h, 0x00, 0x00); /* back to reset/UART mode */
    FT_Close(h);
}

/* ------------------------------------------------------------------- */
/* SPI NOR flash commands                                               */
/* ------------------------------------------------------------------- */
static void SpiCmd(FT_HANDLE h, BYTE opcode)
{
    CmdBuilder cb;
    CB_Init(&cb);
    CB_SetCS(&cb, 1);
    CB_WriteBytes(&cb, &opcode, 1);
    CB_SetCS(&cb, 0);
    CB_Flush(h, &cb, NULL);
}

static BYTE SpiReadStatus(FT_HANDLE h)
{
    CmdBuilder cb;
    CB_Init(&cb);
    BYTE opcode = OPCODE_RDSR;
    CB_SetCS(&cb, 1);
    CB_WriteBytes(&cb, &opcode, 1);
    CB_ReadBytes(&cb, 1);
    CB_SetCS(&cb, 0);

    BYTE status = 0;
    CB_Flush(h, &cb, &status);
    return status;
}

/* fastPoll=1: used while waiting for a page program to finish. These
   normally complete in well under 1 ms, so poll back-to-back with no
   artificial delay - the USB round-trip of SpiReadStatus() itself already
   paces the loop. Only backs off (a 1 ms sleep) if it's taken an unusually
   large number of iterations, as a safety valve against busy-looping
   forever on a non-standard/slow chip.
   fastPoll=0: used for mass erase, which takes seconds to minutes - no
   benefit to tight polling there, so keep a relaxed 5 ms interval. */
static void SpiWaitWIP(FT_HANDLE h, DWORD timeoutMs, int fastPoll)
{
    DWORD start = GetTickCount();
    DWORD iterations = 0;
    for (;;) {
        BYTE sr = SpiReadStatus(h);
        if ((sr & SR_WIP) == 0) return;
        if (GetTickCount() - start > timeoutMs) {
            Fail(EXIT_ERR_TIMEOUT, "Timed out waiting for flash WIP (write-in-progress) to clear");
        }
        iterations++;
        if (!fastPoll) {
            Sleep(5);
        }
        else if (iterations > 200) {
            Sleep(1);
        }
        /* else: no delay for the common fast-poll case - see comment above. */
    }
}

static void SpiEnter4ByteMode(FT_HANDLE h)
{
    SpiCmd(h, OPCODE_EN4B);
}

/* Build a command+address header into buf, returns header length. */
static int BuildAddrHeader(BYTE* buf, BYTE opcode, DWORD addr, int use4Byte, int dummyByte)
{
    int n = 0;
    buf[n++] = opcode;
    if (use4Byte) {
        buf[n++] = (BYTE)((addr >> 24) & 0xFF);
    }
    buf[n++] = (BYTE)((addr >> 16) & 0xFF);
    buf[n++] = (BYTE)((addr >> 8) & 0xFF);
    buf[n++] = (BYTE)(addr & 0xFF);
    if (dummyByte) buf[n++] = 0x00;
    return n;
}

/* Raw JEDEC ID read (9Fh): returns mfg id, memory type, capacity byte. */
static void SpiReadIdRaw(FT_HANDLE h, BYTE id[3])
{
    CmdBuilder cb;
    CB_Init(&cb);
    BYTE opcode = OPCODE_RDID;
    id[0] = id[1] = id[2] = 0;
    CB_SetCS(&cb, 1);
    CB_WriteBytes(&cb, &opcode, 1);
    CB_ReadBytes(&cb, 3);
    CB_SetCS(&cb, 0);
    CB_Flush(h, &cb, id);
}

/* Reads the JEDEC ID and decodes the capacity byte as size = 1 << capacity.
   Returns 1 and fills outputs on success, 0 if no flash responded or the
   capacity byte doesn't look like a valid power-of-two size encoding. */
static int DetectFlash(FT_HANDLE h, BYTE* mfgOut, BYTE* memTypeOut, BYTE* capOut, DWORD* totalBytesOut)
{
    BYTE id[3];
    SpiReadIdRaw(h, id);

    int allZero = (id[0] == 0x00 && id[1] == 0x00 && id[2] == 0x00);
    int allFF = (id[0] == 0xFF && id[1] == 0xFF && id[2] == 0xFF);
    if (allZero || allFF) {
        return 0; /* nothing on the bus / no response */
    }

    if (id[2] < JEDEC_CAP_MIN || id[2] > JEDEC_CAP_MAX) {
        return 0; /* capacity byte isn't a plausible power-of-two size */
    }

    *mfgOut = id[0];
    *memTypeOut = id[1];
    *capOut = id[2];
    *totalBytesOut = (1UL << id[2]);
    return 1;
}

static void SpiMassErase(FT_HANDLE h)
{
    ULONGLONG t0 = TimeNowMs();
    printf("Sending WREN + Chip Erase (0x%02X)...\n", OPCODE_CHIP_ERASE);

    CmdBuilder cb;
    CB_Init(&cb);
    CB_WriteEnable(&cb);
    BYTE erase = OPCODE_CHIP_ERASE;
    CB_SetCS(&cb, 1);
    CB_WriteBytes(&cb, &erase, 1);
    CB_SetCS(&cb, 0);
    CB_Flush(h, &cb, NULL);

    printf("Waiting for erase to complete (this can take tens of seconds)...\n");
    SpiWaitWIP(h, 300000, 0); /* up to 5 minutes for large chips; relaxed poll interval */
    printf("Mass erase complete.\n");
    PrintElapsed("Mass erase", t0);
}

static void SpiReadBlock(FT_HANDLE h, DWORD addr, BYTE* out, DWORD len, int use4Byte)
{
    BYTE hdr[6];
    int hlen = BuildAddrHeader(hdr, use4Byte ? OPCODE_FAST_READ4 : OPCODE_FAST_READ, addr, use4Byte, 1);

    CmdBuilder cb;
    CB_Init(&cb);
    CB_SetCS(&cb, 1);
    CB_WriteBytes(&cb, hdr, (DWORD)hlen);
    CB_ReadBytes(&cb, len);
    CB_SetCS(&cb, 0);
    CB_Flush(h, &cb, out);
}

static void SpiPageProgram(FT_HANDLE h, DWORD addr, const BYTE* data, DWORD len, int use4Byte)
{
    BYTE hdr[5];
    int hlen = BuildAddrHeader(hdr, use4Byte ? OPCODE_PP4 : OPCODE_PP, addr, use4Byte, 0);

    CmdBuilder cb;
    CB_Init(&cb);
    CB_WriteEnable(&cb);
    CB_SetCS(&cb, 1);
    CB_WriteBytes(&cb, hdr, (DWORD)hlen);
    CB_WriteBytes(&cb, data, len);
    CB_SetCS(&cb, 0);
    CB_Flush(h, &cb, NULL);

    SpiWaitWIP(h, 5000, 1); /* fast poll: page program normally finishes in well under 5 ms */
}

/* ------------------------------------------------------------------- */
/* High level operations                                                */
/* ------------------------------------------------------------------- */
static void DoDump(FT_HANDLE h, DWORD startAddr, DWORD totalBytes, const char* path, int use4Byte)
{
    ULONGLONG t0 = TimeNowMs();

    FILE* fp = fopen(path, "wb");
    if (!fp) Fail(EXIT_ERR_FILE_NOT_FOUND, "Could not open output file for dump");

    const DWORD CHUNK = 65536;
    BYTE* buf = (BYTE*)malloc(CHUNK);
    if (!buf) { fclose(fp); Fail(EXIT_ERR_FTDI_IO, "Out of memory"); }

    DWORD remaining = totalBytes - startAddr;
    DWORD addr = startAddr;
    DWORD done = 0;
    ProgressState ps;
    ProgressInit(&ps);

    printf("Dumping %lu bytes from 0x%08lX to %s...\n",
        (unsigned long)remaining, (unsigned long)startAddr, path);

    while (remaining > 0) {
        DWORD n = (remaining > CHUNK) ? CHUNK : remaining;
        SpiReadBlock(h, addr, buf, n, use4Byte);
        if (fwrite(buf, 1, n, fp) != n) {
            free(buf);
            fclose(fp);
            Fail(EXIT_ERR_FILE_IO, "Write to output file failed");
        }
        addr += n;
        remaining -= n;
        done += n;
        ProgressUpdate(&ps, (unsigned long)done, (unsigned long)totalBytes);
    }
    ProgressFinish();
    printf("Dump complete.\n");

    free(buf);
    fclose(fp);

    PrintElapsed("Dump", t0);
}

/* Reads back [startAddr, startAddr+fsize) and compares it against fileBuf.
   Returns 1 if identical, 0 on first mismatch (details are printed). */
static int VerifyAgainstBuffer(FT_HANDLE h, DWORD startAddr, const BYTE* fileBuf, long fsize, int use4Byte)
{
    const DWORD CHUNK = 65536;
    BYTE* buf = (BYTE*)malloc(CHUNK);
    if (!buf) Fail(EXIT_ERR_FTDI_IO, "Out of memory");

    long offset = 0;
    DWORD addr = startAddr;
    int ok = 1;
    ProgressState ps;
    ProgressInit(&ps);

    printf("Verifying %ld bytes against 0x%08lX...\n", fsize, (unsigned long)startAddr);

    while (offset < fsize) {
        DWORD n = (DWORD)((fsize - offset) > (long)CHUNK ? CHUNK : (fsize - offset));
        SpiReadBlock(h, addr, buf, n, use4Byte);
        if (memcmp(buf, fileBuf + offset, n) != 0) {
            DWORD i;
            if (g_isConsole) printf("\n");
            for (i = 0; i < n; i++) {
                if (buf[i] != fileBuf[offset + i]) {
                    printf("Verify MISMATCH at offset 0x%08lX: expected 0x%02X, read 0x%02X\n",
                        (unsigned long)(addr + i), fileBuf[offset + i], buf[i]);
                    break;
                }
            }
            ok = 0;
            break;
        }
        addr += n;
        offset += n;
        ProgressUpdate(&ps, (unsigned long)offset, (unsigned long)fsize);
    }
    if (ok) {
        ProgressFinish();
        printf("Verify PASSED: readback matches the input file.\n");
    }

    free(buf);
    return ok;
}

/* Reads an entire file into a malloc'd buffer. Used by both -p (the data to
   write) and -v (the data to compare against). Exits via Fail() on error,
   so callers can assume a non-NULL return with *outSize > 0. */
static BYTE* LoadFileForCompare(const char* path, long* outSize)
{
    FILE* fp = fopen(path, "rb");
    if (!fp) Fail(EXIT_ERR_FILE_NOT_FOUND, "Could not open input file");

    fseek(fp, 0, SEEK_END);
    long fsize = ftell(fp);
    fseek(fp, 0, SEEK_SET);
    if (fsize <= 0) { fclose(fp); Fail(EXIT_ERR_FILE_IO, "Input file is empty"); }

    BYTE* buf = (BYTE*)malloc((size_t)fsize);
    if (!buf) { fclose(fp); Fail(EXIT_ERR_FTDI_IO, "Out of memory"); }
    if (fread(buf, 1, (size_t)fsize, fp) != (size_t)fsize) {
        free(buf);
        fclose(fp);
        Fail(EXIT_ERR_FILE_IO, "Failed reading input file");
    }
    fclose(fp);

    *outSize = fsize;
    return buf;
}

/* Verify-only mode (-v without -e/-d/-p/-b): compares the flash's current
   contents against <file.bin> without writing anything. */
static void DoVerifyOnly(FT_HANDLE h, DWORD startAddr, DWORD totalBytes, const char* path, int use4Byte)
{
    ULONGLONG t0 = TimeNowMs();

    long fsize = 0;
    BYTE* fileBuf = LoadFileForCompare(path, &fsize);

    if ((DWORD)fsize > (totalBytes - startAddr)) {
        free(fileBuf);
        Fail(EXIT_ERR_RANGE, "Input file is larger than the flash space available from the start address");
    }

    int ok = VerifyAgainstBuffer(h, startAddr, fileBuf, fsize, use4Byte);
    PrintElapsed("Verify", t0);

    free(fileBuf);

    if (!ok) Fail(EXIT_ERR_VERIFY_FAILED, "Verification failed");
}

static void DoProgram(FT_HANDLE h, DWORD startAddr, DWORD totalBytes, const char* path, int use4Byte, int doVerify)
{
    ULONGLONG t0 = TimeNowMs();

    long fsize = 0;
    BYTE* fileBuf = LoadFileForCompare(path, &fsize);

    if ((DWORD)fsize > (totalBytes - startAddr)) {
        free(fileBuf);
        Fail(EXIT_ERR_RANGE, "Input file is larger than the flash space available from the start address");
    }

    printf("Programming %ld bytes from %s to 0x%08lX...\n", fsize, path, (unsigned long)startAddr);

    long offset = 0;
    DWORD addr = startAddr;
    ProgressState ps;
    ProgressInit(&ps);
    while (offset < fsize) {
        DWORD pageOffset = addr % FLASH_PAGE_SIZE;
        DWORD spaceInPage = FLASH_PAGE_SIZE - pageOffset;
        DWORD remainingInFile = (DWORD)(fsize - offset);
        DWORD chunk = (spaceInPage < remainingInFile) ? spaceInPage : remainingInFile;

        SpiPageProgram(h, addr, fileBuf + offset, chunk, use4Byte);

        addr += chunk;
        offset += chunk;
        ProgressUpdate(&ps, (unsigned long)offset, (unsigned long)fsize);
    }
    ProgressFinish();
    printf("Program complete.\n");
    PrintElapsed("Program", t0);

    if (doVerify) {
        ULONGLONG tv0 = TimeNowMs();
        int ok = VerifyAgainstBuffer(h, startAddr, fileBuf, fsize, use4Byte);
        PrintElapsed("Verify", tv0);
        if (!ok) {
            free(fileBuf);
            Fail(EXIT_ERR_VERIFY_FAILED, "Post-program verification failed");
        }
    }

    free(fileBuf);
}

/* Reads the whole requested range and confirms every byte is 0xFF (erased).
   Prints the offset/value of the first non-blank byte it finds. */
static void DoBlankCheck(FT_HANDLE h, DWORD startAddr, DWORD totalBytes, int use4Byte)
{
    ULONGLONG t0 = TimeNowMs();

    const DWORD CHUNK = 65536;
    BYTE* buf = (BYTE*)malloc(CHUNK);
    if (!buf) Fail(EXIT_ERR_FTDI_IO, "Out of memory");

    DWORD remaining = totalBytes - startAddr;
    DWORD addr = startAddr;
    DWORD done = 0;
    int blank = 1;
    DWORD firstBadAddr = 0;
    BYTE firstBadVal = 0;
    ProgressState ps;
    ProgressInit(&ps);

    printf("Blank-checking %lu bytes from 0x%08lX...\n",
        (unsigned long)remaining, (unsigned long)startAddr);

    while (remaining > 0) {
        DWORD n = (remaining > CHUNK) ? CHUNK : remaining;
        SpiReadBlock(h, addr, buf, n, use4Byte);
        DWORD i;
        for (i = 0; i < n; i++) {
            if (buf[i] != 0xFF) {
                if (blank) {
                    firstBadAddr = addr + i;
                    firstBadVal = buf[i];
                }
                blank = 0;
            }
        }
        addr += n;
        remaining -= n;
        done += n;
        ProgressUpdate(&ps, (unsigned long)done, (unsigned long)totalBytes);
    }
    ProgressFinish();

    free(buf);

    if (blank) {
        printf("Blank check PASSED: all %lu bytes are 0xFF.\n", (unsigned long)(totalBytes - startAddr));
        PrintElapsed("Blank check", t0);
    }
    else {
        printf("Blank check FAILED: first non-erased byte at 0x%08lX = 0x%02X\n",
            (unsigned long)firstBadAddr, firstBadVal);
        PrintElapsed("Blank check", t0);
        Fail(EXIT_ERR_BLANK_CHECK_FAILED, "Flash is not blank");
    }
}

/* ------------------------------------------------------------------- */
/* Argument parsing / main                                              */
/* ------------------------------------------------------------------- */
static void Usage(const char* argv0)
{
    fprintf(stderr,
        "\r\n********        FT_SPI_PROG - version %s , April 2026 - by Michael W. Helmy        ********\r\n\n"
        "Usage: %s                                        (autodetect / ID check only)\n"
        "       %s -e|-d|-p|-b [-a <start_address>] [-f <file.bin>] [-c <clock_hz>]\n"
        "       %s -e -b [-a <start_address>] [-c <clock_hz>]       (erase, then blank check)\n"
        "       %s -p -v -f <file.bin> [-a <addr>] [-c <clock_hz>]  (program, then verify)\n"
        "       %s -v    -f <file.bin> [-a <addr>] [-c <clock_hz>]  (verify only, no write)\n"
        "  -e            Mass erase (chip erase)\n"
        "  -d            Dump flash contents to <file.bin>\n"
        "  -p            Program flash from <file.bin>\n"
        "  -b            Blank check (confirm the flash reads all 0xFF). Can stand\n"
        "                alone, or combine with -e to blank-check right after erasing.\n"
        "  -v            Verify flash against <file.bin>. With -p, verifies right\n"
        "                after programming. By itself, just compares the flash's\n"
        "                current contents to the file (no write) - requires -f.\n"
        "  -a <addr>     Optional start address, decimal or 0x hex (default 0)\n"
        "  -f <file.bin> Output file (-d); input file for -p and for -v\n"
        "  -c <clock_hz> Optional SPI clock in Hz (default 10MHz)\n"
        "Flash size is auto-detected from the JEDEC ID (9Fh)\n"
        "Exit codes: \t0=OK\n\t\t1=file-not-found\n\t\t2=bad-args\n\t\t3=FTDI-open-failed\n"
        "            \t4=FTDI-IO-error\n\t\t5=flash-not-detected\n\t\t6=timeout\n\t\t7=range\n\t\t8=file-IO\n"
        "            \t9=blank-check-failed\n\t\t10=verify-failed\n",
        FT_SPI_PROG_VERSION, argv0, argv0, argv0, argv0, argv0);
}

static DWORD ParseNumber(const char* s)
{
    return (DWORD)strtoul(s, NULL, 0); /* handles 0x hex and decimal */
}

int main(int argc, char** argv)
{
    InitConsoleDetect();

    DWORD startAddr = 0;
    const char* filePath = NULL;
    int opErase = 0, opDump = 0, opProgram = 0, opBlankCheck = 0;
    int optVerify = 0;

    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], "-a") == 0 && i + 1 < argc) {
            startAddr = ParseNumber(argv[++i]);
        }
        else if (strcmp(argv[i], "-f") == 0 && i + 1 < argc) {
            filePath = argv[++i];
        }
        else if (strcmp(argv[i], "-c") == 0 && i + 1 < argc) {
            g_clockHz = ParseNumber(argv[++i]);
        }
        else if (strcmp(argv[i], "-e") == 0) {
            opErase = 1;
        }
        else if (strcmp(argv[i], "-d") == 0) {
            opDump = 1;
        }
        else if (strcmp(argv[i], "-p") == 0) {
            opProgram = 1;
        }
        else if (strcmp(argv[i], "-b") == 0) {
            opBlankCheck = 1;
        }
        else if (strcmp(argv[i], "-v") == 0) {
            optVerify = 1;
        }
        else if (strcmp(argv[i], "-h") == 0 || strcmp(argv[i], "--help") == 0) {
            Usage(argv[0]);
            return EXIT_OK;
        }
        else {
            fprintf(stderr, "Unknown argument: %s\n", argv[i]);
            Usage(argv[0]);
            return EXIT_ERR_ARGS;
        }
    }

    /* -d, -p, and -e are mutually exclusive with each other. -b is the one
       exception: it may stand alone, OR ride along with -e (erase, then
       confirm it actually came out blank) - but not with -d or -p. */
    int exclusiveOpCount = opDump + opProgram + opErase;
    if (exclusiveOpCount > 1) {
        fprintf(stderr, "Specify only one of -e, -d, -p\n");
        Usage(argv[0]);
        return EXIT_ERR_ARGS;
    }
    if (opBlankCheck && (opDump || opProgram)) {
        fprintf(stderr, "-b can only be combined with -e, or used by itself\n");
        Usage(argv[0]);
        return EXIT_ERR_ARGS;
    }

    /* -v either rides along with -p (verify right after programming), or - if
       none of -e/-d/-p/-b was given - stands on its own as a read-flash-and-
       compare-to-file operation. Any other combination (e.g. -v with -e,
       -d or -b) doesn't make sense. */
    int anySelectedOp = opErase || opDump || opProgram || opBlankCheck;
    int opVerifyOnly = 0;
    if (optVerify) {
        if (!anySelectedOp) {
            opVerifyOnly = 1;
        }
        else if (!opProgram) {
            fprintf(stderr, "-v can only be combined with -p, or used by itself\n");
            Usage(argv[0]);
            return EXIT_ERR_ARGS;
        }
        /* else: optVerify && opProgram -> verify-after-program, handled by DoProgram */
    }

    if (!anySelectedOp && !opVerifyOnly && argc > 1) {
        /* Args were given but none of them selected an operation (e.g. only -a/-c/-f). */
        Usage(argv[0]);
        return EXIT_ERR_ARGS;
    }
    if ((opDump || opProgram || opVerifyOnly) && filePath == NULL) {
        fprintf(stderr, "-f <file.bin> is required for dump, program and verify\n");
        return EXIT_ERR_ARGS;
    }

    FT_HANDLE h = OpenMPSSE(g_clockHz);

    BYTE mfg = 0, memType = 0, cap = 0;
    DWORD totalBytes = 0;
    int detected = DetectFlash(h, &mfg, &memType, &cap, &totalBytes);

    if (!detected) {
        CloseMPSSE(h);
        Fail(EXIT_ERR_FLASH_NOT_DETECTED,
            "Could not detect a SPI flash (no/garbage response to JEDEC ID 0x9F). "
            "Check wiring, power, and that CS/MOSI/MISO/SCLK are on the right pins.");
    }

    double mbit = (double)totalBytes * 8.0 / (1024.0 * 1024.0);
    printf("\r\n********        FT_SPI_PROG - version %s , April 2026 - by Michael W. Helmy        ********\r\n\n", FT_SPI_PROG_VERSION);
    printf("JEDEC ID: Manufacturer=0x%02X  MemoryType=0x%02X  Capacity=0x%02X\n", mfg, memType, cap);
    printf("Detected flash size: %lu bytes (%.2f Mbit)\n", (unsigned long)totalBytes, mbit);

    if (!anySelectedOp && !opVerifyOnly) {
        /* No operation requested: this was just a connection / ID check. */
        CloseMPSSE(h);
        return EXIT_OK;
    }

    int use4Byte = (totalBytes > 16UL * 1024UL * 1024UL); /* >16MB needs 4-byte addressing */
    printf("Addressing: %s, SPI clock target: %lu Hz\n",
        use4Byte ? "4-byte" : "3-byte", (unsigned long)g_clockHz);

    if (startAddr >= totalBytes) {
        CloseMPSSE(h);
        fprintf(stderr, "Start address 0x%08lX is beyond flash size (%lu bytes)\n",
            (unsigned long)startAddr, (unsigned long)totalBytes);
        return EXIT_ERR_RANGE;
    }

    if (use4Byte) {
        SpiEnter4ByteMode(h);
    }

    if (opErase) {
        SpiMassErase(h);
        if (opBlankCheck) {
            DoBlankCheck(h, startAddr, totalBytes, use4Byte);
        }
    }
    else if (opDump) {
        DoDump(h, startAddr, totalBytes, filePath, use4Byte);
    }
    else if (opProgram) {
        DoProgram(h, startAddr, totalBytes, filePath, use4Byte, optVerify);
    }
    else if (opBlankCheck) {
        DoBlankCheck(h, startAddr, totalBytes, use4Byte);
    }
    else if (opVerifyOnly) {
        DoVerifyOnly(h, startAddr, totalBytes, filePath, use4Byte);
    }

    CloseMPSSE(h);
    return EXIT_OK;
}
