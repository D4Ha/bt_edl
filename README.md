# bt_edl_tool

A command-line tool for reading and writing memory on Qualcomm Bluetooth SoCs
through HCI vendor commands in EDL (Emergency Download Loader) mode.

Tested on Qualcomm bluetooth found in:
- OnePlus13 **WCN7880** (brahma/ganges)
- Samsung A05s **WCN3990** (apache/cherokee)

Runs on a rooted Android device over the UART connection to the BT chip.

## Building

Requires Android NDK 27 (tested on aarch64-linux-android35-clang++).

```
make
adb push bt_edl_tool.arm64 /data/local/tmp/
adb shell chmod 755 /data/local/tmp/bt_edl_tool.arm64
```

## Setup

Before running the tool:

```bash
adb shell
su
setenforce 0
cd /data/local/tmp
```

SELinux must be permissive or the btpower ioctl and rfkill writes will fail.

## Arguments

```
-m, --mode <1|2>      Chip mode (required). 1 = WCN7880, 2 = WCN3990.
                      Controls the power-on sequence, response parsing,
                      and IBS behavior. There is no default.

-S, --stop            Stop the BT HAL service before doing anything.
                      The HAL holds the UART and btpower device exclusively.
                      Without this, the UART open will fail.

-n, --no-power        Skip the power cycle. Use when the chip is already
                      powered on from a previous run.

-w, --no-wake         Skip the IBS (In-Band Sleep) wake handshake.

-e, --no-edl          Skip EDL entry use when the chip
                      is already in EDL mode.

-t, --timeout <ms>    HCI response timeout in milliseconds. Default 3000.

-r, --rfkill <path>   Path to the rfkill state file for the BT chip.
                      Normally auto-detected. Use this if auto-detection
                      picks the wrong rfkill device.

-D, --start <addr>    Start address (hex) for a memory dump.

-E, --end <addr>      End address (hex) for a memory dump. The output
                      filename is a positional argument after all flags.
                      Reads 240 bytes per request. Stops on first failure.
                      Addresses must be even.

-W, --write <addr>    Address (hex) to write a 32-bit value. Must be
                      paired with -V. Multiple -W/-V pairs run in order
                      before any dump.

-V, --value <val>     32-bit value (hex) to write at the preceding -W
                      address.

-h, --help            Print usage.
```

Arguments after the flags are sent as raw HCI commands (hex strings). If a command does not start with 0x01, the tool prepends it.

## Examples

### WCN7880

Power cycle and enter EDL:
```
./bt_edl_tool.arm64 -m 1 -S
```

Read 16 bytes from 0x30000000:
```
./bt_edl_tool.arm64 -m 1 -n '01 00 FC 06 0B 00 00 00 30 10'
```

GetBuildInfo:
```
./bt_edl_tool.arm64 -m 1 -n '01 00 FC 01 20'
```

Dump 1 MB from 0x02800000:
```
./bt_edl_tool.arm64 -m 1 -S -D 02800000 -E 02900000 rom.bin
```

Write 0xDEADBEEF to 0x20020000 and read it back:
```
./bt_edl_tool.arm64 -m 1 -S -W 20020000 -V DEADBEEF -D 20020000 -E 20020010 test.bin
xxd test.bin
```

Dump 884 KB from 0x30000000:
```
./bt_edl_tool.arm64 -m 1 -S -D 30000000 -E 300DC000 btram.bin
```

Dump 160 KB from 0x20000000:
```
./bt_edl_tool.arm64 -m 1 -S -D 20000000 -E 20028000 ram.bin
```

### WCN3990

Power cycle and enter EDL:
```
./bt_edl_tool.arm64 -m 2 -S
```

Read 16 bytes from 0x00000000:
```
./bt_edl_tool.arm64 -m 2 -n '01 00 FC 06 0B 00 00 00 00 10'
```

GetBuildInfo:
```
./bt_edl_tool.arm64 -m 2 -n '01 00 FC 01 20'
```

Dump 416 KB from 0x00000000:
```
./bt_edl_tool.arm64 -m 2 -S -D 00000000 -E 00068000 ram.bin
```

Write 0xDEADBEEF to 0x00060000 and read it back:
```
./bt_edl_tool.arm64 -m 2 -S -W 00060000 -V DEADBEEF -D 00060000 -E 00060010 test.bin
xxd test.bin
```

Dump ROM from 0x10000000:
```
./bt_edl_tool.arm64 -m 2 -S -D 10000000 -E 100CB000 rom.bin
```

Multiple writes and readback:
```
./bt_edl_tool.arm64 -m 2 -S \
    -W 00060000 -V 41414141 \
    -W 00060004 -V 42424242 \
    -D 00060000 -E 00060010 test.bin
xxd test.bin
```

### Raw HCI commands

Send multiple commands in one run:
```
./bt_edl_tool.arm64 -m 1 -n '01 00 FC 01 20' '01 00 FC 01 23'
```

## EDL sub-opcodes

All under HCI vendor opcode 0xFC00. Packet format: `01 00 FC <len> <sub> [params...]`

| Sub-opcode | Name | Packet |
|---|---|---|
| 0x19 | PatchVerReq | `01 00 FC 01 19` |
| 0x20 | GetBuildInfo | `01 00 FC 01 20` |
| 0x23 | GetBoardID | `01 00 FC 01 23` |
| 0x0B | MemRead | `01 00 FC 06 0B <addr_LE32> <count>` |
| 0x0C | MemWrite | `01 00 FC 0A 0C 08 <addr_LE32> <value_LE32>` |

Max read per request: 240 bytes (0xF0).

## Response formats

The two chips respond differently to EDL commands.

**WCN7880** returns a single HCI Command Complete event:
```
04 0E <len> 01 00 FC 00 <sub> <addr_LE32> <count> <data...>
```

**WCN3990** returns two events - a Command Complete ACK with opcode 0x0000,
followed by a Vendor-Specific event (0xFF) carrying the data:
```
04 0E 04 01 00 00 00          <- CC ACK
04 FF <len> 00 <sub> <data...>  <- VS with payload
```

The tool handles both formats based on the `-m` flag.

## Notes

Writes can silently fail. The chip returns HCI SUCCESS even when writing
to ROM or unmapped addresses. Always verify writes with a readback.
