/*
 * main.cpp: Entry point. Parses arguments, runs the power-on and EDL entry sequence, dispatches read/write/dump commands.
 *
 * Copyright (c) 2026 David Ada (Dave@d4ha.com)
 * With LLM coding assistance.
 *
 * SPDX-License-Identifier: MIT
 */

#include "util.h"
#include "hci.h"
#include "wcn3990.h"
#include "wcn7880.h"

#include <cerrno>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cctype>
#include <fcntl.h>
#include <getopt.h>
#include <sys/ioctl.h>
#include <termios.h>
#include <unistd.h>

#include <string>
#include <vector>

int main(int argc, char* argv[])
{
    const char* port       = DEFAULT_PORT;
    const char* rfkill     = nullptr;
    bool do_power_cycle    = true;
    bool do_ibs_wake       = true;
    bool do_edl_entry      = true;
    bool stop_services     = false;
    SocType soc_type       = SOC_NONE;
    int  timeout_ms        = 3000;

    bool     range_dump_mode = false;
    uint64_t range_start     = 0;
    uint64_t range_end       = 0;
    const char* range_file   = nullptr;

    std::vector<PokeEntry> pokes;
    uint64_t pending_poke_addr = 0;
    bool     pending_poke      = false;

    int opt;
    int option_index = 0;
    while ((opt = getopt_long(argc, argv, "m:r:nwet:SD:E:W:V:h",
                              long_options, &option_index)) != -1) {
        switch (opt) {
        case 'm':
            if (strcmp(optarg, "1") == 0) {
                soc_type = SOC_WCN7880;
            } else if (strcmp(optarg, "2") == 0) {
                soc_type = SOC_WCN3990;
            } else {
                fprintf(stderr, "Unknown mode '%s'. Use: -m 1 (WCN7880) or -m 2 (WCN3990)\n", optarg);
                return 1;
            }
            break;
        case 'r': rfkill = optarg; break;
        case 'n': do_power_cycle = false; break;
        case 'w': do_ibs_wake = false; break;
        case 'e': do_edl_entry = false; break;
        case 'S': stop_services = true; break;
        case 'D':
            range_dump_mode = true;
            range_start = static_cast<uint64_t>(strtoull(optarg, nullptr, 16));
            break;
        case 'E':
            range_end = static_cast<uint64_t>(strtoull(optarg, nullptr, 16));
            break;
        case 'W':
            if (pending_poke)
                pokes.push_back({pending_poke_addr, 0});
            pending_poke_addr = static_cast<uint64_t>(strtoull(optarg, nullptr, 16));
            pending_poke = true;
            break;
        case 'V':
            if (pending_poke) {
                pokes.push_back({pending_poke_addr, static_cast<uint32_t>(strtoul(optarg, nullptr, 16))});
                pending_poke = false;
            } else {
                fprintf(stderr, "Warning: -V without preceding -W, ignored.\n");
            }
            break;
        case 't': timeout_ms = atoi(optarg); break;
        case 'h': print_usage(argv[0]); return 0;
        default:  print_usage(argv[0]); return 1;
        }
    }

    if (pending_poke)
        pokes.push_back({pending_poke_addr, 0});

    if (range_dump_mode) {
        if (range_end == 0) {
            fprintf(stderr, "Error: -D requires -E <end_addr>.\n"
                    "Usage: -D <start> -E <end> <file>\n");
            return 1;
        }
        if (range_end <= range_start) {
            fprintf(stderr, "Error: -E end (0x%llx) must be > -D start (0x%llx)\n",
                    (unsigned long long)range_end, (unsigned long long)range_start);
            return 1;
        }
        if (range_start > 0xFFFFFFFFULL || range_end > 0xFFFFFFFFULL) {
            fprintf(stderr, "Error: addresses must fit in 32-bit range\n");
            return 1;
        }
        if (range_start & 1) {
            fprintf(stderr, "Error: -D start address 0x%llx is odd - must be even.\n",
                    (unsigned long long)range_start);
            return 1;
        }
        if (optind < argc) {
            range_file = argv[optind++];
        }
        if (!range_file) {
            fprintf(stderr, "Error: -D/-E requires an output file.\n"
                    "Usage: -D <start> -E <end> <file>\n");
            return 1;
        }
    }

    std::vector<std::string> commands;
    for (int i = optind; i < argc; i++)
        commands.emplace_back(argv[i]);

    if (soc_type == SOC_NONE) {
        fprintf(stderr, "Error: chip mode required. Use -m 1 (WCN7880) or -m 2 (WCN3990).\n");
        return 1;
    }

    if (commands.empty() && !range_dump_mode && pokes.empty() && !do_edl_entry) {
        fprintf(stderr, "No action specified. Use -h for help.\n");
        print_usage(argv[0]);
        return 1;
    }

    g_soc_type = soc_type;

    struct sigaction sa{};
    sa.sa_handler = sig_handler;
    sigemptyset(&sa.sa_mask);
    sigaction(SIGINT, &sa, nullptr);
    sigaction(SIGTERM, &sa, nullptr);

    const char* soc_name = (soc_type == SOC_WCN3990) ? "WCN3990 (Cherokee)"
                                                      : "WCN7880 (Ganges)";

    fprintf(stdout,
        "========================================\n"
        " BT EDL Tool - %s\n"
        " Port: %s   Timeout: %d ms\n"
        "========================================\n\n",
        soc_name, port, timeout_ms);

    UartTransport uart(port);

    if (stop_services)
        stop_bt_services();

    if (do_power_cycle) {
        run_power_cycle(rfkill);
    } else {
        fprintf(stdout, "[POWER] Skipping power cycle (-n)\n");
    }

    if (g_quit) return 0;

    /* Cherokee pulse sequence - must happen after power cycle, before UART open */
    if (soc_type == SOC_WCN3990 && do_power_cycle) {
        if (!cherokee_power_on_pulse(port)) {
            fprintf(stderr, "[PULSE] WARNING: Cherokee pulse sequence failed, "
                    "continuing anyway\n");
        }
    }

    if (g_quit) return 0;

    if (!uart.init()) return 1;
    if (!uart.configure(B115200)) return 1;
    uart.flow_on();
    usleep(100000);

    if (g_quit) return 0;

    /* IBS wake - Cherokee skips this, goes straight to PatchVerReq */
    if (soc_type == SOC_WCN3990) {
        fprintf(stdout, "[IBS] Skipping IBS wake (Cherokee - not used pre-EDL)\n");
    } else if (do_ibs_wake) {
        fprintf(stdout, "\n--- IBS Wake ---\n");
        if (!ibs_wake(uart, 5000)) {
            fprintf(stderr, "[IBS] Wake failed - SoC may not be powered on or "
                    "UART not connected.\n");
            fprintf(stderr, "[IBS] Try: power cycle the chip, or check port/wiring.\n");
            fprintf(stderr, "[IBS] Continuing anyway...\n\n");
        }
    } else {
        fprintf(stdout, "[IBS] Skipping IBS wake (-w)\n");
    }

    if (g_quit) return 0;


    if (do_edl_entry) {
        fprintf(stdout, "\n--- EDL Test (PatchVerReq: 01 00 FC 01 19) ---\n");
        auto rsp = send_edl_cmd(uart, EDL_PATCH_VER_REQ, nullptr, 0, timeout_ms);
        if (rsp.empty()) {
            fprintf(stderr, "[EDL] No response to PatchVerReq.\n");
            fprintf(stderr, "[EDL] Possible causes:\n");
            fprintf(stderr, "  - SoC not powered on (try without -n)\n");
            fprintf(stderr, "  - Wrong UART port (/dev/ttyHS0)\n");
            fprintf(stderr, "  - SoC not in EDL-ready state\n");
            return 1;
        }
        fprintf(stdout, "[EDL] EDL mode active.\n");
    }

    if (g_quit) return 0;

    /* raw HCI commands from argv */
    for (size_t i = 0; i < commands.size() && !g_quit; i++) {
        fprintf(stdout, "\n--- User Command %zu/%zu ---\n",
                i + 1, commands.size());
        auto bytes = parse_hex(commands[i].c_str());
        if (bytes.empty()) {
            fprintf(stderr, "  WARNING: empty hex '%s', skipping\n",
                    commands[i].c_str());
            continue;
        }

        if (bytes[0] != HCI_COMMAND_PKT) {
            fprintf(stdout, "  (Prepending 0x01 HCI_COMMAND_PKT)\n");
            bytes.insert(bytes.begin(), HCI_COMMAND_PKT);
        }

        /* detect mem read (01 00 FC 06 0B ...) for two-event handling */
        if (bytes.size() >= 10 &&
            bytes[0] == 0x01 && bytes[1] == 0x00 && bytes[2] == 0xFC &&
            bytes[4] == 0x0B) {
            uint32_t addr = bytes[5] | (bytes[6] << 8) |
                            (bytes[7] << 16) | (bytes[8] << 24);
            uint8_t count = bytes[9];
            fprintf(stdout, "  [Detected mem read sub 0x0B]\n");
            send_mem_read(uart, addr, count, timeout_ms);
        } else {
            send_hci_command(uart, bytes.data(), bytes.size(), timeout_ms);
        }
    }

    /* poke sequence runs before dump */
    if (!pokes.empty() && !g_quit) {
        execute_poke_sequence(uart, pokes, timeout_ms, range_dump_mode);
    }

    if (range_dump_mode && !g_quit) {
        int rc = execute_range_dump(uart, range_start, range_end,
                                    range_file, timeout_ms);
        if (rc != 0) return rc;
    }

    fprintf(stdout, "\n[DONE]\n");
    return 0;
}
