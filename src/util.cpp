/*
 * util.cpp: Signal handling, hex dump, SELinux helpers, BT service stop, rfkill auto-detect, power cycle orchestration, option parsing, and usage text.
 *
 * Copyright (c) 2026 David Ada (Dave@d4ha.com)
 * With LLM coding assistance.
 *
 * SPDX-License-Identifier: MIT
 */

#include "util.h"
#include "hci.h"

#include <cctype>
#include <cerrno>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <unistd.h>

volatile sig_atomic_t g_quit = 0;
SocType g_soc_type = SOC_NONE;

void sig_handler(int) { g_quit = 1; }

/* ================================================================== */
/*  SELinux                                                            */
/* ================================================================== */

int selinux_getenforce()
{
    FILE* f = fopen("/sys/fs/selinux/enforce", "r");
    if (!f) return -1;
    int val = -1;
    if (fscanf(f, "%d", &val) != 1) val = -1;
    fclose(f);
    return val;
}

int selinux_setenforce(int mode)
{
    int prev = selinux_getenforce();
    FILE* f = fopen("/sys/fs/selinux/enforce", "w");
    if (!f) {
        fprintf(stderr, "[SELINUX] Cannot write /sys/fs/selinux/enforce: %s\n",
                strerror(errno));
        return -1;
    }
    fprintf(f, "%d", mode);
    fclose(f);
    int now = selinux_getenforce();
    fprintf(stdout, "[SELINUX] enforce: %d → %d (requested %d)\n", prev, now, mode);
    return prev;
}

/* ================================================================== */
/*  Utility                                                            */
/* ================================================================== */

void hex_dump(const char* prefix, const uint8_t* data, size_t len)
{
    fprintf(stdout, "%s [%zu byte%s]:", prefix, len, len == 1 ? "" : "s");
    for (size_t i = 0; i < len; i++) {
        if (i % 16 == 0) fprintf(stdout, "\n    ");
        fprintf(stdout, "%02x ", data[i]);
    }
    fprintf(stdout, "\n");
}

std::vector<uint8_t> parse_hex(const char* hex)
{
    std::vector<uint8_t> out;
    const char* p = hex;
    while (*p) {
        while (*p == ' ' || *p == ':' || *p == ',' || *p == '\t') p++;
        if (!*p) break;
        if (!isxdigit(static_cast<unsigned char>(*p))) { p++; continue; }
        char buf[3] = {};
        buf[0] = *p++;
        if (*p && isxdigit(static_cast<unsigned char>(*p)) &&
            *p != ' ' && *p != ':' && *p != ',')
            buf[1] = *p++;
        out.push_back(static_cast<uint8_t>(strtoul(buf, nullptr, 16)));
    }
    return out;
}

int baud_to_int(speed_t b)
{
    switch (b) {
    case B2400:    return 2400;
    case B9600:    return 9600;
    case B38400:   return 38400;
    case B57600:   return 57600;
    case B115200:  return 115200;
    case B230400:  return 230400;
    case B460800:  return 460800;
    case B921600:  return 921600;
    case B1000000: return 1000000;
    case B2000000: return 2000000;
    case B3000000: return 3000000;
    case B4000000: return 4000000;
    default:       return static_cast<int>(b);
    }
}

/* ================================================================== */
/*  BT service control                                                 */
/* ================================================================== */

void stop_bt_services()
{
    fprintf(stdout, "[SERVICE] Stopping BT services to release hardware...\n");

    const char* services[] = {
        "bluetooth",
        "vendor.bluetooth-1-0",
        "vendor.bluetooth-default",
        "vendor.bluetooth_hal_service",
        nullptr
    };

    for (int i = 0; services[i]; i++) {
        char cmd[256];
        snprintf(cmd, sizeof(cmd), "setprop ctl.stop %s 2>/dev/null", services[i]);
        IGNORE_RESULT(system(cmd));
    }

    IGNORE_RESULT(system("svc bluetooth disable 2>/dev/null"));

    usleep(300000); 
    fprintf(stdout, "[SERVICE] BT services stopped\n");
}

/* ================================================================== */
/*  Power cycle                                                        */
/* ================================================================== */

static std::string auto_detect_bt_rfkill()
{
    for (int i = 0; i < 10; i++) {
        char type_path[128];
        snprintf(type_path, sizeof(type_path),
                 "/sys/class/rfkill/rfkill%d/type", i);
        FILE* f = fopen(type_path, "r");
        if (!f) continue;
        char buf[32] = {};
        bool found = false;
        if (fgets(buf, sizeof(buf), f)) {
            char* nl = strchr(buf, '\n');
            if (nl) *nl = '\0';
            found = (strcmp(buf, "bluetooth") == 0);
        }
        fclose(f);
        if (found) {
            char state_path[128];
            snprintf(state_path, sizeof(state_path),
                     "/sys/class/rfkill/rfkill%d/state", i);
            return state_path;
        }
    }
    return {};
}

bool run_power_cycle(const char* rfkill_path)
{
    bool powered = false;

    if (rfkill_path) {
        powered = power_cycle_rfkill(rfkill_path);
    } else {
        if (access("/dev/btpower", F_OK) == 0) {
            powered = power_cycle_btpower();
        } else {
            fprintf(stdout, "[POWER] /dev/btpower not found\n");
        }

        if (!powered) {
            fprintf(stdout, "[POWER] btpower failed, trying rfkill...\n");
            std::string detected = auto_detect_bt_rfkill();
            if (!detected.empty()) {
                fprintf(stdout, "[POWER] Auto-detected BT rfkill: %s\n",
                        detected.c_str());
                powered = power_cycle_rfkill(detected.c_str());
            } else {
                fprintf(stderr, "[POWER] WARNING: no btpower or rfkill found\n");
                fprintf(stderr, "[POWER] Use -r /path/to/rfkill/state to specify\n");
            }
        }
    }

    if (powered && !rfkill_path) {
        std::string detected = auto_detect_bt_rfkill();
        if (!detected.empty()) {
            fprintf(stdout, "[POWER] Also toggling rfkill to release any prior claim\n");
            FILE* f = fopen(detected.c_str(), "w");
            if (f) { fprintf(f, "0"); fclose(f); }
            usleep(50000);
            f = fopen(detected.c_str(), "w");
            if (f) { fprintf(f, "1"); fclose(f); }
            usleep(100000);
            fprintf(stdout, "[POWER] rfkill toggled 0→1\n");
        }
    }

    if (!powered) {
        fprintf(stderr, "[POWER] WARNING: Power cycle failed, continuing anyway\n");
        fprintf(stderr, "[POWER] HINT: Try these options:\n");
        fprintf(stderr, "  -S        Stop BT service first (releases hardware)\n");
        fprintf(stderr, "  setenforce 0\n");
        fprintf(stderr, "  dmesg | grep btpower\n");
    }

    return powered;
}

/* ================================================================== */
/*  Usage                                                              */
/* ================================================================== */

struct option long_options[] = {
    {"mode",        required_argument, 0, 'm'},
    {"timeout",     required_argument, 0, 't'},
    {"rfkill",      required_argument, 0, 'r'},
    {"no-power",    no_argument,       0, 'n'},
    {"no-wake",     no_argument,       0, 'w'},
    {"no-edl",      no_argument,       0, 'e'},
    {"stop",        no_argument,       0, 'S'},
    {"start",       required_argument, 0, 'D'},
    {"end",         required_argument, 0, 'E'},
    {"write",       required_argument, 0, 'W'},
    {"value",       required_argument, 0, 'V'},
    {"help",        no_argument,       0, 'h'},
    {0, 0, 0, 0}
};

void print_usage(const char* prog)
{
    fprintf(stdout,
        "Usage: %s -m <1|2> [OPTIONS] [HCI_CMD ...]\n"
        "\n"
        "Qualcomm Bluetooth EDL tool.\n"
        "\n"
        "CHIP MODE (required):\n"
        "  -m, --mode <1|2>      1 = WCN7880, 2 = WCN3990\n"
        "\n"
        "CONNECTION:\n"
        "  -t, --timeout <ms>    HCI response timeout (default: 3000)\n"
        "  -r, --rfkill <path>   rfkill state path\n"
        "\n"
        "SYSTEM:\n"
        "  -S, --stop            Stop BT service before power cycle\n"
        "\n"
        "INIT CONTROL:\n"
        "  -n, --no-power        Skip power cycle\n"
        "  -w, --no-wake         Skip IBS wake\n"
        "  -e, --no-edl          Skip EDL entry\n"
        "\n"
        "MEMORY DUMP:\n"
        "  -D, --start <addr>    Start address (hex)\n"
        "  -E, --end <addr>      End address (hex), output file is positional\n"
        "\n"
        "MEMORY WRITE:\n"
        "  -W, --write <addr>    Write address (hex)\n"
        "  -V, --value <val>     32-bit value (hex), paired with -W\n"
        "\n"
        "  -h, --help\n"
        "\n"
        "EXAMPLES:\n"
        "\n"
        "  %s -m 1 -S\n"
        "  %s -m 1 -S -D 30000000 -E 300DC000 btram.bin\n"
        "  %s -m 1 -S -W 20020000 -V DEADBEEF -D 20020000 -E 20020010 test.bin\n"
        "\n"
        "  %s -m 2 -S\n"
        "  %s -m 2 -S -D 00000000 -E 00068000 ram.bin\n"
        "  %s -m 2 -S -W 00060000 -V DEADBEEF -D 00060000 -E 00060010 test.bin\n"
        "\n"
        "  %s -m 1 -n '01 00 FC 01 20'\n"
        "  %s -m 1 -n '01 00 FC 06 0B 00 00 00 30 10'\n",
        prog,
        prog, prog, prog,
        prog, prog, prog,
        prog, prog);
}
