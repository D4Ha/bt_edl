/*
 * wcn3990.cpp: WCN3990 Cherokee pulse sequence, EDL re-entry via power cycle, and Peek16/Poke32 helper wrappers.
 *
 * Copyright (c) 2026 David Ada (Dave@d4ha.com)
 * With LLM coding assistance.
 *
 * SPDX-License-Identifier: MIT
 */

#include "wcn3990.h"
#include "wcn7880.h"
#include "hci.h"

#include <cerrno>
#include <cstdio>
#include <cstring>
#include <fcntl.h>
#include <string>
#include <sys/ioctl.h>
#include <termios.h>
#include <unistd.h>

/* ================================================================== */
/*  Cherokee power-on pulse                                            */
/* ================================================================== */

bool cherokee_send_pulse(const char* port, speed_t baud,
                         const uint8_t* data, size_t len,
                         const char* label)
{
    int fd = open(port, O_RDWR | O_NOCTTY);
    if (fd < 0) {
        fprintf(stderr, "[PULSE] open(%s) for %s: %s\n",
                port, label, strerror(errno));
        return false;
    }

    ioctl(fd, MSM_UART_CLK_ON);

    struct termios tio{};
    tcflush(fd, TCIOFLUSH);
    tcgetattr(fd, &tio);
    cfmakeraw(&tio);
    tio.c_cflag &= ~static_cast<tcflag_t>(CRTSCTS);
    tio.c_cflag &= ~static_cast<tcflag_t>(CSIZE);
    tio.c_cflag |= CS8 | CLOCAL | CREAD;
    tio.c_cflag &= ~static_cast<tcflag_t>(PARENB | CSTOPB);
    tio.c_cc[VMIN]  = 0;
    tio.c_cc[VTIME] = 0;
    cfsetospeed(&tio, baud);
    cfsetispeed(&tio, baud);
    tcsetattr(fd, TCSANOW, &tio);
    tcflush(fd, TCIOFLUSH);

    ssize_t n = write(fd, data, len);
    tcdrain(fd);

    ioctl(fd, MSM_UART_CLK_OFF);
    close(fd);

    if (n < 0 || static_cast<size_t>(n) != len) {
        fprintf(stderr, "[PULSE] %s: write failed (%zd/%zu)\n", label, n, len);
        return false;
    }

    fprintf(stdout, "[PULSE] %s: sent %zu byte(s) at %d baud\n",
            label, len, baud_to_int(baud));
    return true;
}

bool cherokee_power_on_pulse(const char* port)
{
    fprintf(stdout, "\n--- Cherokee Power-On Pulse Sequence ---\n");

    uint8_t wakeup = CHEROKEE_WAKEUP_BYTE;
    if (!cherokee_send_pulse(port, B38400, &wakeup, 1, "Wakeup(1)"))
        return false;
    usleep(2000);
    if (!cherokee_send_pulse(port, B38400, &wakeup, 1, "Wakeup(2)"))
        return false;

    usleep(97000);

    uint8_t poweroff = CHEROKEE_POWEROFF_PULSE;
    if (!cherokee_send_pulse(port, B2400, &poweroff, 1, "PowerOff"))
        return false;

    uint8_t poweron = CHEROKEE_POWERON_PULSE;
    if (!cherokee_send_pulse(port, B115200, &poweron, 1, "PowerOn"))
        return false;

    usleep(100000);

    fprintf(stdout, "[PULSE] Cherokee power-on pulse sequence complete\n\n");
    return true;
}

bool cherokee_quiet_pulse(const char* port, speed_t baud, uint8_t byte)
{
    int fd = open(port, O_RDWR | O_NOCTTY);
    if (fd < 0) return false;
    ioctl(fd, MSM_UART_CLK_ON);
    struct termios tio{};
    tcflush(fd, TCIOFLUSH);
    tcgetattr(fd, &tio);
    cfmakeraw(&tio);
    tio.c_cflag &= ~static_cast<tcflag_t>(CRTSCTS | CSIZE | PARENB | CSTOPB);
    tio.c_cflag |= CS8 | CLOCAL | CREAD;
    tio.c_cc[VMIN]  = 0;
    tio.c_cc[VTIME] = 0;
    cfsetospeed(&tio, baud);
    cfsetispeed(&tio, baud);
    tcsetattr(fd, TCSANOW, &tio);
    tcflush(fd, TCIOFLUSH);
    ssize_t n = write(fd, &byte, 1);
    tcdrain(fd);
    ioctl(fd, MSM_UART_CLK_OFF);
    close(fd);
    return (n == 1);
}

bool cherokee_edl_reenter(UartTransport& uart, int timeout_ms)
{
    const char* port = uart.port();

    uart.force_close();

    bool cycle_ok = false;
    do {
        int bfd = open("/dev/btpower", O_RDWR | O_NONBLOCK);
        if (bfd < 0) {
            fprintf(stderr, "[CYCLE] open(/dev/btpower): %s\n", strerror(errno));
            break;
        }
        if (ioctl(bfd, BT_CMD_PWR_CTRL, 0) < 0) {
            fprintf(stderr, "[CYCLE] PWR_CTRL OFF: %s\n", strerror(errno));
            close(bfd);
            break;
        }
        usleep(150000);
        if (ioctl(bfd, BT_CMD_PWR_CTRL, 1) < 0) {
            fprintf(stderr, "[CYCLE] PWR_CTRL ON: %s\n", strerror(errno));
            close(bfd);
            break;
        }
        close(bfd);
        usleep(250000);

        /* rfkill toggle */
        {
            static std::string rfk_path;
            static bool rfk_searched = false;
            if (!rfk_searched) {
                rfk_searched = true;
                for (int i = 0; i < 10; i++) {
                    char tp[128];
                    snprintf(tp, sizeof(tp), "/sys/class/rfkill/rfkill%d/type", i);
                    FILE* f = fopen(tp, "r");
                    if (!f) continue;
                    char buf[32] = {};
                    if (fgets(buf, sizeof(buf), f)) {
                        char* nl = strchr(buf, '\n');
                        if (nl) *nl = '\0';
                        if (strcmp(buf, "bluetooth") == 0) {
                            char sp[128];
                            snprintf(sp, sizeof(sp), "/sys/class/rfkill/rfkill%d/state", i);
                            rfk_path = sp;
                        }
                    }
                    fclose(f);
                    if (!rfk_path.empty()) break;
                }
            }
            if (!rfk_path.empty()) {
                FILE* f = fopen(rfk_path.c_str(), "w");
                if (f) { fprintf(f, "0"); fclose(f); }
                else { fprintf(stderr, "[CYCLE] rfkill write 0 FAILED: %s\n",
                               strerror(errno)); }
                usleep(50000);
                f = fopen(rfk_path.c_str(), "w");
                if (f) { fprintf(f, "1"); fclose(f); }
                else { fprintf(stderr, "[CYCLE] rfkill write 1 FAILED: %s\n",
                               strerror(errno)); }
                usleep(100000);
            }
        }

        /* pulse sequence */
        if (!cherokee_quiet_pulse(port, B38400,  CHEROKEE_WAKEUP_BYTE))   break;
        usleep(2000);
        if (!cherokee_quiet_pulse(port, B38400,  CHEROKEE_WAKEUP_BYTE))   break;
        usleep(97000);
        if (!cherokee_quiet_pulse(port, B2400,   CHEROKEE_POWEROFF_PULSE)) break;
        if (!cherokee_quiet_pulse(port, B115200, CHEROKEE_POWERON_PULSE))  break;
        usleep(100000);

        cycle_ok = true;
    } while (false);

    if (!uart.quiet_reopen()) {
        fprintf(stderr, "[CYCLE] UART reopen failed\n");
        return false;
    }

    if (!cycle_ok) return false;

    uint8_t pkt[] = {
        HCI_COMMAND_PKT,
        static_cast<uint8_t>(EDL_PATCH_CMD_OPCODE & 0xFF),
        static_cast<uint8_t>((EDL_PATCH_CMD_OPCODE >> 8) & 0xFF),
        0x01,
        EDL_PATCH_VER_REQ
    };
    ssize_t written = uart.write_bytes(pkt, sizeof(pkt));
    if (written < 0 || static_cast<size_t>(written) != sizeof(pkt)) {
        fprintf(stderr, "[CYCLE] PatchVerReq write failed\n");
        return false;
    }

    auto rsp = read_hci_event(uart, timeout_ms, false);
    if (rsp.empty()) {
        fprintf(stderr, "[CYCLE] PatchVerReq timeout\n");
        return false;
    }
    if (rsp.size() >= 5 && rsp[1] == 0xFF && rsp[3] == 0x00 && rsp[4] == 0x02) {
        tcflush(uart.fd(), TCIOFLUSH); /* drain stale FIFO bytes */
        return true;
    }
    fprintf(stderr, "[CYCLE] Bad PatchVerReq response: evt=0x%02x sz=%zu\n",
            rsp.size() >= 2 ? rsp[1] : 0, rsp.size());
    return false;
}

/* ================================================================== */
/*  EDL helpers                                                        */
/* ================================================================== */

std::vector<uint8_t> dbg_peek(UartTransport& uart, uint32_t addr,
                              uint8_t count, int timeout_ms)
{
    auto rsp = send_mem_read(uart, addr, count, timeout_ms, true);
    if (rsp.empty()) return {};

    auto mr = parse_mem_read_response(rsp.data(), rsp.size(), addr);
    if (!mr.ok) return {};

    return std::vector<uint8_t>(rsp.begin() + mr.data_off,
                                rsp.begin() + mr.data_off + mr.count);
}

bool dbg_poke(UartTransport& uart, uint32_t addr, uint32_t value,
              int timeout_ms)
{
    std::vector<uint8_t> pkt;
    pkt.push_back(HCI_COMMAND_PKT);
    pkt.push_back(EDL_PATCH_CMD_OPCODE & 0xFF);
    pkt.push_back((EDL_PATCH_CMD_OPCODE >> 8) & 0xFF);
    pkt.push_back(0x0A);
    pkt.push_back(EDL_POKE32);
    pkt.push_back(0x08);
    pkt.push_back(static_cast<uint8_t>( addr        & 0xFF));
    pkt.push_back(static_cast<uint8_t>((addr >>  8) & 0xFF));
    pkt.push_back(static_cast<uint8_t>((addr >> 16) & 0xFF));
    pkt.push_back(static_cast<uint8_t>((addr >> 24) & 0xFF));
    pkt.push_back(static_cast<uint8_t>( value        & 0xFF));
    pkt.push_back(static_cast<uint8_t>((value >>  8) & 0xFF));
    pkt.push_back(static_cast<uint8_t>((value >> 16) & 0xFF));
    pkt.push_back(static_cast<uint8_t>((value >> 24) & 0xFF));

    hex_dump("  TX", pkt.data(), pkt.size());

    ssize_t written = uart.write_bytes(pkt.data(), pkt.size());
    if (written < 0 || static_cast<size_t>(written) != pkt.size()) {
        fprintf(stderr, "[DBG] Poke write failed: %zd/%zu\n", written, pkt.size());
        return false;
    }

    auto rsp = read_hci_event(uart, timeout_ms, true);
    if (rsp.empty()) {
        fprintf(stderr, "[DBG] Poke: no response\n");
        return false;
    }
    hex_dump("  RX", rsp.data(), rsp.size());

    /* Cherokee: CC ACK (opcode 0x0000) then VS */
    if (rsp.size() >= 6 && rsp[1] == 0x0E) {
        uint16_t rsp_opcode = rsp[4] | (static_cast<uint16_t>(rsp[5]) << 8);
        if (rsp_opcode == 0x0000) {
            rsp = read_hci_event(uart, timeout_ms, true);
            if (!rsp.empty())
                hex_dump("  RX2", rsp.data(), rsp.size());
        }
    }

    if (rsp.size() >= 4 && rsp[1] == 0xFF)
        return rsp[3] == 0x00;
    if (rsp.size() >= 7 && rsp[1] == 0x0E)
        return rsp[6] == 0x00;
    return false;
}

bool dbg_reenter(UartTransport& uart, int timeout_ms)
{
    fprintf(stdout, "\n  [Re-entering EDL (power cycle)...]\n");
    if (!cherokee_edl_reenter(uart, timeout_ms)) {
        fprintf(stderr, "[DBG] *** EDL re-entry FAILED ***\n");
        return false;
    }
    return true;
}

uint32_t read_le32(const uint8_t* p)
{
    return static_cast<uint32_t>(p[0])
         | (static_cast<uint32_t>(p[1]) << 8)
         | (static_cast<uint32_t>(p[2]) << 16)
         | (static_cast<uint32_t>(p[3]) << 24);
}
