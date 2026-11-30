/*
 * hci.cpp: UART transport, IBS wake protocol, btpower/rfkill power control, HCI command send/receive, EDL memory read/write, and range dump.
 *
 * Copyright (c) 2026 David Ada (Dave@d4ha.com)
 * With LLM coding assistance.
 *
 * SPDX-License-Identifier: MIT
 */

#include "hci.h"
#include "wcn7880.h"

#include <cerrno>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fcntl.h>
#include <grp.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <sys/select.h>
#include <sys/socket.h>
#include <sys/wait.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <netdb.h>
#include <unistd.h>
#include <vector>

/* ================================================================== */
/*  UartTransport                                                      */
/* ================================================================== */

UartTransport::UartTransport(const char* port) : port_(port) {}

UartTransport::~UartTransport() { deinit(); }

bool UartTransport::init()
{
    fd_ = open(port_, O_RDWR | O_NOCTTY);
    if (fd_ < 0) {
        fprintf(stderr, "[UART] open(%s): %s\n", port_, strerror(errno));
        return false;
    }
    fprintf(stdout, "[UART] Opened %s (fd=%d)\n", port_, fd_);

    if (ioctl(fd_, MSM_UART_CLK_ON) < 0) {
        fprintf(stderr, "[UART] MSM_UART_CLK_ON(0x54ED): %s (non-fatal)\n",
                strerror(errno));
    } else {
        fprintf(stdout, "[UART] UART clock ON (0x54ED)\n");
    }

    return true;
}

void UartTransport::deinit()
{
    if (fd_ >= 0) {
        /* poll before tcdrain to avoid blocking forever if CTS is stuck */
        struct pollfd pfd = { fd_, POLLOUT, 0 };
        if (poll(&pfd, 1, 500) > 0) {
            tcdrain(fd_);
        }

        ioctl(fd_, MSM_UART_CLK_OFF);
        close(fd_);
        fprintf(stdout, "[UART] Closed fd=%d\n", fd_);
        fd_ = -1;
    }
}

bool UartTransport::configure(speed_t baud)
{
    struct termios tio{};

    tcflush(fd_, TCIOFLUSH);
    if (tcgetattr(fd_, &tio) < 0) {
        fprintf(stderr, "[UART] tcgetattr: %s\n", strerror(errno));
        return false;
    }

    cfmakeraw(&tio);

    tio.c_cflag &= ~static_cast<tcflag_t>(CRTSCTS);
    tio.c_cflag &= ~static_cast<tcflag_t>(CSIZE);
    tio.c_cflag |= CS8;
    tio.c_cflag &= ~static_cast<tcflag_t>(PARENB);
    tio.c_cflag &= ~static_cast<tcflag_t>(CSTOPB);
    tio.c_cflag |= CLOCAL;
    tio.c_cflag |= CREAD;
    tio.c_cflag |= CRTSCTS;

    tio.c_cc[VMIN]  = 0;
    tio.c_cc[VTIME] = 0;

    if (tcsetattr(fd_, TCSANOW, &tio) < 0) {
        fprintf(stderr, "[UART] tcsetattr(1): %s\n", strerror(errno));
        return false;
    }

    tcflush(fd_, TCIOFLUSH);
    if (tcgetattr(fd_, &tio) < 0) {
        fprintf(stderr, "[UART] tcgetattr(2): %s\n", strerror(errno));
        return false;
    }
    tcsetattr(fd_, TCSANOW, &tio);

    tcflush(fd_, TCIOFLUSH);

    cfsetospeed(&tio, baud);
    cfsetispeed(&tio, baud);
    if (tcsetattr(fd_, TCSANOW, &tio) < 0) {
        fprintf(stderr, "[UART] tcsetattr(baud): %s\n", strerror(errno));
        return false;
    }

    fprintf(stdout, "[UART] Configured: 8N1, CRTSCTS, %d baud\n",
            baud_to_int(baud));
    return true;
}

void UartTransport::flow_on()
{
    int bits = TIOCM_RTS;
    if (ioctl(fd_, TIOCMBIS, &bits) < 0) {
        fprintf(stderr, "[UART] ioctl(TIOCMBIS, RTS): %s (non-fatal)\n",
                strerror(errno));
    } else {
        fprintf(stdout, "[UART] Flow ON (RTS asserted)\n");
    }
}

ssize_t UartTransport::write_bytes(const uint8_t* data, size_t len, int timeout_ms)
{
    fd_set wfds;
    struct timeval tv;
    FD_ZERO(&wfds);
    FD_SET(fd_, &wfds);
    tv.tv_sec  = timeout_ms / 1000;
    tv.tv_usec = (timeout_ms % 1000) * 1000;

    int ret = select(fd_ + 1, nullptr, &wfds, nullptr, &tv);
    if (ret < 0) {
        if (errno == EINTR) return 0;
        fprintf(stderr, "[UART] write select: %s\n", strerror(errno));
        return -1;
    }
    if (ret == 0) {
        tcflush(fd_, TCOFLUSH); /* CTS deasserted, give up */
        return -1;
    }

    ssize_t n = ::write(fd_, data, len);
    if (n < 0)
        fprintf(stderr, "[UART] write: %s\n", strerror(errno));
    return n;
}

ssize_t UartTransport::read_bytes(uint8_t* buf, size_t len, int timeout_ms)
{
    fd_set rfds;
    struct timeval tv;

    FD_ZERO(&rfds);
    FD_SET(fd_, &rfds);
    tv.tv_sec  = timeout_ms / 1000;
    tv.tv_usec = (timeout_ms % 1000) * 1000;

    int ret = select(fd_ + 1, &rfds, nullptr, nullptr, &tv);
    if (ret < 0) {
        if (errno == EINTR) return 0;
        fprintf(stderr, "[UART] select: %s\n", strerror(errno));
        return -1;
    }
    if (ret == 0) return 0;

    return ::read(fd_, buf, len);
}

bool UartTransport::read_exact(uint8_t* buf, size_t len, int timeout_ms)
{
    size_t got = 0;
    while (got < len && !g_quit) {
        ssize_t n = read_bytes(buf + got, len - got, timeout_ms);
        if (n < 0) return false;
        if (n == 0) {
            fprintf(stderr, "[UART] timeout after %zu/%zu bytes\n", got, len);
            return false;
        }
        got += static_cast<size_t>(n);
    }
    return got == len;
}

int UartTransport::fd() const { return fd_; }
const char* UartTransport::port() const { return port_; }

void UartTransport::force_close()
{
    if (fd_ >= 0) {
        tcflush(fd_, TCIOFLUSH);
        ioctl(fd_, MSM_UART_CLK_OFF);
        close(fd_);
        fd_ = -1;
    }
}
 
bool UartTransport::quiet_reopen()
{
    fd_ = open(port_, O_RDWR | O_NOCTTY);
    if (fd_ < 0) return false;
    ioctl(fd_, MSM_UART_CLK_ON);

    struct termios tio{};
    tcflush(fd_, TCIOFLUSH);
    if (tcgetattr(fd_, &tio) < 0) { close(fd_); fd_ = -1; return false; }
    cfmakeraw(&tio);
    tio.c_cflag &= ~static_cast<tcflag_t>(CRTSCTS | CSIZE | PARENB | CSTOPB);
    tio.c_cflag |= CS8 | CLOCAL | CREAD | CRTSCTS;
    tio.c_cc[VMIN]  = 0;
    tio.c_cc[VTIME] = 0;
    tcsetattr(fd_, TCSANOW, &tio);
    tcflush(fd_, TCIOFLUSH);
    tcgetattr(fd_, &tio);
    tcsetattr(fd_, TCSANOW, &tio);
    tcflush(fd_, TCIOFLUSH);
    cfsetospeed(&tio, B115200);
    cfsetispeed(&tio, B115200);
    tcsetattr(fd_, TCSANOW, &tio);

    int bits = TIOCM_RTS;
    ioctl(fd_, TIOCMBIS, &bits);

    return true;
}

/* ================================================================== */
/*  BOTHER baud                                                        */
/* ================================================================== */

bool set_baud_bother(int fd, uint32_t baud)
{
    struct termios2 tio2{};

    if (ioctl(fd, TCGETS2, &tio2) < 0) {
        fprintf(stderr, "[BAUD] ioctl(TCGETS2): %s\n", strerror(errno));
        return false;
    }

    tio2.c_cflag = (tio2.c_cflag & ~static_cast<tcflag_t>(CBAUD))
                   | static_cast<tcflag_t>(BOTHER);
    tio2.c_ispeed = baud;
    tio2.c_ospeed = baud;

    if (ioctl(fd, TCSETSW2, &tio2) < 0) {
        fprintf(stderr, "[BAUD] ioctl(TCSETSW2): %s\n", strerror(errno));
        return false;
    }

    fprintf(stdout, "[BAUD] Set baud to %u via BOTHER/TCSETSW2\n", baud);
    return true;
}

/* ================================================================== */
/*  IBS                                                                */
/* ================================================================== */

bool ibs_wake(UartTransport& uart, int timeout_ms)
{
    fprintf(stdout, "[IBS] Sending WAKE_IND (0xFD)\n");
    uint8_t wake = IBS_WAKE_IND;
    if (uart.write_bytes(&wake, 1) != 1) {
        fprintf(stderr, "[IBS] Failed to send WAKE_IND\n");
        return false;
    }

    int elapsed = 0;
    const int poll_ms = 100;
    while (elapsed < timeout_ms && !g_quit) {
        uint8_t byte;
        ssize_t n = uart.read_bytes(&byte, 1, poll_ms);
        if (n < 0) return false;
        if (n == 0) {
            elapsed += poll_ms;
            continue;
        }

        switch (byte) {
        case IBS_WAKE_ACK:
            fprintf(stdout, "[IBS] Received WAKE_ACK (0xFC) - SoC is awake\n");
            return true;

        case IBS_WAKE_IND:
            fprintf(stdout, "[IBS] Received WAKE_IND from SoC, sending WAKE_ACK\n");
            {
                uint8_t ack = IBS_WAKE_ACK;
                uart.write_bytes(&ack, 1);
            }
            break;

        case IBS_SLEEP_IND:
            fprintf(stdout, "[IBS] Received SLEEP_IND (0xFE), re-sending WAKE_IND\n");
            uart.write_bytes(&wake, 1);
            break;

        case HCI_EVENT_PKT:
        case 0x34:
            /* SoC already awake, spitting out an unsolicited event. drain it. */
            fprintf(stdout, "[IBS] Got HCI event pkt (0x%02x) - SoC already awake, "
                    "draining event\n", byte);
            {
                uint8_t hdr[2];
                if (uart.read_exact(hdr, 2, 1000)) {
                    uint8_t param_len = hdr[1];
                    std::vector<uint8_t> event(3 + param_len);
                    event[0] = byte;
                    event[1] = hdr[0];
                    event[2] = param_len;
                    if (param_len > 0)
                        uart.read_exact(&event[3], param_len, 1000);
                    hex_dump("[IBS] Drained event", event.data(), event.size());
                }
            }
            return true;

        case HCI_EVT_VS:
            /* 0xFF without 0x04 prefix - some firmware paths do this */
            fprintf(stdout, "[IBS] Got raw VS event byte (0xFF) - SoC already awake, "
                    "draining event\n");
            {
                uint8_t plen;
                if (uart.read_exact(&plen, 1, 1000)) {
                    std::vector<uint8_t> event(3 + plen);
                    event[0] = 0x04;
                    event[1] = 0xFF;
                    event[2] = plen;
                    if (plen > 0)
                        uart.read_exact(&event[3], plen, 1000);
                    hex_dump("[IBS] Drained VS event", event.data(), event.size());
                }
            }
            return true;

        default:
            fprintf(stdout, "[IBS] Unexpected byte 0x%02x (ignoring)\n", byte);
            break;
        }
    }

    fprintf(stderr, "[IBS] Timeout (%d ms) waiting for WAKE_ACK\n", timeout_ms);
    return false;
}

/* ------------------------------------------------------------------ */

void ibs_ensure_awake(UartTransport& uart)
{
    if (g_soc_type == SOC_WCN3990) return; /* no IBS on Cherokee */

    /* drain pending IBS bytes */
    uint8_t drain;
    while (true) {
        ssize_t n = uart.read_bytes(&drain, 1, 10);
        if (n <= 0) break;
        if (drain == IBS_SLEEP_IND) {
            /* will re-wake below */
        } else if (drain == IBS_WAKE_IND) {
            uint8_t ack = IBS_WAKE_ACK;
            uart.write_bytes(&ack, 1);
            return;
        } else {
            break;
        }
    }

    uint8_t wake = IBS_WAKE_IND;
    uart.write_bytes(&wake, 1);

    int elapsed = 0;
    while (elapsed < 500) {
        uint8_t byte;
        ssize_t n = uart.read_bytes(&byte, 1, 50);
        if (n <= 0) { elapsed += 50; continue; }

        if (byte == IBS_WAKE_ACK) return;
        if (byte == IBS_SLEEP_IND) {
            uart.write_bytes(&wake, 1);
        } else if (byte == IBS_WAKE_IND) {
            uint8_t ack = IBS_WAKE_ACK;
            uart.write_bytes(&ack, 1);
            return;
        }
        else return; /* any other byte means SoC is awake */

        elapsed += 50;
    }
}

void ibs_wake_fast(UartTransport& uart)
{
    if (g_soc_type == SOC_WCN3990) return;

    uint8_t drain;
    while (true) {
        ssize_t n = uart.read_bytes(&drain, 1, 5);
        if (n <= 0) break;
        if (drain == IBS_WAKE_ACK || drain == IBS_WAKE_IND) {
            if (drain == IBS_WAKE_IND) {
                uint8_t ack = IBS_WAKE_ACK;
                uart.write_bytes(&ack, 1, 50);
            }
            return;
        }
        if (drain != IBS_SLEEP_IND) break;
    }

    uint8_t wake = IBS_WAKE_IND;
    uart.write_bytes(&wake, 1, 50);

    uint8_t byte;
    ssize_t n = uart.read_bytes(&byte, 1, 30);
    if (n > 0 && byte == IBS_WAKE_IND) {
        uint8_t ack = IBS_WAKE_ACK;
        uart.write_bytes(&ack, 1, 50);
    }
}

/* ================================================================== */
/*  Power control                                                     */
/* ================================================================== */

/*
 * btpower ioctl sequence:
 *   open("/dev/btpower", O_RDWR | O_NONBLOCK)
 *   ioctl(fd, 0xBFE2, 5)    RegisterService
 *   ioctl(fd, 0xBFAD, 0)    power OFF
 *   ioctl(fd, 0xBFAD, 1)    power ON
 */
bool power_cycle_btpower(const char* dev)
{
    fprintf(stdout, "[POWER] Trying btpower as root\n");

    int fd = open(dev, O_RDWR | O_NONBLOCK);
    if (fd < 0) {
        fprintf(stderr, "[POWER] open(%s, O_RDWR|O_NONBLOCK): %s\n",
                dev, strerror(errno));
        return false;
    }

    fprintf(stdout, "[POWER]   RegisterService(0xBFE2, 5) as root...\n");
    if (ioctl(fd, BT_CMD_REGISTER_SVC, 5) < 0) {
        int e = errno;
        fprintf(stderr, "[POWER]   RegisterService failed: %s (errno=%d)\n",
                strerror(e), e);
        if (e == EPERM || e == EACCES) {
            fprintf(stdout, "[POWER]   EPERM as root - will retry as UID 1002\n");
            close(fd);
            return false;
        }
        /* ENOTTY = older driver, skip RegisterService */
        fprintf(stdout, "[POWER]   RegisterService not supported (ENOTTY) - "
                "trying PWR_CTRL directly\n");
    } else {
        fprintf(stdout, "[POWER]   RegisterService - OK\n");
    }

    fprintf(stdout, "[POWER]   PWR_CTRL OFF(0xBFAD, 0) as root...\n");
    if (ioctl(fd, BT_CMD_PWR_CTRL, 0) < 0) {
        fprintf(stderr, "[POWER]   PWR_CTRL OFF failed: %s (errno=%d)\n",
                strerror(errno), errno);
        close(fd);
        return false;
    }
    fprintf(stdout, "[POWER]   PWR_CTRL OFF - OK\n");

    usleep(150000);

    fprintf(stdout, "[POWER]   PWR_CTRL ON(0xBFAD, 1) as root...\n");
    if (ioctl(fd, BT_CMD_PWR_CTRL, 1) < 0) {
        fprintf(stderr, "[POWER]   PWR_CTRL ON failed: %s (errno=%d)\n",
                strerror(errno), errno);
        close(fd);
        return false;
    }
    fprintf(stdout, "[POWER]   PWR_CTRL ON - OK\n");

    close(fd);
    usleep(250000);
    fprintf(stdout, "[POWER] btpower power cycle complete (as root)\n");
    return true;
}


bool power_cycle_rfkill(const char* path)
{
    fprintf(stdout, "[POWER] Cycling BT power via %s\n", path);
    fprintf(stdout, "[POWER] WARNING: rfkill only toggles GPIO, not full "
            "regulator/clock sequence!\n");

    FILE* f = fopen(path, "w");
    if (!f) {
        fprintf(stderr, "[POWER] WARNING: cannot open %s: %s (skipping)\n",
                path, strerror(errno));
        return false;
    }
    fprintf(f, "0");
    fclose(f);
    fprintf(stdout, "[POWER]   OFF\n");

    usleep(150000);

    f = fopen(path, "w");
    if (!f) {
        fprintf(stderr, "[POWER] ERROR: cannot open %s for ON: %s\n",
                path, strerror(errno));
        return false;
    }
    fprintf(f, "1");
    fclose(f);
    fprintf(stdout, "[POWER]   ON\n");

    usleep(250000);
    return true;
}

/* ================================================================== */
/*  HCI                                                                */
/* ================================================================== */

std::vector<uint8_t> read_hci_event(UartTransport& uart, int timeout_ms,
                                    bool verbose)
{
    std::vector<uint8_t> rsp;
    uint8_t pkt_type = 0;
    int retries = 0;

    /* skip IBS bytes until we get a real packet indicator */
    while (retries < 30 && !g_quit) {
        ssize_t n = uart.read_bytes(&pkt_type, 1, timeout_ms);
        if (n < 0) return {};
        if (n == 0) {
            if (verbose)
                fprintf(stderr, "[HCI] Timeout waiting for event packet type\n");
            return {};
        }

        if (pkt_type == IBS_SLEEP_IND || pkt_type == IBS_WAKE_IND ||
            pkt_type == IBS_WAKE_ACK) {
            if (verbose)
                fprintf(stdout, "    [IBS in-band: 0x%02x]\n", pkt_type);
            if (pkt_type == IBS_WAKE_IND) {
                uint8_t ack = IBS_WAKE_ACK;
                uart.write_bytes(&ack, 1);
            }
            retries++;
            continue;
        }

        if (pkt_type == HCI_EVENT_PKT || pkt_type == 0x34)
            break;

        if (verbose)
            fprintf(stdout, "    [Unexpected pkt_type 0x%02x]\n", pkt_type);
        retries++;
    }

    if (pkt_type != HCI_EVENT_PKT && pkt_type != 0x34) {
        if (verbose)
            fprintf(stderr, "[HCI] No valid event pkt_type after %d tries\n", retries);
        return {};
    }

    uint8_t hdr[2];
    if (!uart.read_exact(hdr, 2, timeout_ms)) {
        fprintf(stderr, "[HCI] Failed to read event header\n");
        return {};
    }

    uint8_t event_code = hdr[0];
    uint8_t param_len  = hdr[1];

    rsp.resize(3 + param_len);
    rsp[0] = pkt_type;
    rsp[1] = event_code;
    rsp[2] = param_len;

    if (param_len > 0) {
        if (!uart.read_exact(&rsp[3], param_len, timeout_ms)) {
            fprintf(stderr, "[HCI] Failed to read %u param bytes (got partial)\n",
                    param_len);
            rsp.resize(3);
        }
    }

    return rsp;
}

/*
 * EDL CC for 0xFC00, PatchVer response layout:
 *   [0] 04  [1] 0E  [2] len  [3] ncmd  [4..5] opcode
 *   [6] cresp  [7] rtype  [8] pad (WCN3990+)
 *   [9..20] product_id(4) + patch_ver(2) + rom_ver(2) + soc_id(4)
 */
void decode_edl_version(const std::vector<uint8_t>& rsp, size_t ver_offset)
{
    if (rsp.size() < ver_offset + 12) {
        fprintf(stdout, "    [Version data truncated at offset %zu, need %zu, have %zu]\n",
                ver_offset, ver_offset + 12, rsp.size());
        return;
    }

    uint32_t product_id = rsp[ver_offset]     | (rsp[ver_offset+1] << 8) |
                          (rsp[ver_offset+2] << 16) | (rsp[ver_offset+3] << 24);
    uint16_t patch_ver  = rsp[ver_offset+4]   | (rsp[ver_offset+5] << 8);
    uint16_t rom_ver    = rsp[ver_offset+6]   | (rsp[ver_offset+7] << 8);
    uint32_t soc_id     = rsp[ver_offset+8]   | (rsp[ver_offset+9] << 8) |
                          (rsp[ver_offset+10] << 16) | (rsp[ver_offset+11] << 24);

    uint32_t soc_version = (soc_id << 16) | (rom_ver & 0xFFFF);

    fprintf(stdout, "    Product ID:   0x%08x\n", product_id);
    fprintf(stdout, "    Patch ver:    0x%04x\n", patch_ver);
    fprintf(stdout, "    ROM ver:      0x%04x\n", rom_ver);
    fprintf(stdout, "    SoC ID:       0x%08x\n", soc_id);
    fprintf(stdout, "    SoC version:  0x%08x  (soc_id<<16 | rom_ver)\n", soc_version);
}

void decode_hci_event(const std::vector<uint8_t>& rsp)
{
    if (rsp.size() < 3) {
        fprintf(stdout, "  [Event too short to decode]\n");
        return;
    }

    uint8_t event_code = rsp[1];

    switch (event_code) {
    case HCI_EVT_VS: { /* 0xFF */
        fprintf(stdout, "  Event: Vendor-Specific (0xFF)\n");
        if (rsp.size() >= 5) {
            /* [3]=cresp [4]=rtype [5..]=data */
            uint8_t cresp = rsp[3];
            uint8_t rtype = rsp[4];
            fprintf(stdout, "    EDL cresp: 0x%02x (%s), rtype: 0x%02x\n",
                    cresp, cresp == 0 ? "SUCCESS" : edl_error_str(cresp),
                    rtype);

            if (rtype == 0x01 && rsp.size() >= 10) {
                /* mem read: [5..8]=addr [9]=count [10..]=data */
                uint32_t addr = rsp[5] | (rsp[6] << 8) |
                                (rsp[7] << 16) | (rsp[8] << 24);
                uint8_t  count = rsp[9];
                fprintf(stdout, "    Memory read @ 0x%08x, %u bytes:\n", addr, count);

                if (rsp.size() >= 10u + count) {
                    for (uint8_t off = 0; off < count; off += 16) {
                        fprintf(stdout, "      %08x: ", addr + off);
                        uint8_t line_len = (count - off > 16) ? 16 : (count - off);
                        for (uint8_t j = 0; j < 16; j++) {
                            if (j < line_len)
                                fprintf(stdout, "%02x ", rsp[10 + off + j]);
                            else
                                fprintf(stdout, "   ");
                            if (j == 7) fprintf(stdout, " ");
                        }
                        fprintf(stdout, " |");
                        for (uint8_t j = 0; j < line_len; j++) {
                            uint8_t c = rsp[10 + off + j];
                            fprintf(stdout, "%c", (c >= 0x20 && c < 0x7f) ? c : '.');
                        }
                        fprintf(stdout, "|\n");
                    }
                } else {
                    fprintf(stdout, "      [Response truncated: expected %u bytes, "
                            "have %zu]\n", count, rsp.size() - 10);
                }
            } else if (rtype == EDL_RSP_PATCH_VER) {
                decode_edl_version(rsp, 5);
            } else {
                if (rsp.size() > 5) {
                    fprintf(stdout, "    Data (%zu bytes):",
                            rsp.size() - 5);
                    for (size_t i = 5; i < rsp.size(); i++)
                        fprintf(stdout, " %02x", rsp[i]);
                    fprintf(stdout, "\n");
                }
            }
        }
        break;
    }

    case HCI_EVT_CMD_COMPLETE: { /* 0x0E */
        fprintf(stdout, "  Event: Command Complete (0x0E)\n");
        if (rsp.size() >= 7) {
            uint8_t  ncmd   = rsp[3];
            uint16_t opcode = rsp[4] | (static_cast<uint16_t>(rsp[5]) << 8);
            uint8_t  status = rsp[6];
            fprintf(stdout, "    Num_cmds: %u, Opcode: 0x%04x, Status: 0x%02x\n",
                    ncmd, opcode, status);

            if (opcode == EDL_PATCH_CMD_OPCODE && rsp.size() >= 8) {
                /* [6]=cresp [7]=rtype */
                uint8_t cresp = status;
                uint8_t rtype = rsp[7];
                fprintf(stdout, "    EDL cresp: 0x%02x (%s), rtype: 0x%02x\n",
                        cresp, cresp == 0 ? "SUCCESS" : edl_error_str(cresp),
                        rtype);

                if (rtype == EDL_RSP_PATCH_VER) {
                    /* WCN3990+: extra pad byte at [8], version at [9]
                     * older SoCs: version at [8] */
                    size_t ver_offset;
                    if (rsp.size() >= 21) {
                        fprintf(stdout, "    [WCN3990+ format: pad byte 0x%02x at [8]]\n",
                                rsp[8]);
                        ver_offset = 9;
                    } else if (rsp.size() >= 20) {
                        ver_offset = 8;
                    } else {
                        fprintf(stdout, "    [Response too short for version decode]\n");
                        break;
                    }
                    decode_edl_version(rsp, ver_offset);
                } else if (rtype == 0x0B && rsp.size() >= 13) {
                    /* mem read CC: [7]=0x0B [8..11]=addr [12]=count [13..]=data */
                    uint32_t maddr = rsp[8] | (rsp[9] << 8) |
                                     (rsp[10] << 16) | (rsp[11] << 24);
                    uint8_t  mcnt  = rsp[12];
                    fprintf(stdout, "    Memory read @ 0x%08x, %u bytes:\n",
                            maddr, mcnt);

                    size_t data_off = 13;
                    size_t avail = (rsp.size() > data_off)
                                   ? rsp.size() - data_off : 0;
                    size_t show = (avail < mcnt) ? avail : mcnt;

                    for (size_t off = 0; off < show; off += 16) {
                        fprintf(stdout, "      %08x: ",
                                maddr + static_cast<uint32_t>(off));
                        size_t line = (show - off > 16) ? 16 : (show - off);
                        for (size_t j = 0; j < 16; j++) {
                            if (j < line)
                                fprintf(stdout, "%02x ",
                                        rsp[data_off + off + j]);
                            else
                                fprintf(stdout, "   ");
                            if (j == 7) fprintf(stdout, " ");
                        }
                        fprintf(stdout, " |");
                        for (size_t j = 0; j < line; j++) {
                            uint8_t c = rsp[data_off + off + j];
                            fprintf(stdout, "%c",
                                    (c >= 0x20 && c < 0x7f) ? c : '.');
                        }
                        fprintf(stdout, "|\n");
                    }
                    if (avail < mcnt)
                        fprintf(stdout, "      [Truncated: got %zu of %u]\n",
                                avail, mcnt);
                } else {
                    if (rsp.size() > 8) {
                        fprintf(stdout, "    EDL data (%zu bytes):",
                                rsp.size() - 8);
                        for (size_t i = 8; i < rsp.size(); i++)
                            fprintf(stdout, " %02x", rsp[i]);
                        fprintf(stdout, "\n");
                    }
                }
            }
        }
        break;
    }

    case HCI_EVT_CMD_STATUS: { /* 0x0F */
        fprintf(stdout, "  Event: Command Status (0x0F)\n");
        if (rsp.size() >= 7) {
            uint8_t  status = rsp[3];
            uint8_t  ncmd   = rsp[4];
            uint16_t opcode = rsp[5] | (static_cast<uint16_t>(rsp[6]) << 8);
            fprintf(stdout, "    Status: 0x%02x, Num_cmds: %u, Opcode: 0x%04x\n",
                    status, ncmd, opcode);
        }
        break;
    }

    default:
        fprintf(stdout, "  Event code: 0x%02x, param_len: %u\n",
                event_code, rsp[2]);
        break;
    }
}

std::vector<uint8_t> send_hci_command(UartTransport& uart,
                                      const uint8_t* cmd, size_t len,
                                      int timeout_ms)
{
    ibs_ensure_awake(uart);
    hex_dump("  TX", cmd, len);

    ssize_t written = uart.write_bytes(cmd, len);
    if (written < 0 || static_cast<size_t>(written) != len) {
        fprintf(stderr, "[HCI] Short write: %zd/%zu\n", written, len);
        return {};
    }

    auto rsp = read_hci_event(uart, timeout_ms);
    if (!rsp.empty()) {
        hex_dump("  RX", rsp.data(), rsp.size());
        decode_hci_event(rsp);
    }

    return rsp;
}

/* pkt: 01 00 FC 06 0B <addr_LE32> <count> */
static void warn_address(uint32_t addr, const char* op)
{
    if (g_soc_type == SOC_WCN3990) {
        if (addr < 0x00068000) return;      /* RAM */
        if (addr >= 0x10000000 && addr < 0x100CB000) {
            fprintf(stderr, "[WARN] %s 0x%08X is in ROM - writes will silently fail.\n",
                    op, addr);
            return;
        }
        fprintf(stderr, "[WARN] %s 0x%08X is outside WCN3990 RAM (0x00000000-0x00067FFF) "
                "and ROM (0x10000000-0x100CAFFF).\n"
                "       Writes to unmapped addresses silently fail.\n",
                op, addr);
    } else if (g_soc_type == SOC_WCN7880) {
        if (addr >= 0x30000000 && addr < 0x300DC000) return;  /* BTRAM */
        if (addr < 0x02000000 || (addr >= 0x10000000 && addr < 0x30000000)) {
            fprintf(stderr, "[WARN] %s 0x%08X may be unmapped on WCN7880. "
                    "Known BTRAM: 0x30000000-0x300DBFFF.\n",
                    op, addr);
        }
    }
}

std::vector<uint8_t> send_mem_read(UartTransport& uart,
                                   uint32_t addr, uint8_t count,
                                   int timeout_ms,
                                   bool verbose)
{
    if (addr & 1) {
        fprintf(stderr, "[MEM_READ] Rejected: address 0x%08X is odd - "
                "reads must be from even addresses to avoid chip alignment faults.\n",
                addr);
        return {};
    }
    warn_address(addr, "Read");
    if (count == 0) count = 1;
    if (count > max_read_chunk()) count = max_read_chunk();

    uint8_t extra[5] = {
        static_cast<uint8_t>(addr & 0xFF),
        static_cast<uint8_t>((addr >> 8) & 0xFF),
        static_cast<uint8_t>((addr >> 16) & 0xFF),
        static_cast<uint8_t>((addr >> 24) & 0xFF),
        count
    };

    std::vector<uint8_t> pkt;
    pkt.push_back(HCI_COMMAND_PKT);
    pkt.push_back(EDL_PATCH_CMD_OPCODE & 0xFF);
    pkt.push_back((EDL_PATCH_CMD_OPCODE >> 8) & 0xFF);
    pkt.push_back(0x06);
    pkt.push_back(0x0B);
    pkt.insert(pkt.end(), extra, extra + 5);

    if (verbose) {
        ibs_ensure_awake(uart);
    } else {
        ibs_wake_fast(uart);
    }

    if (verbose) hex_dump("  TX", pkt.data(), pkt.size());

    ssize_t written = uart.write_bytes(pkt.data(), pkt.size());
    if (written < 0 || static_cast<size_t>(written) != pkt.size()) {
        if (verbose)
            fprintf(stderr, "[HCI] Short write: %zd/%zu\n", written, pkt.size());
        return {};
    }

    auto rsp = read_hci_event(uart, timeout_ms, verbose);

    if (!rsp.empty() && verbose) {
        hex_dump("  RX", rsp.data(), rsp.size());
        decode_hci_event(rsp);
    }

    /* WCN3990 two-event: CC ACK (opcode 0x0000) then VS with data.
     * WCN7880: single CC with data inline. */
    if (rsp.size() >= 5 && rsp[1] == 0x0E) {
        uint16_t rsp_opcode = rsp[4] | (static_cast<uint16_t>(rsp[5]) << 8);
        bool is_nop_ack = (rsp_opcode == 0x0000);
        bool is_short_cc = (rsp.size() < 14);

        if (is_nop_ack || is_short_cc) {
            if (verbose)
                fprintf(stdout, "  [CC ACK (opcode 0x%04x) - reading follow-up VS event]\n",
                        rsp_opcode);

            auto rsp2 = read_hci_event(uart, timeout_ms, verbose);
            if (!rsp2.empty()) {
                if (verbose) {
                    hex_dump("  RX2", rsp2.data(), rsp2.size());
                    decode_hci_event(rsp2);
                }
                return rsp2;
            }
        }
    }

    return rsp;
}

/* pkt: 01 00 FC <1+extra_len> <sub_opcode> [extra...] */
std::vector<uint8_t> send_edl_cmd(UartTransport& uart,
                                  uint8_t sub_opcode,
                                  const uint8_t* extra,
                                  size_t extra_len,
                                  int timeout_ms)
{
    std::vector<uint8_t> pkt;
    pkt.push_back(HCI_COMMAND_PKT);
    pkt.push_back(EDL_PATCH_CMD_OPCODE & 0xFF);
    pkt.push_back((EDL_PATCH_CMD_OPCODE >> 8) & 0xFF);
    pkt.push_back(static_cast<uint8_t>(1 + extra_len));
    pkt.push_back(sub_opcode);

    if (extra && extra_len > 0)
        pkt.insert(pkt.end(), extra, extra + extra_len);

    return send_hci_command(uart, pkt.data(), pkt.size(), timeout_ms);
}


/* ================================================================== */
/*  Poke                                                               */
/* ================================================================== */

bool execute_poke_sequence(UartTransport& uart,
                           const std::vector<PokeEntry>& pokes,
                           int timeout_ms,
                           bool settle_before_dump)
{
    fprintf(stdout,
        "\n--- EDL Memory Write Sequence (sub-opcode 0x0C) ---\n"
        "  %zu write(s) queued\n\n", pokes.size());

    bool any_fail = false;
    size_t pokes_done = 0;
    for (size_t pi = 0; pi < pokes.size() && !g_quit; ++pi) {
        uint64_t cur_addr  = pokes[pi].addr;
        uint32_t cur_value = pokes[pi].value;

        fprintf(stdout, "  [%zu/%zu] Write 0x%08x → 0x%08llx\n",
                pi + 1, pokes.size(),
                (unsigned)cur_value, (unsigned long long)cur_addr);

        uint32_t addr32 = static_cast<uint32_t>(cur_addr);
        warn_address(addr32, "Write");
        const uint8_t data_len = 4;

        /* pkt: 01 00 FC 0A 0C 08 <addr32> <val32> */
        std::vector<uint8_t> pkt;
        pkt.push_back(HCI_COMMAND_PKT);
        pkt.push_back(EDL_PATCH_CMD_OPCODE & 0xFF);
        pkt.push_back((EDL_PATCH_CMD_OPCODE >> 8) & 0xFF);
        pkt.push_back(static_cast<uint8_t>(6 + data_len));
        pkt.push_back(EDL_POKE32);
        pkt.push_back(static_cast<uint8_t>(4 + data_len));
        pkt.push_back(static_cast<uint8_t>( addr32        & 0xFF));
        pkt.push_back(static_cast<uint8_t>((addr32 >>  8) & 0xFF));
        pkt.push_back(static_cast<uint8_t>((addr32 >> 16) & 0xFF));
        pkt.push_back(static_cast<uint8_t>((addr32 >> 24) & 0xFF));
        pkt.push_back(static_cast<uint8_t>( cur_value        & 0xFF));
        pkt.push_back(static_cast<uint8_t>((cur_value >>  8) & 0xFF));
        pkt.push_back(static_cast<uint8_t>((cur_value >> 16) & 0xFF));
        pkt.push_back(static_cast<uint8_t>((cur_value >> 24) & 0xFF));

        ibs_ensure_awake(uart);

        hex_dump("  TX", pkt.data(), pkt.size());

        ssize_t written = uart.write_bytes(pkt.data(), pkt.size());
        if (written < 0 || static_cast<size_t>(written) != pkt.size()) {
            fprintf(stderr, "[POKE %zu] Short write: %zd/%zu\n", pi + 1, written, pkt.size());
            any_fail = true;
            break;
        }

        auto rsp = read_hci_event(uart, timeout_ms, true);
        if (rsp.empty()) {
            fprintf(stderr, "[POKE %zu] No response received.\n", pi + 1);
            any_fail = true;
            break;
        }

        hex_dump("  RX", rsp.data(), rsp.size());
        decode_hci_event(rsp);

        /* WCN3990: CC ACK (opcode 0x0000) then VS event */
        if (rsp.size() >= 6 && rsp[1] == 0x0E) {
            uint16_t rsp_opcode = rsp[4] | (static_cast<uint16_t>(rsp[5]) << 8);
            if (rsp_opcode == 0x0000) {
                fprintf(stdout, "  [CC ACK (opcode 0x0000) - reading follow-up VS event]\n");
                rsp = read_hci_event(uart, timeout_ms, true);
                if (!rsp.empty()) {
                    hex_dump("  RX2", rsp.data(), rsp.size());
                    decode_hci_event(rsp);
                }
            }
        }

        if (rsp.size() >= 2 && rsp[1] == 0xFF) {
            uint8_t cresp = (rsp.size() >= 4) ? rsp[3] : 0xFF;
            if (cresp == 0x00) {
                pokes_done++;
                fprintf(stdout, "[POKE %zu] SUCCESS (VS cresp=0x00)\n", pi + 1);
            } else {
                fprintf(stdout, "\n[POKE %zu] *** FAILED - VS cresp=0x%02x (%s) ***\n",
                        pi + 1, cresp, edl_error_str(cresp));
                if (rsp.size() >= 5) {
                    fprintf(stdout, "[POKE %zu] rtype=0x%02x\n", pi + 1, rsp[4]);
                }
                any_fail = true;
                break;
            }
        } else if (rsp.size() >= 7 && rsp[1] == 0x0E) {
            uint8_t status = rsp[6];
            if (status == 0x00) {
                pokes_done++;
                fprintf(stdout, "[POKE %zu] SUCCESS\n", pi + 1);
                if (rsp.size() >= 8 && rsp[7] == EDL_POKE32) {
                    fprintf(stdout, "[POKE %zu] Sub-opcode 0x0C echoed. Write confirmed.\n", pi + 1);
                }
            } else {
                fprintf(stdout, "\n[POKE %zu] ERROR - HCI status 0x%02x\n", pi + 1, status);
                if (rsp.size() >= 8) {
                    fprintf(stdout, "[POKE %zu] EDL error: 0x%02x (%s)\n",
                            pi + 1, rsp[7], edl_error_str(rsp[7]));
                }
                any_fail = true;
                break;
            }
        } else {
            fprintf(stdout, "\n[POKE %zu] Unexpected response format (%zu bytes)\n",
                    pi + 1, rsp.size());
            any_fail = true;
            break;
        }

        if (pi + 1 < pokes.size())
            usleep(10000);  /* 10ms settle */
    }

    fprintf(stdout, "\n[POKE] Sequence %s (%zu/%zu writes completed)\n",
            any_fail ? "ABORTED" : "COMPLETE",
            pokes_done, pokes.size());

    if (settle_before_dump) {
        fprintf(stdout, "[POKE] Settling 50ms before dump...\n\n");
        usleep(50000);
    }

    return !any_fail;
}

/* ================================================================== */
/*  Range dump                                                         */
/* ================================================================== */

int execute_range_dump(UartTransport& uart,
                       uint64_t range_start, uint64_t range_end,
                       const char* range_file,
                       int timeout_ms)
{
    uint64_t total_len = range_end - range_start;

    FILE* outf = fopen(range_file, "wb");
    if (!outf) {
        fprintf(stderr, "[DUMP] Cannot open '%s': %s\n",
                range_file, strerror(errno));
        return 1;
    }

    uint8_t max_chunk = max_read_chunk();

    fprintf(stdout,
        "\n--- Range Dump ---\n"
        "  Start:    0x%08llx\n"
        "  End:      0x%08llx\n"
        "  Length:   0x%llx (%llu bytes)\n"
        "  Output:   %s\n"
        "  Chunk:    0x%02X (%u bytes per read)\n"
        "  Mode:     sequential (stop on first failure)\n\n",
        (unsigned long long)range_start,
        (unsigned long long)range_end,
        (unsigned long long)total_len, (unsigned long long)total_len,
        range_file,
        (unsigned)max_chunk, (unsigned)max_chunk);

    uint64_t offset       = 0;
    uint64_t bytes_dumped  = 0;
    uint32_t read_count    = 0;
    bool     had_failure   = false;

    while (offset < total_len && !g_quit) {
        uint64_t remain = total_len - offset;
        uint64_t cur_addr = range_start + offset;
        uint32_t addr32 = static_cast<uint32_t>(cur_addr & 0xFFFFFFFF);

        uint8_t chunk = (remain > max_chunk) ? max_chunk
                        : static_cast<uint8_t>(remain);

        fprintf(stdout, "\r[DUMP] 0x%08llx  %llu/%llu bytes (%.1f%%)   ",
                (unsigned long long)cur_addr,
                (unsigned long long)bytes_dumped,
                (unsigned long long)total_len,
                100.0 * offset / total_len);
        fflush(stdout);

        bool verbose_read = (read_count == 0); /* first read only */
        auto rsp = send_mem_read(uart, addr32, chunk, timeout_ms,
                                 verbose_read);

        auto mr = parse_mem_read_response(rsp.data(), rsp.size(), addr32);

        if (mr.ok) {
            fwrite(rsp.data() + mr.data_off, 1, mr.count, outf);
            fflush(outf);
            bytes_dumped += mr.count;
            offset += mr.count;
            read_count++;
        } else {
            fprintf(stdout, "\n\n[DUMP] *** READ FAILED at 0x%08llx ***\n",
                    (unsigned long long)cur_addr);

            if (rsp.empty()) {
                fprintf(stdout, "[DUMP] Response: TIMEOUT (no data received)\n");
            } else {
                fprintf(stdout, "[DUMP] Response (%zu bytes):\n  ",
                        rsp.size());
                for (size_t i = 0; i < rsp.size(); i++) {
                    fprintf(stdout, "%02x ", rsp[i]);
                    if ((i + 1) % 16 == 0 && i + 1 < rsp.size())
                        fprintf(stdout, "\n  ");
                }
                fprintf(stdout, "\n");

                if (rsp.size() >= 7 && rsp[1] == 0x0E) {
                    uint8_t status = rsp[6];
                    fprintf(stdout, "[DUMP] HCI status: 0x%02x (%s)\n",
                            status, edl_error_str(status));
                    if (rsp.size() >= 13) {
                        uint32_t echo = rsp[8] | (rsp[9] << 8) |
                                        (rsp[10] << 16) | (rsp[11] << 24);
                        uint8_t cnt = rsp[12];
                        fprintf(stdout, "[DUMP] Echo addr: 0x%08x, "
                                "count: %u, expected addr: 0x%08x\n",
                                echo, cnt, addr32);
                    }
                } else if (rsp.size() >= 5 && rsp[1] == 0xFF) {
                    uint8_t cresp = rsp[3];
                    uint8_t rtype = rsp[4];
                    fprintf(stdout, "[DUMP] VS event: cresp=0x%02x (%s), "
                            "rtype=0x%02x\n",
                            cresp, edl_error_str(cresp), rtype);
                }
            }

            fprintf(stdout, "[DUMP] Stopping. %llu bytes dumped before failure.\n",
                    (unsigned long long)bytes_dumped);
            had_failure = true;
            break;
        }
    }

    fprintf(stdout, "\n");
    fclose(outf);

    fprintf(stdout,
        "\n========================================\n"
        " Range Dump Summary\n"
        "========================================\n"
        "  Range:    0x%08llx - 0x%08llx\n"
        "  Reads:    %u successful\n"
        "  Data:     %llu bytes dumped\n"
        "  File:     %s (%llu bytes)\n",
        (unsigned long long)range_start,
        (unsigned long long)range_end,
        read_count,
        (unsigned long long)bytes_dumped,
        range_file,
        (unsigned long long)bytes_dumped);

    if (g_quit) {
        fprintf(stdout, "  Status:   Interrupted at 0x%08llx\n",
                (unsigned long long)(range_start + offset));
    } else if (had_failure) {
        fprintf(stdout, "  Status:   FAILED at 0x%08llx\n",
                (unsigned long long)(range_start + offset));
    } else {
        fprintf(stdout, "  Status:   Complete\n");
    }
    fprintf(stdout, "========================================\n");

    return 0;
}
