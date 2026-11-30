/*
 * util.h: Shared constants, ioctl codes, IBS/EDL protocol values, SoC type enum, and declarations for utility functions.
 *
 * Copyright (c) 2026 David Ada (Dave@d4ha.com)
 * With LLM coding assistance.
 *
 * SPDX-License-Identifier: MIT
 */

#ifndef UTIL_H
#define UTIL_H

#ifdef __GNUC__
#define IGNORE_RESULT(expr) \
    _Pragma("GCC diagnostic push") \
    _Pragma("GCC diagnostic ignored \"-Wunused-result\"") \
    expr; \
    _Pragma("GCC diagnostic pop")
#else
#define IGNORE_RESULT(expr) (void)(expr)
#endif

#include <cstdint>
#include <cstddef>
#include <csignal>
#include <getopt.h>
#include <termios.h>
#include <sys/ioctl.h>
#include <vector>

/* termios2 for BOTHER (non-standard baud rates).
 * Android NDK provides this via asm-generic/termbits.h;
 * define it here if missing. */

#ifndef BOTHER
#define BOTHER  0010000
#ifndef CBAUD
#define CBAUD   0010017
#endif

struct termios2 {
    tcflag_t c_iflag;
    tcflag_t c_oflag;
    tcflag_t c_cflag;
    tcflag_t c_lflag;
    cc_t     c_line;
    cc_t     c_cc[19];
    speed_t  c_ispeed;
    speed_t  c_ospeed;
};
#endif 

/* aarch64/ARM ioctl numbers - sizeof(termios2)=44=0x2c */
#ifndef TCGETS2
#define TCGETS2   0x802c542a
#endif
#ifndef TCSETSW2
#define TCSETSW2  0x402c542c
#endif

enum SocType {
    SOC_NONE,
    SOC_WCN7880,
    SOC_WCN3990,
};

/* HCI */
inline constexpr uint8_t HCI_COMMAND_PKT = 0x01;
inline constexpr uint8_t HCI_EVENT_PKT   = 0x04;

/* IBS */
inline constexpr uint8_t IBS_SLEEP_IND = 0xFE;
inline constexpr uint8_t IBS_WAKE_IND  = 0xFD;
inline constexpr uint8_t IBS_WAKE_ACK  = 0xFC;

/* Cherokee power-on pulse bytes */
inline constexpr uint8_t CHEROKEE_WAKEUP_BYTE    = 0x00;
inline constexpr uint8_t CHEROKEE_POWEROFF_PULSE  = 0xC0;
inline constexpr uint8_t CHEROKEE_POWERON_PULSE   = 0xFC;

/* QUP UART clock ioctls - clock must be on or TX never leaves the pin */
#define MSM_UART_CLK_ON   0x54ED
#define MSM_UART_CLK_OFF  0x54EE

/* EDL (opcode 0xFC00) */
inline constexpr uint16_t EDL_PATCH_CMD_OPCODE = 0xFC00;

inline constexpr uint8_t EDL_PATCH_VER_REQ     = 0x19;
inline constexpr uint8_t EDL_GET_BUILD_INFO    = 0x20;
inline constexpr uint8_t EDL_GET_BOARD_ID      = 0x23;
inline constexpr uint8_t EDL_TLV_DOWNLOAD      = 0x1E;
inline constexpr uint8_t EDL_PATCH_CONFIG      = 0x28;

/* Peek/Poke sub-opcodes */
inline constexpr uint8_t EDL_POKE8   = 0x01;
inline constexpr uint8_t EDL_PEEK8   = 0x02;
inline constexpr uint8_t EDL_POKE16  = 0x0A;
inline constexpr uint8_t EDL_PEEK16  = 0x0B;
inline constexpr uint8_t EDL_POKE32  = 0x0C;
inline constexpr uint8_t EDL_PEEK32  = 0x0D;

/* EDL exit - transitions from EDL to BT normal mode.
 * ROM gate may reject sub-opcodes > 0x20 without a rampatch loaded. */
inline constexpr uint8_t EDL_EXIT_EDL      = 0x6A;
inline constexpr uint8_t EDL_EXIT_EDL_ALT  = 0x69;

/* EDL response types */
inline constexpr uint8_t EDL_RSP_PATCH_VER     = 0x19;
inline constexpr uint8_t EDL_RSP_TLV_DOWNLOAD  = 0x04;

/* EDL error codes */
inline const char* edl_error_str(uint8_t code) {
    switch (code) {
    case 0x00: return "SUCCESS";
    case 0x01: return "LENGTH_ERROR";
    case 0x02: return "INVALID_INDEX_VALUE";
    case 0x03: return "CRC_PATCH_ERROR";
    case 0x04: return "INVALID_SIGNATURE";
    case 0x05: return "INTERNAL_ERROR";
    case 0x06: return "RAM_SHARED_MISMATCH";
    case 0x07: return "PATCH_CONFIG_ERROR";
    case 0x08: return "WRONG_TLV_TYPE_ERROR";
    case 0x09: return "OTP_WRONG_PAYLOAD";
    case 0x0A: return "OTP_WRONG_SIZE";
    case 0x0B: return "OTP_PKT_SIZE_ERROR";
    case 0x0C: return "SECURE_BRIDGE_ERROR";
    case 0x0D: return "SECURE_MEMCPY_ERROR";
    case 0x0F: return "PATCH_NOT_FOUND";
    case 0x10: return "XMEM_NVM_INCOMPATIBLE";
    case 0x11: return "XMEM_NVM_WRITE_ERR";
    case 0x20: return "INVALID_SERIAL_NUMBER";
    default:   return "UNKNOWN";
    }
}

/* HCI event codes */
inline constexpr uint8_t HCI_EVT_CMD_COMPLETE = 0x0E;
inline constexpr uint8_t HCI_EVT_CMD_STATUS   = 0x0F;
inline constexpr uint8_t HCI_EVT_VS           = 0xFF;

inline constexpr const char* DEFAULT_PORT = "/dev/ttyHS0";

/* btpower ioctls */
#define BT_CMD_PWR_CTRL        0xBFAD
#define BT_CMD_SET_SOC_VER     0xBFAE
#define BT_CMD_GET_VENDOR      0xBFAF
#define BT_CMD_GET_PWR_STATE   0xBFB0
#define BT_CMD_CHECK_SW_CTRL   0xBFB1
#define BT_CMD_FMD_NOTIFY      0xBFB2
#define BT_CMD_CONFIG_TCS      0xBFC0
#define BT_CMD_KERNEL_PANIC    0xBFC1
#define BT_CMD_REGISTER_SVC    0xBFE2
#define BT_CMD_PERI_ACCESS     0xBFE4

extern volatile sig_atomic_t g_quit;
extern SocType g_soc_type;

void sig_handler(int);

int selinux_getenforce();
int selinux_setenforce(int mode);

struct PokeEntry { uint64_t addr; uint32_t value; };

void hex_dump(const char* prefix, const uint8_t* data, size_t len);
std::vector<uint8_t> parse_hex(const char* hex);
int baud_to_int(speed_t b);

void stop_bt_services();

/* SELinux must be permissive before calling this. */
bool run_power_cycle(const char* rfkill_path);

extern struct option long_options[];
void print_usage(const char* prog);

#endif 