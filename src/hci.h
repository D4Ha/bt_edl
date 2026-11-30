/*
 * hci.h: Declarations for UART transport, IBS, power control, HCI, and EDL memory operations.
 *
 * Copyright (c) 2026 David Ada (Dave@d4ha.com)
 * With LLM coding assistance.
 *
 * SPDX-License-Identifier: MIT
 */

#ifndef HCI_H
#define HCI_H

#include "util.h"

#include <cstdint>
#include <cstddef>
#include <termios.h>
#include <unistd.h>
#include <vector>
#include <string>

class UartTransport {
public:
    explicit UartTransport(const char* port);
    ~UartTransport();

    bool init();
    void deinit();
    bool configure(speed_t baud = B115200);
    void flow_on();

    ssize_t write_bytes(const uint8_t* data, size_t len, int timeout_ms = 200);
    ssize_t read_bytes(uint8_t* buf, size_t len, int timeout_ms);
    bool read_exact(uint8_t* buf, size_t len, int timeout_ms);

    int fd() const;
    const char* port() const;

    void force_close();
    bool quiet_reopen();

private:
    const char* port_;
    int fd_ = -1;
};

bool set_baud_bother(int fd, uint32_t baud);

bool ibs_wake(UartTransport& uart, int timeout_ms = 5000);
void ibs_ensure_awake(UartTransport& uart);
void ibs_wake_fast(UartTransport& uart);

bool power_cycle_btpower(const char* dev = "/dev/btpower");
bool power_cycle_rfkill(const char* path);

std::vector<uint8_t> read_hci_event(UartTransport& uart, int timeout_ms,
                                    bool verbose = true);
void decode_edl_version(const std::vector<uint8_t>& rsp, size_t ver_offset);
void decode_hci_event(const std::vector<uint8_t>& rsp);

std::vector<uint8_t> send_hci_command(UartTransport& uart,
                                      const uint8_t* cmd, size_t len,
                                      int timeout_ms);


std::vector<uint8_t> send_mem_read(UartTransport& uart,
                                   uint32_t addr, uint8_t count,
                                   int timeout_ms,
                                   bool verbose = true);


std::vector<uint8_t> send_edl_cmd(UartTransport& uart,
                                  uint8_t sub_opcode,
                                  const uint8_t* extra = nullptr,
                                  size_t extra_len = 0,
                                  int timeout_ms = 3000);


bool execute_poke_sequence(UartTransport& uart,
                           const std::vector<PokeEntry>& pokes,
                           int timeout_ms,
                           bool settle_before_dump);

int execute_range_dump(UartTransport& uart,
                       uint64_t range_start, uint64_t range_end,
                       const char* range_file,
                       int timeout_ms);

#endif
