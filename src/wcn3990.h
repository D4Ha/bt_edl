/*
 * wcn3990.h: Declarations for WCN3990 Cherokee power-on pulse, EDL re-entry, and memory read/write helpers.
 *
 * Copyright (c) 2026 David Ada (Dave@d4ha.com)
 * With LLM coding assistance.
 *
 * SPDX-License-Identifier: MIT
 */


#ifndef WCN3990_H
#define WCN3990_H

#include "util.h"
#include <termios.h>
#include <cstdint>
#include <vector>

class UartTransport;

bool cherokee_send_pulse(const char* port, speed_t baud,
                         const uint8_t* data, size_t len,
                         const char* label);


bool cherokee_power_on_pulse(const char* port);

bool cherokee_quiet_pulse(const char* port, speed_t baud, uint8_t byte);

bool cherokee_edl_reenter(UartTransport& uart, int timeout_ms);

std::vector<uint8_t> dbg_peek(UartTransport& uart, uint32_t addr,
                              uint8_t count, int timeout_ms);

bool dbg_poke(UartTransport& uart, uint32_t addr, uint32_t value,
              int timeout_ms);

bool dbg_reenter(UartTransport& uart, int timeout_ms);

uint32_t read_le32(const uint8_t* p);

#endif
