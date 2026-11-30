/*
 * wcn7880.h: WCN7880 memory read response struct, parser declaration, and read chunk size constants.
 *
 * Copyright (c) 2026 David Ada (Dave@d4ha.com)
 * With LLM coding assistance.
 *
 * SPDX-License-Identifier: MIT
 */

#ifndef WCN7880_H
#define WCN7880_H

#include <cstddef>
#include <cstdint>

inline constexpr uint8_t WCN7880_MAX_READ_CHUNK = 0xF0;
inline constexpr uint8_t WCN3990_MAX_READ_CHUNK = 0xF0;

uint8_t max_read_chunk();

/*
 * CC (0x0E): [6]=status [7]=sub [8..11]=addr [12]=count [13..]=data
 * VS (0xFF): [3]=cresp [4]=rtype [5..8]=addr [9]=count [10..]=data
 */
struct MemReadResult {
    bool     ok;
    size_t   data_off;
    size_t   count;
};

MemReadResult parse_mem_read_response(const uint8_t* rsp, size_t rsp_len,
                                      uint32_t expected_addr);

#endif
