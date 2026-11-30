/*
 * wcn7880.cpp: WCN7880 EDL memory read response parser and max chunk size selection.
 *
 * Copyright (c) 2026 David Ada (Dave@d4ha.com)
 * With LLM coding assistance.
 *
 * SPDX-License-Identifier: MIT
 */


#include "wcn7880.h"
#include "util.h"

#include <cstdint>
#include <cstdio>

uint8_t max_read_chunk()
{
    return (g_soc_type == SOC_WCN3990)
           ? WCN3990_MAX_READ_CHUNK
           : WCN7880_MAX_READ_CHUNK;  /* 0xF0 = 240 */
}

/*
 * WCN7880 CC: [1]=0x0E [6]=status [7]=sub [8..11]=addr [12]=count [13..]=data
 * WCN3990 VS: [1]=0xFF [3]=cresp [4]=rtype [5..8]=addr [9]=count [10..]=data
 */
MemReadResult parse_mem_read_response(const uint8_t* rsp, size_t rsp_len,
                                      uint32_t expected_addr)
{
    MemReadResult r = { false, 0, 0 };

    if (!rsp || rsp_len < 5)
        return r;

    /* Command Complete (WCN7880) */
    if (rsp_len >= 14 && rsp[1] == 0x0E && rsp[6] == 0x00) {
        uint8_t actual = rsp[12];
        size_t  data_off = 13;
        size_t  avail = (rsp_len > data_off) ? rsp_len - data_off : 0;
        size_t  got = (avail < actual) ? avail : actual;

        uint32_t echo_addr = rsp[8] | (rsp[9] << 8) |
                             (rsp[10] << 16) | (rsp[11] << 24);

        if (got > 0 && echo_addr == expected_addr) {
            r.ok       = true;
            r.data_off = data_off;
            r.count    = got;
        }
        return r;
    }

    /* Vendor-Specific (WCN3990) */
    if (rsp_len >= 11 && rsp[1] == 0xFF && rsp[3] == 0x00 &&
        (rsp[4] == 0x0B || rsp[4] == 0x01)) {
        uint8_t actual = rsp[9];
        size_t  data_off = 10;
        size_t  avail = (rsp_len > data_off) ? rsp_len - data_off : 0;
        size_t  got = (avail < actual) ? avail : actual;

        uint32_t echo_addr = rsp[5] | (rsp[6] << 8) |
                             (rsp[7] << 16) | (rsp[8] << 24);

        if (got > 0 && echo_addr == expected_addr) {
            r.ok       = true;
            r.data_off = data_off;
            r.count    = got;
        }
        return r;
    }

    return r;
}
