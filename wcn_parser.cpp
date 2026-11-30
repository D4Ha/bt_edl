/*
 * wcn_parser.cpp: Parses Qualcomm BT TLV/NVM config files and ELF/MBN firmware images.
 *
 * Copyright (c) 2026 David Ada (Dave@d4ha.com)
 * With LLM coding assistance.
 *
 * SPDX-License-Identifier: MIT
 *
 *
 * Build:
 *   g++ -std=c++17 -O2 -o wcn_parser wcn_parser.cpp
 *
 * Usage:
 *   ./wcn_parser <file1> [file2 ...]
 *   ./wcn_parser -w <tag_id> -v <hex_value> <file.bin>
 */

#include <cerrno>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>
#include <map>

static uint16_t le16(const uint8_t *p) {
    return (uint16_t)p[0] | ((uint16_t)p[1] << 8);
}

static uint32_t le32(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static uint32_t le24(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16);
}

enum TlvType : uint8_t {
    TLV_TYPE_PATCH      = 0x01,
    TLV_TYPE_BT_NVM     = 0x02,
    TLV_TYPE_FM_NVM     = 0x03,
    TLV_TYPE_BT_FM_NVM  = 0x04,
    TLV_TYPE_XMEM_PATCH = 0x05,
};

static const char *tlv_type_name(uint8_t t) {
    switch (t) {
        case TLV_TYPE_PATCH:      return "PATCH (rampatch)";
        case TLV_TYPE_BT_NVM:     return "BT_NVM";
        case TLV_TYPE_FM_NVM:     return "FM_NVM";
        case TLV_TYPE_BT_FM_NVM:  return "BT_FM_NVM (combined)";
        case TLV_TYPE_XMEM_PATCH: return "XMEM_PATCH (extended memory rampatch)";
        default:                  return "UNKNOWN";
    }
}

static const char *prod_id_name(uint16_t id) {
    switch (id) {
        case 0x000A: return "cherokee/apache (WCN3990)";
        case 0x0013: return "hastings (QCA6490/WCN685x)";
        case 0x0015: return "moselle (WCN6750)";
        case 0x0019: return "hamilton (WCN7850)";
        case 0x001E: return "brahma/ganges v1.0 (WCN7880)";
        case 0x0021: return "brahma v2.0 (WCN7880)";
        default:     return nullptr;
    }
}

static const std::map<uint16_t, const char *> known_tags = {
    {0x0001, "Version string"},
    {0x0002, "BD_ADDR (Bluetooth device address)"},
    {0x0006, "Bluetooth supported features"},
    {0x000A, "Add-on feature support"},
    {0x0011, "UART baud rate / transport config"},
    {0x001B, "Sleep / in-band sleep configuration"},
    {0x0023, "TX power control / PA configuration"},
    {0x0024, "Deep sleep / external power config"},
    {0x0027, "TX power-level mapping table"},
    {0x0040, "Coexistence (WiFi/BT coex) parameters"},
    {0x004F, "Baseband priority"},
    {0x0050, "RF chain configuration"},
    {0x0053, "BLE transmit power configuration"},
    {0x005A, "BLE supported features"},
    {0x005F, "BT local features / AFH config"},
};

/*
 * NVM tag header - 12 bytes per tag:
 *   +0  u16  tag_id
 *   +2  u16  tag_len      (data length after header)
 *   +4  u32  tag_ptr      (SoC RAM address)
 *   +8  u32  tag_ex_flag
 */
struct NvmTagHeader {
    uint16_t tag_id;
    uint16_t tag_len;
    uint32_t tag_ptr;
    uint32_t tag_ex_flag;
};

static NvmTagHeader parse_tag_header(const uint8_t *p) {
    NvmTagHeader h;
    h.tag_id      = le16(p + 0);
    h.tag_len     = le16(p + 2);
    h.tag_ptr     = le32(p + 4);
    h.tag_ex_flag = le32(p + 8);
    return h;
}

/*
 * NVM file header - 76 bytes before tags:
 *   +0   u16  version
 *   +2   u16  flags
 *   +4   8B   reserved
 *   +12  64B  build string (null-terminated)
 *   +76  tags begin
 */
#define NVM_HEADER_SIZE 76

struct NvmFileHeader {
    uint16_t version;
    uint16_t flags;
    uint8_t  reserved[8];
    char     build_string[64];
};

static NvmFileHeader parse_nvm_file_header(const uint8_t *p) {
    NvmFileHeader h;
    h.version = le16(p + 0);
    h.flags   = le16(p + 2);
    memcpy(h.reserved, p + 4, 8);
    memcpy(h.build_string, p + 12, 64);
    h.build_string[63] = '\0';
    return h;
}

/* 24-byte rampatch header after the 4-byte TLV container header */
struct RampatchHeader {
    uint32_t total_len;
    uint32_t patch_data_len;
    uint8_t  sign_ver;
    uint8_t  sign_algo;
    uint8_t  dwnd_cfg;
    uint8_t  reserved1;
    uint16_t prod_id;
    uint16_t build_ver;
    uint16_t patch_ver;
    uint16_t reserved2;
    uint32_t entry_addr;
};

static RampatchHeader parse_rampatch_header(const uint8_t *p) {
    RampatchHeader h;
    h.total_len      = le32(p + 0);
    h.patch_data_len = le32(p + 4);
    h.sign_ver       = p[8];
    h.sign_algo      = p[9];
    h.dwnd_cfg       = p[10];
    h.reserved1      = p[11];
    h.prod_id        = le16(p + 12);
    h.build_ver      = le16(p + 14);
    h.patch_ver      = le16(p + 16);
    h.reserved2      = le16(p + 18);
    h.entry_addr     = le32(p + 20);
    return h;
}

static void hex_dump(const uint8_t *data, size_t len, size_t indent) {
    const size_t bytes_per_line = 16;
    for (size_t i = 0; i < len; i += bytes_per_line) {
        printf("%*s", (int)indent, "");
        for (size_t j = 0; j < bytes_per_line; j++) {
            if (i + j < len)
                printf("%02x ", data[i + j]);
            else
                printf("   ");
            if (j == 7) printf(" ");
        }
        printf(" |");
        for (size_t j = 0; j < bytes_per_line && i + j < len; j++) {
            uint8_t c = data[i + j];
            printf("%c", (c >= 0x20 && c < 0x7f) ? c : '.');
        }
        printf("|\n");
    }
}

/* minimal ELF32 structures */

struct Elf32Header {
    uint8_t  ei_class;
    uint8_t  ei_data;
    uint8_t  ei_version;
    uint8_t  ei_osabi;
    uint16_t e_type;
    uint16_t e_machine;
    uint32_t e_version;
    uint32_t e_entry;
    uint32_t e_phoff;
    uint32_t e_shoff;
    uint32_t e_flags;
    uint16_t e_ehsize;
    uint16_t e_phentsize;
    uint16_t e_phnum;
    uint16_t e_shentsize;
    uint16_t e_shnum;
    uint16_t e_shstrndx;
};

struct Elf32Phdr {
    uint32_t p_type;
    uint32_t p_offset;
    uint32_t p_vaddr;
    uint32_t p_paddr;
    uint32_t p_filesz;
    uint32_t p_memsz;
    uint32_t p_flags;
    uint32_t p_align;
};

static Elf32Header parse_elf32_header(const uint8_t *p) {
    Elf32Header h;
    h.ei_class    = p[4];
    h.ei_data     = p[5];
    h.ei_version  = p[6];
    h.ei_osabi    = p[7];
    h.e_type      = le16(p + 16);
    h.e_machine   = le16(p + 18);
    h.e_version   = le32(p + 20);
    h.e_entry     = le32(p + 24);
    h.e_phoff     = le32(p + 28);
    h.e_shoff     = le32(p + 32);
    h.e_flags     = le32(p + 36);
    h.e_ehsize    = le16(p + 40);
    h.e_phentsize = le16(p + 42);
    h.e_phnum     = le16(p + 44);
    h.e_shentsize = le16(p + 46);
    h.e_shnum     = le16(p + 48);
    h.e_shstrndx  = le16(p + 50);
    return h;
}

static Elf32Phdr parse_elf32_phdr(const uint8_t *p) {
    Elf32Phdr ph;
    ph.p_type   = le32(p + 0);
    ph.p_offset = le32(p + 4);
    ph.p_vaddr  = le32(p + 8);
    ph.p_paddr  = le32(p + 12);
    ph.p_filesz = le32(p + 16);
    ph.p_memsz  = le32(p + 20);
    ph.p_flags  = le32(p + 24);
    ph.p_align  = le32(p + 28);
    return ph;
}

static const char *elf_machine_name(uint16_t m) {
    switch (m) {
        case 0:    return "NONE";
        case 3:    return "x86 (EM_386)";
        case 8:    return "MIPS";
        case 40:   return "ARM";
        case 62:   return "x86-64 (EM_X86_64)";
        case 164:  return "Hexagon (EM_QDSP6)";
        case 183:  return "AArch64";
        case 0xF3: return "RISC-V";
        default:   return "Unknown";
    }
}

static const char *elf_type_name(uint16_t t) {
    switch (t) {
        case 0: return "NONE";
        case 1: return "REL (relocatable)";
        case 2: return "EXEC (executable)";
        case 3: return "DYN (shared object)";
        case 4: return "CORE";
        default: return "Unknown";
    }
}

/* pull CN (OID 2.5.4.3) from DER cert */
static std::string extract_der_cn(const uint8_t *data, size_t len) {
    for (size_t i = 0; i + 5 < len; i++) {
        if (data[i] == 0x55 && data[i+1] == 0x04 && data[i+2] == 0x03) {
            size_t pos = i + 3;
            if (pos + 2 > len) break;
            uint8_t str_tag = data[pos];
            if (str_tag != 0x0C && str_tag != 0x13 && str_tag != 0x16)
                continue;
            pos++;
            uint8_t str_len = data[pos];
            pos++;
            if (str_len > 127 || pos + str_len > len)
                continue;
            return std::string((const char *)data + pos, str_len);
        }
    }
    return "";
}

/* pull O (OID 2.5.4.10) from DER cert */
static std::string extract_der_org(const uint8_t *data, size_t len) {
    for (size_t i = 0; i + 5 < len; i++) {
        if (data[i] == 0x55 && data[i+1] == 0x04 && data[i+2] == 0x0A) {
            size_t pos = i + 3;
            if (pos + 2 > len) break;
            uint8_t str_tag = data[pos];
            if (str_tag != 0x0C && str_tag != 0x13 && str_tag != 0x16)
                continue;
            pos++;
            uint8_t str_len = data[pos];
            pos++;
            if (str_len > 127 || pos + str_len > len)
                continue;
            return std::string((const char *)data + pos, str_len);
        }
    }
    return "";
}

/*
 * MBN v7 signing segment layout (inside a NULL-type program header):
 *   +0x04 (word 1):  MBN version (== 7)
 *   +0x50 (word 20): SoC HW ID
 *   followed by hash table + X.509 cert chain
 */
static void parse_elf_file(const char *filename,
                           const uint8_t *data, size_t filesize) {

    printf("========================================\n");
    printf("File: %s\n", filename);
    printf("Size: %zu bytes\n", filesize);
    printf("========================================\n");

    if (filesize < 52) {
        fprintf(stderr, "Error: %s: too small for ELF32 header\n", filename);
        return;
    }

    Elf32Header ehdr = parse_elf32_header(data);

    if (ehdr.ei_class != 1) {
        fprintf(stderr, "Error: %s: not ELF32 (ei_class=%u)\n",
                filename, ehdr.ei_class);
        return;
    }
    if (ehdr.ei_data != 1) {
        fprintf(stderr, "Error: %s: not little-endian (ei_data=%u)\n",
                filename, ehdr.ei_data);
        return;
    }

    printf("\nELF Header:\n");
    printf("  Class:          ELF32\n");
    printf("  Data:           Little-endian\n");
    printf("  Type:           %s (0x%04x)\n",
           elf_type_name(ehdr.e_type), ehdr.e_type);
    printf("  Machine:        %s (0x%04x)\n",
           elf_machine_name(ehdr.e_machine), ehdr.e_machine);
    printf("  Entry Point:    0x%08x\n", ehdr.e_entry);
    printf("  Flags:          0x%08x", ehdr.e_flags);

    if (ehdr.e_machine == 0xF3) {
        bool has_rvc = (ehdr.e_flags & 0x01) != 0;
        uint8_t float_abi = (ehdr.e_flags >> 1) & 0x03;
        const char *float_names[] = {"soft-float", "single-float",
                                     "double-float", "quad-float"};
        printf(" (%s%s%s)",
               has_rvc ? "RVC" : "",
               has_rvc ? ", " : "",
               float_names[float_abi]);
    }
    printf("\n");

    if (ehdr.e_phoff == 0 || ehdr.e_phnum == 0 || ehdr.e_phentsize < 32) {
        printf("\n");
        return;
    }

    uint32_t total_filesz = 0;
    uint32_t total_memsz = 0;
    uint32_t total_bss = 0;
    uint32_t min_vaddr = 0xFFFFFFFF;
    uint32_t max_vaddr_end = 0;
    int load_count = 0;
    bool found_mbn_signing = false;
    size_t signing_seg_offset = 0;
    size_t signing_seg_size = 0;

    for (int i = 0; i < ehdr.e_phnum; i++) {
        size_t phoff = ehdr.e_phoff + (size_t)i * ehdr.e_phentsize;
        if (phoff + 32 > filesize) break;

        Elf32Phdr ph = parse_elf32_phdr(data + phoff);

        if (ph.p_type == 1 /* PT_LOAD */) {
            load_count++;
            total_filesz += ph.p_filesz;
            total_memsz += ph.p_memsz;
            if (ph.p_memsz > ph.p_filesz)
                total_bss += (ph.p_memsz - ph.p_filesz);
            if (ph.p_vaddr < min_vaddr)
                min_vaddr = ph.p_vaddr;
            uint32_t seg_end = ph.p_vaddr + ph.p_memsz;
            if (seg_end > max_vaddr_end)
                max_vaddr_end = seg_end;
        }

        /* MBN v7 signing: NULL segment with data, not the ELF-header-echo one */
        if (ph.p_type == 0 && ph.p_filesz > 0 &&
            !(ph.p_offset == 0 && ph.p_filesz == 52)) {
            if (ph.p_offset + ph.p_filesz <= filesize &&
                ph.p_offset + 8 <= filesize) {
                if (le32(data + ph.p_offset + 4) == 7) {
                    found_mbn_signing = true;
                    signing_seg_offset = ph.p_offset;
                    signing_seg_size = ph.p_filesz;
                }
            }
        }
    }

    if (load_count > 0) {
        printf("\nPatch Memory:\n");
        if (load_count == 1) {
            printf("  Load Address:   0x%08x\n", min_vaddr);
        } else {
            printf("  LOAD Segments:  %d\n", load_count);
            printf("  Address Range:  0x%08x - 0x%08x\n",
                   min_vaddr, max_vaddr_end);
        }
        printf("  Code Size:      %u bytes\n", total_filesz);
        if (total_bss > 0)
            printf("  BSS Size:       %u bytes\n", total_bss);
        printf("  Total RAM:      %u bytes\n", total_memsz);
    }

    if (found_mbn_signing && signing_seg_size > 88) {
        printf("\nMBN Signing:\n");

        const uint8_t *seg = data + signing_seg_offset;

        uint32_t mbn_version = le32(seg + 4);
        printf("  MBN Version:    %u\n", mbn_version);

        uint32_t soc_hw_id = le32(seg + 80); /* word 20 */
        if (soc_hw_id != 0)
            printf("  SoC HW ID:      0x%08x\n", soc_hw_id);

        /* walk the cert chain (DER-encoded X.509 certs, 0x30 0x82 prefix) */
        int cert_count = 0;
        std::string root_cn, root_org;

        for (size_t off = 0; off + 4 < signing_seg_size; off++) {
            if (seg[off] == 0x30 && seg[off+1] == 0x82) {
                uint16_t cert_len = ((uint16_t)seg[off+2] << 8) | seg[off+3];
                size_t total_cert = 4 + (size_t)cert_len;
                if (total_cert < 100 || off + total_cert > signing_seg_size)
                    continue;
                if (off + 8 < signing_seg_size &&
                    seg[off+4] == 0x30 && seg[off+5] == 0x82) {
                    cert_count++;
                    if (cert_count == 1) {
                        root_cn = extract_der_cn(seg + off, total_cert);
                        root_org = extract_der_org(seg + off, total_cert);
                    }
                    off += total_cert - 1;
                }
            }
        }

        if (cert_count > 0) {
            bool is_test = (root_cn.find("TEST") != std::string::npos);
            printf("  Signing:        %s\n",
                   is_test ? "TEST (development)" : "PRODUCTION");
            if (!root_cn.empty())
                printf("  Root CA:        %s\n", root_cn.c_str());
            if (!root_org.empty())
                printf("  Issuer:         %s\n", root_org.c_str());
        }
    }

    printf("\n");
}

static int parse_nvm_tags(const uint8_t *data, size_t len,
                          const char *section_label) {
    size_t offset = 0;
    int tag_count = 0;

    printf("  --- %s NVM Tags ---\n", section_label);

    while (offset + 12 <= len) {
        NvmTagHeader hdr = parse_tag_header(data + offset);

        if (offset + 12 + hdr.tag_len > len)
            break;

        tag_count++;

        printf("\n  Tag #%d\n", tag_count);
        printf("    Offset:     0x%04zx\n", offset);
        printf("    tag_id:     0x%04x (%u)\n", hdr.tag_id, hdr.tag_id);
        printf("    tag_len:    %u bytes\n", hdr.tag_len);

        if (hdr.tag_ptr != 0)
            printf("    tag_ptr:    0x%08x\n", hdr.tag_ptr);
        if (hdr.tag_ex_flag != 0)
            printf("    tag_ex_flag: 0x%08x\n", hdr.tag_ex_flag);

        auto it = known_tags.find(hdr.tag_id);
        if (it != known_tags.end())
            printf("    Known as:   %s\n", it->second);

        const uint8_t *payload = data + offset + 12;

        if (hdr.tag_id == 0x0002 && hdr.tag_len >= 6) {
            printf("    BD_ADDR:    %02x:%02x:%02x:%02x:%02x:%02x\n",
                   payload[5], payload[4], payload[3],
                   payload[2], payload[1], payload[0]);
        }

        if (hdr.tag_id == 0x0011 && hdr.tag_len >= 4) {
            uint32_t baud_word = le32(payload);
            printf("    UART word:  0x%08x\n", baud_word);
        }

        printf("    Data (%u bytes):\n", hdr.tag_len);
        hex_dump(payload, hdr.tag_len, 6);

        offset += 12 + hdr.tag_len;
    }

    return tag_count;
}

/*
 * NVM payload: 76-byte header then tags.
 */
static int parse_nvm_section(const uint8_t *payload, size_t len,
                             const char *section_label) {
    if (len < NVM_HEADER_SIZE) {
        fprintf(stderr, "Error: NVM payload too short for header"
                " (%zu bytes, need %d)\n", len, NVM_HEADER_SIZE);
        return 0;
    }

    NvmFileHeader nhdr = parse_nvm_file_header(payload);

    printf("  --- %s NVM Header ---\n", section_label);
    printf("    Version:      %u\n", nhdr.version);
    printf("    Flags:        0x%04x\n", nhdr.flags);
    if (nhdr.build_string[0] != '\0')
        printf("    Build String: %s\n", nhdr.build_string);

    return parse_nvm_tags(payload + NVM_HEADER_SIZE,
                          len - NVM_HEADER_SIZE, section_label);
}

static void parse_rampatch(const uint8_t *data, size_t len) {
    if (len < 24) {
        fprintf(stderr, "Error: rampatch payload too short"
                " (%zu bytes, need 24)\n", len);
        return;
    }

    RampatchHeader hdr = parse_rampatch_header(data);

    printf("  --- Rampatch Header ---\n");
    printf("    total_len:       %u (0x%08x)\n", hdr.total_len, hdr.total_len);
    printf("    patch_data_len:  %u (0x%08x)\n", hdr.patch_data_len,
           hdr.patch_data_len);

    printf("    sign_ver:        %u", hdr.sign_ver);
    if (hdr.sign_ver == 1)
        printf(" (v2 header format)");
    printf("\n");

    printf("    sign_algo:       0x%02x", hdr.sign_algo);
    switch (hdr.sign_algo) {
        case 0x00: printf(" (CRC-only, no signature)"); break;
        case 0x02: printf(" (RSA + SHA-256)"); break;
    }
    printf("\n");

    printf("    dwnd_cfg:        0x%02x", hdr.dwnd_cfg);
    if (hdr.dwnd_cfg != 0) {
        printf(" (");
        bool first = true;
        auto flag = [&](uint8_t bit, const char *name) {
            if (hdr.dwnd_cfg & bit) {
                if (!first) printf("|");
                printf("%s", name);
                first = false;
            }
        };
        flag(0x01, "send_tlv_status");
        flag(0x02, "signed_patch");
        flag(0x08, "rsa_verify_path");
        flag(0x80, "key_pair_B");
        uint8_t known_bits = 0x01 | 0x02 | 0x08 | 0x80;
        uint8_t unknown = hdr.dwnd_cfg & (uint8_t)~known_bits;
        if (unknown) {
            if (!first) printf("|");
            printf("other=0x%02x", unknown);
        }
        printf(")");
    }
    printf("\n");

    printf("    prod_id:         0x%04x (%u)", hdr.prod_id, hdr.prod_id);
    const char *pname = prod_id_name(hdr.prod_id);
    if (pname)
        printf(" [%s]", pname);
    printf("\n");

    printf("    build_ver:       0x%04x (%u)\n", hdr.build_ver, hdr.build_ver);
    printf("    patch_ver:       0x%04x (%u)\n", hdr.patch_ver, hdr.patch_ver);
    printf("    entry_addr:      0x%08x\n", hdr.entry_addr);

    size_t patch_offset = 24;
    size_t patch_bytes = len - 24;

    printf("    Patch code:      %zu bytes", patch_bytes);
    if (hdr.patch_data_len != 0 && hdr.patch_data_len <= patch_bytes)
        printf(" (header says %u)", hdr.patch_data_len);
    printf("\n");

    size_t show = patch_bytes < 64 ? patch_bytes : 64;
    if (show > 0) {
        printf("    First %zu bytes of patch code:\n", show);
        hex_dump(data + patch_offset, show, 6);
        if (patch_bytes > show)
            printf("      ... (%zu more bytes)\n", patch_bytes - show);
    }
}

static void parse_tlv_file(const char *filename,
                           const uint8_t *filedata, size_t filesize) {

    printf("========================================\n");
    printf("File: %s\n", filename);
    printf("Size: %zu bytes\n", filesize);
    printf("========================================\n");

    if (filesize < 4) {
        fprintf(stderr, "Error: %s: too small for TLV header\n", filename);
        return;
    }

    uint8_t  tlv_type = filedata[0];
    uint32_t tlv_len  = le24(filedata + 1);

    printf("TLV Header:\n");
    printf("  Type:   0x%02x (%s)\n", tlv_type, tlv_type_name(tlv_type));
    printf("  Length: %u (0x%06x)\n", tlv_len, tlv_len);

    if (tlv_len + 4 > filesize)
        tlv_len = filesize - 4;

    const uint8_t *payload = filedata + 4;

    switch (tlv_type) {

    case TLV_TYPE_PATCH:
    case TLV_TYPE_XMEM_PATCH:
        parse_rampatch(payload, tlv_len);
        break;

    case TLV_TYPE_BT_NVM:
        {
            int n = parse_nvm_section(payload, tlv_len, "BT");
            printf("\n  Total BT NVM tags: %d\n", n);
        }
        break;

    case TLV_TYPE_FM_NVM:
        {
            int n = parse_nvm_section(payload, tlv_len, "FM");
            printf("\n  Total FM NVM tags: %d\n", n);
        }
        break;

    case TLV_TYPE_BT_FM_NVM:
        {
            printf("\n  Combined BT+FM NVM container:\n");
            size_t off = 0;
            int section_num = 0;

            while (off + 4 <= tlv_len) {
                uint8_t  inner_type = payload[off];
                uint32_t inner_len  = le24(payload + off + 1);

                section_num++;
                printf("\n  Inner Section %d:\n", section_num);
                printf("    Type:   0x%02x (%s)\n", inner_type,
                       tlv_type_name(inner_type));
                printf("    Length: %u\n", inner_len);

                if (off + 4 + inner_len > tlv_len)
                    inner_len = tlv_len - off - 4;

                const char *label = "Unknown";
                if (inner_type == TLV_TYPE_BT_NVM)  label = "BT";
                if (inner_type == TLV_TYPE_FM_NVM)  label = "FM";

                int n = parse_nvm_section(payload + off + 4, inner_len, label);
                printf("\n    Total %s NVM tags in section: %d\n", label, n);

                off += 4 + inner_len;
            }
        }
        break;

    default:
        printf("  Unknown TLV type 0x%02x - raw hex dump:\n", tlv_type);
        hex_dump(payload, tlv_len < 256 ? tlv_len : 256, 4);
        if (tlv_len > 256)
            printf("    ... (%u more bytes)\n", tlv_len - 256);
        break;
    }

    printf("\n");
}

static bool write_file(const char *path, const std::vector<uint8_t> &data) {
    FILE *f = fopen(path, "wb");
    if (!f) {
        fprintf(stderr, "Error: cannot open '%s' for writing: %s\n",
                path, strerror(errno));
        return false;
    }
    size_t wr = fwrite(data.data(), 1, data.size(), f);
    fclose(f);
    if (wr != data.size()) {
        fprintf(stderr, "Error: short write to '%s': %zu of %zu bytes\n",
                path, wr, data.size());
        return false;
    }
    return true;
}

/* "1a9351e5f07c" -> raw bytes, no 0x prefix, no spaces */
static std::vector<uint8_t> parse_hex_string(const char *s) {
    std::vector<uint8_t> out;
    size_t len = strlen(s);
    if (len % 2 != 0) {
        fprintf(stderr, "Error: hex value must have even number of digits\n");
        return {};
    }
    for (size_t i = 0; i < len; i += 2) {
        char byte_str[3] = { s[i], s[i+1], '\0' };
        char *end = nullptr;
        unsigned long val = strtoul(byte_str, &end, 16);
        if (end != byte_str + 2) {
            fprintf(stderr, "Error: invalid hex digit at position %zu: '%c%c'\n",
                    i, s[i], s[i+1]);
            return {};
        }
        out.push_back((uint8_t)val);
    }
    return out;
}

static bool modify_nvm_tag(const char *filename,
                           std::vector<uint8_t> &filedata,
                           uint16_t target_tag_id,
                           const std::vector<uint8_t> &new_value) {

    if (filedata.size() < 4) {
        fprintf(stderr, "Error: %s: too small for TLV header\n", filename);
        return false;
    }

    uint8_t tlv_type = filedata[0];
    uint32_t tlv_len = le24(filedata.data() + 1);
    if (tlv_len + 4 > filedata.size())
        tlv_len = filedata.size() - 4;

    struct section { size_t base; size_t len; };
    std::vector<section> sections;

    if (tlv_type == TLV_TYPE_BT_NVM || tlv_type == TLV_TYPE_FM_NVM) {
        sections.push_back({ 4, tlv_len });
    } else if (tlv_type == TLV_TYPE_BT_FM_NVM) {
        size_t off = 0;
        while (off + 4 <= tlv_len) {
            uint32_t inner_len = le24(filedata.data() + 4 + off + 1);
            if (off + 4 + inner_len > tlv_len)
                inner_len = tlv_len - off - 4;
            sections.push_back({ 4 + off + 4, inner_len });
            off += 4 + inner_len;
        }
    } else {
        fprintf(stderr, "Error: %s: TLV type 0x%02x is not an NVM file "
                "(expected 0x02, 0x03, or 0x04)\n", filename, tlv_type);
        return false;
    }

    for (const auto &sec : sections) {
        size_t offset = 0;
        while (offset + 12 <= sec.len) {
            size_t abs_off = sec.base + offset;
            uint16_t tag_id = le16(filedata.data() + abs_off);
            uint16_t tag_len = le16(filedata.data() + abs_off + 2);

            if (offset + 12 + tag_len > sec.len)
                break;

            if (tag_id == target_tag_id) {
                size_t data_off = abs_off + 12;

                if (new_value.size() > tag_len) {
                    fprintf(stderr,
                        "Error: value is %zu bytes but tag 0x%04x data "
                        "field is only %u bytes\n",
                        new_value.size(), target_tag_id, tag_len);
                    return false;
                }

                memcpy(filedata.data() + data_off,
                       new_value.data(), new_value.size());

                if (new_value.size() < tag_len) {
                    memset(filedata.data() + data_off + new_value.size(),
                           0, tag_len - new_value.size());
                    printf("Tag 0x%04x: wrote %zu bytes + %zu bytes zero-fill "
                           "(tag_len=%u)\n",
                           target_tag_id, new_value.size(),
                           (size_t)tag_len - new_value.size(), tag_len);
                } else {
                    printf("Tag 0x%04x: wrote %zu bytes (exact fit)\n",
                           target_tag_id, new_value.size());
                }

                printf("  New data:\n");
                hex_dump(filedata.data() + data_off, tag_len, 4);

                return true;
            }

            offset += 12 + tag_len;
        }
    }

    fprintf(stderr, "Error: tag 0x%04x not found in %s\n",
            target_tag_id, filename);
    return false;
}

static std::vector<uint8_t> read_file(const char *path) {
    FILE *f = fopen(path, "rb");
    if (!f) {
        fprintf(stderr, "Error: cannot open '%s': %s\n", path, strerror(errno));
        return {};
    }

    fseek(f, 0, SEEK_END);
    long sz = ftell(f);
    fseek(f, 0, SEEK_SET);

    if (sz <= 0) {
        fclose(f);
        fprintf(stderr, "Error: '%s' is empty or unreadable\n", path);
        return {};
    }

    std::vector<uint8_t> buf(sz);
    size_t rd = fread(buf.data(), 1, sz, f);
    fclose(f);

    if ((long)rd != sz)
        buf.resize(rd);

    return buf;
}

/* ELF magic at bytes 0-3, otherwise assume TLV */
static void parse_file(const char *filename,
                       const uint8_t *data, size_t size) {
    if (size >= 4 &&
        data[0] == 0x7F && data[1] == 'E' &&
        data[2] == 'L'  && data[3] == 'F') {
        parse_elf_file(filename, data, size);
    } else {
        parse_tlv_file(filename, data, size);
    }
}

static void print_usage(const char *prog) {
    fprintf(stderr,
        "Usage: %s [options] <file1.bin> [file2 ...]\n"
        "\n"
        "Parse mode (default):\n"
        "  %s <file>              Parse and display file contents\n"
        "\n"
        "Write mode:\n"
        "  %s -w <tag_id> -v <hex_value> <file.bin>\n"
        "    Modify an NVM tag in-place. The file is overwritten.\n"
        "    tag_id:     hex tag ID (e.g. 0x0002 or 2)\n"
        "    hex_value:  hex bytes, no 0x prefix, no spaces\n"
        "                (e.g. 1a9351e5f07c for BD_ADDR)\n"
        "    If value is shorter than tag_len, remainder is zero-filled.\n"
        "\n"
        "Supported formats:\n"
        "  ELF/MBN  - ELF32 firmware with MBN v7 signing info\n"
        "  Type 0x01 - PATCH (rampatch)\n"
        "  Type 0x02 - BT_NVM\n"
        "  Type 0x03 - FM_NVM\n"
        "  Type 0x04 - BT_FM_NVM (combined)\n"
        "  Type 0x05 - XMEM_PATCH\n"
        "\n"
        "Supported chips (by prod_id):\n"
        "  0x0A cherokee (WCN3990)          0x13 hastings (QCA6490/WCN685x)\n"
        "  0x15 moselle (WCN6750)           0x19 hamilton (WCN7850)\n"
        "  0x1E brahma/ganges v1 (WCN7880)  0x21 brahma v2 (WCN7880)\n",
        prog, prog, prog);
}

int main(int argc, char **argv) {
    if (argc < 2) {
        print_usage(argv[0]);
        return 1;
    }

    const char *write_tag_str = nullptr;
    const char *write_val_str = nullptr;

    int file_start = 1;
    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], "-w") == 0 && i + 1 < argc) {
            write_tag_str = argv[++i];
            file_start = i + 1;
        } else if (strcmp(argv[i], "-v") == 0 && i + 1 < argc) {
            write_val_str = argv[++i];
            file_start = i + 1;
        }
    }

    if (write_tag_str || write_val_str) {
        if (!write_tag_str || !write_val_str || file_start >= argc) {
            fprintf(stderr, "Error: write mode requires -w <tag_id> "
                    "-v <hex_value> <file>\n");
            return 1;
        }

        char *end = nullptr;
        unsigned long tag_id = strtoul(write_tag_str, &end, 16);
        if (*end != '\0' || tag_id > 0xFFFF) {
            fprintf(stderr, "Error: invalid tag ID '%s' "
                    "(expected hex, e.g. 0x0002 or 2)\n", write_tag_str);
            return 1;
        }

        std::vector<uint8_t> new_value = parse_hex_string(write_val_str);
        if (new_value.empty() && strlen(write_val_str) > 0)
            return 1;

        const char *filename = argv[file_start];
        std::vector<uint8_t> data = read_file(filename);
        if (data.empty())
            return 1;

        if (!modify_nvm_tag(filename, data, (uint16_t)tag_id, new_value))
            return 1;

        if (!write_file(filename, data))
            return 1;

        printf("Wrote %s\n", filename);
        return 0;
    }

    for (int i = file_start; i < argc; i++) {
        std::vector<uint8_t> data = read_file(argv[i]);
        if (data.empty())
            continue;
        parse_file(argv[i], data.data(), data.size());
    }

    return 0;
}
