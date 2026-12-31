#pragma once
/* libnx's checksum helpers are inline functions that need these; nothing under test calls them. */
#include <stdint.h>
static inline uint32_t __crc32b(uint32_t c, uint8_t) { return c; }
static inline uint32_t __crc32h(uint32_t c, uint16_t) { return c; }
static inline uint32_t __crc32w(uint32_t c, uint32_t) { return c; }
static inline uint32_t __crc32d(uint32_t c, uint64_t) { return c; }
static inline uint32_t __crc32cb(uint32_t c, uint8_t) { return c; }
static inline uint32_t __crc32ch(uint32_t c, uint16_t) { return c; }
static inline uint32_t __crc32cw(uint32_t c, uint32_t) { return c; }
static inline uint32_t __crc32cd(uint32_t c, uint64_t) { return c; }
