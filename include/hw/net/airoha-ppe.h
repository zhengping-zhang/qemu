/* SPDX-License-Identifier: GPL-2.0-or-later */
#ifndef HW_NET_AIROHA_PPE_H
#define HW_NET_AIROHA_PPE_H

#include "exec/hwaddr.h"

#define AIROHA_PPE_SRAM_ENTRIES 8192
#define AIROHA_PPE_ENTRY_WORDS 20

typedef struct AirohaPpeState {
    uint32_t sram[AIROHA_PPE_SRAM_ENTRIES][AIROHA_PPE_ENTRY_WORDS];
    uint32_t update[4][16][16];
    uint64_t hits;
    uint64_t bytes;
    uint64_t learned;
    uint64_t cpu;
    uint64_t dropped;
    uint64_t aged;
    uint64_t dma_errors;
} AirohaPpeState;

typedef struct AirohaPpeCpu {
    bool valid;
    uint16_t index;
    uint8_t reason;
} AirohaPpeCpu;

struct AirohaEthState;
void airoha_ppe_init(struct AirohaEthState *s);
void airoha_ppe_reset(struct AirohaEthState *s);
bool airoha_ppe_read(struct AirohaEthState *s, hwaddr addr, uint32_t *value);
bool airoha_ppe_write(struct AirohaEthState *s, hwaddr addr, uint32_t value);
bool airoha_ppe_receive(struct AirohaEthState *s, unsigned ppe,
                        const uint8_t *buf, size_t len, AirohaPpeCpu *cpu);

#endif
