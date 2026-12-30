/*
 * Airoha AN7581 / EN7581 frame engine, QDMA and GDM1/GDM4 conduits
 *
 * Minimal model sufficient for the stock Linux airoha_eth driver to
 * probe, register the GDM1 DSA conduit and GDM4 WAN device, and move
 * frames between the switch CPU port, the WAN NIC and the QDMA TX/RX
 * rings. The PPE also implements a functional subset of the AN7581
 * 80-byte FOE ABI for plain IPv4 TCP/UDP NAPT.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_NET_AIROHA_ETH_H
#define HW_NET_AIROHA_ETH_H

#include "hw/core/irq.h"
#include "hw/core/sysbus.h"
#include "net/net.h"
#include "qom/object.h"
#include "qemu/timer.h"
#include "hw/net/airoha-ppe.h"

struct AirohaGswState;
struct AirohaEthState;

#define TYPE_AIROHA_ETH "airoha-eth"
OBJECT_DECLARE_SIMPLE_TYPE(AirohaEthState, AIROHA_ETH)

#define AIROHA_ETH_NUM_IRQS          10
#define AIROHA_ETH_NUM_QDMA          2
#define AIROHA_ETH_NUM_TX_RINGS      32
#define AIROHA_ETH_NUM_RX_RINGS      32
#define AIROHA_ETH_TX_DESC_NUM       1024
#define AIROHA_ETH_NUM_TX_IRQ_QUEUES 2

typedef struct AirohaQdmaIrqQueue {
    struct AirohaQdmaState *qdma;
    QEMUTimer *timer;
    int id;
    uint32_t rd;
    uint32_t wr;
    uint32_t pending;
} AirohaQdmaIrqQueue;

typedef struct AirohaQdmaTxFrame {
    uint8_t *data;
    size_t len;
    uint32_t msg0;
    uint32_t msg1;
    bool active;
    bool drop;
} AirohaQdmaTxFrame;

#define AIROHA_ETH_NUM_TRTCM_BLOCKS 4
#define AIROHA_ETH_NUM_TRTCM_PARAMS 512

typedef struct AirohaQdmaTrtcmParam {
    uint32_t key;
    uint32_t lo;
    uint32_t hi;
    uint8_t valid;
} AirohaQdmaTrtcmParam;

typedef struct AirohaQdmaTrtcmBlock {
    AirohaQdmaTrtcmParam params[AIROHA_ETH_NUM_TRTCM_PARAMS];
    uint32_t data_lo;
    uint32_t data_hi;
} AirohaQdmaTrtcmBlock;

typedef struct AirohaQdmaState {
    struct AirohaEthState *eth;
    int id;
    MemoryRegion iomem;
    uint32_t regs[0x2000 / 4];
    AirohaQdmaIrqQueue tx_irq[AIROHA_ETH_NUM_TX_IRQ_QUEUES];
    AirohaQdmaTxFrame tx_frame[AIROHA_ETH_NUM_TX_RINGS];
    AirohaQdmaTrtcmBlock trtcm[AIROHA_ETH_NUM_TRTCM_BLOCKS];
} AirohaQdmaState;

struct AirohaEthState {
    SysBusDevice parent_obj;

    MemoryRegion fe_iomem;
    AirohaQdmaState qdma[AIROHA_ETH_NUM_QDMA];
    qemu_irq irqs[AIROHA_ETH_NUM_IRQS];

    struct AirohaGswState *gsw;

    /*
     * The DTS describes 0x2600 bytes, but page granular ioremap makes
     * the whole third page accessible (e.g. GDM4 offsets up to 0x27fc).
     */
    uint32_t fe_regs[0x3000 / 4];
    AirohaPpeState *ppe;
    int64_t ppe_ts_epoch;
    uint32_t ppe_ts_base;

    /* GDM4 WAN host-side NIC, exposed as model=wan0. */
    NICConf conf;
    NICState *nic;
};

/* Called by the switch model to deliver a frame to the GDM1 conduit. */
void airoha_eth_receive_frame(AirohaEthState *s, const uint8_t *buf,
                              size_t len);

/* True when the GDM4 WAN backend is present and the link is up. */
bool airoha_eth_wan_link_up(AirohaEthState *s);

void airoha_eth_ppe_transmit(AirohaEthState *s, unsigned port,
                             const uint8_t *buf, size_t len, uint16_t tag);

#endif /* HW_NET_AIROHA_ETH_H */
