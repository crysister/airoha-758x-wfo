/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
/*
 * Host-side full-pipeline loopback simulation test for the clean-room
 * EN7581 + MT7996 (BE19000 / Eagle HW-RRO v3.0) WFO firmware modules:
 *   - Mainline mt76 Mailbox probe/config/stop/reset (all 17 active commands)
 *   - Bounds-safe tx-bufid clearing (verifies zero overflow past token_size*2)
 *   - Hart 6 RRO ind_cmd Part 1 + ACK_SN + msdu_pg recycle
 *   - Hart 5 RRO Part 2 -> FE TDMA TX0 (802.3 hdr_off+2B pad, runt 60B pad)
 *   - Hart 0 TDMA TX-Done FIFO: PPE-Hit fast-free & PPE-Miss (FOE/CRSN) loop
 *   - Hart 3 HostADPT RX0 (24B + GDMA ch3) & TX2 (208B + GDMA ch0 76B txwi)
 *   - Hart 1 5-ring refill (RRO0/2 + MSDU_PG0/1/2 + wraparound magic_cnt)
 *   - Hart 2 Zero-copy TDMA RX -> 128B HW TXD+TXP + Slow-path TXDMAD
 *   - Hart 4 TXFREE v3 2x15-bit token recycle + HostADPT event forwarding
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>

#define WFO_MT7996_HOST_TEST 1
#include "mt7996_wfo_hw.h"
#include "npu_app.h"

static int g_pass;
static int g_fail;

#define CHECK(cond) do { \
    if (cond) { g_pass++; } \
    else { \
        fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
        g_fail++; \
    } \
} while (0)

/* -------------------------------------------------------------------------
 * Virtual AN7581 + MT7996 Hardware Bus & Memory Backing
 * ------------------------------------------------------------------------- */
#define SIM_PKT_PA          0x8A000000u
#define SIM_TX_PKT_PA       0x8CC00000u
#define SIM_TX_BUFID_PA     0x90C00000u
#define SIM_BA_PA           0x90C10000u
#define SIM_ADDR_ELEM0_PA   0x92000000u
#define SIM_SESSION_PA      0x92100000u
#define SIM_TXFREE_RING_PA  0x92200000u
#define SIM_TXD_DRAM_B0_PA  0x92300000u
#define SIM_TXD_DRAM_B2_PA  0x92400000u
#define SIM_HADPT_TX2_PA    0x92500000u
#define SIM_HADPT_RX0_PA    0x92600000u
#define SIM_PAGE_POOL_PA    0x92700000u
#define SIM_SKB_TX_PA       0x92800000u

/* Simulated PCIe BAR MMIO addresses */
#define SIM_PCIE_RRO_B0     0x1FC00100u
#define SIM_PCIE_RRO_B2     0x1FC40100u
#define SIM_PCIE_PG_B0      0x1FC00200u
#define SIM_PCIE_PG_B1      0x1FC00210u
#define SIM_PCIE_PG_B2      0x1FC40220u
#define SIM_PCIE_IND_CMD    0x1FC00300u
#define SIM_PCIE_TXFREE     0x1FC00400u
#define SIM_PCIE_TX_B0      0x1FC00500u
#define SIM_PCIE_TX_B2      0x1FC40500u
#define SIM_PCIE_ACK_SN     0x1FC00600u

static uint8_t sim_l2c_sram[0x40000];
static uint8_t sim_main_sram[WFO_MAIN_TOTAL_BYTES];
static uint8_t sim_pkt_dram[64u * 2048u];     /* First 64 RX bufs backed */
static uint8_t sim_tx_pkt_dram[4096u * 2048u];/* 4096 TX bufs backed */
static uint8_t sim_tx_bufid_dram[0x10000];    /* 64 KiB with canary check */
static uint8_t sim_ba_dram[2048u * 128u];     /* 2048 MSDU pages backed */
static uint8_t sim_addr_elem0[8192u * 8u];
static uint8_t sim_session[1024u * 8u];
static uint8_t sim_txfree_ring[1024u * 16u];
static uint8_t sim_txd_dram_b0[512u * 256u];
static uint8_t sim_txd_dram_b2[1024u * 256u];
static uint8_t sim_hadpt_tx2[64u * 208u];
static uint8_t sim_hadpt_rx0[512u * 24u];
static uint8_t sim_page_pool[16u * 2048u];
static uint8_t sim_skb_tx[2048u];

struct sim_reg_entry {
    uint32_t addr;
    uint32_t val;
};

static struct sim_reg_entry sim_regs[128];
static uint32_t sim_reg_cnt;

/* Hardware TDMA TX-Done FIFO simulation */
struct sim_txdone_item {
    uint32_t fifo_word; /* bit16=fast_free, [15:0]=buf_id */
    uint32_t info_word; /* [15:0]=foe_entry, [20:16]=crsn */
};
static struct sim_txdone_item sim_txdone_q[16];
static uint32_t sim_txdone_head, sim_txdone_tail;

static uint32_t sim_gdma_calls[16];
static uint32_t sim_last_ack_sn;
static uint32_t sim_ack_sn_cnt;

static uint32_t *sim_find_reg(uint32_t addr, int create)
{
    uint32_t i;

    for (i = 0u; i < sim_reg_cnt; i++) {
        if (sim_regs[i].addr == addr)
            return &sim_regs[i].val;
    }
    if (create && sim_reg_cnt < 128u) {
        sim_regs[sim_reg_cnt].addr = addr;
        sim_regs[sim_reg_cnt].val = 0u;
        return &sim_regs[sim_reg_cnt++].val;
    }
    return NULL;
}

static uint32_t sim_mmio_r32(uint32_t addr)
{
    uint32_t *p;

    if (addr == (uint32_t)AIROHA_FE_TDMA_TXDONE_CNT)
        return sim_txdone_tail - sim_txdone_head;
    if (addr == (uint32_t)AIROHA_FE_TDMA_TXDONE_FIFO) {
        if (sim_txdone_head == sim_txdone_tail)
            return 0x80000000u; /* empty */
        return sim_txdone_q[sim_txdone_head & 15u].fifo_word;
    }
    if (addr == (uint32_t)AIROHA_FE_TDMA_TXDONE_INFO) {
        if (sim_txdone_head == sim_txdone_tail)
            return 0u;
        return sim_txdone_q[sim_txdone_head & 15u].info_word;
    }
    p = sim_find_reg(addr, 0);
    return p ? *p : 0u;
}

static void sim_mmio_w32(uint32_t addr, uint32_t val)
{
    uint32_t *p;

    if (addr == (uint32_t)AIROHA_FE_TDMA_TXDONE_FIFO) {
        if ((val & 0x40000000u) != 0u && sim_txdone_head != sim_txdone_tail)
            sim_txdone_head++;
        return;
    }
    if (addr == SIM_PCIE_ACK_SN) {
        sim_last_ack_sn = val;
        sim_ack_sn_cnt++;
    }
    p = sim_find_reg(addr, 1);
    if (p)
        *p = val;
}

static void *sim_dram_ptr(uint32_t paddr)
{
    uint32_t pa = (paddr & 0x3FFFFFFFu) | 0x80000000u;

    if (pa >= SIM_PKT_PA && pa < SIM_PKT_PA + sizeof(sim_pkt_dram))
        return &sim_pkt_dram[pa - SIM_PKT_PA];
    if (pa >= SIM_TX_PKT_PA && pa < SIM_TX_PKT_PA + sizeof(sim_tx_pkt_dram))
        return &sim_tx_pkt_dram[pa - SIM_TX_PKT_PA];
    if (pa >= SIM_TX_BUFID_PA && pa < SIM_TX_BUFID_PA + sizeof(sim_tx_bufid_dram))
        return &sim_tx_bufid_dram[pa - SIM_TX_BUFID_PA];
    if (pa >= SIM_BA_PA && pa < SIM_BA_PA + sizeof(sim_ba_dram))
        return &sim_ba_dram[pa - SIM_BA_PA];
    if (pa >= SIM_ADDR_ELEM0_PA && pa < SIM_ADDR_ELEM0_PA + sizeof(sim_addr_elem0))
        return &sim_addr_elem0[pa - SIM_ADDR_ELEM0_PA];
    if (pa >= SIM_SESSION_PA && pa < SIM_SESSION_PA + sizeof(sim_session))
        return &sim_session[pa - SIM_SESSION_PA];
    if (pa >= SIM_TXFREE_RING_PA && pa < SIM_TXFREE_RING_PA + sizeof(sim_txfree_ring))
        return &sim_txfree_ring[pa - SIM_TXFREE_RING_PA];
    if (pa >= SIM_TXD_DRAM_B0_PA && pa < SIM_TXD_DRAM_B0_PA + sizeof(sim_txd_dram_b0))
        return &sim_txd_dram_b0[pa - SIM_TXD_DRAM_B0_PA];
    if (pa >= SIM_TXD_DRAM_B2_PA && pa < SIM_TXD_DRAM_B2_PA + sizeof(sim_txd_dram_b2))
        return &sim_txd_dram_b2[pa - SIM_TXD_DRAM_B2_PA];
    if (pa >= SIM_HADPT_TX2_PA && pa < SIM_HADPT_TX2_PA + sizeof(sim_hadpt_tx2))
        return &sim_hadpt_tx2[pa - SIM_HADPT_TX2_PA];
    if (pa >= SIM_HADPT_RX0_PA && pa < SIM_HADPT_RX0_PA + sizeof(sim_hadpt_rx0))
        return &sim_hadpt_rx0[pa - SIM_HADPT_RX0_PA];
    if (pa >= SIM_PAGE_POOL_PA && pa < SIM_PAGE_POOL_PA + sizeof(sim_page_pool))
        return &sim_page_pool[pa - SIM_PAGE_POOL_PA];
    if (pa >= SIM_SKB_TX_PA && pa < SIM_SKB_TX_PA + sizeof(sim_skb_tx))
        return &sim_skb_tx[pa - SIM_SKB_TX_PA];
    return NULL;
}

static int sim_gdma_copy(uint32_t ch, uint32_t src_pa, uint32_t dst_pa, uint32_t len)
{
    void *s = sim_dram_ptr(src_pa);
    void *d = sim_dram_ptr(dst_pa);

    if (ch >= 16u || !s || !d)
        return -1;
    memcpy(d, s, len);
    sim_gdma_calls[ch]++;
    return 0;
}

static uint32_t sim_sram_to_pa(const void *va)
{
    uintptr_t u = (uintptr_t)va;
    uintptr_t l2 = (uintptr_t)sim_l2c_sram;
    uintptr_t mn = (uintptr_t)sim_main_sram;

    if (u >= l2 && u < l2 + sizeof(sim_l2c_sram))
        return (uint32_t)(AIROHA_NPU_L2C_SRAM_BASE + (u - l2));
    if (u >= mn && u < mn + sizeof(sim_main_sram))
        return (uint32_t)(0x1E81E000u + (u - mn));
    return 0u;
}

static const struct mt7996_wfo_host_ops g_sim_ops = {
    .mmio_r32   = sim_mmio_r32,
    .mmio_w32   = sim_mmio_w32,
    .dram_ptr   = sim_dram_ptr,
    .gdma_copy  = sim_gdma_copy,
    .sram_to_pa = sim_sram_to_pa,
};

/* Helpers to invoke mainline WLAN Mailbox commands */
static int send_wlan_set_u32(uint32_t ifidx, uint32_t func_id, uint32_t v0)
{
    struct wfo_wlan_mbox_data msg;

    memset(&msg, 0, sizeof(msg));
    msg.hdr = (ifidx & 0xFu) | (WFO_WLAN_OP_SET << 4);
    msg.func_id = func_id;
    memcpy(msg.d, &v0, 4u);
    return mt7996_wfo_handle_wifi_mbox(&msg, 12u);
}

static int send_wlan_inode(uint32_t ifidx, uint32_t dir, uint32_t addr)
{
    struct wfo_wlan_mbox_data msg;

    memset(&msg, 0, sizeof(msg));
    msg.hdr = (ifidx & 0xFu) | (WFO_WLAN_OP_SET << 4);
    msg.func_id = WLAN_SET_INODE_TXRX_REG_ADDR;
    memcpy(msg.d, &dir, 4u);
    memcpy(msg.d + 4u, &addr, 4u);
    return mt7996_wfo_handle_wifi_mbox(&msg, 24u);
}

static int send_wlan_get_u32(uint32_t ifidx, uint32_t func_id, uint32_t *out)
{
    struct wfo_wlan_mbox_data msg;
    int rc;

    memset(&msg, 0, sizeof(msg));
    msg.hdr = (ifidx & 0xFu) | (WFO_WLAN_OP_GET << 4);
    msg.func_id = func_id;
    rc = mt7996_wfo_handle_wifi_mbox(&msg, 12u);
    if (rc == NPU_RPC_OK && out)
        memcpy(out, msg.d, 4u);
    return rc;
}

static void push_sim_txdone(uint16_t buf_id, int fast_free,
                            uint16_t foe_entry, uint8_t crsn)
{
    uint32_t slot = sim_txdone_tail & 15u;

    sim_txdone_q[slot].fifo_word = (uint32_t)buf_id | (fast_free ? (1u << 16) : 0u);
    sim_txdone_q[slot].info_word = (uint32_t)foe_entry | (((uint32_t)crsn & 0x1Fu) << 16);
    sim_txdone_tail++;
}

int main(void)
{
    uint32_t val = 0u;
    uint32_t i;

    memset(&g_mt7996_wfo, 0, sizeof(g_mt7996_wfo));
    memset(sim_l2c_sram, 0, sizeof(sim_l2c_sram));
    memset(sim_main_sram, 0, sizeof(sim_main_sram));
    memset(sim_tx_bufid_dram, 0xA5, sizeof(sim_tx_bufid_dram));
    mt7996_wfo_set_host_ops(&g_sim_ops);

    /* 1. Initialize SRAM pools */
    CHECK(mt7996_pool_init_sram((uintptr_t)sim_l2c_sram,
                                (uintptr_t)sim_main_sram) == 0);

    /* 2. Full mainline mt76 Mailbox Probe & Dual-HIF Handshake */
    CHECK(send_wlan_get_u32(0u, WLAN_GET_NPU_VERSION, &val) == NPU_RPC_OK);
    CHECK(val == 1111u); /* Triggers 16K HW token expansion on XR1710G */

    /* Set token_size = 4096 (8 KiB tx-bufid) first to verify bounds-safe clear */
    CHECK(send_wlan_set_u32(0u, WLAN_SET_TOKEN_ID_SIZE, 4096u) == NPU_RPC_OK);
    CHECK(send_wlan_set_u32(1u, WLAN_SET_NPU_BAND0_ONCPU, 0u) == NPU_RPC_OK);
    CHECK(send_wlan_set_u32(0u, WLAN_SET_TX_BUF_CHECK_ADDR, SIM_TX_BUFID_PA) == NPU_RPC_OK);
    /* Bytes [0..8191] must be zeroed; byte 8192 canary MUST stay 0xA5! */
    CHECK(sim_tx_bufid_dram[0] == 0u && sim_tx_bufid_dram[8191] == 0u);
    CHECK(sim_tx_bufid_dram[8192] == 0xA5u);

    /* Now configure full 16K token mode (XR1710G) */
    CHECK(send_wlan_set_u32(0u, WLAN_SET_TOKEN_ID_SIZE, 16384u) == NPU_RPC_OK);
    CHECK(sim_tx_bufid_dram[32767] == 0u && sim_tx_bufid_dram[32768] == 0xA5u);

    CHECK(send_wlan_set_u32(0u, WLAN_SET_PKT_BUF_ADDR, SIM_PKT_PA) == NPU_RPC_OK);
    CHECK(send_wlan_set_u32(0u, WLAN_SET_TX_PKT_BUF_ADDR, SIM_TX_PKT_PA) == NPU_RPC_OK);
    CHECK(send_wlan_set_u32(0u, WLAN_SET_DRAM_BA_NODE_ADDR, SIM_BA_PA) == NPU_RPC_OK);
    CHECK(send_wlan_set_u32(0u, WLAN_SET_IS_FORCE_TO_CPU, 0u) == NPU_RPC_OK);
    CHECK(send_wlan_set_u32(0u, WLAN_SET_PCIE_PORT_TYPE, 2u) == NPU_RPC_OK); /* Dual-HIF */

    /* Reject addresses >= 0xc0000000 (1 GiB NPU window guard) */
    CHECK(send_wlan_set_u32(0u, WLAN_SET_PKT_BUF_ADDR, 0xC0000000u) == NPU_RPC_FAIL);

    /* Register RRO addr_elem[0] & session; reject Kite ifindex=5 */
    CHECK(send_wlan_inode(WLAN_INODE_SET_ADDR_ELEM, 0u, SIM_ADDR_ELEM0_PA) == NPU_RPC_OK);
    CHECK(send_wlan_inode(WLAN_INODE_SET_SESSION, 0u, SIM_SESSION_PA) == NPU_RPC_OK);
    CHECK(send_wlan_inode(WLAN_INODE_SET_EMI_KITE, 0u, 0x92000000u) == NPU_RPC_FAIL);
    CHECK(((struct mt7996_rro_addr_elem *)sim_addr_elem0)[0].w1 == 0xFF000000u);
    CHECK(((struct mt7996_rro_addr_elem *)sim_session)[1023].w1 == 0xFF000000u);

    /* Configure all MT7996 ring depths & PCIe addresses */
    CHECK(send_wlan_set_u32(0u, WLAN_SET_DESC, 32u) == NPU_RPC_OK); /* RRO B0 */
    CHECK(send_wlan_set_u32(2u, WLAN_SET_DESC, 16u) == NPU_RPC_OK); /* RRO B2 */
    CHECK(send_wlan_set_u32(5u, WLAN_SET_DESC, 16u) == NPU_RPC_OK); /* MSDU PG B0 */
    CHECK(send_wlan_set_u32(6u, WLAN_SET_DESC, 16u) == NPU_RPC_OK); /* MSDU PG B1 */
    CHECK(send_wlan_set_u32(7u, WLAN_SET_DESC, 16u) == NPU_RPC_OK); /* MSDU PG B2 */
    CHECK(send_wlan_set_u32(8u, WLAN_SET_DESC, 64u) == NPU_RPC_OK); /* IND CMD */
    CHECK(send_wlan_set_u32(10u, WLAN_SET_DESC, 16u) == NPU_RPC_OK); /* TXFREE */

    CHECK(send_wlan_set_u32(0u, WLAN_SET_RX_RING_TXDONE_BASE, SIM_TXFREE_RING_PA) == NPU_RPC_OK);
    CHECK(send_wlan_set_u32(0u, WLAN_SET_TX_BUF_SPACE_HW_BASE, SIM_TXD_DRAM_B0_PA) == NPU_RPC_OK);
    CHECK(send_wlan_set_u32(2u, WLAN_SET_TX_BUF_SPACE_HW_BASE, SIM_TXD_DRAM_B2_PA) == NPU_RPC_OK);
    CHECK(send_wlan_set_u32(5u, WLAN_SET_TX_BUF_SPACE_HW_BASE, 0u) == NPU_RPC_OK);
    CHECK(send_wlan_set_u32(7u, WLAN_SET_TX_BUF_SPACE_HW_BASE, 0u) == NPU_RPC_OK);

    CHECK(send_wlan_set_u32(0u, WLAN_SET_TX_RING_PCIE_ADDR, SIM_PCIE_TX_B0) == NPU_RPC_OK);
    CHECK(send_wlan_set_u32(2u, WLAN_SET_TX_RING_PCIE_ADDR, SIM_PCIE_TX_B2) == NPU_RPC_OK);
    CHECK(send_wlan_set_u32(3u, WLAN_SET_TX_RING_PCIE_ADDR, SIM_PCIE_ACK_SN) == NPU_RPC_OK);

    /* GET_WAIT_RXDESC_BASE returns valid Main SRAM phys addresses + TXDMAD DDONE=1 */
    CHECK(send_wlan_get_u32(5u, WLAN_GET_RXDESC_BASE, &val) == NPU_RPC_OK);
    CHECK(val == (0x1E81E000u + WFO_MAIN_OFF_TX_BAND0));
    CHECK(wfo_tx_b0_ring()[0].ctrl == MT7996_TXDMAD_CTRL_DDONE);
    CHECK(send_wlan_get_u32(8u, WLAN_GET_RXDESC_BASE, &val) == NPU_RPC_OK);
    CHECK(val == (0x1E81E000u + WFO_MAIN_OFF_IND_CMD));
    CHECK(wfo_ind_cmd_ring()[0].w1 == 0xE0000000u);

    /* Register PCIe RX/RRO addresses & bulk init CPU_IDX (ifindex=15) */
    CHECK(send_wlan_set_u32(0u, WLAN_SET_PCIE_ADDR, SIM_PCIE_RRO_B0) == NPU_RPC_OK);
    CHECK(sim_mmio_r32(SIM_PCIE_RRO_B0 + 0x08u) == 31u);
    CHECK(send_wlan_set_u32(2u, WLAN_SET_PCIE_ADDR, SIM_PCIE_RRO_B2) == NPU_RPC_OK);
    CHECK(send_wlan_set_u32(5u, WLAN_SET_PCIE_ADDR, SIM_PCIE_PG_B0) == NPU_RPC_OK);
    CHECK(send_wlan_set_u32(6u, WLAN_SET_PCIE_ADDR, SIM_PCIE_PG_B1) == NPU_RPC_OK);
    CHECK(send_wlan_set_u32(7u, WLAN_SET_PCIE_ADDR, SIM_PCIE_PG_B2) == NPU_RPC_OK);
    CHECK(send_wlan_set_u32(8u, WLAN_SET_PCIE_ADDR, SIM_PCIE_IND_CMD) == NPU_RPC_OK);
    CHECK(send_wlan_set_u32(10u, WLAN_SET_PCIE_ADDR, SIM_PCIE_TXFREE) == NPU_RPC_OK);
    CHECK(send_wlan_set_u32(15u, WLAN_SET_PCIE_ADDR, 0u) == NPU_RPC_OK);
    CHECK(sim_mmio_r32(SIM_PCIE_IND_CMD + 0x08u) == 63u);
    CHECK(sim_mmio_r32(SIM_PCIE_TXFREE + 0x08u) == 15u);

    /* Setup HostADPT RX0/TX2 rings before Stage 2 start */
    sim_mmio_w32((uint32_t)AIROHA_NPU_HOSTADPT_BASE + WFO_HADPT_TX2_BASE, SIM_HADPT_TX2_PA);
    sim_mmio_w32((uint32_t)AIROHA_NPU_HOSTADPT_BASE + WFO_HADPT_TX2_CNT, 64u);
    sim_mmio_w32((uint32_t)AIROHA_NPU_HOSTADPT_BASE + WFO_HADPT_RX0_BASE, SIM_HADPT_RX0_PA);
    sim_mmio_w32((uint32_t)AIROHA_NPU_HOSTADPT_BASE + WFO_HADPT_RX0_CNT, 512u);
    for (i = 0u; i < 16u; i++) {
        struct wfo_hostadpt_rx_desc *rd = &((struct wfo_hostadpt_rx_desc *)sim_hadpt_rx0)[i];
        memset(rd, 0, sizeof(*rd));
        rd->pkt_paddr = SIM_PAGE_POOL_PA + (i * 2048u);
    }

    /* Stage 1 & Stage 2 Start: initializes FE TDMA TX/RX + CDM4 TX-Done FIFO */
    CHECK(send_wlan_inode(WLAN_INODE_START_STAGE1, 0u, 0u) == NPU_RPC_OK);
    CHECK(send_wlan_inode(WLAN_INODE_START_STAGE2, 0u, 0u) == NPU_RPC_OK);
    CHECK(sim_mmio_r32((uint32_t)AIROHA_FE_CDM4_TXDONE_EN) == 3u);
    CHECK(sim_mmio_r32((uint32_t)AIROHA_FE_CDM4_TXDONE_ROUTE) == 0x80048004u);
    CHECK((sim_mmio_r32((uint32_t)AIROHA_QDMA0_WDMA_RX_EN) & 0x80000000u) != 0u);
    CHECK((sim_mmio_r32((uint32_t)AIROHA_FE_TDMA_GLB_CFG) & 0x75u) == 0x75u);

    /* ---------------------------------------------------------------------
     * 3. Uplink Wi-Fi RX -> RRO Part1 (Hart 6) -> Part2 (Hart 5) -> TDMA TX0
     *    Test BOTH PPE-Hit (fast-free) AND PPE-Miss (FOE/CRSN -> HostADPT RX0)
     * --------------------------------------------------------------------- */
    {
        /* Prepare 2 RX buffers: buf_id=5 (42B runt -> PPE-Hit), buf_id=6 (120B -> PPE-Miss) */
        struct mt7996_msdu_pg *pg0 = &((struct mt7996_msdu_pg *)sim_ba_dram)[10];
        struct mt7996_rro_addr_elem *ae = &((struct mt7996_rro_addr_elem *)sim_addr_elem0)[(2u << 10) | 7u];
        struct mt7996_ind_cmd *ic = &wfo_ind_cmd_ring()[0];
        uint8_t *pkt6 = &sim_pkt_dram[6u * 2048u + 128u];

        for (i = 0u; i < 120u; i++)
            pkt6[i] = (uint8_t)(0x40u + i);

        memset(pg0, 0, sizeof(*pg0));
        /* MSDU 0: buf_id=5, sdl0=54 (hdr_off=5*2=10 + 2B pad -> eth_len=42B runt!), hdr_off_en=1, ls0=1 */
        pg0->msdu[0].w1 = (1u << 30) | (54u << 16) | (1u << 14) | (5u << 4);
        pg0->msdu[0].w4 = 5u;
        /* MSDU 1: buf_id=6, sdl0=120 (hdr_off=4*2=8 + 2B pad -> eth_len=110B), hdr_off_en=1, ls0=1 */
        pg0->msdu[1].w1 = (1u << 30) | (120u << 16) | (1u << 14) | (4u << 4);
        pg0->msdu[1].w4 = 6u;
        pg0->ctrl = 0x80000000u; /* last page */

        /* se_id=2, sn=7 -> sig = (7 >> 10) = 0 */
        ae->w0 = SIM_BA_PA + (10u * 128u);
        ae->w1 = 0u;

        /* ind_cmd: se_id=2, start_sn=7, ind_reason=0, ind_cnt=1, magic=0 */
        ic->w0 = 2u | (7u << 16);
        ic->w1 = 1u;

        /* Run Hart 6 (Part 1) -> Hart 5 (Part 2) */
        CHECK(mt7996_wfo_poll_hart(6u) == 1);
        CHECK(ae->w1 == 0xFF000000u); /* Signature reset */
        CHECK(sim_last_ack_sn == ((7u << 16) | 2u));
        CHECK(g_mt7996_wfo.stats.rro_msdus_fast == 2u);

        CHECK(mt7996_wfo_poll_hart(5u) == 1);
        CHECK(g_mt7996_wfo.stats.tdma_tx_enq == 2u);
        /* Verify TDMA TX0 desc 0: runt 42B padded to 60B, buf_id=5 tagged in info0 */
        CHECK(wfo_tdma_tx0_ring()[0].w1 == 60u);
        CHECK(wfo_tdma_tx0_ring()[0].info0 == (0x80000000u | (5u << 14)));
        CHECK(wfo_tdma_tx0_ring()[0].info1 == FE_TDMA_TX_INFO1_PPE);
        CHECK(wfo_tdma_tx0_ring()[0].pkt_paddr == (SIM_PKT_PA + 5u * 2048u + 128u + 12u));
        /* Verify TDMA TX0 desc 1: 110B, buf_id=6 tagged */
        CHECK(wfo_tdma_tx0_ring()[1].w1 == 110u);
        CHECK(wfo_tdma_tx0_ring()[1].info0 == (0x80000000u | (6u << 14)));

        /* Simulate FE completing desc 0 (PPE HIT) and desc 1 (PPE MISS foe=0x1234, crsn=0x1b) */
        push_sim_txdone(5u, 1, 0u, 0u);
        push_sim_txdone(6u, 0, 0x1234u, 0x1Bu);

        /* Run Hart 0 (TDMA TX-Done FIFO drainer) -> Hart 3 (HostADPT RX0) */
        CHECK(mt7996_wfo_poll_hart(0u) == 1);
        CHECK(g_mt7996_wfo.stats.tdma_tx_fast_free == 1u);
        CHECK(g_mt7996_wfo.stats.tdma_tx_ppe_miss == 1u);

        CHECK(mt7996_wfo_poll_hart(3u) == 1);
        CHECK(g_mt7996_wfo.stats.hostadpt_rx_pkts == 1u);
        CHECK(sim_gdma_calls[MT7996_GDMA_CH_RX_HOSTADPT] == 1u);
        {
            struct wfo_hostadpt_rx_desc *rd0 = &((struct wfo_hostadpt_rx_desc *)sim_hadpt_rx0)[0];
            CHECK((rd0->ctrl & 1u) == 1u);                    /* DONE */
            CHECK(((rd0->ctrl >> 29) & 1u) == 1u);            /* ppe_valid = 1 */
            CHECK(((rd0->ctrl >> 15) & 0x3FFFu) == 120u);     /* pkt_len = 120 */
            CHECK((rd0->info & 0xFFFFu) == 0x1234u);          /* foe_entry */
            CHECK(((rd0->info >> 16) & 0x1Fu) == 0x1Bu);      /* crsn */
            CHECK(memcmp(sim_page_pool, pkt6, 120u) == 0);    /* GDMA payload exact */
            CHECK(sim_mmio_r32((uint32_t)AIROHA_NPU_HOSTADPT_BASE + WFO_HADPT_RX0_DMA) == 1u);
        }
    }

    /* ---------------------------------------------------------------------
     * 4. Hart 1: 5-Ring Refill (RRO_BAND0/2 + MSDU_PG_BAND0/1/2 + wrap magic)
     * --------------------------------------------------------------------- */
    sim_mmio_w32(SIM_PCIE_RRO_B0 + 0x0Cu, 4u);
    sim_mmio_w32(SIM_PCIE_PG_B0 + 0x0Cu, 3u);
    CHECK(mt7996_wfo_poll_hart(1u) == 1);
    CHECK(g_mt7996_wfo.stats.rro_refills[0] == 4u);
    CHECK(g_mt7996_wfo.stats.rro_refills[2] == 3u);
    CHECK(wfo_rro_b0_ring()[0].ctrl == MT7996_RXDMAD_CTRL_RRO);
    CHECK((wfo_rro_b0_ring()[0].info >> 28) == 1u); /* Wraparound magic_cnt incremented at idx 0 */
    CHECK(wfo_msdu_pg_ring(0u)[0].ctrl == MT7996_RXDMAD_CTRL_MSDU_PG);

    /* ---------------------------------------------------------------------
     * 5. Downlink PPE WDMA -> TDMA RX0 -> Zero-Copy 128B HW TXD+TXP (Hart 2)
     * --------------------------------------------------------------------- */
    {
        struct fe_tdma_desc *rx0 = &wfo_tdma_rx_ring(0u)[0];
        uint32_t orig_pa = rx0->pkt_paddr;
        uint16_t expect_tok = (uint16_t)(((orig_pa & 0x3FFFFFFFu) -
                                          (SIM_TX_PKT_PA & 0x3FFFFFFFu)) >> 11);
        /* wcid=42, band=0, tid=6, bss_idx=3, am_flag=1 */
        rx0->info0 = (42u << 14) | (0u << 25) | (6u << 26);
        rx0->info2 = (3u << 24) | (1u << 31);
        rx0->w1 = FE_TDMA_DDONE_BIT | 1420u;

        CHECK(mt7996_wfo_poll_hart(2u) == 1);
        CHECK(g_mt7996_wfo.stats.tdma_rx_pkts == 1u);
        CHECK(g_mt7996_wfo.stats.tx_fast_pkts == 1u);
        /* Slot refilled with new buffer and DDONE cleared */
        CHECK(rx0->w1 == FE_TDMA_RX_BUF_LEN);
        CHECK(rx0->pkt_paddr != orig_pa);
        /* Verify 128B HW TXD+TXP bit-for-bit */
        {
            struct mt7996_hw_txd_fast *txd = &wfo_txd_fast_pool(0u)[0];
            struct mt7996_wfdma_desc *txd0 = &wfo_tx_b0_ring()[0];

            CHECK(txd->w[0] == 0x00100000u);
            CHECK(txd->w[8] == (((uint32_t)expect_tok << 16) | 0x180u | 0x4u));
            CHECK(txd->w[9] == (0x00210000u | (6u << 8) | 3u));
            CHECK(txd->w[10] == ((42u << 16) | 8u));
            CHECK(txd->w[12] == orig_pa);
            CHECK(txd->w[13] == 1420u);
            CHECK(txd->w[31] == 0x00010000u);
            CHECK(txd0->buf0 == sim_sram_to_pa(txd));
            CHECK(txd0->ctrl == MT7996_TXDMAD_CTRL_FAST);
            CHECK(sim_mmio_r32(SIM_PCIE_TX_B0 + 0x08u) == 1u);
        }

        /* -----------------------------------------------------------------
         * 6. Linux Slow-Path HostADPT TX2 -> GDMA ch0 76B -> Hart 2 TXDMAD
         * ----------------------------------------------------------------- */
        {
            struct wfo_hostadpt_tx_desc *htx = &((struct wfo_hostadpt_tx_desc *)sim_hadpt_tx2)[0];

            memset(htx, 0, sizeof(*htx));
            for (i = 0u; i < 76u; i++)
                htx->txwi[i] = (uint8_t)(0x80u + i);
            htx->pkt_paddr = SIM_SKB_TX_PA;
            htx->ctrl = 1u | (300u << 18); /* DONE=1, len=300 */

            CHECK(mt7996_wfo_poll_hart(3u) == 1);
            CHECK(g_mt7996_wfo.stats.hostadpt_tx_pkts == 1u);
            CHECK(sim_gdma_calls[MT7996_GDMA_CH_TX_SLOW] == 1u);
            CHECK(memcmp(sim_txd_dram_b0, htx->txwi, 76u) == 0);
            CHECK((htx->ctrl & 1u) == 0u);

            CHECK(mt7996_wfo_poll_hart(2u) == 1);
            CHECK(g_mt7996_wfo.stats.tx_slow_pkts == 1u);
            CHECK(wfo_tx_b0_ring()[1].buf0 == SIM_TXD_DRAM_B0_PA);
            CHECK(wfo_tx_b0_ring()[1].buf1 == SIM_SKB_TX_PA);
            CHECK(wfo_tx_b0_ring()[1].ctrl == (MT7996_TXDMAD_CTRL_SLOW_BASE | 300u));
            CHECK(sim_mmio_r32(SIM_PCIE_TX_B0 + 0x08u) == 2u);
        }

        /* -----------------------------------------------------------------
         * 7. Hart 4 TXFREE v3: 2x15-bit unpack, skip INFO words, host forward
         * ----------------------------------------------------------------- */
        {
            struct mt7996_wfdma_desc *tf_d = &((struct mt7996_wfdma_desc *)sim_txfree_ring)[0];
            uint32_t tf_buf_pa = tf_d->buf0;
            uint32_t *tf_pkt = (uint32_t *)sim_dram_ptr(tf_buf_pa);

            /* pkt_type=6, msdu_cnt=3, byte_cnt=28 (12B hdr + 4 words) */
            tf_pkt[0] = (6u << 27) | (3u << 16) | 28u;
            tf_pkt[1] = 0u;
            tf_pkt[2] = 0u;
            tf_pkt[3] = 0x80001234u; /* bit31=1 INFO header -> MUST skip */
            tf_pkt[4] = 0x40005678u; /* bit30=1 PAIR header -> MUST skip */
            /* 2 tokens: expect_tok (NPU-owned < 16384) + 17000 (host-owned >= 16384) */
            tf_pkt[5] = ((uint32_t)expect_tok & 0x7FFFu) | ((17000u & 0x7FFFu) << 15);
            /* 1 NPU token (77) + 0x7fff sentinel */
            tf_pkt[6] = (77u & 0x7FFFu) | (0x7FFFu << 15);
            tf_d->ctrl = MT7996_TXDMAD_CTRL_DDONE | (28u << 16);

            CHECK(mt7996_wfo_poll_hart(4u) == 1);
            CHECK(g_mt7996_wfo.stats.txfree_events == 1u);
            /* Exactly 2 NPU tokens recycled (expect_tok and 77); 17000 left for Linux! */
            CHECK(g_mt7996_wfo.stats.txfree_tokens == 2u);
            CHECK(tf_d->ctrl == MT7996_RXDMAD_CTRL_RRO); /* Refilled */
            /* Event forwarded to HostADPT RX0 for Linux host-token cleanup */
            CHECK(mt7996_wfo_poll_hart(3u) == 1);
            CHECK(g_mt7996_wfo.stats.hostadpt_rx_pkts == 2u);
        }
    }

    /* ---------------------------------------------------------------------
     * 8. Safe Stop & Pool Reset Handshake (mt7996_npu_hw_stop)
     * --------------------------------------------------------------------- */
    CHECK(send_wlan_inode(WLAN_INODE_STOP_REQUEST, 0u, 0u) == NPU_RPC_OK);
    for (i = 1u; i <= 6u; i++)
        mt7996_wfo_poll_hart(i);
    CHECK(send_wlan_get_u32(3u, WLAN_GET_NPU_INFO, &val) == NPU_RPC_OK);
    CHECK(val == 0u); /* All worker harts reported idle */
    CHECK(send_wlan_inode(WLAN_INODE_RESET_POOLS, 0u, 0u) == NPU_RPC_OK);

    printf("test_mt7996_wfo_sim: %d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
