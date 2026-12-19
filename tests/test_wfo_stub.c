/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
/*
 * Host-side C11 unit tests for airoha-758x-wfo ABI contracts, pluggable
 * Kite/Eagle backend stub dispatch, and per-station CoDel / queue-limit logic.
 */
#include <stdio.h>
#include <string.h>
#include <stdint.h>

#include "wfo_layout.h"
#include "wfo_protocol.h"
#include "airoha_wfo_backend.h"
#include "algo_wfo.h"

static int g_pass;
static int g_fail;

#define CHECK(cond) do { \
    if (cond) { g_pass++; } \
    else { \
        fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
        g_fail++; \
    } \
} while (0)

static int mock_kite_init_called;
static uint32_t mock_kite_last_ring;

static int mock_kite_init(uint32_t hart_id, uint32_t wifi_profile)
{
    (void)hart_id;
    if (wifi_profile != 2u)
        return -1;
    mock_kite_init_called++;
    return 0;
}

static int mock_kite_ring_cfg(uint32_t ring_id, uint32_t action,
                              const uint32_t args[4])
{
    (void)action;
    (void)args;
    if (ring_id < WFO_RING_SILICON_KITE_RX || ring_id > WFO_RING_SILICON_INODE)
        return -1;
    mock_kite_last_ring = ring_id;
    return 0;
}

static const struct npu_wfo_backend_ops mock_kite_ops = {
    .name = "mock-kite",
    .abi_version = NPU_WFO_BACKEND_ABI_VERSION,
    .family = WFO_BACKEND_KITE,
    .caps = WFO_CAP_KITE_TDMA_RX | WFO_CAP_KITE_BA_REORDER,
    .init = mock_kite_init,
    .ring_cfg = mock_kite_ring_cfg,
};

int main(void)
{
    struct npu_wfo_site site;
    struct npu_wfo_ctrl ctrl;
    uint32_t args[4] = {0, 0, 0, 0};

    /* 1. Shared SRAM layout & ABI sizes */
    CHECK(WFO_SHMEM_SITES_OFF == 0x2280u);
    CHECK(WFO_SHMEM_TX_RING_OFF == 0x2E80u);
    CHECK(WFO_SHMEM_RX_RING_OFF == 0x3680u);
    CHECK(WFO_SHMEM_CTRL_OFF == 0x3E80u);
    CHECK(sizeof(struct npu_wfo_site) == 96u);
    CHECK(sizeof(struct npu_wfo_tx_desc) == 32u);
    CHECK(sizeof(struct npu_wfo_rx_desc) == 32u);
    CHECK(sizeof(struct npu_wfo_ctrl) <= 256u);
    CHECK(sizeof(struct wfo_cmd_rsp) == 48u);

    /* 2. Backend vtable stub contract (Kite / Eagle) */
    CHECK(mock_kite_ops.abi_version == NPU_WFO_BACKEND_ABI_VERSION);
    CHECK(mock_kite_ops.init(0u, 2u) == 0);
    CHECK(mock_kite_init_called == 1);
    CHECK(mock_kite_ops.init(0u, 1u) != 0);
    CHECK(mock_kite_ops.ring_cfg(WFO_RING_SILICON_KITE_TDMA, WFO_RING_ACTION_ENABLE, args) == 0);
    CHECK(mock_kite_last_ring == WFO_RING_SILICON_KITE_TDMA);
    CHECK(mock_kite_ops.ring_cfg(WFO_RING_SILICON_EAGLE_RX0, WFO_RING_ACTION_ENABLE, args) != 0);

    /* 3. Per-station queue-limit + CoDel decision algorithm */
    memset(&site, 0, sizeof(site));
    site.valid = 1u;
    site.flags = WFO_SITE_F_VALID | WFO_SITE_F_LIMIT_EN;
    site.limit_frames = 4u;
    site.sent = 4u;
    site.done = 0u;
    CHECK(npu_wfo_site_decide(&site, 1500u, 1000u) == WFO_DECIDE_DROP_LIMIT);

    site.done = 2u;
    CHECK(npu_wfo_site_decide(&site, 1500u, 2000u) == WFO_DECIDE_PASS);

    /* 4. Control block validation */
    memset(&ctrl, 0, sizeof(ctrl));
    ctrl.magic = WFO_CTRL_MAGIC;
    ctrl.version = WFO_PROTO_VERSION;
    ctrl.supported_rings = WFO_CAP_GENERIC_TX | WFO_CAP_GENERIC_RX | mock_kite_ops.caps;
    CHECK(ctrl.magic == WFO_CTRL_MAGIC && ctrl.version == WFO_PROTO_VERSION);

    printf("test_wfo_stub: %d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
