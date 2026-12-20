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

static int mock_eagle_init_called;
static uint32_t mock_eagle_last_ring;

static int mock_eagle_init(uint32_t hart_id, uint32_t wifi_profile)
{
    (void)hart_id;
    if (wifi_profile != 1u)
        return -1;
    mock_eagle_init_called++;
    return 0;
}

static int mock_eagle_ring_cfg(uint32_t ring_id, uint32_t action,
                               const uint32_t args[4])
{
    (void)action;
    (void)args;
    if (ring_id < WFO_RING_SILICON_EAGLE_RXDMAD ||
        ring_id > WFO_RING_SILICON_EAGLE_MSDU_PAGE)
        return -1;
    mock_eagle_last_ring = ring_id;
    return 0;
}

static const struct npu_wfo_backend_ops mock_eagle_ops = {
    .name = "mock-eagle",
    .abi_version = NPU_WFO_BACKEND_ABI_VERSION,
    .family = WFO_BACKEND_EAGLE,
    .caps = WFO_CAP_EAGLE_RRO | WFO_CAP_EAGLE_MSDU_PAGE | WFO_CAP_EAGLE_IND_CMD,
    .init = mock_eagle_init,
    .ring_cfg = mock_eagle_ring_cfg,
};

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
    CHECK(sizeof(struct npu_wfo_ctrl) == 232u);
    CHECK(sizeof(struct wfo_cmd_rsp) == 48u);
    CHECK(sizeof(struct wfo_ba_session_op) == 24u);
    CHECK(sizeof(struct wfo_ba_session_entry) == 24u);
    CHECK(sizeof(struct wfo_ba_table) == 32u + (WFO_BA_MAX_SESSIONS * 24u));

    /* 2. Backend vtable stub contract (Kite / MT7996 vs Eagle / MT7992) */
    CHECK(mock_kite_ops.abi_version == NPU_WFO_BACKEND_ABI_VERSION);
    CHECK(mock_kite_ops.init(0u, 2u) == 0);
    CHECK(mock_kite_init_called == 1);
    CHECK(mock_kite_ops.init(0u, 1u) != 0);
    CHECK(mock_kite_ops.ring_cfg(WFO_RING_SILICON_KITE_TDMA, WFO_RING_ACTION_ENABLE, args) == 0);
    CHECK(mock_kite_last_ring == WFO_RING_SILICON_KITE_TDMA);
    CHECK(mock_kite_ops.ring_cfg(WFO_RING_SILICON_EAGLE_RX0, WFO_RING_ACTION_ENABLE, args) != 0);

    CHECK(mock_eagle_ops.abi_version == NPU_WFO_BACKEND_ABI_VERSION);
    CHECK(mock_eagle_ops.init(0u, 1u) == 0);
    CHECK(mock_eagle_init_called == 1);
    CHECK(mock_eagle_ops.init(0u, 2u) != 0);
    CHECK(mock_eagle_ops.ring_cfg(WFO_RING_SILICON_EAGLE_MSDU_PAGE, WFO_RING_ACTION_ENABLE, args) == 0);
    CHECK(mock_eagle_last_ring == WFO_RING_SILICON_EAGLE_MSDU_PAGE);
    CHECK(mock_eagle_ops.ring_cfg(WFO_RING_SILICON_KITE_BA, WFO_RING_ACTION_ENABLE, args) != 0);
    CHECK((mock_eagle_ops.caps & mock_kite_ops.caps) == 0u);

    /* 3. WDS AP_VLAN software-bridge fallback policy check */
    CHECK(npu_wfo_iftype_check(WFO_IFTYPE_UNSPECIFIED, 0u) == WFO_ERR_OK);
    CHECK(npu_wfo_iftype_check(3u /* AP */, 0u) == WFO_ERR_OK);
    CHECK(npu_wfo_iftype_check(WFO_IFTYPE_AP_VLAN, 0u) == WFO_ERR_AP_VLAN);
    CHECK(npu_wfo_iftype_check(WFO_IFTYPE_UNSPECIFIED, WFO_STA_F_AP_VLAN) == WFO_ERR_AP_VLAN);

    /* 4. Bounded BA / RRO session state machine */
    {
        struct wfo_ba_table tbl;
        struct wfo_ba_session_op op;
        struct wfo_ba_session_entry entry;
        uint32_t i;

        npu_wfo_ba_init(&tbl);
        CHECK(tbl.active == 0u);

        memset(&op, 0, sizeof(op));
        op.wcid = 10u;
        op.tid = 5u;
        op.ssn = 4090u;
        op.win_size = 64u;
        op.mode = WFO_BA_MODE_BA_REORDER;
        op.flags = WFO_BA_F_AMSDU;
        CHECK(npu_wfo_ba_add(&tbl, &op) == WFO_ERR_OK);
        CHECK(tbl.active == 1u);
        CHECK(tbl.add_ok == 1u);

        /* Duplicate (wcid, tid) rejected */
        CHECK(npu_wfo_ba_add(&tbl, &op) == WFO_ERR_EXIST);
        CHECK(tbl.dup_rejects == 1u);

        /* Invalid parameter bounds */
        op.wcid = WFO_BA_MAX_WCID + 1u;
        CHECK(npu_wfo_ba_add(&tbl, &op) == WFO_ERR_EINVAL);
        op.wcid = 10u;
        op.tid = WFO_BA_MAX_TID + 1u;
        CHECK(npu_wfo_ba_add(&tbl, &op) == WFO_ERR_EINVAL);
        op.tid = 6u;
        op.ssn = WFO_BA_SEQ_MOD;
        CHECK(npu_wfo_ba_add(&tbl, &op) == WFO_ERR_EINVAL);
        op.ssn = 0u;
        op.win_size = 48u; /* not power-of-two */
        CHECK(npu_wfo_ba_add(&tbl, &op) == WFO_ERR_EINVAL);
        op.win_size = WFO_BA_MAX_WIN_SIZE * 2u;
        CHECK(npu_wfo_ba_add(&tbl, &op) == WFO_ERR_EINVAL);
        op.win_size = 64u;
        op.mode = 9u;
        CHECK(npu_wfo_ba_add(&tbl, &op) == WFO_ERR_EINVAL);

        /* RX sequence tracking (wraparound inside window + out-of-window) */
        CHECK(npu_wfo_ba_record_rx(&tbl, 10u, 5u, 4095u) == WFO_ERR_OK);
        CHECK(npu_wfo_ba_record_rx(&tbl, 10u, 5u, 10u) == WFO_ERR_OK);
        CHECK(npu_wfo_ba_record_rx(&tbl, 10u, 5u, 500u) == WFO_ERR_OK);
        CHECK(npu_wfo_ba_lookup(&tbl, 10u, 5u, &entry) == WFO_ERR_OK);
        CHECK(entry.rx_frames == 3u);
        CHECK(entry.rx_oob == 1u);
        CHECK(entry.last_seq == 500u);

        /* Delete & missing delete */
        CHECK(npu_wfo_ba_del(&tbl, 10u, 5u) == WFO_ERR_OK);
        CHECK(npu_wfo_ba_del(&tbl, 10u, 5u) == WFO_ERR_ENOENT);
        CHECK(tbl.active == 0u);
        CHECK(tbl.del_ok == 1u);

        /* Fill to max (64) and verify overflow rejection */
        for (i = 0u; i < WFO_BA_MAX_SESSIONS; i++) {
            op.wcid = i / 4u;
            op.tid = i % 4u;
            op.ssn = i;
            op.win_size = 32u;
            op.mode = (i & 1u) ? WFO_BA_MODE_RRO : WFO_BA_MODE_BA_REORDER;
            op.flags = (i & 1u) ? WFO_BA_F_RRO_OFFLOAD : 0u;
            CHECK(npu_wfo_ba_add(&tbl, &op) == WFO_ERR_OK);
        }
        CHECK(tbl.active == WFO_BA_MAX_SESSIONS);
        op.wcid = 500u;
        op.tid = 0u;
        CHECK(npu_wfo_ba_add(&tbl, &op) == WFO_ERR_FULL);
        CHECK(tbl.full_rejects == 1u);

        /* Per-WCID flush frees exactly 4 sessions */
        CHECK(npu_wfo_ba_flush(&tbl, 2u) == 4u);
        CHECK(tbl.active == WFO_BA_MAX_SESSIONS - 4u);

        /* Flush-all clears remainder */
        CHECK(npu_wfo_ba_flush(&tbl, WFO_BA_FLUSH_ALL) == WFO_BA_MAX_SESSIONS - 4u);
        CHECK(tbl.active == 0u);
        CHECK(tbl.flush_count == 2u);
    }

    /* 5. Per-station queue-limit + CoDel decision algorithm */
    memset(&site, 0, sizeof(site));
    site.valid = 1u;
    site.flags = WFO_SITE_F_VALID | WFO_SITE_F_LIMIT_EN;
    site.limit_frames = 4u;
    site.sent = 4u;
    site.done = 0u;
    CHECK(npu_wfo_site_decide(&site, 1500u, 1000u) == WFO_DECIDE_DROP_LIMIT);

    site.done = 2u;
    CHECK(npu_wfo_site_decide(&site, 1500u, 2000u) == WFO_DECIDE_PASS);

    /* 6. Control block validation */
    memset(&ctrl, 0, sizeof(ctrl));
    ctrl.magic = WFO_CTRL_MAGIC;
    ctrl.version = WFO_PROTO_VERSION;
    ctrl.supported_rings = WFO_CAP_GENERIC_TX | WFO_CAP_GENERIC_RX | mock_kite_ops.caps;
    CHECK(ctrl.magic == WFO_CTRL_MAGIC && ctrl.version == WFO_PROTO_VERSION);

    printf("test_wfo_stub: %d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
