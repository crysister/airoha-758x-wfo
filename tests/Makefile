# SPDX-License-Identifier: GPL-2.0-only OR MIT
CC ?= gcc
SOC_SPECS_INC ?= ../../airoha-packages/airoha-soc-specs/include
NPU_FW_INC ?= ../../airoha-packages/airoha-npu-firmware/include
CFLAGS := -std=c11 -Wall -Wextra -Werror -O2 -I../include -I../firmware
SIM_CFLAGS := $(CFLAGS) -DWFO_MT7996_HOST_TEST -I$(SOC_SPECS_INC) -I$(NPU_FW_INC)
MT7996_SRC := ../firmware/backend_mt7996_pool.c \
              ../firmware/backend_mt7996_tdma.c \
              ../firmware/backend_mt7996_hostadpt.c \
              ../firmware/backend_mt7996_rro.c \
              ../firmware/backend_mt7996_tx.c \
              ../firmware/backend_mt7996_ctrl.c

HAS_NPU_HEADERS := $(wildcard $(NPU_FW_INC)/npu_shared.h)

ifeq ($(HAS_NPU_HEADERS),)
ALL_TARGETS := test_wfo_stub
else
ALL_TARGETS := test_wfo_stub test_mt7996_wfo_sim
endif

all: $(ALL_TARGETS)

test_wfo_stub: test_wfo_stub.c ../firmware/algo_wfo.c ../include/airoha_wfo_backend.h ../include/wfo_protocol.h ../include/wfo_layout.h ../firmware/algo_wfo.h
	$(CC) $(CFLAGS) test_wfo_stub.c ../firmware/algo_wfo.c -o $@

test_mt7996_wfo_sim: test_mt7996_wfo_sim.c $(MT7996_SRC) ../include/mt7996_wfo_hw.h
	$(CC) $(SIM_CFLAGS) test_mt7996_wfo_sim.c $(MT7996_SRC) -o $@

run: $(ALL_TARGETS)
	./test_wfo_stub
ifneq ($(HAS_NPU_HEADERS),)
	./test_mt7996_wfo_sim
else
	@echo "[SKIP] test_mt7996_wfo_sim: sibling airoha-packages headers not present (override NPU_FW_INC/SOC_SPECS_INC)"
endif

clean:
	rm -f test_wfo_stub test_mt7996_wfo_sim

.PHONY: all run clean
