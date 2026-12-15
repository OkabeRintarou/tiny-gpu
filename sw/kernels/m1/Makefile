# M1 freestanding RV32IM_Zicsr device kernels Makefile

CLANG   ?= clang
LLD     ?= ld.lld-18
READELF ?= llvm-readelf-18

BUILD_DIR ?= ../../../build/kernels_m1
LINK_LD   ?= ../../smoke/link.ld

CFLAGS := \
    --target=riscv32-unknown-elf \
    -march=rv32im_zicsr \
    -mabi=ilp32 \
    -ffreestanding \
    -fno-pic \
    -msmall-data-limit=0 \
    -mno-relax \
    -ffp-contract=off \
    -fno-math-errno \
    -O2 \
    -I../../include \
    -Wall -Wextra -Werror

LDFLAGS := -T $(LINK_LD) -nostdlib -m elf32lriscv

KERNELS := vector_add divergent_branch_shfl shared_reduction global_atomics
ELFS    := $(addprefix $(BUILD_DIR)/,$(addsuffix .elf,$(KERNELS)))

.PHONY: all clean check

all: $(ELFS)

$(BUILD_DIR):
	mkdir -p $(BUILD_DIR)

$(BUILD_DIR)/crt0.o: crt0.S | $(BUILD_DIR)
	$(CLANG) $(CFLAGS) -c $< -o $@

$(BUILD_DIR)/%.o: %.c ../../include/tinygpu_device.h | $(BUILD_DIR)
	$(CLANG) $(CFLAGS) -c $< -o $@

$(BUILD_DIR)/%.elf: $(BUILD_DIR)/crt0.o $(BUILD_DIR)/%.o $(LINK_LD)
	$(LLD) $(LDFLAGS) -e $*_kernel $(BUILD_DIR)/crt0.o $(BUILD_DIR)/$*.o -o $@

check: all
	@set -e; \
	for elf in $(ELFS); do \
	  if $(READELF) -s "$$elf" | awk '$$7 == "UND" && $$8 != "" { found=1; print } END { exit !found }'; then \
	    echo "FAIL: undefined symbol in $$elf"; \
	    exit 1; \
	  fi; \
	done; \
	echo "[sw/kernels/m1] PASS ($(words $(ELFS)) freestanding RV32IM_Zicsr ELFs)"

clean:
	rm -rf $(BUILD_DIR)
