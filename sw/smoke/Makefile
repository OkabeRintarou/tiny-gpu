# Freestanding RV32IMF + Zicsr + SIMT custom-word smoke test Makefile

CLANG   ?= clang
LLD     ?= ld.lld-18
OBJDUMP ?= llvm-objdump-18
READELF ?= llvm-readelf-18

BUILD_DIR ?= ../../build/sw_smoke

COMMON_FLAGS := \
    --target=riscv32-unknown-elf \
    -march=rv32imf_zicsr \
    -mabi=ilp32f \
    -ffreestanding \
    -fno-pic \
    -msmall-data-limit=0 \
    -mno-relax \
    -ffp-contract=off \
    -fno-math-errno \
    -Wall -Wextra -Werror

LDFLAGS := -T link.ld -nostdlib -m elf32lriscv -e smoke_kernel

.PHONY: all clean check

all: $(BUILD_DIR)/smoke_O0.elf $(BUILD_DIR)/smoke_O2.elf

$(BUILD_DIR):
	mkdir -p $(BUILD_DIR)

$(BUILD_DIR)/smoke_O0.o: smoke.c | $(BUILD_DIR)
	$(CLANG) $(COMMON_FLAGS) -O0 -c $< -o $@

$(BUILD_DIR)/smoke_O2.o: smoke.c | $(BUILD_DIR)
	$(CLANG) $(COMMON_FLAGS) -O2 -c $< -o $@

$(BUILD_DIR)/smoke_asm.o: smoke.S | $(BUILD_DIR)
	$(CLANG) $(COMMON_FLAGS) -c $< -o $@

$(BUILD_DIR)/smoke_O0.elf: $(BUILD_DIR)/smoke_asm.o $(BUILD_DIR)/smoke_O0.o link.ld
	$(LLD) $(LDFLAGS) $(BUILD_DIR)/smoke_asm.o $(BUILD_DIR)/smoke_O0.o -o $@

$(BUILD_DIR)/smoke_O2.elf: $(BUILD_DIR)/smoke_asm.o $(BUILD_DIR)/smoke_O2.o link.ld
	$(LLD) $(LDFLAGS) $(BUILD_DIR)/smoke_asm.o $(BUILD_DIR)/smoke_O2.o -o $@

check: all
	@set -e; \
	for opt in O0 O2; do \
	  elf="$(BUILD_DIR)/smoke_$$opt.elf"; \
	  dis="$(BUILD_DIR)/smoke_$$opt.dis"; \
	  $(OBJDUMP) --mattr=+m,+f,+zicsr -d -M no-aliases --no-show-raw-insn "$$elf" > "$$dis"; \
	  $(OBJDUMP) --mattr=+m,+f,+zicsr -d -M no-aliases "$$elf" > "$(BUILD_DIR)/smoke_$$opt.raw.dis"; \
	  echo "[sw/smoke] Checking $$elf"; \
	  grep -qE "80000000:[[:space:]]+0b 00 00 00" "$(BUILD_DIR)/smoke_$$opt.raw.dis" || (echo "FAIL: missing exit stub 0x0000000b at 0x80000000"; exit 1); \
	  grep -qE "0b d5 c5 00" "$(BUILD_DIR)/smoke_$$opt.raw.dis" || (echo "FAIL: missing tg.shfl example encoding 0x00c5d50b"; exit 1); \
	  grep -qE "0b 30 00 00" "$(BUILD_DIR)/smoke_$$opt.raw.dis" || (echo "FAIL: missing tg.bar encoding 0x0000300b"; exit 1); \
	  grep -qE "0b 20 00 00" "$(BUILD_DIR)/smoke_$$opt.raw.dis" || (echo "FAIL: missing tg.join encoding 0x0000200b"; exit 1); \
	  grep -qE "2b 85 c5 00" "$(BUILD_DIR)/smoke_$$opt.raw.dis" || (echo "FAIL: missing tg.pack custom-1 encoding 0x00c5852b"; exit 1); \
	  grep -qE "2b 90 c5 00" "$(BUILD_DIR)/smoke_$$opt.raw.dis" || (echo "FAIL: missing tg.bfma custom-1 encoding 0x00c5902b"; exit 1); \
	  grep -qE "2b 04 82 02" "$(BUILD_DIR)/smoke_$$opt.raw.dis" || (echo "FAIL: missing tg.mma8 custom-1 encoding 0x0282042b"; exit 1); \
	  grep -qE "\bfmadd\.s\b" "$$dis" || (echo "FAIL: missing inline fmadd.s in $$elf"; exit 1); \
	  grep -qE "\bfsqrt\.s\b" "$$dis" || (echo "FAIL: missing inline fsqrt.s in $$elf"; exit 1); \
	  if $(READELF) -s "$$elf" | awk '$$7 == "UND" && $$8 != "" { found=1; print } END { exit !found }'; then \
	    echo "FAIL: undefined symbol found in freestanding ELF $$elf"; \
	    exit 1; \
	  fi; \
	done; \
	echo "[sw/smoke] PASS (O0 and O2 freestanding RV32IMF+SIMT checks)"

clean:
	rm -rf $(BUILD_DIR)
