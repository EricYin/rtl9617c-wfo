# SPDX-License-Identifier: GPL-2.0-only
# Source-built bare-metal MIPS32 (Taroko) WFO firmware for RTL9617C PE0/PE1.

LLVM_VER := $(shell for v in 18 19 20 21 17; do \
	if command -v clang-$$v >/dev/null 2>&1 && \
	   command -v ld.lld-$$v >/dev/null 2>&1 && \
	   command -v llvm-objcopy-$$v >/dev/null 2>&1; then \
		echo -$$v; break; \
	fi; done)

CLANG        ?= $(shell command -v clang$(LLVM_VER) 2>/dev/null || command -v clang 2>/dev/null)
LLD          ?= $(shell command -v ld.lld$(LLVM_VER) 2>/dev/null || command -v ld.lld 2>/dev/null)
LLVM_OBJCOPY ?= $(shell command -v llvm-objcopy$(LLVM_VER) 2>/dev/null || command -v llvm-objcopy 2>/dev/null)
PYTHON3      ?= python3

ifeq ($(CLANG),)
$(error clang is required to compile RTL9617C PE firmware)
endif
ifeq ($(LLD),)
$(error ld.lld is required to link RTL9617C PE firmware)
endif
ifeq ($(LLVM_OBJCOPY),)
$(error llvm-objcopy is required to build RTL9617C PE firmware)
endif

PE_INC := ../include/linux/rtl9617c/pe
SHARED_INC := ../include
KERN_LAYOUT := $(if $(LINUX_DIR),$(wildcard $(LINUX_DIR)/include/linux/rtl9617c-qm-layout.h))
QM_LAYOUT := $(or $(KERN_LAYOUT),$(SHARED_INC)/linux/rtl9617c-qm-layout.h)
KERN_INC_OPT := $(if $(KERN_LAYOUT),-I$(LINUX_DIR)/include,)

CFLAGS := --target=mipsel-none-elf -march=mips32 -msoft-float \
          -mno-abicalls -fno-pic -G0 -mno-check-zero-division \
          -ffreestanding -fno-builtin -fno-stack-protector \
          -fomit-frame-pointer -ffunction-sections -fno-unroll-loops \
          -O2 -DPE_UPLINK \
          -I$(PE_INC) $(KERN_INC_OPT) -idirafter $(SHARED_INC) \
          -Wall -Wextra -Werror

ASFLAGS := --target=mipsel-none-elf -march=mips32 -msoft-float \
           -mno-abicalls -fno-pic -G0

# The two cores have independent 32 KiB windows. Specialize the service
# loop so clang can omit the other core's datapath from each image.
IMAGES := pe-radio-rx pe-radio-tx
.DELETE_ON_ERROR:

all: $(addsuffix .bin,$(IMAGES))

pe-entry.o: rtl9617c-radio-wd-entry.S Makefile
	$(CLANG) $(ASFLAGS) -c $< -o $@

pe-radio-rx.o: override PE_TX_CORE := 0
pe-radio-tx.o: override PE_TX_CORE := 1
$(addsuffix .o,$(IMAGES)): rtl9617c-radio-wd.c rtl9617c-radio-downlink.h rtl9617c-radio-uplink.h \
         $(PE_INC)/rx-geometry.h $(PE_INC)/rx-reorder.h $(PE_INC)/physts.h $(PE_INC)/tx-ownership.h \
         $(PE_INC)/traffic-flow.h $(PE_INC)/amsdu-queue.h $(PE_INC)/qos.h \
         $(PE_INC)/multicast.h $(PE_INC)/mib.h $(PE_INC)/a4-db.h $(PE_INC)/pelog.h $(QM_LAYOUT) Makefile
	$(CLANG) $(CFLAGS) -DPE_TX_CORE=$(PE_TX_CORE) -c $< -o $@

$(addsuffix .elf,$(IMAGES)): %.elf: pe-entry.o %.o rtl9617c-radio-wd.ld
	$(LLD) -m elf32ltsmip -T rtl9617c-radio-wd.ld pe-entry.o $*.o -o $@

$(addsuffix .bin,$(IMAGES)): %.bin: %.elf check_pe_isa.py
	$(PYTHON3) check_pe_isa.py $<
	$(LLVM_OBJCOPY) -O binary $< $@
	@sz=$$(stat -c%s $@); echo "Built $@ ($$sz bytes, max 32768 IMEM)"; \
		test "$$sz" -gt 0 -a "$$sz" -le 32768 -a $$((sz % 4)) -eq 0

clean:
	rm -f pe-entry.o pe-wd.o pe-radio.elf pe-radio.bin $(foreach ext,o elf bin,$(addsuffix .$(ext),$(IMAGES)))

.PHONY: all clean
