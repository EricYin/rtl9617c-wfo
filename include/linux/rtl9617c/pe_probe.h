/* SPDX-License-Identifier: GPL-2.0-only */
/* Native physical PE ownership and independently allocated radio contexts. */
#ifndef RTL9617C_PE_PROBE_H
#define RTL9617C_PE_PROBE_H

#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/sizes.h>
#include <linux/unaligned.h>
#include <linux/rtl9617c/pe/pelog.h>

#define PE_PROBE_BYTES		SZ_128K
#define PE_PROBE_TX_BYTES	SZ_512K
#define PE_PROBE_MAILBOX	0x2000
#define PE_PROBE_MAGIC		0x50455744U
#define PE_PROBE_DEBUG_CMD_WORD	155U
#define PE_PROBE_DEBUG_HANG	0xDEAD0001U
#define PE_PROBE_DEBUG_FAULT	0xDEAD0002U
#define PE_PROBE_DEBUG_PARK	0x5041524BU
#define PE_PROBE_DEBUG_PARKED	0x50415241U

struct pe_probe_core_stats {
	bool configured;
	bool running;
	bool fault;
	u32 cp0_prid;
	u32 heartbeat;
	u32 uptime_ms;
	u32 window_cycles;
	u32 busy_cycles;
	u32 util_permille;
	u32 exc_cause;
	u32 exc_epc;
	u32 exc_badvaddr;
	u32 exc_status;
};

struct pe_probe_wdt_info {
	const char *state;
	u32 recoveries;
	u32 failures;
	u32 hangs;
	u32 faults;
	const char *last_reason;
	u32 last_ms;
};

struct pe_probe_wdt_ops {
	void (*get_info)(struct pe_probe_wdt_info *out);
	void (*request_recover)(unsigned int core, const char *reason);
};

struct pe_probe {
	struct platform_device *device;
	struct regmap *glb;
	void __iomem *reset, *atu, *ram, *debug;
	void *memory;
	dma_addr_t dma;
	u32 reset_saved, ram_saved, staging[8], entries[6][7], reset_mask;
	/* Optional physical PCIe BAR2 addresses, indexed by radio slot.
	 * PE0 and PE1 are shared by both radios, so an engine must keep both
	 * mappings instead of only the most recently registered slot. */
	u32 bar2_phys[2];
	bool configured, staging_saved, attached, fault_reported, stats_file, recover_file;
	unsigned int slot, core;
};

int pe_probe_alloc(struct pe_probe *pe, unsigned int slot, unsigned int core);
int pe_probe_set_bar(struct pe_probe *pe, u32 bar2_phys);
int pe_probe_prepare(struct pe_probe *pe);
int pe_probe_start(struct pe_probe *pe);
int pe_probe_stop(struct pe_probe *pe);
int pe_probe_stop_timeout(struct pe_probe *pe, unsigned int timeout_us);
bool pe_probe_quiesce_for_free(struct pe_probe *pe);
void pe_probe_free(struct pe_probe *pe);
void pe_probe_halt_all(void);
void pe_probe_force_halt_all(void);
void pe_probe_force_detach_slot(struct pe_probe *pe);
void *pe_probe_engine_memory(struct pe_probe *pe);
void pe_probe_fault_notify(u32 address);
unsigned int pe_probe_report_faults(void);
int pe_probe_get_core_stats(unsigned int core, struct pe_probe_core_stats *out);
int pe_probe_inject_debug(unsigned int core, u32 cmd);
void pe_probe_uevent(unsigned int core, char *envp[]);
void pe_probe_set_wdt_ops(const struct pe_probe_wdt_ops *ops);
int pe_probe_read_pelog(unsigned int core, struct rtl_pe_log_hdr *hdr_out,
			struct rtl_pe_log_entry *entries_out,
			unsigned int max_entries, unsigned int *count_out);
u32 pe_probe_get_pelog_mask(void);
void pe_probe_set_pelog_mask(u32 mask);

#endif
