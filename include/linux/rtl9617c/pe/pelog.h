/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef RTL_AX_PE_PELOG_H
#define RTL_AX_PE_PELOG_H

/* Bare-metal shared-memory ring log inside pe_engine->memory (PE_PROBE_BYTES
 * = 128 KiB). Layout of pe_engine->memory:
 *   0x00000..0x07fff (32 KiB): IMEM firmware + 0x2000..0x23ff control mailbox
 *   0x0e000..0x0ffff (8 KiB):  CP3 DMEM private stack (0x8fc0fff0) - UNTOUCHED
 *   0x10000..0x1ffff (64 KiB): FREE DDR; pelog uses 0x10000..0x1403f (16 KiB + 64 B)
 */
#define RTL_PE_LOG_OFFSET		0x10000U
#define RTL_PE_LOG_RING_OFFSET		0x10040U
#define RTL_PE_LOG_MAGIC		0x50454C47U /* "PELG" */
#define RTL_PE_LOG_ENTRIES		1024U
#define RTL_PE_LOG_MASK			(RTL_PE_LOG_ENTRIES - 1U)

enum rtl_pe_log_ev {
	RTL_PE_LOG_EV_BOOT		= 0,
	RTL_PE_LOG_EV_PS_GRANT		= 1,
	RTL_PE_LOG_EV_PS_EOSP		= 2,
	RTL_PE_LOG_EV_SWQ_DROP		= 3,
	RTL_PE_LOG_EV_BAR_ADV		= 4,
	RTL_PE_LOG_EV_REORDER_TMO	= 5,
	RTL_PE_LOG_EV_BARRIER		= 6,
	RTL_PE_LOG_EV_PARK		= 7,
};

#define RTL_PE_LOG_DEFAULT_MASK \
	((1U << RTL_PE_LOG_EV_BOOT) | \
	 (1U << RTL_PE_LOG_EV_SWQ_DROP) | \
	 (1U << RTL_PE_LOG_EV_BAR_ADV) | \
	 (1U << RTL_PE_LOG_EV_REORDER_TMO) | \
	 (1U << RTL_PE_LOG_EV_PARK))

/* meta layout: [31:24]=ev, [23:20]=slot/core, [19:16]=sub/tid, [15:0]=aux/macid */
#define RTL_PE_LOG_META(ev, slot, sub, aux) \
	((((unsigned int)(ev) & 0xffU) << 24) | \
	 (((unsigned int)(slot) & 0xfU) << 20) | \
	 (((unsigned int)(sub) & 0xfU) << 16) | \
	 ((unsigned int)(aux) & 0xffffU))
#define RTL_PE_LOG_EV(meta)		(((meta) >> 24) & 0xffU)
#define RTL_PE_LOG_SLOT(meta)		(((meta) >> 20) & 0xfU)
#define RTL_PE_LOG_SUB(meta)		(((meta) >> 16) & 0xfU)
#define RTL_PE_LOG_AUX(meta)		((meta) & 0xffffU)

struct rtl_pe_log_hdr {
	unsigned int magic;		/* +0x00: RTL_PE_LOG_MAGIC */
	unsigned int mask;		/* +0x04: RTL_PE_LOG_MASK (1023) */
	unsigned int wr_idx;		/* +0x08: monotonic write counter */
	unsigned int enable_mask;	/* +0x0c: bitmask of enabled event IDs */
	unsigned int drops;		/* +0x10: drop/overflow counter */
	unsigned int rsvd[3];		/* +0x14..+0x1f (total 32 B) */
};

struct rtl_pe_log_entry {
	unsigned int ts;
	unsigned int meta;
	unsigned int arg0;
	unsigned int arg1;
};

#endif /* RTL_AX_PE_PELOG_H */
