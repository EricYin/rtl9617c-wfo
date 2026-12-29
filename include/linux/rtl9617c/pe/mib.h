/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef RTL_AX_PE_MIB_H
#define RTL_AX_PE_MIB_H

/* Shared ARM-write / PE-read tuning MIB and PE-write / ARM-read profiling
 * counters placed at identical offsets in both PE0 (pe->rx.memory) and PE1
 * (pe->tx.memory). A zero MIB value means firmware built-in default.
 */
#define RTL_AX_PE_MIB			0x02800U
#define RTL_AX_PE_MIB_BYTES		256U
#define RTL_AX_PE_PROF			0x02900U
#define RTL_AX_PE_PROF_BYTES		256U
#define RTL_AX_PE_MIB_ABI		1U

#define RTL_AX_PE_TID_MAP_DEFAULT	0x66440110U
#define RTL_AX_PE_FORCE_TID_EN		(1U << 31)
#define RTL_AX_PE_FORCE_TID_MASK	7U

#define RTL_AX_PE_TCP_ACK_BYPASS	(1U << 0)
#define RTL_AX_PE_TCP_ACK_TID_BOOST	(1U << 1)
#define RTL_AX_PE_TCP_ACK_IPV6		(1U << 2)
#define RTL_AX_PE_TCP_ACK_TID_SHIFT	8U
#define RTL_AX_PE_TCP_ACK_TID_MASK	7U

struct rtl_ax_pe_mib {
	unsigned int version;			/* +0x00: RTL_AX_PE_MIB_ABI */
	unsigned int prof_enable;		/* +0x04: 0=off, 1=enabled */
	/* TX tuning (+0x08..+0x3f) */
	unsigned int amsdu_timeout_us;		/* +0x08: def 1000 */
	unsigned int amsdu_short_timeout_us;	/* +0x0c: def 500 */
	unsigned int swq_total_limit;		/* +0x10: def 2048 (5G) / 384 (2.4G) */
	unsigned int swq_tid_limit;		/* +0x14: def total_limit >> 1 (5G) / 128 (2.4G) */
	unsigned int swq_wmm_tid_thresh;	/* +0x18: def total_limit >> 3 */
	unsigned int tx_stage_us;		/* +0x1c: def 120 */
	unsigned int tx_stage_frames;		/* +0x20: def 8 */
	unsigned int tid_map;			/* +0x24: 8x4-bit UP->TID, def 0x66440110 */
	unsigned int force_tid;			/* +0x28: BIT(31)|tid */
	unsigned int tcp_ack_opt;		/* +0x2c: BIT(0)=bypass, BIT(1)=boost [10:8], BIT(2)=IPv6 */
	unsigned int ps_peer_limit;		/* +0x30: def 1024 (5G) / 128 (2.4G) */
	unsigned int min_rty_rate;		/* +0x34: DW9 DATA_RTY_LOWEST_RATE (0=CCK1, 4=OFDM6) */
	unsigned int reserved_tx[2];		/* +0x38..+0x3f */
	/* RX tuning (+0x40..+0x5f) */
	unsigned int rx_reorder_timeout_us;	/* +0x40: def 16000 (5G) / 60000 (2.4G) */
	unsigned int rx_reorder_search_limit;	/* +0x44: def 16 */
	unsigned int rx_physts_interval_us;	/* +0x48: def 8000 */
	unsigned int rx_epp_gate;		/* +0x4c: def 512 */
	unsigned int rx_reorder_ring;		/* +0x50: 0=off, 1=enabled */
	unsigned int reserved_rx[3];		/* +0x54..+0x5f */
	unsigned int reserved[40];		/* +0x60..+0xff (total 256 B) */
};

struct rtl_ax_pe_prof_slot {
	unsigned int calls;
	unsigned int total_ns_lo;
	unsigned int total_ns_hi;
	unsigned int max_ns;
};

struct rtl_ax_pe_prof {
	union {
		struct {
			struct rtl_ax_pe_prof_slot rxq_capture;
			struct rtl_ax_pe_prof_slot rx_work;
			struct rtl_ax_pe_prof_slot rx_reorder;
			struct rtl_ax_pe_prof_slot pe0_loop;
			unsigned int rx_reorder_expired;
		} pe0;
		struct {
			struct rtl_ax_pe_prof_slot rpq;
			struct rtl_ax_pe_prof_slot recycle;
			struct rtl_ax_pe_prof_slot ni_ingest;
			struct rtl_ax_pe_prof_slot ni_select;
			struct rtl_ax_pe_prof_slot tx_publish;
			struct rtl_ax_pe_prof_slot pe1_loop;
			unsigned int tcp_ack_fast_hits;
		} pe1;
		unsigned int raw[64];
	};
};

#endif
