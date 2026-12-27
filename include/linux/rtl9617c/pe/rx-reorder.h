/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef RTL_AX_PE_RX_REORDER_H
#define RTL_AX_PE_RX_REORDER_H

/* PE0 native per-TID BA reorder ring and NI-inflight recycle queue.
 * Placed inside pe->rx.memory (PE_PROBE_BYTES = 128 KiB, safe < 512 MiB
 * non-ATU coherent DMA):
 *   0x02a00..0x02a3f (64 B):   RTL_AX_RX_REORDER_STATS (uncached PE0->ARM)
 *   0x04000..0x0511f (4384 B): RTL_AX_RX_REORDER_STATE (pe_cached PE0-private)
 *   0x06000..0x06fff (4096 B): RTL_AX_RX_REORDER_NI_Q  (pe_cached PE0-private)
 *   0x18000..0x18fff (4096 B): RTL_AX_RX_ADDR_CACHE    (pe_cached PE0-private)
 */
#define RTL_AX_RX_REORDER_STREAMS	8U
#define RTL_AX_RX_REORDER_SLOTS		256U
#define RTL_AX_RX_REORDER_SLOT_MASK	(RTL_AX_RX_REORDER_SLOTS - 1U)
#define RTL_AX_RX_REORDER_MAX_HELD	384U
#define RTL_AX_RX_REORDER_NI_RING	512U
#define RTL_AX_RX_REORDER_NI_MASK	(RTL_AX_RX_REORDER_NI_RING - 1U)

/* RX_WORK_STATUS ownership tag: buffer moved to PE0 reorder ring.
 * rx_work_recycle advances RX_WORK_READ without recycling id to RX_IDLE_IDS.
 * Non-overlapping with BIT(31)=NI_PENDING, BIT(30)=ARM_DONE, BIT(29)=NI_BUSY,
 * BIT(28)=REORDER_HINT. */
#define RTL_AX_RX_REORDER_HELD		(1U << 27)

#define RTL_AX_RX_REORDER_STATS		0x02a00U
#define RTL_AX_RX_REORDER_STATE		0x04000U
#define RTL_AX_RX_REORDER_NI_Q		0x06000U
#define RTL_AX_RX_ADDR_CACHE		0x18000U

struct rtl_ax_rx_reorder_stats {
	unsigned int held;
	unsigned int peak;
	unsigned int park;
	unsigned int flush;
	unsigned int timeout;
	unsigned int bar;
	unsigned int drop;
	unsigned int ni_pending;
	unsigned int sync_gen;
	unsigned int reserved[7];
};

struct rtl_ax_rx_reorder_hdr {
	unsigned int held_total;
	unsigned int ni_q_head;
	unsigned int ni_q_tail;
	unsigned int active_mask;
	unsigned int held_mask;
	unsigned int rr_evict;
	unsigned int drain_pending;
	unsigned int reserved;
};

struct rtl_ax_rx_reorder_stream {
	unsigned int key;		/* BIT(31) | ((macid & 127) << 4) | (tid & 15) */
	unsigned int config;		/* RX_PEER_CONFIG snapshot */
	unsigned int expected;		/* local mirror of BA expected SN (0..4095) */
	unsigned int held_count;
	unsigned int wait_tsf;
	unsigned int last_tsf;
	unsigned int reserved[2];
	unsigned short slots[RTL_AX_RX_REORDER_SLOTS]; /* id + 1, 0 = empty */
};

struct rtl_ax_rx_reorder_ni_entry {
	unsigned int id;
	unsigned int ni_end;
};

#define RTL_AX_RX_REORDER_STATE_BYTES \
	(sizeof(struct rtl_ax_rx_reorder_hdr) + \
	 RTL_AX_RX_REORDER_STREAMS * sizeof(struct rtl_ax_rx_reorder_stream))
#define RTL_AX_RX_REORDER_NI_Q_BYTES \
	(RTL_AX_RX_REORDER_NI_RING * sizeof(struct rtl_ax_rx_reorder_ni_entry))

#endif
