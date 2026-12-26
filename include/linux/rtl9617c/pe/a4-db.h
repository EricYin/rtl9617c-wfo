/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef RTL_AX_A4_DB_H
#define RTL_AX_A4_DB_H

/* Shared 4-address (WDS / 4addr STA) MAC-to-MACID lookup database placed in
 * pe->tx.memory (SZ_512K), which is also mapped uncached into PE0 via
 * mailbox[187].
 */
#define RTL_AX_TX_WIFI_A4_MACID		0x39800U /* u32[64]: wifi_id -> macid */
#define RTL_AX_A4_DB			0x69000U /* 128 * 2 * 16 B = 4096 B */
#define RTL_AX_A4_BUCKETS		128U
#define RTL_AX_A4_WAYS			2U
#define RTL_AX_A4_ENTRIES		256U
#define RTL_AX_RX_PEER_A4		(1U << 30)

#define RTL_AX_A4_ABI			1U
#define RTL_AX_A4_VERSION		227U
#define RTL_AX_RX_A4_FRAMES		228U
#define RTL_AX_RX_A4_MISS		229U
#define RTL_AX_TX_A4_FRAMES		228U
#define RTL_AX_TX_A4_WID_HITS		229U
#define RTL_AX_TX_A4_DB_HITS		230U

#define RTL_AX_A4_MAC_HI_MASK		0x0000ffffU
#define RTL_AX_A4_MACID_SHIFT		16U
#define RTL_AX_A4_MACID_MASK		0x7fU
#define RTL_AX_A4_VALID			(1U << 31)

struct rtl_ax_a4_entry {
	unsigned int mac_lo;	/* mac[0..3] little-endian */
	unsigned int mac_hi;	/* [15:0]=mac[4..5], [22:16]=macid, bit31=valid */
	unsigned int rx_hits;
	unsigned int tx_hits;
};

static inline unsigned int rtl_ax_a4_bucket(unsigned int mac_lo,
					    unsigned int mac_hi16)
{
	return ((mac_lo ^ (mac_lo >> 16) ^ mac_hi16) &
		(RTL_AX_A4_BUCKETS - 1U)) * RTL_AX_A4_WAYS;
}

static inline unsigned int rtl_ax_a4_mac_lo(const unsigned char *mac)
{
	return (unsigned int)mac[0] | ((unsigned int)mac[1] << 8) |
	       ((unsigned int)mac[2] << 16) | ((unsigned int)mac[3] << 24);
}

static inline unsigned int rtl_ax_a4_mac_hi16(const unsigned char *mac)
{
	return (unsigned int)mac[4] | ((unsigned int)mac[5] << 8);
}

static inline unsigned int rtl_ax_a4_make_hi(unsigned int mac_hi16,
					     unsigned int macid)
{
	return RTL_AX_A4_VALID |
	       ((macid & RTL_AX_A4_MACID_MASK) << RTL_AX_A4_MACID_SHIFT) |
	       (mac_hi16 & RTL_AX_A4_MAC_HI_MASK);
}

static inline unsigned int rtl_ax_a4_db_rx_hit(unsigned char *tx_mem,
					       const unsigned char *sa,
					       unsigned int macid)
{
	unsigned int mac_lo = rtl_ax_a4_mac_lo(sa);
	unsigned int mac_hi16 = rtl_ax_a4_mac_hi16(sa);
	unsigned int want_hi = rtl_ax_a4_make_hi(mac_hi16, macid);
	volatile struct rtl_ax_a4_entry *db =
		(volatile struct rtl_ax_a4_entry *)(tx_mem + RTL_AX_A4_DB);
	unsigned int base = rtl_ax_a4_bucket(mac_lo, mac_hi16);
	unsigned int i;

	for (i = 0; i < RTL_AX_A4_WAYS; i++) {
		volatile struct rtl_ax_a4_entry *e = &db[base + i];

		if (e->mac_hi != want_hi)
			continue;
		if (e->mac_lo != mac_lo || e->mac_hi != want_hi)
			continue;
		e->rx_hits = e->rx_hits + 1U;
		return 1U;
	}
	return 0U;
}

static inline unsigned int rtl_ax_a4_db_tx_lookup(unsigned char *tx_mem,
						  unsigned int mac_lo,
						  unsigned int mac_hi16)
{
	volatile struct rtl_ax_a4_entry *db =
		(volatile struct rtl_ax_a4_entry *)(tx_mem + RTL_AX_A4_DB);
	unsigned int base = rtl_ax_a4_bucket(mac_lo, mac_hi16);
	unsigned int i;

	for (i = 0; i < RTL_AX_A4_WAYS; i++) {
		volatile struct rtl_ax_a4_entry *e = &db[base + i];
		unsigned int hi = e->mac_hi;

		if ((hi & (RTL_AX_A4_VALID | RTL_AX_A4_MAC_HI_MASK)) !=
		    (RTL_AX_A4_VALID | mac_hi16))
			continue;
		if (e->mac_lo != mac_lo || e->mac_hi != hi)
			continue;
		e->tx_hits = e->tx_hits + 1U;
		return (hi >> RTL_AX_A4_MACID_SHIFT) & RTL_AX_A4_MACID_MASK;
	}
	return 0U;
}

static inline void rtl_ax_a4_db_tx_touch(unsigned char *tx_mem,
					 unsigned int mac_lo,
					 unsigned int mac_hi16)
{
	(void)rtl_ax_a4_db_tx_lookup(tx_mem, mac_lo, mac_hi16);
}

#endif
