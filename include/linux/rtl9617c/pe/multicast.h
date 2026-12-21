/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef RTL_AX_MULTICAST_H
#define RTL_AX_MULTICAST_H

/* TX mailbox indices and coherent TX context offsets. ARM publishes a
 * nonzero token last. The low five bits identify the channel. PE1 owns
 * counters, which are monotonic across reuse of a channel slot.
 */
#define RTL_AX_MC_ENABLE 210
#define RTL_AX_MC_VERSION 211
#define RTL_AX_MC_PACKETS 212
#define RTL_AX_MC_BYTES 213
/* Optional ABI 5 diagnostics. These words are zero on older images. */
#define RTL_AX_MC_RADIO_FULL 214
#define RTL_AX_MC_TID_FULL 215
#define RTL_AX_MC_POOL_FULL 216
#define RTL_AX_MC_PEER_INVALID 217
#define RTL_AX_MC_SUBMITTED 218
#define RTL_AX_MC_REVOKED 219
#define RTL_AX_MC_BUSY 224
#define RTL_AX_MC_PRESSURE 225
#define RTL_AX_MC_COPIES 226
#define RTL_AX_MC_ABI 5
#define RTL_AX_MC_LIMIT 4
#define RTL_AX_MC_PEER_MASK 127U
#define RTL_AX_MC_CHANNELS 32U
#define RTL_AX_MC_TABLE 0x68000
#define RTL_AX_MC_ROW_BYTES 64U
#define RTL_AX_MC_POOL 0x70000
#define RTL_AX_MC_SLOTS 32
#define RTL_AX_MC_STRIDE 2048

enum rtl_ax_mc_word {
	RTL_MC_TOKEN, RTL_MC_SRC, RTL_MC_DST, RTL_MC_PORTS, RTL_MC_IDS,
	RTL_MC_RX, RTL_MC_TX, RTL_MC_DROPS,
};

struct rtl_ax_mc_tuple {
	unsigned int source, group, ports;
};

static inline unsigned int rtl_ax_mc_row_offset(unsigned int channel)
{
	return RTL_AX_MC_TABLE + channel * RTL_AX_MC_ROW_BYTES;
}

static inline volatile unsigned int *rtl_ax_mc_row(unsigned char *memory,
						  unsigned int token)
{
	return (volatile unsigned int *)(memory +
		rtl_ax_mc_row_offset(token & (RTL_AX_MC_CHANNELS - 1)));
}

static inline int rtl_ax_mc_current(unsigned char *memory, unsigned int token)
{
	return token && rtl_ax_mc_row(memory, token)[RTL_MC_TOKEN] == token;
}

static inline unsigned int rtl_ax_mc_be32(const unsigned char *p)
{
	return (unsigned int)p[0] << 24 | (unsigned int)p[1] << 16 |
	       (unsigned int)p[2] << 8 | p[3];
}

/* NI has already removed the routed ingress tags. Never infer the group
 * from a 23-bit Ethernet suffix, even when only one station is present.
 */
static inline int rtl_ax_mc_parse(const unsigned char *p, unsigned int len,
				  struct rtl_ax_mc_tuple *key)
{
	unsigned int size;

	if (len < 42 || p[0] != 1 || p[1] || p[2] != 0x5e ||
	    p[12] != 8 || p[13] || p[14] != 0x45 || p[23] != 17 ||
	    (p[20] & 0x3f) || p[21])
		return 0;
	size = (p[16] << 8) | p[17];
	if (size < 28 || size > len - 14 ||
	    ((unsigned int)p[38] << 8 | p[39]) != size - 20)
		return 0;

	key->source = rtl_ax_mc_be32(p + 26);
	key->group = rtl_ax_mc_be32(p + 30);
	key->ports = rtl_ax_mc_be32(p + 34);
	return key->source && key->source < 0xe0000000U &&
	       key->group >= 0xe0000100U && key->group < 0xf0000000U &&
	       (key->ports & 65535U) && p[3] == (p[31] & 127) &&
	       p[4] == p[32] && p[5] == p[33];
}

static inline int rtl_ax_mc_matches(volatile unsigned int *row,
				    const struct rtl_ax_mc_tuple *key)
{
	return row[RTL_MC_DST] == key->group &&
	       row[RTL_MC_SRC] == key->source &&
	       row[RTL_MC_PORTS] == key->ports;
}
#endif
