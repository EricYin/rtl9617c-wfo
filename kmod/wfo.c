// SPDX-License-Identifier: GPL-2.0-only
/*
 * Standalone RTL9617C Packet Engine (PE0/PE1) Wi-Fi Hardware Offload (WFO)
 * accelerator for Realtek 802.11ax radios (rtw89 8852CE / 8192XBE).
 *
 * Interfaces exclusively through the pure kernel ABI <linux/rtl9617c-wfo.h>,
 * with full multi-SSID (per-VIF BSSID & NI wifi_id) hardware uplink/downlink
 * offload and zero dependency on backports/mac80211 headers.
 */
#include <linux/bitmap.h>
#include <linux/ctype.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/etherdevice.h>
#include <linux/hrtimer.h>
#include <linux/ieee80211.h>
#include <linux/if_bridge.h>
#include <linux/interrupt.h>
#include <linux/iopoll.h>
#include <linux/irqdomain.h>
#include <linux/mempool.h>
#include <linux/module.h>
#include <linux/netdevice.h>
#include <linux/of_address.h>
#include <linux/of_platform.h>
#include <linux/pci.h>
#include <linux/platform_device.h>
#include <linux/reboot.h>
#include <linux/rtnetlink.h>
#include <linux/scatterlist.h>
#include <linux/sched.h>
#include <linux/seq_file.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include <linux/unaligned.h>
#include <net/dst.h>
#include <net/genetlink.h>
#include <net/net_namespace.h>
#include <net/switchdev.h>

#include <linux/rtl9617c-qm-layout.h>
#include <linux/rtl9617c-wfo.h>
#include <linux/rtl9617c-wfo-nl.h>
#if defined(RTL9617C_WFO_ABI_VERSION) && RTL9617C_WFO_ABI_VERSION >= 0x00010001U
#define WFO_HAS_PS_EOSP_ABI 1
#else
#define WFO_HAS_PS_EOSP_ABI 0
#endif
#if IS_ENABLED(CONFIG_RTL9617C_WIFI)
#include <linux/rtl9617c-wifi.h>
#endif
#include <linux/rtl9617c/pe_probe.h>
#include <linux/rtl9617c/pe/a4-db.h>
#include <linux/rtl9617c/pe/amsdu-queue.h>
#include <linux/rtl9617c/pe/mib.h>
#include <linux/rtl9617c/pe/pelog.h>
#include <linux/rtl9617c/pe/qos.h>
#include <linux/rtl9617c/pe/multicast.h>
#include <linux/rtl9617c/pe/rx-geometry.h>
#include <linux/rtl9617c/pe/traffic-flow.h>
#include <linux/rtl9617c/pe/tx-ownership.h>

static bool mcast_m2u = true;
module_param(mcast_m2u, bool, 0444);
MODULE_PARM_DESC(mcast_m2u, "Allow NI to offload routed multicast to AP stations");

static bool rtw89_pe_enable = true;
module_param_named(pe_enable, rtw89_pe_enable, bool, 0444);
MODULE_PARM_DESC(pe_enable, "Enable RTL9617C PE hardware Wi-Fi offload");

static bool pe_watchdog = true;
module_param(pe_watchdog, bool, 0644);
MODULE_PARM_DESC(pe_watchdog, "Enable PE0/PE1 heartbeat watchdog and self-healing recovery");

static unsigned int max_recoveries = 3;
module_param(max_recoveries, uint, 0644);
MODULE_PARM_DESC(max_recoveries, "Maximum consecutive PE recovery attempts before host CPU fallback");

static bool reboot_on_fail;
module_param(reboot_on_fail, bool, 0644);
MODULE_PARM_DESC(reboot_on_fail, "Trigger orderly reboot after PE recovery exhausts retries");

#define WFO_WDT_POLL_MS			1000U
#define WFO_A4_IDLE_EXPIRE_SEC		300UL

enum wfo_rec_state_e {
	WFO_REC_IDLE = 0,
	WFO_REC_PENDING = 1,
	WFO_REC_RUNNING = 2,
};

enum wfo_sta_offload_mode {
	WFO_STA_OFFLOAD_BOTH = 0,
	WFO_STA_OFFLOAD_OFF = 1,
	WFO_STA_OFFLOAD_DL = 2,
	WFO_STA_OFFLOAD_UL = 3,
};

enum wfo_sta_queue_mode {
	WFO_STA_QMODE_AUTO = 0,
	WFO_STA_QMODE_BATCH = 1,
	WFO_STA_QMODE_NOBATCH = 2,
};

/* Subset of hardware TX constants matching rtw89 mac/pci/core definitions */
#define WFO_TXCH_ACH4			4U
#define WFO_TXCH_CH8			8U
#define WFO_TXCH_CH9			9U
#define WFO_HW_RATE_CCK1		0x00U
#define WFO_HW_RATE_OFDM6		0x04U
#define WFO_AC_BE			2U

#define R_AX_HAXI_INIT_CFG1		0x1000U
#define  B_AX_RST_BDRAM			BIT(3)
#define  B_AX_TXHCI_EN_V1		BIT(7)
#define  B_AX_RXHCI_EN_V1		BIT(15)
#define  B_AX_STOP_AXI_MST		BIT(17)
#define R_AX_HAXI_DMA_STOP1		0x1010U
#define  B_AX_STOP_ACH0			BIT(8)
#define  B_AX_STOP_ACH1			BIT(9)
#define  B_AX_STOP_ACH2			BIT(10)
#define  B_AX_STOP_ACH3			BIT(11)
#define  B_AX_STOP_ACH4			BIT(12)
#define  B_AX_STOP_ACH5			BIT(13)
#define  B_AX_STOP_ACH6			BIT(14)
#define  B_AX_STOP_ACH7			BIT(15)
#define  B_AX_STOP_CH8			BIT(16)
#define  B_AX_STOP_CH9			BIT(17)
#define  WFO_HAXI_TX_STOP1_MASK		(B_AX_STOP_ACH0 | B_AX_STOP_ACH1 | \
					 B_AX_STOP_ACH2 | B_AX_STOP_ACH3 | \
					 B_AX_STOP_ACH4 | B_AX_STOP_ACH5 | \
					 B_AX_STOP_ACH6 | B_AX_STOP_ACH7 | \
					 B_AX_STOP_CH8 | B_AX_STOP_CH9)
#define R_AX_TXBD_RWPTR_CLR1		0x1014U
#define R_AX_HAXI_DMA_BUSY1		0x101CU
#define  B_AX_CH12_BUSY			BIT(18)
#define R_AX_HAXI_DMA_STOP2		0x11C0U
#define  B_AX_TX_STOP2_ALL		GENMASK(1, 0)
#define R_AX_HAXI_DMA_BUSY2		0x11C8U
#define  B_AX_TX_BUSY2_ALL		GENMASK(1, 0)
#define R_AX_RXBD_RWPTR_CLR_V1		0x1200U
#define R_AX_HAXI_EXP_CTRL		0x1204U
#define R_AX_HAXI_DMA_BUSY3		0x1208U
#define  B_AX_RXQ_BUSY			BIT(0)
#define  B_AX_RPQ_BUSY			BIT(1)
#define R_AX_RXQ_RXBD_NUM_V1		0x1210U
#define R_AX_RXQ_RXBD_IDX_V1		0x1218U
#define R_AX_RPQ_RXBD_IDX_V1		0x121CU
#define R_AX_RXQ_RXBD_DESA_L_V1		0x1220U
#define R_AX_RXQ_RXBD_DESA_H_V1		0x1224U
#define R_AX_RPQ_RXBD_DESA_L_V1		0x1228U
#define R_AX_CMAC_FUNC_EN		0xC000U
#define  B_AX_CMAC_EN			BIT(30)
#define R_AX_AGG_LEN_HT_0		0xC614U
#define R_AX_CTN_DRV_TXEN		0xC398U
#define R_AX_CTRL_FLTR			0xCE24U
#define R_AX_MGNT_FLTR			0xCE28U
#define R_AX_DATA_FLTR			0xCE2CU
#define R_AX_PPDU_STAT			0xCE40U
#define  B_AX_PPDU_STAT_RPT_EN		BIT(0)
#define R_AX_TXPKTCTL_B0_PRELD_CFG0	0x9F48U
#define  B_AX_B0_PRELD_CAM_G0ENTNUM_MASK GENMASK(4, 0)
#define  B_AX_B0_PRELD_CAM_G1ENTNUM_MASK GENMASK(12, 8)
#define R_AX_TSFTR_LOW_P0		0xC438U
#define R_AX_TSFTR_HIGH_P0		0xC43CU

#define WFO_PE_TX_ENTRIES		RTL_AX_TX_ENTRIES
#define WFO_PE_TX_MASK			RTL_AX_TX_MASK
#define WFO_PE_TX_STOP			(WFO_PE_TX_ENTRIES - 64)
#define WFO_PE_TX_WAKE			(WFO_PE_TX_ENTRIES - 128)
#define WFO_PE_TX_REQ_ENTRIES		RTL_AX_TX_REQ_ENTRIES
#define WFO_PE_TX_REQ_MASK		RTL_AX_TX_REQ_MASK
#define WFO_PE_TX_REQ_STOP		(WFO_PE_TX_REQ_ENTRIES - 64)
#define WFO_PE_TX_WP_BYTES		128U
#define WFO_PE_TX_WP_FRAGMENT_BYTES	2047U
#define WFO_PE_TX_WP_ADDRESS_MAX	10U
#define WFO_PE_TX_WP_SHORT_ADDRESS_MAX	((WFO_PE_TX_WP_BYTES - 32U - 8U) / 6U)
#define WFO_PE_TX_MAX_DMA_SEGMENTS	(WFO_PE_TX_WP_SHORT_ADDRESS_MAX - 1U)
#define WFO_PE_TX_PAGES			RTL_AX_NI_ID_END
#define WFO_PE_TX_HEADERS		(WFO_PE_TX_PAGES * 128)
#define WFO_PE_TX_RING_BYTES		(6 * WFO_PE_TX_ENTRIES * 8)
#define WFO_PE_TX_WD_BYTES		(RTL_AX_TX_WD_PAGES * WFO_PE_TX_WP_BYTES)

#define WFO_PE_TXQ_OWNED		BIT(0)
#define WFO_PE_TXQ_RERUN		BIT(1)
#define WFO_PE_TXQ_EXPEDITE		BIT(2)
#define WFO_PE_TXQ_FLUSH		BIT(3)
#define WFO_PE_HE160_TX_BATCH_US	300U
#define WFO_PE_HE160_TX_BATCH_FRAMES	8U
#define WFO_PE_HE160_TX_BIDIR_BATCH_FRAMES 6U
#define WFO_PE_HE160_TX_TAIL_BYTES	9500U
#define WFO_PE_HE160_TX_BATCH_CPU	1U
#define WFO_PE_HE160_TX_BATCH_ALT_CPU	3U

#define WFO_PE_RX_ENTRIES		RTL_AX_RX_ENTRIES
#define WFO_PE_RX_BUFFERS		RTL_AX_RX_BUFFERS
#define WFO_PE_RX_BUFFER_BYTES		RTL_AX_RXQ_BUFFER_BYTES
#define WFO_PE_RPQ_BUFFER_BYTES		RTL_AX_RPQ_BUFFER_BYTES
#define WFO_PE_FORWARD_BYTES		(WFO_PE_RX_ENTRIES * WFO_PE_RPQ_BUFFER_BYTES)

#define WFO_PE_SLOT0_BAR		0xb1000000U
#define WFO_PE_SLOT1_BAR		0xb2000000U
#define WFO_PE_EPP_CONSUMERS		0x11c00U
#define WFO_PE_SOFTIRQ_EVENT		0xb0029014U
#define WFO_PE_SOFTIRQ_FAULT		0xb0029018U
#define WFO_PE_VP_BASE			0xb3001100U
#define WFO_PE_VP_STRIDE		0xa0U
#define WFO_PE_PS_TIMEOUT_SEC		10U
#define WFO_PE_EDCA_BE_REG		0xc300U
#define WFO_PE_EDCA_BK_REG		0xc304U
#define WFO_PE_PRELOAD_MAX		6U
#define WFO_PE_BFEE_MAX_STS		3U

static const u32 wfo_pe_tx_indices[6] = {
	0x1058, 0x105c, 0x1060, 0x1064, 0x1078, 0x107c
};
static const u32 wfo_pe_tx_channels[6] = { 0, 1, 2, 3, 8, 9 };
static const u32 wfo_pe_tx_desa[6] = {
	0x1230, 0x1238, 0x1240, 0x1248, 0x1270, 0x1278
};
static const u32 wfo_pe_tx_numbers[6] = {
	0x1024, 0x1026, 0x1028, 0x102a, 0x1034, 0x1036
};
static const u32 wfo_pe_tx_bdram[6] = {
	0x1300, 0x1304, 0x1308, 0x130c, 0x1320, 0x1324
};
static const u8 wfo_pe_tid_indicators[8] = { 0, 0, 1, 1, 0, 1, 0, 1 };
static const u8 wfo_pe_tid_ac[8] = { 0, 1, 1, 0, 2, 2, 3, 3 };
static const u8 wfo_tid_to_ieee_ac[8] = { 2, 3, 3, 2, 1, 1, 0, 0 };

struct wfo_pe_rx_payload {
	u8 *data;
	dma_addr_t dma;
	struct sk_buff *skb;
};

struct wfo_pe_tx_mapping {
	struct scatterlist sg[WFO_PE_TX_MAX_DMA_SEGMENTS + 1];
	unsigned int count;
	unsigned int dma_count;
};

struct wfo_pe_tx_slot {
	struct sk_buff *skb;
	struct wfo_pe_tx_mapping *mapping;
	dma_addr_t dma;
	unsigned int bytes;
	unsigned int id;
	u32 peer_gen;
	u8 ring;
	u8 key_index;
	u8 macid;
	u8 tid;
	bool encrypted;
	bool pe_sequence;
	bool firmware_rate;
	bool quota_counted;
};

struct wfo_pe_shortcut_seen {
	u32 frames;
	u32 bytes;
	u32 msdus;
	u32 gen;
};

struct wfo_pe_traffic_peer {
	u64 sample_ns;
	u32 tx_seen, rx_seen, packets_seen;
	u32 tx_kbits, rx_kbits, smooth_tx, smooth_rx, packets;
	u16 rate, max_bytes, amsdu_bytes;
	u8 max_num, amsdu_num, bandwidth, nss, mode, smooth_mode;
	bool band5g, he, vht;
};

struct wfo_pe_traffic_wmm {
	u64 sample_ns;
	u32 ac_seen[4], hold_ms;
	u8 streams;
	bool enabled;
};

struct wfo_pe_bfee_params {
	u32 rrsc;
	u8 nc, nr, cb;
	bool he;
};

struct wfo_pe_vif_slot {
	bool valid;
	enum rtl9617c_wfo_iftype iftype;
	u8 mac_id;
	u8 addr[ETH_ALEN];
	struct net_device *netdev;
	u32 wifi_id;
};

struct wfo_pe_ni_info {
	u32 cpu;
	u32 eq;
	u32 vp;
	u32 vp_read;
	dma_addr_t uplink_dma;
	u32 epp_base;
	u32 epp_cursor;
	u32 epp_shift;
	u32 epp_cursors[8];
};

struct wfo_mc_channel {
	struct rtl_ax_mc_tuple key;
	int bridge;
	u32 submitted, pressure;
	unsigned long stalled_since, last_hit, pressure_until;
	bool stalled, recent_pressure;
	u8 ids[RTL_AX_MC_LIMIT];
	u8 count;
	bool owned;
};

struct wfo_mc_retry {
	struct rtl_ax_mc_tuple key;
	int bridge;
	unsigned long until;
};

struct wfo_a4_shadow {
	u8 mac[ETH_ALEN];
	u8 macid;
	bool valid;
	u32 last_rx_hits;
	u32 last_tx_hits;
	unsigned long last_active;
};

struct wfo_sta_ctrl {
	u8 offload_mode;	/* enum wfo_sta_offload_mode */
	s8 preload;		/* -1=auto, 0=off, 1=on */
	s8 short_wd;		/* -1=auto, 0=off, 1=on */
	s8 amsdu_mode;		/* 0=auto, -1=off, 1=manual */
	u16 amsdu_bytes;
	u8 amsdu_subframes;
	u8 queue_mode;		/* enum wfo_sta_queue_mode */
};

struct wfo_pe_dump_req {
	char region[24];
	u32 offset;
	u32 len;
};

struct wfo_mib_cfg {
	/* Shared PE MIB fields (0 = firmware built-in default) */
	u32 prof_enable;
	u32 amsdu_timeout_us;
	u32 amsdu_short_timeout_us;
	u32 swq_total_limit;
	u32 swq_tid_limit;
	u32 swq_wmm_tid_thresh;
	u32 tx_stage_us;
	u32 tx_stage_frames;
	u32 tid_map;
	u32 force_tid;
	u32 tcp_ack_opt;
	u32 ps_peer_limit;
	u32 min_rty_rate;
	u32 rx_reorder_timeout_us;
	u32 rx_reorder_search_limit;
	u32 rx_physts_interval_us;
	u32 rx_epp_gate;
	u32 rx_reorder_ring;

	/* Host-side tuning knobs */
	bool amsdu_enable;
	u16 amsdu_max_bytes;
	u8 amsdu_max_subframes;
	u32 batch_us;
	u32 batch_frames;
	u32 tail_bytes;
	u32 tx_stop;
	u32 tx_wake;
	u32 txreq_stop;
	u32 wmm_quota;
	u32 ps_timeout_sec;
	bool uplink_enable;
	u8 preload_max;
	bool short_wd_en;
};

struct wfo_pe {
	struct device *host_dma_dev;
	struct device *dma_device;
	const struct rtl9617c_wfo_host_ops *host_ops;
	void *host_ctx;
	enum rtl9617c_wfo_chip chip;
	bool is_ap_fw;
	u8 rfe_type;
	u8 hw_queues;
	unsigned int slot;

	struct pe_probe tx;
	struct pe_probe rx;
	bool attached;
	bool running;
	bool tx_active;
	bool rx_owned;
	bool pool_initialized;

	u32 tx_command;
	u32 rx_command;
	unsigned int tx_producer;
	unsigned int tx_consumer_cached;
	DECLARE_BITMAP(tx_pending, WFO_PE_TX_ENTRIES);
	struct wfo_pe_tx_slot tx_slots[WFO_PE_TX_ENTRIES];
	mempool_t *tx_mappings;
	unsigned int tx_occupied;
	unsigned int tx_producer_ring[6];
	bool tx_queues_stopped;
	bool tx_paused;
	unsigned int csa_pause_depth;
	bool tx_opened;
	bool tx_clean_paused;
	bool tx_credit_wake;
	struct hrtimer credit_timer;
	atomic_t txq_schedule;
	spinlock_t txq_timer_lock;
	struct tasklet_struct tx_tasklet;
	struct hrtimer tx_batch_timer;
	struct work_struct tx_batch_dispatch;
	ktime_t tx_tail_deadline;
	unsigned int tx_batch_cpu;
	unsigned int tx_batch_us;
	unsigned int tx_batch_frames;
	u32 scheduler_saved;
	bool checksum_enabled;
	u8 *tx_ring;
	u8 *tx_pages;
	u8 *tx_headers;
	dma_addr_t tx_ring_dma;
	dma_addr_t tx_pages_dma;
	dma_addr_t tx_headers_dma;

	struct wfo_pe_vif_slot vifs[RTL9617C_WFO_MAX_VIFS];
	bool peer_is_sta[RTL9617C_WFO_MAX_MACIDS];
	bool peer_qos[RTL9617C_WFO_MAX_MACIDS];
	bool peer_client[RTL9617C_WFO_MAX_MACIDS];
	bool peer_asleep[RTL9617C_WFO_MAX_MACIDS];
	bool peer_authorized[RTL9617C_WFO_MAX_MACIDS];
	bool peer_preload[RTL9617C_WFO_MAX_MACIDS];
	bool peer_short_wd[RTL9617C_WFO_MAX_MACIDS];
	bool peer_swd_capable[RTL9617C_WFO_MAX_MACIDS];
	bool peer_a4[RTL9617C_WFO_MAX_MACIDS];
	bool peer_offloaded[RTL9617C_WFO_MAX_MACIDS];
	DECLARE_BITMAP(preload_peers, RTL9617C_WFO_MAX_MACIDS);
	DECLARE_BITMAP(saved_preload_peers, RTL9617C_WFO_MAX_MACIDS);
	DECLARE_BITMAP(saved_swd_peers, RTL9617C_WFO_MAX_MACIDS);
	u16 saved_tx_seq[RTL9617C_WFO_MAX_MACIDS][RTL9617C_WFO_MAX_TIDS];
	DECLARE_BITMAP(saved_seq_mask, RTL9617C_WFO_MAX_MACIDS);
	struct wfo_a4_shadow a4_db[RTL_AX_A4_ENTRIES];
	u16 a4_entries;
	unsigned long a4_last_sweep_jiffies;
	struct work_struct a4_sync_work;
	bool a4_sync_stopped;

	struct wfo_mib_cfg mib;
	struct wfo_sta_ctrl sta_ctrl[RTL9617C_WFO_MAX_MACIDS];
	struct wfo_pe_dump_req dump_req;
	struct dentry *wfo_dbg_files[8];
	u8 peer_addr[RTL9617C_WFO_MAX_MACIDS][ETH_ALEN];
	u8 peer_bssid[RTL9617C_WFO_MAX_MACIDS][ETH_ALEN];
	struct net_device *peer_netdev[RTL9617C_WFO_MAX_MACIDS];
	u32 peer_wifi_id[RTL9617C_WFO_MAX_MACIDS];
	u32 mc_epoch, mc_pressure_fallbacks, mc_stall_fallbacks;
	struct wfo_mc_channel mc[RTL_AX_MC_CHANNELS];
	struct wfo_mc_retry mc_retry[RTL_AX_MC_CHANNELS];
	bool mc_registered;
	bool mc_ap_peer[RTL9617C_WFO_MAX_MACIDS];
	bool mc_route_ready[RTL9617C_WFO_MAX_MACIDS];
	bool mc_key_ready[RTL9617C_WFO_MAX_MACIDS];
	bool peer_has_key[RTL9617C_WFO_MAX_MACIDS];
	bool peer_key_required[RTL9617C_WFO_MAX_MACIDS];
	u8 peer_keyidx[RTL9617C_WFO_MAX_MACIDS];
	u32 peer_rates[RTL9617C_WFO_MAX_MACIDS];
	u32 peer_key_word[RTL9617C_WFO_MAX_MACIDS];
	u8 peer_ampdu_density[RTL9617C_WFO_MAX_MACIDS];
	u8 peer_bw[RTL9617C_WFO_MAX_MACIDS];
	u16 peer_ra_rate[RTL9617C_WFO_MAX_MACIDS];
	u16 peer_min_hw_rate[RTL9617C_WFO_MAX_MACIDS];
	u16 peer_tx_ba[RTL9617C_WFO_MAX_MACIDS][8];
	u16 peer_rx_ba0[RTL9617C_WFO_MAX_MACIDS];
	u32 peer_arm_rx_bytes[RTL9617C_WFO_MAX_MACIDS];
	u32 peer_arm_tx_bytes[RTL9617C_WFO_MAX_MACIDS];
	u32 peer_arm_tx_pkts[RTL9617C_WFO_MAX_MACIDS];
	u32 peer_ni_tx_bytes_seen[RTL9617C_WFO_MAX_MACIDS];
	u32 peer_ni_tx_acks_seen[RTL9617C_WFO_MAX_MACIDS];
	u32 peer_ni_ac_seen[RTL9617C_WFO_MAX_MACIDS][4];
	u64 peer_pn_base[RTL9617C_WFO_MAX_MACIDS];
	u32 peer_pn_ni_pkts_seen[RTL9617C_WFO_MAX_MACIDS];
	u64 peer_pn_ni_pkts_accum[RTL9617C_WFO_MAX_MACIDS];
	u64 peer_pn_arm_mpdus[RTL9617C_WFO_MAX_MACIDS];
	DECLARE_BITMAP(saved_pn_mask, RTL9617C_WFO_MAX_MACIDS);
	u8 saved_pn_keyidx[RTL9617C_WFO_MAX_MACIDS];
	u64 saved_pn_floor[RTL9617C_WFO_MAX_MACIDS];
	struct wfo_pe_bfee_params bfee[RTL9617C_WFO_MAX_MACIDS];
	u16 bfee_default[2];
	bool bfee_active;
	struct wfo_pe_traffic_peer traffic[RTL9617C_WFO_MAX_MACIDS];
	struct wfo_pe_traffic_wmm traffic_wmm;
	unsigned int traffic_peer;
	unsigned int preload_rebal_ticks;
	bool traffic_busy;
	u32 edca_be_saved;
	bool edca_be_valid;
	u32 saved_ctrl_fltr;
	u32 saved_mgnt_fltr;
	u32 saved_data_fltr;
	u32 saved_ppdu_stat;
	bool rx_ingress_paused;
	u32 traffic_edca_saved[2];
	u16 route_tim[RTL9617C_WFO_MAX_MACIDS];
	u32 ps_grant_seq[RTL9617C_WFO_MAX_MACIDS];
	u32 ps_grant_pending[RTL9617C_WFO_MAX_MACIDS];
	u32 ps_done_seen[RTL9617C_WFO_MAX_MACIDS];
	u32 ps_cancel_seen[RTL9617C_WFO_MAX_MACIDS];
	unsigned long ps_grant_deadline[RTL9617C_WFO_MAX_MACIDS];
	bool ps_grant_uapsd[RTL9617C_WFO_MAX_MACIDS];
	u8 ps_grant_tid[RTL9617C_WFO_MAX_MACIDS];
	u32 tx_activity_seen[RTL9617C_WFO_MAX_MACIDS][8];
	unsigned long ba_retry[RTL9617C_WFO_MAX_MACIDS][8];

	u32 ac_pending[RTL9617C_WFO_MAX_MACIDS][4];
	u32 peer_gen[RTL9617C_WFO_MAX_MACIDS];
	u32 ac_tx_pkts[4];

	spinlock_t lock;
	struct mutex state_lock;
	wait_queue_head_t wait;

	u8 *pe_forward;
	dma_addr_t pe_forward_dma;
	struct wfo_pe_rx_payload *payloads;
	u32 *rx_addresses;
	dma_addr_t rx_addresses_dma;
	u8 *rx_descriptors;
	dma_addr_t rx_descriptors_dma;
	u8 *rpq_descriptors;
	dma_addr_t rpq_descriptors_dma;
	u8 *rpq_buffers;
	dma_addr_t rpq_buffers_dma;
	u16 rx_slot_ids[WFO_PE_RX_ENTRIES];
	unsigned int rx_consumer;
	unsigned int rx_tag;
	unsigned int rpq_consumer;
	unsigned int rpq_tag;
	u32 dfs_epoch[4];

	void *uplink_states;
	dma_addr_t uplink_states_dma;
	struct mutex uplink_lock;
	struct hrtimer uplink_sync_timer;
	u8 uplink_trigger_tids[RTL9617C_WFO_MAX_MACIDS];
	u16 uplink_pending_tids[RTL9617C_WFO_MAX_MACIDS];
	struct wfo_pe_shortcut_seen uplink_seen[RTL9617C_WFO_MAX_MACIDS][16];
	u32 uplink_default_wifi_id;
	u32 uplink_forwarded_seen;
	u32 uplink_reorder_gen_seen;

	struct device *ni_dev;
	struct wfo_pe_ni_info ni_info;
	bool ni_active;
	bool ni_reset_registered;
	bool uplink_armed;
	bool dma_resetting;
	bool uplink_suspended;
	bool uplink_rearm_pending;

	u32 pe_rdu_seen[2];
	u64 pe_captured;
	u64 pe_rx_delivered;
	u64 pe_rx_malformed;
	u64 tx_submitted;
	u64 tx_completed;
	u64 tx_full;
	u64 tx_scatter_packets;
	u64 tx_scatter_segments;
	u64 tx_amsdu_packets;
	u64 tx_linearized_packets;
	u64 tx_short_wd_packets;
	u64 tx_queue_stops;
	u64 tx_queue_wakes;
	u64 tx_status_count[8];
	u64 tx_polluted;
	unsigned int tx_max_occupied;
	u32 tx_last_fail_report;
	u16 tx_last_fail_seq;
	u32 ps_buffered_seen;
	u32 ps_ni_sent_seen;
	u64 ps_grants;
	u64 ps_grant_done;
	u64 ps_grant_cancel;
	u64 ps_grant_timeout;
	u64 ba_refreshes;

	struct delayed_work work;
	struct work_struct ps_work;
	struct delayed_work traffic_work;
};

/* Host register helpers */
static inline bool wfo_is_8852c_mac(const struct wfo_pe *pe)
{
	return pe->chip == RTL9617C_WFO_CHIP_8852C ||
	       pe->chip == RTL9617C_WFO_CHIP_8192XB;
}
static inline u16 wfo_read16(struct wfo_pe *pe, u32 addr)
{
	return pe->host_ops->read16(pe->host_ctx, addr);
}

static inline u32 wfo_read32(struct wfo_pe *pe, u32 addr)
{
	return pe->host_ops->read32(pe->host_ctx, addr);
}

static inline void wfo_write16(struct wfo_pe *pe, u32 addr, u16 val)
{
	pe->host_ops->write16(pe->host_ctx, addr, val);
}

static inline void wfo_write32(struct wfo_pe *pe, u32 addr, u32 val)
{
	pe->host_ops->write32(pe->host_ctx, addr, val);
}

static inline void wfo_write8_clr(struct wfo_pe *pe, u32 addr, u8 mask)
{
	pe->host_ops->write8_clr(pe->host_ctx, addr, mask);
}

static inline void wfo_write32_set(struct wfo_pe *pe, u32 addr, u32 mask)
{
	pe->host_ops->write32_set(pe->host_ctx, addr, mask);
}

static inline void wfo_write32_clr(struct wfo_pe *pe, u32 addr, u32 mask)
{
	pe->host_ops->write32_clr(pe->host_ctx, addr, mask);
}

static inline void wfo_write32_mask(struct wfo_pe *pe, u32 addr, u32 mask,
				    u32 data)
{
	pe->host_ops->write32_mask(pe->host_ctx, addr, mask, data);
}

static inline void wfo_sync_host_state(struct wfo_pe *pe)
{
	if (pe->host_ops->set_state)
		pe->host_ops->set_state(pe->host_ctx,
					READ_ONCE(pe->attached),
					READ_ONCE(pe->tx_active),
					READ_ONCE(pe->rx_owned));
}

/* Byte-offset mailbox accessors shared by the RX and TX images */
static inline u8 *pe_tx_mb(struct wfo_pe *pe)
{
	return (u8 *)pe->tx.memory + PE_PROBE_MAILBOX;
}

static inline u8 *pe_rx_mb(struct wfo_pe *pe)
{
	return (u8 *)pe->rx.memory + PE_PROBE_MAILBOX;
}

static inline u32 pe_tx_mb_read(struct wfo_pe *pe, unsigned int byte_off)
{
	return get_unaligned_le32(pe_tx_mb(pe) + byte_off);
}

static inline void pe_tx_mb_write(struct wfo_pe *pe, unsigned int byte_off,
				  u32 value)
{
	put_unaligned_le32(value, pe_tx_mb(pe) + byte_off);
}

static inline u32 pe_rx_mb_read(struct wfo_pe *pe, unsigned int byte_off)
{
	return get_unaligned_le32(pe_rx_mb(pe) + byte_off);
}

static inline void pe_rx_mb_write(struct wfo_pe *pe, unsigned int byte_off,
				  u32 value)
{
	put_unaligned_le32(value, pe_rx_mb(pe) + byte_off);
}

static inline int wfo_work_cpu(void)
{
	return cpu_online(2) ? 2 : WORK_CPU_UNBOUND;
}

static void wfo_pe_wake(struct wfo_pe *pe)
{
	if (READ_ONCE(pe->running))
		mod_delayed_work_on(wfo_work_cpu(), system_wq, &pe->work, 0);
}

/* Forward declaration for recovery orchestration */
static const struct rtl9617c_wfo_backend_ops rtl9617c_wfo_ops;

/* Active radio table (for atomic switchdev / netdev notifiers) */
static DEFINE_SPINLOCK(wfo_radios_lock);
static struct wfo_pe *wfo_radios[2];

/* G2: PE self-healing watchdog, recovery orchestration & notifications */
static struct workqueue_struct *wfo_rec_wq;
static struct delayed_work wfo_watchdog_work;
static struct delayed_work wfo_recover_work;
static struct dentry *wfo_global_dbg_dir;
static atomic_t wfo_stopping = ATOMIC_INIT(0);
static atomic_t wfo_degraded = ATOMIC_INIT(0);
static atomic_t wfo_force_degrade = ATOMIC_INIT(0);
static atomic_t wfo_rec_state = ATOMIC_INIT(WFO_REC_IDLE);
static atomic_t wfo_attached_mask = ATOMIC_INIT(0);
static atomic_t wfo_recover_attempts = ATOMIC_INIT(0);
static atomic_t wfo_total_recoveries = ATOMIC_INIT(0);
static atomic_t wfo_total_failures = ATOMIC_INIT(0);
static atomic_t wfo_total_hangs = ATOMIC_INIT(0);
static atomic_t wfo_total_faults = ATOMIC_INIT(0);
static atomic_t wfo_last_recover_ms = ATOMIC_INIT(0);
static unsigned long wfo_last_recover_jiffies;
static u32 wfo_rec_event;
static u32 wfo_rec_core;
static char wfo_rec_reason[32] = "none";
static char wfo_last_reason[32] = "none";
static bool wfo_hb_seeded[2];
static u32 wfo_last_hb[2];
static u8 wfo_slow_strikes[2];
static u8 wfo_stall_strikes[2];
static bool wfo_genl_registered;

static const struct genl_multicast_group wfo_genl_mcgrps[] = {
	{ .name = RTL9617C_WFO_GENL_MCGRP_EVENTS },
};

static struct genl_family wfo_genl_family = {
	.name = RTL9617C_WFO_GENL_NAME,
	.version = RTL9617C_WFO_GENL_VERSION,
	.maxattr = RTL9617C_WFO_ATTR_MAX,
	.module = THIS_MODULE,
	.mcgrps = wfo_genl_mcgrps,
	.n_mcgrps = ARRAY_SIZE(wfo_genl_mcgrps),
};

static const char *wfo_wdt_state_str(void)
{
	if (atomic_read(&wfo_degraded))
		return "degraded";
	if (atomic_read(&wfo_rec_state) != WFO_REC_IDLE)
		return "recovering";
	return "ok";
}

static const char *wfo_event_name(u32 ev)
{
	switch (ev) {
	case RTL9617C_WFO_EV_HANG:
		return "hang";
	case RTL9617C_WFO_EV_FAULT:
		return "fault";
	case RTL9617C_WFO_EV_RECOVERING:
		return "recovering";
	case RTL9617C_WFO_EV_RECOVERED:
		return "recovered";
	case RTL9617C_WFO_EV_RECOVERY_FAILED:
		return "recovery_failed";
	case RTL9617C_WFO_EV_FATAL:
		return "fatal";
	default:
		return "unspec";
	}
}

/* Must only be called from sleepable process/workqueue context (never IRQ/spinlock). */
static void wfo_notify_event(u32 ev, u32 core, const char *reason,
			     u32 attempt, int err, u32 dur_ms)
{
	struct pe_probe_core_stats st = {};
	const char *rstr = (reason && reason[0]) ? reason : "none";
	bool degraded = !!atomic_read(&wfo_degraded);
	bool rebooting = (ev == RTL9617C_WFO_EV_FATAL &&
			  READ_ONCE(reboot_on_fail) &&
			  strcmp(rstr, "degrade") != 0);
	u32 max_att = READ_ONCE(max_recoveries);
	u32 total_rec = atomic_read(&wfo_total_recoveries);
	char e_event[40], e_core[24], e_reason[64], e_att[28];
	char e_max[28], e_tot[32], e_deg[24], e_err[28], e_dur[32];
	char *envp[10];

	pe_probe_get_core_stats(core < 2 ? core : 0, &st);

	if (wfo_genl_registered) {
		struct sk_buff *skb = genlmsg_new(NLMSG_GOODSIZE, GFP_KERNEL);

		if (skb) {
			void *hdr = genlmsg_put(skb, 0, 0, &wfo_genl_family, 0,
						RTL9617C_WFO_CMD_EVENT);
			if (hdr) {
				if (nla_put_u32(skb, RTL9617C_WFO_ATTR_EVENT, ev) ||
				    nla_put_u32(skb, RTL9617C_WFO_ATTR_CORE, core) ||
				    nla_put_string(skb, RTL9617C_WFO_ATTR_REASON, rstr) ||
				    nla_put_u32(skb, RTL9617C_WFO_ATTR_ATTEMPT, attempt) ||
				    nla_put_u32(skb, RTL9617C_WFO_ATTR_MAX_ATTEMPTS, max_att) ||
				    nla_put_u32(skb, RTL9617C_WFO_ATTR_TOTAL_RECOVERIES, total_rec) ||
				    nla_put_u32(skb, RTL9617C_WFO_ATTR_HEARTBEAT, st.heartbeat) ||
				    nla_put_u32(skb, RTL9617C_WFO_ATTR_EXC_CAUSE, st.exc_cause) ||
				    nla_put_u32(skb, RTL9617C_WFO_ATTR_EXC_EPC, st.exc_epc) ||
				    nla_put_u32(skb, RTL9617C_WFO_ATTR_EXC_BADVADDR, st.exc_badvaddr) ||
				    nla_put_u8(skb, RTL9617C_WFO_ATTR_DEGRADED, degraded ? 1 : 0) ||
				    nla_put_u8(skb, RTL9617C_WFO_ATTR_REBOOTING, rebooting ? 1 : 0) ||
				    nla_put_s32(skb, RTL9617C_WFO_ATTR_ERROR, err) ||
				    nla_put_u32(skb, RTL9617C_WFO_ATTR_DURATION_MS, dur_ms)) {
					genlmsg_cancel(skb, hdr);
					nlmsg_free(skb);
				} else {
					int mret;

					genlmsg_end(skb, hdr);
					mret = genlmsg_multicast(&wfo_genl_family, skb,
								 0, 0, GFP_KERNEL);
					if (mret && mret != -ESRCH)
						pr_debug("rtl9617c-wfo: genl multicast err=%d\n",
							 mret);
				}
			} else {
				nlmsg_free(skb);
			}
		}
	}

	snprintf(e_event, sizeof(e_event), "WFO_EVENT=%s", wfo_event_name(ev));
	if (core == U32_MAX)
		snprintf(e_core, sizeof(e_core), "WFO_CORE=all");
	else
		snprintf(e_core, sizeof(e_core), "WFO_CORE=%u", core);
	snprintf(e_reason, sizeof(e_reason), "WFO_REASON=%s", rstr);
	snprintf(e_att, sizeof(e_att), "WFO_ATTEMPT=%u", attempt);
	snprintf(e_max, sizeof(e_max), "WFO_MAX_ATTEMPTS=%u", max_att);
	snprintf(e_tot, sizeof(e_tot), "WFO_RECOVERIES=%u", total_rec);
	snprintf(e_deg, sizeof(e_deg), "WFO_DEGRADED=%u", degraded ? 1U : 0U);
	snprintf(e_err, sizeof(e_err), "WFO_ERROR=%d", err);
	snprintf(e_dur, sizeof(e_dur), "WFO_DURATION_MS=%u", dur_ms);
	envp[0] = e_event;
	envp[1] = e_core;
	envp[2] = e_reason;
	envp[3] = e_att;
	envp[4] = e_max;
	envp[5] = e_tot;
	envp[6] = e_deg;
	envp[7] = e_err;
	envp[8] = e_dur;
	envp[9] = NULL;
	pe_probe_uevent(core == U32_MAX ? 0 : core, envp);
}

/* Lockless recovery trigger — safe from hard IRQ, sysfs, debugfs, or watchdog. */
static bool wfo_schedule_recovery_ex(u32 event, u32 core, const char *reason,
				     bool reset_attempts, bool degrade)
{
	if (atomic_read(&wfo_stopping) || !wfo_rec_wq)
		return false;
	if (atomic_cmpxchg(&wfo_rec_state, WFO_REC_IDLE, WFO_REC_PENDING) !=
	    WFO_REC_IDLE)
		return false;
	if (reset_attempts) {
		atomic_set(&wfo_degraded, 0);
		atomic_set(&wfo_recover_attempts, 0);
	}
	atomic_set(&wfo_force_degrade, degrade ? 1 : 0);
	WRITE_ONCE(wfo_rec_event, event);
	WRITE_ONCE(wfo_rec_core, core);
	strscpy(wfo_rec_reason, reason ? reason : "unknown",
		sizeof(wfo_rec_reason));
	if (event == RTL9617C_WFO_EV_HANG)
		atomic_inc(&wfo_total_hangs);
	else if (event == RTL9617C_WFO_EV_FAULT)
		atomic_inc(&wfo_total_faults);
	smp_wmb();
	queue_delayed_work(wfo_rec_wq, &wfo_recover_work, 0);
	return true;
}

static bool wfo_schedule_recovery(u32 event, u32 core, const char *reason)
{
	return wfo_schedule_recovery_ex(event, core, reason, false, false);
}

static void wfo_pe_wdt_get_info(struct pe_probe_wdt_info *out)
{
	if (!out)
		return;
	out->state = wfo_wdt_state_str();
	out->recoveries = atomic_read(&wfo_total_recoveries);
	out->failures = atomic_read(&wfo_total_failures);
	out->hangs = atomic_read(&wfo_total_hangs);
	out->faults = atomic_read(&wfo_total_faults);
	out->last_reason = wfo_last_reason;
	out->last_ms = atomic_read(&wfo_last_recover_ms);
}

static void wfo_pe_wdt_request_recover(unsigned int core, const char *reason)
{
	wfo_schedule_recovery_ex(RTL9617C_WFO_EV_RECOVERING,
				 core < 2 ? core : U32_MAX,
				 reason ? reason : "sysfs",
				 true, false);
}

static const struct pe_probe_wdt_ops wfo_pe_wdt_ops = {
	.get_info = wfo_pe_wdt_get_info,
	.request_recover = wfo_pe_wdt_request_recover,
};

static void wfo_watchdog_work_fn(struct work_struct *work)
{
	unsigned int core;

	if (atomic_read(&wfo_stopping))
		return;

	if (!READ_ONCE(pe_watchdog)) {
		WRITE_ONCE(wfo_hb_seeded[0], false);
		WRITE_ONCE(wfo_hb_seeded[1], false);
		WRITE_ONCE(wfo_slow_strikes[0], 0);
		WRITE_ONCE(wfo_slow_strikes[1], 0);
		WRITE_ONCE(wfo_stall_strikes[0], 0);
		WRITE_ONCE(wfo_stall_strikes[1], 0);
		goto rearm;
	}

	if (atomic_read(&wfo_recover_attempts) > 0 &&
	    time_after(jiffies, READ_ONCE(wfo_last_recover_jiffies) + 60UL * HZ))
		atomic_set(&wfo_recover_attempts, 0);

	if (!atomic_read(&wfo_attached_mask) ||
	    atomic_read(&wfo_degraded) ||
	    atomic_read(&wfo_rec_state) != WFO_REC_IDLE)
		goto rearm;

	for (core = 0; core < 2; core++) {
		struct pe_probe_core_stats st = {};
		u32 delta;

		if (pe_probe_get_core_stats(core, &st) || !st.configured) {
			WRITE_ONCE(wfo_hb_seeded[core], false);
			WRITE_ONCE(wfo_slow_strikes[core], 0);
			WRITE_ONCE(wfo_stall_strikes[core], 0);
			continue;
		}
		if (st.fault) {
			pe_probe_report_faults();
			wfo_schedule_recovery(RTL9617C_WFO_EV_FAULT, core,
					      "pe_fault");
			break;
		}
		if (!READ_ONCE(wfo_hb_seeded[core])) {
			WRITE_ONCE(wfo_last_hb[core], st.heartbeat);
			WRITE_ONCE(wfo_hb_seeded[core], true);
			WRITE_ONCE(wfo_slow_strikes[core], 0);
			WRITE_ONCE(wfo_stall_strikes[core], 0);
			continue;
		}
		delta = st.heartbeat - READ_ONCE(wfo_last_hb[core]);
		WRITE_ONCE(wfo_last_hb[core], st.heartbeat);
		if (delta == 0) {
			u8 strikes = READ_ONCE(wfo_stall_strikes[core]) + 1;

			WRITE_ONCE(wfo_stall_strikes[core], strikes);
			pr_warn("rtl9617c-wfo: PE%u heartbeat stalled (hb=%u uptime_ms=%u util=%u/1000 strike=%u/2)\n",
				core, st.heartbeat, st.uptime_ms,
				st.util_permille, strikes);
			if (strikes >= 2) {
				wfo_schedule_recovery(RTL9617C_WFO_EV_HANG,
						      core, "hb_stall");
				break;
			}
		} else if (delta < 5U) {
			u8 strikes = READ_ONCE(wfo_slow_strikes[core]) + 1;

			WRITE_ONCE(wfo_stall_strikes[core], 0);
			WRITE_ONCE(wfo_slow_strikes[core], strikes);
			pr_warn("rtl9617c-wfo: PE%u heartbeat slow (delta=%u hb=%u uptime_ms=%u util=%u/1000 strike=%u/3)\n",
				core, delta, st.heartbeat, st.uptime_ms,
				st.util_permille, strikes);
			if (strikes >= 3) {
				wfo_schedule_recovery(RTL9617C_WFO_EV_HANG,
						      core, "hb_slow");
				break;
			}
		} else {
			WRITE_ONCE(wfo_stall_strikes[core], 0);
			WRITE_ONCE(wfo_slow_strikes[core], 0);
		}
	}

rearm:
	if (!atomic_read(&wfo_stopping) && wfo_rec_wq)
		queue_delayed_work(wfo_rec_wq, &wfo_watchdog_work,
				   msecs_to_jiffies(WFO_WDT_POLL_MS));
}

static void wfo_recover_work_fn(struct work_struct *work)
{
	ktime_t start_kt;
	u32 ev, core, max_att, attempt = 0, dur_ms;
	char reason[32];
	bool force_degrade;
	int ret = -EIO;

	if (atomic_read(&wfo_stopping)) {
		atomic_set(&wfo_rec_state, WFO_REC_IDLE);
		return;
	}

	atomic_set(&wfo_rec_state, WFO_REC_RUNNING);
	smp_rmb();
	ev = READ_ONCE(wfo_rec_event);
	core = READ_ONCE(wfo_rec_core);
	strscpy(reason, wfo_rec_reason, sizeof(reason));
	strscpy(wfo_last_reason, reason, sizeof(wfo_last_reason));
	force_degrade = !!atomic_xchg(&wfo_force_degrade, 0);
	WRITE_ONCE(wfo_hb_seeded[0], false);
	WRITE_ONCE(wfo_hb_seeded[1], false);
	WRITE_ONCE(wfo_slow_strikes[0], 0);
	WRITE_ONCE(wfo_slow_strikes[1], 0);
	WRITE_ONCE(wfo_stall_strikes[0], 0);
	WRITE_ONCE(wfo_stall_strikes[1], 0);

	pr_err("rtl9617c-wfo: PE recovery triggered (event=%s core=%u reason=%s force_degrade=%u)\n",
	       wfo_event_name(ev), core, reason, force_degrade);

	if (ev == RTL9617C_WFO_EV_HANG || ev == RTL9617C_WFO_EV_FAULT)
		wfo_notify_event(ev, core, reason,
				 atomic_read(&wfo_recover_attempts), 0, 0);

	start_kt = ktime_get();
	max_att = READ_ONCE(max_recoveries);

	if (!force_degrade) {
		while (!atomic_read(&wfo_stopping)) {
			unsigned int s;

			attempt = atomic_inc_return(&wfo_recover_attempts);
			if (max_att == 0 || attempt > max_att) {
				atomic_set(&wfo_recover_attempts, max_att);
				break;
			}
			WRITE_ONCE(wfo_last_recover_jiffies, jiffies);
			wfo_notify_event(RTL9617C_WFO_EV_RECOVERING, core,
					 reason, attempt, 0, 0);

			ret = rtl9617c_wfo_recover_backend(&rtl9617c_wfo_ops,
							   true);
			dur_ms = (u32)ktime_to_ms(ktime_sub(ktime_get(),
							    start_kt));
			atomic_set(&wfo_last_recover_ms, dur_ms);
			WRITE_ONCE(wfo_last_recover_jiffies, jiffies);

			if (ret == -ENODEV || atomic_read(&wfo_stopping)) {
				atomic_set(&wfo_rec_state, WFO_REC_IDLE);
				return;
			}
			if (!ret) {
				atomic_inc(&wfo_total_recoveries);
				WRITE_ONCE(wfo_hb_seeded[0], false);
				WRITE_ONCE(wfo_hb_seeded[1], false);
				WRITE_ONCE(wfo_slow_strikes[0], 0);
				WRITE_ONCE(wfo_slow_strikes[1], 0);
				WRITE_ONCE(wfo_stall_strikes[0], 0);
				WRITE_ONCE(wfo_stall_strikes[1], 0);
				pr_info("rtl9617c-wfo: PE recovery succeeded (attempt=%u/%u dur=%ums reason=%s)\n",
					attempt, max_att, dur_ms, reason);
				wfo_notify_event(RTL9617C_WFO_EV_RECOVERED,
						 core, reason, attempt, 0,
						 dur_ms);
				atomic_set(&wfo_rec_state, WFO_REC_IDLE);
				return;
			}

			atomic_inc(&wfo_total_failures);
			pr_err("rtl9617c-wfo: PE recovery attempt %u/%u failed (%d)\n",
			       attempt, max_att, ret);
			wfo_notify_event(RTL9617C_WFO_EV_RECOVERY_FAILED, core,
					 reason, attempt, ret, dur_ms);

			if (attempt >= max_att)
				break;
			for (s = 0; s < 10 && !atomic_read(&wfo_stopping); s++)
				msleep(50);
		}
	}

	if (atomic_read(&wfo_stopping)) {
		atomic_set(&wfo_rec_state, WFO_REC_IDLE);
		return;
	}

	atomic_set(&wfo_degraded, 1);
	rtl9617c_wfo_recover_backend(&rtl9617c_wfo_ops, false);
	dur_ms = (u32)ktime_to_ms(ktime_sub(ktime_get(), start_kt));
	atomic_set(&wfo_last_recover_ms, dur_ms);
	WRITE_ONCE(wfo_last_recover_jiffies, jiffies);
	pr_err("rtl9617c-wfo: PE WFO degraded to host CPU fallback (reason=%s err=%d dur=%ums)\n",
	       reason, force_degrade ? 0 : ret, dur_ms);
	wfo_notify_event(RTL9617C_WFO_EV_FATAL, core, reason, attempt,
			 force_degrade ? 0 : ret, dur_ms);
	atomic_set(&wfo_rec_state, WFO_REC_IDLE);

	if (!force_degrade && READ_ONCE(reboot_on_fail) &&
	    !atomic_read(&wfo_stopping)) {
		pr_emerg("rtl9617c-wfo: reboot_on_fail=1, triggering orderly_reboot()\n");
		msleep(500);
		if (!atomic_read(&wfo_stopping))
			orderly_reboot();
	}
}

/* Shared dual-radio SOFT1 (event) / SOFT0 (fault) interrupt controller */
static DEFINE_MUTEX(wfo_event_lock);
static void __iomem *wfo_event_soft;
static unsigned int wfo_event_irq;
static unsigned int wfo_fault_irq;
static struct wfo_pe *wfo_event_radios[2];
static u64 wfo_event_irqs;
static u64 wfo_fault_irqs;

static irqreturn_t wfo_fault_interrupt(int irq, void *context)
{
	unsigned int slot, fault_mask;

	writel(0, wfo_event_soft + 4);
	readl(wfo_event_soft + 4);
	wfo_fault_irqs++;
	fault_mask = pe_probe_report_faults();
	for (slot = 0; slot < 2; slot++) {
		struct wfo_pe *pe = READ_ONCE(wfo_event_radios[slot]);

		if (pe)
			wake_up_all(&pe->wait);
	}
	if (fault_mask) {
		if (READ_ONCE(pe_watchdog))
			wfo_schedule_recovery(RTL9617C_WFO_EV_FAULT,
					      ffs(fault_mask) - 1,
					      "soft0_fault");
		else
			atomic_inc(&wfo_total_faults);
	}
	return IRQ_HANDLED;
}

static bool wfo_rx_event_ack(struct wfo_pe *pe)
{
	u32 gen, ack;

	if (!READ_ONCE(pe->rx_owned) || !pe->rx.memory)
		return false;
	gen = pe_rx_mb_read(pe, 276);
	ack = pe_rx_mb_read(pe, 264);
	if (gen == ack)
		return false;
	pe_rx_mb_write(pe, 264, gen);
	dma_wmb();
	return true;
}

static irqreturn_t wfo_event_interrupt(int irq, void *context)
{
	unsigned int slot;

	writel(0, wfo_event_soft);
	readl(wfo_event_soft);
	dma_rmb();
	wfo_event_irqs++;
	for (slot = 0; slot < 2; slot++) {
		struct wfo_pe *pe = READ_ONCE(wfo_event_radios[slot]);
		bool rx_event, tx_event;
		u32 gen, ack;

		if (!pe || !pe->tx.memory)
			continue;
		gen = pe_tx_mb_read(pe, 276);
		ack = pe_tx_mb_read(pe, 264);
		tx_event = gen != ack;
		if (tx_event) {
			pe_tx_mb_write(pe, 264, gen);
			dma_wmb();
		}
		rx_event = wfo_rx_event_ack(pe);
		if (rx_event || tx_event) {
			if (wq_has_sleeper(&pe->wait))
				wake_up_all(&pe->wait);
			wfo_pe_wake(pe);
		}
		if (tx_event && READ_ONCE(pe->running)) {
			u32 ni_sent = pe_tx_mb_read(pe, 112);
			u32 ps_buf = pe_tx_mb_read(pe, 260);

			if (ni_sent != pe->ps_ni_sent_seen ||
			    ps_buf != pe->ps_buffered_seen) {
				pe->ps_ni_sent_seen = ni_sent;
				pe->ps_buffered_seen = ps_buf;
				queue_work_on(wfo_work_cpu(), system_wq,
					      &pe->ps_work);
			}
		}
	}
	return IRQ_HANDLED;
}

static void wfo_event_release(struct wfo_pe *pe)
{
	unsigned int slot;

	mutex_lock(&wfo_event_lock);
	if (!wfo_event_soft || wfo_event_radios[pe->slot] != pe)
		goto unlock;
	if (pe->tx.memory)
		pe_tx_mb_write(pe, 256, 0);
	if (pe->rx.memory)
		pe_rx_mb_write(pe, 256, 0);
	dma_wmb();
	WRITE_ONCE(wfo_event_radios[pe->slot], NULL);
	synchronize_irq(wfo_event_irq);
	synchronize_irq(wfo_fault_irq);
	for (slot = 0; slot < 2; slot++)
		if (wfo_event_radios[slot])
			goto unlock;
	pe_probe_fault_notify(0);
	disable_irq(wfo_fault_irq);
	writel(0, wfo_event_soft + 4);
	free_irq(wfo_fault_irq, wfo_event_radios);
	disable_irq(wfo_event_irq);
	writel(0, wfo_event_soft);
	free_irq(wfo_event_irq, wfo_event_radios);
	iounmap(wfo_event_soft);
	wfo_event_soft = NULL;
unlock:
	mutex_unlock(&wfo_event_lock);
}

static int wfo_event_prepare(struct wfo_pe *pe)
{
	struct device_node *node;
	struct irq_domain *domain;
	u32 count;
	int ret = 0;

	mutex_lock(&wfo_event_lock);
	if (!wfo_event_soft) {
		node = of_find_node_by_path("/soc/interrupt-controller@f4329004");
		if (!node) {
			ret = -ENODEV;
			goto unlock;
		}
		domain = irq_find_host(node);
		of_node_put(node);
		if (!domain) {
			ret = -ENODEV;
			goto unlock;
		}
		wfo_event_irq = irq_create_mapping(domain, 1);
		if (!wfo_event_irq) {
			ret = -ENODEV;
			goto unlock;
		}
		wfo_fault_irq = irq_create_mapping(domain, 0);
		if (!wfo_fault_irq) {
			ret = -ENODEV;
			goto unlock;
		}
		wfo_event_soft = ioremap(0xf4329014, 8);
		if (!wfo_event_soft) {
			ret = -ENOMEM;
			goto unlock;
		}
		if (readl(wfo_event_soft) || readl(wfo_event_soft + 4)) {
			ret = -EBUSY;
			goto unmap;
		}
		ret = request_irq(wfo_event_irq, wfo_event_interrupt,
				  IRQF_NO_AUTOEN, "rtl9617c-wfo-event",
				  wfo_event_radios);
		if (ret)
			goto unmap;
		ret = request_irq(wfo_fault_irq, wfo_fault_interrupt,
				  IRQF_NO_AUTOEN, "rtl9617c-wfo-fault",
				  wfo_event_radios);
		if (ret) {
			free_irq(wfo_event_irq, wfo_event_radios);
			goto unmap;
		}
		enable_irq(wfo_fault_irq);
		enable_irq(wfo_event_irq);
		pe_probe_fault_notify(WFO_PE_SOFTIRQ_FAULT);
	}
	WRITE_ONCE(wfo_event_radios[pe->slot], pe);
	count = pe_tx_mb_read(pe, 268);
	pe_tx_mb_write(pe, 260, 0);
	pe_tx_mb_write(pe, 264, count);
	pe_tx_mb_write(pe, 276, count);
	pe_tx_mb_write(pe, 256, WFO_PE_SOFTIRQ_EVENT);
	dma_wmb();
	goto unlock;
unmap:
	iounmap(wfo_event_soft);
	wfo_event_soft = NULL;
unlock:
	mutex_unlock(&wfo_event_lock);
	return ret;
}

static struct device *wfo_ni_device(void)
{
#if IS_ENABLED(CONFIG_RTL9617C_WIFI)
	struct platform_device *pdev;
	struct device_node *np;

	np = of_find_compatible_node(NULL, NULL, "realtek,rtl9617c-ni");
	if (!np)
		return NULL;
	pdev = of_find_device_by_node(np);
	of_node_put(np);
	if (!pdev)
		return NULL;
	if (!device_is_bound(&pdev->dev) || !dev_get_drvdata(&pdev->dev)) {
		put_device(&pdev->dev);
		return NULL;
	}
	return &pdev->dev;
#else
	return NULL;
#endif
}

static int wfo_ni_wifi_id(struct wfo_pe *pe, struct net_device *netdev)
{
#if IS_ENABLED(CONFIG_RTL9617C_WIFI)
	if (!pe->ni_dev || !pe->ni_active || !netdev)
		return -ENODEV;
	return rtl9617c_ni_wifi_id(pe->ni_dev, netdev);
#else
	return -ENODEV;
#endif
}

static void wfo_rx_ingress_pause(struct wfo_pe *pe)
{
	u32 func_en;

	if (pe->rx_ingress_paused)
		return;
	func_en = wfo_read32(pe, R_AX_CMAC_FUNC_EN);
	if (func_en == 0xffffffffU || func_en == 0xeaeaeaeaU ||
	    !(func_en & B_AX_CMAC_EN))
		return;
	pe->saved_ctrl_fltr = wfo_read32(pe, R_AX_CTRL_FLTR);
	pe->saved_mgnt_fltr = wfo_read32(pe, R_AX_MGNT_FLTR);
	pe->saved_data_fltr = wfo_read32(pe, R_AX_DATA_FLTR);
	pe->saved_ppdu_stat = wfo_read32(pe, R_AX_PPDU_STAT);
	wfo_write32(pe, R_AX_CTRL_FLTR, 0);
	wfo_write32(pe, R_AX_MGNT_FLTR, 0);
	wfo_write32(pe, R_AX_DATA_FLTR, 0);
	wfo_write32_clr(pe, R_AX_PPDU_STAT, B_AX_PPDU_STAT_RPT_EN);
	pe->rx_ingress_paused = true;
	/* Let any frame already past RMAC filter drain while RXDMA is live. */
	usleep_range(100, 200);
}

static void wfo_rx_ingress_restore(struct wfo_pe *pe)
{
	u32 func_en;

	if (!pe->rx_ingress_paused)
		return;
	pe->rx_ingress_paused = false;
	func_en = wfo_read32(pe, R_AX_CMAC_FUNC_EN);
	if (func_en == 0xffffffffU || func_en == 0xeaeaeaeaU ||
	    !(func_en & B_AX_CMAC_EN))
		return;
	wfo_write32(pe, R_AX_CTRL_FLTR, pe->saved_ctrl_fltr);
	wfo_write32(pe, R_AX_MGNT_FLTR, pe->saved_mgnt_fltr);
	wfo_write32(pe, R_AX_DATA_FLTR, pe->saved_data_fltr);
	wfo_write32(pe, R_AX_PPDU_STAT, pe->saved_ppdu_stat);
}

static void wfo_dma_pause(struct wfo_pe *pe)
{
	u32 last;
	int ret;

	/*
	 * Suppress CMAC RX ingress (MPDUs + PPDU status reports) before
	 * stopping HAXI RXDMA so air traffic cannot overflow CMAC DMA TOP /
	 * DMAC PLE and trigger B_AX_DMA_TOP_ERR_IND + L1 SER during ring
	 * handovers or recovery windows.
	 */
	wfo_rx_ingress_pause(pe);

	/*
	 * Stop all V1 TX data channels (leaving CH12 H2C alone) and disable
	 * RXDMA cleanly, then poll DMA_BUSY1/2/3 idle before disabling TXHCI.
	 * Never assert B_AX_STOP_AXI_MST on a live V1 HAXIDMA radio.
	 */
	wfo_write32_set(pe, R_AX_HAXI_DMA_STOP1, WFO_HAXI_TX_STOP1_MASK);
	wfo_write32_set(pe, R_AX_HAXI_DMA_STOP2, B_AX_TX_STOP2_ALL);
	wfo_write32_clr(pe, R_AX_HAXI_INIT_CFG1, B_AX_RXHCI_EN_V1);

	ret = read_poll_timeout(wfo_read32, last,
				!(last & WFO_HAXI_TX_STOP1_MASK),
				10, 100000, false, pe, R_AX_HAXI_DMA_BUSY1);
	if (ret) {
		dev_warn(pe->host_dma_dev,
			 "wfo radio%u TX DMA1 pause timed out (busy1=0x%08x)\n",
			 pe->slot, last);
		usleep_range(1000, 2000);
	}
	ret = read_poll_timeout(wfo_read32, last,
				!(last & B_AX_TX_BUSY2_ALL),
				10, 100000, false, pe, R_AX_HAXI_DMA_BUSY2);
	if (ret) {
		dev_warn(pe->host_dma_dev,
			 "wfo radio%u TX DMA2 pause timed out (busy2=0x%08x)\n",
			 pe->slot, last);
		usleep_range(1000, 2000);
	}
	ret = read_poll_timeout(wfo_read32, last,
				!(last & (B_AX_RXQ_BUSY | B_AX_RPQ_BUSY)),
				10, 100000, false, pe, R_AX_HAXI_DMA_BUSY3);
	if (ret) {
		dev_warn(pe->host_dma_dev,
			 "wfo radio%u RX DMA pause timed out (busy3=0x%08x)\n",
			 pe->slot, last);
		usleep_range(1000, 2000);
	}

	wfo_write32_clr(pe, R_AX_HAXI_INIT_CFG1, B_AX_TXHCI_EN_V1);
	read_poll_timeout(wfo_read32, last, !(last & B_AX_CH12_BUSY),
			  10, 10000, false, pe, R_AX_HAXI_DMA_BUSY1);
}

static void wfo_dma_resume(struct wfo_pe *pe)
{
	wfo_write32_clr(pe, R_AX_HAXI_INIT_CFG1, B_AX_STOP_AXI_MST);
	wfo_write32_clr(pe, R_AX_HAXI_DMA_STOP1, WFO_HAXI_TX_STOP1_MASK);
	wfo_write32_clr(pe, R_AX_HAXI_DMA_STOP2, B_AX_TX_STOP2_ALL);
	wfo_write32_set(pe, R_AX_HAXI_INIT_CFG1,
			B_AX_TXHCI_EN_V1 | B_AX_RXHCI_EN_V1);
	wfo_rx_ingress_restore(pe);
}

static int wfo_rx_configure(struct wfo_pe *pe)
{
	u32 last;
	int ret, i;

	ret = read_poll_timeout(wfo_read32, last, !(last & 3), 10, 100000,
				false, pe, R_AX_HAXI_DMA_BUSY3);
	if (ret)
		return ret;
	wfo_write32(pe, R_AX_RXBD_RWPTR_CLR_V1, 3);
	for (i = 0; i < 2; i++) {
		u32 desa = i ? lower_32_bits(pe->rpq_descriptors_dma) :
			       lower_32_bits(pe->rx_descriptors_dma);

		ret = read_poll_timeout(wfo_read32, last, !(last & 0x3ff03ff),
					10, 100000, false, pe,
					R_AX_RXQ_RXBD_IDX_V1 + i * 4);
		if (ret)
			return ret;
		wfo_write16(pe, R_AX_RXQ_RXBD_NUM_V1 + i * 2,
			    WFO_PE_RX_ENTRIES);
		wfo_write32(pe, R_AX_RXQ_RXBD_DESA_L_V1 + i * 8,
			    desa | 0x80000000U);
		wfo_write32(pe, R_AX_RXQ_RXBD_DESA_H_V1 + i * 8, 0);
	}
	wfo_write32_set(pe, R_AX_HAXI_INIT_CFG1, B_AX_RST_BDRAM);
	ret = read_poll_timeout(wfo_read32, last, !(last & B_AX_RST_BDRAM),
				50, 500000, false, pe, R_AX_HAXI_INIT_CFG1);
	if (ret)
		return ret;
	pe->rx_consumer = 0;
	pe->rx_tag = 0;
	pe->rpq_consumer = 0;
	pe->rpq_tag = 0;
	return 0;
}

static int wfo_tx_hw_configure(struct wfo_pe *pe)
{
	u32 last;
	int ret, ring;

	wfo_write32_set(pe, R_AX_HAXI_DMA_STOP1,
			GENMASK(11, 8) | BIT(16) | BIT(17));
	ret = read_poll_timeout(wfo_read32, last,
				!(last & (GENMASK(11, 8) | BIT(16) | BIT(17))),
				10, 100000, false, pe, R_AX_HAXI_DMA_BUSY1);
	if (ret)
		return ret;
	wfo_write32(pe, R_AX_TXBD_RWPTR_CLR1,
		    GENMASK(3, 0) | BIT(8) | BIT(9));
	for (ring = 0; ring < 6; ring++) {
		unsigned int channel = wfo_pe_tx_channels[ring];

		ret = read_poll_timeout(wfo_read32, last, !(last & 0x3ff03ff),
					10, 100000, false, pe,
					wfo_pe_tx_indices[ring]);
		if (ret)
			return ret;
		wfo_write32(pe, wfo_pe_tx_desa[ring],
			    lower_32_bits(pe->tx_ring_dma +
					  ring * WFO_PE_TX_ENTRIES * 8) |
			    0x80000000U);
		wfo_write32(pe, wfo_pe_tx_desa[ring] + 4, 0);
		wfo_write16(pe, wfo_pe_tx_numbers[ring], WFO_PE_TX_ENTRIES);
		wfo_write32(pe, wfo_pe_tx_bdram[ring],
			    channel * 5 | (5U << 8) |
			    ((channel < 8 ? 2U : 1U) << 16));
		pe->tx_producer_ring[ring] = 0;
	}
	return 0;
}

static bool wfo_dma_in_kseg1(dma_addr_t dma, size_t len)
{
	u64 end = (u64)dma + len;

	return end >= (u64)dma && end <= 0x20000000ULL;
}

static void wfo_peer_netdev_set(struct wfo_pe *pe, unsigned int macid,
				struct net_device *ndev)
{
	struct net_device *old;
	unsigned long flags;

	if (macid >= RTL9617C_WFO_MAX_MACIDS)
		return;
	if (ndev)
		dev_hold(ndev);
	spin_lock_irqsave(&pe->lock, flags);
	old = pe->peer_netdev[macid];
	pe->peer_netdev[macid] = ndev;
	spin_unlock_irqrestore(&pe->lock, flags);
	if (old)
		dev_put(old);
}

static struct net_device *wfo_peer_netdev_get(struct wfo_pe *pe,
					      unsigned int macid)
{
	struct net_device *ndev;
	unsigned long flags;

	if (macid >= RTL9617C_WFO_MAX_MACIDS)
		return NULL;
	spin_lock_irqsave(&pe->lock, flags);
	ndev = pe->peer_netdev[macid];
	if (ndev)
		dev_hold(ndev);
	spin_unlock_irqrestore(&pe->lock, flags);
	return ndev;
}

static void wfo_peer_netdev_clear_all(struct wfo_pe *pe)
{
	unsigned int macid;

	for (macid = 0; macid < RTL9617C_WFO_MAX_MACIDS; macid++)
		wfo_peer_netdev_set(pe, macid, NULL);
}

static void wfo_uplink_states_free(struct wfo_pe *pe, bool dma_safe)
{
	void *u;
	dma_addr_t u_dma;
	unsigned long flags;

	mutex_lock(&pe->uplink_lock);
	spin_lock_irqsave(&pe->lock, flags);
	u = pe->uplink_states;
	u_dma = pe->uplink_states_dma;
	pe->uplink_states = NULL;
	pe->uplink_states_dma = 0;
	spin_unlock_irqrestore(&pe->lock, flags);
	mutex_unlock(&pe->uplink_lock);

	if (u && dma_safe)
		dma_free_coherent(pe->dma_device, SZ_128K, u, u_dma);
}

static void wfo_tx_dma_free(struct wfo_pe *pe)
{
	if (pe->tx_headers)
		dma_free_coherent(pe->dma_device, WFO_PE_TX_HEADERS,
				  pe->tx_headers, pe->tx_headers_dma);
	if (pe->tx_pages)
		dma_free_coherent(pe->dma_device, WFO_PE_TX_WD_BYTES,
				  pe->tx_pages, pe->tx_pages_dma);
	if (pe->tx_ring)
		dma_free_coherent(pe->dma_device, WFO_PE_TX_RING_BYTES,
				  pe->tx_ring, pe->tx_ring_dma);
	pe->tx_headers = NULL;
	pe->tx_pages = NULL;
	pe->tx_ring = NULL;
}

static int wfo_tx_dma_alloc(struct wfo_pe *pe)
{
	pe->tx_ring = dma_alloc_coherent(pe->dma_device, WFO_PE_TX_RING_BYTES,
					 &pe->tx_ring_dma, GFP_KERNEL);
	pe->tx_pages = dma_alloc_coherent(pe->dma_device, WFO_PE_TX_WD_BYTES,
					  &pe->tx_pages_dma, GFP_KERNEL);
	pe->tx_headers = dma_alloc_coherent(pe->dma_device, WFO_PE_TX_HEADERS,
					    &pe->tx_headers_dma, GFP_KERNEL);
	if (!pe->tx_ring || !pe->tx_pages || !pe->tx_headers ||
	    !wfo_dma_in_kseg1(pe->tx_ring_dma, WFO_PE_TX_RING_BYTES) ||
	    !wfo_dma_in_kseg1(pe->tx_pages_dma, WFO_PE_TX_WD_BYTES) ||
	    !wfo_dma_in_kseg1(pe->tx_headers_dma, WFO_PE_TX_HEADERS)) {
		wfo_tx_dma_free(pe);
		return -ENOMEM;
	}
	memset(pe->tx_ring, 0, WFO_PE_TX_RING_BYTES);
	memset(pe->tx_pages, 0, WFO_PE_TX_WD_BYTES);
	memset(pe->tx_headers, 0, WFO_PE_TX_HEADERS);
	return 0;
}

static int wfo_rx_buffer_alloc(struct wfo_pe *pe, unsigned int bytes,
			       struct wfo_pe_rx_payload *payload)
{
	struct sk_buff *skb = alloc_skb(bytes + NET_SKB_PAD, GFP_KERNEL);
	dma_addr_t dma;

	if (!skb)
		return -ENOMEM;
	skb_reserve(skb, NET_SKB_PAD);
	put_unaligned_le32(0, skb->data);
	dma = dma_map_single(pe->dma_device, skb->data, bytes,
			     DMA_BIDIRECTIONAL);
	if (dma_mapping_error(pe->dma_device, dma)) {
		kfree_skb(skb);
		return -EIO;
	}
	if (!wfo_dma_in_kseg1(dma, bytes)) {
		dma_unmap_single(pe->dma_device, dma, bytes, DMA_BIDIRECTIONAL);
		kfree_skb(skb);
		return -ENOMEM;
	}
	payload->data = skb->data;
	payload->dma = dma;
	payload->skb = skb;
	return 0;
}

static void wfo_rx_buffers_free(struct wfo_pe *pe)
{
	unsigned int id;

	if (pe->payloads) {
		for (id = 0; id < WFO_PE_RX_BUFFERS; id++)
			if (pe->payloads[id].skb) {
				dma_unmap_single(pe->dma_device,
						 pe->payloads[id].dma,
						 WFO_PE_RX_BUFFER_BYTES,
						 DMA_BIDIRECTIONAL);
				dev_kfree_skb_any(pe->payloads[id].skb);
			}
	}
	kfree(pe->payloads);
	pe->payloads = NULL;
	if (pe->rx_addresses)
		dma_free_coherent(pe->dma_device,
				  WFO_PE_RX_BUFFERS * sizeof(u32),
				  pe->rx_addresses, pe->rx_addresses_dma);
	if (pe->rx_descriptors)
		dma_free_coherent(pe->dma_device, WFO_PE_RX_ENTRIES * 8,
				  pe->rx_descriptors, pe->rx_descriptors_dma);
	if (pe->rpq_descriptors)
		dma_free_coherent(pe->dma_device, WFO_PE_RX_ENTRIES * 8,
				  pe->rpq_descriptors, pe->rpq_descriptors_dma);
	if (pe->rpq_buffers)
		dma_free_coherent(pe->dma_device, WFO_PE_FORWARD_BYTES,
				  pe->rpq_buffers, pe->rpq_buffers_dma);
	pe->rx_addresses = NULL;
	pe->rx_descriptors = NULL;
	pe->rpq_descriptors = NULL;
	pe->rpq_buffers = NULL;
}

static int wfo_rx_buffers_alloc(struct wfo_pe *pe)
{
	unsigned int id;
	int ret;

	pe->payloads = kcalloc(WFO_PE_RX_BUFFERS, sizeof(*pe->payloads),
			       GFP_KERNEL);
	if (!pe->payloads)
		return -ENOMEM;
	pe->rx_addresses = dma_alloc_coherent(pe->dma_device,
					      WFO_PE_RX_BUFFERS * sizeof(u32),
					      &pe->rx_addresses_dma,
					      GFP_KERNEL);
	pe->rx_descriptors = dma_alloc_coherent(pe->dma_device,
						WFO_PE_RX_ENTRIES * 8,
						&pe->rx_descriptors_dma,
						GFP_KERNEL);
	pe->rpq_descriptors = dma_alloc_coherent(pe->dma_device,
						 WFO_PE_RX_ENTRIES * 8,
						 &pe->rpq_descriptors_dma,
						 GFP_KERNEL);
	pe->rpq_buffers = dma_alloc_coherent(pe->dma_device,
					     WFO_PE_FORWARD_BYTES,
					     &pe->rpq_buffers_dma,
					     GFP_KERNEL);
	if (!pe->rx_addresses || !pe->rx_descriptors ||
	    !pe->rpq_descriptors || !pe->rpq_buffers ||
	    !wfo_dma_in_kseg1(pe->rx_addresses_dma,
			      WFO_PE_RX_BUFFERS * sizeof(u32)) ||
	    !wfo_dma_in_kseg1(pe->rx_descriptors_dma, WFO_PE_RX_ENTRIES * 8) ||
	    !wfo_dma_in_kseg1(pe->rpq_descriptors_dma, WFO_PE_RX_ENTRIES * 8) ||
	    !wfo_dma_in_kseg1(pe->rpq_buffers_dma, WFO_PE_FORWARD_BYTES)) {
		wfo_rx_buffers_free(pe);
		return -ENOMEM;
	}
	memset(pe->rpq_buffers, 0, WFO_PE_FORWARD_BYTES);
	for (id = 0; id < WFO_PE_RX_BUFFERS; id++) {
		ret = wfo_rx_buffer_alloc(pe, WFO_PE_RX_BUFFER_BYTES,
					  &pe->payloads[id]);
		if (ret) {
			wfo_rx_buffers_free(pe);
			return ret;
		}
		pe->rx_addresses[id] = cpu_to_le32(pe->payloads[id].dma);
	}
	for (id = 0; id < WFO_PE_RX_ENTRIES; id++) {
		u8 *rx_entry = pe->rx_descriptors + id * 8;
		u8 *rpq_entry = pe->rpq_descriptors + id * 8;

		put_unaligned_le32(WFO_PE_RX_BUFFER_BYTES, rx_entry);
		put_unaligned_le32(lower_32_bits(pe->payloads[id].dma),
				   rx_entry + 4);
		pe->rx_slot_ids[id] = id;

		put_unaligned_le32(WFO_PE_RPQ_BUFFER_BYTES, rpq_entry);
		put_unaligned_le32(lower_32_bits(pe->rpq_buffers_dma +
						 id * WFO_PE_RPQ_BUFFER_BYTES),
				   rpq_entry + 4);
	}
	dma_wmb();
	return 0;
}

static inline u32 wfo_peer_hdr_bytes(const struct wfo_pe *pe, unsigned int macid)
{
	if (READ_ONCE(pe->peer_a4[macid]))
		return pe->peer_qos[macid] ? 32U : 30U;
	return pe->peer_qos[macid] ? 26U : 24U;
}

static inline bool wfo_peer_dl_allowed(const struct wfo_pe *pe, unsigned int macid)
{
	u8 mode = READ_ONCE(pe->sta_ctrl[macid].offload_mode);

	return mode == WFO_STA_OFFLOAD_BOTH || mode == WFO_STA_OFFLOAD_DL;
}

static inline bool wfo_peer_ul_allowed(const struct wfo_pe *pe, unsigned int macid)
{
	u8 mode = READ_ONCE(pe->sta_ctrl[macid].offload_mode);

	return mode == WFO_STA_OFFLOAD_BOTH || mode == WFO_STA_OFFLOAD_UL;
}

static void wfo_a4_wid_set(struct wfo_pe *pe, u32 wid, u32 macid)
{
	if (!pe->tx.memory || !wid || wid >= 64U)
		return;
	put_unaligned_le32(macid, pe->tx.memory + RTL_AX_TX_WIFI_A4_MACID + wid * 4);
	dma_wmb();
}

static void wfo_a4_wid_clear_macid(struct wfo_pe *pe, unsigned int macid)
{
	unsigned int w;

	if (!pe->tx.memory || !macid)
		return;
	for (w = 1; w < 64U; w++) {
		if (get_unaligned_le32(pe->tx.memory + RTL_AX_TX_WIFI_A4_MACID + w * 4) ==
		    macid)
			put_unaligned_le32(0, pe->tx.memory +
					      RTL_AX_TX_WIFI_A4_MACID + w * 4);
	}
	dma_wmb();
}

static void wfo_a4_db_write_slot_locked(struct wfo_pe *pe, unsigned int idx)
{
	struct wfo_a4_shadow *s;
	u8 *hw;
	u32 mac_lo, mac_hi16;

	lockdep_assert_held(&pe->lock);
	if (!pe->tx.memory || idx >= RTL_AX_A4_ENTRIES)
		return;
	s = &pe->a4_db[idx];
	hw = pe->tx.memory + RTL_AX_A4_DB + idx * sizeof(struct rtl_ax_a4_entry);

	/* Clear VALID first so PE0/PE1 never observe a torn entry. */
	put_unaligned_le32(0, hw + 4);
	dma_wmb();
	if (!s->valid) {
		put_unaligned_le32(0, hw + 0);
		put_unaligned_le32(0, hw + 8);
		put_unaligned_le32(0, hw + 12);
		dma_wmb();
		return;
	}
	mac_lo = rtl_ax_a4_mac_lo(s->mac);
	mac_hi16 = rtl_ax_a4_mac_hi16(s->mac);
	put_unaligned_le32(mac_lo, hw + 0);
	put_unaligned_le32(0, hw + 8);
	put_unaligned_le32(0, hw + 12);
	dma_wmb();
	put_unaligned_le32(rtl_ax_a4_make_hi(mac_hi16, s->macid), hw + 4);
	dma_wmb();
}

static void wfo_a4_db_upsert_locked(struct wfo_pe *pe, const u8 *mac, u8 macid)
{
	unsigned int base, i, slot = RTL_AX_A4_ENTRIES;
	u32 mac_lo, mac_hi16;

	lockdep_assert_held(&pe->lock);
	if (!mac || !is_valid_ether_addr(mac) || !macid ||
	    macid >= RTL9617C_WFO_MAX_MACIDS)
		return;

	mac_lo = rtl_ax_a4_mac_lo(mac);
	mac_hi16 = rtl_ax_a4_mac_hi16(mac);
	base = rtl_ax_a4_bucket(mac_lo, mac_hi16);

	for (i = 0; i < RTL_AX_A4_WAYS; i++) {
		struct wfo_a4_shadow *s = &pe->a4_db[base + i];

		if (s->valid && ether_addr_equal(s->mac, mac)) {
			s->last_active = jiffies;
			if (s->macid == macid)
				return;
			s->macid = macid;
			s->last_rx_hits = 0;
			s->last_tx_hits = 0;
			wfo_a4_db_write_slot_locked(pe, base + i);
			return;
		}
		if (!s->valid && slot == RTL_AX_A4_ENTRIES)
			slot = base + i;
	}

	if (slot == RTL_AX_A4_ENTRIES) {
		/* Evict least recently active way in this bucket */
		slot = base;
		for (i = 1; i < RTL_AX_A4_WAYS; i++) {
			if (time_before(pe->a4_db[base + i].last_active,
					pe->a4_db[slot].last_active))
				slot = base + i;
		}
	} else {
		pe->a4_entries++;
	}

	ether_addr_copy(pe->a4_db[slot].mac, mac);
	pe->a4_db[slot].macid = macid;
	pe->a4_db[slot].valid = true;
	pe->a4_db[slot].last_rx_hits = 0;
	pe->a4_db[slot].last_tx_hits = 0;
	pe->a4_db[slot].last_active = jiffies;
	wfo_a4_db_write_slot_locked(pe, slot);
}

static void wfo_a4_db_del_locked(struct wfo_pe *pe, const u8 *mac, u8 macid)
{
	unsigned int base, i;
	u32 mac_lo, mac_hi16;

	lockdep_assert_held(&pe->lock);
	if (!mac || !is_valid_ether_addr(mac))
		return;

	mac_lo = rtl_ax_a4_mac_lo(mac);
	mac_hi16 = rtl_ax_a4_mac_hi16(mac);
	base = rtl_ax_a4_bucket(mac_lo, mac_hi16);

	for (i = 0; i < RTL_AX_A4_WAYS; i++) {
		struct wfo_a4_shadow *s = &pe->a4_db[base + i];

		if (!s->valid || !ether_addr_equal(s->mac, mac))
			continue;
		if (macid && s->macid != macid)
			continue;
		s->valid = false;
		s->macid = 0;
		s->last_rx_hits = 0;
		s->last_tx_hits = 0;
		if (pe->a4_entries)
			pe->a4_entries--;
		wfo_a4_db_write_slot_locked(pe, base + i);
		return;
	}
}

static void wfo_a4_db_flush_macid_locked(struct wfo_pe *pe, unsigned int macid)
{
	unsigned int i;

	lockdep_assert_held(&pe->lock);
	for (i = 0; i < RTL_AX_A4_ENTRIES; i++) {
		struct wfo_a4_shadow *s = &pe->a4_db[i];

		if (!s->valid)
			continue;
		if (macid && s->macid != macid)
			continue;
		s->valid = false;
		s->macid = 0;
		s->last_rx_hits = 0;
		s->last_tx_hits = 0;
		if (pe->a4_entries)
			pe->a4_entries--;
		wfo_a4_db_write_slot_locked(pe, i);
	}
}

static void wfo_a4_db_flush_macid(struct wfo_pe *pe, unsigned int macid)
{
	unsigned long flags;

	spin_lock_irqsave(&pe->lock, flags);
	wfo_a4_db_flush_macid_locked(pe, macid);
	spin_unlock_irqrestore(&pe->lock, flags);
}

static void wfo_a4_replay_all(struct wfo_pe *pe)
{
	unsigned long flags;
	unsigned int i;
	u16 count = 0;

	spin_lock_irqsave(&pe->lock, flags);
	for (i = 0; i < RTL_AX_A4_ENTRIES; i++) {
		struct wfo_a4_shadow *s = &pe->a4_db[i];

		if (!s->valid)
			continue;
		if (!s->macid || s->macid >= RTL9617C_WFO_MAX_MACIDS ||
		    !pe->peer_a4[s->macid] || !pe->peer_is_sta[s->macid]) {
			s->valid = false;
			s->macid = 0;
			continue;
		}
		s->last_rx_hits = 0;
		s->last_tx_hits = 0;
		s->last_active = jiffies;
		wfo_a4_db_write_slot_locked(pe, i);
		count++;
	}
	pe->a4_entries = count;
	spin_unlock_irqrestore(&pe->lock, flags);
}

static void wfo_a4_sweep(struct wfo_pe *pe)
{
	struct {
		struct net_device *dev;
		u8 mac[ETH_ALEN];
		bool rx_changed;
	} batch[16];
	unsigned long now = jiffies;
	unsigned int idx = 0;

	if (!READ_ONCE(pe->a4_entries) || !pe->tx.memory)
		return;
	if (!rtnl_trylock())
		return;

	pe->a4_last_sweep_jiffies = now;
	while (idx < RTL_AX_A4_ENTRIES) {
		unsigned long flags;
		unsigned int n = 0;

		spin_lock_irqsave(&pe->lock, flags);
		if (pe->tx.memory) {
			dma_rmb();
			while (idx < RTL_AX_A4_ENTRIES && n < ARRAY_SIZE(batch)) {
				struct wfo_a4_shadow *s = &pe->a4_db[idx];
				u8 *hw;
				u32 rx_hits, tx_hits;
				bool rx_ch, tx_ch;

				if (!s->valid) {
					idx++;
					continue;
				}
				hw = pe->tx.memory + RTL_AX_A4_DB +
				     idx * sizeof(struct rtl_ax_a4_entry);
				rx_hits = get_unaligned_le32(hw + 8);
				tx_hits = get_unaligned_le32(hw + 12);
				rx_ch = (rx_hits != s->last_rx_hits);
				tx_ch = (tx_hits != s->last_tx_hits);
				if (rx_ch || tx_ch) {
					struct net_device *dev;

					s->last_rx_hits = rx_hits;
					s->last_tx_hits = tx_hits;
					s->last_active = now;
					dev = (s->macid < RTL9617C_WFO_MAX_MACIDS &&
					       pe->peer_a4[s->macid]) ?
					      pe->peer_netdev[s->macid] : NULL;
					if (dev) {
						dev_hold(dev);
						batch[n].dev = dev;
						ether_addr_copy(batch[n].mac, s->mac);
						batch[n].rx_changed = rx_ch;
						n++;
					}
				} else if (time_after(now, s->last_active +
						      WFO_A4_IDLE_EXPIRE_SEC * HZ)) {
					s->valid = false;
					s->macid = 0;
					s->last_rx_hits = 0;
					s->last_tx_hits = 0;
					if (pe->a4_entries)
						pe->a4_entries--;
					wfo_a4_db_write_slot_locked(pe, idx);
				}
				idx++;
			}
		} else {
			idx = RTL_AX_A4_ENTRIES;
		}
		spin_unlock_irqrestore(&pe->lock, flags);

		for (unsigned int b = 0; b < n; b++) {
#if IS_ENABLED(CONFIG_BRIDGE)
			if (netif_is_bridge_port(batch[b].dev))
				br_fdb_refresh_offload(batch[b].dev,
						       batch[b].mac, 0,
						       batch[b].rx_changed);
#endif
			dev_put(batch[b].dev);
		}
	}
	rtnl_unlock();
}

static void wfo_mib_init_defaults(struct wfo_pe *pe)
{
	unsigned int macid;

	memset(&pe->mib, 0, sizeof(pe->mib));
	pe->mib.amsdu_enable = true;
	pe->mib.amsdu_max_subframes = RTL_AX_AMSDU_MAX_SUBFRAMES;
	pe->mib.tail_bytes = WFO_PE_HE160_TX_TAIL_BYTES;
	pe->mib.tx_stop = WFO_PE_TX_STOP;
	pe->mib.tx_wake = WFO_PE_TX_WAKE;
	pe->mib.txreq_stop = WFO_PE_TX_REQ_STOP;
	pe->mib.tcp_ack_opt = RTL_AX_PE_TCP_ACK_BYPASS;
	pe->mib.min_rty_rate = pe->chip == RTL9617C_WFO_CHIP_8852C ?
			       WFO_HW_RATE_OFDM6 : WFO_HW_RATE_CCK1;
	if (pe->slot) {
		pe->mib.swq_total_limit = 384U;
		pe->mib.swq_tid_limit = 128U;
		pe->mib.ps_peer_limit = 128U;
		pe->mib.ps_timeout_sec = WFO_PE_PS_TIMEOUT_SEC;
		pe->mib.rx_reorder_timeout_us = 60000U;
	} else {
		pe->mib.swq_tid_limit = 1792U;
		pe->mib.ps_peer_limit = 1536U;
		pe->mib.ps_timeout_sec = WFO_PE_PS_TIMEOUT_SEC;
		pe->mib.rx_reorder_timeout_us = 16000U;
	}
	pe->mib.rx_reorder_ring = 1U;
	pe->mib.uplink_enable = true;
	pe->mib.preload_max = WFO_PE_PRELOAD_MAX;
	pe->mib.short_wd_en = true;

	for (macid = 0; macid < RTL9617C_WFO_MAX_MACIDS; macid++) {
		pe->sta_ctrl[macid].offload_mode = WFO_STA_OFFLOAD_BOTH;
		pe->sta_ctrl[macid].preload = -1;
		pe->sta_ctrl[macid].short_wd = -1;
		pe->sta_ctrl[macid].amsdu_mode = 0;
		pe->sta_ctrl[macid].amsdu_bytes = 0;
		pe->sta_ctrl[macid].amsdu_subframes = 0;
		pe->sta_ctrl[macid].queue_mode = WFO_STA_QMODE_AUTO;
	}

	strscpy(pe->dump_req.region, "pe1_mb", sizeof(pe->dump_req.region));
	pe->dump_req.offset = 0;
	pe->dump_req.len = 256;
}

static void wfo_mib_write_mem(void *mem, const struct wfo_mib_cfg *cfg)
{
	u8 *mib = (u8 *)mem + RTL_AX_PE_MIB;

	put_unaligned_le32(RTL_AX_PE_MIB_ABI, mib + 0x00);
	put_unaligned_le32(cfg->prof_enable, mib + 0x04);
	put_unaligned_le32(cfg->amsdu_timeout_us, mib + 0x08);
	put_unaligned_le32(cfg->amsdu_short_timeout_us, mib + 0x0c);
	put_unaligned_le32(cfg->swq_total_limit, mib + 0x10);
	put_unaligned_le32(cfg->swq_tid_limit, mib + 0x14);
	put_unaligned_le32(cfg->swq_wmm_tid_thresh, mib + 0x18);
	put_unaligned_le32(cfg->tx_stage_us, mib + 0x1c);
	put_unaligned_le32(cfg->tx_stage_frames, mib + 0x20);
	put_unaligned_le32(cfg->tid_map, mib + 0x24);
	put_unaligned_le32(cfg->force_tid, mib + 0x28);
	put_unaligned_le32(cfg->tcp_ack_opt, mib + 0x2c);
	put_unaligned_le32(cfg->ps_peer_limit, mib + 0x30);
	put_unaligned_le32(cfg->min_rty_rate, mib + 0x34);
	put_unaligned_le32(cfg->rx_reorder_timeout_us, mib + 0x40);
	put_unaligned_le32(cfg->rx_reorder_search_limit, mib + 0x44);
	put_unaligned_le32(cfg->rx_physts_interval_us, mib + 0x48);
	put_unaligned_le32(cfg->rx_epp_gate, mib + 0x4c);
	put_unaligned_le32(cfg->rx_reorder_ring, mib + 0x50);
	dma_wmb();
}

static void wfo_mib_apply(struct wfo_pe *pe)
{
	unsigned int macid;

	if (pe->tx.memory) {
		wfo_mib_write_mem(pe->tx.memory, &pe->mib);
		for (macid = 1; macid < RTL9617C_WFO_MAX_MACIDS; macid++) {
			if (pe->peer_is_sta[macid] || pe->peer_authorized[macid])
				put_unaligned_le32(pe->mib.ps_timeout_sec,
						   pe->tx.memory +
						   RTL_AX_NI_PS_TIMEOUT +
						   macid * 4);
		}
		dma_wmb();
	}
	if (pe->rx.memory) {
		wfo_mib_write_mem(pe->rx.memory, &pe->mib);
		if (pe->uplink_armed) {
			pe_rx_mb_write(pe, 372, pe->mib.uplink_enable ? 1 : 0);
			dma_wmb();
		}
	}
}

static void wfo_uplink_activate_peer_locked(struct wfo_pe *pe,
					    unsigned int macid)
{
	u32 wifi_id = pe->peer_wifi_id[macid];
	unsigned int tid;

	if (!pe->uplink_states || !wifi_id || !pe->peer_has_key[macid] ||
	    !pe->peer_qos[macid] || !READ_ONCE(pe->peer_authorized[macid]) ||
	    !wfo_peer_ul_allowed(pe, macid))
		return;
	if (!(get_unaligned_le32(pe->uplink_states + 0x10000 + macid * 4) & BIT(31))) {
		for (tid = 0; tid < 16; tid++)
			put_unaligned_le32(0, pe->uplink_states +
					      (macid * 16 + tid) * 32);
		pe->uplink_pending_tids[macid] = 0;
	}
	dma_wmb();
	put_unaligned_le32(BIT(31) |
			   (READ_ONCE(pe->peer_a4[macid]) ? RTL_AX_RX_PEER_A4 : 0) |
			   ((wifi_id & 0x3fU) << 8) |
			   (pe->peer_keyidx[macid] & 3U) |
			   ((u32)pe->uplink_trigger_tids[macid] << 16),
			   pe->uplink_states + 0x10000 + macid * 4);
	dma_wmb();
}

static struct wfo_pe_vif_slot *wfo_vif_select_primary(struct wfo_pe *pe);

static void wfo_uplink_arm(struct wfo_pe *pe)
{
#if IS_ENABLED(CONFIG_RTL9617C_WIFI)
	struct wfo_pe_vif_slot *primary;
	unsigned int macid, tid;
	u32 def_wid = 0, cursor;

	if (!pe->ni_active || !pe->rx.memory || !pe->uplink_states)
		return;

	mutex_lock(&pe->uplink_lock);
	if (!pe->ni_active || !pe->rx.memory || !pe->uplink_states) {
		mutex_unlock(&pe->uplink_lock);
		return;
	}
	if (pe->dma_resetting) {
		pe->uplink_rearm_pending = true;
		mutex_unlock(&pe->uplink_lock);
		return;
	}
	if (pe->uplink_armed) {
		pe_rx_mb_write(pe, 372, 0);
		dma_wmb();
		usleep_range(500, 1000);
		pe_rx_mb_write(pe, 352, 0);
		dma_wmb();
		usleep_range(100, 200);
	}
	pe->ni_info.vp_read = rtl9617c_ni_wifi_vp_read(pe->ni_dev, pe->slot) &
			      RTL_AX_NI_TX_MASK;
	cursor = pe->uplink_armed ?
		 (((pe_rx_mb_read(pe, 360) + 2U + RTL_AX_NI_TX_MASK) &
		   ~RTL_AX_NI_TX_MASK) | pe->ni_info.vp_read) :
		 pe->ni_info.vp_read;
	primary = wfo_vif_select_primary(pe);
	if (primary)
		def_wid = primary->wifi_id;
	pe->uplink_default_wifi_id = def_wid;

	pe_rx_mb_write(pe, 356, lower_32_bits(pe->ni_info.uplink_dma));
	pe_rx_mb_write(pe, 360, cursor);
	pe_rx_mb_write(pe, 364, cursor);
	pe_rx_mb_write(pe, 472, cursor);
	pe_rx_mb_write(pe, 368, def_wid ?: 1);
	pe_rx_mb_write(pe, 372, READ_ONCE(pe->mib.uplink_enable) ? 1 : 0);
	pe_rx_mb_write(pe, 424, lower_32_bits(pe->uplink_states_dma));
	for (macid = 1; macid < RTL9617C_WFO_MAX_MACIDS; macid++) {
		for (tid = 0; tid < 16; tid++)
			put_unaligned_le32(0, pe->uplink_states +
					      (macid * 16 + tid) * 32);
		put_unaligned_le32(0, pe->uplink_states + 0x10200 + macid * 4);
		if (pe->peer_has_key[macid] && pe->peer_wifi_id[macid] &&
		    pe->tx.memory &&
		    get_unaligned_le32(pe->tx.memory + 0x11a00 + macid * 4))
			wfo_uplink_activate_peer_locked(pe, macid);
	}
	dma_wmb();
	pe_rx_mb_write(pe, 352,
		       WFO_PE_VP_BASE + pe->ni_info.vp * WFO_PE_VP_STRIDE);
	pe->uplink_armed = true;
	dma_wmb();
	mutex_unlock(&pe->uplink_lock);
#endif
}

static __le32 *wfo_mc_row(struct wfo_pe *pe, unsigned int channel)
{
	return (__le32 *)(pe->tx.memory + rtl_ax_mc_row_offset(channel));
}

/* Leave the reservation with FE until hash teardown. The next refresh
 * must reject the old association even on MACID reuse.
 */
static void wfo_mc_revoke(struct wfo_pe *pe, unsigned int channel)
{
	if (pe->tx.memory) {
		__le32 *row = wfo_mc_row(pe, channel);

		WRITE_ONCE(row[RTL_MC_TOKEN], 0);
		dma_wmb();
	}
	pe->mc[channel].count = 0;
}

#if IS_ENABLED(CONFIG_RTL9617C_WIFI) && defined(RTL9617C_WIFI_HAS_DMA_RESET)
static void wfo_dma_pre_reset(void *ctx)
{
	struct wfo_pe *pe = ctx;
	bool was_armed = false;

	mutex_lock(&pe->uplink_lock);
	WRITE_ONCE(pe->dma_resetting, true);
	if (pe->tx.memory) {
		unsigned long flags;
		unsigned int channel;

		spin_lock_irqsave(&pe->lock, flags);
		for (channel = 0; channel < RTL_AX_MC_CHANNELS; channel++)
			if (pe->mc[channel].count)
				wfo_mc_revoke(pe, channel);
		spin_unlock_irqrestore(&pe->lock, flags);
	}
	pe->uplink_suspended = false;
	pe->uplink_rearm_pending = false;
	if (pe->ni_active && pe->uplink_armed && pe->rx.memory) {
		pe_rx_mb_write(pe, 372, 0);
		dma_wmb();
		pe->uplink_armed = false;
		pe->uplink_suspended = true;
		was_armed = true;
	}
	mutex_unlock(&pe->uplink_lock);

	if (was_armed) {
		/*
		 * Wait for any in-flight pe_rx_work_batch() to complete
		 * rx_ni_publish() before clearing mailbox[88] (VP_BASE).
		 */
		usleep_range(1000, 2000);
		mutex_lock(&pe->uplink_lock);
		if (pe->rx.memory) {
			pe_rx_mb_write(pe, 352, 0);
			dma_wmb();
		}
		mutex_unlock(&pe->uplink_lock);
		usleep_range(200, 400);
	}
}

static void wfo_dma_post_reset(void *ctx)
{
	struct wfo_pe *pe = ctx;
	bool do_rearm = false;

	mutex_lock(&pe->uplink_lock);
	WRITE_ONCE(pe->dma_resetting, false);
	if (pe->uplink_suspended && pe->ni_active && pe->rx.memory) {
		u32 vp_read = rtl9617c_ni_wifi_vp_read(pe->ni_dev, pe->slot) &
			      RTL_AX_NI_TX_MASK;
		u32 write = pe_rx_mb_read(pe, 360);
		/*
		 * Align PE0's monotonic NI cursor to the post-reset hardware
		 * DMA_VP_READ (0) while advancing >= write + 2 so PE0's
		 * rx_work_recycle / rx_buffer_recycle immediately release any
		 * pre-reset RX_NI_PENDING buffers without leaking or stalling.
		 */
		u32 aligned = ((write + 2U + RTL_AX_NI_TX_MASK) &
			       ~RTL_AX_NI_TX_MASK) | vp_read;

		pe->ni_info.vp_read = vp_read;
		pe_rx_mb_write(pe, 356, lower_32_bits(pe->ni_info.uplink_dma));
		pe_rx_mb_write(pe, 360, aligned);
		pe_rx_mb_write(pe, 364, aligned);
		pe_rx_mb_write(pe, 472, aligned);
		pe_rx_mb_write(pe, 372, READ_ONCE(pe->mib.uplink_enable) ? 1 : 0);
		dma_wmb();
		pe_rx_mb_write(pe, 352,
			       WFO_PE_VP_BASE + pe->ni_info.vp * WFO_PE_VP_STRIDE);
		pe->uplink_armed = true;
		pe->uplink_suspended = false;
		pe->uplink_rearm_pending = false;
		dma_wmb();
	} else {
		do_rearm = pe->uplink_rearm_pending;
		pe->uplink_suspended = false;
		pe->uplink_rearm_pending = false;
	}
	mutex_unlock(&pe->uplink_lock);

	if (do_rearm)
		wfo_uplink_arm(pe);
}

static const struct rtl9617c_ni_dma_reset_ops wfo_ni_dma_reset_ops = {
	.pre_reset = wfo_dma_pre_reset,
	.post_reset = wfo_dma_post_reset,
};

static void wfo_ni_unregister_reset(struct wfo_pe *pe)
{
	if (pe->ni_reset_registered && pe->ni_dev) {
		rtl9617c_ni_wifi_unregister_reset(pe->ni_dev, pe->slot);
		pe->ni_reset_registered = false;
	}
}
#else
static inline void wfo_ni_unregister_reset(struct wfo_pe *pe)
{
}
#endif

static struct wfo_pe_vif_slot *wfo_vif_find(struct wfo_pe *pe,
					    struct net_device *netdev,
					    const u8 *addr)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(pe->vifs); i++) {
		if (!pe->vifs[i].valid)
			continue;
		if (netdev && pe->vifs[i].netdev == netdev)
			return &pe->vifs[i];
		if (!netdev && addr && !is_zero_ether_addr(addr) &&
		    ether_addr_equal(pe->vifs[i].addr, addr))
			return &pe->vifs[i];
	}
	return NULL;
}

static bool wfo_vif_better(const struct wfo_pe_vif_slot *cand,
			   const struct wfo_pe_vif_slot *best)
{
	bool cand_ap = cand->iftype == RTL9617C_WFO_IFTYPE_AP;
	bool best_ap = best->iftype == RTL9617C_WFO_IFTYPE_AP;

	if (!best)
		return true;
	if (!!cand->wifi_id != !!best->wifi_id)
		return !!cand->wifi_id;
	if (cand_ap != best_ap)
		return cand_ap;
	return cand->mac_id < best->mac_id;
}

static struct wfo_pe_vif_slot *wfo_vif_select_primary(struct wfo_pe *pe)
{
	struct wfo_pe_vif_slot *best = NULL;
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(pe->vifs); i++) {
		struct wfo_pe_vif_slot *slot = &pe->vifs[i];

		if (!slot->valid)
			continue;
		if (!slot->wifi_id && slot->netdev) {
			int wid = wfo_ni_wifi_id(pe, slot->netdev);

			if (wid > 0)
				slot->wifi_id = wid;
		}
		if (wfo_vif_better(slot, best))
			best = slot;
	}
	return best;
}

static void wfo_vif_refresh_default(struct wfo_pe *pe)
{
	struct wfo_pe_vif_slot *primary = wfo_vif_select_primary(pe);
	u32 def_wid = primary ? primary->wifi_id : 0;

	pe->uplink_default_wifi_id = def_wid;
	if (pe->uplink_armed && pe->rx.memory) {
		pe_rx_mb_write(pe, 368, def_wid ?: 1);
		dma_wmb();
	}
}

static struct wfo_pe_vif_slot *wfo_vif_upsert(struct wfo_pe *pe,
					      enum rtl9617c_wfo_iftype iftype,
					      int mac_id, const u8 *addr,
					      struct net_device *netdev)
{
	struct wfo_pe_vif_slot *slot = wfo_vif_find(pe, netdev, addr);
	int wid;
	unsigned int i;

	if (!slot) {
		for (i = 0; i < ARRAY_SIZE(pe->vifs); i++) {
			if (!pe->vifs[i].valid) {
				slot = &pe->vifs[i];
				break;
			}
		}
		if (!slot)
			return NULL;
		memset(slot, 0, sizeof(*slot));
		slot->valid = true;
		slot->mac_id = mac_id >= 0 ? mac_id : 0;
		if (netdev) {
			dev_hold(netdev);
			slot->netdev = netdev;
		}
	} else if (mac_id >= 0) {
		slot->mac_id = mac_id;
	}
	slot->iftype = iftype;
	if (addr)
		ether_addr_copy(slot->addr, addr);
	wid = wfo_ni_wifi_id(pe, slot->netdev);
	slot->wifi_id = wid > 0 ? wid : 0;
	wfo_vif_refresh_default(pe);
	return slot;
}

static void wfo_vifs_release(struct wfo_pe *pe)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(pe->vifs); i++) {
		if (pe->vifs[i].netdev)
			dev_put(pe->vifs[i].netdev);
		memset(&pe->vifs[i], 0, sizeof(pe->vifs[i]));
	}
	pe->uplink_default_wifi_id = 0;
}

static int wfo_ni_prepare(struct wfo_pe *pe)
{
#if IS_ENABLED(CONFIG_RTL9617C_WIFI)
	struct rtl9617c_wifi_radio_info info = {};
	unsigned int i;
	int ret;

	if (!pe->ni_dev)
		pe->ni_dev = wfo_ni_device();
	if (!pe->ni_dev || !device_is_bound(pe->ni_dev) ||
	    !dev_get_drvdata(pe->ni_dev))
		return -ENODEV;
	ret = rtl9617c_ni_wifi_radio_attach(pe->ni_dev, pe->slot, &info);
	if (ret) {
		dev_warn(pe->host_dma_dev, "wfo radio%u NI attach failed: %d\n",
			 pe->slot, ret);
		return ret;
	}
	pe->ni_info.cpu = info.cpu;
	pe->ni_info.eq = info.eq;
	pe->ni_info.vp = info.vp;
	pe->ni_info.vp_read = info.vp_read;
	pe->ni_info.uplink_dma = info.uplink_dma;
	pe->ni_info.epp_base = info.epp_base;
	pe->ni_info.epp_cursor = info.epp_cursor;
	pe->ni_info.epp_shift = info.epp_shift;
	memcpy(pe->ni_info.epp_cursors, info.epp_cursors,
	       sizeof(pe->ni_info.epp_cursors));
	pe->ni_active = true;
#if defined(RTL9617C_WIFI_HAS_DMA_RESET)
	if (!rtl9617c_ni_wifi_register_reset(pe->ni_dev, pe->slot,
					     &wfo_ni_dma_reset_ops, pe))
		pe->ni_reset_registered = true;
#endif

	memset(pe->tx.memory + 0x11000, 0, 0xc00);
	memset(pe->tx.memory + 0x13000, 0, 0x4000);
	memset(pe->tx.memory + 0x18000, 0, 0x1000);
	memset(pe->tx.memory + 0x19000, 0, 0x400);
	memset(pe->tx.memory + RTL_AX_TX_AMSDU_QUEUES, 0, 0x4000);
	memset(pe->tx.memory + RTL_AX_TX_PEER_BSSID, 0,
	       RTL9617C_WFO_MAX_MACIDS * 8);
	memset(pe->tx.memory + RTL_AX_TX_WIFI_A4_MACID, 0, 64 * 4);
	memset(pe->tx.memory + RTL_AX_A4_DB, 0,
	       RTL_AX_A4_ENTRIES * sizeof(struct rtl_ax_a4_entry));
	pe_tx_mb_write(pe, 680, 0);
	pe_tx_mb_write(pe, 684, 0);
	pe_tx_mb_write(pe, 152, 0);
	pe_tx_mb_write(pe, 224, 0);
	pe_tx_mb_write(pe, 228, 0);
	pe_tx_mb_write(pe, 456, 0x7000 + info.cpu * 32);
	pe_tx_mb_write(pe, 460, 0x7100 + info.cpu * 32);
	pe_tx_mb_write(pe, 464, 0x6368 + info.cpu * 8);
	pe_tx_mb_write(pe, 468, info.eq);
	pe_tx_mb_write(pe, 668, info.epp_shift);
	pe_tx_mb_write(pe, 100, info.epp_base);
	pe_tx_mb_write(pe, 104, info.epp_cursor);
	pe_tx_mb_write(pe, 108, 0);
	for (i = 0; i < 8; i++)
		put_unaligned_le32(info.epp_cursors[i],
				   pe->tx.memory + WFO_PE_EPP_CONSUMERS + i * 4);
	for (i = 0; i < 6; i++) {
		pe_tx_mb_write(pe, 128 + i * 4, 0);
		pe_tx_mb_write(pe, (RTL_AX_TX_WD_NEXT + i) * 4, 0);
	}
	pe_tx_mb_write(pe, RTL_AX_TX_PUBLISH_WRITE * 4, 0);
	pe_tx_mb_write(pe, RTL_AX_TX_PUBLISH_READ * 4, 0);
	pe_tx_mb_write(pe, 96, 1);
	dma_wmb();
	return 0;
#else
	return -ENODEV;
#endif
}

#if defined(RTL9617C_WIFI_HAS_RECLAIM_CHAINS)
static unsigned int wfo_ni_reclaim_push(struct wfo_pe *pe, const u32 *heads,
					unsigned int count)
{
#if defined(RTL9617C_WIFI_HAS_RECLAIM_CHAINS_SKIP)
	u32 skip_dma = lower_32_bits(pe->tx.dma) + RTL_AX_MC_POOL;
	void *skip_vaddr = (u8 *)pe->tx.memory + RTL_AX_MC_POOL;
	size_t skip_len = RTL_AX_MC_SLOTS * RTL_AX_MC_STRIDE;

	return rtl9617c_ni_wifi_radio_reclaim_chains_skip(pe->ni_dev, pe->slot,
							  heads, count,
							  skip_dma, skip_vaddr,
							  skip_len);
#else
	return rtl9617c_ni_wifi_radio_reclaim_chains(pe->ni_dev, pe->slot,
						     heads, count);
#endif
}

static void wfo_ni_reclaim_buffers(struct wfo_pe *pe, bool clean_paused)
{
	u32 heads[64];
	unsigned int n = 0, total = 0, i;

	if (!pe->ni_dev || !pe->tx.memory)
		return;

	dma_rmb();
	/*
	 * Pass 1: RTL_AX_NI_OWNERS is always accessed uncached by PE1 and holds
	 * in-flight PCIe WP / discard BID chains.
	 */
	for (i = 0; i < RTL_AX_NI_OWNER_SLOTS; i++) {
		u32 buf = get_unaligned_le32(pe->tx.memory +
					     RTL_AX_NI_OWNERS + i * 8);
		u32 det = get_unaligned_le32(pe->tx.memory +
					     RTL_AX_NI_OWNERS + i * 8 + 4);

		if (!buf || !det)
			continue;
		put_unaligned_le32(0, pe->tx.memory + RTL_AX_NI_OWNERS + i * 8);
		put_unaligned_le32(0, pe->tx.memory + RTL_AX_NI_OWNERS + i * 8 + 4);
		heads[n++] = buf;
		if (n == ARRAY_SIZE(heads)) {
			total += wfo_ni_reclaim_push(pe, heads, n);
			n = 0;
		}
	}

	/*
	 * Pass 2: Walk NI_TID_HEAD (0x15000) even after a hard PE1 hang (PE1 is
	 * already halted/parked, and ni_qm deduplicates with reclaim_bm + strict
	 * hop/pa_req bounds while skipping private RTL_AX_MC_POOL copy nodes).
	 */
	for (i = 0; i < RTL9617C_WFO_MAX_MACIDS * RTL9617C_WFO_MAX_TIDS; i++) {
		u32 head = get_unaligned_le32(pe->tx.memory +
					      0x15000U + i * 4);

		if (!head)
			continue;
		put_unaligned_le32(0, pe->tx.memory + 0x15000U + i * 4);
		heads[n++] = head;
		if (n == ARRAY_SIZE(heads)) {
			total += wfo_ni_reclaim_push(pe, heads, n);
			n = 0;
		}
	}
	if (n)
		total += wfo_ni_reclaim_push(pe, heads, n);
	if (total)
		dev_info(pe->host_dma_dev,
			 "wfo radio%u reclaimed %u in-flight NI EQ buffers (clean=%u)\n",
			 pe->slot, total, clean_paused);
}
#endif

static void wfo_ni_release(struct wfo_pe *pe, bool tx_cache_flushed)
{
#if IS_ENABLED(CONFIG_RTL9617C_WIFI)
	wfo_ni_unregister_reset(pe);
	if (!pe->ni_active)
		return;
	if (pe->tx.memory) {
		pe_tx_mb_write(pe, 96, 0);
		dma_wmb();
	}
	if (pe->rx.memory) {
		pe_rx_mb_write(pe, 372, 0);
		dma_wmb();
		usleep_range(500, 1000);
		pe_rx_mb_write(pe, 352, 0);
		dma_wmb();
	}
	rtl9617c_ni_wifi_radio_detach(pe->ni_dev, pe->slot);
#if defined(RTL9617C_WIFI_HAS_RECLAIM_CHAINS)
	wfo_ni_reclaim_buffers(pe, tx_cache_flushed);
#endif
	pe->ni_active = false;
	pe->uplink_armed = false;
	pe->uplink_default_wifi_id = 0;
#endif
}

static int wfo_tx_context_start(struct wfo_pe *pe)
{
	u32 status;
	int ret;

	pe->tx_command = 0;
	pe->tx_producer = 0;
	WRITE_ONCE(pe->tx_opened, false);
	BUILD_BUG_ON(RTL_AX_TX_PEER_FLOWS + RTL9617C_WFO_MAX_MACIDS * 256 > RTL_AX_MC_TABLE);
	BUILD_BUG_ON(RTL_AX_MC_CHANNELS & (RTL_AX_MC_CHANNELS - 1));
	BUILD_BUG_ON(RTL_AX_MC_LIMIT > sizeof(u32));
	BUILD_BUG_ON(RTL_AX_MC_SLOTS > 32);
	BUILD_BUG_ON(RTL_QM_BUFFER_BYTES > RTL_AX_MC_STRIDE);
	BUILD_BUG_ON(RTL_AX_MC_TABLE + RTL_AX_MC_CHANNELS * RTL_AX_MC_ROW_BYTES > RTL_AX_A4_DB);
	BUILD_BUG_ON(RTL_AX_A4_DB + RTL_AX_A4_ENTRIES * sizeof(struct rtl_ax_a4_entry) > RTL_AX_MC_POOL);
	BUILD_BUG_ON(RTL_AX_MC_POOL + RTL_AX_MC_SLOTS * RTL_AX_MC_STRIDE > PE_PROBE_TX_BYTES);
	memset(pe->mc, 0, sizeof(pe->mc));
	memset(pe->mc_retry, 0, sizeof(pe->mc_retry));
	memset(wfo_mc_row(pe, 0), 0, RTL_AX_MC_CHANNELS * RTL_AX_MC_ROW_BYTES);
	pe_tx_mb_write(pe, RTL_AX_MC_BUSY * 4, 0);
	pe->mc_pressure_fallbacks = 0;
	pe->mc_stall_fallbacks = 0;
	pe_tx_mb_write(pe, RTL_AX_MC_RADIO_FULL * 4, 0);
	pe_tx_mb_write(pe, RTL_AX_MC_TID_FULL * 4, 0);
	pe_tx_mb_write(pe, RTL_AX_MC_POOL_FULL * 4, 0);
	pe_tx_mb_write(pe, RTL_AX_MC_PEER_INVALID * 4, 0);
	pe_tx_mb_write(pe, RTL_AX_MC_PRESSURE * 4, 0);
	pe_tx_mb_write(pe, RTL_AX_MC_COPIES * 4, 0);
	pe_tx_mb_write(pe, RTL_AX_MC_SUBMITTED * 4, 0);
	pe_tx_mb_write(pe, RTL_AX_MC_REVOKED * 4, 0);
	pe_tx_mb_write(pe, RTL_AX_MC_ENABLE * 4, 0);
	pe_tx_mb_write(pe, RTL_AX_MC_VERSION * 4, 0);
	pe_tx_mb_write(pe, RTL_AX_MC_PACKETS * 4, 0);
	pe_tx_mb_write(pe, RTL_AX_MC_BYTES * 4, 0);
	pe_tx_mb_write(pe, 0, 0);
	pe_tx_mb_write(pe, 8, pe->slot ? WFO_PE_SLOT1_BAR : WFO_PE_SLOT0_BAR);
	pe_tx_mb_write(pe, 12, 0);
	pe_tx_mb_write(pe, 32, 0);
	pe_tx_mb_write(pe, 36, 0);
	pe_tx_mb_write(pe, 44, lower_32_bits(pe->tx_ring_dma));
	pe_tx_mb_write(pe, 48, lower_32_bits(pe->tx_pages_dma));
	pe_tx_mb_write(pe, 56, lower_32_bits(pe->tx_headers_dma));
	rtl_ax_tx_ownership_init(pe->tx.memory, pe->slot ? 1024 : 2048);
	dma_wmb();
	ret = pe_probe_start(&pe->tx);
	if (ret)
		return ret;
	ret = read_poll_timeout(get_unaligned_le32, status,
				status == PE_PROBE_MAGIC, 10, 100000, false,
				pe->tx.memory + PE_PROBE_MAILBOX);
	if (ret) {
		pe_probe_stop(&pe->tx);
		return ret;
	}
	WRITE_ONCE(pe->tx_active, true);
	wfo_sync_host_state(pe);
	pe->checksum_enabled = !!(wfo_read32(pe, 0x8830) & BIT(0));
	return 0;
}

static int wfo_rx_context_start(struct wfo_pe *pe)
{
	u8 *mailbox = pe_rx_mb(pe);
	u8 *tx_mailbox = pe_tx_mb(pe);
	DECLARE_BITMAP(mapped, WFO_PE_RX_BUFFERS);
	unsigned int i, idle = 0;
	u32 status, count;
	int ret;

	bitmap_zero(mapped, WFO_PE_RX_BUFFERS);
	pe->rx_command = 0;
	pe_rx_mb_write(pe, 0, 0);
	for (i = 0; i < WFO_PE_RX_ENTRIES; i++) {
		u32 slot_id = pe->rx_slot_ids[i];

		put_unaligned_le32(slot_id,
				   pe->rx.memory + RTL_AX_RX_SLOT_MAP + i * 4);
		if (slot_id < WFO_PE_RX_BUFFERS)
			__set_bit(slot_id, mapped);
	}
	if (!pe->pool_initialized) {
		memset(pe->rx.memory + RTL_AX_RX_NI_TAIL, 0, 16);
		memset(pe->rx.memory + RTL_AX_RX_REORDER_STATE, 0,
		       RTL_AX_RX_REORDER_STATE_BYTES);
		memset(pe->rx.memory + RTL_AX_RX_REORDER_NI_Q, 0,
		       RTL_AX_RX_REORDER_NI_Q_BYTES);
		memset(pe->rx.memory + RTL_AX_RX_REORDER_STATS, 0,
		       sizeof(struct rtl_ax_rx_reorder_stats));
		for (i = 0; i < WFO_PE_RX_BUFFERS; i++)
			if (!test_bit(i, mapped))
				put_unaligned_le32(i, pe->rx.memory +
						      RTL_AX_RX_IDLE_IDS +
						      idle++ * 4);
		put_unaligned_le32(idle, mailbox + RTL_AX_RX_IDLE_COUNT * 4);
		pe->pool_initialized = true;
	}
	pe->uplink_reorder_gen_seen = get_unaligned_le32(
		pe->rx.memory + RTL_AX_RX_REORDER_STATS +
		offsetof(struct rtl_ax_rx_reorder_stats, sync_gen));
	memset(pe->rx.memory + RTL_AX_RX_WORK_STATUS, 0, 0x800);
	memset(pe->rx.memory + RTL_AX_RX_REORDER_SEARCH, 0, 12);
	put_unaligned_le32(0, pe->rx.memory + RTL_AX_RX_MGMT_PPDU);
	for (i = RTL_AX_RX_WORK_WRITE; i <= RTL_AX_RX_WORK_READ; i++)
		put_unaligned_le32(0, mailbox + i * 4);
	for (i = 0; i < 2; i++) {
		put_unaligned_le32(pe->dfs_epoch[i],
				   mailbox + (RTL_AX_PE_DFS_EPOCH + i) * 4);
		put_unaligned_le32(0, mailbox + (RTL_AX_RX_RDU + i) * 4);
		pe->pe_rdu_seen[i] = 0;
		WRITE_ONCE(pe->dfs_epoch[2 + i], 0);
	}
	put_unaligned_le32(0, mailbox + RTL_AX_RX_ARM_BARRIER * 4);
	put_unaligned_le32(lower_32_bits(pe->rx_descriptors_dma),
			   mailbox + 134 * 4);
	put_unaligned_le32(pe->rx_consumer, mailbox + 324);
	put_unaligned_le32(pe->rx_tag, mailbox + 328);
	put_unaligned_le32(pe->rx_consumer, mailbox + 332);
	put_unaligned_le32(pe->rx_consumer, mailbox + 336);
	put_unaligned_le32(pe->rx_consumer, mailbox + RTL_AX_RX_HW_PRODUCER * 4);
	put_unaligned_le32(0, mailbox + 376);
	put_unaligned_le32(0, mailbox + 380);

	put_unaligned_le32(pe->rpq_consumer, tx_mailbox + 280);
	put_unaligned_le32(pe->rpq_tag, tx_mailbox + 284);
	put_unaligned_le32(lower_32_bits(pe->pe_forward_dma), tx_mailbox + 288);
	put_unaligned_le32(0, tx_mailbox + 292);
	put_unaligned_le32(0, tx_mailbox + 296);

	put_unaligned_le32(get_unaligned_le32(tx_mailbox + 8), mailbox + 8);
	put_unaligned_le32(lower_32_bits(pe->tx.dma), mailbox + 187 * 4);
	put_unaligned_le32(0, mailbox + 12);
	count = get_unaligned_le32(mailbox + 268);
	put_unaligned_le32(get_unaligned_le32(tx_mailbox + 256), mailbox + 256);
	put_unaligned_le32(count, mailbox + 264);
	put_unaligned_le32(count, mailbox + 276);
	put_unaligned_le32(pe->dfs_epoch[1],
			   tx_mailbox + (RTL_AX_PE_DFS_EPOCH + 1) * 4);
	put_unaligned_le32(lower_32_bits(pe->uplink_states_dma), mailbox + 424);
	put_unaligned_le32(0, mailbox + 352);
	put_unaligned_le32(0, mailbox + 372);
	dma_wmb();

	put_unaligned_le32(lower_32_bits(pe->rpq_buffers_dma), tx_mailbox + 272);
	put_unaligned_le32(0, tx_mailbox + 320);
	put_unaligned_le32(lower_32_bits(pe->rx_addresses_dma), mailbox + 320);
	dma_wmb();

	ret = pe_probe_start(&pe->rx);
	if (ret)
		return ret;
	ret = read_poll_timeout(get_unaligned_le32, status,
				status == PE_PROBE_MAGIC, 10, 100000, false,
				pe->rx.memory + PE_PROBE_MAILBOX);
	if (ret) {
		pe_probe_stop(&pe->rx);
		return ret;
	}
	WRITE_ONCE(pe->rx_owned, true);
	wfo_sync_host_state(pe);
	put_unaligned_le32(lower_32_bits(pe->rx.dma) + PE_PROBE_MAILBOX,
			   tx_mailbox + RTL_AX_RX_EVENT_CONTEXT * 4);
	dma_wmb();
	if (pe->ni_active)
		wfo_uplink_arm(pe);
	return 0;
}

static void wfo_rx_idle_put(struct wfo_pe *pe, u32 id)
{
	struct wfo_pe_rx_payload *payload;
	u32 count;

	if (id >= WFO_PE_RX_BUFFERS)
		return;
	count = pe_rx_mb_read(pe, RTL_AX_RX_IDLE_COUNT * 4);
	if (count >= WFO_PE_RX_BUFFERS)
		return;
	payload = &pe->payloads[id];
	WRITE_ONCE(*(__le32 *)payload->data, 0);
	dma_sync_single_for_device(pe->dma_device, payload->dma,
				   WFO_PE_RX_BUFFER_BYTES, DMA_BIDIRECTIONAL);
	put_unaligned_le32(id, pe->rx.memory + RTL_AX_RX_IDLE_IDS + count * 4);
	dma_wmb();
	pe_rx_mb_write(pe, RTL_AX_RX_IDLE_COUNT * 4, count + 1);
}

static void wfo_rx_tail_recycle(struct wfo_pe *pe)
{
	u8 *memory = pe->rx.memory;
	u32 read = pe_rx_mb_read(pe, 364);
	unsigned int i;

	for (i = 0; i < 2; i++) {
		u8 *held = memory + RTL_AX_RX_NI_TAIL + i * 8;
		u32 id = get_unaligned_le32(held);

		if (!id || (s32)((read - get_unaligned_le32(held + 4) - 2) << 1) < 0)
			continue;
		if (id - 1 < WFO_PE_RX_BUFFERS)
			wfo_rx_idle_put(pe, id - 1);
		put_unaligned_le32(0, held);
	}
}

static void wfo_rx_reorder_recycle(struct wfo_pe *pe)
{
	u8 *memory = pe->rx.memory;
	struct rtl_ax_rx_reorder_hdr *hdr =
		(struct rtl_ax_rx_reorder_hdr *)(memory + RTL_AX_RX_REORDER_STATE);
	struct rtl_ax_rx_reorder_stream *streams =
		(struct rtl_ax_rx_reorder_stream *)(hdr + 1);
	struct rtl_ax_rx_reorder_ni_entry *ni_q =
		(struct rtl_ax_rx_reorder_ni_entry *)(memory + RTL_AX_RX_REORDER_NI_Q);
	struct rtl_ax_rx_reorder_stats *stats =
		(struct rtl_ax_rx_reorder_stats *)(memory + RTL_AX_RX_REORDER_STATS);
	u32 ni_read = pe_rx_mb_read(pe, 364);
	u32 head, tail, sidx, slot, budget = RTL_AX_RX_REORDER_NI_RING;

	dma_rmb();
	for (sidx = 0; sidx < RTL_AX_RX_REORDER_STREAMS; sidx++) {
		struct rtl_ax_rx_reorder_stream *s = &streams[sidx];

		for (slot = 0; slot < RTL_AX_RX_REORDER_SLOTS; slot++) {
			u16 val = get_unaligned_le16(&s->slots[slot]);

			if (!val)
				continue;
			put_unaligned_le16(0, &s->slots[slot]);
			if (val - 1U < WFO_PE_RX_BUFFERS)
				wfo_rx_idle_put(pe, val - 1U);
		}
		put_unaligned_le32(0, &s->key);
		put_unaligned_le32(0, &s->config);
		put_unaligned_le32(0, &s->expected);
		put_unaligned_le32(0, &s->held_count);
		put_unaligned_le32(0, &s->wait_tsf);
		put_unaligned_le32(0, &s->last_tsf);
	}
	put_unaligned_le32(0, &hdr->held_total);
	put_unaligned_le32(0, &hdr->active_mask);
	put_unaligned_le32(0, &hdr->held_mask);
	put_unaligned_le32(0, &hdr->drain_pending);
	put_unaligned_le32(0, &stats->held);

	head = get_unaligned_le32(&hdr->ni_q_head);
	tail = get_unaligned_le32(&hdr->ni_q_tail);
	while (budget-- && head != tail) {
		struct rtl_ax_rx_reorder_ni_entry *e =
			&ni_q[head & RTL_AX_RX_REORDER_NI_MASK];
		u32 id = get_unaligned_le32(&e->id);
		u32 ni_end = get_unaligned_le32(&e->ni_end);

		if ((s32)((ni_read - ni_end - 2U) << 1) < 0)
			break;
		if (id < WFO_PE_RX_BUFFERS)
			wfo_rx_idle_put(pe, id);
		head++;
	}
	put_unaligned_le32(head, &hdr->ni_q_head);
	put_unaligned_le32(tail - head, &stats->ni_pending);
	dma_wmb();
}

/* Must only run while PE0 is paused/stopped! */
static void wfo_rx_work_recycle(struct wfo_pe *pe)
{
	u8 *mailbox = pe_rx_mb(pe);
	u8 *memory = pe->rx.memory;
	u32 read = get_unaligned_le32(mailbox + RTL_AX_RX_WORK_READ * 4) &
		   (WFO_PE_RX_ENTRIES - 1);
	u32 process = get_unaligned_le32(mailbox + RTL_AX_RX_WORK_PROCESS * 4) &
		      (WFO_PE_RX_ENTRIES - 1);
	unsigned int budget = WFO_PE_RX_ENTRIES;

	wfo_rx_tail_recycle(pe);
	wfo_rx_reorder_recycle(pe);
	while (budget-- && read != process) {
		u32 owner = get_unaligned_le32(memory + RTL_AX_RX_WORK_STATUS + read * 4);
		u32 id = get_unaligned_le32(memory + RTL_AX_RX_WORK_IDS + read * 4) &
			 ~RTL_AX_RX_WORK_OLD;

		if ((owner & BIT(31)) &&
		    (s32)((get_unaligned_le32(mailbox + 364) -
			   (owner & 0x7fffffff) - 2) << 1) < 0) {
			unsigned int i = get_unaligned_le32(memory + RTL_AX_RX_NI_TAIL) ? 1 : 0;

			if (id < WFO_PE_RX_BUFFERS) {
				put_unaligned_le32(id + 1, memory + RTL_AX_RX_NI_TAIL + i * 8);
				put_unaligned_le32(owner & 0x7fffffff,
						   memory + RTL_AX_RX_NI_TAIL + i * 8 + 4);
			}
		} else if (owner == RTL_AX_RX_REORDER_HELD) {
			/* Ownership moved to PE0 reorder ring; reclaimed above. */
		} else if (id < WFO_PE_RX_BUFFERS) {
			wfo_rx_idle_put(pe, id);
		}
		put_unaligned_le32(0, memory + RTL_AX_RX_WORK_STATUS + read * 4);
		read = (read + 1) & (WFO_PE_RX_ENTRIES - 1);
	}
	put_unaligned_le32(read, mailbox + RTL_AX_RX_WORK_READ * 4);
}

static bool wfo_uplink_publish(struct wfo_pe *pe, unsigned int macid,
			       unsigned int tid)
{
	u8 *state = pe->uplink_states + (macid * 16 + tid) * 32;
	u16 next;
	u8 pn[6];

	if (!pe->host_ops->rx_shortcut_snapshot(pe->host_ctx,
						pe->peer_addr[macid],
						pe->peer_bssid[macid],
						macid, tid, &next, pn))
		return false;
	put_unaligned_le32(((u32)pn[2] << 24) | ((u32)pn[3] << 16) |
			   ((u32)pn[4] << 8) | pn[5], state + 4);
	put_unaligned_le32(((u32)pn[0] << 8) | pn[1], state + 8);
	dma_wmb();
	put_unaligned_le32(BIT(31) | next, state);
	dma_wmb();
	pe->uplink_pending_tids[macid] &= ~BIT(tid);
	return true;
}

static enum hrtimer_restart wfo_uplink_sync_timer(struct hrtimer *timer)
{
	struct wfo_pe *pe = container_of(timer, struct wfo_pe,
					 uplink_sync_timer);

	if (READ_ONCE(pe->running) && READ_ONCE(pe->rx_owned))
		wfo_pe_wake(pe);
	return HRTIMER_NORESTART;
}

static inline bool wfo_uplink_sync_needed(struct wfo_pe *pe)
{
	u32 reorder_gen = get_unaligned_le32(
		pe->rx.memory + RTL_AX_RX_REORDER_STATS +
		offsetof(struct rtl_ax_rx_reorder_stats, sync_gen));

	return pe_rx_mb_read(pe, 384) != READ_ONCE(pe->uplink_forwarded_seen) ||
	       reorder_gen != READ_ONCE(pe->uplink_reorder_gen_seen);
}

static void wfo_uplink_sync(struct wfo_pe *pe)
{
	unsigned int macid, tid;
	u32 forwarded, reorder_gen;
	bool changed, retry = false;

	if (!pe->uplink_armed || !pe->rx.memory)
		return;
	mutex_lock(&pe->uplink_lock);
	if (!pe->uplink_armed || !pe->uplink_states || !pe->rx.memory) {
		mutex_unlock(&pe->uplink_lock);
		return;
	}
	forwarded = pe_rx_mb_read(pe, 384);
	reorder_gen = get_unaligned_le32(
		pe->rx.memory + RTL_AX_RX_REORDER_STATS +
		offsetof(struct rtl_ax_rx_reorder_stats, sync_gen));
	changed = forwarded != pe->uplink_forwarded_seen ||
		  reorder_gen != pe->uplink_reorder_gen_seen;
	if (changed)
		dma_rmb();
	for (macid = 1; macid < RTL9617C_WFO_MAX_MACIDS; macid++) {
		if (!pe->peer_has_key[macid] || !pe->peer_wifi_id[macid])
			continue;
		for (tid = 0; tid < 16; tid++) {
			u8 *state = pe->uplink_states + (macid * 16 + tid) * 32;
			struct wfo_pe_shortcut_seen *seen = &pe->uplink_seen[macid][tid];
			u32 guard, snapshot[6], count, i;
			u8 pn[6];

			guard = get_unaligned_le32(state + 24);
			if (!changed || (get_unaligned_le32(state + 12) == seen->frames &&
					 guard == seen->gen))
				goto resume;
			if (guard & 1) {
				retry = true;
				continue;
			}
			dma_rmb();
			for (i = 0; i < 6; i++)
				snapshot[i] = get_unaligned_le32(state + i * 4);
			dma_rmb();
			if (guard != get_unaligned_le32(state + 24)) {
				retry = true;
				continue;
			}
			count = snapshot[3] - seen->frames;
			if (!count && (guard == seen->gen || !(snapshot[0] & BIT(31)))) {
				seen->gen = guard;
				goto resume;
			}
			pn[0] = snapshot[2] >> 8;
			pn[1] = snapshot[2];
			pn[2] = snapshot[1] >> 24;
			pn[3] = snapshot[1] >> 16;
			pn[4] = snapshot[1] >> 8;
			pn[5] = snapshot[1];
			if (pe->host_ops->rx_shortcut_rate) {
				u32 rx_wd1 = get_unaligned_le32(pe->uplink_states +
								0x10200 + macid * 4);

				if (rx_wd1)
					pe->host_ops->rx_shortcut_rate(pe->host_ctx,
								       pe->peer_addr[macid],
								       pe->peer_bssid[macid],
								       macid, rx_wd1);
			}
			pe->host_ops->rx_shortcut_sync(pe->host_ctx,
						       pe->peer_addr[macid],
						       pe->peer_bssid[macid],
						       macid, tid,
						       snapshot[0] & 4095, pn,
						       count,
						       snapshot[5] - seen->msdus,
						       snapshot[4] - seen->bytes);
			seen->frames = snapshot[3];
			seen->bytes = snapshot[4];
			seen->msdus = snapshot[5];
			seen->gen = guard;
resume:
			if ((pe->uplink_pending_tids[macid] & BIT(tid)) &&
			    (get_unaligned_le32(pe->uplink_states + 0x10000 + macid * 4) & BIT(31)))
				if (!wfo_uplink_publish(pe, macid, tid))
					retry = true;
		}
	}
	if (!retry) {
		WRITE_ONCE(pe->uplink_forwarded_seen, forwarded);
		WRITE_ONCE(pe->uplink_reorder_gen_seen, reorder_gen);
	}
	mutex_unlock(&pe->uplink_lock);
	if (retry && READ_ONCE(pe->running) && READ_ONCE(pe->rx_owned) &&
	    !hrtimer_active(&pe->uplink_sync_timer))
		hrtimer_start(&pe->uplink_sync_timer,
			      ns_to_ktime(1000U * NSEC_PER_USEC),
			      HRTIMER_MODE_REL_SOFT);
}

static void wfo_uplink_seed(struct wfo_pe *pe,
			    const struct rtl9617c_wfo_rx_meta *meta)
{
	unsigned int macid, tid;

	if (!pe->uplink_armed || !meta->is_wifi)
		return;
	if ((meta->fc & 0x00fc) == 0x0084) {
		tid = meta->tid;
	} else {
		u16 fc_match = meta->fc & 0x47ff;

		if (meta->pkt_size < 54 ||
		    (fc_match != 0x4188 && fc_match != 0x4288 &&
		     fc_match != 0x4388) ||
		    (meta->seq_ctrl & 15))
			return;
		tid = meta->tid;
	}
	if (tid >= 16)
		return;

	mutex_lock(&pe->uplink_lock);
	if (!pe->uplink_armed || !pe->uplink_states)
		goto unlock;
	for (macid = 1; macid < RTL9617C_WFO_MAX_MACIDS; macid++) {
		if (!pe->peer_has_key[macid] || !pe->peer_wifi_id[macid])
			continue;
		if (ether_addr_equal(meta->ta, pe->peer_addr[macid]) &&
		    (is_zero_ether_addr(pe->peer_bssid[macid]) ||
		     ether_addr_equal(meta->bssid, pe->peer_bssid[macid])))
			break;
	}
	if (macid == RTL9617C_WFO_MAX_MACIDS)
		goto unlock;
	if (meta->has_a4_sa && READ_ONCE(pe->peer_a4[macid]) &&
	    is_valid_ether_addr(meta->a4_sa) &&
	    !ether_addr_equal(meta->a4_sa, pe->peer_bssid[macid])) {
		unsigned long flags;

		spin_lock_irqsave(&pe->lock, flags);
		wfo_a4_db_upsert_locked(pe, meta->a4_sa, macid);
		spin_unlock_irqrestore(&pe->lock, flags);
	}
	pe->uplink_pending_tids[macid] |= BIT(tid);
	if (!wfo_uplink_publish(pe, macid, tid)) {
		put_unaligned_le32(0, pe->uplink_states + (macid * 16 + tid) * 32);
		dma_wmb();
	}
unlock:
	mutex_unlock(&pe->uplink_lock);
}

static void wfo_rx_deliver(struct wfo_pe *pe, unsigned int work)
{
	struct rtl9617c_wfo_rx_meta meta = {};
	struct wfo_pe_rx_payload *payload;
	unsigned int synced = dma_get_cache_alignment();
	u32 item, id, info, written;
	dma_addr_t dma;
	u8 *buffer;

	if (pe->uplink_armed && pe->rx.memory && wfo_uplink_sync_needed(pe))
		wfo_uplink_sync(pe);
	item = get_unaligned_le32(pe->rx.memory + RTL_AX_RX_WORK_IDS + work * 4);
	id = item & ~RTL_AX_RX_WORK_OLD;
	if (id >= WFO_PE_RX_BUFFERS) {
		pe->pe_rx_malformed++;
		goto done;
	}
	payload = &pe->payloads[id];
	dma = payload->dma;
	buffer = payload->data;

	dma_sync_single_for_cpu(pe->dma_device, dma, synced, DMA_BIDIRECTIONAL);
	info = get_unaligned_le32(buffer);
	written = info & 0x3fff;
	if ((info & 0xc000) != 0xc000 ||
	    written > WFO_PE_RX_BUFFER_BYTES || written < 20) {
		pe->pe_rx_malformed++;
		goto resync;
	}
	if (ALIGN(written, dma_get_cache_alignment()) > synced) {
		unsigned int span = ALIGN(written, dma_get_cache_alignment());

		dma_sync_single_range_for_cpu(pe->dma_device, dma, synced,
					      span - synced,
					      DMA_BIDIRECTIONAL);
		synced = span;
	}
	if (pe->host_ops->deliver_rx(pe->host_ctx, buffer, written, &meta)) {
		pe->pe_rx_malformed++;
		goto resync;
	}
	if (meta.is_wifi) {
		if (meta.macid && meta.macid < RTL9617C_WFO_MAX_MACIDS &&
		    meta.is_data_present)
			pe->peer_arm_rx_bytes[meta.macid] += meta.pkt_size;
		wfo_uplink_seed(pe, &meta);
	}
	pe->pe_rx_delivered++;
resync:
	dma_sync_single_for_device(pe->dma_device, dma, synced,
				   DMA_BIDIRECTIONAL);
done:
	dma_wmb();
	put_unaligned_le32(BIT(30),
			   pe->rx.memory + RTL_AX_RX_WORK_STATUS + work * 4);
}

static void wfo_rx_work_drain(struct wfo_pe *pe)
{
	u32 consumer = pe_rx_mb_read(pe, 380) & (WFO_PE_RX_ENTRIES - 1);
	u32 budget = 64;
	bool drained = false;

	while (budget-- && consumer != (pe_rx_mb_read(pe, 376) & (WFO_PE_RX_ENTRIES - 1))) {
		u32 work;

		dma_rmb();
		work = get_unaligned_le32(pe->rx.memory + RTL_AX_RX_ARM_RING +
					  (consumer & (WFO_PE_RX_ENTRIES - 1)) * 4);
		if (work < WFO_PE_RX_ENTRIES)
			wfo_rx_deliver(pe, work);
		consumer = (consumer + 1) & (WFO_PE_RX_ENTRIES - 1);
		dma_wmb();
		pe_rx_mb_write(pe, 380, consumer);
		drained = true;
	}
	/* Pair with PE0's sync() on mailbox[94]/mailbox[95] before wfo_pe_work() rechecks. */
	if (drained)
		dma_mb();
}

static unsigned int wfo_tx_req_used(struct wfo_pe *pe, bool refresh)
{
	unsigned int used = (pe->tx_producer - pe->tx_consumer_cached) &
			    WFO_PE_TX_REQ_MASK;
	unsigned int stop = READ_ONCE(pe->mib.txreq_stop) ?: WFO_PE_TX_REQ_STOP;

	if (refresh || used >= stop - 1) {
		pe->tx_consumer_cached = pe_tx_mb_read(pe, 36);
		used = (pe->tx_producer - pe->tx_consumer_cached) &
		       WFO_PE_TX_REQ_MASK;
	}
	return used;
}

static void wfo_tx_batch_kick(struct wfo_pe *pe);

static void wfo_tx_wake_check(struct wfo_pe *pe)
{
	unsigned int prev;
	unsigned int wake_thresh = READ_ONCE(pe->mib.tx_wake) ?: WFO_PE_TX_WAKE;
	unsigned long tflags;
	bool kick;

	if (!pe->tx_queues_stopped || !pe->running || pe->tx_paused ||
	    pe->tx_occupied > wake_thresh ||
	    (pe->tx_active &&
	     wfo_tx_req_used(pe, true) > WFO_PE_TX_REQ_ENTRIES / 2))
		return;
	pe->tx_queues_stopped = false;
	pe->tx_queue_wakes++;
	WRITE_ONCE(pe->tx_credit_wake, true);
	pe->host_ops->wake_queues(pe->host_ctx);
	spin_lock_irqsave(&pe->txq_timer_lock, tflags);
	prev = atomic_fetch_or(WFO_PE_TXQ_OWNED | WFO_PE_TXQ_RERUN |
			       WFO_PE_TXQ_FLUSH, &pe->txq_schedule);
	kick = !(prev & WFO_PE_TXQ_OWNED) ||
	       hrtimer_try_to_cancel(&pe->tx_batch_timer) > 0;
	spin_unlock_irqrestore(&pe->txq_timer_lock, tflags);
	if (kick)
		wfo_tx_batch_kick(pe);
}

static enum hrtimer_restart wfo_tx_credit_timer(struct hrtimer *timer)
{
	struct wfo_pe *pe = container_of(timer, struct wfo_pe, credit_timer);
	unsigned long flags;
	bool rearm = false;

	spin_lock_irqsave(&pe->lock, flags);
	wfo_tx_wake_check(pe);
	if (pe->tx_queues_stopped && READ_ONCE(pe->running) && !pe->tx_paused)
		rearm = true;
	spin_unlock_irqrestore(&pe->lock, flags);

	if (rearm) {
		hrtimer_forward_now(timer, ns_to_ktime(500U * NSEC_PER_USEC));
		return HRTIMER_RESTART;
	}
	return HRTIMER_NORESTART;
}

static void wfo_tx_stop_for_credit(struct wfo_pe *pe)
{
	if (pe->tx_queues_stopped)
		return;
	pe->tx_queues_stopped = true;
	pe->tx_queue_stops++;
	pe->host_ops->stop_queues(pe->host_ctx);
	if (READ_ONCE(pe->running) && pe->tx_active && !pe->tx_paused &&
	    !hrtimer_active(&pe->credit_timer))
		hrtimer_start(&pe->credit_timer,
			      ns_to_ktime(500U * NSEC_PER_USEC),
			      HRTIMER_MODE_REL_SOFT);
}

static void wfo_tx_unmap(struct wfo_pe *pe, const struct wfo_pe_tx_slot *slot)
{
	struct device *dev = pe->host_dma_dev;

	if (slot->mapping) {
		dma_unmap_sg(dev, slot->mapping->sg, slot->mapping->count,
			     DMA_TO_DEVICE);
		mempool_free(slot->mapping, pe->tx_mappings);
	} else {
		dma_unmap_single(dev, slot->dma, slot->bytes, DMA_TO_DEVICE);
	}
}

static void wfo_tx_free_one_defer(struct sk_buff *skb)
{
	if (refcount_read(&skb->users) == 1 && !skb_cloned(skb) &&
	    skb->fclone == SKB_FCLONE_UNAVAILABLE &&
	    !skb_shinfo(skb)->nr_frags && !skb_has_frag_list(skb)) {
		skb_dst_drop(skb);
		skb_orphan(skb);
		nf_reset_ct(skb);
		skb_ext_reset(skb);
		dev_consume_skb_any(skb);
		return;
	}
	dev_kfree_skb(skb);
}

static void wfo_tx_free_defer_list(struct list_head *free_list)
{
	struct sk_buff *skb, *next;

	list_for_each_entry_safe(skb, next, free_list, list) {
		list_del_init(&skb->list);
		if (refcount_read(&skb->users) == 1 && !skb_cloned(skb) &&
		    skb->fclone == SKB_FCLONE_UNAVAILABLE &&
		    !skb_shinfo(skb)->nr_frags) {
			struct sk_buff *sub = skb_shinfo(skb)->frag_list;

			skb_shinfo(skb)->frag_list = NULL;
			while (sub) {
				struct sk_buff *sub_next = sub->next;

				sub->next = NULL;
				wfo_tx_free_one_defer(sub);
				sub = sub_next;
			}
			skb_dst_drop(skb);
			skb_orphan(skb);
			nf_reset_ct(skb);
			skb_ext_reset(skb);
			dev_consume_skb_any(skb);
			continue;
		}
		dev_kfree_skb(skb);
	}
}

struct wfo_tx_comp_item {
	struct wfo_pe_tx_slot slot;
	__le16 seq;
	u8 status;
	bool polluted;
	bool has_peer;
	u8 peer_addr[ETH_ALEN];
	u8 peer_bssid[ETH_ALEN];
};

static void wfo_tx_report(struct wfo_pe *pe, const u8 *buffer,
			  unsigned int bytes)
{
	struct wfo_tx_comp_item items[16];
	LIST_HEAD(free_list);
	unsigned int offset = 0;
	unsigned long flags;
	bool completed_any = false;

	local_bh_disable();
	while (offset + 4 <= bytes) {
		unsigned int n = 0, i;
		bool ac_dirty = false;

		spin_lock_irqsave(&pe->lock, flags);
		while (offset + 4 <= bytes && n < ARRAY_SIZE(items)) {
			u32 report = get_unaligned_le32(buffer + offset);
			unsigned int id = (report >> 16) & 0xfff;
			unsigned int status = (report >> 13) & 7;
			unsigned int qsel = (report >> 8) & 31;
			unsigned int ring = qsel < 8 ? (qsel & 3) :
					    qsel == 0x12 ? 4 :
					    qsel == 0x11 ? 5 : 6;
			bool polluted = !!(report & BIT(31));
			struct wfo_tx_comp_item *it;

			offset += 4;
			if (id >= WFO_PE_TX_ENTRIES || ring >= 6)
				continue;
			if (!test_bit(id, pe->tx_pending) ||
			    pe->tx_slots[id].ring != ring ||
			    !pe->tx_slots[id].skb)
				continue;

			it = &items[n++];
			it->slot = pe->tx_slots[id];
			it->status = status;
			it->polluted = polluted;
			it->seq = it->slot.pe_sequence ?
				  get_unaligned((__le16 *)(pe->tx_headers + id * 128 + 22)) : 0;
			if (it->slot.macid &&
			    it->slot.macid < RTL9617C_WFO_MAX_MACIDS &&
			    it->slot.peer_gen == pe->peer_gen[it->slot.macid]) {
				it->has_peer = true;
				ether_addr_copy(it->peer_addr,
						pe->peer_addr[it->slot.macid]);
				ether_addr_copy(it->peer_bssid,
						pe->peer_bssid[it->slot.macid]);
			} else {
				it->has_peer = false;
			}
			pe->tx_slots[id].skb = NULL;
			pe->tx_slots[id].mapping = NULL;
			if (it->slot.quota_counted &&
			    it->slot.peer_gen == pe->peer_gen[it->slot.macid]) {
				if (pe->ac_pending[it->slot.macid][ring])
					pe->ac_pending[it->slot.macid][ring]--;
				if (pe->tx.memory) {
					put_unaligned_le32(pe->ac_pending[it->slot.macid][ring],
							   pe->tx.memory +
							   RTL_AX_TX_ARM_AC_PENDING +
							   (it->slot.macid * 4 + ring) * 4);
					ac_dirty = true;
				}
			}
			__clear_bit(id, pe->tx_pending);
			if (pe->tx_occupied)
				pe->tx_occupied--;
			pe->tx_completed++;
			pe->tx_status_count[status & 7]++;
			if (polluted)
				pe->tx_polluted++;
			if (status || polluted) {
				pe->tx_last_fail_report = report;
				pe->tx_last_fail_seq = le16_to_cpu(it->seq) >> 4;
			}
		}
		if (ac_dirty)
			dma_wmb();
		if (n)
			wfo_tx_wake_check(pe);
		spin_unlock_irqrestore(&pe->lock, flags);

		for (i = 0; i < n; i++) {
			struct wfo_tx_comp_item *it = &items[i];

			completed_any = true;
			wfo_tx_unmap(pe, &it->slot);
			pe->host_ops->complete_tx(pe->host_ctx, it->slot.skb,
						  it->status, it->polluted,
						  it->slot.firmware_rate,
						  it->slot.macid,
						  it->has_peer ? it->peer_addr : NULL,
						  it->has_peer ? it->peer_bssid : NULL,
						  it->seq, it->slot.pe_sequence,
						  &free_list);
		}
	}
	if (!list_empty(&free_list))
		wfo_tx_free_defer_list(&free_list);
	local_bh_enable();
	if (completed_any && wq_has_sleeper(&pe->wait))
		wake_up_all(&pe->wait);
}

static void wfo_rx_forward_drain(struct wfo_pe *pe)
{
	u32 consumer = pe_tx_mb_read(pe, 296) & (WFO_PE_RX_ENTRIES - 1);
	u32 budget = 256;
	bool drained = false;

	while (budget-- && consumer != (pe_tx_mb_read(pe, 292) & (WFO_PE_RX_ENTRIES - 1))) {
		struct rtl9617c_wfo_rx_meta meta = {};
		u8 *buffer;
		u32 info, wd, written, bytes, offset, type;
		bool old;

		dma_rmb();
		buffer = pe->pe_forward + (consumer & (WFO_PE_RX_ENTRIES - 1)) * WFO_PE_RPQ_BUFFER_BYTES;
		info = get_unaligned_le32(buffer);
		wd = get_unaligned_le32(buffer + 4);
		written = info & 0x3fff;
		bytes = wd & 0x3fff;
		type = (wd >> 24) & 15;
		{
			u32 epoch = READ_ONCE(pe->dfs_epoch[3]);

			if (!(epoch & 256U)) {
				old = false;
			} else if (consumer == (epoch & 255U)) {
				WRITE_ONCE(pe->dfs_epoch[3], 0);
				old = false;
			} else {
				old = true;
			}
		}
		if (type == 8 && old)
			goto advance;
		if (type == 7) {
			offset = 4 + (wd & BIT(31) ? 32 : 16) +
				 ((wd >> 14) & 3) * 2 + ((wd >> 28) & 7) * 16;
			if ((wd & BIT(23)) && type != 1)
				offset += 4;
			if ((info & 0xc000) == 0xc000 &&
			    written <= WFO_PE_RPQ_BUFFER_BYTES &&
			    offset <= written && bytes <= written - offset)
				wfo_tx_report(pe, buffer + offset, bytes);
			goto advance;
		}
		if ((info & 0xc000) != 0xc000 ||
		    written > WFO_PE_RPQ_BUFFER_BYTES || written < 20 ||
		    pe->host_ops->deliver_rx(pe->host_ctx, buffer, written, &meta))
			pe->pe_rx_malformed++;
		else
			pe->pe_rx_delivered++;
advance:
		consumer = (consumer + 1) & (WFO_PE_RX_ENTRIES - 1);
		dma_mb();
		pe_tx_mb_write(pe, 296, consumer);
		drained = true;
	}
	if (drained)
		dma_mb();
}

static void wfo_rdu_sync(struct wfo_pe *pe)
{
	unsigned long flags;
	unsigned int i;

	if (!pe->rx.memory)
		return;
	dma_rmb();
	spin_lock_irqsave(&pe->lock, flags);
	for (i = 0; i < 2; i++)
		pe->pe_rdu_seen[i] = pe_rx_mb_read(pe, (RTL_AX_RX_RDU + i) * 4);
	pe->pe_captured = pe_rx_mb_read(pe, 344);
	spin_unlock_irqrestore(&pe->lock, flags);
}

static void wfo_drain(struct wfo_pe *pe)
{
	wfo_rx_forward_drain(pe);
	wfo_rx_work_drain(pe);
	wfo_rx_forward_drain(pe);
	wfo_uplink_sync(pe);
	wfo_rdu_sync(pe);
}

static void wfo_pe_work(struct work_struct *work)
{
	struct wfo_pe *pe = container_of(to_delayed_work(work),
					 struct wfo_pe, work);
	bool more;

	if (!READ_ONCE(pe->running) || !READ_ONCE(pe->rx_owned))
		return;
	wfo_drain(pe);
	more = (pe_rx_mb_read(pe, 376) & (WFO_PE_RX_ENTRIES - 1)) !=
	       (pe_rx_mb_read(pe, 380) & (WFO_PE_RX_ENTRIES - 1));
	more |= (pe_tx_mb_read(pe, 292) & (WFO_PE_RX_ENTRIES - 1)) !=
		(pe_tx_mb_read(pe, 296) & (WFO_PE_RX_ENTRIES - 1));
	if (more && READ_ONCE(pe->running))
		mod_delayed_work_on(wfo_work_cpu(), system_wq, &pe->work, 0);
}

static void wfo_tx_activity(struct wfo_pe *pe, unsigned int macid)
{
	unsigned int tid, changed = 0;

	if (!READ_ONCE(pe->peer_authorized[macid]))
		return;
	dma_rmb();
	for (tid = 0; tid < 8; tid++) {
		u32 packets = get_unaligned_le32(pe->tx.memory +
						 RTL_AX_NI_TX_ACTIVITY +
						 (macid * 8 + tid) * 4);
		if (packets == pe->tx_activity_seen[macid][tid])
			continue;
		pe->tx_activity_seen[macid][tid] = packets;
		changed |= BIT(tid);
	}
	if (!changed)
		return;
	for (tid = 0; tid < 8; tid++) {
		if (!(changed & BIT(tid)))
			continue;
		if (!get_unaligned_le32(pe->tx.memory + 0x12000 +
					(macid * 8 + tid) * 4)) {
			if (!pe->ba_retry[macid][tid] ||
			    time_after_eq(jiffies, pe->ba_retry[macid][tid])) {
				pe->ba_retry[macid][tid] = jiffies + HZ;
				pe->host_ops->sta_tx_ba_activity(pe->host_ctx,
								 pe->peer_addr[macid],
								 pe->peer_bssid[macid],
								 tid, true);
			}
		} else {
			pe->host_ops->sta_tx_ba_activity(pe->host_ctx,
							 pe->peer_addr[macid],
							 pe->peer_bssid[macid],
							 tid, false);
			pe->ba_refreshes++;
		}
	}
}

static void wfo_ps_work(struct work_struct *work)
{
	struct wfo_pe *pe = container_of(work, struct wfo_pe, ps_work);
	unsigned int macid, tid;
	unsigned long flags;

	if (!READ_ONCE(pe->running) || !READ_ONCE(pe->tx_active) ||
	    !pe->tx.memory)
		return;

	for (macid = 1; macid < RTL9617C_WFO_MAX_MACIDS; macid++) {
		u8 addr[ETH_ALEN] = {}, bssid[ETH_ALEN] = {};
		bool asleep;
		u16 mask = 0;
#if WFO_HAS_PS_EOSP_ABI
		bool do_eosp = false, send_null = false;
		u8 eosp_tid = 0;
		u32 done_cnt, done_gen, cancel_cnt, cancel_gen;
#endif

		wfo_tx_activity(pe, macid);

#if WFO_HAS_PS_EOSP_ABI
		done_cnt = get_unaligned_le32(pe->tx.memory +
					      RTL_AX_NI_PS_DONE +
					      macid * 8 + 4);
		cancel_cnt = get_unaligned_le32(pe->tx.memory +
						RTL_AX_NI_PS_CANCEL +
						macid * 8 + 4);
		dma_rmb();
		done_gen = get_unaligned_le32(pe->tx.memory +
					      RTL_AX_NI_PS_DONE + macid * 8);
		cancel_gen = get_unaligned_le32(pe->tx.memory +
						RTL_AX_NI_PS_CANCEL +
						macid * 8);
#endif

		spin_lock_irqsave(&pe->lock, flags);
#if WFO_HAS_PS_EOSP_ABI
		if (done_cnt != pe->ps_done_seen[macid]) {
			pe->ps_done_seen[macid] = done_cnt;
			if (pe->ps_grant_pending[macid] &&
			    done_gen == pe->ps_grant_pending[macid]) {
				pe->ps_grant_pending[macid] = 0;
				pe->ps_grant_done++;
				do_eosp = true;
				send_null = false;
			}
		}
		if (cancel_cnt != pe->ps_cancel_seen[macid]) {
			pe->ps_cancel_seen[macid] = cancel_cnt;
			if (!do_eosp && pe->ps_grant_pending[macid] &&
			    cancel_gen == pe->ps_grant_pending[macid]) {
				pe->ps_grant_pending[macid] = 0;
				pe->ps_grant_cancel++;
				do_eosp = true;
				send_null = pe->ps_grant_uapsd[macid];
				eosp_tid = pe->ps_grant_tid[macid];
			}
		}
		if (!do_eosp && pe->ps_grant_pending[macid] &&
		    time_after(jiffies, pe->ps_grant_deadline[macid])) {
			pe->ps_grant_pending[macid] = 0;
			pe->ps_grant_timeout++;
			do_eosp = true;
			send_null = pe->ps_grant_uapsd[macid];
			eosp_tid = pe->ps_grant_tid[macid];
		}
#endif
		ether_addr_copy(addr, pe->peer_addr[macid]);
		ether_addr_copy(bssid, pe->peer_bssid[macid]);
		spin_unlock_irqrestore(&pe->lock, flags);

#if WFO_HAS_PS_EOSP_ABI
		if (do_eosp && !is_zero_ether_addr(addr) &&
		    pe->host_ops->sta_eosp)
			pe->host_ops->sta_eosp(pe->host_ctx, addr, bssid,
					       send_null, eosp_tid);
#endif

		if (!READ_ONCE(pe->peer_authorized[macid]) &&
		    !READ_ONCE(pe->route_tim[macid]))
			continue;
		asleep = READ_ONCE(pe->peer_asleep[macid]);
		if (asleep) {
			dma_rmb();
			for (tid = 0; tid < 8; tid++)
				if (get_unaligned_le32(pe->tx.memory + 0x13000 +
						       (macid * 8 + tid) * 4))
					mask |= BIT(tid);
		}
		if (mask != READ_ONCE(pe->route_tim[macid])) {
			if (!is_zero_ether_addr(addr))
				pe->host_ops->sta_set_buffered(pe->host_ctx,
							       addr, bssid,
							       mask);
			WRITE_ONCE(pe->route_tim[macid], mask);
			if (asleep != READ_ONCE(pe->peer_asleep[macid]) &&
			    READ_ONCE(pe->running)) {
				WRITE_ONCE(pe->route_tim[macid], U16_MAX);
				queue_work_on(wfo_work_cpu(), system_wq,
					      &pe->ps_work);
			}
		}
	}
}

static void wfo_mc_invalidate_locked(struct wfo_pe *pe, unsigned int id)
{
	unsigned int i;

	lockdep_assert_held(&pe->lock);
	for (i = 0; i < RTL_AX_MC_CHANNELS; i++)
		if (memchr(pe->mc[i].ids, id, pe->mc[i].count))
			wfo_mc_revoke(pe, i);
}

static void wfo_mc_invalidate(struct wfo_pe *pe, unsigned int id, bool *ready)
{
	unsigned long flags;

	spin_lock_irqsave(&pe->lock, flags);
	*ready = false;
	wfo_mc_invalidate_locked(pe, id);
	spin_unlock_irqrestore(&pe->lock, flags);
}

#if IS_ENABLED(CONFIG_RTL9617C_WIFI) && defined(RTL9617C_WIFI_HAS_MCAST) && \
	RTL9617C_WIFI_HAS_MCAST >= 2
/* Publish the whole row with a new token. The low bits let PE1 find
 * the same row when dequeuing an original frame or private copy.
 */
static void wfo_mc_commit(struct wfo_pe *pe, unsigned int channel,
			  const u8 *ids, unsigned int n)
{
	struct wfo_mc_channel *ch = &pe->mc[channel];
	__le32 *row = wfo_mc_row(pe, channel);
	unsigned int i;
	u32 packed = 0;

	for (i = 0; i < n; i++)
		packed |= (u32)ids[i] << (8 * i);
	memcpy(ch->ids, ids, n);
	ch->count = n;
	ch->owned = true;
	pe->mc_epoch += RTL_AX_MC_CHANNELS;
	if (!pe->mc_epoch)
		pe->mc_epoch = RTL_AX_MC_CHANNELS;
	WRITE_ONCE(row[RTL_MC_SRC], cpu_to_le32(ch->key.source));
	WRITE_ONCE(row[RTL_MC_DST], cpu_to_le32(ch->key.group));
	WRITE_ONCE(row[RTL_MC_PORTS], cpu_to_le32(ch->key.ports));
	WRITE_ONCE(row[RTL_MC_IDS], cpu_to_le32(packed));
	dma_wmb();
	WRITE_ONCE(row[RTL_MC_TOKEN], cpu_to_le32(pe->mc_epoch | channel));
	dma_wmb();
	pe_tx_mb_write(pe, RTL_AX_MC_ENABLE * 4, 1);
	dma_wmb();
}

static bool wfo_mc_eligible(struct wfo_pe *pe, unsigned int id)
{
	return smp_load_acquire(&pe->mc_key_ready[id]) &&
	       pe->mc_ap_peer[id] && pe->peer_authorized[id] &&
	       !pe->peer_client[id] && pe->peer_netdev[id] &&
	       pe->peer_wifi_id[id] && pe->peer_has_key[id] &&
	       !pe->peer_asleep[id] &&
	       get_unaligned_le32(pe->tx.memory + 0x11a00 + id * 4);
}

/* Backoff follows a stream across slot reuse. */
static bool wfo_mc_backoff(struct wfo_pe *pe, const struct rtl_ax_mc_tuple *key,
			   int bridge, unsigned long delay)
{
	struct wfo_mc_retry *next = &pe->mc_retry[0];
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(pe->mc_retry); i++) {
		struct wfo_mc_retry *r = &pe->mc_retry[i];

		if (!r->bridge || time_after_eq(jiffies, r->until)) {
			r->bridge = 0;
			next = r;
		} else if (r->bridge == bridge && !memcmp(&r->key, key, sizeof(*key))) {
			return true;
		} else if (next->bridge && time_before(r->until, next->until)) {
			next = r;
		}
	}
	if (!delay)
		return false;
	next->key = *key;
	next->bridge = bridge;
	next->until = jiffies + delay;
	return true;
}

/* Called under fe->lock, with RTNL for non-NULL snapshots. Never call
 * back into FE or take state_lock. Failure withdraws this flow on all
 * participating radios via the FE rollback path.
 */
static int wfo_mc_update(void *ctx, unsigned int channel,
			 const struct rtl_mc_radio_set *set, bool fe_hit)
{
	struct wfo_pe *pe = ctx;
	struct wfo_mc_channel *ch;
	struct rtl_ax_mc_tuple key;
	u8 ids[RTL_AX_MC_LIMIT];
	unsigned long flags;
	unsigned int i, id;
	u32 pressure, submitted;
	__le32 *row;
	int ret = -EAGAIN;

	if (channel >= RTL_AX_MC_CHANNELS)
		return -EINVAL;
	ch = &pe->mc[channel];
	spin_lock_irqsave(&pe->lock, flags);
	if (!set) {
		if (ch->owned)
			wfo_mc_revoke(pe, channel);
		ch->owned = false;
		ret = 0;
		goto out;
	}
	if (!set->count || set->count > RTL_AX_MC_LIMIT ||
	    !READ_ONCE(pe->running) || !READ_ONCE(pe->tx_active) ||
	    !pe->ni_active || READ_ONCE(pe->dma_resetting))
		goto out;
	dma_rmb();
	if (pe_tx_mb_read(pe, RTL_AX_MC_VERSION * 4) != RTL_AX_MC_ABI)
		goto out;
	key.source = set->key.source;
	key.group = set->key.group;
	key.ports = (u32)set->key.sport << 16 | set->key.dport;
	row = wfo_mc_row(pe, channel);
	submitted = le32_to_cpu(READ_ONCE(row[RTL_MC_TX]));
	pressure = le32_to_cpu(READ_ONCE(row[RTL_MC_DROPS]));
	if (ch->owned) {
		if (ch->count != set->count || ch->bridge != set->bridge ||
		    memcmp(&ch->key, &key, sizeof(key)))
			goto out;
		/* The hash also serves wired listeners. Tolerate a single
		 * admission miss while TX is progressing, but fall back on
		 * repeated pressure or a radio that cannot submit packets.
		 */
		if (ch->recent_pressure && time_after_eq(jiffies, ch->pressure_until))
			ch->recent_pressure = false;
		if (ch->pressure != pressure) {
			if (pressure - ch->pressure > 1 || submitted == ch->submitted ||
			    ch->recent_pressure) {
				pe->mc_pressure_fallbacks++;
				wfo_mc_backoff(pe, &key, set->bridge, HZ);
				goto out;
			}
			ch->pressure = pressure;
			ch->recent_pressure = true;
			ch->pressure_until = jiffies + HZ;
		}
		/* Work also runs on membership events. A single empty poll
		 * need not end a busy period, but hits separated by a full
		 * timeout must never be combined into one stalled interval.
		 */
		if (submitted != ch->submitted) {
			ch->submitted = submitted;
			ch->stalled = false;
		} else if (fe_hit) {
			unsigned long now = jiffies;

			if (!ch->stalled || time_after_eq(now, ch->last_hit + HZ / 2)) {
				ch->stalled_since = now;
				ch->stalled = true;
			} else if (time_after_eq(now, ch->stalled_since + HZ / 2)) {
				pe->mc_stall_fallbacks++;
				wfo_mc_backoff(pe, &key, set->bridge, 5 * HZ);
				goto out;
			}
			ch->last_hit = now;
		}
	} else if (wfo_mc_backoff(pe, &key, set->bridge, 0)) {
		goto out;
	}
	for (i = 0; i < set->count; i++) {
		struct net_device *dev = __dev_get_by_index(&init_net, set->sta[i].ifindex);

		if (!dev)
			goto out;
		ids[i] = 0;
		for (id = 1; id < RTL9617C_WFO_MAX_MACIDS && id <= RTL_AX_MC_PEER_MASK; id++) {
			if (!smp_load_acquire(&pe->mc_route_ready[id]) ||
			    pe->peer_netdev[id] != dev ||
			    !ether_addr_equal(pe->peer_addr[id], set->sta[i].addr))
				continue;
			if (ids[i] || !wfo_mc_eligible(pe, id))
				goto out;
			ids[i] = id;
		}
		if (!ids[i] || memchr(ids, ids[i], i))
			goto out;
	}
	if (ch->owned) {
		if (memcmp(ch->ids, ids, set->count))
			goto out;
	} else {
		ch->key = key;
		ch->bridge = set->bridge;
		ch->pressure = pressure;
		ch->submitted = submitted;
		ch->stalled = false;
		ch->recent_pressure = false;
		wfo_mc_commit(pe, channel, ids, set->count);
	}
	ret = 0;
out:
	spin_unlock_irqrestore(&pe->lock, flags);
	return ret;
}

static void wfo_mc_register(struct wfo_pe *pe)
{
	int ret;

	BUILD_BUG_ON(RTL_MC_STATIONS != RTL_AX_MC_LIMIT);
	BUILD_BUG_ON(RTL_MC_CHANNELS != RTL_AX_MC_CHANNELS);
	if (!mcast_m2u || !pe->ni_active || !pe->ni_reset_registered ||
	    pe_tx_mb_read(pe, RTL_AX_MC_VERSION * 4) != RTL_AX_MC_ABI)
		return;
	ret = rtl9617c_ni_mc_register_channels(pe->ni_dev, pe->slot, wfo_mc_update, pe);
	if (ret)
		dev_warn(pe->host_dma_dev, "PE multicast registration failed (%d)\n", ret);
	else
		WRITE_ONCE(pe->mc_registered, true);
}

static void wfo_mc_unregister(struct wfo_pe *pe)
{
	if (pe->mc_registered) {
		rtl9617c_ni_mc_unregister_channels(pe->ni_dev, pe->slot, pe);
		WRITE_ONCE(pe->mc_registered, false);
	}
}
#else
static inline void wfo_mc_register(struct wfo_pe *pe) {}
static inline void wfo_mc_unregister(struct wfo_pe *pe) {}
#endif

static void wfo_route_peer(struct wfo_pe *pe, unsigned int macid, bool add)
{
#if IS_ENABLED(CONFIG_RTL9617C_WIFI)
	unsigned int destination = add ? 16 + pe->ni_info.cpu : 0;
	struct net_device *ndev;

	if (!pe->ni_dev || !pe->ni_active || !macid ||
	    macid >= RTL9617C_WFO_MAX_MACIDS)
		return;
	wfo_mc_invalidate(pe, macid, &pe->mc_route_ready[macid]);
	ndev = wfo_peer_netdev_get(pe, macid);
	if (!ndev)
		return;
	if (!rtl9617c_ni_wifi_peer_route(pe->ni_dev, ndev, pe->peer_addr[macid],
					 destination) && add)
		smp_store_release(&pe->mc_route_ready[macid], true);
	dev_put(ndev);
#endif
}

static int wfo_tx_pause(struct wfo_pe *pe)
{
	u32 consumed, acknowledged, pe_command;
	int ret;

	if (!READ_ONCE(pe->tx_active))
		return 0;
	ret = read_poll_timeout(get_unaligned_le32, consumed,
				consumed == pe->tx_producer,
				10, 100000, false,
				pe->tx.memory + PE_PROBE_MAILBOX + 36);
	if (ret)
		return ret;
	pe_command = pe->tx_command + 2;
	pe_tx_mb_write(pe, 12, pe_command);
	dma_wmb();
	ret = read_poll_timeout(get_unaligned_le32, acknowledged,
				acknowledged == pe_command,
				10, 100000, false,
				pe->tx.memory + PE_PROBE_MAILBOX + 16);
	if (!ret) {
		pe->tx_command = pe_command;
		WRITE_ONCE(pe->tx_opened, false);
	}
	return ret;
}

static void wfo_tx_open(struct wfo_pe *pe)
{
	unsigned long flags;

	if (!READ_ONCE(pe->tx_active))
		return;
	spin_lock_irqsave(&pe->lock, flags);
	pe->tx_command += 2;
	pe_tx_mb_write(pe, 12, pe->tx_command | 1);
	dma_wmb();
	WRITE_ONCE(pe->tx_opened, true);
	pe->tx_paused = false;
	wfo_tx_wake_check(pe);
	if (pe->tx_queues_stopped && READ_ONCE(pe->running) && pe->tx_active &&
	    !hrtimer_active(&pe->credit_timer))
		hrtimer_start(&pe->credit_timer,
			      ns_to_ktime(500U * NSEC_PER_USEC),
			      HRTIMER_MODE_REL_SOFT);
	spin_unlock_irqrestore(&pe->lock, flags);
}

static void wfo_rx_open(struct wfo_pe *pe)
{
	if (!READ_ONCE(pe->rx_owned))
		return;
	pe->rx_command += 2;
	pe_rx_mb_write(pe, 12, pe->rx_command | 1);
	dma_wmb();
}

static int wfo_rx_pause(struct wfo_pe *pe)
{
	u32 acknowledged, command;
	int ret;

	if (!READ_ONCE(pe->rx_owned) || !pe->rx.memory)
		return 0;
	command = pe->rx_command + 2;
	pe_rx_mb_write(pe, 12, command);
	dma_wmb();
	ret = read_poll_timeout(get_unaligned_le32, acknowledged,
				acknowledged == command, 10, 100000, false,
				pe->rx.memory + PE_PROBE_MAILBOX + 16);
	if (!ret)
		pe->rx_command = command;
	return ret;
}

static bool wfo_tx_slot_pending(struct wfo_pe *pe, unsigned int macid,
				unsigned int tid, unsigned int key, bool by_key)
{
	unsigned long flags;
	unsigned int id;
	bool pending = false;

	spin_lock_irqsave(&pe->lock, flags);
	for_each_set_bit(id, pe->tx_pending, WFO_PE_TX_ENTRIES) {
		if (by_key ? (pe->tx_slots[id].encrypted &&
			      pe->tx_slots[id].key_index == key) :
			     (!macid || (pe->tx_slots[id].macid == macid &&
					 (tid == IEEE80211_NUM_TIDS ||
					  pe->tx_slots[id].tid == tid)))) {
			pending = true;
			break;
		}
	}
	spin_unlock_irqrestore(&pe->lock, flags);
	return pending;
}

static int wfo_flush_key(void *wfo_ctx, unsigned int index)
{
	struct wfo_pe *pe = wfo_ctx;
	unsigned long flags;
	int ret;

	if (!pe || !READ_ONCE(pe->tx_active))
		return 0;
	if (READ_ONCE(pe->csa_pause_depth) > 0 && !READ_ONCE(pe->tx_opened))
		return -EBUSY;
	spin_lock_irqsave(&pe->lock, flags);
	if (!READ_ONCE(pe->tx_active) || !pe->tx.memory) {
		spin_unlock_irqrestore(&pe->lock, flags);
		return 0;
	}
	if (READ_ONCE(pe->csa_pause_depth) > 0 && !READ_ONCE(pe->tx_opened)) {
		spin_unlock_irqrestore(&pe->lock, flags);
		return -EBUSY;
	}
	pe_tx_mb_write(pe, 312, pe_tx_mb_read(pe, 312) + 1);
	dma_wmb();
	spin_unlock_irqrestore(&pe->lock, flags);
	ret = wait_event_timeout(pe->wait,
				 !READ_ONCE(pe->running) ||
				 !READ_ONCE(pe->tx_active) ||
				 (READ_ONCE(pe->csa_pause_depth) > 0 &&
				  !READ_ONCE(pe->tx_opened)) ||
				 !wfo_tx_slot_pending(pe, 0, IEEE80211_NUM_TIDS,
						      index, true),
				 msecs_to_jiffies(1000)) ? 0 : -ETIMEDOUT;
	if (!ret && READ_ONCE(pe->csa_pause_depth) > 0 &&
	    !READ_ONCE(pe->tx_opened))
		ret = -EBUSY;
	spin_lock_irqsave(&pe->lock, flags);
	if (pe->tx.memory && READ_ONCE(pe->tx_active)) {
		u32 cur = pe_tx_mb_read(pe, 312);

		if (cur > 0)
			pe_tx_mb_write(pe, 312, cur - 1);
		dma_wmb();
	}
	spin_unlock_irqrestore(&pe->lock, flags);
	return ret;
}

static void wfo_flush(void *wfo_ctx, bool drop)
{
	struct wfo_pe *pe = wfo_ctx;
	unsigned long flags;

	if (!pe || !READ_ONCE(pe->tx_active) || drop)
		return;
	spin_lock_irqsave(&pe->lock, flags);
	if (!READ_ONCE(pe->tx_active) || !pe->tx.memory) {
		spin_unlock_irqrestore(&pe->lock, flags);
		return;
	}
	pe_tx_mb_write(pe, 312, pe_tx_mb_read(pe, 312) + 1);
	dma_wmb();
	spin_unlock_irqrestore(&pe->lock, flags);
	wait_event_timeout(pe->wait,
			   !READ_ONCE(pe->running) ||
			   !READ_ONCE(pe->tx_active) ||
			   !wfo_tx_slot_pending(pe, 0, IEEE80211_NUM_TIDS,
						0, false),
			   msecs_to_jiffies(500));
	spin_lock_irqsave(&pe->lock, flags);
	if (pe->tx.memory && READ_ONCE(pe->tx_active)) {
		u32 cur = pe_tx_mb_read(pe, 312);

		if (cur > 0)
			pe_tx_mb_write(pe, 312, cur - 1);
		dma_wmb();
	}
	spin_unlock_irqrestore(&pe->lock, flags);
}

static void wfo_tx_slots_release(struct wfo_pe *pe)
{
	unsigned long flags;
	unsigned int id;

	for (id = 0; id < WFO_PE_TX_ENTRIES; id++) {
		struct wfo_pe_tx_slot slot;

		spin_lock_irqsave(&pe->lock, flags);
		if (!pe->tx_slots[id].skb) {
			spin_unlock_irqrestore(&pe->lock, flags);
			continue;
		}
		slot = pe->tx_slots[id];
		pe->tx_slots[id].skb = NULL;
		pe->tx_slots[id].mapping = NULL;
		__clear_bit(id, pe->tx_pending);
		spin_unlock_irqrestore(&pe->lock, flags);

		wfo_tx_unmap(pe, &slot);
		pe->host_ops->free_tx_skb(pe->host_ctx, slot.skb);
	}
}

static int wfo_rx_context_stop(struct wfo_pe *pe)
{
	u8 *mailbox = pe_rx_mb(pe);
	u8 *tx_mailbox = pe_tx_mb(pe);
	unsigned int i;
	int pause_ret, stop_ret;

	if (!READ_ONCE(pe->rx_owned))
		return 0;
	pause_ret = wfo_rx_pause(pe);
	stop_ret = pe_probe_stop(&pe->rx);
	WRITE_ONCE(pe->rx_owned, false);
	wfo_sync_host_state(pe);

	cancel_delayed_work_sync(&pe->work);
	if (stop_ret) {
		dev_err(pe->host_dma_dev,
			"wfo radio%u PE0 RX stop failed (pause=%d stop=%d); skipping live ring recycle\n",
			pe->slot, pause_ret, stop_ret);
		return stop_ret;
	}
	for (i = 0; i < 8 && get_unaligned_le32(tx_mailbox + 296) !=
			     get_unaligned_le32(tx_mailbox + 292); i++)
		wfo_rx_forward_drain(pe);
	for (i = 0; i < 8 && get_unaligned_le32(mailbox + 380) !=
			     get_unaligned_le32(mailbox + 376); i++)
		wfo_rx_work_drain(pe);
	wfo_uplink_sync(pe);
	wfo_rx_work_recycle(pe);

	for (i = 0; i < WFO_PE_RX_ENTRIES; i++)
		pe->rx_slot_ids[i] = get_unaligned_le32(pe->rx.memory +
							RTL_AX_RX_SLOT_MAP + i * 4);
	pe->rx_consumer = get_unaligned_le32(mailbox + 324);
	pe->rx_tag = get_unaligned_le32(mailbox + 328);
	pe->rpq_consumer = get_unaligned_le32(tx_mailbox + 280);
	pe->rpq_tag = get_unaligned_le32(tx_mailbox + 284);
	put_unaligned_le32(0, tx_mailbox + 272);
	put_unaligned_le32(0, tx_mailbox + RTL_AX_RX_EVENT_CONTEXT * 4);
	put_unaligned_le32(0, mailbox + 320);
	dma_wmb();
	for (i = 0; i < 2; i++)
		pe->dfs_epoch[i] = get_unaligned_le32((i ? tx_mailbox : mailbox) +
						      (RTL_AX_PE_DFS_EPOCH + i) * 4);
	return pause_ret;
}

static bool wfo_peer_ni_drained(struct wfo_pe *pe, unsigned int macid)
{
	unsigned int i;

	if (!pe->tx.memory)
		return true;
	dma_rmb();
	if (get_unaligned_le32(pe->tx.memory + 0x11800 + macid * 4))
		return false;
	for (i = 0; i < 8; i++)
		if (get_unaligned_le32(pe->tx.memory + 0x18000 +
				       (macid * 8 + i) * 4))
			return false;
	for (i = 0; i < 4; i++)
		if (get_unaligned_le32(pe->tx.memory + RTL_AX_TX_NI_AC_PENDING +
				       (macid * 4 + i) * 4))
			return false;
	return true;
}

static void wfo_drain_peer_ni(struct wfo_pe *pe, unsigned int macid)
{
	unsigned long flags;
	bool wait_notified = false;
	ktime_t deadline;

	if (!READ_ONCE(pe->tx_active) || !pe->tx.memory ||
	    !READ_ONCE(pe->tx_opened) || in_atomic() ||
	    wfo_peer_ni_drained(pe, macid))
		return;

	deadline = ktime_add_ms(ktime_get(), 50);
	spin_lock_irqsave(&pe->lock, flags);
	if (pe->tx.memory && READ_ONCE(pe->tx_active)) {
		pe_tx_mb_write(pe, 312, pe_tx_mb_read(pe, 312) + 1);
		dma_wmb();
		wait_notified = true;
	}
	spin_unlock_irqrestore(&pe->lock, flags);
	while (!wfo_peer_ni_drained(pe, macid) &&
	       READ_ONCE(pe->running) &&
	       READ_ONCE(pe->tx_active) &&
	       READ_ONCE(pe->tx_opened) &&
	       ktime_before(ktime_get(), deadline))
		usleep_range(50, 100);
	if (wait_notified) {
		spin_lock_irqsave(&pe->lock, flags);
		if (pe->tx.memory && READ_ONCE(pe->tx_active)) {
			u32 cur = pe_tx_mb_read(pe, 312);

			if (cur > 0)
				pe_tx_mb_write(pe, 312, cur - 1);
			dma_wmb();
		}
		spin_unlock_irqrestore(&pe->lock, flags);
	}
}

static void wfo_peer_tables_clear(struct wfo_pe *pe, unsigned int macid)
{
	unsigned long flags;
	unsigned int i;
	bool paused_pe = false, live_pe;

	/*
	 * 1. Block new PE1/PE0 admissions and withdraw FE peer route FIRST so
	 * PE1 never transmits unencrypted/stale-MAC frames and immediately
	 * retires any queued NI_TID_HEAD buffers back to the NI EQ pool.
	 */
	wfo_mc_invalidate(pe, macid, &pe->mc_route_ready[macid]);
	pe->mc_ap_peer[macid] = false;
	pe->mc_key_ready[macid] = false;
	if (pe->tx.memory) {
		put_unaligned_le32(0, pe->tx.memory + 0x11a00 + macid * 4);
		dma_wmb();
	}
	mutex_lock(&pe->uplink_lock);
	if (pe->uplink_states) {
		put_unaligned_le32(0, pe->uplink_states + 0x10000 + macid * 4);
		put_unaligned_le32(0, pe->uplink_states + 0x10200 + macid * 4);
		dma_wmb();
	}
	mutex_unlock(&pe->uplink_lock);
	wfo_route_peer(pe, macid, false);

	live_pe = READ_ONCE(pe->tx_active) && pe->tx.memory &&
		  READ_ONCE(pe->tx_opened) &&
		  !READ_ONCE(pe->csa_pause_depth) && !in_atomic();
	if (live_pe) {
		wfo_drain_peer_ni(pe, macid);

		spin_lock_irqsave(&pe->lock, flags);
		pe->tx_paused = true;
		spin_unlock_irqrestore(&pe->lock, flags);

		if (!wfo_tx_pause(pe)) {
			paused_pe = true;
		} else {
			spin_lock_irqsave(&pe->lock, flags);
			pe->tx_paused = false;
			wfo_tx_wake_check(pe);
			spin_unlock_irqrestore(&pe->lock, flags);
		}
	}

	if (pe->tx.memory) {
		memset(pe->tx.memory + 0x10000 + macid * 8 * 4, 0, 8 * 4);
		memset(pe->tx.memory + 0xd000 + macid * 32, 0, 32);
		memset(pe->tx.memory + 0x12000 + macid * 8 * 4, 0, 8 * 4);
		memset(pe->tx.memory + 0xe400 + macid * 8, 0, 8);
		memset(pe->tx.memory + RTL_AX_TX_PEER_BSSID + macid * 8, 0, 8);
		memset(pe->tx.memory + 0xe800 + macid * 16, 0, 16);
		memset(pe->tx.memory + RTL_AX_NI_PS_CANCEL + macid * 8, 0, 8);
		memset(pe->tx.memory + RTL_AX_NI_PS_GRANT_STATE + macid * 8, 0, 8);
		memset(pe->tx.memory + RTL_AX_NI_PS_DONE + macid * 8, 0, 8);
		put_unaligned_le32(0, pe->tx.memory + RTL_AX_NI_PS_VERSION + macid * 4);
		put_unaligned_le32(0, pe->tx.memory + RTL_AX_NI_PS_TIMEOUT + macid * 4);
		memset(pe->tx.memory + 0x18000 + macid * 32, 0, 32);
		memset(pe->tx.memory + RTL_AX_TX_PEER_STATS + macid * 8, 0, 8);
		put_unaligned_le32(0, pe->tx.memory + RTL_AX_TX_PEER_ACKS + macid * 4);
		memset(pe->tx.memory + RTL_AX_NI_TX_ACTIVITY + macid * 32, 0, 32);
		put_unaligned_le32(0, pe->tx.memory + 0xe200 + macid * 4);
		put_unaligned_le32(0, pe->tx.memory + RTL_AX_TX_PEER_AMSDU + macid * 4);
		memset(pe->tx.memory + RTL_AX_TX_PEER_FLOWS + macid * 256, 0, 256);
		memset(pe->tx.memory + RTL_AX_TX_AMSDU_QUEUES + macid * 128, 0, 128);
		memset(pe->tx.memory + RTL_AX_TX_NI_AC_PENDING + (macid * 4) * 4,
		       0, 4 * 4);
		for (i = 0; i < 4; i++)
			put_unaligned_le32(0, pe->tx.memory +
					   RTL_AX_TX_ARM_AC_PENDING +
					   (macid * 4 + i) * 4);
		put_unaligned_le32(0, pe->tx.memory + 0x11a00 + macid * 4);
		dma_wmb();
	}

	spin_lock_irqsave(&pe->lock, flags);
	pe->peer_gen[macid]++;
	memset(pe->ac_pending[macid], 0, sizeof(pe->ac_pending[macid]));
	pe->peer_is_sta[macid] = false;
	eth_zero_addr(pe->peer_addr[macid]);
	eth_zero_addr(pe->peer_bssid[macid]);
	pe->peer_wifi_id[macid] = 0;
	WRITE_ONCE(pe->peer_has_key[macid], false);
	pe->peer_key_required[macid] = false;
	WRITE_ONCE(pe->peer_keyidx[macid], 0);
	pe->peer_qos[macid] = false;
	pe->peer_client[macid] = false;
	pe->peer_asleep[macid] = false;
	pe->peer_authorized[macid] = false;
	pe->peer_preload[macid] = false;
	WRITE_ONCE(pe->peer_short_wd[macid], false);
	pe->peer_swd_capable[macid] = false;
	WRITE_ONCE(pe->peer_a4[macid], false);
	clear_bit(macid, pe->preload_peers);
	pe->peer_offloaded[macid] = false;
	pe->peer_rates[macid] = 0;
	WRITE_ONCE(pe->peer_key_word[macid], 0);
	pe->peer_ampdu_density[macid] = 0;
	pe->peer_bw[macid] = 0;
	pe->peer_ra_rate[macid] = 0;
	pe->peer_min_hw_rate[macid] = 0;
	pe->peer_pn_base[macid] = 0;
	pe->peer_pn_ni_pkts_seen[macid] = 0;
	pe->peer_pn_ni_pkts_accum[macid] = 0;
	pe->peer_pn_arm_mpdus[macid] = 0;
	spin_unlock_irqrestore(&pe->lock, flags);

	wfo_peer_netdev_set(pe, macid, NULL);
	wfo_a4_wid_clear_macid(pe, macid);
	memset(pe->tx_activity_seen[macid], 0, sizeof(pe->tx_activity_seen[macid]));
	memset(pe->ba_retry[macid], 0, sizeof(pe->ba_retry[macid]));
	memset(pe->peer_tx_ba[macid], 0, sizeof(pe->peer_tx_ba[macid]));
	memset(&pe->traffic[macid], 0, sizeof(pe->traffic[macid]));
	pe->peer_rx_ba0[macid] = 0;
	pe->peer_arm_rx_bytes[macid] = 0;
	pe->peer_arm_tx_bytes[macid] = 0;
	pe->peer_arm_tx_pkts[macid] = 0;
	pe->peer_ni_tx_bytes_seen[macid] = 0;
	pe->peer_ni_tx_acks_seen[macid] = 0;
	memset(pe->peer_ni_ac_seen[macid], 0, sizeof(pe->peer_ni_ac_seen[macid]));
	memset(&pe->bfee[macid], 0, sizeof(pe->bfee[macid]));
	pe->route_tim[macid] = 0;
	pe->ps_grant_pending[macid] = 0;
	pe->ps_done_seen[macid] = 0;
	pe->ps_cancel_seen[macid] = 0;
	pe->ps_grant_deadline[macid] = 0;
	pe->ps_grant_uapsd[macid] = false;
	pe->ps_grant_tid[macid] = 0;

	if (paused_pe && !READ_ONCE(pe->csa_pause_depth))
		wfo_tx_open(pe);
}

static u64 wfo_tsf(struct wfo_pe *pe)
{
	u32 high, low;
	unsigned int i;

	for (i = 0; i < 8; i++) {
		high = wfo_read32(pe, R_AX_TSFTR_HIGH_P0);
		low = wfo_read32(pe, R_AX_TSFTR_LOW_P0);
		if (high == wfo_read32(pe, R_AX_TSFTR_HIGH_P0))
			break;
	}
	return ((u64)high << 32) | low;
}

static unsigned int wfo_peer_flows(struct wfo_pe *pe, unsigned int macid)
{
	struct rtl_ax_traffic_flow flows[8] = {};
	unsigned int i, active = 0;
	u64 pe_now;

	if (!READ_ONCE(pe->tx_active) || !pe->tx.memory)
		return 0;
	dma_rmb();
	memcpy(flows, pe->tx.memory + RTL_AX_TX_PEER_FLOWS + macid * 256,
	       sizeof(flows));
	pe_now = wfo_tsf(pe);
	for (i = 0; i < ARRAY_SIZE(flows); i++) {
		if (flows[i].valid &&
		    rtl_ax_traffic_flow_age(&flows[i], pe_now) <= 80000 &&
		    flows[i].average > 50)
			active++;
	}
	return active;
}

static void wfo_write_peer_w5(struct wfo_pe *pe, unsigned int macid)
{
	u32 w5;

	if (!pe->tx.memory || !macid || macid >= RTL9617C_WFO_MAX_MACIDS)
		return;
	w5 = ((u32)(pe->peer_ampdu_density[macid] & 7) << 8) |
	     pe->peer_key_word[macid] |
	     (pe->peer_preload[macid] ? RTL_AX_TX_AGG_PRELOAD : 0) |
	     (pe->peer_key_required[macid] ? RTL_AX_TX_KEY_REQUIRED : 0);
	put_unaligned_le32(w5, pe->tx.memory + 0xd000 + macid * 32 + 20);
	dma_wmb();
}

static void wfo_rate_caps_from_sta(struct wfo_pe *pe,
				   const struct rtl9617c_wfo_sta_caps *caps,
				   u32 *rate_out, u32 *caps_out)
{
	bool band5g = pe->slot == 0;
	unsigned int max_amsdu = caps->max_amsdu_len;
	u32 amsdu_cap = 0, rate, hw_caps;
	u8 bw = caps->bw;

	if (max_amsdu)
		amsdu_cap = min_t(u32, max_amsdu,
				  caps->has_he && max_amsdu >= 11454 ?
				  10896 : max_amsdu >= 7935 ? 7433 : 3793);
	hw_caps = BIT(17) | (amsdu_cap << 18);

	if (caps->has_he) {
		rate = 0x180 | (caps->ldpc ? BIT(21) : 0);
	} else if (caps->has_vht) {
		rate = 0x100 | (caps->ldpc ? BIT(21) : 0);
		hw_caps |= caps->ht_mcs_mask | (caps->sgi ? BIT(16) : 0);
	} else if (caps->has_ht) {
		rate = 0x80 | (caps->ldpc ? BIT(21) : 0);
		hw_caps |= caps->ht_mcs_mask | (caps->sgi ? BIT(16) : 0);
	} else {
		rate = caps->min_hw_rate ? (caps->min_hw_rate & 0x1ffU) :
		       (band5g ? WFO_HW_RATE_OFDM6 : WFO_HW_RATE_CCK1);
		hw_caps = BIT(17);
		bw = 0;
	}
	rate |= (u32)bw << 16;
	if (caps->smps_dynamic)
		rate |= BIT(22);
	*rate_out = rate;
	*caps_out = hw_caps;
}

static bool wfo_traffic_wmm_update(struct wfo_pe_traffic_wmm *w,
				   const u32 ac[4], u64 now_ns)
{
	u64 elapsed_ms = div_u64(now_ns - w->sample_ns, NSEC_PER_MSEC);
	unsigned int i;
	bool hi_prio = false;
	u8 streams = 0;

	if (!elapsed_ms)
		return w->enabled;
	w->sample_ns = now_ns;
	for (i = 0; i < 4; i++) {
		u32 pps_thresh = i == 3 ? 40U : i == 2 ? 80U : 200U;
		u32 delta = (u32)(ac[i] - w->ac_seen[i]);

		if (delta && (u64)delta * 1000ULL >= (u64)pps_thresh * elapsed_ms) {
			streams++;
			if (i >= 2)
				hi_prio = true;
		}
		w->ac_seen[i] = ac[i];
	}
	/* Only enter WMM contention mode (zero BE TXOP + SWQ quota) when
	 * higher-priority VI/VO traffic sustains concurrency with another AC
	 * for >=400 ms. Concurrent BE + lower-priority BK (e.g. ISP/CDN DSCP
	 * CS1 marking) must not strip BE TXOP; swq_tid_limit already keeps BE
	 * from exhausting SWQ against BK. */
	if (streams > 1 && hi_prio) {
		u64 hold_ms = w->hold_ms + elapsed_ms;

		w->hold_ms = hold_ms >= 400 ? 6400 : (u32)hold_ms;
		if (streams > w->streams)
			w->streams = streams;
		if (w->hold_ms >= 400)
			w->enabled = true;
	} else {
		w->hold_ms = w->hold_ms > elapsed_ms ?
			     w->hold_ms - (u32)elapsed_ms : 0;
		if (w->hold_ms < 400) {
			w->hold_ms = 0;
			w->streams = 1;
			w->enabled = false;
		}
	}
	return w->enabled;
}

static u8 wfo_traffic_mode(u32 tx, u32 rx)
{
	if (tx > 8192 && tx > (rx << 3))
		return 1;
	if (rx > 8192 && rx > (tx << 3))
		return 2;
	if (tx > 8192 && rx > 8192)
		return 3;
	return 0;
}

static void wfo_traffic_sample(struct wfo_pe_traffic_peer *p, u32 tx, u32 rx,
			       u32 packets, u64 now_ns)
{
	u64 elapsed_us = div_u64(now_ns - p->sample_ns, NSEC_PER_USEC);

	if (!elapsed_us)
		return;
	p->sample_ns = now_ns;
	p->tx_kbits = div64_u64((u64)(u32)(tx - p->tx_seen) * 8 * USEC_PER_SEC,
				elapsed_us * 1024);
	p->rx_kbits = div64_u64((u64)(u32)(rx - p->rx_seen) * 8 * USEC_PER_SEC,
				elapsed_us * 1024);
	p->packets = div64_u64((u64)(u32)(packets - p->packets_seen) * 2 *
			       USEC_PER_SEC, elapsed_us);
	p->tx_seen = tx;
	p->rx_seen = rx;
	p->packets_seen = packets;
	p->smooth_tx = p->smooth_tx * 6 / 10 + p->tx_kbits * 4 / 10;
	p->smooth_rx = p->smooth_rx * 6 / 10 + p->rx_kbits * 4 / 10;
	p->mode = wfo_traffic_mode(p->tx_kbits, p->rx_kbits);
	p->smooth_mode = wfo_traffic_mode(p->smooth_tx, p->smooth_rx);
}

static void wfo_bfee_init(struct wfo_pe *pe)
{
	if (!wfo_is_8852c_mac(pe))
		return;
	wfo_write32_set(pe, 0xcd78, BIT(2));
	wfo_write32(pe, 0xcd8c, 0x29292911);
	wfo_write32(pe, 0xcd80, 0xff000007);
	wfo_write32_set(pe, 0xcd88, 0x10520000);
	wfo_write32_set(pe, 0xce64, 0x03000000);
}

static u16 wfo_bfee_encode(const struct wfo_pe_bfee_params *params)
{
	return params->nc | (params->nr << 3) | (params->cb << 8) | BIT(10);
}

static struct wfo_pe_bfee_params
wfo_bfee_params_from_caps(struct wfo_pe *pe,
			  const struct rtl9617c_wfo_sta_caps *caps)
{
	struct wfo_pe_bfee_params params = {};
	u8 dimensions, nss;

	if (!wfo_is_8852c_mac(pe) || !caps || !caps->bfee_capable)
		return params;
	dimensions = caps->bfee_dimensions;
	nss = caps->smps_static ? 1 : min_t(u8, caps->rx_nss, 2);
	params.he = caps->bfee_he;
	params.cb = caps->bfee_cb;
	params.nr = min_t(u8, dimensions, WFO_PE_BFEE_MAX_STS);
	params.nc = min_t(u8, nss ? nss - 1 : 0, params.nr);
	params.rrsc = 0x11 | (caps->has_ht ? 0x2900U : 0) |
		      (caps->has_vht ? 0x290000U : 0) |
		      (params.he ? 0x29000000U : 0);
	return params;
}

static void wfo_bfee_set_peer(struct wfo_pe *pe, unsigned int macid,
			      struct wfo_pe_bfee_params params)
{
	struct wfo_pe_bfee_params shared[2] = {};
	unsigned int id;
	u16 csi[2];
	u32 rrsc;

	if (!wfo_is_8852c_mac(pe))
		return;
	mutex_lock(&pe->uplink_lock);
	if (!params.rrsc && !pe->bfee[macid].rrsc)
		goto unlock;
	pe->bfee[macid] = params;
	for (id = 1; id < ARRAY_SIZE(pe->bfee); id++) {
		const struct wfo_pe_bfee_params *peer = &pe->bfee[id];
		struct wfo_pe_bfee_params *common = &shared[peer->he];

		if (!peer->rrsc)
			continue;
		if (!common->rrsc) {
			*common = *peer;
			continue;
		}
		common->nc = min(common->nc, peer->nc);
		common->nr = min(common->nr, peer->nr);
		common->cb &= peer->cb;
		common->rrsc |= peer->rrsc;
	}
	if (!pe->bfee_active) {
		pe->bfee_default[0] = wfo_read16(pe, 0xcd88);
		pe->bfee_default[1] = wfo_read16(pe, 0xcd94);
	}
	for (id = 0; id < ARRAY_SIZE(shared); id++)
		csi[id] = shared[id].rrsc ? wfo_bfee_encode(&shared[id]) :
					    pe->bfee_default[id];
	rrsc = shared[0].rrsc | shared[1].rrsc;
	if (rrsc)
		wfo_write32_set(pe, 0xcd88, BIT(28));
	else
		wfo_write32_clr(pe, 0xcd88, BIT(28));
	wfo_write16(pe, 0xcd88, csi[0]);
	wfo_write16(pe, 0xcd94, csi[1]);
	wfo_write32(pe, 0xcd8c, rrsc ? rrsc : 0x29292911);
	pe->bfee_active = !!rrsc;
unlock:
	mutex_unlock(&pe->uplink_lock);
}

static void wfo_bfee_restore_default(struct wfo_pe *pe)
{
	if (!wfo_is_8852c_mac(pe))
		return;
	mutex_lock(&pe->uplink_lock);
	if (pe->bfee_active) {
		wfo_write32_clr(pe, 0xcd88, BIT(28));
		wfo_write16(pe, 0xcd88, pe->bfee_default[0]);
		wfo_write16(pe, 0xcd94, pe->bfee_default[1]);
		wfo_write32(pe, 0xcd8c, 0x29292911);
		pe->bfee_active = false;
	}
	memset(pe->bfee, 0, sizeof(pe->bfee));
	mutex_unlock(&pe->uplink_lock);
}

static bool wfo_rate_is_low(u16 rate)
{
	if (!rate)
		return false;
	if (rate < 0x80)
		return true;
	if (rate < 0x100)
		return (rate & 7U) <= 3U;
	return (rate & 0xfU) <= 3U;
}

static bool wfo_rate_is_mid(u16 rate)
{
	unsigned int mcs;

	if (rate < 0x80)
		return false;
	mcs = rate < 0x100 ? (rate & 7U) : (rate & 0xfU);
	return mcs >= 4U && mcs <= 6U;
}

static bool wfo_traffic_high_rate(const struct wfo_pe_traffic_peer *p)
{
	u16 rate = p->rate;

	return rate == 0x8e || rate == 0x8f ||
	       (rate >= 0x117 && rate <= 0x119) ||
	       (rate >= 0x197 && rate <= 0x19b) ||
	       ((p->nss == 1 || (p->smooth_tx >> 10) > 300) &&
		(rate == 0x87 ||
		 (rate >= 0x107 && rate <= 0x109) ||
		 (rate >= 0x187 && rate <= 0x18b)));
}

static u16 wfo_traffic_amsdu_size(u8 num)
{
	return num < 2 ? 0 : num <= 2 ? 3793 : num <= 4 ? 7433 : 10896;
}

static void wfo_traffic_amsdu(struct wfo_pe_traffic_peer *p)
{
	u32 tp = p->smooth_tx >> 10;
	u8 cur = p->amsdu_num;
	bool high = wfo_traffic_high_rate(p);
	bool mid = wfo_rate_is_mid(p->rate);
	u8 num;

	if (p->smooth_mode == 2 && tp < 32)
		num = 0;
	else if (p->bandwidth == 3 &&
		 (tp > 1300 || (cur >= 7 && tp > 1150)))
		num = p->max_num <= 4 ? p->max_num : 7;
	else if (!p->mode && !p->smooth_mode)
		num = (p->he && p->band5g && (!p->rate || high)) ?
		      p->max_num : ((mid || high) && p->max_num >= 2 ? 2 : 0);
	else if (high ||
		 tp > (p->band5g ? 600 : 300) ||
		 (cur >= p->max_num && p->max_num > 2 &&
		  tp > (p->band5g ? 500 : 240)))
		num = p->max_num;
	else if (tp > (p->band5g ? 300 : 100) ||
		 (cur >= 4 && tp > (p->band5g ? 240 : 75)))
		num = max_t(u8, p->max_num / 2, 2);
	else if (mid ||
		 tp > (p->band5g ? 64 : 32) ||
		 (cur >= 2 && tp > (p->band5g ? 40 : 20)))
		num = min_t(u8, p->max_num, 2);
	else
		num = 0;
	if (num > p->max_num)
		num = p->max_num;
	if (num == 1)
		num = 0;
	p->amsdu_num = num;
	p->amsdu_bytes = wfo_traffic_amsdu_size(num);
}

static u32 wfo_traffic_edca(const struct wfo_pe_traffic_peer *p, bool rx_ba,
			    u16 rx_window, u8 flows, u8 channel_busy,
			    unsigned int peers, bool any_low_rate,
			    u32 saved_be, bool saved_valid, bool *busy)
{
	u32 aifs_2g = saved_valid ? (saved_be & 0xffU) : 0x25U;
	u32 eff_tx = max(p->tx_kbits, p->smooth_tx);

	if (p->rx_kbits > 8192 && p->tx_kbits <= p->rx_kbits * 4)
		return p->band5g ? 0x642bU : (0x6400U | aifs_2g);
	if (eff_tx <= 8192 && p->rx_kbits <= 8192) {
		*busy = false;
		return saved_valid ? saved_be :
		       (p->band5g ? 0x003f642bU : (0x6400U | aifs_2g));
	}
	if (!p->band5g) {
		/* Preserve 2.4 GHz base AIFS (short-slot 0x25 / 11b long-slot 0x46)
		 * and cap BE TXOP conservatively on shared/congested channels. */
		*busy = channel_busy >= 35 || (*busy && channel_busy >= 28);
		if (any_low_rate || peers > 1 || channel_busy >= 35)
			return 0x6400U | aifs_2g;
		if (p->he && wfo_traffic_high_rate(p) &&
		    channel_busy < 25 && !*busy)
			return 0x003f6400U | aifs_2g;
		return 0x6400U | aifs_2g;
	}
	if (p->vht && !p->he) {
		if (peers > 1)
			return 0x005e642b;
		if (any_low_rate)
			return 0x00bc642b;
		return 0x0138641f;
	}
	*busy = channel_busy >= 35 || (*busy && channel_busy >= 28);
	if (p->he && p->bandwidth == 3 && (eff_tx >> 10) > 400) {
		if (any_low_rate)
			return 0x005e642b;
		if (peers > 1)
			return 0x00bc642b;
		if (rx_ba && rx_window <= 64)
			return 0x0178642b;
		/* Single clean HE160 STA bulk DL: keep IEEE 802.11 BE AIFS
		 * (0x2b = 43 us, strictly behind AC_VO/AC_VI) so voice/SSH
		 * QoS is never starved, while eliminating the 0x00bc863f
		 * CWmin=63 / AIFS=63 us penalty (~346 us dead air per 6 ms). */
		return *busy ? 0x0138642b : 0x0178532b;
	}
	if (*busy) {
		if (any_low_rate)
			return 0x005e642b;
		if (peers > 1)
			return 0x00bc642b;
		return 0x0138642b;
	}
	return p->bandwidth == 2 && flows == 1 ? 0x005e862b : 0x005e642b;
}

static void wfo_preload_rebalance(struct wfo_pe *pe);

static void wfo_conf_tx(void *wfo_ctx, u16 ac, u32 val)
{
	struct wfo_pe *pe = wfo_ctx;

	if (!pe || ac != WFO_AC_BE)
		return;
	pe->edca_be_saved = val;
	pe->edca_be_valid = true;
}

static u32 wfo_peer_compute_amsdu_policy(struct wfo_pe *pe, unsigned int macid,
					 struct wfo_pe_traffic_peer *p,
					 u8 peer_max_subframes,
					 u16 *rc_limit_out)
{
	const struct wfo_sta_ctrl *sc = &pe->sta_ctrl[macid];
	bool global_en = READ_ONCE(pe->mib.amsdu_enable);
	u16 global_max_b = READ_ONCE(pe->mib.amsdu_max_bytes);
	u8 global_max_n = READ_ONCE(pe->mib.amsdu_max_subframes) ?:
			  RTL_AX_AMSDU_MAX_SUBFRAMES;
	u8 sub_limit = peer_max_subframes ?
		       min(peer_max_subframes, global_max_n) : global_max_n;
	u32 policy = 0;

	if (!global_en || sc->amsdu_mode < 0 || sub_limit <= 1) {
		p->amsdu_num = 0;
		p->amsdu_bytes = 0;
		if (rc_limit_out)
			*rc_limit_out = 1;
		return 0;
	}

	if (sc->amsdu_mode > 0) {
		u8 n = clamp_t(u8, sc->amsdu_subframes ?: 2, 1, sub_limit);
		u16 b = sc->amsdu_bytes ?: p->max_bytes;

		if (global_max_b && b > global_max_b)
			b = global_max_b;
		if (p->max_bytes && b > p->max_bytes)
			b = p->max_bytes;
		if (n <= 1 || !b) {
			p->amsdu_num = 0;
			p->amsdu_bytes = 0;
			if (rc_limit_out)
				*rc_limit_out = 1;
			return 0;
		}
		p->amsdu_num = n;
		p->amsdu_bytes = b;
		sub_limit = n;
	} else {
		wfo_traffic_amsdu(p);
		if (global_max_b && p->amsdu_bytes > global_max_b)
			p->amsdu_bytes = global_max_b;
		if (p->amsdu_num > sub_limit)
			p->amsdu_num = sub_limit;
		if (p->amsdu_num <= 1 || !p->amsdu_bytes) {
			p->amsdu_num = 0;
			p->amsdu_bytes = 0;
		}
	}

	if (rc_limit_out)
		*rc_limit_out = p->amsdu_num ? p->amsdu_bytes : 1;
	if (!p->amsdu_num)
		return 0;

	policy = rtl_ax_amsdu_queue_policy(p->amsdu_bytes, p->amsdu_num,
					   p->bandwidth, p->band5g,
					   p->tx_kbits, p->rx_kbits,
					   sub_limit);
	if (policy) {
		u8 qmode = READ_ONCE(sc->queue_mode);

		if (qmode == WFO_STA_QMODE_BATCH)
			policy |= RTL_AX_AMSDU_BATCH;
		else if (qmode == WFO_STA_QMODE_NOBATCH)
			policy &= ~RTL_AX_AMSDU_BATCH;
	}
	return policy;
}

static void wfo_traffic_work(struct work_struct *work)
{
	struct wfo_pe *pe = container_of(to_delayed_work(work), struct wfo_pe,
					 traffic_work);
	u64 now_ns = ktime_get_ns();
	u64 total = 0, peak = 0;
	unsigned int macid, tid, best = 0, active_peers = 0,
		     previous = pe->traffic_peer;
	unsigned int batch_us = WFO_PE_HE160_TX_BATCH_US;
	unsigned int batch_frames = WFO_PE_HE160_TX_BATCH_FRAMES;
	bool was_wmm = pe->traffic_wmm.enabled, any_low_rate = false;
	u32 ac[4] = {};
	u32 quota;
	unsigned int i;

	if (!READ_ONCE(pe->running) || !READ_ONCE(pe->tx_active))
		return;
	if (pe->uplink_armed && pe->rx.memory && wfo_uplink_sync_needed(pe))
		wfo_uplink_sync(pe);
	if (READ_ONCE(pe->a4_entries) &&
	    time_after_eq(jiffies, pe->a4_last_sweep_jiffies + HZ))
		wfo_a4_sweep(pe);
	for (i = 0; i < 4; i++)
		ac[i] = READ_ONCE(pe->ac_tx_pkts[i]);
	dma_rmb();
	for (macid = 1; macid < RTL9617C_WFO_MAX_MACIDS; macid++) {
		struct wfo_pe_traffic_peer *p = &pe->traffic[macid];
		struct rtl9617c_wfo_sta_caps caps = {};
		u32 tx_bytes, tx_pkts, rx_bytes, policy;
		u64 throughput;

		u32 ni_bytes, ni_pkts, ni_acks, delta_ni_bytes;
		u32 ac_cur[4] = {}, ac_delta[4] = {};
		u32 total_ac_pkts = 0;

		if (!READ_ONCE(pe->peer_authorized[macid]))
			continue;
		smp_rmb();
		if (READ_ONCE(pe->ps_grant_pending[macid]) &&
		    time_after(jiffies, READ_ONCE(pe->ps_grant_deadline[macid])))
			queue_work_on(wfo_work_cpu(), system_wq, &pe->ps_work);
		for (tid = 0; tid < 8; tid++) {
			u32 act = get_unaligned_le32(pe->tx.memory +
						     RTL_AX_NI_TX_ACTIVITY +
						     (macid * 8 + tid) * 4);

			ac[wfo_pe_tid_ac[tid]] += act;
			ac_cur[wfo_tid_to_ieee_ac[tid]] += act;
		}
		ni_bytes = get_unaligned_le32(pe->tx.memory +
					      RTL_AX_TX_PEER_STATS + macid * 8);
		ni_pkts = get_unaligned_le32(pe->tx.memory +
					     RTL_AX_TX_PEER_STATS + macid * 8 + 4);
		ni_acks = get_unaligned_le32(pe->tx.memory +
					     RTL_AX_TX_PEER_ACKS + macid * 4);
		if (ni_acks != pe->peer_ni_tx_acks_seen[macid]) {
			pe->peer_ni_tx_acks_seen[macid] = ni_acks;
			if (pe->host_ops->account_ni_tx_ack &&
			    !is_zero_ether_addr(pe->peer_addr[macid]))
				pe->host_ops->account_ni_tx_ack(
					pe->host_ctx, pe->peer_addr[macid],
					pe->peer_bssid[macid], macid);
		}
		delta_ni_bytes = ni_bytes - pe->peer_ni_tx_bytes_seen[macid];
		pe->peer_ni_tx_bytes_seen[macid] = ni_bytes;
		pe->peer_pn_ni_pkts_accum[macid] +=
			(u32)(ni_pkts - pe->peer_pn_ni_pkts_seen[macid]);
		pe->peer_pn_ni_pkts_seen[macid] = ni_pkts;
		for (i = 0; i < 4; i++) {
			ac_delta[i] = ac_cur[i] - pe->peer_ni_ac_seen[macid][i];
			pe->peer_ni_ac_seen[macid][i] = ac_cur[i];
			total_ac_pkts += ac_delta[i];
		}
		if (delta_ni_bytes && pe->host_ops->account_ni_tx_airtime &&
		    !is_zero_ether_addr(pe->peer_addr[macid])) {
			if (!total_ac_pkts) {
				pe->host_ops->account_ni_tx_airtime(
					pe->host_ctx, pe->peer_addr[macid],
					pe->peer_bssid[macid], WFO_AC_BE,
					delta_ni_bytes);
			} else {
				u32 rem_bytes = delta_ni_bytes;
				int last_ac = -1;

				for (i = 0; i < 4; i++)
					if (ac_delta[i])
						last_ac = (int)i;
				for (i = 0; i < 4; i++) {
					u32 share;

					if (!ac_delta[i])
						continue;
					share = ((int)i == last_ac) ? rem_bytes :
						(u32)div_u64((u64)delta_ni_bytes * ac_delta[i],
							     total_ac_pkts);
					if (share > rem_bytes)
						share = rem_bytes;
					rem_bytes -= share;
					if (share)
						pe->host_ops->account_ni_tx_airtime(
							pe->host_ctx,
							pe->peer_addr[macid],
							pe->peer_bssid[macid],
							(u8)i, share);
				}
			}
		}
		tx_bytes = pe->peer_arm_tx_bytes[macid] + ni_bytes;
		tx_pkts = pe->peer_arm_tx_pkts[macid] + ni_pkts;
		rx_bytes = pe->peer_arm_rx_bytes[macid];
		if (pe->rx.memory)
			rx_bytes += get_unaligned_le32(pe->rx.memory +
						       RTL_AX_RX_PEER_BYTES +
						       macid * 4);
		wfo_traffic_sample(p, tx_bytes, rx_bytes, tx_pkts, now_ns);
		throughput = (u64)max(p->tx_kbits, p->smooth_tx) + p->rx_kbits;
		total += throughput;
		if (throughput > peak || (throughput == peak && macid == previous)) {
			peak = throughput;
			best = macid;
		}
		p->rate = pe->peer_ra_rate[macid];
		if (throughput > 2048) {
			active_peers++;
			if (wfo_rate_is_low(p->rate))
				any_low_rate = true;
		}

		if (pe->host_ops->get_sta_caps(pe->host_ctx,
					       pe->peer_addr[macid],
					       pe->peer_bssid[macid], &caps) &&
		    caps.max_amsdu_len) {
			u16 rc_limit = 1;

			p->bandwidth = caps.bw;
			p->nss = caps.rx_nss;
			policy = wfo_peer_compute_amsdu_policy(pe, macid, p,
							       caps.max_amsdu_subframes,
							       &rc_limit);
			pe->host_ops->set_sta_rc_amsdu(pe->host_ctx,
						       pe->peer_addr[macid],
						       pe->peer_bssid[macid],
						       rc_limit);
			put_unaligned_le32(policy, pe->tx.memory +
						   RTL_AX_TX_PEER_AMSDU + macid * 4);
			dma_wmb();
		}
	}

	if (wfo_is_8852c_mac(pe) && ++pe->preload_rebal_ticks >= 20) {
		pe->preload_rebal_ticks = 0;
		wfo_preload_rebalance(pe);
	}

	wfo_traffic_wmm_update(&pe->traffic_wmm, ac, now_ns);
	quota = READ_ONCE(pe->mib.wmm_quota) ?:
		(pe->traffic_wmm.enabled ?
		 (READ_ONCE(pe->mib.swq_total_limit) ?: (pe->slot ? 384U : 2048U)) /
		 max_t(u32, pe->traffic_wmm.streams, 1U) : 0);
	put_unaligned_le32(quota, pe->tx.memory + RTL_AX_TX_WMM_QUOTA);
	dma_wmb();

	if (pe->traffic_wmm.enabled && !was_wmm) {
		u32 wmm_be;

		pe->traffic_edca_saved[0] = wfo_read32(pe, WFO_PE_EDCA_BE_REG);
		pe->traffic_edca_saved[1] = wfo_read32(pe, WFO_PE_EDCA_BK_REG);
		wmm_be = pe->slot ?
			 (0x6400U | (pe->edca_be_valid ?
				     (pe->edca_be_saved & 0xffU) :
				     (pe->traffic_edca_saved[0] & 0xffU))) :
			 0x642bU;
		wfo_write32(pe, WFO_PE_EDCA_BE_REG, wmm_be);
	} else if (!pe->traffic_wmm.enabled && was_wmm) {
		u32 restore_be = pe->traffic_edca_saved[0];

		if (pe->slot && pe->edca_be_valid)
			restore_be = (restore_be & ~0xffU) |
				     (pe->edca_be_saved & 0xffU);
		wfo_write32(pe, WFO_PE_EDCA_BE_REG, restore_be);
		wfo_write32(pe, WFO_PE_EDCA_BK_REG, pe->traffic_edca_saved[1]);
	}

	macid = peak && peak * 4 >= total ? best : 0;
	WRITE_ONCE(pe->traffic_peer, macid);
	if (macid && pe->traffic[macid].mode == 2 &&
	    (pe->traffic[macid].smooth_tx >> 10) < 32)
		batch_us = 150U;
	if (macid && !pe->peer_client[macid] && !pe->traffic_wmm.enabled) {
		struct wfo_pe_traffic_peer *peer = &pe->traffic[macid];
		u16 window = pe->peer_rx_ba0[macid];
		u8 cca = pe->host_ops->get_channel_busy(pe->host_ctx);
		u32 edca = wfo_traffic_edca(peer, !!window, window,
					    wfo_peer_flows(pe, macid),
					    cca, active_peers, any_low_rate,
					    pe->edca_be_saved,
					    pe->edca_be_valid,
					    &pe->traffic_busy);

		if (pe->chip == RTL9617C_WFO_CHIP_8852C && peer->he &&
		    peer->bandwidth == 3 &&
		    (edca == 0x0178532b || edca == 0x0138642b ||
		     edca == 0x00bc642b) &&
		    peer->tx_kbits > (100U << 10) &&
		    peer->rx_kbits >= (32U << 10)) {
			edca = (active_peers <= 1 && !any_low_rate) ?
			       0x00bc642b : 0x005e642b;
			batch_frames = WFO_PE_HE160_TX_BIDIR_BATCH_FRAMES;
		}
		if (wfo_read32(pe, WFO_PE_EDCA_BE_REG) != edca)
			wfo_write32(pe, WFO_PE_EDCA_BE_REG, edca);
	} else if ((!macid || pe->peer_client[macid]) &&
		   !pe->traffic_wmm.enabled && pe->edca_be_valid &&
		   (previous || was_wmm || (macid && pe->peer_client[macid]))) {
		pe->traffic_busy = false;
		if (wfo_read32(pe, WFO_PE_EDCA_BE_REG) != pe->edca_be_saved)
			wfo_write32(pe, WFO_PE_EDCA_BE_REG, pe->edca_be_saved);
	}
	if (READ_ONCE(pe->mib.batch_us))
		batch_us = READ_ONCE(pe->mib.batch_us);
	if (READ_ONCE(pe->mib.batch_frames))
		batch_frames = READ_ONCE(pe->mib.batch_frames);
	WRITE_ONCE(pe->tx_batch_us, batch_us);
	WRITE_ONCE(pe->tx_batch_frames, batch_frames);

	if (READ_ONCE(pe->running))
		schedule_delayed_work(&pe->traffic_work, HZ / 10);
}

static int wfo_tx_checksum_finish(struct sk_buff *skb)
{
	struct sk_buff *frags = skb_shinfo(skb)->frag_list, *part;
	int ret = 0;

	if (skb->ip_summed == CHECKSUM_PARTIAL) {
		if (frags) {
			unsigned int frag_bytes = 0;

			for (part = frags; part; part = part->next)
				frag_bytes += part->len;
			skb_shinfo(skb)->frag_list = NULL;
			skb->len -= frag_bytes;
			skb->data_len -= frag_bytes;
			ret = skb_checksum_help(skb);
			skb->len += frag_bytes;
			skb->data_len += frag_bytes;
			skb_shinfo(skb)->frag_list = frags;
		} else {
			ret = skb_checksum_help(skb);
		}
		if (ret)
			return ret;
	}
	for (part = frags; part; part = part->next) {
		if (part->ip_summed == CHECKSUM_PARTIAL) {
			ret = skb_checksum_help(part);
			if (ret)
				return ret;
		}
	}
	return 0;
}

static int wfo_tx_sgvec(struct sk_buff *skb, struct scatterlist *sg,
			bool skip_first_head)
{
	const struct sk_buff *part = skb;
	unsigned int count = 0;

	do {
		const struct skb_shared_info *shared = skb_shinfo(part);
		unsigned int head = (part == skb && skip_first_head) ?
				    0 : skb_headlen(part);
		unsigned int i;

		if ((part != skb && shared->frag_list) ||
		    count + !!head + shared->nr_frags > WFO_PE_TX_MAX_DMA_SEGMENTS) {
			if (!skip_first_head && !skb_has_frag_list(skb) &&
			    skb_shinfo(skb)->nr_frags <= WFO_PE_TX_MAX_DMA_SEGMENTS)
				return skb_to_sgvec(skb, sg, 0, skb->len);
			return -EMSGSIZE;
		}
		if (head)
			sg_set_buf(&sg[count++], part->data, head);
		for (i = 0; i < shared->nr_frags; i++) {
			const skb_frag_t *frag = &shared->frags[i];
			unsigned int length = skb_frag_size(frag);

			if (length)
				sg_set_page(&sg[count++], skb_frag_page(frag),
					    length, skb_frag_off(frag));
		}
		part = part == skb ? shared->frag_list : part->next;
	} while (part);

	if (!count)
		return -EMSGSIZE;
	sg_mark_end(&sg[count - 1]);
	return count;
}

static int wfo_tx_map(struct wfo_pe *pe, struct sk_buff *skb,
		      struct wfo_pe_tx_slot *slot, bool *linearized,
		      unsigned int max_addresses, bool *inline_head)
{
	struct device *dev = pe->host_dma_dev;
	struct scatterlist *sg;
	unsigned int i, addresses = 0;
	int count, ret;

	if (skb_is_nonlinear(skb)) {
		slot->mapping = mempool_alloc_preallocated(pe->tx_mappings);
		if (!slot->mapping)
			return -ENOMEM;
		sg_init_table(slot->mapping->sg, WFO_PE_TX_MAX_DMA_SEGMENTS + 1);
		count = wfo_tx_sgvec(skb, slot->mapping->sg, *inline_head);
		if (count > 0 && count <= max_addresses) {
			slot->mapping->count = count;
			slot->mapping->dma_count = dma_map_sg(dev,
							      slot->mapping->sg,
							      count,
							      DMA_TO_DEVICE);
			if (!slot->mapping->dma_count) {
				mempool_free(slot->mapping, pe->tx_mappings);
				slot->mapping = NULL;
				return -ENOMEM;
			}
			for_each_sg(slot->mapping->sg, sg,
				    slot->mapping->dma_count, i)
				addresses += DIV_ROUND_UP(sg_dma_len(sg),
							  WFO_PE_TX_WP_FRAGMENT_BYTES);
			if (slot->mapping->dma_count <= WFO_PE_TX_MAX_DMA_SEGMENTS &&
			    addresses <= max_addresses)
				return addresses;
			wfo_tx_unmap(pe, slot);
		} else {
			mempool_free(slot->mapping, pe->tx_mappings);
		}
		slot->mapping = NULL;
		*inline_head = false;
		ret = skb_linearize(skb);
		if (ret)
			return ret;
		*linearized = true;
	}
	*inline_head = false;
	slot->dma = dma_map_single(dev, skb->data, skb->len, DMA_TO_DEVICE);
	if (dma_mapping_error(dev, slot->dma))
		return -ENOMEM;
	return DIV_ROUND_UP(skb->len, WFO_PE_TX_WP_FRAGMENT_BYTES);
}

static unsigned int wfo_ieee80211_hdrlen(__le16 fc)
{
	unsigned int hdrlen = 24;

	if (ieee80211_is_ext(fc))
		return 4;

	if (ieee80211_is_data(fc)) {
		if (ieee80211_has_a4(fc))
			hdrlen = 30;
		if (ieee80211_is_data_qos(fc)) {
			hdrlen += IEEE80211_QOS_CTL_LEN;
			if (ieee80211_has_order(fc))
				hdrlen += IEEE80211_HT_CTL_LEN;
		}
		return hdrlen;
	}

	if (ieee80211_is_mgmt(fc)) {
		if (ieee80211_has_order(fc))
			hdrlen += IEEE80211_HT_CTL_LEN;
		return hdrlen;
	}

	if (ieee80211_is_ctl(fc))
		return (fc & cpu_to_le16(0x00E0)) == cpu_to_le16(0x00C0) ? 10 : 16;

	return hdrlen;
}

static int wfo_tx_request(void *wfo_ctx, struct sk_buff *skb,
			  const struct rtl9617c_wfo_tx_info *tinfo)
{
	struct wfo_pe *pe = wfo_ctx;
	struct ieee80211_hdr *header;
	struct wfo_pe_tx_slot slot = { .skb = skb, .bytes = skb->len };
	u32 request[RTL_AX_TX_REQ_WORDS] = {};
	u32 packet_bytes, header_bytes, request_flags, key = 0, rate_word;
	unsigned int id, next, ring, tid = 0, macid, req_used = 0;
	unsigned int original_header_bytes, max_addresses, addresses, segments;
	unsigned int data_packets = 1;
	u8 original_header[128];
	unsigned long flags;
	bool encap, pe_sequence, data_frame, mcast, inline_head;
	bool linearized = false, amsdu = false, use_short_wd = false;
	bool template_ready = false, is_peer, key_match;
	int ret;

	if (!pe || !READ_ONCE(pe->tx_active))
		return -EOPNOTSUPP;
	macid = tinfo->macid;
	if (macid >= RTL9617C_WFO_MAX_MACIDS)
		return -EINVAL;
	is_peer = macid && READ_ONCE(pe->peer_is_sta[macid]);
	encap = tinfo->encap;
	if (encap && (skb->len < ETH_HLEN || READ_ONCE(pe->peer_a4[macid])))
		return -EOPNOTSUPP;
	header = (void *)skb->data;
	header_bytes = encap ? wfo_peer_hdr_bytes(pe, macid) :
		       wfo_ieee80211_hdrlen(header->frame_control);
	packet_bytes = encap ? skb->len + header_bytes + 8 - 14 : skb->len;
	if (packet_bytes > 0x3fff)
		return -EMSGSIZE;

	ret = wfo_tx_checksum_finish(skb);
	if (ret)
		return ret;
	header = (void *)skb->data;
	data_frame = encap || ieee80211_is_data_present(header->frame_control);
	mcast = encap && is_peer && pe->peer_client[macid] ? false :
		is_multicast_ether_addr(encap ? skb->data : header->addr1);
	pe_sequence = !encap && is_peer &&
		      ieee80211_is_data_qos(header->frame_control) &&
		      ieee80211_is_data_present(header->frame_control) &&
		      !ieee80211_has_morefrags(header->frame_control) &&
		      !(le16_to_cpu(header->seq_ctrl) & 15);
	if (!encap && ieee80211_is_data_qos(header->frame_control) &&
	    (*ieee80211_get_qos_ctl(header) & IEEE80211_QOS_CTL_A_MSDU_PRESENT)) {
		struct sk_buff *part;

		amsdu = true;
		skb_walk_frags(skb, part)
			data_packets++;
	}
	if (tinfo->ch_dma < WFO_TXCH_ACH4) {
		ring = tinfo->ch_dma;
		if (!encap && ieee80211_is_data_qos(header->frame_control))
			tid = *ieee80211_get_qos_ctl(header) & 7;
		else if (encap)
			tid = tinfo->tid & 7;
	} else if (tinfo->ch_dma == WFO_TXCH_CH8) {
		ring = 4;
	} else if (tinfo->ch_dma == WFO_TXCH_CH9) {
		ring = 5;
	} else {
		return -EOPNOTSUPP;
	}

	inline_head = pe_sequence && skb_is_nonlinear(skb) &&
		      skb_headlen(skb) > header_bytes &&
		      skb_headlen(skb) <= sizeof(original_header) &&
		      (skb_shinfo(skb)->nr_frags || skb_has_frag_list(skb));
	original_header_bytes = encap ? ETH_HLEN :
				inline_head ? skb_headlen(skb) :
				pe_sequence ? header_bytes : 0;
	if (original_header_bytes > sizeof(original_header))
		return -EMSGSIZE;

	if (!tinfo->use_rate && is_peer && !mcast && data_frame) {
		u32 fallback = READ_ONCE(pe->peer_min_hw_rate[macid]) ?:
			       (pe->slot == 0 ? WFO_HW_RATE_OFDM6 :
						WFO_HW_RATE_CCK1);
		u32 cached_rate = READ_ONCE(pe->peer_rates[macid]);

		rate_word = (cached_rate & BIT(31)) ?
			    (cached_rate & ~GENMASK(31, 24)) :
			    fallback;
		rate_word |= BIT(20);
	} else {
		u16 rate = tinfo->data_rate;

		if (mcast && !tinfo->use_rate && !rate)
			rate = pe->slot == 0 ? WFO_HW_RATE_OFDM6 :
			       (pe->mib.min_rty_rate ?: WFO_HW_RATE_CCK1);
		rate_word = (rate & 0x1ff) |
			    ((u32)(tinfo->gi_ltf & 7) << 12) |
			    ((u32)(tinfo->data_bw & 3) << 16);
	}

	max_addresses = WFO_PE_TX_WP_ADDRESS_MAX - (encap || pe_sequence);
	if (wfo_is_8852c_mac(pe) && !pe->checksum_enabled &&
	    READ_ONCE(pe->peer_short_wd[macid]) &&
	    READ_ONCE(pe->peer_tx_ba[macid][0]) &&
	    pe_sequence && tinfo->agg_en && !tid && packet_bytes > 2300 &&
	    (rate_word & BIT(20)) && !(rate_word & BIT(22)) &&
	    (!tinfo->sec_en || !tinfo->has_hw_key ||
	     (tinfo->sec_pairwise_ccmp && !mcast &&
	      READ_ONCE(pe->peer_has_key[macid]) &&
	      READ_ONCE(pe->peer_keyidx[macid]) == tinfo->sec_keyid &&
	      ((READ_ONCE(pe->peer_key_word[macid]) >> 16) & 127U) ==
	      tinfo->sec_cam_idx)))
		max_addresses = WFO_PE_TX_MAX_DMA_SEGMENTS;

remap_full_wd:
	if (original_header_bytes)
		memcpy(original_header, skb->data, original_header_bytes);
	ret = wfo_tx_map(pe, skb, &slot, &linearized, max_addresses,
			 &inline_head);
	if (ret < 0)
		return ret;
	addresses = ret;
	if (!inline_head && pe_sequence)
		original_header_bytes = header_bytes;
	header = (void *)skb->data;

	spin_lock_irqsave(&pe->lock, flags);
	if (!READ_ONCE(pe->running)) {
		ret = -ENETDOWN;
		goto unmap;
	}
	if (pe->tx_paused) {
		wfo_tx_stop_for_credit(pe);
		ret = -ENOSPC;
		goto unmap;
	}
	id = find_first_zero_bit(pe->tx_pending, WFO_PE_TX_ENTRIES);
	req_used = wfo_tx_req_used(pe, false);
	if (id == WFO_PE_TX_ENTRIES || req_used == WFO_PE_TX_REQ_MASK) {
		wfo_tx_stop_for_credit(pe);
		pe->tx_full++;
		ret = -ENOSPC;
		goto unmap;
	}
	next = (pe->tx_producer_ring[ring] + 1) & WFO_PE_TX_MASK;

	request_flags = (encap ? tid :
			 ieee80211_is_ctl(header->frame_control) ? 0 :
			 le16_to_cpu(header->seq_ctrl) >> 4) |
			((u32)wfo_pe_tid_indicators[tid] << 12) |
			((u32)tinfo->no_ack << 13) |
			((u32)mcast << 14) |
			((u32)pe->checksum_enabled << 17) |
			((u32)encap << 18) |
			((u32)pe->peer_client[macid] << 23) |
			((u32)macid << 24);
	if (pe_sequence)
		request_flags = (request_flags & ~0xfffU) | tid | BIT(22);

	key_match = is_peer && tinfo->sec_en && tinfo->has_hw_key &&
		    tinfo->sec_pairwise_ccmp &&
		    pe->peer_has_key[macid] &&
		    pe->peer_keyidx[macid] == tinfo->sec_keyid &&
		    ((pe->peer_key_word[macid] >> 16) & 127U) ==
		    tinfo->sec_cam_idx;

	if (tinfo->sec_en && tinfo->has_hw_key) {
		key = ((u32)tinfo->sec_cam_idx << 16) |
		      ((u32)tinfo->sec_keyid << 24) |
		      ((u32)(tinfo->sec_type & 0xf) << 26);
		if (key_match && !mcast) {
			request_flags |= BIT(16);
		} else {
			u64 pn = (u64)tinfo->sec_seq[0] |
				 ((u64)tinfo->sec_seq[1] << 8) |
				 ((u64)tinfo->sec_seq[2] << 16) |
				 ((u64)tinfo->sec_seq[3] << 24) |
				 ((u64)tinfo->sec_seq[4] << 32) |
				 ((u64)tinfo->sec_seq[5] << 40);

			request_flags |= BIT(15);
			request[6] = lower_32_bits(pn);
			request[7] = upper_32_bits(pn);
		}
	}

	if (addresses + (encap || pe_sequence) > WFO_PE_TX_WP_ADDRESS_MAX) {
		if (tinfo->sec_en && tinfo->has_hw_key &&
		    !(request_flags & BIT(16))) {
			spin_unlock_irqrestore(&pe->lock, flags);
			wfo_tx_unmap(pe, &slot);
			slot.mapping = NULL;
			slot.dma = 0;
			request[6] = 0;
			request[7] = 0;
			max_addresses = WFO_PE_TX_WP_ADDRESS_MAX -
					(encap || pe_sequence);
			goto remap_full_wd;
		}
		request_flags |= RTL_AX_TX_REQ_SHORT_WD;
		use_short_wd = true;
	}
	if (inline_head)
		rate_word |= (u32)original_header_bytes << 24;
	segments = slot.mapping ? slot.mapping->dma_count : 1;

	request[0] = id;
	request[1] = ring | (pe->tx_producer_ring[ring] << 8) | (next << 20);
	request[2] = packet_bytes | (header_bytes << 16) | (segments << 24);
	request[3] = rate_word;
	request[4] = request_flags;
	request[5] = (tinfo->agg_en ?
		      (pe->peer_tx_ba[macid][tid] ?:
		       min_t(unsigned int, tinfo->ampdu_num + 1, 128)) : 0) |
		     ((u32)tinfo->ampdu_density << 8) |
		     (((u32)tinfo->port << RTL_AX_TX_PORT_SHIFT) &
		      RTL_AX_TX_PORT_MASK) |
		     key |
		     (pe->peer_preload[macid] ? RTL_AX_TX_AGG_PRELOAD : 0) |
		     (pe->peer_key_required[macid] ? RTL_AX_TX_KEY_REQUIRED : 0);

	if (slot.mapping) {
		struct scatterlist *sg;
		unsigned int i;

		for_each_sg(slot.mapping->sg, sg, segments, i) {
			unsigned int word = rtl_ax_tx_req_dma_word(i);

			request[word] = lower_32_bits(sg_dma_address(sg));
			request[word + 1] = sg_dma_len(sg);
		}
		pe->tx_scatter_packets++;
		pe->tx_scatter_segments += segments;
	} else {
		request[8] = lower_32_bits(slot.dma);
		request[9] = skb->len;
	}

	if (original_header_bytes)
		memcpy(pe->tx_headers + id * 128, original_header,
		       original_header_bytes);

	if (encap && is_peer && !tid && !mcast && !tinfo->no_ack &&
	    ((!tinfo->sec_en && !pe->peer_key_required[macid]) ||
	     key_match)) {
		memcpy(pe->tx.memory + 0xd000 + macid * 32, request, 32);
		if (pe->peer_rates[macid] & BIT(31))
			put_unaligned_le32(pe->peer_rates[macid] & ~BIT(31),
					   pe->tx.memory + 0xd000 + macid * 32 + 12);
		if (!pe->peer_client[macid] && !READ_ONCE(pe->peer_a4[macid]))
			memcpy(pe->tx.memory + 0xe400 + macid * 8,
			       skb->data, ETH_ALEN);
		dma_wmb();
	}
	if (!encap && is_peer && !tid && pe_sequence &&
	    (request_flags & BIT(16)) && key_match &&
	    !READ_ONCE(pe->peer_a4[macid]) &&
	    READ_ONCE(pe->peer_authorized[macid]) && tinfo->is_ap_vif &&
	    ieee80211_has_fromds(header->frame_control) &&
	    !ieee80211_has_tods(header->frame_control) &&
	    !tinfo->no_ack && !tinfo->no_ps_buffer && !tinfo->ps_response) {
		u32 peer[8] = {
			0, 0, 26U << 16,
			(pe->peer_rates[macid] & ~BIT(31)) | BIT(20),
			((u32)macid << 24) | BIT(18) | BIT(16) |
			((u32)pe->checksum_enabled << 17) |
			((u32)pe->peer_client[macid] << 23),
			(tinfo->agg_en ?
			 (pe->peer_tx_ba[macid][tid] ?:
			  min_t(unsigned int, tinfo->ampdu_num + 1, 128)) : 0) |
			((u32)tinfo->ampdu_density << 8) | key |
			(pe->peer_preload[macid] ? RTL_AX_TX_AGG_PRELOAD : 0) |
			(pe->peer_key_required[macid] ? RTL_AX_TX_KEY_REQUIRED : 0),
			0, 0
		};

		memcpy(pe->tx.memory + 0xd000 + macid * 32, peer, sizeof(peer));
		memcpy(pe->tx.memory + 0xe400 + macid * 8, header->addr1, ETH_ALEN);
		template_ready = true;
	}

	memcpy(pe->tx.memory + 0x4000 + pe->tx_producer * 128, request,
	       rtl_ax_tx_req_words(segments) * sizeof(*request));
	slot.id = id;
	slot.peer_gen = pe->peer_gen[macid];
	slot.ring = ring;
	slot.pe_sequence = pe_sequence;
	slot.macid = macid;
	slot.tid = encap ? tid :
		   ieee80211_is_data_qos(header->frame_control) ?
		   tid : IEEE80211_NUM_TIDS;
	slot.encrypted = tinfo->sec_en && tinfo->has_hw_key;
	slot.key_index = slot.encrypted ? tinfo->sec_cam_idx : 0;
	slot.firmware_rate = !!(rate_word & BIT(20));
	slot.quota_counted = is_peer && data_frame && ring < 4;
	if (slot.quota_counted) {
		pe->ac_pending[macid][ring]++;
		put_unaligned_le32(pe->ac_pending[macid][ring],
				   pe->tx.memory + RTL_AX_TX_ARM_AC_PENDING +
				   (macid * 4 + ring) * 4);
		pe->ac_tx_pkts[ring] += data_packets;
	}
	pe->tx_slots[id] = slot;
	__set_bit(id, pe->tx_pending);
	if (is_peer && data_frame) {
		pe->peer_arm_tx_bytes[macid] += skb->len;
		pe->peer_arm_tx_pkts[macid] += data_packets;
	}
	if (is_peer && (request_flags & BIT(16)))
		pe->peer_pn_arm_mpdus[macid]++;
	pe->tx_linearized_packets += linearized;
	pe->tx_amsdu_packets += amsdu;
	pe->tx_short_wd_packets += use_short_wd;
	pe->tx_occupied++;
	if (pe->tx_occupied > pe->tx_max_occupied)
		pe->tx_max_occupied = pe->tx_occupied;
	pe->tx_producer_ring[ring] = next;
	pe->tx_submitted++;
	skb_tx_timestamp(skb);
	dma_wmb();
	pe->tx_producer = (pe->tx_producer + 1) & WFO_PE_TX_REQ_MASK;
	pe_tx_mb_write(pe, 32, pe->tx_producer);
	dma_wmb();
	if (pe->tx_occupied >= (READ_ONCE(pe->mib.tx_stop) ?: WFO_PE_TX_STOP) ||
	    req_used + 1 >= (READ_ONCE(pe->mib.txreq_stop) ?: WFO_PE_TX_REQ_STOP))
		wfo_tx_stop_for_credit(pe);
	spin_unlock_irqrestore(&pe->lock, flags);
	if (template_ready && is_peer && !READ_ONCE(pe->peer_offloaded[macid]))
		WRITE_ONCE(pe->peer_offloaded[macid], true);
	return 0;
unmap:
	spin_unlock_irqrestore(&pe->lock, flags);
	wfo_tx_unmap(pe, &slot);
	return ret;
}

static bool wfo_tx_take_credit_wake(struct wfo_pe *pe)
{
	return xchg(&pe->tx_credit_wake, false);
}

static bool wfo_tx_credit_wake_pending(const struct wfo_pe *pe)
{
	return READ_ONCE(pe->tx_credit_wake);
}

static bool wfo_txq_should_hold(void *wfo_ctx, u8 macid, u8 ac, u8 tid)
{
	struct wfo_pe *pe = wfo_ctx;
	u8 qmode;

	if (!macid || macid >= RTL9617C_WFO_MAX_MACIDS)
		return false;
	qmode = READ_ONCE(pe->sta_ctrl[macid].queue_mode);
	if (qmode == WFO_STA_QMODE_NOBATCH)
		return false;
	if (qmode == WFO_STA_QMODE_BATCH)
		return !tid && ac == WFO_AC_BE &&
		       READ_ONCE(pe->peer_is_sta[macid]) &&
		       READ_ONCE(pe->peer_tx_ba[macid][0]);
	/* Bypass ARM tail-hold for reverse TCP ACKs during pure UL. */
	if (READ_ONCE(pe->traffic[macid].mode) == 2 &&
	    (READ_ONCE(pe->traffic[macid].smooth_tx) >> 10) < 32)
		return false;
	return !tid && ac == WFO_AC_BE && pe->slot == 0 &&
	       READ_ONCE(pe->peer_is_sta[macid]) &&
	       READ_ONCE(pe->peer_bw[macid]) == RTL9617C_WFO_BW_160 &&
	       READ_ONCE(pe->peer_tx_ba[macid][0]);
}

static void wfo_tx_queues(struct tasklet_struct *tasklet)
{
	struct wfo_pe *pe = from_tasklet(pe, tasklet, tx_tasklet);
	unsigned int flags;
	unsigned long tflags;
	bool flush_tail, rearm_tail = false;

	flags = atomic_fetch_andnot(WFO_PE_TXQ_RERUN | WFO_PE_TXQ_EXPEDITE |
				    WFO_PE_TXQ_FLUSH, &pe->txq_schedule);
	if (!READ_ONCE(pe->running) || !READ_ONCE(pe->tx_active) ||
	    READ_ONCE(pe->tx_queues_stopped))
		goto complete;
	flush_tail = !(flags & WFO_PE_TXQ_EXPEDITE) ||
		     (flags & WFO_PE_TXQ_FLUSH);
	if (wfo_tx_take_credit_wake(pe) ||
	    (pe->tx_tail_deadline &&
	     ktime_compare(ktime_get(), pe->tx_tail_deadline) >= 0))
		flush_tail = true;
	if (flush_tail)
		pe->tx_tail_deadline = 0;

	pe->host_ops->drain_txqs(pe->host_ctx, flush_tail,
				 READ_ONCE(pe->mib.tail_bytes),
				 wfo_txq_should_hold, pe, &rearm_tail);

	spin_lock_irqsave(&pe->txq_timer_lock, tflags);
	if (rearm_tail && !pe->tx_tail_deadline)
		pe->tx_tail_deadline = ktime_add_us(ktime_get(),
			READ_ONCE(pe->tx_batch_us) ?: WFO_PE_HE160_TX_BATCH_US);
	else if (!rearm_tail)
		pe->tx_tail_deadline = 0;
	if (rearm_tail && READ_ONCE(pe->running) &&
	    READ_ONCE(pe->tx_active) && !READ_ONCE(pe->tx_queues_stopped) &&
	    !(atomic_read(&pe->txq_schedule) &
	      (WFO_PE_TXQ_EXPEDITE | WFO_PE_TXQ_FLUSH))) {
		ktime_t remaining = ktime_sub(pe->tx_tail_deadline, ktime_get());

		if (remaining <= 0) {
			atomic_or(WFO_PE_TXQ_RERUN | WFO_PE_TXQ_FLUSH,
				  &pe->txq_schedule);
			spin_unlock_irqrestore(&pe->txq_timer_lock, tflags);
			tasklet_schedule(&pe->tx_tasklet);
			return;
		}
		/* Keep WFO_PE_TXQ_OWNED held while tx_batch_timer is armed so
		 * concurrent wake_tx_queue calls cannot overwrite/extend
		 * pe->tx_tail_deadline. */
		atomic_andnot(WFO_PE_TXQ_RERUN, &pe->txq_schedule);
		WRITE_ONCE(pe->tx_batch_cpu,
			   READ_ONCE(pe->traffic_peer) &&
			   READ_ONCE(pe->traffic[READ_ONCE(pe->traffic_peer)].mode) == 1 &&
			   cpu_online(WFO_PE_HE160_TX_BATCH_ALT_CPU) ?
			   WFO_PE_HE160_TX_BATCH_ALT_CPU :
			   WFO_PE_HE160_TX_BATCH_CPU);
		hrtimer_start(&pe->tx_batch_timer, remaining,
			      HRTIMER_MODE_REL_PINNED_SOFT);
		spin_unlock_irqrestore(&pe->txq_timer_lock, tflags);
		return;
	}
	spin_unlock_irqrestore(&pe->txq_timer_lock, tflags);
complete:
	spin_lock_irqsave(&pe->txq_timer_lock, tflags);
	if ((atomic_fetch_andnot(WFO_PE_TXQ_OWNED, &pe->txq_schedule) &
	     WFO_PE_TXQ_RERUN) &&
	    READ_ONCE(pe->running) && READ_ONCE(pe->tx_active) &&
	    !READ_ONCE(pe->tx_queues_stopped) &&
	    !(atomic_fetch_or(WFO_PE_TXQ_OWNED, &pe->txq_schedule) &
	      WFO_PE_TXQ_OWNED)) {
		spin_unlock_irqrestore(&pe->txq_timer_lock, tflags);
		tasklet_schedule(&pe->tx_tasklet);
		return;
	}
	spin_unlock_irqrestore(&pe->txq_timer_lock, tflags);
}

static void wfo_tx_batch_dispatch(struct work_struct *work)
{
	struct wfo_pe *pe = container_of(work, struct wfo_pe,
					 tx_batch_dispatch);

	if (READ_ONCE(pe->running) && READ_ONCE(pe->tx_active))
		tasklet_schedule(&pe->tx_tasklet);
}

static void wfo_tx_batch_kick(struct wfo_pe *pe)
{
	unsigned int cpu = READ_ONCE(pe->tx_batch_cpu);

	if (cpu >= nr_cpu_ids || !cpu_online(cpu))
		cpu = WFO_PE_HE160_TX_BATCH_CPU;
	if (smp_processor_id() == cpu || !cpu_online(cpu))
		tasklet_schedule(&pe->tx_tasklet);
	else
		queue_work_on(cpu, system_bh_highpri_wq,
			      &pe->tx_batch_dispatch);
}

static enum hrtimer_restart wfo_tx_batch_timer(struct hrtimer *timer)
{
	struct wfo_pe *pe = container_of(timer, struct wfo_pe, tx_batch_timer);

	if (READ_ONCE(pe->running) && READ_ONCE(pe->tx_active))
		wfo_tx_batch_kick(pe);
	return HRTIMER_NORESTART;
}

static bool wfo_wake_tx_queue(void *wfo_ctx, u8 macid, u8 ac, u8 tid,
			      bool is_ap, unsigned long depth_frames)
{
	struct wfo_pe *pe = wfo_ctx;
	unsigned int request = WFO_PE_TXQ_OWNED | WFO_PE_TXQ_RERUN;
	unsigned long tflags;
	bool aql_unblock = (tid == 0xff);
	bool batchable;

	if (!pe || !READ_ONCE(pe->running) || !READ_ONCE(pe->tx_active))
		return false;

	if (aql_unblock) {
		/* Non-flushing AQL-unblocked wakeup: dispatch immediately
		 * without breaking A-MSDU tail-hold on unstalled HE160 STAs. */
		batchable = false;
		request |= WFO_PE_TXQ_EXPEDITE;
	} else {
		batchable = macid && macid < RTL9617C_WFO_MAX_MACIDS && is_ap &&
			    wfo_txq_should_hold(pe, macid, ac, tid);
		if (!batchable)
			request |= WFO_PE_TXQ_EXPEDITE | WFO_PE_TXQ_FLUSH;
		else if (depth_frames >= (READ_ONCE(pe->tx_batch_frames) ?:
					  WFO_PE_HE160_TX_BATCH_FRAMES))
			request |= WFO_PE_TXQ_EXPEDITE;
	}

	spin_lock_irqsave(&pe->txq_timer_lock, tflags);
	if (!(atomic_fetch_or(request, &pe->txq_schedule) & WFO_PE_TXQ_OWNED)) {
		if (batchable) {
			unsigned int cpu = WFO_PE_HE160_TX_BATCH_CPU;
			unsigned int batch_us = READ_ONCE(pe->tx_batch_us) ?:
						WFO_PE_HE160_TX_BATCH_US;

			if (READ_ONCE(pe->traffic_peer) == macid &&
			    READ_ONCE(pe->traffic[macid].mode) == 1 &&
			    cpu_online(WFO_PE_HE160_TX_BATCH_ALT_CPU))
				cpu = WFO_PE_HE160_TX_BATCH_ALT_CPU;
			WRITE_ONCE(pe->tx_batch_cpu, cpu);
			if (wfo_tx_take_credit_wake(pe) ||
			    (atomic_read(&pe->txq_schedule) & WFO_PE_TXQ_EXPEDITE)) {
				spin_unlock_irqrestore(&pe->txq_timer_lock, tflags);
				wfo_tx_batch_kick(pe);
				return true;
			}
			pe->tx_tail_deadline = ktime_add_us(ktime_get(), batch_us);
			hrtimer_start(&pe->tx_batch_timer,
				      ns_to_ktime(batch_us * NSEC_PER_USEC),
				      HRTIMER_MODE_REL_PINNED_SOFT);
			spin_unlock_irqrestore(&pe->txq_timer_lock, tflags);
			return true;
		}
		spin_unlock_irqrestore(&pe->txq_timer_lock, tflags);
		tasklet_schedule(&pe->tx_tasklet);
		return true;
	}
	if (((atomic_read(&pe->txq_schedule) & WFO_PE_TXQ_EXPEDITE) ||
	     wfo_tx_credit_wake_pending(pe)) &&
	    hrtimer_try_to_cancel(&pe->tx_batch_timer) > 0) {
		spin_unlock_irqrestore(&pe->txq_timer_lock, tflags);
		wfo_tx_batch_kick(pe);
		return true;
	}
	spin_unlock_irqrestore(&pe->txq_timer_lock, tflags);
	return true;
}

static int wfo_rx_poll(void *wfo_ctx, int budget)
{
	struct wfo_pe *pe = wfo_ctx;

	if (pe && READ_ONCE(pe->attached) && READ_ONCE(pe->rx_owned))
		wfo_pe_wake(pe);
	return 0;
}

static void wfo_rate_report(void *wfo_ctx, u8 macid, u16 hw_rate, bool is_eht,
			    const struct rtl9617c_wfo_sta_caps *caps)
{
	struct wfo_pe *pe = wfo_ctx;
	unsigned long flags;
	u32 rate, rate_caps;

	if (!pe || !READ_ONCE(pe->tx_active) || !macid ||
	    macid >= RTL9617C_WFO_MAX_MACIDS || is_eht || !caps)
		return;
	pe->peer_ra_rate[macid] = hw_rate & 0x1ff;
	wfo_rate_caps_from_sta(pe, caps, &rate, &rate_caps);

	spin_lock_irqsave(&pe->lock, flags);
	pe->peer_bw[macid] = caps->bw;
	pe->peer_min_hw_rate[macid] = caps->min_hw_rate;
	pe->peer_rates[macid] = rate | BIT(31);
	put_unaligned_le32(rate, pe->tx.memory + 0xd000 + macid * 32 + 12);
	put_unaligned_le32(rate_caps, pe->tx.memory + 0xe200 + macid * 4);
	dma_wmb();
	spin_unlock_irqrestore(&pe->lock, flags);
}

static void wfo_ba_update_cmac(struct wfo_pe *pe, unsigned int macid)
{
	unsigned int tid, max_agg = 0;
	u16 tid0 = pe->peer_tx_ba[macid][0];
	bool short_wd = READ_ONCE(pe->peer_short_wd[macid]) && tid0;
	u32 w1 = 0, m1 = 0, w3 = 0, m3 = 0, w4 = 0;

	if (short_wd) {
		/* Short WD is used exclusively on TID 0; do not let a small
		 * VO/VI BA window crush TID 0's CMAC max_agg. */
		max_agg = tid0;
		m1 = GENMASK(26, 25);
		w3 = BIT(7);
		m3 = BIT(7);
		w4 = ((tid0 - 1) & 0xff) | (tid0 > 64 ? BIT(8) : 0);
	} else {
		for (tid = 0; tid < 8; tid++)
			if (pe->peer_tx_ba[macid][tid] > max_agg)
				max_agg = pe->peer_tx_ba[macid][tid];
		if (READ_ONCE(pe->peer_short_wd[macid]))
			m3 = BIT(7);
		if (max_agg)
			w4 = (max_agg > 1 ? min_t(unsigned int, max_agg - 2, 255) : 0) |
			     (max_agg > 64 ? BIT(8) : 0);
	}
	pe->host_ops->send_h2c_cmac_ext(pe->host_ctx, macid, w1, m1, 0, 0,
					w3, m3, w4, 0x3ff, 0, 0);
}

static int wfo_peer_ssn(void *wfo_ctx, u8 macid, u16 tid)
{
	struct wfo_pe *pe = wfo_ctx;

	if (!pe || !READ_ONCE(pe->tx_active) || !pe->tx.memory ||
	    !macid || macid >= RTL9617C_WFO_MAX_MACIDS ||
	    !pe->peer_is_sta[macid] || tid >= 8)
		return -1;
	dma_rmb();
	return get_unaligned_le32(pe->tx.memory + 0x10000 +
				  (macid * 8 + tid) * 4) & 0xfff;
}

static bool wfo_can_aggregate_in_amsdu(void *wfo_ctx, u8 macid, u8 subframes,
				       u8 segments, u16 total_len, u8 tid,
				       bool has_tx_flags, bool is_ap_vif,
				       bool smps_dynamic)
{
	struct wfo_pe *pe = wfo_ctx;
	u8 max_sub;
	u16 max_bytes;

	if (!pe || !READ_ONCE(pe->tx_active))
		return true;
	if (!READ_ONCE(pe->mib.amsdu_enable))
		return false;
	max_sub = READ_ONCE(pe->mib.amsdu_max_subframes) ?:
		  RTL_AX_AMSDU_MAX_SUBFRAMES;
	max_bytes = READ_ONCE(pe->mib.amsdu_max_bytes);
	if (macid && macid < RTL9617C_WFO_MAX_MACIDS) {
		s8 mode = READ_ONCE(pe->sta_ctrl[macid].amsdu_mode);

		if (mode < 0)
			return false;
		if (mode > 0) {
			u8 sta_sub = READ_ONCE(pe->sta_ctrl[macid].amsdu_subframes);
			u16 sta_bytes = READ_ONCE(pe->sta_ctrl[macid].amsdu_bytes);

			if (sta_sub && sta_sub < max_sub)
				max_sub = sta_sub;
			if (sta_bytes && (!max_bytes || sta_bytes < max_bytes))
				max_bytes = sta_bytes;
		}
	}
	if (has_tx_flags || subframes > max_sub ||
	    (max_bytes && total_len > max_bytes))
		return false;
	if (segments < WFO_PE_TX_WP_ADDRESS_MAX)
		return true;
	if (!wfo_is_8852c_mac(pe))
		return false;
	if (!is_ap_vif || total_len <= 2300 || tid ||
	    !macid || macid >= RTL9617C_WFO_MAX_MACIDS)
		return false;
	return READ_ONCE(pe->peer_short_wd[macid]) &&
	       READ_ONCE(pe->peer_tx_ba[macid][0]) && !smps_dynamic;
}

static void wfo_ba_session(void *wfo_ctx, u8 macid,
			   enum rtl9617c_wfo_ba_action action, u16 tid,
			   u16 buf_size)
{
	struct wfo_pe *pe = wfo_ctx;
	u16 agg;

	if (!pe || !READ_ONCE(pe->tx_active) || !macid ||
	    macid >= RTL9617C_WFO_MAX_MACIDS)
		return;
	switch (action) {
	case RTL9617C_WFO_BA_TX_OPERATIONAL:
		if (tid >= 8)
			break;
		agg = clamp_t(u16, buf_size ?: 64, 1, 128);
		wfo_write8_clr(pe, 0xc604, 7);
		wfo_write32_mask(pe, 0xc610, 0xff0000ff, 0xa000007f);
		pe->peer_tx_ba[macid][tid] = agg;
		if (pe->tx.memory) {
			put_unaligned_le32(agg, pe->tx.memory + 0x12000 +
					   (macid * 8 + tid) * 4);
			dma_wmb();
			wfo_ba_update_cmac(pe, macid);
		}
		break;
	case RTL9617C_WFO_BA_TX_STOP:
		if (tid >= 8)
			break;
		pe->peer_tx_ba[macid][tid] = 0;
		if (pe->tx.memory) {
			put_unaligned_le32(0, pe->tx.memory + 0x12000 +
					   (macid * 8 + tid) * 4);
			dma_wmb();
			wfo_ba_update_cmac(pe, macid);
		}
		break;
	case RTL9617C_WFO_BA_RX_START:
		if (tid >= 16)
			break;
		if (!tid)
			pe->peer_rx_ba0[macid] = buf_size;
		mutex_lock(&pe->uplink_lock);
		if (pe->uplink_states) {
			put_unaligned_le32(buf_size,
					   pe->uplink_states +
					   (macid * 16 + tid) * 32 + 28);
			dma_wmb();
		}
		mutex_unlock(&pe->uplink_lock);
		break;
	case RTL9617C_WFO_BA_RX_STOP:
		if (tid >= 16)
			break;
		if (!tid)
			pe->peer_rx_ba0[macid] = 0;
		mutex_lock(&pe->uplink_lock);
		if (pe->uplink_states) {
			put_unaligned_le32(0,
					   pe->uplink_states +
					   (macid * 16 + tid) * 32 + 28);
			dma_wmb();
		}
		mutex_unlock(&pe->uplink_lock);
		break;
	default:
		break;
	}
}

static void wfo_peer_apply_offload(struct wfo_pe *pe, unsigned int macid);

static void wfo_key(void *wfo_ctx, u8 macid, u8 keyidx, u8 hw_key_idx, u64 tx_pn,
		    bool pairwise_ccmp, bool added)
{
	struct wfo_pe *pe = wfo_ctx;
	unsigned long flags;
	unsigned int tid;

	if (!pe || !READ_ONCE(pe->tx_active) ||
	    !macid || macid >= RTL9617C_WFO_MAX_MACIDS)
		return;

	mutex_lock(&pe->state_lock);
	if (!READ_ONCE(pe->tx_active))
		goto unlock;

	/* Non-CCMP-128 pairwise ciphers (e.g. GCMP, CCMP-256, TKIP):
	 * mark key required and block NI/FE DL offload so PE1 can never emit
	 * plaintext over the air; keep RTL_AX_TX_KEY_REQUIRED set across key
	 * deletion until wfo_sta_remove() / wfo_peer_tables_clear(). */
	if (!pairwise_ccmp) {
		if (added) {
			bool was_has_key;
			u8 old_hw_key_idx;
			u32 w4 = ((u32)macid << 24) | BIT(18) |
				 ((u32)pe->checksum_enabled << 17) |
				 ((u32)pe->peer_client[macid] << 23);

			wfo_mc_invalidate(pe, macid, &pe->mc_key_ready[macid]);
			mutex_lock(&pe->uplink_lock);
			if (pe->uplink_states) {
				put_unaligned_le32(0, pe->uplink_states + 0x10000 + macid * 4);
				put_unaligned_le32(0, pe->uplink_states + 0x10200 + macid * 4);
				dma_wmb();
			}
			pe->uplink_pending_tids[macid] = 0;
			spin_lock_irqsave(&pe->lock, flags);
			was_has_key = pe->peer_has_key[macid];
			old_hw_key_idx = (pe->peer_key_word[macid] >> 16) & 127U;
			pe->peer_key_required[macid] = true;
			WRITE_ONCE(pe->peer_has_key[macid], false);
			WRITE_ONCE(pe->peer_keyidx[macid], 0);
			if (!was_has_key && pe->tx.memory)
				put_unaligned_le32(w4, pe->tx.memory + 0xd000 + macid * 32 + 16);
			wfo_write_peer_w5(pe, macid);
			spin_unlock_irqrestore(&pe->lock, flags);
			mutex_unlock(&pe->uplink_lock);

			if (pe->tx.memory) {
				put_unaligned_le32(0, pe->tx.memory + 0x11a00 + macid * 4);
				dma_wmb();
			}
			wfo_route_peer(pe, macid, false);
			wfo_drain_peer_ni(pe, macid);
			if (was_has_key && !in_atomic())
				wfo_flush_key(pe, old_hw_key_idx);

			spin_lock_irqsave(&pe->lock, flags);
			WRITE_ONCE(pe->peer_key_word[macid], 0);
			if (pe->tx.memory)
				put_unaligned_le32(w4, pe->tx.memory + 0xd000 + macid * 32 + 16);
			wfo_write_peer_w5(pe, macid);
			spin_unlock_irqrestore(&pe->lock, flags);
		} else {
			if (!in_atomic())
				wfo_flush_key(pe, hw_key_idx);
		}
		goto unlock;
	}

	/* Extended Key ID: deleting a superseded key must not disrupt the new key. */
	if (!added) {
		bool superseded = false;

		spin_lock_irqsave(&pe->lock, flags);
		if (pe->peer_has_key[macid] && pe->peer_keyidx[macid] != keyidx)
			superseded = true;
		spin_unlock_irqrestore(&pe->lock, flags);
		if (superseded) {
			if (!in_atomic())
				wfo_flush_key(pe, hw_key_idx);
			goto unlock;
		}
	}

	wfo_mc_invalidate(pe, macid, &pe->mc_key_ready[macid]);

	if (added) {
		bool keep_hw_pn = (tx_pn == RTL9617C_WFO_KEEP_HW_PN) ||
				  !!(tx_pn & RTL9617C_WFO_KEEP_HW_PN_BIT);
		u64 host_pn = (tx_pn == RTL9617C_WFO_KEEP_HW_PN) ? 0 :
			      min_t(u64, tx_pn & ~RTL9617C_WFO_KEEP_HW_PN_BIT,
				    (1ULL << 48) - 2ULL);
		u64 dctl_pn;
		u32 peer_key = ((u32)hw_key_idx << 16) | ((u32)keyidx << 24);
		u32 w4 = ((u32)macid << 24) | BIT(18) | BIT(16) |
			 ((u32)pe->checksum_enabled << 17) |
			 ((u32)pe->peer_client[macid] << 23);
		bool was_has_key, was_ni_armed;
		u8 old_hw_key_idx;

		mutex_lock(&pe->uplink_lock);
		if (pe->uplink_states) {
			put_unaligned_le32(0, pe->uplink_states + 0x10000 + macid * 4);
			put_unaligned_le32(0, pe->uplink_states + 0x10200 + macid * 4);
			dma_wmb();
		}
		pe->uplink_pending_tids[macid] = 0;
		spin_lock_irqsave(&pe->lock, flags);
		was_has_key = pe->peer_has_key[macid];
		was_ni_armed = pe->tx.memory &&
			       !!get_unaligned_le32(pe->tx.memory + 0x11a00 + macid * 4);
		old_hw_key_idx = (pe->peer_key_word[macid] >> 16) & 127U;
		if (was_has_key && !keep_hw_pn)
			WRITE_ONCE(pe->peer_has_key[macid], false);
		spin_unlock_irqrestore(&pe->lock, flags);
		mutex_unlock(&pe->uplink_lock);

		/* Replacing an active key or installing a key after premature
		 * authorization (e.g. 802.11r FT): withdraw NI/FE route and
		 * drain in-flight NI & ARM MPDUs BEFORE writing the new key & PN. */
		if ((was_has_key || was_ni_armed) && !keep_hw_pn) {
			if (pe->tx.memory) {
				put_unaligned_le32(0, pe->tx.memory + 0x11a00 + macid * 4);
				dma_wmb();
			}
			wfo_route_peer(pe, macid, false);
			wfo_drain_peer_ni(pe, macid);
			if (was_has_key && !in_atomic())
				wfo_flush_key(pe, old_hw_key_idx);
		}

		spin_lock_irqsave(&pe->lock, flags);
		if (!keep_hw_pn) {
			dctl_pn = host_pn;
		} else {
			u64 saved_floor = 0, host_floor = 0, cur_pn = 0, target_pn;
			u32 ni_pkts = pe->tx.memory ?
				get_unaligned_le32(pe->tx.memory +
						   RTL_AX_TX_PEER_STATS +
						   macid * 8 + 4) : 0;

			if (test_bit(macid, pe->saved_pn_mask) &&
			    pe->saved_pn_keyidx[macid] == keyidx)
				saved_floor = pe->saved_pn_floor[macid];
			if (host_pn)
				host_floor = min_t(u64, host_pn + 16ULL,
						   (1ULL << 48) - 2ULL);
			cur_pn = pe->peer_pn_base[macid] +
				 pe->peer_pn_ni_pkts_accum[macid] +
				 (u32)(ni_pkts - pe->peer_pn_ni_pkts_seen[macid]) +
				 pe->peer_pn_arm_mpdus[macid];
			if (cur_pn > (1ULL << 48) - 2ULL)
				cur_pn = (1ULL << 48) - 2ULL;
			target_pn = max(saved_floor, host_floor);
			dctl_pn = max(target_pn, cur_pn);
		}
		spin_unlock_irqrestore(&pe->lock, flags);

		if (!(tx_pn == RTL9617C_WFO_KEEP_HW_PN && !dctl_pn)) {
			int h2c_ret = pe->host_ops->send_h2c_dctl_key_pn(
					pe->host_ctx, macid, keyidx, dctl_pn);

			if (h2c_ret) {
				u32 w4_plain = w4 & ~BIT(16);

				dev_warn(pe->host_dma_dev,
					 "wfo radio%u dctl key pn h2c failed (macid=%u err=%d)\n",
					 pe->slot, macid, h2c_ret);
				spin_lock_irqsave(&pe->lock, flags);
				WRITE_ONCE(pe->peer_has_key[macid], false);
				WRITE_ONCE(pe->peer_keyidx[macid], 0);
				WRITE_ONCE(pe->peer_key_word[macid], 0);
				pe->peer_key_required[macid] = true;
				if (pe->tx.memory) {
					put_unaligned_le32(w4_plain,
							   pe->tx.memory + 0xd000 +
							   macid * 32 + 16);
					wfo_write_peer_w5(pe, macid);
					dma_wmb();
				}
				spin_unlock_irqrestore(&pe->lock, flags);
				goto unlock;
			}
		}

		spin_lock_irqsave(&pe->lock, flags);
		WRITE_ONCE(pe->peer_has_key[macid], true);
		WRITE_ONCE(pe->peer_keyidx[macid], keyidx);
		pe->peer_key_required[macid] = true;
		WRITE_ONCE(pe->peer_key_word[macid], peer_key);
		pe->peer_pn_base[macid] = dctl_pn;
		pe->peer_pn_ni_pkts_seen[macid] = pe->tx.memory ?
			get_unaligned_le32(pe->tx.memory +
					   RTL_AX_TX_PEER_STATS +
					   macid * 8 + 4) : 0;
		pe->peer_pn_ni_pkts_accum[macid] = 0;
		pe->peer_pn_arm_mpdus[macid] = 0;
		if (pe->tx.memory)
			put_unaligned_le32(w4, pe->tx.memory + 0xd000 + macid * 32 + 16);
		wfo_write_peer_w5(pe, macid);
		spin_unlock_irqrestore(&pe->lock, flags);

		mutex_lock(&pe->uplink_lock);
		if (pe->uplink_states) {
			for (tid = 0; tid < 16; tid++)
				memset(pe->uplink_states + (macid * 16 + tid) * 32, 0, 28);
			memset(pe->uplink_seen[macid], 0, sizeof(pe->uplink_seen[macid]));
			wfo_uplink_activate_peer_locked(pe, macid);
		}
		mutex_unlock(&pe->uplink_lock);

		smp_store_release(&pe->mc_key_ready[macid], true);
		wfo_peer_apply_offload(pe, macid);
	} else {
		u32 w4 = ((u32)macid << 24) | BIT(18) |
			 ((u32)pe->checksum_enabled << 17) |
			 ((u32)pe->peer_client[macid] << 23);

		mutex_lock(&pe->uplink_lock);
		if (pe->uplink_states) {
			put_unaligned_le32(0, pe->uplink_states + 0x10000 + macid * 4);
			put_unaligned_le32(0, pe->uplink_states + 0x10200 + macid * 4);
			dma_wmb();
		}
		spin_lock_irqsave(&pe->lock, flags);
		WRITE_ONCE(pe->peer_has_key[macid], false);
		WRITE_ONCE(pe->peer_keyidx[macid], 0);
		spin_unlock_irqrestore(&pe->lock, flags);
		pe->uplink_pending_tids[macid] = 0;
		mutex_unlock(&pe->uplink_lock);

		/* Withdraw NI route and drain queued/in-flight NI & ARM TX BEFORE
		 * clearing BIT(16) or letting host delete the SEC CAM entry, so PE1
		 * never leaks plaintext or references a deleted hardware key slot. */
		if (pe->tx.memory) {
			put_unaligned_le32(0, pe->tx.memory + 0x11a00 + macid * 4);
			dma_wmb();
		}
		wfo_route_peer(pe, macid, false);
		wfo_drain_peer_ni(pe, macid);
		if (!in_atomic())
			wfo_flush_key(pe, hw_key_idx);

		spin_lock_irqsave(&pe->lock, flags);
		WRITE_ONCE(pe->peer_key_word[macid], 0);
		if (pe->tx.memory)
			put_unaligned_le32(w4, pe->tx.memory + 0xd000 + macid * 32 + 16);
		wfo_write_peer_w5(pe, macid);
		spin_unlock_irqrestore(&pe->lock, flags);
	}
unlock:
	mutex_unlock(&pe->state_lock);
}

static void wfo_peer_evict_preload(struct wfo_pe *pe, unsigned int macid)
{
	unsigned long flags;
	bool had_swd;

	if (!test_and_clear_bit(macid, pe->preload_peers))
		return;
	spin_lock_irqsave(&pe->lock, flags);
	had_swd = READ_ONCE(pe->peer_short_wd[macid]);
	pe->peer_preload[macid] = false;
	WRITE_ONCE(pe->peer_short_wd[macid], false);
	wfo_write_peer_w5(pe, macid);
	spin_unlock_irqrestore(&pe->lock, flags);

	pe->host_ops->send_h2c_cmac_ext(pe->host_ctx, macid,
					0, had_swd ? 0xf0000000U : 0,
					0, had_swd ? 0x1ffU : 0,
					0, BIT(15) | (had_swd ? BIT(7) : 0),
					0, 0,
					0, had_swd ? BIT(14) : 0);
	if (had_swd && pe->peer_tx_ba[macid][0])
		wfo_ba_update_cmac(pe, macid);
}

static void wfo_peer_apply_preload_swd(struct wfo_pe *pe, unsigned int macid)
{
	const struct wfo_sta_ctrl *sc = &pe->sta_ctrl[macid];
	bool old_preload = pe->peer_preload[macid];
	bool old_swd = READ_ONCE(pe->peer_short_wd[macid]);
	bool is_a4 = READ_ONCE(pe->peer_a4[macid]);
	unsigned long flags;
	bool want_preload, want_swd;

	if (!READ_ONCE(pe->tx_active) || !macid ||
	    macid >= RTL9617C_WFO_MAX_MACIDS)
		return;

	if (!wfo_is_8852c_mac(pe) || !READ_ONCE(pe->peer_authorized[macid])) {
		want_preload = false;
	} else if (sc->preload == 0) {
		want_preload = false;
	} else if (sc->preload > 0) {
		want_preload = old_preload ||
			       bitmap_weight(pe->preload_peers,
					     RTL9617C_WFO_MAX_MACIDS) < 8;
	} else {
		unsigned int limit = READ_ONCE(pe->mib.preload_max);

		want_preload = !pe->peer_client[macid] &&
			       (old_preload ?
				bitmap_weight(pe->preload_peers,
					      RTL9617C_WFO_MAX_MACIDS) <= limit :
				bitmap_weight(pe->preload_peers,
					      RTL9617C_WFO_MAX_MACIDS) < limit);
	}

	if (!want_preload || pe->checksum_enabled || is_a4)
		want_swd = false;
	else if (sc->short_wd == 0)
		want_swd = false;
	else if (sc->short_wd > 0)
		want_swd = true;
	else
		want_swd = READ_ONCE(pe->mib.short_wd_en) &&
			   pe->peer_swd_capable[macid];

	if (want_preload == old_preload && want_swd == old_swd)
		return;

	if (!want_preload) {
		clear_bit(macid, pe->preload_peers);
		spin_lock_irqsave(&pe->lock, flags);
		pe->peer_preload[macid] = false;
		WRITE_ONCE(pe->peer_short_wd[macid], false);
		wfo_write_peer_w5(pe, macid);
		spin_unlock_irqrestore(&pe->lock, flags);
		pe->host_ops->send_h2c_cmac_ext(pe->host_ctx, macid,
						0, old_swd ? 0xf0000000U : 0,
						0, old_swd ? 0x1ffU : 0,
						0, BIT(15) | (old_swd ? BIT(7) : 0),
						0, 0,
						0, old_swd ? BIT(14) : 0);
		if (old_swd && pe->peer_tx_ba[macid][0])
			wfo_ba_update_cmac(pe, macid);
	} else {
		u32 density = pe->peer_ampdu_density[macid] & 7;
		u32 w1 = want_swd ? (density << 28) : 0;
		u32 m1 = want_swd ? (0xf0000000U | GENMASK(26, 25)) :
				    (old_swd ? 0xf0000000U : 0);
		u32 w2 = want_swd ? 0x180U : 0;
		u32 m2 = (want_swd || old_swd) ? 0x1ffU : 0;
		u32 m3 = BIT(15) | ((want_swd || old_swd) ? BIT(7) : 0);
		u32 w5 = want_swd ? BIT(14) : 0;
		u32 m5 = (want_swd || old_swd) ? BIT(14) : 0;

		set_bit(macid, pe->preload_peers);
		if (!pe->host_ops->send_h2c_cmac_ext(pe->host_ctx, macid,
						     w1, m1, w2, m2,
						     BIT(15), m3,
						     0, 0, w5, m5)) {
			spin_lock_irqsave(&pe->lock, flags);
			pe->peer_preload[macid] = true;
			WRITE_ONCE(pe->peer_short_wd[macid], want_swd);
			wfo_write_peer_w5(pe, macid);
			spin_unlock_irqrestore(&pe->lock, flags);
		} else {
			if (!old_preload)
				clear_bit(macid, pe->preload_peers);
			spin_lock_irqsave(&pe->lock, flags);
			wfo_write_peer_w5(pe, macid);
			spin_unlock_irqrestore(&pe->lock, flags);
		}
		if (want_swd != old_swd && pe->peer_tx_ba[macid][0])
			wfo_ba_update_cmac(pe, macid);
	}
}

static void wfo_preload_rebalance(struct wfo_pe *pe)
{
	unsigned int limit = READ_ONCE(pe->mib.preload_max);
	unsigned int macid, best_cand = 0, worst_victim = 0;
	u64 best_score = 0, worst_score = U64_MAX;
	unsigned int used;

	if (!limit || !wfo_is_8852c_mac(pe) ||
	    !READ_ONCE(pe->running) || !READ_ONCE(pe->tx_active))
		return;

	used = bitmap_weight(pe->preload_peers, RTL9617C_WFO_MAX_MACIDS);
	for (macid = 1; macid < RTL9617C_WFO_MAX_MACIDS; macid++) {
		const struct wfo_sta_ctrl *sc = &pe->sta_ctrl[macid];
		u64 score;

		if (!READ_ONCE(pe->peer_authorized[macid]) ||
		    pe->peer_client[macid] || sc->preload >= 0)
			continue;
		score = (u64)pe->traffic[macid].smooth_tx * 2ULL +
			pe->traffic[macid].smooth_rx;
		if (test_bit(macid, pe->preload_peers)) {
			if (score < worst_score) {
				worst_score = score;
				worst_victim = macid;
			}
		} else {
			if (score > best_score || (!best_cand && used < limit)) {
				best_score = score;
				best_cand = macid;
			}
		}
	}
	if (!best_cand)
		return;
	if (used < limit) {
		wfo_peer_apply_preload_swd(pe, best_cand);
		return;
	}
	if (worst_victim && best_score > worst_score * 2ULL + 4096ULL) {
		wfo_peer_evict_preload(pe, worst_victim);
		if (READ_ONCE(pe->peer_authorized[best_cand]) &&
		    READ_ONCE(pe->running) && READ_ONCE(pe->tx_active))
			wfo_peer_apply_preload_swd(pe, best_cand);
	}
}

static void wfo_peer_apply_offload(struct wfo_pe *pe, unsigned int macid)
{
	bool key_ok, dl, ul;

	if (!READ_ONCE(pe->tx_active) || !macid ||
	    macid >= RTL9617C_WFO_MAX_MACIDS)
		return;
	key_ok = !READ_ONCE(pe->peer_key_required[macid]) ||
		 READ_ONCE(pe->peer_has_key[macid]);
	/* Non-QoS STAs share one SN space across all frames; keep them on ARM
	 * so PE1 NI sequence numbers never collide with mac80211 control/data. */
	dl = wfo_peer_dl_allowed(pe, macid) && pe->peer_qos[macid] && key_ok;
	ul = wfo_peer_ul_allowed(pe, macid) && pe->peer_qos[macid] &&
	     READ_ONCE(pe->peer_has_key[macid]);

	if (pe->ni_active && READ_ONCE(pe->peer_authorized[macid]) &&
	    pe->peer_wifi_id[macid]) {
		if (pe->tx.memory) {
			put_unaligned_le32((dl || ul) ? 1U : 0U,
					   pe->tx.memory + 0x11a00 + macid * 4);
			dma_wmb();
		}
		wfo_route_peer(pe, macid, dl);
		mutex_lock(&pe->uplink_lock);
		if (ul) {
			wfo_uplink_activate_peer_locked(pe, macid);
		} else if (pe->uplink_states) {
			put_unaligned_le32(0, pe->uplink_states + 0x10000 +
					      macid * 4);
			dma_wmb();
		}
		mutex_unlock(&pe->uplink_lock);
	}
}

static void wfo_sta_ctrl_reapply(struct wfo_pe *pe)
{
	unsigned int macid;

	for (macid = 1; macid < RTL9617C_WFO_MAX_MACIDS; macid++) {
		if (!READ_ONCE(pe->peer_authorized[macid]))
			continue;
		smp_rmb();
		wfo_peer_apply_preload_swd(pe, macid);
		wfo_peer_apply_offload(pe, macid);
	}
}

static void wfo_a4_program_wid(struct wfo_pe *pe, unsigned int macid)
{
	struct wfo_pe_vif_slot *ap_vif;
	struct net_device *ndev;
	bool dedicated_wid;

	wfo_a4_wid_clear_macid(pe, macid);
	if (!READ_ONCE(pe->peer_a4[macid]) || !pe->peer_wifi_id[macid] ||
	    pe->peer_wifi_id[macid] >= 64U)
		return;
	ndev = wfo_peer_netdev_get(pe, macid);
	ap_vif = wfo_vif_find(pe, ndev, NULL);
	if (ndev)
		dev_put(ndev);
	dedicated_wid = pe->peer_client[macid] ||
			!ap_vif || ap_vif->iftype != RTL9617C_WFO_IFTYPE_AP;
	if (dedicated_wid)
		wfo_a4_wid_set(pe, pe->peer_wifi_id[macid], macid);
}

static void wfo_a4_sync_work(struct work_struct *work)
{
	struct wfo_pe *pe = container_of(work, struct wfo_pe, a4_sync_work);
	unsigned int macid;

	if (!READ_ONCE(pe->running) || !READ_ONCE(pe->tx_active))
		return;
	mutex_lock(&pe->state_lock);
	if (!READ_ONCE(pe->running) || !READ_ONCE(pe->tx_active))
		goto unlock;

	for (macid = 1; macid < RTL9617C_WFO_MAX_MACIDS; macid++) {
		struct net_device *ndev;
		int wid;

		if (!READ_ONCE(pe->peer_a4[macid]) || !pe->peer_is_sta[macid])
			continue;
		ndev = wfo_peer_netdev_get(pe, macid);
		if (!ndev)
			continue;
		wid = wfo_ni_wifi_id(pe, ndev);
		dev_put(ndev);
		if (wid <= 0 || (u32)wid == pe->peer_wifi_id[macid])
			continue;
		pe->peer_wifi_id[macid] = wid;
		wfo_a4_program_wid(pe, macid);
		if (pe->ni_active && !pe->uplink_armed)
			wfo_uplink_arm(pe);
		wfo_peer_apply_offload(pe, macid);
	}
unlock:
	mutex_unlock(&pe->state_lock);
}

static int wfo_switchdev_event(struct notifier_block *nb, unsigned long event,
			       void *ptr)
{
	struct switchdev_notifier_fdb_info *fdb;
	struct net_device *dev;
	unsigned long rflags;
	unsigned int slot;

	if (event != SWITCHDEV_FDB_ADD_TO_DEVICE &&
	    event != SWITCHDEV_FDB_DEL_TO_DEVICE)
		return NOTIFY_DONE;

	dev = switchdev_notifier_info_to_dev(ptr);
	fdb = ptr;
	if (!dev || !fdb || !fdb->addr || fdb->is_local ||
	    !is_valid_ether_addr(fdb->addr))
		return NOTIFY_DONE;

	spin_lock_irqsave(&wfo_radios_lock, rflags);
	for (slot = 0; slot < 2; slot++) {
		struct wfo_pe *pe = wfo_radios[slot];
		unsigned int macid, match_macid = 0;

		if (!pe || !READ_ONCE(pe->tx_active))
			continue;
		spin_lock(&pe->lock);
		if (event == SWITCHDEV_FDB_ADD_TO_DEVICE) {
			for (macid = 1; macid < RTL9617C_WFO_MAX_MACIDS; macid++) {
				if (!pe->peer_a4[macid])
					continue;
				if (pe->peer_netdev[macid] == dev) {
					if (!match_macid)
						match_macid = macid;
				} else {
					wfo_a4_db_del_locked(pe, fdb->addr,
							     macid);
				}
			}
			if (match_macid &&
			    !ether_addr_equal(fdb->addr,
					      pe->peer_bssid[match_macid]))
				wfo_a4_db_upsert_locked(pe, fdb->addr,
							match_macid);
			else if (!match_macid)
				wfo_a4_db_del_locked(pe, fdb->addr, 0);
		} else {
			for (macid = 1; macid < RTL9617C_WFO_MAX_MACIDS; macid++) {
				if (!pe->peer_a4[macid] ||
				    pe->peer_netdev[macid] != dev)
					continue;
				wfo_a4_db_del_locked(pe, fdb->addr, macid);
			}
		}
		spin_unlock(&pe->lock);
	}
	spin_unlock_irqrestore(&wfo_radios_lock, rflags);
	return NOTIFY_DONE;
}

static struct notifier_block wfo_switchdev_nb = {
	.notifier_call = wfo_switchdev_event,
};

static int wfo_netdev_event(struct notifier_block *nb, unsigned long event,
			    void *ptr)
{
	struct net_device *dev = netdev_notifier_info_to_dev(ptr);
	unsigned long rflags;
	unsigned int slot, total_puts = 0;

	if (!dev || (event != NETDEV_UP && event != NETDEV_DOWN &&
		     event != NETDEV_UNREGISTER))
		return NOTIFY_DONE;

	spin_lock_irqsave(&wfo_radios_lock, rflags);
	for (slot = 0; slot < 2; slot++) {
		struct wfo_pe *pe = wfo_radios[slot];
		unsigned int macid;
		bool need_sync = false;

		if (!pe)
			continue;
		spin_lock(&pe->lock);
		for (macid = 1; macid < RTL9617C_WFO_MAX_MACIDS; macid++) {
			bool is_a4;

			if (pe->peer_netdev[macid] != dev)
				continue;
			is_a4 = pe->peer_a4[macid];
			if (event == NETDEV_UP) {
				if (is_a4 && READ_ONCE(pe->tx_active))
					need_sync = true;
			} else if (is_a4 || event == NETDEV_UNREGISTER) {
				if (is_a4) {
					wfo_a4_db_flush_macid_locked(pe, macid);
					wfo_a4_wid_clear_macid(pe, macid);
				}
				if (pe->tx.memory) {
					put_unaligned_le32(0, pe->tx.memory +
							      0x11a00 +
							      macid * 4);
					dma_wmb();
				}
				if (pe->uplink_states) {
					put_unaligned_le32(0, pe->uplink_states +
							      0x10000 +
							      macid * 4);
					dma_wmb();
				}
				pe->peer_wifi_id[macid] = 0;
				if (event == NETDEV_UNREGISTER) {
					pe->peer_netdev[macid] = NULL;
					total_puts++;
				}
			}
		}
		if (need_sync && READ_ONCE(pe->running) &&
		    READ_ONCE(pe->tx_active) && !pe->a4_sync_stopped)
			queue_work(system_wq, &pe->a4_sync_work);
		spin_unlock(&pe->lock);
	}
	spin_unlock_irqrestore(&wfo_radios_lock, rflags);
	while (total_puts--)
		dev_put(dev);
	return NOTIFY_DONE;
}

static struct notifier_block wfo_netdev_nb = {
	.notifier_call = wfo_netdev_event,
	.priority = 0,
};

static void wfo_sta_set_4addr(void *wfo_ctx, u8 macid,
			      struct net_device *netdev, bool enabled)
{
	struct wfo_pe *pe = wfo_ctx;
	struct net_device *cur_ndev;
	unsigned long flags;
	int wid;

	if (!pe || !READ_ONCE(pe->tx_active) || !macid ||
	    macid >= RTL9617C_WFO_MAX_MACIDS)
		return;

	mutex_lock(&pe->state_lock);
	if (!READ_ONCE(pe->tx_active))
		goto unlock;

	cur_ndev = wfo_peer_netdev_get(pe, macid);
	if (netdev && cur_ndev && cur_ndev != netdev) {
		if (READ_ONCE(pe->peer_authorized[macid]) ||
		    (pe->tx.memory &&
		     get_unaligned_le32(pe->tx.memory + 0x11a00 + macid * 4)))
			wfo_route_peer(pe, macid, false);
	}
	if (cur_ndev)
		dev_put(cur_ndev);

	WRITE_ONCE(pe->peer_a4[macid], enabled);
	if (netdev)
		wfo_peer_netdev_set(pe, macid, netdev);

	if (enabled) {
		wfo_mc_invalidate(pe, macid, &pe->mc_route_ready[macid]);
		pe->mc_ap_peer[macid] = false;
		wfo_peer_apply_preload_swd(pe, macid);
	} else {
		wfo_a4_db_flush_macid(pe, macid);
		pe->mc_ap_peer[macid] = READ_ONCE(pe->peer_authorized[macid]) &&
					!pe->peer_client[macid];
		wfo_peer_apply_preload_swd(pe, macid);
	}

	spin_lock_irqsave(&pe->lock, flags);
	if (pe->tx.memory) {
		u32 w2 = get_unaligned_le32(pe->tx.memory + 0xd000 +
					    macid * 32 + 8);

		w2 = (w2 & ~(0x3fU << 16)) | (wfo_peer_hdr_bytes(pe, macid) << 16);
		put_unaligned_le32(w2, pe->tx.memory + 0xd000 + macid * 32 + 8);
		dma_wmb();
	}
	spin_unlock_irqrestore(&pe->lock, flags);

	cur_ndev = wfo_peer_netdev_get(pe, macid);
	wid = wfo_ni_wifi_id(pe, cur_ndev);
	if (cur_ndev)
		dev_put(cur_ndev);
	pe->peer_wifi_id[macid] = wid > 0 ? wid : 0;
	wfo_a4_program_wid(pe, macid);

	if (pe->ni_active && !pe->uplink_armed && pe->peer_wifi_id[macid])
		wfo_uplink_arm(pe);
	mutex_lock(&pe->uplink_lock);
	if (pe->uplink_states) {
		if (pe->peer_wifi_id[macid] && pe->peer_has_key[macid] &&
		    READ_ONCE(pe->peer_authorized[macid]) &&
		    wfo_peer_ul_allowed(pe, macid)) {
			wfo_uplink_activate_peer_locked(pe, macid);
		} else {
			put_unaligned_le32(0, pe->uplink_states + 0x10000 +
					      macid * 4);
			dma_wmb();
		}
	}
	mutex_unlock(&pe->uplink_lock);

	if (pe->ni_active && READ_ONCE(pe->peer_authorized[macid]) &&
	    pe->peer_wifi_id[macid]) {
		bool key_ok = !READ_ONCE(pe->peer_key_required[macid]) ||
			      READ_ONCE(pe->peer_has_key[macid]);
		bool dl = wfo_peer_dl_allowed(pe, macid) && key_ok;
		bool ul = wfo_peer_ul_allowed(pe, macid) &&
			  READ_ONCE(pe->peer_has_key[macid]);

		if (pe->tx.memory) {
			put_unaligned_le32((dl || ul) ? 1U : 0U,
					   pe->tx.memory + 0x11a00 + macid * 4);
			dma_wmb();
		}
		wfo_route_peer(pe, macid, dl);
	}
unlock:
	mutex_unlock(&pe->state_lock);
}

static void wfo_sta_add(void *wfo_ctx, const struct rtl9617c_wfo_sta_caps *caps)
{
	struct wfo_pe *pe = wfo_ctx;
	unsigned int macid = caps->macid;
	unsigned long flags;

	if (!pe || !READ_ONCE(pe->tx_active) || !macid ||
	    macid >= RTL9617C_WFO_MAX_MACIDS)
		return;
	mutex_lock(&pe->state_lock);
	if (!READ_ONCE(pe->tx_active)) {
		mutex_unlock(&pe->state_lock);
		return;
	}
	wfo_peer_tables_clear(pe, macid);
	wfo_peer_netdev_set(pe, macid, caps->netdev);
	spin_lock_irqsave(&pe->lock, flags);
	pe->peer_is_sta[macid] = true;
	pe->peer_qos[macid] = caps->wme;
	pe->peer_client[macid] = caps->iftype == RTL9617C_WFO_IFTYPE_STA;
	WRITE_ONCE(pe->peer_a4[macid], caps->use_4addr);
	ether_addr_copy(pe->peer_addr[macid], caps->addr);
	ether_addr_copy(pe->peer_bssid[macid], caps->bssid);

	if (pe->tx.memory) {
		put_unaligned_le32(pe->mib.ps_timeout_sec,
				   pe->tx.memory + RTL_AX_NI_PS_TIMEOUT + macid * 4);
		put_unaligned_le32(wfo_peer_hdr_bytes(pe, macid) << 16,
				   pe->tx.memory + 0xd000 + macid * 32 + 8);
		memcpy(pe->tx.memory + 0xe400 + macid * 8, caps->addr, ETH_ALEN);
		memcpy(pe->tx.memory + RTL_AX_TX_PEER_BSSID + macid * 8,
		       caps->bssid, ETH_ALEN);
		put_unaligned_le32(((u32)macid << 24) | BIT(18) |
				   ((u32)pe->checksum_enabled << 17) |
				   ((u32)pe->peer_client[macid] << 23),
				   pe->tx.memory + 0xd000 + macid * 32 + 16);
		dma_wmb();
	}
	spin_unlock_irqrestore(&pe->lock, flags);
	mutex_unlock(&pe->state_lock);
}

static void wfo_sta_remove(void *wfo_ctx, u8 macid)
{
	struct wfo_pe *pe = wfo_ctx;

	if (!pe || !READ_ONCE(pe->tx_active) || !macid ||
	    macid >= RTL9617C_WFO_MAX_MACIDS)
		return;
	mutex_lock(&pe->state_lock);
	if (!READ_ONCE(pe->tx_active)) {
		mutex_unlock(&pe->state_lock);
		return;
	}
	wfo_bfee_set_peer(pe, macid, (struct wfo_pe_bfee_params){});
	wfo_route_peer(pe, macid, false);
	wfo_a4_db_flush_macid(pe, macid);
	wfo_a4_wid_clear_macid(pe, macid);
	if (test_and_clear_bit(macid, pe->preload_peers)) {
		unsigned long flags;
		bool had_swd;

		spin_lock_irqsave(&pe->lock, flags);
		had_swd = READ_ONCE(pe->peer_short_wd[macid]);
		pe->peer_preload[macid] = false;
		WRITE_ONCE(pe->peer_short_wd[macid], false);
		wfo_write_peer_w5(pe, macid);
		spin_unlock_irqrestore(&pe->lock, flags);
		pe->host_ops->send_h2c_cmac_ext(pe->host_ctx, macid,
						0, had_swd ? 0xf0000000U : 0,
						0, had_swd ? 0x1ffU : 0,
						0, BIT(15) | (had_swd ? BIT(7) : 0),
						0, 0,
						0, had_swd ? BIT(14) : 0);
	}
	mutex_lock(&pe->uplink_lock);
	if (pe->uplink_states) {
		unsigned int tid;

		put_unaligned_le32(0, pe->uplink_states + 0x10000 + macid * 4);
		put_unaligned_le32(0, pe->uplink_states + 0x10200 + macid * 4);
		dma_wmb();
		for (tid = 0; tid < 16; tid++)
			put_unaligned_le32(0, pe->uplink_states +
					   (macid * 16 + tid) * 32);
		dma_wmb();
		memset(pe->uplink_states + macid * 16 * 32, 0, 16 * 32);
		dma_wmb();
	}
	memset(pe->uplink_seen[macid], 0, sizeof(pe->uplink_seen[macid]));
	WRITE_ONCE(pe->peer_has_key[macid], false);
	WRITE_ONCE(pe->peer_keyidx[macid], 0);
	pe->uplink_trigger_tids[macid] = 0;
	pe->uplink_pending_tids[macid] = 0;
	mutex_unlock(&pe->uplink_lock);
	wfo_peer_tables_clear(pe, macid);
	mutex_unlock(&pe->state_lock);
}

static void wfo_clear_peer_ps(struct wfo_pe *pe, unsigned int macid)
{
	unsigned long flags;

	spin_lock_irqsave(&pe->lock, flags);
	WRITE_ONCE(pe->peer_asleep[macid], false);
	WRITE_ONCE(pe->ps_grant_pending[macid], 0);
	if (READ_ONCE(pe->tx_active) && pe->tx.memory) {
		u8 *ps = pe->tx.memory + 0xe800 + macid * 16;
		u8 *ver = pe->tx.memory + RTL_AX_NI_PS_VERSION + macid * 4;
		u32 v = get_unaligned_le32(ver);

		put_unaligned_le32(v + 1, ver);
		dma_wmb();
		put_unaligned_le32(0, ps);
		put_unaligned_le32(0, ps + 4);
		put_unaligned_le32(0, ps + 12);
		dma_wmb();
		put_unaligned_le32(v + 2, ver);
		dma_wmb();
	}
	spin_unlock_irqrestore(&pe->lock, flags);
	WRITE_ONCE(pe->route_tim[macid], U16_MAX);
	if (READ_ONCE(pe->running))
		queue_work_on(wfo_work_cpu(), system_wq, &pe->ps_work);
}

static void wfo_sta_assoc(void *wfo_ctx,
			  const struct rtl9617c_wfo_sta_caps *caps,
			  bool associated)
{
	static const u8 queue_mask[8] = { 8, 4, 4, 8, 2, 2, 1, 1 };
	struct wfo_pe *pe = wfo_ctx;
	unsigned int macid = caps->macid;
	u8 trigger_tids = 0;
	unsigned int tid;
	bool is_a4;

	if (!pe || !READ_ONCE(pe->tx_active) || !macid ||
	    macid >= RTL9617C_WFO_MAX_MACIDS)
		return;
	wfo_mc_invalidate(pe, macid, &pe->mc_route_ready[macid]);
	is_a4 = associated && (caps->use_4addr || READ_ONCE(pe->peer_a4[macid]));
	WRITE_ONCE(pe->peer_a4[macid], is_a4);
	if (associated) {
		struct wfo_pe_traffic_peer *traffic = &pe->traffic[macid];
		struct wfo_pe_vif_slot *vslot = NULL;
		unsigned long flags;
		u32 rate, rate_caps, policy;
		u8 sub_limit;
		u16 rc_limit;
		int wid;

		pe->peer_is_sta[macid] = true;
		pe->peer_client[macid] = caps->iftype == RTL9617C_WFO_IFTYPE_STA;
		pe->peer_qos[macid] = caps->wme;
		pe->peer_ampdu_density[macid] = caps->ampdu_density;
		pe->peer_swd_capable[macid] = caps->has_he && caps->ldpc;
		ether_addr_copy(pe->peer_addr[macid], caps->addr);
		ether_addr_copy(pe->peer_bssid[macid], caps->bssid);
		wfo_peer_netdev_set(pe, macid, caps->netdev);

		/* Never register 4-addr AP_VLAN netdevs into pe->vifs[] */
		if (!(is_a4 && caps->iftype == RTL9617C_WFO_IFTYPE_AP))
			vslot = wfo_vif_upsert(pe, caps->iftype,
					       caps->iftype == RTL9617C_WFO_IFTYPE_STA ?
					       (int)macid : -1,
					       caps->bssid, caps->netdev);
		wid = vslot ? (int)vslot->wifi_id : wfo_ni_wifi_id(pe, caps->netdev);
		pe->peer_wifi_id[macid] = wid > 0 ? wid : 0;

		wfo_rate_caps_from_sta(pe, caps, &rate, &rate_caps);
		spin_lock_irqsave(&pe->lock, flags);
		put_unaligned_le32(pe->mib.ps_timeout_sec,
				   pe->tx.memory + RTL_AX_NI_PS_TIMEOUT + macid * 4);
		put_unaligned_le32(wfo_peer_hdr_bytes(pe, macid) << 16,
				   pe->tx.memory + 0xd000 + macid * 32 + 8);
		memcpy(pe->tx.memory + 0xe400 + macid * 8, caps->addr, ETH_ALEN);
		memcpy(pe->tx.memory + RTL_AX_TX_PEER_BSSID + macid * 8,
		       caps->bssid, ETH_ALEN);
		pe->peer_bw[macid] = caps->bw;
		pe->peer_min_hw_rate[macid] = caps->min_hw_rate;
		pe->peer_rates[macid] = rate | BIT(31);
		put_unaligned_le32(rate, pe->tx.memory + 0xd000 + macid * 32 + 12);
		put_unaligned_le32(rate_caps, pe->tx.memory + 0xe200 + macid * 4);
		dma_wmb();
		spin_unlock_irqrestore(&pe->lock, flags);

		wfo_a4_program_wid(pe, macid);
		wfo_bfee_set_peer(pe, macid, wfo_bfee_params_from_caps(pe, caps));

		memset(traffic, 0, sizeof(*traffic));
		traffic->band5g = pe->slot == 0;
		traffic->he = caps->has_he;
		traffic->vht = caps->has_vht;
		traffic->bandwidth = caps->bw;
		traffic->nss = caps->rx_nss;
		traffic->max_bytes = rate_caps >> 18;
		traffic->max_num = traffic->max_bytes > 7433 ? 7 :
				   traffic->max_bytes > 3793 ? 4 : 2;
		sub_limit = READ_ONCE(pe->mib.amsdu_max_subframes) ?:
			    RTL_AX_AMSDU_MAX_SUBFRAMES;
		if (caps->max_amsdu_subframes &&
		    caps->max_amsdu_subframes < sub_limit)
			sub_limit = caps->max_amsdu_subframes;
		if (!READ_ONCE(pe->mib.amsdu_enable) ||
		    pe->sta_ctrl[macid].amsdu_mode < 0 || sub_limit <= 1) {
			traffic->amsdu_num = 0;
			traffic->amsdu_bytes = 0;
		} else if (pe->sta_ctrl[macid].amsdu_mode > 0) {
			traffic->amsdu_num = clamp_t(u8,
						     pe->sta_ctrl[macid].amsdu_subframes ?: 2,
						     1, sub_limit);
			traffic->amsdu_bytes = pe->sta_ctrl[macid].amsdu_bytes ?:
					       traffic->max_bytes;
			if (READ_ONCE(pe->mib.amsdu_max_bytes) &&
			    traffic->amsdu_bytes > READ_ONCE(pe->mib.amsdu_max_bytes))
				traffic->amsdu_bytes = READ_ONCE(pe->mib.amsdu_max_bytes);
			if (traffic->amsdu_num <= 1 || !traffic->amsdu_bytes) {
				traffic->amsdu_num = 0;
				traffic->amsdu_bytes = 0;
			}
			sub_limit = traffic->amsdu_num;
		} else {
			traffic->amsdu_num = min(traffic->max_num, sub_limit);
			traffic->amsdu_bytes = traffic->max_bytes;
			if (READ_ONCE(pe->mib.amsdu_max_bytes) &&
			    traffic->amsdu_bytes > READ_ONCE(pe->mib.amsdu_max_bytes))
				traffic->amsdu_bytes = READ_ONCE(pe->mib.amsdu_max_bytes);
			if (traffic->amsdu_num <= 1 || !traffic->amsdu_bytes) {
				traffic->amsdu_num = 0;
				traffic->amsdu_bytes = 0;
			}
		}
		rc_limit = traffic->amsdu_num ? traffic->amsdu_bytes : 1;
		pe->host_ops->set_sta_rc_amsdu(pe->host_ctx, caps->addr,
					       caps->bssid, rc_limit);
		dma_rmb();
		traffic->tx_seen = pe->peer_arm_tx_bytes[macid] +
				   get_unaligned_le32(pe->tx.memory +
						      RTL_AX_TX_PEER_STATS + macid * 8);
		pe->peer_ni_tx_bytes_seen[macid] =
			get_unaligned_le32(pe->tx.memory +
					   RTL_AX_TX_PEER_STATS + macid * 8);
		pe->peer_ni_tx_acks_seen[macid] =
			get_unaligned_le32(pe->tx.memory +
					   RTL_AX_TX_PEER_ACKS + macid * 4);
		memset(pe->peer_ni_ac_seen[macid], 0,
		       sizeof(pe->peer_ni_ac_seen[macid]));
		for (tid = 0; tid < 8; tid++)
			pe->peer_ni_ac_seen[macid][wfo_tid_to_ieee_ac[tid]] +=
				get_unaligned_le32(pe->tx.memory +
						   RTL_AX_NI_TX_ACTIVITY +
						   (macid * 8 + tid) * 4);
		traffic->packets_seen = pe->peer_arm_tx_pkts[macid] +
					get_unaligned_le32(pe->tx.memory +
							   RTL_AX_TX_PEER_STATS + macid * 8 + 4);
		traffic->rx_seen = pe->peer_arm_rx_bytes[macid] +
				   (pe->rx.memory ?
				    get_unaligned_le32(pe->rx.memory +
						       RTL_AX_RX_PEER_BYTES + macid * 4) : 0);
		traffic->sample_ns = ktime_get_ns();
		policy = traffic->amsdu_num ?
			 rtl_ax_amsdu_queue_policy(traffic->amsdu_bytes,
						   traffic->amsdu_num,
						   traffic->bandwidth,
						   traffic->band5g,
						   0, 0, sub_limit) : 0;
		if (policy) {
			u8 qmode = READ_ONCE(pe->sta_ctrl[macid].queue_mode);

			if (qmode == WFO_STA_QMODE_BATCH)
				policy |= RTL_AX_AMSDU_BATCH;
			else if (qmode == WFO_STA_QMODE_NOBATCH)
				policy &= ~RTL_AX_AMSDU_BATCH;
		}
		put_unaligned_le32(policy, pe->tx.memory +
					   RTL_AX_TX_PEER_AMSDU + macid * 4);
		dma_wmb();

		pe->mc_ap_peer[macid] = caps->iftype == RTL9617C_WFO_IFTYPE_AP &&
					!is_a4;
		/* Publish authorization only after peer_addr, traffic, and NI
		 * accounting baselines are initialized so wfo_traffic_work()
		 * never computes a phantom airtime deficit on MACID reuse. */
		smp_wmb();
		WRITE_ONCE(pe->peer_authorized[macid], true);

		wfo_peer_apply_preload_swd(pe, macid);
		spin_lock_irqsave(&pe->lock, flags);
		wfo_write_peer_w5(pe, macid);
		spin_unlock_irqrestore(&pe->lock, flags);

		for (tid = 0; tid < 8; tid++)
			if (caps->uapsd_queues & queue_mask[tid])
				trigger_tids |= BIT(tid);
		if (pe->ni_active && !pe->uplink_armed)
			wfo_uplink_arm(pe);
		mutex_lock(&pe->uplink_lock);
		pe->uplink_trigger_tids[macid] = trigger_tids;
		wfo_uplink_activate_peer_locked(pe, macid);
		mutex_unlock(&pe->uplink_lock);
		wfo_peer_apply_offload(pe, macid);
	} else {
		pe->mc_ap_peer[macid] = false;
		WRITE_ONCE(pe->peer_authorized[macid], false);
		if (pe->tx.memory) {
			put_unaligned_le32(0, pe->tx.memory + 0x11a00 + macid * 4);
			dma_wmb();
		}
		wfo_a4_db_flush_macid(pe, macid);
		wfo_a4_wid_clear_macid(pe, macid);
		wfo_clear_peer_ps(pe, macid);
		wfo_bfee_set_peer(pe, macid, (struct wfo_pe_bfee_params){});
		wfo_route_peer(pe, macid, false);
		if (test_and_clear_bit(macid, pe->preload_peers)) {
			unsigned long flags;
			bool had_swd;

			spin_lock_irqsave(&pe->lock, flags);
			had_swd = READ_ONCE(pe->peer_short_wd[macid]);
			pe->peer_preload[macid] = false;
			WRITE_ONCE(pe->peer_short_wd[macid], false);
			wfo_write_peer_w5(pe, macid);
			spin_unlock_irqrestore(&pe->lock, flags);
			pe->host_ops->send_h2c_cmac_ext(pe->host_ctx, macid,
							0, had_swd ? 0xf0000000U : 0,
							0, had_swd ? 0x1ffU : 0,
							0, BIT(15) | (had_swd ? BIT(7) : 0),
							0, 0,
							0, had_swd ? BIT(14) : 0);
		}
		mutex_lock(&pe->uplink_lock);
		if (pe->uplink_states) {
			put_unaligned_le32(0, pe->uplink_states + 0x10000 + macid * 4);
			dma_wmb();
		}
		mutex_unlock(&pe->uplink_lock);
	}
}

static void wfo_sta_notify(void *wfo_ctx, u8 macid, bool asleep)
{
	struct wfo_pe *pe = wfo_ctx;
	unsigned long flags;

	if (!pe || !READ_ONCE(pe->tx_active) || !macid ||
	    macid >= RTL9617C_WFO_MAX_MACIDS)
		return;

	spin_lock_irqsave(&pe->lock, flags);
	if (asleep)
		wfo_mc_invalidate_locked(pe, macid);
	WRITE_ONCE(pe->peer_asleep[macid], asleep);
	WRITE_ONCE(pe->ps_grant_pending[macid], 0);
	if (READ_ONCE(pe->tx_active) && pe->tx.memory) {
		u8 *ps = pe->tx.memory + 0xe800 + macid * 16;
		u8 *ver = pe->tx.memory + RTL_AX_NI_PS_VERSION + macid * 4;
		u32 v = get_unaligned_le32(ver);

		put_unaligned_le32(v + 1, ver);
		dma_wmb();
		put_unaligned_le32(asleep ? 1 : 0, ps);
		put_unaligned_le32(0, ps + 4);
		put_unaligned_le32(0, ps + 12);
		dma_wmb();
		put_unaligned_le32(v + 2, ver);
		dma_wmb();
	}
	spin_unlock_irqrestore(&pe->lock, flags);
	WRITE_ONCE(pe->route_tim[macid], U16_MAX);
	if (READ_ONCE(pe->peer_authorized[macid]) && READ_ONCE(pe->running))
		queue_work_on(wfo_work_cpu(), system_wq, &pe->ps_work);
}

#if WFO_HAS_PS_EOSP_ABI
static bool wfo_has_buffered_frames(void *wfo_ctx, u8 macid, u16 tids)
{
	struct wfo_pe *pe = wfo_ctx;
	unsigned int tid;

	if (!pe || !READ_ONCE(pe->tx_active) || !pe->tx.memory ||
	    !macid || macid >= RTL9617C_WFO_MAX_MACIDS ||
	    !READ_ONCE(pe->peer_asleep[macid]))
		return false;

	dma_rmb();
	for (tid = 0; tid < 8; tid++) {
		if ((tids & BIT(tid)) &&
		    get_unaligned_le32(pe->tx.memory + 0x13000 +
				       (macid * 8 + tid) * 4))
			return true;
	}
	return false;
}

static bool wfo_release_buffered_frames(void *wfo_ctx, u8 macid, u16 tids,
					int num_frames, bool is_uapsd,
					bool more_data)
{
	struct wfo_pe *pe = wfo_ctx;
	unsigned long flags;
	unsigned int tid;
	u16 avail = 0;
	u32 gen, grant_flags, v;
	u8 *ps, *ver;

	if (!pe || !macid || macid >= RTL9617C_WFO_MAX_MACIDS ||
	    num_frames <= 0)
		return false;

	spin_lock_irqsave(&pe->lock, flags);
	if (!READ_ONCE(pe->running) || !READ_ONCE(pe->tx_active) ||
	    !pe->tx.memory || !READ_ONCE(pe->peer_asleep[macid])) {
		spin_unlock_irqrestore(&pe->lock, flags);
		return false;
	}

	dma_rmb();
	for (tid = 0; tid < 8; tid++) {
		if ((tids & BIT(tid)) &&
		    get_unaligned_le32(pe->tx.memory + 0x13000 +
				       (macid * 8 + tid) * 4))
			avail |= BIT(tid);
	}
	if (!avail) {
		spin_unlock_irqrestore(&pe->lock, flags);
		return false;
	}

	gen = ++pe->ps_grant_seq[macid];
	if (!gen)
		gen = ++pe->ps_grant_seq[macid];
	grant_flags = ((u32)(avail & 0xff) << 16) |
		      ((u32)clamp_t(int, num_frames, 1, 63) << 8) |
		      (is_uapsd ? BIT(0) : 0) |
		      (more_data ? BIT(1) : 0);

	WRITE_ONCE(pe->ps_grant_pending[macid], gen);
	pe->ps_grant_uapsd[macid] = is_uapsd;
	if (avail & 0xf8)
		pe->ps_grant_tid[macid] = fls(avail & 0xff) - 1;
	else if (avail & BIT(0))
		pe->ps_grant_tid[macid] = 0;
	else
		pe->ps_grant_tid[macid] = fls(avail & 0xff) - 1;
	WRITE_ONCE(pe->ps_grant_deadline[macid], jiffies + msecs_to_jiffies(250));
	pe->ps_grants++;

	ps = pe->tx.memory + 0xe800 + macid * 16;
	ver = pe->tx.memory + RTL_AX_NI_PS_VERSION + macid * 4;
	v = get_unaligned_le32(ver);
	put_unaligned_le32(v + 1, ver);
	dma_wmb();
	put_unaligned_le32(gen, ps + 4);
	put_unaligned_le32(grant_flags, ps + 12);
	dma_wmb();
	put_unaligned_le32(v + 2, ver);
	dma_wmb();

	spin_unlock_irqrestore(&pe->lock, flags);
	return true;
}
#endif

static void wfo_vif_up(void *wfo_ctx, const struct rtl9617c_wfo_vif_info *vif)
{
	struct wfo_pe *pe = wfo_ctx;
	struct wfo_pe_vif_slot *vslot;
	unsigned int macid;

	if (!pe || !READ_ONCE(pe->tx_active) || !vif)
		return;

	vslot = wfo_vif_upsert(pe, vif->iftype, vif->mac_id, vif->addr,
			       vif->netdev);
	if (vif->iftype == RTL9617C_WFO_IFTYPE_AP) {
		if (!vif->mac_id ||
		    is_zero_ether_addr(pe->tx.memory + PE_PROBE_MAILBOX + 64))
			memcpy(pe->tx.memory + PE_PROBE_MAILBOX + 64,
			       vif->addr, ETH_ALEN);
		if (vif->mac_id < RTL9617C_WFO_MAX_MACIDS &&
		    !pe->peer_is_sta[vif->mac_id])
			memcpy(pe->tx.memory + RTL_AX_TX_PEER_BSSID + vif->mac_id * 8,
			       vif->addr, ETH_ALEN);
	}
	dma_wmb();

	if (pe->ni_active && vslot && vslot->wifi_id) {
		if (!pe->uplink_armed || !pe->uplink_default_wifi_id)
			wfo_uplink_arm(pe);
		/* Refresh any already-authorized peers bound to this VIF */
		for (macid = 1; macid < RTL9617C_WFO_MAX_MACIDS; macid++) {
			struct net_device *pndev;

			if (!pe->peer_authorized[macid])
				continue;
			pndev = wfo_peer_netdev_get(pe, macid);
			if (READ_ONCE(pe->peer_a4[macid]) &&
			    pndev && pndev != vslot->netdev) {
				dev_put(pndev);
				continue;
			}
			if (pndev != vslot->netdev &&
			    !ether_addr_equal(pe->peer_bssid[macid], vif->addr)) {
				if (pndev)
					dev_put(pndev);
				continue;
			}
			if (pndev)
				dev_put(pndev);
			pe->peer_wifi_id[macid] = vslot->wifi_id;
			memcpy(pe->tx.memory + RTL_AX_TX_PEER_BSSID + macid * 8,
			       vif->addr, ETH_ALEN);
			wfo_a4_program_wid(pe, macid);
			wfo_peer_apply_offload(pe, macid);
		}
	}
}

static void wfo_vif_down(void *wfo_ctx,
			 const struct rtl9617c_wfo_vif_info *vif)
{
	struct wfo_pe *pe = wfo_ctx;
	struct wfo_pe_vif_slot *vslot;
	unsigned int macid;

	if (!pe || !vif)
		return;

	mutex_lock(&pe->state_lock);
	for (macid = 1; macid < RTL9617C_WFO_MAX_MACIDS; macid++) {
		struct net_device *pndev = wfo_peer_netdev_get(pe, macid);
		bool match = vif->netdev ?
			     (pndev == vif->netdev) :
			     (!is_zero_ether_addr(vif->addr) &&
			      ether_addr_equal(pe->peer_bssid[macid], vif->addr));
		if (pndev)
			dev_put(pndev);
		if (!match)
			continue;
		if (pe->peer_authorized[macid] ||
		    (pe->tx.memory &&
		     get_unaligned_le32(pe->tx.memory + 0x11a00 + macid * 4)))
			wfo_route_peer(pe, macid, false);
		if (pe->tx.memory) {
			put_unaligned_le32(0, pe->tx.memory + 0x11a00 + macid * 4);
			dma_wmb();
		}
		mutex_lock(&pe->uplink_lock);
		if (pe->uplink_states) {
			put_unaligned_le32(0, pe->uplink_states + 0x10000 + macid * 4);
			dma_wmb();
		}
		pe->peer_wifi_id[macid] = 0;
		mutex_unlock(&pe->uplink_lock);
		wfo_peer_netdev_set(pe, macid, NULL);
	}

	if (pe->tx.memory && vif->mac_id < RTL9617C_WFO_MAX_MACIDS &&
	    !pe->peer_is_sta[vif->mac_id]) {
		memset(pe->tx.memory + RTL_AX_TX_PEER_BSSID + vif->mac_id * 8,
		       0, 8);
		dma_wmb();
	}

	vslot = wfo_vif_find(pe, vif->netdev, vif->addr);
	if (vslot) {
		if (vslot->netdev)
			dev_put(vslot->netdev);
		memset(vslot, 0, sizeof(*vslot));
	}
	wfo_vif_refresh_default(pe);
	if (pe->tx.memory && vif->iftype == RTL9617C_WFO_IFTYPE_AP &&
	    ether_addr_equal(pe->tx.memory + PE_PROBE_MAILBOX + 64,
			     vif->addr)) {
		struct wfo_pe_vif_slot *primary = wfo_vif_select_primary(pe);

		if (primary && primary->iftype == RTL9617C_WFO_IFTYPE_AP)
			memcpy(pe->tx.memory + PE_PROBE_MAILBOX + 64,
			       primary->addr, ETH_ALEN);
		else
			eth_zero_addr(pe->tx.memory + PE_PROBE_MAILBOX + 64);
		dma_wmb();
	}
	mutex_unlock(&pe->state_lock);
}

static void wfo_snapshot_tx_pn(struct wfo_pe *pe)
{
	unsigned int macid;

	if (pe->tx.memory)
		dma_rmb();
	for (macid = 1; macid < RTL9617C_WFO_MAX_MACIDS; macid++) {
		u64 floor;

		if (!pe->peer_has_key[macid])
			continue;
		if (pe->tx.memory) {
			u32 ni_pkts = get_unaligned_le32(pe->tx.memory +
							 RTL_AX_TX_PEER_STATS +
							 macid * 8 + 4);

			pe->peer_pn_ni_pkts_accum[macid] +=
				(u32)(ni_pkts - pe->peer_pn_ni_pkts_seen[macid]);
			pe->peer_pn_ni_pkts_seen[macid] = ni_pkts;
		}
		floor = pe->peer_pn_base[macid] +
			pe->peer_pn_ni_pkts_accum[macid] +
			pe->peer_pn_arm_mpdus[macid] + 4096ULL;
		if (floor > (1ULL << 48) - 2ULL)
			floor = (1ULL << 48) - 2ULL;
		if (test_bit(macid, pe->saved_pn_mask) &&
		    pe->saved_pn_keyidx[macid] == pe->peer_keyidx[macid] &&
		    pe->saved_pn_floor[macid] > floor)
			floor = pe->saved_pn_floor[macid];
		pe->saved_pn_keyidx[macid] = pe->peer_keyidx[macid];
		pe->saved_pn_floor[macid] = floor;
		__set_bit(macid, pe->saved_pn_mask);
	}
}

static void wfo_sync_saved_tx_pn(struct wfo_pe *pe)
{
	unsigned int macid;

	if (pe->host_ops->sync_tx_pn) {
		for_each_set_bit(macid, pe->saved_pn_mask,
				 RTL9617C_WFO_MAX_MACIDS)
			pe->host_ops->sync_tx_pn(pe->host_ctx, macid,
						 pe->saved_pn_keyidx[macid],
						 pe->saved_pn_floor[macid]);
	}
	bitmap_zero(pe->saved_pn_mask, RTL9617C_WFO_MAX_MACIDS);
}

static void wfo_snapshot_tx_seq(struct wfo_pe *pe, u16 margin)
{
	unsigned int macid, tid;

	if (!pe->tx.memory ||
	    !bitmap_empty(pe->saved_seq_mask, RTL9617C_WFO_MAX_MACIDS))
		return;
	dma_rmb();
	for (macid = 1; macid < RTL9617C_WFO_MAX_MACIDS; macid++) {
		if (!pe->peer_is_sta[macid] && !pe->peer_authorized[macid])
			continue;
		for (tid = 0; tid < RTL9617C_WFO_MAX_TIDS; tid++) {
			u32 seq = get_unaligned_le32(pe->tx.memory + 0x10000 +
						     (macid * 8 + tid) * 4);

			pe->saved_tx_seq[macid][tid] = (seq + margin) & 0xfffU;
		}
		__set_bit(macid, pe->saved_seq_mask);
	}
}

static void wfo_sync_saved_tx_seq(struct wfo_pe *pe)
{
	unsigned int macid, tid;

	if (pe->host_ops->sync_tx_seq) {
		for_each_set_bit(macid, pe->saved_seq_mask,
				 RTL9617C_WFO_MAX_MACIDS) {
			for (tid = 0; tid < RTL9617C_WFO_MAX_TIDS; tid++)
				pe->host_ops->sync_tx_seq(pe->host_ctx, macid,
							  tid,
							  pe->saved_tx_seq[macid][tid]);
		}
	}
	bitmap_zero(pe->saved_seq_mask, RTL9617C_WFO_MAX_MACIDS);
}

static void wfo_cleanup(struct wfo_pe *pe, bool restore_host, bool wake_queues,
			bool freeing_radio)
{
	DECLARE_BITMAP(preload_save, RTL9617C_WFO_MAX_MACIDS);
	DECLARE_BITMAP(swd_save, RTL9617C_WFO_MAX_MACIDS);
	unsigned long flags;
	unsigned int macid;
	int rx_stop_err, tx_stop_err = 0;
	bool rx_dma_safe, tx_dma_safe;

	mutex_lock(&pe->state_lock);
	/* Withdraw the FE hash before pausing either radio queue. */
	wfo_mc_unregister(pe);
	pe->host_ops->quiesce_irq_napi(pe->host_ctx);

	WRITE_ONCE(pe->attached, false);
	atomic_andnot(BIT(pe->slot), &wfo_attached_mask);
	spin_lock_irqsave(&pe->lock, flags);
	WRITE_ONCE(pe->running, false);
	pe->a4_sync_stopped = true;
	spin_unlock_irqrestore(&pe->lock, flags);
	wfo_sync_host_state(pe);
	wake_up_all(&pe->wait);

	cancel_delayed_work_sync(&pe->traffic_work);
	/* Kill tx_tasklet before cancelling tx_batch_timer so a running
	 * tasklet cannot re-arm the timer, then kill again after dispatch.
	 */
	tasklet_kill(&pe->tx_tasklet);
	hrtimer_cancel(&pe->tx_batch_timer);
	cancel_work_sync(&pe->tx_batch_dispatch);
	tasklet_kill(&pe->tx_tasklet);
	hrtimer_cancel(&pe->credit_timer);
	atomic_set(&pe->txq_schedule, 0);
	pe->tx_tail_deadline = 0;

	if (READ_ONCE(pe->tx_active))
		wfo_tx_pause(pe);

	wfo_dma_pause(pe);

	/* Stop both PE0 (RX) and PE1 (TX) and detach shared IRQs before
	 * cancelling deferred work or releasing any SKBs / DMA buffers.
	 * Also stop slots left attached by a timed-out pe_probe_start().
	 */
	rx_stop_err = wfo_rx_context_stop(pe);
	if (!rx_stop_err && READ_ONCE(pe->rx.attached))
		rx_stop_err = pe_probe_stop(&pe->rx);
	if (READ_ONCE(pe->tx_active)) {
		WRITE_ONCE(pe->tx_active, false);
		wfo_sync_host_state(pe);
		wake_up_all(&pe->wait);
		tx_stop_err = pe_probe_stop(&pe->tx);
	} else if (READ_ONCE(pe->tx.attached)) {
		tx_stop_err = pe_probe_stop(&pe->tx);
	}
	wfo_event_release(pe);
	cancel_delayed_work_sync(&pe->work);
	hrtimer_cancel(&pe->uplink_sync_timer);
	cancel_delayed_work_sync(&pe->work);
	cancel_work_sync(&pe->ps_work);

	wfo_a4_db_flush_macid(pe, 0);
	if (pe->tx.memory) {
		for (macid = 1; macid < RTL9617C_WFO_MAX_MACIDS; macid++)
			if (pe->peer_authorized[macid] ||
			    get_unaligned_le32(pe->tx.memory + 0x11a00 + macid * 4))
				wfo_route_peer(pe, macid, false);
	}
	wfo_vifs_release(pe);

	rx_dma_safe = (rx_stop_err == 0);
	tx_dma_safe = (tx_stop_err == 0);
	if (freeing_radio) {
		/* Halt PE core immediately if we are the last user while
		 * pe->dma_device is still alive, before releasing NI or
		 * secondary DMA buffers. */
		if (pe_probe_quiesce_for_free(&pe->rx))
			rx_dma_safe = true;
		if (pe_probe_quiesce_for_free(&pe->tx))
			tx_dma_safe = true;
	}

	/* Only release NI uplink coherent DMA once PE0/PE1 are confirmed stopped. */
	if (rx_dma_safe && tx_dma_safe) {
		wfo_ni_release(pe, tx_stop_err == 0);
	} else if (pe->ni_active || pe->uplink_armed || pe->ni_reset_registered) {
		wfo_ni_unregister_reset(pe);
		dev_err(pe->host_dma_dev,
			"wfo radio%u PE still active (rx=%d tx=%d); retaining NI uplink DMA to avoid live DMA UAF\n",
			pe->slot, rx_stop_err, tx_stop_err);
		pe->ni_active = false;
		pe->uplink_armed = false;
		pe->uplink_default_wifi_id = 0;
	}

	if (tx_dma_safe) {
		wfo_tx_slots_release(pe);
		wfo_tx_dma_free(pe);
	} else {
		dev_err(pe->host_dma_dev,
			"wfo radio%u PE1 TX stop failed (%d); retaining TX DMA buffers to avoid live DMA UAF\n",
			pe->slot, tx_stop_err);
		pe->tx_ring = NULL;
		pe->tx_pages = NULL;
		pe->tx_headers = NULL;
	}
	if (rx_dma_safe) {
		wfo_rx_buffers_free(pe);
	} else {
		dev_err(pe->host_dma_dev,
			"wfo radio%u PE0 RX stop failed (%d); retaining RX DMA buffers to avoid live DMA UAF\n",
			pe->slot, rx_stop_err);
		pe->payloads = NULL;
		pe->rx_addresses = NULL;
		pe->rx_descriptors = NULL;
		pe->rpq_descriptors = NULL;
		pe->rpq_buffers = NULL;
	}
	if (pe->pe_forward) {
		if (rx_dma_safe && tx_dma_safe)
			dma_free_coherent(pe->dma_device, WFO_PE_FORWARD_BYTES,
					  pe->pe_forward, pe->pe_forward_dma);
		pe->pe_forward = NULL;
	}
	wfo_uplink_states_free(pe, rx_dma_safe);
	pe->pool_initialized = false;
	pe->tx_producer = 0;
	pe->tx_consumer_cached = 0;
	pe->tx_occupied = 0;
	pe->tx_paused = false;
	WRITE_ONCE(pe->csa_pause_depth, 0);
	WRITE_ONCE(pe->tx_opened, false);
	pe->tx_clean_paused = false;
	pe->tx_queues_stopped = false;
	WRITE_ONCE(pe->tx_credit_wake, false);
	wfo_snapshot_tx_pn(pe);
	wfo_snapshot_tx_seq(pe, tx_stop_err ? 16U : 0U);
	bitmap_copy(preload_save, pe->preload_peers, RTL9617C_WFO_MAX_MACIDS);
	bitmap_zero(swd_save, RTL9617C_WFO_MAX_MACIDS);
	for_each_set_bit(macid, preload_save, RTL9617C_WFO_MAX_MACIDS)
		if (READ_ONCE(pe->peer_short_wd[macid]))
			__set_bit(macid, swd_save);
	bitmap_zero(pe->tx_pending, WFO_PE_TX_ENTRIES);
	bitmap_zero(pe->preload_peers, RTL9617C_WFO_MAX_MACIDS);
	memset(pe->tx_producer_ring, 0, sizeof(pe->tx_producer_ring));
	memset(pe->tx_slots, 0, sizeof(pe->tx_slots));
	memset(pe->peer_is_sta, 0, sizeof(pe->peer_is_sta));
	memset(pe->peer_addr, 0, sizeof(pe->peer_addr));
	memset(pe->peer_bssid, 0, sizeof(pe->peer_bssid));
	wfo_peer_netdev_clear_all(pe);
	memset(pe->peer_wifi_id, 0, sizeof(pe->peer_wifi_id));
	memset(pe->mc_ap_peer, 0, sizeof(pe->mc_ap_peer));
	memset(pe->mc_route_ready, 0, sizeof(pe->mc_route_ready));
	memset(pe->mc_key_ready, 0, sizeof(pe->mc_key_ready));
	memset(pe->peer_has_key, 0, sizeof(pe->peer_has_key));
	memset(pe->peer_key_required, 0, sizeof(pe->peer_key_required));
	memset(pe->peer_keyidx, 0, sizeof(pe->peer_keyidx));
	memset(pe->peer_authorized, 0, sizeof(pe->peer_authorized));
	memset(pe->peer_asleep, 0, sizeof(pe->peer_asleep));
	memset(pe->peer_preload, 0, sizeof(pe->peer_preload));
	memset(pe->peer_short_wd, 0, sizeof(pe->peer_short_wd));
	memset(pe->peer_swd_capable, 0, sizeof(pe->peer_swd_capable));
	memset(pe->peer_a4, 0, sizeof(pe->peer_a4));
	memset(pe->peer_offloaded, 0, sizeof(pe->peer_offloaded));
	memset(pe->peer_key_word, 0, sizeof(pe->peer_key_word));
	memset(pe->peer_ampdu_density, 0, sizeof(pe->peer_ampdu_density));
	memset(pe->peer_ra_rate, 0, sizeof(pe->peer_ra_rate));
	memset(pe->peer_min_hw_rate, 0, sizeof(pe->peer_min_hw_rate));
	memset(pe->peer_tx_ba, 0, sizeof(pe->peer_tx_ba));
	memset(pe->peer_rx_ba0, 0, sizeof(pe->peer_rx_ba0));
	memset(pe->peer_arm_rx_bytes, 0, sizeof(pe->peer_arm_rx_bytes));
	memset(pe->peer_arm_tx_bytes, 0, sizeof(pe->peer_arm_tx_bytes));
	memset(pe->peer_arm_tx_pkts, 0, sizeof(pe->peer_arm_tx_pkts));
	memset(pe->peer_ni_tx_bytes_seen, 0, sizeof(pe->peer_ni_tx_bytes_seen));
	memset(pe->peer_ni_tx_acks_seen, 0, sizeof(pe->peer_ni_tx_acks_seen));
	memset(pe->peer_ni_ac_seen, 0, sizeof(pe->peer_ni_ac_seen));
	memset(pe->peer_pn_base, 0, sizeof(pe->peer_pn_base));
	memset(pe->peer_pn_ni_pkts_seen, 0, sizeof(pe->peer_pn_ni_pkts_seen));
	memset(pe->peer_pn_ni_pkts_accum, 0, sizeof(pe->peer_pn_ni_pkts_accum));
	memset(pe->peer_pn_arm_mpdus, 0, sizeof(pe->peer_pn_arm_mpdus));
	memset(pe->ac_pending, 0, sizeof(pe->ac_pending));
	memset(pe->ac_tx_pkts, 0, sizeof(pe->ac_tx_pkts));
	wfo_bfee_restore_default(pe);
	memset(pe->traffic, 0, sizeof(pe->traffic));
	memset(&pe->traffic_wmm, 0, sizeof(pe->traffic_wmm));
	memset(pe->route_tim, 0, sizeof(pe->route_tim));
	memset(pe->ps_grant_pending, 0, sizeof(pe->ps_grant_pending));
	memset(pe->ps_done_seen, 0, sizeof(pe->ps_done_seen));
	memset(pe->ps_cancel_seen, 0, sizeof(pe->ps_cancel_seen));
	memset(pe->ps_grant_deadline, 0, sizeof(pe->ps_grant_deadline));
	memset(pe->ps_grant_uapsd, 0, sizeof(pe->ps_grant_uapsd));
	memset(pe->ps_grant_tid, 0, sizeof(pe->ps_grant_tid));
	pe->ps_buffered_seen = 0;
	pe->ps_ni_sent_seen = 0;
	pe->traffic_peer = 0;
	pe->preload_rebal_ticks = 0;
	pe->traffic_busy = false;

	/* Always sync TX PN floors back to mac80211 regardless of restore_host
	 * (e.g. SER detach/re-attach) and before host IRQ/TX can resume. */
	wfo_sync_saved_tx_pn(pe);
	wfo_sync_saved_tx_seq(pe);

	if (restore_host) {
		if (rx_dma_safe && tx_dma_safe) {
			pe->host_ops->restore_irq(pe->host_ctx);
			wfo_rx_ingress_restore(pe);
			for_each_set_bit(macid, preload_save, RTL9617C_WFO_MAX_MACIDS) {
				bool had_swd = test_bit(macid, swd_save);

				pe->host_ops->send_h2c_cmac_ext(pe->host_ctx, macid,
								0, had_swd ? 0xf0000000U : 0,
								0, had_swd ? 0x1ffU : 0,
								0, BIT(15) | (had_swd ? BIT(7) : 0),
								0, 0,
								0, had_swd ? BIT(14) : 0);
			}
			if (pe->edca_be_valid)
				wfo_write32(pe, WFO_PE_EDCA_BE_REG, pe->edca_be_saved);
			if (wake_queues)
				pe->host_ops->wake_queues(pe->host_ctx);
		} else {
			dev_err(pe->host_dma_dev,
				"wfo radio%u PE still active (rx=%d tx=%d); skipping host PCIe DMA resume to avoid concurrent ring corruption\n",
				pe->slot, rx_stop_err, tx_stop_err);
		}
	} else {
		wfo_rx_ingress_restore(pe);
	}
	mutex_unlock(&pe->state_lock);
	cancel_work_sync(&pe->a4_sync_work);
}

static bool wfo_try_pause_pe_for_reset(struct wfo_pe *pe, bool is_tx)
{
	struct pe_probe *slot_pe = is_tx ? &pe->tx : &pe->rx;
	u8 *engine_mem;
	u32 cmd, ack;

	if (!slot_pe->memory || !READ_ONCE(slot_pe->attached))
		return false;
	if (is_tx && !READ_ONCE(pe->tx_active))
		return false;
	if (!is_tx && !READ_ONCE(pe->rx_owned))
		return false;

	engine_mem = pe_probe_engine_memory(slot_pe);
	if (engine_mem &&
	    get_unaligned_le32(engine_mem + PE_PROBE_MAILBOX + 36))
		return false;

	if (is_tx) {
		cmd = pe->tx_command + 2;
		pe_tx_mb_write(pe, 12, cmd);
	} else {
		cmd = pe->rx_command + 2;
		pe_rx_mb_write(pe, 12, cmd);
	}
	dma_wmb();

	if (!read_poll_timeout(get_unaligned_le32, ack,
			       ack == cmd ||
			       (engine_mem &&
				get_unaligned_le32(engine_mem +
						   PE_PROBE_MAILBOX + 36)),
			       10, 15000, false,
			       slot_pe->memory + PE_PROBE_MAILBOX + 16)) {
		if (ack == cmd) {
			if (is_tx)
				pe->tx_command = cmd;
			else
				pe->rx_command = cmd;
			return true;
		}
	}
	return false;
}

static void wfo_quiesce_for_reset(void *wfo_ctx)
{
	struct wfo_pe *pe = wfo_ctx;
	unsigned long flags;
	unsigned int macid;
	bool tx_flushed;

	if (!pe)
		return;

	mutex_lock(&pe->state_lock);
	if (!READ_ONCE(pe->attached) && !READ_ONCE(pe->tx_active) &&
	    !READ_ONCE(pe->rx_owned)) {
		wfo_mc_unregister(pe);
		spin_lock_irqsave(&pe->lock, flags);
		WRITE_ONCE(pe->running, false);
		pe->a4_sync_stopped = true;
		spin_unlock_irqrestore(&pe->lock, flags);
		wake_up_all(&pe->wait);
		cancel_delayed_work_sync(&pe->traffic_work);
		tasklet_kill(&pe->tx_tasklet);
		hrtimer_cancel(&pe->tx_batch_timer);
		cancel_work_sync(&pe->tx_batch_dispatch);
		tasklet_kill(&pe->tx_tasklet);
		hrtimer_cancel(&pe->credit_timer);
		atomic_set(&pe->txq_schedule, 0);
		pe->tx_tail_deadline = 0;
		cancel_delayed_work_sync(&pe->work);
		hrtimer_cancel(&pe->uplink_sync_timer);
		cancel_delayed_work_sync(&pe->work);
		cancel_work_sync(&pe->ps_work);
		mutex_unlock(&pe->state_lock);
		cancel_work_sync(&pe->a4_sync_work);
		return;
	}
	wfo_mc_unregister(pe);

	WRITE_ONCE(pe->attached, false);
	atomic_andnot(BIT(pe->slot), &wfo_attached_mask);
	spin_lock_irqsave(&pe->lock, flags);
	WRITE_ONCE(pe->running, false);
	pe->a4_sync_stopped = true;
	spin_unlock_irqrestore(&pe->lock, flags);
	wake_up_all(&pe->wait);

	cancel_delayed_work_sync(&pe->traffic_work);
	tasklet_kill(&pe->tx_tasklet);
	hrtimer_cancel(&pe->tx_batch_timer);
	cancel_work_sync(&pe->tx_batch_dispatch);
	tasklet_kill(&pe->tx_tasklet);
	hrtimer_cancel(&pe->credit_timer);
	atomic_set(&pe->txq_schedule, 0);
	pe->tx_tail_deadline = 0;

	/*
	 * Gracefully pause any healthy PE core before pausing PCIe HAXI DMA or
	 * asserting PE hardware reset so live cores stop touching BAR2/NI/DDR.
	 */
	tx_flushed = wfo_try_pause_pe_for_reset(pe, true);
	wfo_try_pause_pe_for_reset(pe, false);

	wfo_dma_pause(pe);

	if (READ_ONCE(pe->rx.attached))
		pe_probe_stop_timeout(&pe->rx, 15000);
	if (READ_ONCE(pe->tx.attached) &&
	    !pe_probe_stop_timeout(&pe->tx, 15000))
		tx_flushed = true;
	pe->tx_clean_paused = tx_flushed;

	WRITE_ONCE(pe->tx_active, false);
	WRITE_ONCE(pe->rx_owned, false);
	wfo_sync_host_state(pe);
	wake_up_all(&pe->wait);

	wfo_event_release(pe);
	cancel_delayed_work_sync(&pe->work);
	hrtimer_cancel(&pe->uplink_sync_timer);
	cancel_delayed_work_sync(&pe->work);
	cancel_work_sync(&pe->ps_work);

	/* Snapshot CMAC preload/short_wd, TX sequences & TX PN floors for replay/fallback. */
	wfo_snapshot_tx_pn(pe);
	wfo_snapshot_tx_seq(pe, pe->tx_clean_paused ? 0U : 16U);
	wfo_sync_saved_tx_pn(pe);
	wfo_sync_saved_tx_seq(pe);
	bitmap_or(pe->saved_preload_peers, pe->saved_preload_peers,
		  pe->preload_peers, RTL9617C_WFO_MAX_MACIDS);
	for_each_set_bit(macid, pe->preload_peers, RTL9617C_WFO_MAX_MACIDS) {
		if (READ_ONCE(pe->peer_short_wd[macid]))
			__set_bit(macid, pe->saved_swd_peers);
	}

	if (pe->tx.memory) {
		for (macid = 1; macid < RTL9617C_WFO_MAX_MACIDS; macid++) {
			if (pe->peer_authorized[macid] ||
			    get_unaligned_le32(pe->tx.memory + 0x11a00 + macid * 4))
				wfo_route_peer(pe, macid, false);
		}
	}
	wfo_vifs_release(pe);
	mutex_unlock(&pe->state_lock);
	cancel_work_sync(&pe->a4_sync_work);
}

static void wfo_halt_all_cores(void)
{
	pe_probe_force_halt_all();
}

static void wfo_halt_and_reclaim(void *wfo_ctx)
{
	struct wfo_pe *pe = wfo_ctx;

	if (!pe)
		return;

	mutex_lock(&pe->state_lock);
	/*
	 * Release NI and reclaim any in-flight EQ buffers while pe->tx.memory
	 * still holds PE1's owner/SWQ chains (pe_probe_force_detach_slot zeroes
	 * pe->tx.memory). PE0/PE1 are already halted by wfo_halt_all_cores().
	 */
	wfo_ni_release(pe, pe->tx_clean_paused);
	pe_probe_force_detach_slot(&pe->rx);
	pe_probe_force_detach_slot(&pe->tx);
	wfo_tx_slots_release(pe);
	wfo_tx_dma_free(pe);
	wfo_rx_buffers_free(pe);
	if (pe->pe_forward) {
		dma_free_coherent(pe->dma_device, WFO_PE_FORWARD_BYTES,
				  pe->pe_forward, pe->pe_forward_dma);
		pe->pe_forward = NULL;
	}
	wfo_uplink_states_free(pe, true);

	pe->pool_initialized = false;
	pe->tx_producer = 0;
	pe->tx_consumer_cached = 0;
	pe->tx_occupied = 0;
	pe->tx_paused = false;
	WRITE_ONCE(pe->csa_pause_depth, 0);
	WRITE_ONCE(pe->tx_opened, false);
	pe->tx_clean_paused = false;
	pe->tx_queues_stopped = false;
	WRITE_ONCE(pe->tx_credit_wake, false);
	bitmap_zero(pe->tx_pending, WFO_PE_TX_ENTRIES);
	bitmap_zero(pe->preload_peers, RTL9617C_WFO_MAX_MACIDS);
	memset(pe->tx_producer_ring, 0, sizeof(pe->tx_producer_ring));
	memset(pe->tx_slots, 0, sizeof(pe->tx_slots));
	memset(pe->peer_is_sta, 0, sizeof(pe->peer_is_sta));
	memset(pe->peer_qos, 0, sizeof(pe->peer_qos));
	memset(pe->peer_client, 0, sizeof(pe->peer_client));
	memset(pe->peer_a4, 0, sizeof(pe->peer_a4));
	memset(pe->peer_swd_capable, 0, sizeof(pe->peer_swd_capable));
	memset(pe->peer_offloaded, 0, sizeof(pe->peer_offloaded));
	memset(pe->peer_addr, 0, sizeof(pe->peer_addr));
	memset(pe->peer_bssid, 0, sizeof(pe->peer_bssid));
	wfo_peer_netdev_clear_all(pe);
	memset(pe->peer_wifi_id, 0, sizeof(pe->peer_wifi_id));
	memset(pe->mc, 0, sizeof(pe->mc));
	memset(pe->mc_retry, 0, sizeof(pe->mc_retry));
	memset(pe->mc_ap_peer, 0, sizeof(pe->mc_ap_peer));
	memset(pe->mc_route_ready, 0, sizeof(pe->mc_route_ready));
	memset(pe->mc_key_ready, 0, sizeof(pe->mc_key_ready));
	memset(pe->peer_has_key, 0, sizeof(pe->peer_has_key));
	memset(pe->peer_key_required, 0, sizeof(pe->peer_key_required));
	memset(pe->peer_keyidx, 0, sizeof(pe->peer_keyidx));
	memset(pe->peer_authorized, 0, sizeof(pe->peer_authorized));
	memset(pe->peer_asleep, 0, sizeof(pe->peer_asleep));
	memset(pe->peer_preload, 0, sizeof(pe->peer_preload));
	memset(pe->peer_short_wd, 0, sizeof(pe->peer_short_wd));
	memset(pe->peer_rates, 0, sizeof(pe->peer_rates));
	memset(pe->peer_key_word, 0, sizeof(pe->peer_key_word));
	memset(pe->peer_ampdu_density, 0, sizeof(pe->peer_ampdu_density));
	memset(pe->peer_bw, 0, sizeof(pe->peer_bw));
	memset(pe->peer_ra_rate, 0, sizeof(pe->peer_ra_rate));
	memset(pe->peer_min_hw_rate, 0, sizeof(pe->peer_min_hw_rate));
	memset(pe->peer_tx_ba, 0, sizeof(pe->peer_tx_ba));
	memset(pe->peer_rx_ba0, 0, sizeof(pe->peer_rx_ba0));
	memset(pe->peer_arm_rx_bytes, 0, sizeof(pe->peer_arm_rx_bytes));
	memset(pe->peer_arm_tx_bytes, 0, sizeof(pe->peer_arm_tx_bytes));
	memset(pe->peer_arm_tx_pkts, 0, sizeof(pe->peer_arm_tx_pkts));
	memset(pe->peer_ni_tx_bytes_seen, 0, sizeof(pe->peer_ni_tx_bytes_seen));
	memset(pe->peer_ni_tx_acks_seen, 0, sizeof(pe->peer_ni_tx_acks_seen));
	memset(pe->peer_ni_ac_seen, 0, sizeof(pe->peer_ni_ac_seen));
	memset(pe->peer_pn_base, 0, sizeof(pe->peer_pn_base));
	memset(pe->peer_pn_ni_pkts_seen, 0, sizeof(pe->peer_pn_ni_pkts_seen));
	memset(pe->peer_pn_ni_pkts_accum, 0, sizeof(pe->peer_pn_ni_pkts_accum));
	memset(pe->peer_pn_arm_mpdus, 0, sizeof(pe->peer_pn_arm_mpdus));
	memset(pe->ac_pending, 0, sizeof(pe->ac_pending));
	memset(pe->ac_tx_pkts, 0, sizeof(pe->ac_tx_pkts));
	memset(pe->tx_activity_seen, 0, sizeof(pe->tx_activity_seen));
	memset(pe->ba_retry, 0, sizeof(pe->ba_retry));
	wfo_bfee_restore_default(pe);
	memset(pe->traffic, 0, sizeof(pe->traffic));
	memset(&pe->traffic_wmm, 0, sizeof(pe->traffic_wmm));
	memset(pe->route_tim, 0, sizeof(pe->route_tim));
	memset(pe->ps_grant_pending, 0, sizeof(pe->ps_grant_pending));
	memset(pe->ps_done_seen, 0, sizeof(pe->ps_done_seen));
	memset(pe->ps_cancel_seen, 0, sizeof(pe->ps_cancel_seen));
	memset(pe->ps_grant_deadline, 0, sizeof(pe->ps_grant_deadline));
	memset(pe->ps_grant_uapsd, 0, sizeof(pe->ps_grant_uapsd));
	memset(pe->ps_grant_tid, 0, sizeof(pe->ps_grant_tid));
	memset(pe->uplink_trigger_tids, 0, sizeof(pe->uplink_trigger_tids));
	memset(pe->uplink_pending_tids, 0, sizeof(pe->uplink_pending_tids));
	memset(pe->uplink_seen, 0, sizeof(pe->uplink_seen));
	pe->uplink_forwarded_seen = 0;
	pe->uplink_reorder_gen_seen = 0;
	pe->ps_buffered_seen = 0;
	pe->ps_ni_sent_seen = 0;
	pe->traffic_peer = 0;
	pe->preload_rebal_ticks = 0;
	pe->traffic_busy = false;
	/* Intentionally preserve edca_be_saved/valid, rx_ingress_paused, saved_*, a4_db, mib, sta_ctrl. */
	mutex_unlock(&pe->state_lock);
}

static void wfo_restore_host_fallback(void *wfo_ctx)
{
	struct wfo_pe *pe = wfo_ctx;
	unsigned int macid;

	if (!pe)
		return;

	mutex_lock(&pe->state_lock);
	wfo_sync_saved_tx_pn(pe);
	wfo_sync_saved_tx_seq(pe);
	pe->host_ops->restore_irq(pe->host_ctx);
	wfo_rx_ingress_restore(pe);
	for_each_set_bit(macid, pe->saved_preload_peers, RTL9617C_WFO_MAX_MACIDS) {
		bool had_swd = test_bit(macid, pe->saved_swd_peers);

		pe->host_ops->send_h2c_cmac_ext(pe->host_ctx, macid,
						0, had_swd ? 0xf0000000U : 0,
						0, had_swd ? 0x1ffU : 0,
						0, BIT(15) | (had_swd ? BIT(7) : 0),
						0, 0,
						0, had_swd ? BIT(14) : 0);
	}
	bitmap_zero(pe->saved_preload_peers, RTL9617C_WFO_MAX_MACIDS);
	bitmap_zero(pe->saved_swd_peers, RTL9617C_WFO_MAX_MACIDS);
	if (pe->edca_be_valid)
		wfo_write32(pe, WFO_PE_EDCA_BE_REG, pe->edca_be_saved);
	mutex_unlock(&pe->state_lock);
}

static void wfo_debugfs_exit(void *wfo_ctx);

static void *wfo_probe_radio(const struct rtl9617c_wfo_radio_info *info,
			     struct rtl9617c_wfo_hw_caps *hw_caps)
{
	struct wfo_pe *pe;
	bool is_5g;
	int ret;

	if (!rtw89_pe_enable)
		return ERR_PTR(-EOPNOTSUPP);
	if (!info || info->abi_version != RTL9617C_WFO_ABI_VERSION ||
	    !info->host_ops || !info->dev || info->slot >= 2)
		return ERR_PTR(-EINVAL);

	pe = kzalloc(sizeof(*pe), GFP_KERNEL);
	if (!pe)
		return ERR_PTR(-ENOMEM);
	pe->host_dma_dev = info->dev;
	pe->host_ops = info->host_ops;
	pe->host_ctx = info->host_ctx;
	pe->chip = info->chip;
	pe->is_ap_fw = info->is_ap_fw;
	pe->rfe_type = info->rfe_type;
	pe->hw_queues = info->hw_queues;
	pe->slot = info->slot;

	spin_lock_init(&pe->lock);
	spin_lock_init(&pe->txq_timer_lock);
	mutex_init(&pe->state_lock);
	mutex_init(&pe->uplink_lock);
	init_waitqueue_head(&pe->wait);
	INIT_DELAYED_WORK(&pe->work, wfo_pe_work);
	INIT_WORK(&pe->ps_work, wfo_ps_work);
	INIT_WORK(&pe->tx_batch_dispatch, wfo_tx_batch_dispatch);
	INIT_DELAYED_WORK(&pe->traffic_work, wfo_traffic_work);
	INIT_WORK(&pe->a4_sync_work, wfo_a4_sync_work);
	pe->a4_sync_stopped = true;
	tasklet_setup(&pe->tx_tasklet, wfo_tx_queues);
	hrtimer_setup(&pe->credit_timer, wfo_tx_credit_timer,
		      CLOCK_MONOTONIC, HRTIMER_MODE_REL_SOFT);
	hrtimer_setup(&pe->uplink_sync_timer, wfo_uplink_sync_timer,
		      CLOCK_MONOTONIC, HRTIMER_MODE_REL_SOFT);
	hrtimer_setup(&pe->tx_batch_timer, wfo_tx_batch_timer,
		      CLOCK_MONOTONIC, HRTIMER_MODE_REL_PINNED_SOFT);
	pe->tx_batch_us = WFO_PE_HE160_TX_BATCH_US;
	pe->tx_batch_frames = WFO_PE_HE160_TX_BATCH_FRAMES;
	pe->tx_batch_cpu = WFO_PE_HE160_TX_BATCH_CPU;
	wfo_mib_init_defaults(pe);

	pe->tx_mappings = mempool_create_kmalloc_pool(WFO_PE_TX_ENTRIES +
						      num_possible_cpus(),
						      sizeof(struct wfo_pe_tx_mapping));
	if (!pe->tx_mappings) {
		kfree(pe);
		return ERR_PTR(-ENOMEM);
	}

	pe->ni_dev = wfo_ni_device();
	ret = pe_probe_alloc(&pe->tx, pe->slot, 1);
	if (ret)
		goto err;
	pe->dma_device = &pe->tx.device->dev;
	ret = pe_probe_alloc(&pe->rx, pe->slot, 0);
	if (ret)
		goto err;

	/* Program the PE ATU radio-BAR2 window from the actual PCI BAR.
	 * RTL9617C assumed slot0=0xa0400000 / slot1=0xb0400000, but boards
	 * with a second PCIe controller (e.g. RTL9607DM/TYFCA1) place the
	 * 2.4 GHz radio at 0xc0400000.  Using the hard-coded value makes the
	 * PE hang on its first BAR read.  BAR2 is 1 MiB aligned and mapped
	 * into ATU window 2 (slot 0) or 3 (slot 1). */
	if (info->dev && dev_is_pci(info->dev)) {
		struct pci_dev *pdev = to_pci_dev(info->dev);
		u64 bar2 = pci_resource_start(pdev, 2);

		if (bar2 && bar2 <= U32_MAX && IS_ALIGNED(bar2, SZ_1M)) {
			int tx_ret = pe_probe_set_bar(&pe->tx, (u32)bar2);
			int rx_ret = pe_probe_set_bar(&pe->rx, (u32)bar2);

			if (tx_ret || rx_ret) {
				dev_warn(pe->host_dma_dev,
					 "radio%u PE ATU BAR2 0x%08llx program failed (tx=%d rx=%d)\n",
					 pe->slot, bar2, tx_ret, rx_ret);
				ret = tx_ret ? tx_ret : rx_ret;
				goto err;
			}
			dev_info(pe->host_dma_dev,
				 "radio%u PE ATU BAR2 programmed from PCI: 0x%08llx\n",
				 pe->slot, bar2);
		} else {
			dev_warn(pe->host_dma_dev,
				 "radio%u invalid PCI BAR2 0x%08llx, using default ATU map\n",
				 pe->slot, bar2);
		}
	}

	if (hw_caps) {
		is_5g = pe->chip == RTL9617C_WFO_CHIP_8852C;
		hw_caps->rx_inline = true;
		hw_caps->tx_status_no_ampdu_len = true;
		hw_caps->tx_frag_list = true;
		hw_caps->netdev_sg = true;
		hw_caps->netdev_ip_csum = true;
		hw_caps->max_tx_fragments = wfo_is_8852c_mac(pe) ?
					    WFO_PE_TX_MAX_DMA_SEGMENTS + 1 :
					    WFO_PE_TX_WP_ADDRESS_MAX - 1;
		hw_caps->max_rx_agg_subframes = is_5g ? 256 : 0;
		hw_caps->tx_sk_pacing_shift = is_5g ? 5 : 6;
	}

	{
		unsigned long rflags;

		spin_lock_irqsave(&wfo_radios_lock, rflags);
		wfo_radios[pe->slot] = pe;
		spin_unlock_irqrestore(&wfo_radios_lock, rflags);
	}
	dev_info(pe->host_dma_dev,
		 "RTL9617C PE WFO initialized for radio%u (ni=%s)\n",
		 pe->slot, pe->ni_dev ? dev_name(pe->ni_dev) : "none");
	return pe;
err:
	pe_probe_free(&pe->rx);
	pe_probe_free(&pe->tx);
	if (pe->ni_dev)
		put_device(pe->ni_dev);
	mempool_destroy(pe->tx_mappings);
	kfree(pe);
	return ERR_PTR(ret);
}

static void wfo_free_radio(void *wfo_ctx)
{
	struct wfo_pe *pe = wfo_ctx;
	unsigned long rflags;

	if (!pe)
		return;
	spin_lock_irqsave(&wfo_radios_lock, rflags);
	if (pe->slot < 2 && wfo_radios[pe->slot] == pe)
		wfo_radios[pe->slot] = NULL;
	spin_unlock_irqrestore(&wfo_radios_lock, rflags);

	wfo_debugfs_exit(pe);
	if (READ_ONCE(pe->attached)) {
		wfo_cleanup(pe, true, true, true);
	} else {
		unsigned long flags;

		spin_lock_irqsave(&pe->lock, flags);
		pe->a4_sync_stopped = true;
		spin_unlock_irqrestore(&pe->lock, flags);
		wfo_mc_unregister(pe);
		pe_probe_quiesce_for_free(&pe->rx);
		pe_probe_quiesce_for_free(&pe->tx);
		wfo_rx_ingress_restore(pe);
	}
	cancel_work_sync(&pe->a4_sync_work);
	cancel_delayed_work_sync(&pe->traffic_work);
	hrtimer_cancel(&pe->credit_timer);
	hrtimer_cancel(&pe->uplink_sync_timer);
	tasklet_kill(&pe->tx_tasklet);
	hrtimer_cancel(&pe->tx_batch_timer);
	cancel_work_sync(&pe->tx_batch_dispatch);
	tasklet_kill(&pe->tx_tasklet);
	cancel_delayed_work_sync(&pe->work);
	cancel_work_sync(&pe->ps_work);
	wfo_peer_netdev_clear_all(pe);
	pe_probe_free(&pe->rx);
	pe_probe_free(&pe->tx);
	if (pe->ni_dev)
		put_device(pe->ni_dev);
	mempool_destroy(pe->tx_mappings);
	kfree(pe);
}

static int wfo_attach(void *wfo_ctx)
{
	struct wfo_pe *pe = wfo_ctx;
	bool hw_taken = false;
	int ret;

	if (!pe || READ_ONCE(pe->attached))
		return 0;
	if (atomic_read(&wfo_degraded))
		return -ESHUTDOWN;
	if (READ_ONCE(pe->rx.attached) || READ_ONCE(pe->tx.attached)) {
		dev_err(pe->host_dma_dev,
			"wfo radio%u PE slot still attached after prior teardown failure; refusing re-attach\n",
			pe->slot);
		return -EBUSY;
	}

	ret = wfo_tx_dma_alloc(pe);
	if (ret)
		goto err_alloc;
	ret = wfo_rx_buffers_alloc(pe);
	if (ret)
		goto err_alloc;
	pe->pe_forward = dma_alloc_coherent(pe->dma_device,
					    WFO_PE_FORWARD_BYTES,
					    &pe->pe_forward_dma, GFP_KERNEL);
	if (!pe->pe_forward ||
	    !wfo_dma_in_kseg1(pe->pe_forward_dma, WFO_PE_FORWARD_BYTES)) {
		ret = -ENOMEM;
		goto err_alloc;
	}
	memset(pe->pe_forward, 0, WFO_PE_FORWARD_BYTES);
	{
		void *u;
		dma_addr_t u_dma;
		unsigned long flags;

		u = dma_alloc_coherent(pe->dma_device, SZ_128K, &u_dma,
				       GFP_KERNEL);
		if (!u || !wfo_dma_in_kseg1(u_dma, SZ_128K)) {
			if (u)
				dma_free_coherent(pe->dma_device, SZ_128K,
						  u, u_dma);
			ret = -ENOMEM;
			goto err_alloc;
		}
		memset(u, 0, SZ_128K);
		mutex_lock(&pe->uplink_lock);
		spin_lock_irqsave(&pe->lock, flags);
		pe->uplink_states = u;
		pe->uplink_states_dma = u_dma;
		spin_unlock_irqrestore(&pe->lock, flags);
		mutex_unlock(&pe->uplink_lock);
	}

	/*
	 * Pre-boot PE1/PE0 firmware engines and attach NI before quiescing
	 * host IRQ/NAPI and pausing PCIe HAXI DMA so slow firmware loads and
	 * MIPS core resets never extend the Wi-Fi DMA pause window.
	 */
	ret = pe_probe_prepare(&pe->tx);
	if (ret)
		goto err_alloc;
	ret = pe_probe_prepare(&pe->rx);
	if (ret)
		goto err_alloc;
	wfo_ni_prepare(pe);

	pe->host_ops->quiesce_irq_napi(pe->host_ctx);
	pe->scheduler_saved = wfo_read32(pe, R_AX_CTN_DRV_TXEN) & 0x3ffff;
	wfo_dma_pause(pe);

	hw_taken = true;
	ret = wfo_tx_hw_configure(pe);
	if (ret)
		goto err;
	ret = wfo_rx_configure(pe);
	if (ret)
		goto err;

	ret = wfo_tx_context_start(pe);
	if (ret)
		goto err;
	ret = wfo_event_prepare(pe);
	if (ret)
		goto err;
	ret = wfo_rx_context_start(pe);
	if (ret)
		goto err;

	if (wfo_is_8852c_mac(pe)) {
		wfo_write32_mask(pe, R_AX_TXPKTCTL_B0_PRELD_CFG0,
				 B_AX_B0_PRELD_CAM_G1ENTNUM_MASK, 2);
		wfo_write32_mask(pe, R_AX_TXPKTCTL_B0_PRELD_CFG0,
				 B_AX_B0_PRELD_CAM_G0ENTNUM_MASK, 8);
		wfo_bfee_init(pe);
	}
	if (pe->chip == RTL9617C_WFO_CHIP_8852C) {
		wfo_write32_mask(pe, 0xc33c, 0x7f, 0x3e);
		wfo_write32_mask(pe, 0xc340, 0xff000000, 0x6a);
		wfo_write16(pe, R_AX_AGG_LEN_HT_0, 0);
	} else if (pe->chip == RTL9617C_WFO_CHIP_8192XB) {
		/* Preserve rtw89's SIFS_MACTXEN_T1_V1 (0xc33c = 0x41) on 8192XB.
		 * Set 2.4 GHz RTS threshold to 2304 B / 512 us so tiny TCP ACKs
		 * and IoT frames do not trigger RTS/CTS exchanges. */
		wfo_write16(pe, R_AX_AGG_LEN_HT_0, 0x1009);
	} else {
		wfo_write32_mask(pe, 0xc33c, 0x7f, 0x40);
		wfo_write16(pe, R_AX_AGG_LEN_HT_0, 0);
	}
	wfo_write16(pe, 0xc674, 0);
	wfo_write16(pe, 0xc678, 0);
	wfo_write32_mask(pe, 0x9414, 0x00ff0000, 0x20);
	if (pe->is_ap_fw && pe->rfe_type >= 50) {
		wfo_write32_clr(pe, 0xd208, 0x00300000);
		wfo_write32_clr(pe, 0xd21c, 0x00040000);
	}

	wfo_dma_resume(pe);

	if (!pe->edca_be_valid) {
		pe->edca_be_saved = wfo_read32(pe, WFO_PE_EDCA_BE_REG);
		pe->edca_be_valid = true;
	}
	pe->traffic_wmm.sample_ns = ktime_get_ns();

	{
		unsigned long flags;

		spin_lock_irqsave(&pe->lock, flags);
		WRITE_ONCE(pe->running, true);
		pe->a4_sync_stopped = false;
		spin_unlock_irqrestore(&pe->lock, flags);
	}
	WRITE_ONCE(pe->attached, true);
	wfo_sync_host_state(pe);

	pe->host_ops->restore_irq(pe->host_ctx);

	if (pe->host_ops->replay_state)
		pe->host_ops->replay_state(pe->host_ctx);

	if (pe->tx.memory) {
		unsigned int macid, tid;
		bool wrote_seq = false;

		for (macid = 1; macid < RTL9617C_WFO_MAX_MACIDS; macid++) {
			if (!pe->peer_is_sta[macid] &&
			    !pe->peer_authorized[macid])
				continue;
			if (test_bit(macid, pe->saved_seq_mask)) {
				for (tid = 0; tid < RTL9617C_WFO_MAX_TIDS; tid++)
					put_unaligned_le32(pe->saved_tx_seq[macid][tid],
							   pe->tx.memory + 0x10000 +
							   (macid * 8 + tid) * 4);
				wrote_seq = true;
			} else if (pe->host_ops->get_tx_seq) {
				for (tid = 0; tid < RTL9617C_WFO_MAX_TIDS; tid++) {
					u16 seq = 0;

					if (pe->host_ops->get_tx_seq(pe->host_ctx,
								     macid, tid, &seq)) {
						put_unaligned_le32(seq & 0xfffU,
								   pe->tx.memory + 0x10000 +
								   (macid * 8 + tid) * 4);
						wrote_seq = true;
					}
				}
			}
		}
		bitmap_zero(pe->saved_seq_mask, RTL9617C_WFO_MAX_MACIDS);
		if (wrote_seq)
			dma_wmb();
	}
	{
		unsigned int macid;

		for_each_set_bit(macid, pe->saved_preload_peers,
				 RTL9617C_WFO_MAX_MACIDS) {
			if (!test_bit(macid, pe->preload_peers)) {
				bool had_swd = test_bit(macid,
							pe->saved_swd_peers);

				pe->host_ops->send_h2c_cmac_ext(pe->host_ctx,
					macid,
					0, had_swd ? 0xf0000000U : 0,
					0, had_swd ? 0x1ffU : 0,
					0, BIT(15) | (had_swd ? BIT(7) : 0),
					0, 0,
					0, had_swd ? BIT(14) : 0);
			}
		}
		bitmap_zero(pe->saved_preload_peers, RTL9617C_WFO_MAX_MACIDS);
		bitmap_zero(pe->saved_swd_peers, RTL9617C_WFO_MAX_MACIDS);
		bitmap_zero(pe->saved_pn_mask, RTL9617C_WFO_MAX_MACIDS);
	}
	WRITE_ONCE(pe->csa_pause_depth, 0);

	wfo_mib_apply(pe);
	wfo_a4_replay_all(pe);
	wfo_sta_ctrl_reapply(pe);
	pe->a4_last_sweep_jiffies = jiffies;
	atomic_or(BIT(pe->slot), &wfo_attached_mask);
	WRITE_ONCE(wfo_hb_seeded[0], false);
	WRITE_ONCE(wfo_hb_seeded[1], false);
	WRITE_ONCE(wfo_slow_strikes[0], 0);
	WRITE_ONCE(wfo_slow_strikes[1], 0);
	WRITE_ONCE(wfo_stall_strikes[0], 0);
	WRITE_ONCE(wfo_stall_strikes[1], 0);

	wfo_tx_open(pe);
	wfo_rx_open(pe);
	wfo_mc_register(pe);
	wfo_pe_wake(pe);
	schedule_delayed_work(&pe->traffic_work, HZ);

	dev_info(pe->host_dma_dev,
		 "RTL9617C PE WFO attached radio%u (ni=%u cpu=%u eq=%u vp=%u wifi_id=%u)\n",
		 pe->slot, pe->ni_active, pe->ni_info.cpu, pe->ni_info.eq,
		 pe->ni_info.vp, pe->uplink_default_wifi_id);
	return 0;
err:
	dev_err(pe->host_dma_dev, "RTL9617C PE WFO attach failed on radio%u: %d\n",
		pe->slot, ret);
	wfo_cleanup(pe, hw_taken, false, false);
	return ret;
err_alloc:
	dev_err(pe->host_dma_dev,
		"RTL9617C PE WFO DMA alloc failed on radio%u: %d\n",
		pe->slot, ret);
	wfo_tx_dma_free(pe);
	wfo_rx_buffers_free(pe);
	if (pe->pe_forward) {
		dma_free_coherent(pe->dma_device, WFO_PE_FORWARD_BYTES,
				  pe->pe_forward, pe->pe_forward_dma);
		pe->pe_forward = NULL;
	}
	wfo_uplink_states_free(pe, true);
	return ret;
}

static void wfo_detach(void *wfo_ctx, bool restore_host)
{
	struct wfo_pe *pe = wfo_ctx;

	if (!pe || !READ_ONCE(pe->attached))
		return;
	wfo_cleanup(pe, restore_host, restore_host, false);
}

static void wfo_chan_switch_pause(void *wfo_ctx, bool paused)
{
	struct wfo_pe *pe = wfo_ctx;
	unsigned long flags;
	unsigned int macid;

	if (!pe)
		return;

	mutex_lock(&pe->state_lock);
	if (!READ_ONCE(pe->attached) || !READ_ONCE(pe->tx_active)) {
		WRITE_ONCE(pe->csa_pause_depth, 0);
		mutex_unlock(&pe->state_lock);
		return;
	}

	if (paused) {
		unsigned int depth = READ_ONCE(pe->csa_pause_depth);

		WRITE_ONCE(pe->csa_pause_depth, depth + 1U);
		if (depth == 0) {
			spin_lock_irqsave(&pe->lock, flags);
			pe->tx_paused = true;
			spin_unlock_irqrestore(&pe->lock, flags);
			if (wfo_tx_pause(pe))
				dev_warn(pe->host_dma_dev,
					 "wfo radio%u CSA TX pause timed out\n",
					 pe->slot);
			wake_up_all(&pe->wait);
		}
	} else {
		unsigned int depth = READ_ONCE(pe->csa_pause_depth);

		if (!depth) {
			mutex_unlock(&pe->state_lock);
			return;
		}
		depth--;
		WRITE_ONCE(pe->csa_pause_depth, depth);
		if (depth == 0) {
			/* Bump RXQ/RPQ DFS/channel epochs cleanly while PE0/PE1 are
			 * paused so old-channel radar reports are never accepted. */
			if (READ_ONCE(pe->rx_owned) && pe->rx.memory && pe->tx.memory) {
				bool rx_paused = !wfo_rx_pause(pe);

				if (rx_paused) {
					u32 rx_prod = (wfo_read32(pe, R_AX_RXQ_RXBD_IDX_V1) >> 16) &
						      (WFO_PE_RX_ENTRIES - 1);
					u32 rx_slot = pe_rx_mb_read(pe, 81 * 4) &
						      (WFO_PE_RX_ENTRIES - 1);
					u32 rx_epoch = (rx_prod != rx_slot) ?
						       (256U | rx_prod) : 0U;

					pe->dfs_epoch[0] = rx_epoch;
					pe_rx_mb_write(pe, RTL_AX_PE_DFS_EPOCH * 4,
						       rx_epoch);
				}
				{
					u32 rpq_prod = (wfo_read32(pe, R_AX_RPQ_RXBD_IDX_V1) >> 16) &
						       (WFO_PE_RX_ENTRIES - 1);
					u32 rpq_cons = pe_tx_mb_read(pe, 70 * 4) &
						       (WFO_PE_RX_ENTRIES - 1);
					u32 rpq_epoch = (rpq_prod != rpq_cons) ?
							(256U | rpq_prod) : 0U;
					u32 fwd_prod = pe_tx_mb_read(pe, 73 * 4) &
						       (WFO_PE_RX_ENTRIES - 1);
					u32 fwd_cons = pe_tx_mb_read(pe, 74 * 4) &
						       (WFO_PE_RX_ENTRIES - 1);

					pe->dfs_epoch[1] = rpq_epoch;
					pe_tx_mb_write(pe, (RTL_AX_PE_DFS_EPOCH + 1) * 4,
						       rpq_epoch);
					WRITE_ONCE(pe->dfs_epoch[3],
						   (fwd_prod != fwd_cons) ?
						   (256U | fwd_prod) : 0U);
				}
				dma_wmb();
				if (rx_paused)
					wfo_rx_open(pe);
			}
			spin_lock_irqsave(&pe->lock, flags);
			for (macid = 1; macid < RTL9617C_WFO_MAX_MACIDS; macid++) {
				pe->peer_rates[macid] = 0;
				/* Clamp PE1 template BW to safe 20 MHz fallback until
				 * post-CSA wfo_sta_bw_update() / wfo_rate_report(). */
				if (pe->tx.memory && pe->peer_is_sta[macid]) {
					u32 w3 = get_unaligned_le32(pe->tx.memory +
								    0xd000 +
								    macid * 32 + 12);

					put_unaligned_le32(w3 & ~(3U << 16),
							   pe->tx.memory + 0xd000 +
							   macid * 32 + 12);
				}
			}
			dma_wmb();
			spin_unlock_irqrestore(&pe->lock, flags);
			wfo_tx_open(pe);
		}
	}
	mutex_unlock(&pe->state_lock);
}

static void wfo_sta_bw_update(void *wfo_ctx,
			      const struct rtl9617c_wfo_sta_caps *caps)
{
	struct wfo_pe *pe = wfo_ctx;
	unsigned long flags;
	unsigned int macid;
	u32 rate, rate_caps;

	if (!pe || !caps || !READ_ONCE(pe->tx_active))
		return;
	macid = caps->macid;
	if (!macid || macid >= RTL9617C_WFO_MAX_MACIDS)
		return;

	wfo_rate_caps_from_sta(pe, caps, &rate, &rate_caps);

	spin_lock_irqsave(&pe->lock, flags);
	pe->peer_bw[macid] = caps->bw;
	pe->peer_min_hw_rate[macid] = caps->min_hw_rate;
	pe->peer_rates[macid] = rate | BIT(31);
	pe->traffic[macid].bandwidth = caps->bw;
	pe->traffic[macid].nss = caps->rx_nss;
	if (pe->tx.memory) {
		put_unaligned_le32(rate, pe->tx.memory + 0xd000 + macid * 32 + 12);
		put_unaligned_le32(rate_caps, pe->tx.memory + 0xe200 + macid * 4);
		dma_wmb();
	}
	spin_unlock_irqrestore(&pe->lock, flags);
}

static int wfo_status_show(void *wfo_ctx, struct seq_file *m)
{
	struct wfo_pe *pe = wfo_ctx;
	struct wfo_pe_vif_slot *primary_vif = NULL;
	unsigned int i, macid, vif_count = 0;

	if (!pe) {
		seq_printf(m, "pe_enable: %u (inactive)\n", rtw89_pe_enable);
		return 0;
	}
	mutex_lock(&pe->state_lock);
	primary_vif = wfo_vif_select_primary(pe);
	for (i = 0; i < ARRAY_SIZE(pe->vifs); i++) {
		if (pe->vifs[i].valid)
			vif_count++;
	}
	seq_printf(m, "slot: %u attached=%u running=%u tx_active=%u rx_owned=%u\n",
		   pe->slot, READ_ONCE(pe->attached), READ_ONCE(pe->running),
		   READ_ONCE(pe->tx_active), READ_ONCE(pe->rx_owned));
	seq_printf(m, "ni: active=%u cpu=%u eq=%u vp=%u uplink_armed=%u wifi_id=%u route_dev=%s vifs=%u\n",
		   pe->ni_active, pe->ni_info.cpu, pe->ni_info.eq,
		   pe->ni_info.vp, pe->uplink_armed,
		   primary_vif ? primary_vif->wifi_id : pe->uplink_default_wifi_id,
		   (primary_vif && primary_vif->netdev) ? primary_vif->netdev->name : "none",
		   vif_count);
	seq_printf(m, "irqs: event=%llu fault=%llu\n",
		   wfo_event_irqs, wfo_fault_irqs);
	{
		unsigned int core;

		for (core = 0; core < 2; core++) {
			struct pe_probe_core_stats st;

			if (!pe_probe_get_core_stats(core, &st))
				seq_printf(m, "pe%u_util: util_permille=%u busy_ns=%u win_ns=%u uptime_ms=%u hb=%u prid=%08x\n",
					   core, st.util_permille,
					   st.busy_cycles, st.window_cycles,
					   st.uptime_ms, st.heartbeat,
					   st.cp0_prid);
		}
	}
	seq_printf(m, "tx: submitted=%llu completed=%llu occupied=%u full=%llu prod=%u ba_refreshes=%llu stops=%llu wakes=%llu\n",
		   pe->tx_submitted, pe->tx_completed, pe->tx_occupied,
		   pe->tx_full, pe->tx_producer, pe->ba_refreshes,
		   pe->tx_queue_stops, pe->tx_queue_wakes);
	seq_printf(m, "tx_sg: scatter=%llu segs=%llu amsdu=%llu lin=%llu short_wd=%llu batch_us=%u batch_fr=%u\n",
		   pe->tx_scatter_packets, pe->tx_scatter_segments,
		   pe->tx_amsdu_packets, pe->tx_linearized_packets,
		   pe->tx_short_wd_packets, READ_ONCE(pe->tx_batch_us),
		   READ_ONCE(pe->tx_batch_frames));
	seq_printf(m, "tx_rpt: s0=%llu s1=%llu s2=%llu s3=%llu s4=%llu s5=%llu pol=%llu max_occ=%u last_fail=%08x seq=%u\n",
		   pe->tx_status_count[0], pe->tx_status_count[1],
		   pe->tx_status_count[2], pe->tx_status_count[3],
		   pe->tx_status_count[4], pe->tx_status_count[5],
		   pe->tx_polluted, pe->tx_max_occupied,
		   pe->tx_last_fail_report, pe->tx_last_fail_seq);
	seq_printf(m, "rx: captured=%llu delivered=%llu malformed=%llu rdu=%u/%u\n",
		   pe->pe_captured, pe->pe_rx_delivered, pe->pe_rx_malformed,
		   pe->pe_rdu_seen[0], pe->pe_rdu_seen[1]);
	if (pe->tx.memory) {
		u32 rpq_trace;
		unsigned int channel;

		dma_rmb();
		rpq_trace = get_unaligned_le32(pe->tx.memory +
					       RTL_AX_RPQ_FAULT_TRACE);

		seq_printf(m, "pe1_mcast: requested=%u abi=%u registered=%u packets=%u bytes=%u submitted=%u revoked=%u slot=%u\n",
			   mcast_m2u, pe_tx_mb_read(pe, RTL_AX_MC_VERSION * 4),
			   READ_ONCE(pe->mc_registered), pe_tx_mb_read(pe, RTL_AX_MC_PACKETS * 4),
			   pe_tx_mb_read(pe, RTL_AX_MC_BYTES * 4),
			   pe_tx_mb_read(pe, RTL_AX_MC_SUBMITTED * 4),
			   pe_tx_mb_read(pe, RTL_AX_MC_REVOKED * 4), pe->slot);
		seq_printf(m, "pe1_mcast_pool: busy=%u pressure=%u copies=%u\n",
			   hweight32(pe_tx_mb_read(pe, RTL_AX_MC_BUSY * 4)),
			   pe_tx_mb_read(pe, RTL_AX_MC_PRESSURE * 4),
			   pe_tx_mb_read(pe, RTL_AX_MC_COPIES * 4));
		seq_printf(m, "pe1_mcast_pressure: radio_full=%u tid_full=%u pool_full=%u peer_invalid=%u pressure_fallbacks=%u stall_fallbacks=%u\n",
			   pe_tx_mb_read(pe, RTL_AX_MC_RADIO_FULL * 4),
			   pe_tx_mb_read(pe, RTL_AX_MC_TID_FULL * 4),
			   pe_tx_mb_read(pe, RTL_AX_MC_POOL_FULL * 4),
			   pe_tx_mb_read(pe, RTL_AX_MC_PEER_INVALID * 4),
			   READ_ONCE(pe->mc_pressure_fallbacks),
			   READ_ONCE(pe->mc_stall_fallbacks));
		for (channel = 0; channel < RTL_AX_MC_CHANNELS; channel++) {
			__le32 *row = wfo_mc_row(pe, channel);
			u32 token = le32_to_cpu(READ_ONCE(row[RTL_MC_TOKEN]));
			u32 ports, ids, rx, tx, drops;
			__be32 src, dst;

			if (!token)
				continue;
			dma_rmb();
			src = htonl(le32_to_cpu(READ_ONCE(row[RTL_MC_SRC])));
			dst = htonl(le32_to_cpu(READ_ONCE(row[RTL_MC_DST])));
			ports = le32_to_cpu(READ_ONCE(row[RTL_MC_PORTS]));
			ids = le32_to_cpu(READ_ONCE(row[RTL_MC_IDS]));
			rx = le32_to_cpu(READ_ONCE(row[RTL_MC_RX]));
			tx = le32_to_cpu(READ_ONCE(row[RTL_MC_TX]));
			drops = le32_to_cpu(READ_ONCE(row[RTL_MC_DROPS]));
			dma_rmb();
			if (token != le32_to_cpu(READ_ONCE(row[RTL_MC_TOKEN])))
				continue;
			seq_printf(m, "pe1_mcast_channel: channel=%u generation=%u src=%pI4:%u dst=%pI4:%u macids=%u,%u,%u,%u rx=%u tx=%u drops=%u\n",
				   channel, token / RTL_AX_MC_CHANNELS, &src, ports >> 16,
				   &dst, ports & 65535, ids & 255, (ids >> 8) & 255,
				   (ids >> 16) & 255, ids >> 24, rx, tx, drops);
		}

		seq_printf(m, "pe1_tx_mb: magic=%08x cmd=%u ack=%u prod=%u cons=%u ni_en=%u ni_sent=%u ni_rec=%u ni_pend=%u fwd=%u/%u rpq=%u/%u\n",
			   pe_tx_mb_read(pe, 0), pe_tx_mb_read(pe, 12),
			   pe_tx_mb_read(pe, 16), pe_tx_mb_read(pe, 32),
			   pe_tx_mb_read(pe, 36), pe_tx_mb_read(pe, 96),
			   pe_tx_mb_read(pe, 112), pe_tx_mb_read(pe, 116),
			   pe_tx_mb_read(pe, 120), pe_tx_mb_read(pe, 292),
			   pe_tx_mb_read(pe, 296), pe_tx_mb_read(pe, 280),
			   pe_tx_mb_read(pe, 284));
		seq_printf(m, "pe1_ni: mpdu=%u amsdu=%u queued=%u inv_epp=%u ret_epp=%u rpq_fault=%u rpq_trace=%u comp=%u/%u drop=%u wmm_q=%u wmm_drop=%u ni_rep=%u ni_fail=%u\n",
			   pe_tx_mb_read(pe, 224), pe_tx_mb_read(pe, 228),
			   pe_tx_mb_read(pe, 152), pe_tx_mb_read(pe, 160),
			   pe_tx_mb_read(pe, 252), pe_tx_mb_read(pe, 308),
			   rpq_trace, pe_tx_mb_read(pe, 180),
			   pe_tx_mb_read(pe, 184), pe_tx_mb_read(pe, 188),
			   get_unaligned_le32(pe->tx.memory + RTL_AX_TX_WMM_QUOTA),
			   get_unaligned_le32(pe->tx.memory + RTL_AX_TX_WMM_QUOTA + 4),
			   pe_tx_mb_read(pe, 300), pe_tx_mb_read(pe, 304));
		seq_printf(m, "pe1_ps: tim_ev=%u pe_gr=%u grants=%llu done=%llu cancel=%llu timeout=%llu\n",
			   pe_tx_mb_read(pe, 260), pe_tx_mb_read(pe, 156),
			   pe->ps_grants, pe->ps_grant_done,
			   pe->ps_grant_cancel, pe->ps_grant_timeout);
		if (rpq_trace) {
			unsigned int idx, n = min_t(u32, rpq_trace, 4);

			for (idx = 0; idx < n; idx++) {
				u32 seq = rpq_trace - idx;
				u8 *e = pe->tx.memory + RTL_AX_RPQ_FAULT_TRACE + 4 +
					((seq - 1) & (RTL_AX_RPQ_FAULT_SLOTS - 1)) *
					RTL_AX_RPQ_FAULT_WORDS * 4;

				seq_printf(m, "pe1_rpq_err[%u]: reason=%u info=%08x wd=%08x rep=%08x own=%08x det=%08x slot=%u\n",
					   seq, get_unaligned_le32(e + 4),
					   get_unaligned_le32(e + 8),
					   get_unaligned_le32(e + 12),
					   get_unaligned_le32(e + 16),
					   get_unaligned_le32(e + 20),
					   get_unaligned_le32(e + 24),
					   get_unaligned_le32(e + 28));
			}
		}
		seq_printf(m, "pe1_a4: abi=%u frames=%u wid_hits=%u db_hits=%u entries=%u\n",
			   pe_tx_mb_read(pe, RTL_AX_A4_VERSION * 4),
			   pe_tx_mb_read(pe, RTL_AX_TX_A4_FRAMES * 4),
			   pe_tx_mb_read(pe, RTL_AX_TX_A4_WID_HITS * 4),
			   pe_tx_mb_read(pe, RTL_AX_TX_A4_DB_HITS * 4),
			   READ_ONCE(pe->a4_entries));
		{
			struct pe_probe_core_stats st1 = {};

			pe_probe_get_core_stats(1, &st1);
			seq_printf(m, "pe1_fault: cause=%08x epc=%08x badvaddr=%08x\n",
				   st1.exc_cause, st1.exc_epc, st1.exc_badvaddr);
		}
	}
	if (pe->rx.memory) {
		dma_rmb();
		seq_printf(m, "pe0_rx_mb: magic=%08x cmd=%u ack=%u cons=%u tag=%u hw_prod=%u arm=%u/%u cap=%u ul_fwd=%u vp=%08x ul_en=%u\n",
			   pe_rx_mb_read(pe, 0), pe_rx_mb_read(pe, 12),
			   pe_rx_mb_read(pe, 16), pe_rx_mb_read(pe, 324),
			   pe_rx_mb_read(pe, 328),
			   pe_rx_mb_read(pe, RTL_AX_RX_HW_PRODUCER * 4),
			   pe_rx_mb_read(pe, 376), pe_rx_mb_read(pe, 380),
			   pe_rx_mb_read(pe, 344), pe_rx_mb_read(pe, 384),
			   pe_rx_mb_read(pe, 352), pe_rx_mb_read(pe, 372));
		seq_printf(m, "pe0_ul: fail=%u no_ba=%u ooo=%u replay=%u ni_busy=%u amsdu=%u ps=%u\n",
			   pe_rx_mb_read(pe, 107 * 4),
			   pe_rx_mb_read(pe, 108 * 4),
			   pe_rx_mb_read(pe, 109 * 4),
			   pe_rx_mb_read(pe, 110 * 4),
			   pe_rx_mb_read(pe, 111 * 4),
			   pe_rx_mb_read(pe, 113 * 4),
			   pe_rx_mb_read(pe, 121 * 4));
		{
			const struct rtl_ax_rx_reorder_stats *rs =
				(const struct rtl_ax_rx_reorder_stats *)
				(pe->rx.memory + RTL_AX_RX_REORDER_STATS);

			seq_printf(m, "pe0_reorder: held=%u peak=%u park=%u flush=%u timeout=%u bar=%u drop=%u ni_q=%u\n",
				   get_unaligned_le32(&rs->held),
				   get_unaligned_le32(&rs->peak),
				   get_unaligned_le32(&rs->park),
				   get_unaligned_le32(&rs->flush),
				   get_unaligned_le32(&rs->timeout),
				   get_unaligned_le32(&rs->bar),
				   get_unaligned_le32(&rs->drop),
				   get_unaligned_le32(&rs->ni_pending));
		}
		seq_printf(m, "pe0_a4: abi=%u frames=%u miss=%u entries=%u\n",
			   pe_rx_mb_read(pe, RTL_AX_A4_VERSION * 4),
			   pe_rx_mb_read(pe, RTL_AX_RX_A4_FRAMES * 4),
			   pe_rx_mb_read(pe, RTL_AX_RX_A4_MISS * 4),
			   READ_ONCE(pe->a4_entries));
		{
			struct pe_probe_core_stats st0 = {};

			pe_probe_get_core_stats(0, &st0);
			seq_printf(m, "pe0_fault: cause=%08x epc=%08x badvaddr=%08x\n",
				   st0.exc_cause, st0.exc_epc, st0.exc_badvaddr);
		}
	}
	seq_printf(m, "watchdog: state=%s recoveries=%u hangs=%u faults=%u attempts=%u/%u last_reason=%s last_ms=%u failures=%u\n",
		   wfo_wdt_state_str(),
		   atomic_read(&wfo_total_recoveries),
		   atomic_read(&wfo_total_hangs),
		   atomic_read(&wfo_total_faults),
		   atomic_read(&wfo_recover_attempts),
		   READ_ONCE(max_recoveries),
		   wfo_last_reason,
		   atomic_read(&wfo_last_recover_ms),
		   atomic_read(&wfo_total_failures));
	if (READ_ONCE(pe->attached)) {
		seq_printf(m, "hw_idx: rxq=%08x rpq=%08x cfg1=%08x exp=%08x rx_desa=%08x rpq_desa=%08x edca_be=%08x preld=%08x d208=%08x bfee=%08x/%08x\n",
			   wfo_read32(pe, R_AX_RXQ_RXBD_IDX_V1),
			   wfo_read32(pe, R_AX_RPQ_RXBD_IDX_V1),
			   wfo_read32(pe, R_AX_HAXI_INIT_CFG1),
			   wfo_read32(pe, R_AX_HAXI_EXP_CTRL),
			   wfo_read32(pe, R_AX_RXQ_RXBD_DESA_L_V1),
			   wfo_read32(pe, R_AX_RPQ_RXBD_DESA_L_V1),
			   wfo_read32(pe, WFO_PE_EDCA_BE_REG),
			   wfo_read32(pe, R_AX_TXPKTCTL_B0_PRELD_CFG0),
			   wfo_read32(pe, 0xd208),
			   wfo_read32(pe, 0xcd88),
			   wfo_read32(pe, 0xcd94));
		for (i = 0; i < ARRAY_SIZE(pe->vifs); i++) {
			if (!pe->vifs[i].valid)
				continue;
			seq_printf(m, "vif[%u]: %s type=%u mac_id=%u bssid=%pM wifi_id=%u\n",
				   i,
				   pe->vifs[i].netdev ? pe->vifs[i].netdev->name : "none",
				   pe->vifs[i].iftype, pe->vifs[i].mac_id,
				   pe->vifs[i].addr, pe->vifs[i].wifi_id);
		}
		for (macid = 1; macid < RTL9617C_WFO_MAX_MACIDS; macid++) {
			char dev_name[IFNAMSIZ];
			unsigned long flags;
			u8 *p;

			if (!pe->peer_authorized[macid] || !pe->tx.memory)
				continue;
			spin_lock_irqsave(&pe->lock, flags);
			strscpy(dev_name,
				pe->peer_netdev[macid] ?
				pe->peer_netdev[macid]->name : "none",
				sizeof(dev_name));
			spin_unlock_irqrestore(&pe->lock, flags);
			p = pe->tx.memory + 0xd000 + macid * 32;
			seq_printf(m, "peer[%u]: %pM vif=%s wid=%u ni=%u ul=%08x rate=%08x ra=%03x bw=%u asleep=%u q=%u tim=%02x ba0=%u preload=%u swd=%u caps=%08x w3=%08x w4=%08x w5=%08x amsdu=%08x tx_mbps=%u rx_mbps=%u a4=%u\n",
				   macid, pe->tx.memory + 0xe400 + macid * 8,
				   dev_name,
				   pe->peer_wifi_id[macid],
				   get_unaligned_le32(pe->tx.memory + 0x11a00 + macid * 4),
				   pe->uplink_states ?
				   get_unaligned_le32(pe->uplink_states + 0x10000 + macid * 4) : 0,
				   pe->peer_rates[macid], pe->peer_ra_rate[macid],
				   pe->peer_bw[macid], pe->peer_asleep[macid],
				   get_unaligned_le32(pe->tx.memory + 0x11800 + macid * 4),
				   READ_ONCE(pe->route_tim[macid]) & 0xff,
				   get_unaligned_le32(pe->tx.memory + 0x12000 + macid * 8 * 4),
				   pe->peer_preload[macid],
				   READ_ONCE(pe->peer_short_wd[macid]),
				   get_unaligned_le32(pe->tx.memory + 0xe200 + macid * 4),
				   get_unaligned_le32(p + 12),
				   get_unaligned_le32(p + 16),
				   get_unaligned_le32(p + 20),
				   get_unaligned_le32(pe->tx.memory + RTL_AX_TX_PEER_AMSDU + macid * 4),
				   pe->traffic[macid].tx_kbits >> 10,
				   pe->traffic[macid].rx_kbits >> 10,
				   READ_ONCE(pe->peer_a4[macid]) ? 1U : 0U);
		}
	}
	mutex_unlock(&pe->state_lock);
	return 0;
}

/* =========================================================================
 * G7: Per-Radio Debugfs (/sys/kernel/debug/ieee80211/phyX/wfo/)
 * ========================================================================= */

static int wfo_dbg_copy_from_user(const char __user *ubuf, size_t count,
				  char *kbuf, size_t klen)
{
	if (!count || count >= klen)
		return -EINVAL;
	if (copy_from_user(kbuf, ubuf, count))
		return -EFAULT;
	kbuf[count] = '\0';
	return 0;
}

/* 1. amsdu */
static int wfo_dbg_amsdu_show(struct seq_file *m, void *v)
{
	struct wfo_pe *pe = m->private;

	mutex_lock(&pe->state_lock);
	seq_printf(m, "enable=%u\n", pe->mib.amsdu_enable ? 1U : 0U);
	seq_printf(m, "timeout_us=%u\n",
		   pe->mib.amsdu_timeout_us ?: 1000U);
	seq_printf(m, "short_timeout_us=%u\n",
		   pe->mib.amsdu_short_timeout_us ?: 500U);
	seq_printf(m, "max_bytes=%u\n", pe->mib.amsdu_max_bytes);
	seq_printf(m, "max_subframes=%u\n", pe->mib.amsdu_max_subframes);
	mutex_unlock(&pe->state_lock);
	return 0;
}

static int wfo_dbg_amsdu_open(struct inode *inode, struct file *file)
{
	return single_open(file, wfo_dbg_amsdu_show, inode->i_private);
}

static ssize_t wfo_dbg_amsdu_write(struct file *file, const char __user *ubuf,
				   size_t count, loff_t *ppos)
{
	struct wfo_pe *pe = ((struct seq_file *)file->private_data)->private;
	char buf[160], *p, *tok;
	bool changed = false;
	int ret;

	ret = wfo_dbg_copy_from_user(ubuf, count, buf, sizeof(buf));
	if (ret)
		return ret;

	mutex_lock(&pe->state_lock);
	p = strim(buf);
	while ((tok = strsep(&p, " \t\n\r")) != NULL) {
		char *eq;
		u32 val;

		if (!*tok)
			continue;
		eq = strchr(tok, '=');
		if (!eq) {
			ret = -EINVAL;
			goto unlock;
		}
		*eq++ = '\0';
		if (kstrtou32(eq, 0, &val)) {
			ret = -EINVAL;
			goto unlock;
		}
		if (!strcmp(tok, "enable")) {
			if (val > 1) {
				ret = -EINVAL;
				goto unlock;
			}
			WRITE_ONCE(pe->mib.amsdu_enable, !!val);
			changed = true;
		} else if (!strcmp(tok, "timeout_us")) {
			if (val > 50000U) {
				ret = -EINVAL;
				goto unlock;
			}
			pe->mib.amsdu_timeout_us = val;
			changed = true;
		} else if (!strcmp(tok, "short_timeout_us")) {
			if (val > 50000U) {
				ret = -EINVAL;
				goto unlock;
			}
			pe->mib.amsdu_short_timeout_us = val;
			changed = true;
		} else if (!strcmp(tok, "max_bytes")) {
			if (val > 11454U) {
				ret = -EINVAL;
				goto unlock;
			}
			WRITE_ONCE(pe->mib.amsdu_max_bytes, (u16)val);
			changed = true;
		} else if (!strcmp(tok, "max_subframes")) {
			if (val < 1 || val > RTL_AX_AMSDU_MAX_SUBFRAMES) {
				ret = -EINVAL;
				goto unlock;
			}
			WRITE_ONCE(pe->mib.amsdu_max_subframes, (u8)val);
			changed = true;
		} else {
			ret = -EINVAL;
			goto unlock;
		}
	}
	if (!changed) {
		ret = -EINVAL;
		goto unlock;
	}
	wfo_mib_apply(pe);
	ret = 0;
unlock:
	mutex_unlock(&pe->state_lock);
	return ret ? ret : (ssize_t)count;
}

static const struct file_operations wfo_dbg_amsdu_fops = {
	.owner = THIS_MODULE,
	.open = wfo_dbg_amsdu_open,
	.read = seq_read,
	.write = wfo_dbg_amsdu_write,
	.llseek = seq_lseek,
	.release = single_release,
};

/* 2. tx_queue */
static int wfo_dbg_tx_queue_show(struct seq_file *m, void *v)
{
	struct wfo_pe *pe = m->private;
	u32 def_total = pe->slot ? 384U : 2048U;
	u32 eff_total = pe->mib.swq_total_limit ?: def_total;
	u32 def_tid = pe->slot ? 128U : (eff_total >> 1);
	u32 def_ps_peer = pe->slot ? 128U : 1024U;

	mutex_lock(&pe->state_lock);
	seq_printf(m, "swq_total_limit=%u\n", eff_total);
	seq_printf(m, "swq_tid_limit=%u\n",
		   pe->mib.swq_tid_limit ?: def_tid);
	seq_printf(m, "swq_wmm_tid_thresh=%u\n",
		   pe->mib.swq_wmm_tid_thresh ?: (eff_total >> 3));
	seq_printf(m, "ps_peer_limit=%u\n",
		   pe->mib.ps_peer_limit ?: def_ps_peer);
	seq_printf(m, "stage_us=%u\n", pe->mib.tx_stage_us ?: 120U);
	seq_printf(m, "stage_frames=%u\n", pe->mib.tx_stage_frames ?: 8U);
	seq_printf(m, "batch_us=%u\n", pe->mib.batch_us);
	seq_printf(m, "batch_frames=%u\n", pe->mib.batch_frames);
	seq_printf(m, "tail_bytes=%u\n", pe->mib.tail_bytes);
	seq_printf(m, "tx_stop=%u\n", pe->mib.tx_stop);
	seq_printf(m, "tx_wake=%u\n", pe->mib.tx_wake);
	seq_printf(m, "txreq_stop=%u\n", pe->mib.txreq_stop);
	seq_printf(m, "wmm_quota=%u\n", pe->mib.wmm_quota);
	seq_printf(m, "ps_timeout_sec=%u\n", pe->mib.ps_timeout_sec);
	mutex_unlock(&pe->state_lock);
	return 0;
}

static int wfo_dbg_tx_queue_open(struct inode *inode, struct file *file)
{
	return single_open(file, wfo_dbg_tx_queue_show, inode->i_private);
}

static ssize_t wfo_dbg_tx_queue_write(struct file *file,
				      const char __user *ubuf,
				      size_t count, loff_t *ppos)
{
	struct wfo_pe *pe = ((struct seq_file *)file->private_data)->private;
	char buf[256], *p, *tok;
	bool changed = false;
	u32 new_stop, new_wake;
	int ret;

	ret = wfo_dbg_copy_from_user(ubuf, count, buf, sizeof(buf));
	if (ret)
		return ret;

	mutex_lock(&pe->state_lock);
	new_stop = pe->mib.tx_stop;
	new_wake = pe->mib.tx_wake;
	p = strim(buf);
	while ((tok = strsep(&p, " \t\n\r")) != NULL) {
		char *eq;
		u32 val;

		if (!*tok)
			continue;
		eq = strchr(tok, '=');
		if (!eq) {
			ret = -EINVAL;
			goto unlock;
		}
		*eq++ = '\0';
		if (kstrtou32(eq, 0, &val)) {
			ret = -EINVAL;
			goto unlock;
		}
		if (!strcmp(tok, "swq_total_limit")) {
			if (val > 2048U) {
				ret = -EINVAL;
				goto unlock;
			}
			pe->mib.swq_total_limit = val;
		} else if (!strcmp(tok, "swq_tid_limit")) {
			if (val > 2048U) {
				ret = -EINVAL;
				goto unlock;
			}
			pe->mib.swq_tid_limit = val;
		} else if (!strcmp(tok, "swq_wmm_tid_thresh")) {
			if (val > 2048U) {
				ret = -EINVAL;
				goto unlock;
			}
			pe->mib.swq_wmm_tid_thresh = val;
		} else if (!strcmp(tok, "stage_us")) {
			if (val > 10000U) {
				ret = -EINVAL;
				goto unlock;
			}
			pe->mib.tx_stage_us = val;
		} else if (!strcmp(tok, "stage_frames")) {
			if (val > 15U) {
				ret = -EINVAL;
				goto unlock;
			}
			pe->mib.tx_stage_frames = val;
		} else if (!strcmp(tok, "batch_us")) {
			if (val > 50000U) {
				ret = -EINVAL;
				goto unlock;
			}
			WRITE_ONCE(pe->mib.batch_us, val);
			if (val)
				WRITE_ONCE(pe->tx_batch_us, val);
		} else if (!strcmp(tok, "batch_frames")) {
			if (val > 64U) {
				ret = -EINVAL;
				goto unlock;
			}
			WRITE_ONCE(pe->mib.batch_frames, val);
			if (val)
				WRITE_ONCE(pe->tx_batch_frames, val);
		} else if (!strcmp(tok, "tail_bytes")) {
			if (val > 65535U) {
				ret = -EINVAL;
				goto unlock;
			}
			WRITE_ONCE(pe->mib.tail_bytes, val);
		} else if (!strcmp(tok, "tx_stop")) {
			if (val < 64U || val >= WFO_PE_TX_ENTRIES) {
				ret = -EINVAL;
				goto unlock;
			}
			new_stop = val;
		} else if (!strcmp(tok, "tx_wake")) {
			if (val < 32U || val >= WFO_PE_TX_ENTRIES - 1) {
				ret = -EINVAL;
				goto unlock;
			}
			new_wake = val;
		} else if (!strcmp(tok, "txreq_stop")) {
			if (val < 32U || val >= WFO_PE_TX_REQ_ENTRIES) {
				ret = -EINVAL;
				goto unlock;
			}
			WRITE_ONCE(pe->mib.txreq_stop, val);
		} else if (!strcmp(tok, "wmm_quota")) {
			if (val > 2048U) {
				ret = -EINVAL;
				goto unlock;
			}
			WRITE_ONCE(pe->mib.wmm_quota, val);
		} else if (!strcmp(tok, "ps_peer_limit")) {
			if (val > 1536U) {
				ret = -EINVAL;
				goto unlock;
			}
			pe->mib.ps_peer_limit = val;
		} else if (!strcmp(tok, "ps_timeout_sec")) {
			if (val < 1U || val > 600U) {
				ret = -EINVAL;
				goto unlock;
			}
			pe->mib.ps_timeout_sec = val;
		} else {
			ret = -EINVAL;
			goto unlock;
		}
		changed = true;
	}
	if (!changed || new_wake >= new_stop) {
		ret = -EINVAL;
		goto unlock;
	}
	WRITE_ONCE(pe->mib.tx_stop, new_stop);
	WRITE_ONCE(pe->mib.tx_wake, new_wake);
	wfo_mib_apply(pe);
	ret = 0;
unlock:
	mutex_unlock(&pe->state_lock);
	return ret ? ret : (ssize_t)count;
}

static const struct file_operations wfo_dbg_tx_queue_fops = {
	.owner = THIS_MODULE,
	.open = wfo_dbg_tx_queue_open,
	.read = seq_read,
	.write = wfo_dbg_tx_queue_write,
	.llseek = seq_lseek,
	.release = single_release,
};

/* 3. tid_map */
static int wfo_dbg_tid_map_show(struct seq_file *m, void *v)
{
	struct wfo_pe *pe = m->private;
	u32 map, force;
	unsigned int up;

	mutex_lock(&pe->state_lock);
	map = pe->mib.tid_map ?: RTL_AX_PE_TID_MAP_DEFAULT;
	force = pe->mib.force_tid;
	for (up = 0; up < 8; up++)
		seq_printf(m, "%s%u", up ? " " : "", (map >> (up * 4)) & 7U);
	if (force & RTL_AX_PE_FORCE_TID_EN)
		seq_printf(m, " force_tid=%u\n",
			   force & RTL_AX_PE_FORCE_TID_MASK);
	else
		seq_puts(m, " force_tid=off\n");
	mutex_unlock(&pe->state_lock);
	return 0;
}

static int wfo_dbg_tid_map_open(struct inode *inode, struct file *file)
{
	return single_open(file, wfo_dbg_tid_map_show, inode->i_private);
}

static ssize_t wfo_dbg_tid_map_write(struct file *file, const char __user *ubuf,
				     size_t count, loff_t *ppos)
{
	struct wfo_pe *pe = ((struct seq_file *)file->private_data)->private;
	char buf[128], *p, *tok;
	u32 new_map = 0, new_force;
	unsigned int map_cnt = 0;
	bool force_set = false, reset_all = false;
	int ret;

	ret = wfo_dbg_copy_from_user(ubuf, count, buf, sizeof(buf));
	if (ret)
		return ret;

	mutex_lock(&pe->state_lock);
	new_force = pe->mib.force_tid;
	p = strim(buf);
	while ((tok = strsep(&p, " \t\n\r")) != NULL) {
		u32 val;

		if (!*tok)
			continue;
		if (!strcmp(tok, "default") || !strcmp(tok, "reset")) {
			reset_all = true;
			continue;
		}
		if (!strncmp(tok, "force_tid=", 10)) {
			const char *arg = tok + 10;

			if (!strcmp(arg, "off") || !strcmp(arg, "none")) {
				new_force = 0;
			} else if (!kstrtou32(arg, 0, &val) && val <= 7U) {
				new_force = RTL_AX_PE_FORCE_TID_EN | val;
			} else {
				ret = -EINVAL;
				goto unlock;
			}
			force_set = true;
			continue;
		}
		if (map_cnt < 8 && !kstrtou32(tok, 0, &val) && val <= 7U) {
			new_map |= (val & 7U) << (map_cnt * 4);
			map_cnt++;
			continue;
		}
		ret = -EINVAL;
		goto unlock;
	}

	if (map_cnt && map_cnt != 8) {
		ret = -EINVAL;
		goto unlock;
	}
	if (!reset_all && !force_set && map_cnt != 8) {
		ret = -EINVAL;
		goto unlock;
	}
	if (reset_all) {
		pe->mib.tid_map = 0;
		pe->mib.force_tid = 0;
	}
	if (map_cnt == 8)
		pe->mib.tid_map = new_map;
	if (force_set)
		pe->mib.force_tid = new_force;
	wfo_mib_apply(pe);
	ret = 0;
unlock:
	mutex_unlock(&pe->state_lock);
	return ret ? ret : (ssize_t)count;
}

static const struct file_operations wfo_dbg_tid_map_fops = {
	.owner = THIS_MODULE,
	.open = wfo_dbg_tid_map_open,
	.read = seq_read,
	.write = wfo_dbg_tid_map_write,
	.llseek = seq_lseek,
	.release = single_release,
};

/* 4. tcp_ack_opt */
static int wfo_dbg_tcp_ack_opt_show(struct seq_file *m, void *v)
{
	struct wfo_pe *pe = m->private;
	u32 opt, hits = 0;

	mutex_lock(&pe->state_lock);
	opt = pe->mib.tcp_ack_opt;
	if (pe->tx.memory) {
		const struct rtl_ax_pe_prof *prof =
			(const struct rtl_ax_pe_prof *)(pe->tx.memory +
							RTL_AX_PE_PROF);

		dma_rmb();
		hits = get_unaligned_le32(&prof->pe1.tcp_ack_fast_hits);
	}
	seq_printf(m, "mode=%u bypass=%u boost=%u ipv6=%u tid=%u hits=%u\n",
		   opt & 7U,
		   !!(opt & RTL_AX_PE_TCP_ACK_BYPASS),
		   !!(opt & RTL_AX_PE_TCP_ACK_TID_BOOST),
		   !!(opt & RTL_AX_PE_TCP_ACK_IPV6),
		   (opt >> RTL_AX_PE_TCP_ACK_TID_SHIFT) & RTL_AX_PE_TCP_ACK_TID_MASK,
		   hits);
	mutex_unlock(&pe->state_lock);
	return 0;
}

static int wfo_dbg_tcp_ack_opt_open(struct inode *inode, struct file *file)
{
	return single_open(file, wfo_dbg_tcp_ack_opt_show, inode->i_private);
}

static ssize_t wfo_dbg_tcp_ack_opt_write(struct file *file,
					 const char __user *ubuf,
					 size_t count, loff_t *ppos)
{
	struct wfo_pe *pe = ((struct seq_file *)file->private_data)->private;
	char buf[128], *p, *tok;
	u32 opt;
	bool changed = false;
	int ret;

	ret = wfo_dbg_copy_from_user(ubuf, count, buf, sizeof(buf));
	if (ret)
		return ret;

	mutex_lock(&pe->state_lock);
	opt = pe->mib.tcp_ack_opt;
	p = strim(buf);
	while ((tok = strsep(&p, " \t\n\r")) != NULL) {
		char *eq;
		u32 val;

		if (!*tok)
			continue;
		eq = strchr(tok, '=');
		if (!eq) {
			if (!kstrtou32(tok, 0, &val) && val <= 7U) {
				opt = (opt & ~7U) | val;
				changed = true;
				continue;
			}
			ret = -EINVAL;
			goto unlock;
		}
		*eq++ = '\0';
		if (kstrtou32(eq, 0, &val)) {
			ret = -EINVAL;
			goto unlock;
		}
		if (!strcmp(tok, "mode")) {
			if (val > 7U) {
				ret = -EINVAL;
				goto unlock;
			}
			opt = (opt & ~7U) | val;
		} else if (!strcmp(tok, "bypass")) {
			if (val > 1U) {
				ret = -EINVAL;
				goto unlock;
			}
			opt = val ? (opt | RTL_AX_PE_TCP_ACK_BYPASS) :
				    (opt & ~RTL_AX_PE_TCP_ACK_BYPASS);
		} else if (!strcmp(tok, "boost")) {
			if (val > 1U) {
				ret = -EINVAL;
				goto unlock;
			}
			opt = val ? (opt | RTL_AX_PE_TCP_ACK_TID_BOOST) :
				    (opt & ~RTL_AX_PE_TCP_ACK_TID_BOOST);
		} else if (!strcmp(tok, "ipv6")) {
			if (val > 1U) {
				ret = -EINVAL;
				goto unlock;
			}
			opt = val ? (opt | RTL_AX_PE_TCP_ACK_IPV6) :
				    (opt & ~RTL_AX_PE_TCP_ACK_IPV6);
		} else if (!strcmp(tok, "tid")) {
			if (val > 7U) {
				ret = -EINVAL;
				goto unlock;
			}
			opt = (opt & ~(RTL_AX_PE_TCP_ACK_TID_MASK <<
				       RTL_AX_PE_TCP_ACK_TID_SHIFT)) |
			      (val << RTL_AX_PE_TCP_ACK_TID_SHIFT);
		} else {
			ret = -EINVAL;
			goto unlock;
		}
		changed = true;
	}
	if (!changed) {
		ret = -EINVAL;
		goto unlock;
	}
	pe->mib.tcp_ack_opt = opt;
	wfo_mib_apply(pe);
	ret = 0;
unlock:
	mutex_unlock(&pe->state_lock);
	return ret ? ret : (ssize_t)count;
}

static const struct file_operations wfo_dbg_tcp_ack_opt_fops = {
	.owner = THIS_MODULE,
	.open = wfo_dbg_tcp_ack_opt_open,
	.read = seq_read,
	.write = wfo_dbg_tcp_ack_opt_write,
	.llseek = seq_lseek,
	.release = single_release,
};

/* 5. rx_reorder */
static int wfo_dbg_rx_reorder_show(struct seq_file *m, void *v)
{
	struct wfo_pe *pe = m->private;
	u32 def_to = pe->slot ? 60000U : 16000U;

	mutex_lock(&pe->state_lock);
	seq_printf(m, "timeout_us=%u\n",
		   pe->mib.rx_reorder_timeout_us ?: def_to);
	seq_printf(m, "search_limit=%u\n",
		   pe->mib.rx_reorder_search_limit ?: 16U);
	seq_printf(m, "physts_interval_us=%u\n",
		   pe->mib.rx_physts_interval_us ?: RTL_AX_RX_PHYSTS_INTERVAL_US);
	seq_printf(m, "epp_gate=%u\n",
		   pe->mib.rx_epp_gate ?: RTL_QM_EPP_GATE);
	seq_printf(m, "rx_reorder_ring=%u\n",
		   pe->mib.rx_reorder_ring ? 1U : 0U);
	seq_printf(m, "uplink_enable=%u\n",
		   pe->mib.uplink_enable ? 1U : 0U);
	mutex_unlock(&pe->state_lock);
	return 0;
}

static int wfo_dbg_rx_reorder_open(struct inode *inode, struct file *file)
{
	return single_open(file, wfo_dbg_rx_reorder_show, inode->i_private);
}

static ssize_t wfo_dbg_rx_reorder_write(struct file *file,
					const char __user *ubuf,
					size_t count, loff_t *ppos)
{
	struct wfo_pe *pe = ((struct seq_file *)file->private_data)->private;
	char buf[192], *p, *tok;
	bool changed = false;
	int ret;

	ret = wfo_dbg_copy_from_user(ubuf, count, buf, sizeof(buf));
	if (ret)
		return ret;

	mutex_lock(&pe->state_lock);
	p = strim(buf);
	while ((tok = strsep(&p, " \t\n\r")) != NULL) {
		char *eq;
		u32 val;

		if (!*tok)
			continue;
		eq = strchr(tok, '=');
		if (!eq) {
			ret = -EINVAL;
			goto unlock;
		}
		*eq++ = '\0';
		if (kstrtou32(eq, 0, &val)) {
			ret = -EINVAL;
			goto unlock;
		}
		if (!strcmp(tok, "timeout_us")) {
			if (val > 100000U) {
				ret = -EINVAL;
				goto unlock;
			}
			pe->mib.rx_reorder_timeout_us = val;
		} else if (!strcmp(tok, "search_limit")) {
			if (val > 255U) {
				ret = -EINVAL;
				goto unlock;
			}
			pe->mib.rx_reorder_search_limit = val;
		} else if (!strcmp(tok, "physts_interval_us")) {
			if (val > 1000000U) {
				ret = -EINVAL;
				goto unlock;
			}
			pe->mib.rx_physts_interval_us = val;
		} else if (!strcmp(tok, "epp_gate")) {
			if (val != 0 &&
			    (val < 64U || val > max_t(u32, RTL_QM_EPP_ENTRIES, 640U))) {
				ret = -EINVAL;
				goto unlock;
			}
			pe->mib.rx_epp_gate = val;
		} else if (!strcmp(tok, "rx_reorder_ring") ||
			   !strcmp(tok, "reorder_ring")) {
			if (val > 1U) {
				ret = -EINVAL;
				goto unlock;
			}
			pe->mib.rx_reorder_ring = val;
		} else if (!strcmp(tok, "uplink_enable")) {
			if (val > 1U) {
				ret = -EINVAL;
				goto unlock;
			}
			WRITE_ONCE(pe->mib.uplink_enable, !!val);
		} else {
			ret = -EINVAL;
			goto unlock;
		}
		changed = true;
	}
	if (!changed) {
		ret = -EINVAL;
		goto unlock;
	}
	wfo_mib_apply(pe);
	ret = 0;
unlock:
	mutex_unlock(&pe->state_lock);
	return ret ? ret : (ssize_t)count;
}

static const struct file_operations wfo_dbg_rx_reorder_fops = {
	.owner = THIS_MODULE,
	.open = wfo_dbg_rx_reorder_open,
	.read = seq_read,
	.write = wfo_dbg_rx_reorder_write,
	.llseek = seq_lseek,
	.release = single_release,
};

/* 6. sta_ctrl */
static const char *wfo_offload_mode_str(u8 m)
{
	switch (m) {
	case WFO_STA_OFFLOAD_OFF:
		return "0";
	case WFO_STA_OFFLOAD_DL:
		return "dl";
	case WFO_STA_OFFLOAD_UL:
		return "ul";
	default:
		return "1";
	}
}

static const char *wfo_qmode_str(u8 m)
{
	switch (m) {
	case WFO_STA_QMODE_BATCH:
		return "batch";
	case WFO_STA_QMODE_NOBATCH:
		return "nobatch";
	default:
		return "auto";
	}
}

static int wfo_dbg_sta_ctrl_show(struct seq_file *m, void *v)
{
	struct wfo_pe *pe = m->private;
	unsigned int macid;

	mutex_lock(&pe->state_lock);
	seq_printf(m, "global: preload_max=%u short_wd_en=%u\n",
		   pe->mib.preload_max, pe->mib.short_wd_en ? 1U : 0U);
	seq_puts(m, "macid mac a4 offload preload short_wd amsdu queue_mode\n");
	for (macid = 1; macid < RTL9617C_WFO_MAX_MACIDS; macid++) {
		const struct wfo_sta_ctrl *sc = &pe->sta_ctrl[macid];
		char amsdu_s[24];

		if (!pe->peer_is_sta[macid] && !pe->peer_authorized[macid])
			continue;
		if (sc->amsdu_mode < 0)
			strscpy(amsdu_s, "off", sizeof(amsdu_s));
		else if (sc->amsdu_mode > 0)
			snprintf(amsdu_s, sizeof(amsdu_s), "%u,%u",
				 sc->amsdu_bytes, sc->amsdu_subframes);
		else
			strscpy(amsdu_s, "auto", sizeof(amsdu_s));
		seq_printf(m, "%u %pM %u %s %u %u %s %s\n",
			   macid, pe->peer_addr[macid],
			   READ_ONCE(pe->peer_a4[macid]) ? 1U : 0U,
			   wfo_offload_mode_str(sc->offload_mode),
			   pe->peer_preload[macid] ? 1U : 0U,
			   READ_ONCE(pe->peer_short_wd[macid]) ? 1U : 0U,
			   amsdu_s, wfo_qmode_str(sc->queue_mode));
	}
	mutex_unlock(&pe->state_lock);
	return 0;
}

static int wfo_dbg_sta_ctrl_open(struct inode *inode, struct file *file)
{
	return single_open(file, wfo_dbg_sta_ctrl_show, inode->i_private);
}

static ssize_t wfo_dbg_sta_ctrl_write(struct file *file,
				      const char __user *ubuf,
				      size_t count, loff_t *ppos)
{
	struct wfo_pe *pe = ((struct seq_file *)file->private_data)->private;
	char buf[256], *p, *tok;
	unsigned int macid = 0;
	bool global_cmd = false, changed = false;
	struct wfo_sta_ctrl sc;
	int ret;

	ret = wfo_dbg_copy_from_user(ubuf, count, buf, sizeof(buf));
	if (ret)
		return ret;

	mutex_lock(&pe->state_lock);
	p = strim(buf);
	tok = strsep(&p, " \t\n\r");
	if (!tok || !*tok) {
		ret = -EINVAL;
		goto unlock;
	}

	/* Check global key=val commands first */
	if (strchr(tok, '=')) {
		global_cmd = true;
		while (tok) {
			char *eq;
			u32 val;

			if (*tok) {
				eq = strchr(tok, '=');
				if (!eq) {
					ret = -EINVAL;
					goto unlock;
				}
				*eq++ = '\0';
				if (kstrtou32(eq, 0, &val)) {
					ret = -EINVAL;
					goto unlock;
				}
				if (!strcmp(tok, "preload_max")) {
					if (val > 8U) {
						ret = -EINVAL;
						goto unlock;
					}
					WRITE_ONCE(pe->mib.preload_max, (u8)val);
					changed = true;
				} else if (!strcmp(tok, "short_wd_en")) {
					if (val > 1U) {
						ret = -EINVAL;
						goto unlock;
					}
					WRITE_ONCE(pe->mib.short_wd_en, !!val);
					changed = true;
				} else {
					ret = -EINVAL;
					goto unlock;
				}
			}
			tok = strsep(&p, " \t\n\r");
		}
		if (!changed) {
			ret = -EINVAL;
			goto unlock;
		}
		wfo_sta_ctrl_reapply(pe);
		ret = 0;
		goto unlock;
	}

	/* Per-STA target: <macid|MAC> */
	if (strchr(tok, ':')) {
		u8 mac[ETH_ALEN];
		unsigned int id;

		if (!mac_pton(tok, mac)) {
			ret = -EINVAL;
			goto unlock;
		}
		for (id = 1; id < RTL9617C_WFO_MAX_MACIDS; id++) {
			if ((pe->peer_is_sta[id] || pe->peer_authorized[id]) &&
			    ether_addr_equal(pe->peer_addr[id], mac)) {
				macid = id;
				break;
			}
		}
		if (!macid) {
			ret = -ENOENT;
			goto unlock;
		}
	} else {
		u32 id;

		if (kstrtou32(tok, 0, &id) || !id ||
		    id >= RTL9617C_WFO_MAX_MACIDS) {
			ret = -EINVAL;
			goto unlock;
		}
		macid = id;
	}

	sc = pe->sta_ctrl[macid];
	while ((tok = strsep(&p, " \t\n\r")) != NULL) {
		char *eq;

		if (!*tok)
			continue;
		eq = strchr(tok, '=');
		if (!eq) {
			ret = -EINVAL;
			goto unlock;
		}
		*eq++ = '\0';
		if (!strcmp(tok, "offload")) {
			if (!strcmp(eq, "1") || !strcmp(eq, "both"))
				sc.offload_mode = WFO_STA_OFFLOAD_BOTH;
			else if (!strcmp(eq, "0") || !strcmp(eq, "off"))
				sc.offload_mode = WFO_STA_OFFLOAD_OFF;
			else if (!strcmp(eq, "dl"))
				sc.offload_mode = WFO_STA_OFFLOAD_DL;
			else if (!strcmp(eq, "ul"))
				sc.offload_mode = WFO_STA_OFFLOAD_UL;
			else {
				ret = -EINVAL;
				goto unlock;
			}
		} else if (!strcmp(tok, "preload")) {
			if (!strcmp(eq, "auto"))
				sc.preload = -1;
			else if (!strcmp(eq, "0"))
				sc.preload = 0;
			else if (!strcmp(eq, "1"))
				sc.preload = 1;
			else {
				ret = -EINVAL;
				goto unlock;
			}
		} else if (!strcmp(tok, "short_wd")) {
			if (!strcmp(eq, "auto"))
				sc.short_wd = -1;
			else if (!strcmp(eq, "0"))
				sc.short_wd = 0;
			else if (!strcmp(eq, "1"))
				sc.short_wd = 1;
			else {
				ret = -EINVAL;
				goto unlock;
			}
		} else if (!strcmp(tok, "amsdu")) {
			if (!strcmp(eq, "auto")) {
				sc.amsdu_mode = 0;
				sc.amsdu_bytes = 0;
				sc.amsdu_subframes = 0;
			} else if (!strcmp(eq, "off") || !strcmp(eq, "0")) {
				sc.amsdu_mode = -1;
				sc.amsdu_bytes = 0;
				sc.amsdu_subframes = 0;
			} else {
				char *comma = strchr(eq, ',');
				u32 b, n;

				if (!comma) {
					ret = -EINVAL;
					goto unlock;
				}
				*comma++ = '\0';
				if (kstrtou32(eq, 0, &b) ||
				    kstrtou32(comma, 0, &n) ||
				    b > 11454U || n < 1U ||
				    n > RTL_AX_AMSDU_MAX_SUBFRAMES) {
					ret = -EINVAL;
					goto unlock;
				}
				sc.amsdu_mode = 1;
				sc.amsdu_bytes = (u16)b;
				sc.amsdu_subframes = (u8)n;
			}
		} else if (!strcmp(tok, "queue_mode")) {
			if (!strcmp(eq, "auto"))
				sc.queue_mode = WFO_STA_QMODE_AUTO;
			else if (!strcmp(eq, "batch"))
				sc.queue_mode = WFO_STA_QMODE_BATCH;
			else if (!strcmp(eq, "nobatch"))
				sc.queue_mode = WFO_STA_QMODE_NOBATCH;
			else {
				ret = -EINVAL;
				goto unlock;
			}
		} else {
			ret = -EINVAL;
			goto unlock;
		}
		changed = true;
	}
	if (!changed) {
		ret = -EINVAL;
		goto unlock;
	}

	pe->sta_ctrl[macid] = sc;
	if (!global_cmd && READ_ONCE(pe->tx_active) &&
	    READ_ONCE(pe->peer_authorized[macid])) {
		struct rtl9617c_wfo_sta_caps caps = {};
		u8 max_sub = RTL_AX_AMSDU_MAX_SUBFRAMES;
		u16 rc_limit = 1;
		u32 policy;

		wfo_peer_apply_preload_swd(pe, macid);
		wfo_peer_apply_offload(pe, macid);
		if (pe->tx.memory) {
			if (pe->host_ops->get_sta_caps(pe->host_ctx,
						       pe->peer_addr[macid],
						       pe->peer_bssid[macid],
						       &caps) &&
			    caps.max_amsdu_subframes)
				max_sub = caps.max_amsdu_subframes;
			policy = wfo_peer_compute_amsdu_policy(pe, macid,
							       &pe->traffic[macid],
							       max_sub,
							       &rc_limit);
			pe->host_ops->set_sta_rc_amsdu(pe->host_ctx,
						       pe->peer_addr[macid],
						       pe->peer_bssid[macid],
						       rc_limit);
			put_unaligned_le32(policy, pe->tx.memory +
						   RTL_AX_TX_PEER_AMSDU +
						   macid * 4);
			dma_wmb();
		}
	}
	ret = 0;
unlock:
	mutex_unlock(&pe->state_lock);
	return ret ? ret : (ssize_t)count;
}

static const struct file_operations wfo_dbg_sta_ctrl_fops = {
	.owner = THIS_MODULE,
	.open = wfo_dbg_sta_ctrl_open,
	.read = seq_read,
	.write = wfo_dbg_sta_ctrl_write,
	.llseek = seq_lseek,
	.release = single_release,
};

/* 7. prof */
static void wfo_dbg_prof_slot(struct seq_file *m, const char *name,
			      const struct rtl_ax_pe_prof_slot *slot)
{
	u32 calls = get_unaligned_le32(&slot->calls);
	u64 total = ((u64)get_unaligned_le32(&slot->total_ns_hi) << 32) |
		    get_unaligned_le32(&slot->total_ns_lo);
	u32 max_ns = get_unaligned_le32(&slot->max_ns);
	u64 avg = calls ? div64_u64(total, calls) : 0;

	seq_printf(m, "%-16s calls=%-10u total_ns=%-14llu avg_ns=%-8llu max_ns=%u\n",
		   name, calls, total, avg, max_ns);
}

static int wfo_dbg_prof_show(struct seq_file *m, void *v)
{
	struct wfo_pe *pe = m->private;

	mutex_lock(&pe->state_lock);
	seq_printf(m, "enabled=%u\n", pe->mib.prof_enable ? 1U : 0U);
	if (pe->rx.memory) {
		const struct rtl_ax_pe_prof *p0 =
			(const struct rtl_ax_pe_prof *)(pe->rx.memory +
							RTL_AX_PE_PROF);

		dma_rmb();
		wfo_dbg_prof_slot(m, "pe0.rxq_capture", &p0->pe0.rxq_capture);
		wfo_dbg_prof_slot(m, "pe0.rx_work", &p0->pe0.rx_work);
		wfo_dbg_prof_slot(m, "pe0.rx_reorder", &p0->pe0.rx_reorder);
		wfo_dbg_prof_slot(m, "pe0.pe0_loop", &p0->pe0.pe0_loop);
		seq_printf(m, "pe0.rx_reorder_expired=%u\n",
			   get_unaligned_le32(&p0->pe0.rx_reorder_expired));
	}
	if (pe->tx.memory) {
		const struct rtl_ax_pe_prof *p1 =
			(const struct rtl_ax_pe_prof *)(pe->tx.memory +
							RTL_AX_PE_PROF);

		dma_rmb();
		wfo_dbg_prof_slot(m, "pe1.rpq", &p1->pe1.rpq);
		wfo_dbg_prof_slot(m, "pe1.recycle", &p1->pe1.recycle);
		wfo_dbg_prof_slot(m, "pe1.ni_ingest", &p1->pe1.ni_ingest);
		wfo_dbg_prof_slot(m, "pe1.ni_select", &p1->pe1.ni_select);
		wfo_dbg_prof_slot(m, "pe1.tx_publish", &p1->pe1.tx_publish);
		wfo_dbg_prof_slot(m, "pe1.pe1_loop", &p1->pe1.pe1_loop);
		seq_printf(m, "pe1.tcp_ack_fast_hits=%u\n",
			   get_unaligned_le32(&p1->pe1.tcp_ack_fast_hits));
	}
	mutex_unlock(&pe->state_lock);
	return 0;
}

static int wfo_dbg_prof_open(struct inode *inode, struct file *file)
{
	return single_open(file, wfo_dbg_prof_show, inode->i_private);
}

static ssize_t wfo_dbg_prof_write(struct file *file, const char __user *ubuf,
				  size_t count, loff_t *ppos)
{
	struct wfo_pe *pe = ((struct seq_file *)file->private_data)->private;
	char buf[32], *cmd;
	int ret;

	ret = wfo_dbg_copy_from_user(ubuf, count, buf, sizeof(buf));
	if (ret)
		return ret;
	cmd = strim(buf);

	mutex_lock(&pe->state_lock);
	if (!strcmp(cmd, "0")) {
		pe->mib.prof_enable = 0;
		wfo_mib_apply(pe);
	} else if (!strcmp(cmd, "1")) {
		pe->mib.prof_enable = 1;
		wfo_mib_apply(pe);
	} else if (!strcmp(cmd, "reset")) {
		if (pe->rx.memory)
			memset(pe->rx.memory + RTL_AX_PE_PROF, 0,
			       RTL_AX_PE_PROF_BYTES);
		if (pe->tx.memory)
			memset(pe->tx.memory + RTL_AX_PE_PROF, 0,
			       RTL_AX_PE_PROF_BYTES);
		dma_wmb();
	} else {
		ret = -EINVAL;
	}
	mutex_unlock(&pe->state_lock);
	return ret ? ret : (ssize_t)count;
}

static const struct file_operations wfo_dbg_prof_fops = {
	.owner = THIS_MODULE,
	.open = wfo_dbg_prof_open,
	.read = seq_read,
	.write = wfo_dbg_prof_write,
	.llseek = seq_lseek,
	.release = single_release,
};

/* 8. pe_dump */
static bool wfo_pe_dump_resolve(struct wfo_pe *pe, const char *name,
				const u8 **base_out, u32 *size_out,
				u32 *max_cap_out)
{
	void *eng0 = pe_probe_engine_memory(&pe->rx);
	void *eng1 = pe_probe_engine_memory(&pe->tx);

	*max_cap_out = 4096U;
	if (!strcmp(name, "pe0_mb")) {
		*base_out = pe->rx.memory ? (const u8 *)pe->rx.memory + PE_PROBE_MAILBOX : NULL;
		*size_out = 0x800U;
	} else if (!strcmp(name, "pe1_mb")) {
		*base_out = pe->tx.memory ? (const u8 *)pe->tx.memory + PE_PROBE_MAILBOX : NULL;
		*size_out = 0x800U;
	} else if (!strcmp(name, "pe0_ctrl")) {
		*base_out = eng0 ? (const u8 *)eng0 + PE_PROBE_MAILBOX : NULL;
		*size_out = 0x400U;
	} else if (!strcmp(name, "pe1_ctrl")) {
		*base_out = eng1 ? (const u8 *)eng1 + PE_PROBE_MAILBOX : NULL;
		*size_out = 0x400U;
	} else if (!strcmp(name, "pe0_mib")) {
		*base_out = pe->rx.memory ? (const u8 *)pe->rx.memory + RTL_AX_PE_MIB : NULL;
		*size_out = RTL_AX_PE_MIB_BYTES;
	} else if (!strcmp(name, "pe1_mib")) {
		*base_out = pe->tx.memory ? (const u8 *)pe->tx.memory + RTL_AX_PE_MIB : NULL;
		*size_out = RTL_AX_PE_MIB_BYTES;
	} else if (!strcmp(name, "pe0_prof")) {
		*base_out = pe->rx.memory ? (const u8 *)pe->rx.memory + RTL_AX_PE_PROF : NULL;
		*size_out = RTL_AX_PE_PROF_BYTES;
	} else if (!strcmp(name, "pe1_prof")) {
		*base_out = pe->tx.memory ? (const u8 *)pe->tx.memory + RTL_AX_PE_PROF : NULL;
		*size_out = RTL_AX_PE_PROF_BYTES;
	} else if (!strcmp(name, "peers")) {
		*base_out = pe->tx.memory ? (const u8 *)pe->tx.memory + 0xd000U : NULL;
		*size_out = RTL9617C_WFO_MAX_MACIDS * 32U;
	} else if (!strcmp(name, "mcast")) {
		*base_out = pe->tx.memory ? (const u8 *)pe->tx.memory + RTL_AX_MC_TABLE : NULL;
		*size_out = RTL_AX_MC_CHANNELS * RTL_AX_MC_ROW_BYTES;
	} else if (!strcmp(name, "a4_db")) {
		*base_out = pe->tx.memory ? (const u8 *)pe->tx.memory + RTL_AX_A4_DB : NULL;
		*size_out = RTL_AX_A4_ENTRIES * sizeof(struct rtl_ax_a4_entry);
	} else if (!strcmp(name, "rpq_fault")) {
		*base_out = pe->tx.memory ? (const u8 *)pe->tx.memory + RTL_AX_RPQ_FAULT_TRACE : NULL;
		*size_out = 4U + RTL_AX_RPQ_FAULT_SLOTS * RTL_AX_RPQ_FAULT_WORDS * 4U;
	} else if (!strcmp(name, "uplink")) {
		*base_out = (const u8 *)pe->uplink_states;
		*size_out = SZ_128K;
	} else if (!strcmp(name, "tx_req")) {
		*base_out = pe->tx.memory ? (const u8 *)pe->tx.memory + 0x4000U : NULL;
		*size_out = WFO_PE_TX_REQ_ENTRIES * 128U;
	} else if (!strcmp(name, "pe0_iram")) {
		*base_out = (const u8 *)eng0;
		*size_out = 0x8000U;
		*max_cap_out = 32768U;
	} else if (!strcmp(name, "pe1_iram")) {
		*base_out = (const u8 *)eng1;
		*size_out = 0x8000U;
		*max_cap_out = 32768U;
	} else if (!strcmp(name, "pe0_log")) {
		*base_out = eng0 ? (const u8 *)eng0 + RTL_PE_LOG_OFFSET : NULL;
		*size_out = RTL_PE_LOG_RING_OFFSET - RTL_PE_LOG_OFFSET +
			    RTL_PE_LOG_ENTRIES * sizeof(struct rtl_pe_log_entry);
		*max_cap_out = 16448U;
	} else if (!strcmp(name, "pe1_log")) {
		*base_out = eng1 ? (const u8 *)eng1 + RTL_PE_LOG_OFFSET : NULL;
		*size_out = RTL_PE_LOG_RING_OFFSET - RTL_PE_LOG_OFFSET +
			    RTL_PE_LOG_ENTRIES * sizeof(struct rtl_pe_log_entry);
		*max_cap_out = 16448U;
	} else {
		return false;
	}
	return true;
}

static int wfo_dbg_pe_dump_show(struct seq_file *m, void *v)
{
	struct wfo_pe *pe = m->private;
	const u8 *base = NULL;
	u32 total = 0, cap = 4096U, off, len, pos;

	mutex_lock(&pe->state_lock);
	if (!wfo_pe_dump_resolve(pe, pe->dump_req.region, &base, &total, &cap)) {
		seq_printf(m, "error: unknown region %s\n", pe->dump_req.region);
		goto unlock;
	}
	if (!base) {
		seq_printf(m, "region=%s unavailable\n", pe->dump_req.region);
		goto unlock;
	}
	off = pe->dump_req.offset;
	if (off >= total) {
		seq_printf(m, "region=%s offset=0x%x out_of_range total=0x%x\n",
			   pe->dump_req.region, off, total);
		goto unlock;
	}
	len = pe->dump_req.len ?: 256U;
	if (len > cap)
		len = cap;
	if (len > total - off)
		len = total - off;

	dma_rmb();
	seq_printf(m, "region=%s offset=0x%x len=%u total=%u\n",
		   pe->dump_req.region, off, len, total);
	for (pos = 0; pos < len; pos += 16U) {
		u32 chunk = min_t(u32, 16U, len - pos);
		u32 i;

		seq_printf(m, "%06x:", off + pos);
		for (i = 0; i < chunk; i += 4U) {
			if (i + 4U <= chunk) {
				seq_printf(m, " %08x",
					   get_unaligned_le32(base + off + pos + i));
			} else {
				u32 j;

				seq_putc(m, ' ');
				for (j = i; j < chunk; j++)
					seq_printf(m, "%02x",
						   base[off + pos + j]);
			}
		}
		seq_putc(m, '\n');
	}
unlock:
	mutex_unlock(&pe->state_lock);
	return 0;
}

static int wfo_dbg_pe_dump_open(struct inode *inode, struct file *file)
{
	return single_open(file, wfo_dbg_pe_dump_show, inode->i_private);
}

static ssize_t wfo_dbg_pe_dump_write(struct file *file,
				     const char __user *ubuf,
				     size_t count, loff_t *ppos)
{
	struct wfo_pe *pe = ((struct seq_file *)file->private_data)->private;
	char buf[96], *p, *rname, *off_s, *len_s;
	const u8 *base = NULL;
	u32 total = 0, cap = 4096U, off = 0, len = 256U;
	int ret;

	ret = wfo_dbg_copy_from_user(ubuf, count, buf, sizeof(buf));
	if (ret)
		return ret;

	p = strim(buf);
	rname = strsep(&p, " \t\n\r");
	if (!rname || !*rname)
		return -EINVAL;
	while (p && (*p == ' ' || *p == '\t'))
		p++;
	off_s = (p && *p) ? strsep(&p, " \t\n\r") : NULL;
	while (p && (*p == ' ' || *p == '\t'))
		p++;
	len_s = (p && *p) ? strsep(&p, " \t\n\r") : NULL;

	if (off_s && *off_s && kstrtou32(off_s, 0, &off))
		return -EINVAL;
	if (len_s && *len_s && kstrtou32(len_s, 0, &len))
		return -EINVAL;

	mutex_lock(&pe->state_lock);
	if (!wfo_pe_dump_resolve(pe, rname, &base, &total, &cap)) {
		ret = -EINVAL;
		goto unlock;
	}
	if (off >= total) {
		ret = -ERANGE;
		goto unlock;
	}
	if (!len)
		len = min_t(u32, 256U, total - off);
	if (len > cap)
		len = cap;
	if (len > total - off)
		len = total - off;
	strscpy(pe->dump_req.region, rname, sizeof(pe->dump_req.region));
	pe->dump_req.offset = off;
	pe->dump_req.len = len;
	ret = 0;
unlock:
	mutex_unlock(&pe->state_lock);
	return ret ? ret : (ssize_t)count;
}

static const struct file_operations wfo_dbg_pe_dump_fops = {
	.owner = THIS_MODULE,
	.open = wfo_dbg_pe_dump_open,
	.read = seq_read,
	.write = wfo_dbg_pe_dump_write,
	.llseek = seq_lseek,
	.release = single_release,
};

static void wfo_debugfs_init(void *wfo_ctx, struct dentry *dir)
{
	struct wfo_pe *pe = wfo_ctx;
	static const struct {
		const char *name;
		const struct file_operations *fops;
	} files[8] = {
		{ "amsdu", &wfo_dbg_amsdu_fops },
		{ "tx_queue", &wfo_dbg_tx_queue_fops },
		{ "tid_map", &wfo_dbg_tid_map_fops },
		{ "tcp_ack_opt", &wfo_dbg_tcp_ack_opt_fops },
		{ "rx_reorder", &wfo_dbg_rx_reorder_fops },
		{ "sta_ctrl", &wfo_dbg_sta_ctrl_fops },
		{ "prof", &wfo_dbg_prof_fops },
		{ "pe_dump", &wfo_dbg_pe_dump_fops },
	};
	unsigned int i;

	if (!pe || IS_ERR_OR_NULL(dir))
		return;
	for (i = 0; i < ARRAY_SIZE(files); i++) {
		if (pe->wfo_dbg_files[i])
			continue;
		pe->wfo_dbg_files[i] = debugfs_create_file(files[i].name, 0644,
							   dir, pe,
							   files[i].fops);
		if (IS_ERR(pe->wfo_dbg_files[i]))
			pe->wfo_dbg_files[i] = NULL;
	}
}

static void wfo_debugfs_exit(void *wfo_ctx)
{
	struct wfo_pe *pe = wfo_ctx;
	unsigned int i;

	if (!pe)
		return;
	for (i = 0; i < ARRAY_SIZE(pe->wfo_dbg_files); i++) {
		debugfs_remove(pe->wfo_dbg_files[i]);
		pe->wfo_dbg_files[i] = NULL;
	}
}

/* =========================================================================
 * G2: Global Debugfs (/sys/kernel/debug/rtl9617c_wfo/{watchdog,recover,inject})
 * ========================================================================= */

static int wfo_dbg_watchdog_show(struct seq_file *m, void *v)
{
	unsigned int core;

	seq_printf(m, "state: %s\n", wfo_wdt_state_str());
	seq_printf(m, "enabled: %u\n", READ_ONCE(pe_watchdog) ? 1U : 0U);
	seq_printf(m, "poll_ms: %u\n", WFO_WDT_POLL_MS);
	seq_printf(m, "attached_mask: 0x%x\n", atomic_read(&wfo_attached_mask));
	seq_printf(m, "attempts: %u/%u\n",
		   atomic_read(&wfo_recover_attempts),
		   READ_ONCE(max_recoveries));
	seq_printf(m, "reboot_on_fail: %u\n",
		   READ_ONCE(reboot_on_fail) ? 1U : 0U);
	seq_printf(m, "recoveries: %u\n", atomic_read(&wfo_total_recoveries));
	seq_printf(m, "failures: %u\n", atomic_read(&wfo_total_failures));
	seq_printf(m, "hangs: %u\n", atomic_read(&wfo_total_hangs));
	seq_printf(m, "faults: %u\n", atomic_read(&wfo_total_faults));
	seq_printf(m, "last_reason: %s\n", wfo_last_reason);
	seq_printf(m, "last_ms: %u\n", atomic_read(&wfo_last_recover_ms));

	for (core = 0; core < 2; core++) {
		struct pe_probe_core_stats st = {};

		pe_probe_get_core_stats(core, &st);
		seq_printf(m, "pe%u: configured=%u running=%u fault=%u hb=%u last_hb=%u slow_strikes=%u stall_strikes=%u exc_cause=0x%08x exc_epc=0x%08x exc_badvaddr=0x%08x\n",
			   core, st.configured ? 1U : 0U,
			   st.running ? 1U : 0U, st.fault ? 1U : 0U,
			   st.heartbeat, READ_ONCE(wfo_last_hb[core]),
			   READ_ONCE(wfo_slow_strikes[core]),
			   READ_ONCE(wfo_stall_strikes[core]),
			   st.exc_cause, st.exc_epc, st.exc_badvaddr);
	}
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(wfo_dbg_watchdog);

static ssize_t wfo_dbg_recover_write(struct file *file, const char __user *ubuf,
				     size_t count, loff_t *ppos)
{
	char buf[32], *cmd;
	int ret;

	ret = wfo_dbg_copy_from_user(ubuf, count, buf, sizeof(buf));
	if (ret)
		return ret;
	cmd = strim(buf);

	if (!strcmp(cmd, "1") || !strcmp(cmd, "reset")) {
		if (!wfo_schedule_recovery_ex(RTL9617C_WFO_EV_RECOVERING,
					      U32_MAX, "debugfs", true, false))
			return -EBUSY;
	} else if (!strcmp(cmd, "degrade")) {
		if (!wfo_schedule_recovery_ex(RTL9617C_WFO_EV_FATAL,
					      U32_MAX, "degrade", false, true))
			return -EBUSY;
	} else {
		return -EINVAL;
	}
	return (ssize_t)count;
}

static const struct file_operations wfo_dbg_recover_fops = {
	.owner = THIS_MODULE,
	.write = wfo_dbg_recover_write,
	.llseek = noop_llseek,
};

static ssize_t wfo_dbg_inject_write(struct file *file, const char __user *ubuf,
				    size_t count, loff_t *ppos)
{
	char buf[32], *p, *kind, *core_s;
	u32 core, cmd;
	int ret;

	ret = wfo_dbg_copy_from_user(ubuf, count, buf, sizeof(buf));
	if (ret)
		return ret;
	p = strim(buf);
	kind = strsep(&p, " \t\n\r");
	if (!kind || !*kind)
		return -EINVAL;
	while (p && (*p == ' ' || *p == '\t'))
		p++;
	core_s = (p && *p) ? strsep(&p, " \t\n\r") : NULL;
	if (!core_s || !*core_s || kstrtou32(core_s, 0, &core) || core >= 2U)
		return -EINVAL;

	if (!strcmp(kind, "hang"))
		cmd = PE_PROBE_DEBUG_HANG;
	else if (!strcmp(kind, "fault"))
		cmd = PE_PROBE_DEBUG_FAULT;
	else
		return -EINVAL;

	ret = pe_probe_inject_debug(core, cmd);
	return ret ? ret : (ssize_t)count;
}

static const struct file_operations wfo_dbg_inject_fops = {
	.owner = THIS_MODULE,
	.write = wfo_dbg_inject_write,
	.llseek = noop_llseek,
};

static int wfo_dbg_pelog_show_core(struct seq_file *m, unsigned int core)
{
	struct rtl_pe_log_hdr hdr = {};
	struct rtl_pe_log_entry *entries;
	unsigned int count = 0, i;
	int ret;

	entries = kvcalloc(RTL_PE_LOG_ENTRIES, sizeof(*entries), GFP_KERNEL);
	if (!entries)
		return -ENOMEM;

	ret = pe_probe_read_pelog(core, &hdr, entries, RTL_PE_LOG_ENTRIES, &count);
	if (ret == -ENODEV) {
		seq_printf(m, "pe%u: unavailable (core not allocated)\n", core);
		kvfree(entries);
		return 0;
	}
	if (ret) {
		kvfree(entries);
		return ret;
	}

	seq_printf(m, "pe%u: magic=0x%08x mask=0x%x wr_idx=%u enable_mask=0x%08x drops=%u entries=%u\n",
		   core, hdr.magic, hdr.mask, hdr.wr_idx, hdr.enable_mask,
		   hdr.drops, count);
	for (i = 0; i < count; i++) {
		const struct rtl_pe_log_entry *e = &entries[i];
		u32 ev = RTL_PE_LOG_EV(e->meta);
		u32 slot = RTL_PE_LOG_SLOT(e->meta);
		u32 sub = RTL_PE_LOG_SUB(e->meta);
		u32 aux = RTL_PE_LOG_AUX(e->meta);

		seq_printf(m, "[%4u] ts=%09u ", i, e->ts);
		switch (ev) {
		case RTL_PE_LOG_EV_BOOT:
			seq_printf(m, "BOOT core=%u prid=0x%08x pediv=0x%08x\n",
				   slot, e->arg0, e->arg1);
			break;
		case RTL_PE_LOG_EV_PS_GRANT:
			seq_printf(m, "PS_GRANT radio=%u macid=%u tid=%u gen=%u rem=%u last=%u more=%u\n",
				   slot, aux, sub, e->arg0,
				   (e->arg1 >> 16) & 0xffU,
				   (e->arg1 >> 8) & 0xffU,
				   e->arg1 & 0xffU);
			break;
		case RTL_PE_LOG_EV_PS_EOSP:
			seq_printf(m, "PS_EOSP radio=%u macid=%u kind=%s gen=%u info=0x%08x\n",
				   slot, aux, sub ? "done" : "cancel",
				   e->arg0, e->arg1);
			break;
		case RTL_PE_LOG_EV_SWQ_DROP:
			seq_printf(m, "SWQ_DROP radio=%u macid=%u reason=%s tid=%u total_q=%u peer_q=%u\n",
				   slot, aux,
				   sub == 1 ? "ps_limit" :
				   sub == 2 ? "wmm_quota" : "swq_limit",
				   e->arg0 & 0xffU, e->arg0 >> 8, e->arg1);
			break;
		case RTL_PE_LOG_EV_BAR_ADV:
			seq_printf(m, "BAR_ADV radio=%u macid=%u tid=%u old_sn=%u ssn=%u\n",
				   slot, aux, sub, e->arg0, e->arg1);
			break;
		case RTL_PE_LOG_EV_REORDER_TMO:
			seq_printf(m, "REORDER_TMO radio=%u macid=%u tid=%u old_sn=%u new_sn=%u\n",
				   slot, aux, sub, e->arg0, e->arg1);
			break;
		case RTL_PE_LOG_EV_BARRIER:
			seq_printf(m, "BARRIER radio=%u macid=%u type=%u wd=0x%08x crypto=0x%08x\n",
				   slot, aux, sub, e->arg0, e->arg1);
			break;
		case RTL_PE_LOG_EV_PARK:
			seq_printf(m, "PARK core=%u hb=%u uptime_ms=%u\n",
				   slot, e->arg0, e->arg1);
			break;
		default:
			seq_printf(m, "EV%u slot=%u sub=%u aux=0x%04x a0=0x%08x a1=0x%08x\n",
				   ev, slot, sub, aux, e->arg0, e->arg1);
			break;
		}
	}
	kvfree(entries);
	return 0;
}

static int wfo_dbg_pe0_log_show(struct seq_file *m, void *v)
{
	return wfo_dbg_pelog_show_core(m, 0);
}
DEFINE_SHOW_ATTRIBUTE(wfo_dbg_pe0_log);

static int wfo_dbg_pe1_log_show(struct seq_file *m, void *v)
{
	return wfo_dbg_pelog_show_core(m, 1);
}
DEFINE_SHOW_ATTRIBUTE(wfo_dbg_pe1_log);

static int wfo_dbg_pelog_mask_show(struct seq_file *m, void *v)
{
	seq_printf(m, "0x%08x\n", pe_probe_get_pelog_mask());
	seq_puts(m, "bits: 0=BOOT(0x01) 1=PS_GRANT(0x02) 2=PS_EOSP(0x04) 3=SWQ_DROP(0x08) 4=BAR_ADV(0x10) 5=REORDER_TMO(0x20) 6=BARRIER(0x40) 7=PARK(0x80)\n");
	return 0;
}

static int wfo_dbg_pelog_mask_open(struct inode *inode, struct file *file)
{
	return single_open(file, wfo_dbg_pelog_mask_show, inode->i_private);
}

static ssize_t wfo_dbg_pelog_mask_write(struct file *file,
					const char __user *ubuf,
					size_t count, loff_t *ppos)
{
	char buf[32];
	u32 val;
	int ret;

	ret = wfo_dbg_copy_from_user(ubuf, count, buf, sizeof(buf));
	if (ret)
		return ret;
	if (kstrtou32(strim(buf), 0, &val))
		return -EINVAL;
	pe_probe_set_pelog_mask(val);
	return (ssize_t)count;
}

static const struct file_operations wfo_dbg_pelog_mask_fops = {
	.owner = THIS_MODULE,
	.open = wfo_dbg_pelog_mask_open,
	.read = seq_read,
	.write = wfo_dbg_pelog_mask_write,
	.llseek = seq_lseek,
	.release = single_release,
};

static void wfo_global_debugfs_init(void)
{
	wfo_global_dbg_dir = debugfs_create_dir("rtl9617c_wfo", NULL);
	if (IS_ERR_OR_NULL(wfo_global_dbg_dir)) {
		wfo_global_dbg_dir = NULL;
		return;
	}
	debugfs_create_file("watchdog", 0444, wfo_global_dbg_dir, NULL,
			    &wfo_dbg_watchdog_fops);
	debugfs_create_file("recover", 0200, wfo_global_dbg_dir, NULL,
			    &wfo_dbg_recover_fops);
	debugfs_create_file("inject", 0200, wfo_global_dbg_dir, NULL,
			    &wfo_dbg_inject_fops);
	debugfs_create_file("pe0_log", 0444, wfo_global_dbg_dir, NULL,
			    &wfo_dbg_pe0_log_fops);
	debugfs_create_file("pe1_log", 0444, wfo_global_dbg_dir, NULL,
			    &wfo_dbg_pe1_log_fops);
	debugfs_create_file("pelog_mask", 0644, wfo_global_dbg_dir, NULL,
			    &wfo_dbg_pelog_mask_fops);
}

static void wfo_global_debugfs_exit(void)
{
	debugfs_remove_recursive(wfo_global_dbg_dir);
	wfo_global_dbg_dir = NULL;
}

static const struct rtl9617c_wfo_backend_ops rtl9617c_wfo_ops = {
	.owner = THIS_MODULE,
	.abi_version = RTL9617C_WFO_ABI_VERSION,
	.probe_radio = wfo_probe_radio,
	.free_radio = wfo_free_radio,
	.attach = wfo_attach,
	.detach = wfo_detach,
	.wake_tx_queue = wfo_wake_tx_queue,
	.tx_request = wfo_tx_request,
	.rx_poll = wfo_rx_poll,
	.rate_report = wfo_rate_report,
	.ba_session = wfo_ba_session,
	.peer_ssn = wfo_peer_ssn,
	.can_aggregate_in_amsdu = wfo_can_aggregate_in_amsdu,
	.key = wfo_key,
	.flush_key = wfo_flush_key,
	.flush = wfo_flush,
	.sta_add = wfo_sta_add,
	.sta_remove = wfo_sta_remove,
	.sta_assoc = wfo_sta_assoc,
	.sta_notify = wfo_sta_notify,
	.sta_set_4addr = wfo_sta_set_4addr,
	.vif_up = wfo_vif_up,
	.vif_down = wfo_vif_down,
	.conf_tx = wfo_conf_tx,
	.status_show = wfo_status_show,
#if WFO_HAS_PS_EOSP_ABI
	.release_buffered_frames = wfo_release_buffered_frames,
	.has_buffered_frames = wfo_has_buffered_frames,
#endif
	.quiesce_for_reset = wfo_quiesce_for_reset,
	.halt_all_cores = wfo_halt_all_cores,
	.halt_and_reclaim = wfo_halt_and_reclaim,
	.restore_host_fallback = wfo_restore_host_fallback,
	.debugfs_init = wfo_debugfs_init,
	.debugfs_exit = wfo_debugfs_exit,
	.chan_switch_pause = wfo_chan_switch_pause,
	.sta_bw_update = wfo_sta_bw_update,
};

static int wfo_reboot_notify(struct notifier_block *nb,
			     unsigned long action, void *data)
{
	/* Gracefully stop watchdog/recovery and unbind active radios (pause
	 * HAXI DMA, stop PE0/PE1 via mailbox, detach NI VP/L3QM, and restore
	 * host PCIe rings) before asserting PE core reset.
	 */
	atomic_set(&wfo_stopping, 1);
	pe_probe_set_wdt_ops(NULL);
	cancel_delayed_work_sync(&wfo_watchdog_work);
	cancel_delayed_work_sync(&wfo_recover_work);
	rtl9617c_wfo_unregister_backend(&rtl9617c_wfo_ops);
	pe_probe_halt_all();
	return NOTIFY_DONE;
}

static struct notifier_block wfo_reboot_nb = {
	.notifier_call = wfo_reboot_notify,
};

static int __init rtl9617c_wfo_init(void)
{
	int ret;

	atomic_set(&wfo_stopping, 0);
	atomic_set(&wfo_degraded, 0);
	atomic_set(&wfo_force_degrade, 0);
	atomic_set(&wfo_rec_state, WFO_REC_IDLE);
	atomic_set(&wfo_attached_mask, 0);
	atomic_set(&wfo_recover_attempts, 0);
	WRITE_ONCE(wfo_hb_seeded[0], false);
	WRITE_ONCE(wfo_hb_seeded[1], false);
	WRITE_ONCE(wfo_slow_strikes[0], 0);
	WRITE_ONCE(wfo_slow_strikes[1], 0);
	WRITE_ONCE(wfo_stall_strikes[0], 0);
	WRITE_ONCE(wfo_stall_strikes[1], 0);
	WRITE_ONCE(wfo_last_recover_jiffies, jiffies);

	wfo_rec_wq = alloc_ordered_workqueue("rtl9617c-wfo-rec", 0);
	if (!wfo_rec_wq)
		return -ENOMEM;
	INIT_DELAYED_WORK(&wfo_watchdog_work, wfo_watchdog_work_fn);
	INIT_DELAYED_WORK(&wfo_recover_work, wfo_recover_work_fn);

	ret = genl_register_family(&wfo_genl_family);
	if (ret) {
		pr_warn("rtl9617c-wfo: genl_register_family failed: %d\n", ret);
		wfo_genl_registered = false;
	} else {
		wfo_genl_registered = true;
	}

	pe_probe_set_wdt_ops(&wfo_pe_wdt_ops);
	wfo_global_debugfs_init();

	ret = register_switchdev_notifier(&wfo_switchdev_nb);
	if (ret)
		goto err_switchdev;
	ret = register_netdevice_notifier(&wfo_netdev_nb);
	if (ret)
		goto err_netdev;

	ret = rtl9617c_wfo_register_backend(&rtl9617c_wfo_ops);
	if (ret)
		goto err_backend;

	register_reboot_notifier(&wfo_reboot_nb);
	queue_delayed_work(wfo_rec_wq, &wfo_watchdog_work,
			   msecs_to_jiffies(WFO_WDT_POLL_MS));
	return 0;

err_backend:
	unregister_netdevice_notifier(&wfo_netdev_nb);
err_netdev:
	unregister_switchdev_notifier(&wfo_switchdev_nb);
err_switchdev:
	wfo_global_debugfs_exit();
	pe_probe_set_wdt_ops(NULL);
	if (wfo_genl_registered) {
		genl_unregister_family(&wfo_genl_family);
		wfo_genl_registered = false;
	}
	destroy_workqueue(wfo_rec_wq);
	wfo_rec_wq = NULL;
	return ret;
}

static void __exit rtl9617c_wfo_exit(void)
{
	unregister_reboot_notifier(&wfo_reboot_nb);
	atomic_set(&wfo_stopping, 1);
	pe_probe_set_wdt_ops(NULL);
	wfo_global_debugfs_exit();
	cancel_delayed_work_sync(&wfo_watchdog_work);
	cancel_delayed_work_sync(&wfo_recover_work);
	rtl9617c_wfo_unregister_backend(&rtl9617c_wfo_ops);
	unregister_netdevice_notifier(&wfo_netdev_nb);
	unregister_switchdev_notifier(&wfo_switchdev_nb);
	if (wfo_genl_registered) {
		genl_unregister_family(&wfo_genl_family);
		wfo_genl_registered = false;
	}
	if (wfo_rec_wq) {
		destroy_workqueue(wfo_rec_wq);
		wfo_rec_wq = NULL;
	}
	pe_probe_halt_all();
}

module_init(rtl9617c_wfo_init);
module_exit(rtl9617c_wfo_exit);
MODULE_DESCRIPTION("Realtek RTL9617C Packet Engine Wi-Fi offload (WFO) accelerator");
MODULE_LICENSE("GPL");
