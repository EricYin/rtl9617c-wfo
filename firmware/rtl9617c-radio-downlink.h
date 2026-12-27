/* SPDX-License-Identifier: GPL-2.0-only */
#define NI_PEER_QUEUED 0x11800
#define NI_PEER_ROUTE 0x11a00
#define NI_PEER_BA 0x12000
#define NI_TID_QUEUED 0x13000
#define NI_TIM_MASK 0x14000
#define NI_TID_PENDING 0x18000
/* RX owns 0x17400..0x17833 and 0x1a000..0x1ac07 for its buffer pool. */
#define NI_PEER_NEXT 0x19000
#define NI_PEER_PREV 0x19200
#define NI_TID_HEAD 0x15000
#define NI_TID_TAIL 0x16000
#define NI_EPP_CONSUMERS 0x11c00
#define NI_EPP_RETIRE_TARGETS 0x19400
#define NI_TID_ACTIVE 0x19600
/* Actual os_tx_enqueue_for_sleeping_sta and mib_table txq_limit=2048. */
#define NI_PS_TOTAL_LIMIT 2048

static u64 ni_tsf(volatile u32 *mailbox)
{
	volatile u32 *bar = (void *)mailbox[2];
	u32 high, low;

	do {
		high = bar[0xc43c / 4];
		low = bar[0xc438 / 4];
	} while (high != bar[0xc43c / 4]);
	return (u64)high << 32 | low;
}

static void __attribute__((noinline, minsize)) ni_peer_event(volatile u32 *mailbox, u8 *memory, u32 macid)
{
	u32 mask = 0;
	if (*(u32 *)(memory + 0xe800 + macid * 16))
#pragma clang loop unroll(disable)
		for (u32 tid = 0; tid < 8; tid++)
			if (*(u32 *)(memory + NI_TID_QUEUED + (macid * 8 + tid) * 4)) mask |= BIT(tid);
	u32 *old = (void *)(pe_cached(memory) + NI_TIM_MASK + macid * 4);
	if (*old != mask) {
		*old = mask;
		mailbox[65]++;
		sync();
		pe_event(mailbox);
	}
}

/* Queue metadata uses the NI BID headroom, before HEADER_A.
 * Hardware WP ownership starts only when a queued frame is selected. */
static void ni_peer_add(volatile u32 *mailbox, u8 *memory, u32 macid)
{
	u32 *next = (void *)(pe_cached(memory) + NI_PEER_NEXT), *prev = (void *)(pe_cached(memory) + NI_PEER_PREV);
	u32 head = mailbox[170], node = macid + 1;
	if (!head) { mailbox[170] = node; next[macid] = prev[macid] = node; }
	else {
		u32 tail = prev[head - 1];
		next[tail - 1] = node; prev[macid] = tail;
		next[macid] = head; prev[head - 1] = node;
	}
}

static u32 __attribute__((section(".rxq"), noinline, minsize)) a4_db_tx_lookup(
	u8 *tx_mem, u32 mac_lo, u32 mac_hi16)
{
	return rtl_ax_a4_db_tx_lookup(tx_mem, mac_lo, mac_hi16);
}

static inline void a4_db_tx_touch(u8 *tx_mem, u32 mac_lo, u32 mac_hi16)
{
	(void)a4_db_tx_lookup(tx_mem, mac_lo, mac_hi16);
}

static u32 __attribute__((section(".rxq"), noinline, minsize)) ni_is_pure_tcp_ack(
	const u8 *ethernet, u32 length, u32 type, u32 opt)
{
	if (type == 8) {
		if (length < 54 || ethernet[14] != 0x45 || ethernet[23] != 6)
			return 0;
		if ((ethernet[20] & 0x3f) || ethernet[21])
			return 0;
		u32 tot_len = ((u32)ethernet[16] << 8) | ethernet[17];
		u32 tcp_hdr = (ethernet[46] >> 4) << 2;
		return tcp_hdr >= 20 && tot_len == 20U + tcp_hdr &&
		       tot_len <= length - 14U &&
		       (ethernet[47] & 0x17U) == 0x10U;
	}
	if (type == 0xdd86 && (opt & RTL_AX_PE_TCP_ACK_IPV6)) {
		if (length < 74 || (ethernet[14] >> 4) != 6 || ethernet[20] != 6)
			return 0;
		u32 pay_len = ((u32)ethernet[18] << 8) | ethernet[19];
		u32 tcp_hdr = (ethernet[66] >> 4) << 2;
		return tcp_hdr >= 20 && pay_len == tcp_hdr &&
		       pay_len <= length - 54U &&
		       (ethernet[67] & 0x17U) == 0x10U;
	}
	return 0;
}

static void __attribute__((section(".rxq"), noinline)) ni_enqueue(
	volatile u32 *mailbox, u8 *memory, u32 queue, u32 head, u32 tail, u32 count, u32 bytes, u32 now, u32 flush_ack)
{
	const volatile struct rtl_ax_pe_mib *mib =
		(const volatile struct rtl_ax_pe_mib *)(memory + RTL_AX_PE_MIB);
	u32 *batch = (void *)(memory + RTL_AX_TX_AMSDU_QUEUES + queue * 16);
	u32 policy = *(u32 *)(memory + RTL_AX_TX_PEER_AMSDU + (queue >> 3) * 4);
	/* A timer persists across an early dequeue, as in the original SWQ.
	 * An empty queue whose timer has fired starts a new interval. */
	if (!batch[2] || (!*(u32 *)(memory + NI_TID_QUEUED + queue * 4) &&
	    (u32)(now - batch[1]) >= rtl_ax_amsdu_queue_timeout_mib(policy,
		mib->amsdu_timeout_us, mib->amsdu_short_timeout_us))) {
		batch[1] = now; batch[2] = 1;
	}
	if (flush_ack)
		batch[3] = 1;
	batch[0] += bytes;
	u32 macid = queue >> 3, *old_tail = (void *)(pe_cached(memory) + NI_TID_TAIL + queue * 4);
	/* Interior links were filled while gathering; terminate only the tail. */
	*(u32 *)uncached(tail) = 0;
	if (*old_tail) *(u32 *)uncached(*old_tail) = head;
	else *(u32 *)(pe_cached(memory) + NI_TID_HEAD + queue * 4) = head;
	*old_tail = tail;
	u32 *queued = (void *)(memory + NI_PEER_QUEUED + macid * 4);
	u32 *active = (void *)(pe_cached(memory) + NI_TID_ACTIVE + macid * 4);
	if (!*queued) { ni_peer_add(mailbox, memory, macid); *active = 0; }
	*active |= BIT(queue & 7);
	*queued += count; mailbox[38] += count;
	*(u32 *)(memory + NI_TID_QUEUED + queue * 4) += count;
	if (macid) *(u32 *)(memory + NI_TID_PENDING + queue * 4) += count;
	ni_peer_event(mailbox, memory, macid);
}

/* Return 0 for ordinary traffic, 1 to recycle a rejected BID, or
 * 1 + fanout when the first station owns the original BID. Additional
 * stations need private copies because TX rewrites each 802.11 header.
 */
static u32 __attribute__((section(".rxq"), noinline)) ni_mc_receive(
	volatile u32 *mb, u8 *memory, u32 original, const u8 *ethernet,
	u32 length, u32 header, u64 now, u32 total_limit)
{
	struct rtl_ax_mc_tuple key;
	volatile u32 *row = 0;
	u32 generation = 0, ids = 0, withdrawn = 0;

	if (!rtl_ax_mc_parse(ethernet, length, &key))
		return 0;

	/* Leave unrelated multicast on the normal STA path. A revoked
	 * row retains its tuple to absorb late NI copies. Keep looking in
	 * case the same stream is already live in a different slot.
	 */
	for (u32 i = 0; i < RTL_AX_MC_CHANNELS; i++) {
		row = rtl_ax_mc_row(memory, i);
		generation = row[RTL_MC_TOKEN];
		if (!generation) {
			if (rtl_ax_mc_matches(row, &key)) withdrawn = 1;
			continue;
		}
		sync();
		if (!rtl_ax_mc_matches(row, &key)) continue;
		ids = row[RTL_MC_IDS];
		sync();
		if (row[RTL_MC_TOKEN] != generation) return 1;
		row[RTL_MC_RX]++;
		break;
	}
	if (!ids) return withdrawn;
	mb[RTL_AX_MC_BYTES] += length;
	mb[RTL_AX_MC_PACKETS]++;
	u32 count = 0;
	for (u32 packed = ids; packed; packed >>= 8) count++;
	u32 reason = RTL_AX_MC_RADIO_FULL;
	if (mb[38] + count > total_limit)
		goto pressure;
	sync();
	u32 busy = mb[RTL_AX_MC_BUSY];
	const volatile struct rtl_ax_pe_mib *mib =
		(const volatile struct rtl_ax_pe_mib *)(memory + RTL_AX_PE_MIB);
	u32 targets[RTL_AX_MC_LIMIT], offsets[RTL_AX_MC_LIMIT];
	u32 tid = rtl_ax_ethernet_tid_map(ethernet, length, mib->tid_map, mib->force_tid);
	u32 wmm_thresh = mib->swq_wmm_tid_thresh ? mib->swq_wmm_tid_thresh : (total_limit >> 3);
	for (u32 i = 0; i < count; i++) {
		u32 id = (ids >> (i * 8)) & 255;
		reason = RTL_AX_MC_PEER_INVALID;
		if (!id || id > RTL_AX_MC_PEER_MASK ||
		    !*(volatile u32 *)(memory + NI_PEER_ROUTE + id * 4) ||
		    *(volatile u32 *)(memory + 0xe800 + id * 16))
			goto pressure;
		u32 hl = (*(u32 *)(memory + 0xd000 + id * 32 + 8) >> 16) & 63;
		if (hl >= 30)
			goto pressure;
		u32 queue = id * 8 + (hl == 26 ? tid : 0);
		/* PENDING includes unicast WPs awaiting TX reports. Bound the
		 * actual software backlog instead, leaving room for NI bursts.
		 */
		reason = RTL_AX_MC_TID_FULL;
		if (*(u32 *)(memory + NI_TID_QUEUED + queue * 4) >= wmm_thresh)
			goto pressure;
		targets[i] = queue;
		if (!i) continue;

		/* Reserve every extra buffer before touching any queue. */
		reason = RTL_AX_MC_POOL_FULL;
		u32 off = 0, bit = 1;
		while (busy & bit) { bit <<= 1; off += RTL_AX_MC_STRIDE; }
		if (!bit) goto pressure;
		busy |= bit;
		offsets[i] = off;
	}
	sync();
	if (row[RTL_MC_TOKEN] != generation) return 1;
	mb[RTL_AX_MC_BUSY] = busy;
	/* Enqueue the original last, after all readers of its payload have
	 * finished. Each owner will recycle through its own address range.
	 */
	for (u32 n = count; n; n--) {
		u32 i = n - 1;
		u32 buffer = original;
		if (i) {
			u8 *copy = memory + RTL_AX_MC_POOL + offsets[i];
			u32 *to = (void *)(copy + RTL_QM_HEADROOM + header);
			const u32 *from = (const void *)ethernet;
			for (u32 w = 0; w < (length + 3) / 4; w++)
				to[w] = from[w];
			buffer = (u32)copy & 0x1fffffffU;
		}
		u32 *waiting = uncached(buffer);
		waiting[1] = length | header << 16 | NI_M2U;
		waiting[2] = now;
		waiting[3] = now >> 32;
		waiting[4] = generation;
		ni_enqueue(mb, memory, targets[i], buffer, buffer, 1, length, (u32)now, 0);
	}
	mb[RTL_AX_MC_COPIES] += count;
	return count + 1;
pressure:
	row[RTL_MC_DROPS]++;
	mb[reason]++;
	mb[RTL_AX_MC_PRESSURE]++;
	return 1;
}

static u32 __attribute__((section(".rxq"), noinline)) ni_ingest(
	volatile u32 *mailbox, u8 *memory, u32 active_peers[4])
{
	if (mailbox[47]) return 0;
	volatile u32 *ni = (void *)0xb0000000;
	u32 epp_off = mailbox[114] - 0x7000;
	u32 status_reg = (0x659c + ((epp_off >> 5) & ~3U)) / 4;
	u32 available = (ni[status_reg] >> ((epp_off >> 2) & 31)) & 255;
	if (!available) return 0;
	u32 cos = 0;
	if (available & 0xf0) { available >>= 4; cos = 4; }
	if (available & 0x0c) { available >>= 2; cos += 2; }
	if (available & 0x02) cos++;
	volatile u32 *consumers = (void *)(pe_cached(memory) + NI_EPP_CONSUMERS);
	u32 consumer = consumers[cos], shift = mailbox[167], mask = (1U << shift) - 1;
	/* Stock ca_ni_rx_napi consumes a producer snapshot before publishing RD. */
	u32 producer = ni[mailbox[114] / 4 + cos] & mask;
	if (producer == consumer) return 0;
	const volatile struct rtl_ax_pe_mib *mib =
		(const volatile struct rtl_ax_pe_mib *)(memory + RTL_AX_PE_MIB);
	u32 count = 0, group = 0, head = 0, tail = 0, grouped = 0, group_bytes = 0, group_ack = 0;
	u32 drop_head = 0, drop_tail = 0;
	u32 cached_peer = 0, cached_low = 0, cached_high = 0, cached_wid = ~0U;
	u32 cached_qos = 0, cached_a4_src = 0, cached_amsdu = 0;
	u32 scanned_all = 0;
	u32 states_dma = mailbox[RTL_AX_RX_EVENT_CONTEXT] ?
		((volatile u32 *)uncached(mailbox[RTL_AX_RX_EVENT_CONTEXT]))[106] : 0;
	u32 flow_peer = 0, flow_low = 0, flow_high = 0, flow_packets = 0;
	u32 fence = mailbox[171] & BIT(cos);
	u32 target = *(u32 *)(memory + NI_EPP_RETIRE_TARGETS + cos * 4), crossed = 0;
	/* PE1 owns queue counts; ARM changes EPP geometry only while paused. */
	u32 queued = mailbox[38], epp = mailbox[25] + (cos << shift);
	/* Bound queues proportionally to each radio's EQ pool (2496 5G / 1248 2.4G),
	 * with tighter 2.4G SWQ and per-sleeping-STA limits to avoid bufferbloat. */
	u32 is_2g = mailbox[2] == 0xb2000000U;
	u32 total_limit = mib->swq_total_limit ? mib->swq_total_limit :
		(is_2g ? 384U : NI_PS_TOTAL_LIMIT);
	u32 tid_limit = mib->swq_tid_limit ? mib->swq_tid_limit :
		(is_2g ? 128U : (total_limit >> 1));
	u32 wmm_thresh = mib->swq_wmm_tid_thresh ? mib->swq_wmm_tid_thresh : (total_limit >> 3);
	u32 ps_peer_limit = mib->ps_peer_limit ? mib->ps_peer_limit :
		(is_2g ? 128U : 1024U);
	u32 tid_map = mib->tid_map, force_tid = mib->force_tid, tcp_ack_opt = mib->tcp_ack_opt;
	sync();
	/* Bound admission to one publish turn, amortizing the producer
	 * snapshot and per-peer accounting without waiting for arrivals. */
	u64 now = ni_tsf(mailbox);
	for (; count < TX_BURST * 8 && consumer != producer; count++) {
		const u32 *entry = (const void *)((epp + consumer) | 0x80000000U);
		/* The sampled producer bounds this batch. Invalidate its first line
		 * even when starting mid-line, then each newly entered32-byte line;
		 * later arrivals in the same line are acquired on the next turn. */
		if (!count || !(consumer & 31))
			__asm__ volatile("cache 0x11, 0(%0); sync"
				:: "r"((u32)entry & ~31U) : "memory");
		u32 descriptor = *(volatile u32 *)entry;
		if (!descriptor) break;
		u32 buffer = descriptor & 0xffffff80, header, tid;
		if ((descriptor & 0x50) != 0x50 || !buffer) {
			if (buffer) {
				if (drop_tail) *(u32 *)uncached(drop_tail) = buffer;
				else drop_head = buffer;
				drop_tail = buffer;
			}
			mailbox[40]++;
			consumer = (consumer + 8) & mask;
			if (fence && consumer == target) crossed = 1;
			continue;
		}
		u32 wid = (entry[1] >> 14) & 63;
		u32 length = ni_length(entry, buffer, &header, 0);
		u8 *ethernet = uncached(buffer + RTL_QM_HEADROOM + header);
		const u32 *prefix_read = (void *)((u32)ethernet & ~0x20000000U);
		u32 macid = 0, ether0 = 0, ether1 = 0, qos = 0, amsdu_on = 0;
		if (length >= 14 && length <= RTL_QM_DATA_BYTES - header) {
			/* Both8B and16B NI headers put the first16 Ethernet bytes
			 * within one cache line. Invalidate on every BID admission;
			 * writes and extended protocol parsing keep the DDR alias. */
			__asm__ volatile("cache 0x11, 0(%0); sync"
				:: "r"((u32)prefix_read & ~31U) : "memory");
			u32 low = prefix_read[0];
			u32 mc = 0;
			if ((low & 1) && mailbox[RTL_AX_MC_ENABLE]) {
				/* Commit the preceding unicast batch before the
				 * fanout inspects queue limits or appends copies.
				 */
				if (grouped) {
					queued += grouped;
					ni_enqueue(mailbox, memory, group, head, tail,
						   grouped, group_bytes, (u32)now, group_ack);
					grouped = 0; group_bytes = 0; group_ack = 0;
				}
				mc = ni_mc_receive(mailbox, memory, buffer, ethernet,
						   length, header, now, total_limit);
			}
			if (mc) {
				if (mc == 1) {
					if (drop_tail) *(u32 *)uncached(drop_tail) = buffer;
					else drop_head = buffer;
					drop_tail = buffer;
				} else {
					queued += mc - 1;
				}
				consumer = (consumer + 8) & mask;
				if (fence && consumer == target) crossed = 1;
				continue;
			}
			ether0 = low;
			ether1 = prefix_read[1];
			u32 high = ether1 & 65535;
			/* Cache only this batch's destination; admission can be revoked
			 * asynchronously and must still be checked for every packet. */
			if (cached_peer && low == cached_low && high == cached_high &&
			    wid == cached_wid &&
			    *(volatile u32 *)(memory + NI_PEER_ROUTE + cached_peer * 4)) {
				macid = cached_peer; qos = cached_qos; amsdu_on = cached_amsdu;
				if (cached_a4_src == 1) mailbox[RTL_AX_TX_A4_WID_HITS]++;
				else if (cached_a4_src == 2) mailbox[RTL_AX_TX_A4_DB_HITS]++;
			} else {
				u32 a4_src = 0;
				if (wid) {
					u32 wid_macid = *(volatile u32 *)(memory + RTL_AX_TX_WIFI_A4_MACID + wid * 4);
					if (wid_macid && wid_macid < 128 &&
					    *(volatile u32 *)(memory + NI_PEER_ROUTE + wid_macid * 4)) {
						macid = wid_macid;
						a4_src = 1;
						mailbox[RTL_AX_TX_A4_WID_HITS]++;
						a4_db_tx_touch(memory, low, high);
					}
				}
				if (!macid) {
					u32 client_macid = 0;
				lookup_active:
					for (u32 w = 0; w < 4 && !macid; w++) {
						u32 bits = active_peers[w];
						if (!bits) continue;
						u32 base = w << 5;
						for (u32 b = 0; bits; ) {
							if (!(bits & 0xffU)) { bits >>= 8; b += 8; continue; }
							if (bits & 1U) {
								u32 peer = base + b;
								u32 route = *(volatile u32 *)(memory + NI_PEER_ROUTE + peer * 4);
								if (!route) {
									active_peers[w] &= ~BIT(b);
								} else if (*(u32 *)(memory + 0xd000 + peer * 32 + 16) & BIT(23)) {
									u32 sta_wid = (route >> 8) & 63;
									if (!sta_wid && states_dma) {
										u32 cfg = *(volatile u32 *)uncached(states_dma + 0x10000 + peer * 4);
										if (cfg & BIT(31)) sta_wid = (cfg >> 8) & 63;
									}
									if ((!wid || !sta_wid || wid == sta_wid) && !client_macid)
										client_macid = peer;
								} else if (((*(u32 *)(memory + 0xd000 + peer * 32 + 8) >> 16) & 63) < 30) {
									const u32 *address = (const void *)(memory + 0xe400 + peer * 8);
									if (address[0] == low && (address[1] & 65535) == high) {
										macid = peer; break;
									}
								}
							}
							bits >>= 1; b++;
						}
					}
					if (!macid) {
						u32 db_macid = a4_db_tx_lookup(memory, low, high);
						if (db_macid && db_macid < 128 &&
						    *(volatile u32 *)(memory + NI_PEER_ROUTE + db_macid * 4)) {
							macid = db_macid;
							a4_src = 2;
							mailbox[RTL_AX_TX_A4_DB_HITS]++;
						}
					}
					if (!macid && !scanned_all) {
						u32 new_peers = 0;
						for (u32 peer = 1; peer < 128; peer++) {
							u32 bit = BIT(peer & 31);
							if (*(volatile u32 *)(memory + NI_PEER_ROUTE + peer * 4)) {
								if (!(active_peers[peer >> 5] & bit)) {
									active_peers[peer >> 5] |= bit;
									new_peers = 1;
								}
							} else {
								active_peers[peer >> 5] &= ~bit;
							}
						}
						scanned_all = 1;
						if (new_peers) {
							client_macid = 0;
							goto lookup_active;
						}
					}
					/* Fall back to a routed STA VIF only when no local AP peer matched. */
					if (!macid) macid = client_macid;
				}
				/* QoS header shape is fixed for this admitted association.
				 * ARM withdraws and drains the peer before MACID reuse;
				 * authorization remains checked on every cache hit. */
				if (macid) {
					u32 hl = (*(u32 *)(memory + 0xd000 + macid * 32 + 8) >> 16) & 63;
					qos = hl == 26 || hl == 32;
					amsdu_on = !!*(u32 *)(memory + RTL_AX_TX_PEER_AMSDU + macid * 4);
				}
				cached_peer = macid; cached_low = low; cached_high = high;
				cached_wid = wid; cached_qos = qos; cached_a4_src = a4_src;
				cached_amsdu = amsdu_on;
			}
		}
		if (!macid) {
			mailbox[128] = descriptor; mailbox[129] = entry[1];
			mailbox[130] = length; mailbox[131] = header;
			mailbox[132] = big_word(ethernet); mailbox[133] = big_word(ethernet + 4);
			mailbox[40]++;
			if (drop_tail) *(u32 *)uncached(drop_tail) = buffer;
			else drop_head = buffer;
			drop_tail = buffer;
			consumer = (consumer + 8) & mask;
			if (fence && consumer == target) crossed = 1;
			continue;
		}
		/* FE's generic action has COS0. The original Wi-Fi OS entry
		 * classifies the Ethernet payload again before TXSC enqueue. */
		u32 ether2 = prefix_read[2];
		/* Only the EtherType bytes exist in a 14/15-byte frame. */
		u32 ether3 = length >= 16 ? prefix_read[3] :
			ethernet[12] | (u32)ethernet[13] << 8;
		tid = 0;
		if (qos) {
			if (force_tid & RTL_AX_PE_FORCE_TID_EN) {
				tid = force_tid & RTL_AX_PE_FORCE_TID_MASK;
			} else if (length >= 16) {
				u32 type = ether3 & 65535;
				if (type == 8 || type == 0xdd86) {
					u32 up = type == 8 ? ether3 >> 29 : (ether3 >> 17) & 7;
					u32 map = tid_map ? tid_map : RTL_AX_PE_TID_MAP_DEFAULT;
					tid = (map >> (up * 4)) & 7U;
				} else tid = rtl_ax_ethernet_tid_map(ethernet, length, tid_map, 0);
			}
		}
		u32 tcp_ack = 0;
		if (tcp_ack_opt && length >= 54 && length <= 128) {
			u32 type = ether3 & 65535;
			if ((type == 8 || type == 0xdd86) &&
			    ni_is_pure_tcp_ack(ethernet, length, type, tcp_ack_opt)) {
				tcp_ack = 1;
				if (qos && (tcp_ack_opt & RTL_AX_PE_TCP_ACK_TID_BOOST))
					tid = (tcp_ack_opt >> RTL_AX_PE_TCP_ACK_TID_SHIFT) &
					      RTL_AX_PE_TCP_ACK_TID_MASK;
			}
		}
		u32 queue = macid * 8 + tid;
		/* Link BIDs locally; update the shared peer/TID counts once per group. */
		if (grouped && queue != group) {
			queued += grouped;
			ni_enqueue(mailbox, memory, group, head, tail, grouped, group_bytes, (u32)now, group_ack);
			grouped = 0; group_bytes = 0; group_ack = 0;
		}
		/* Bound sleeping, quota-limited, and uncontended awake queues so
		 * stalled/throttled peers cannot exhaust the radio's EQ pool.
		 * Chain dropped BIDs into RTL_AX_NI_DISCARD without aborting the
		 * batch so higher-priority ACs and other peers stay admitted. */
		{
			u32 asleep = *(u32 *)(memory + 0xe800 + macid * 16);
			u32 peer_queued = *(u32 *)(memory + NI_PEER_QUEUED + macid * 4) + grouped;
			u32 drop_reason = 0;
			if (asleep) {
				if (peer_queued >= ps_peer_limit ||
				    queued + grouped >= total_limit - (total_limit >> 2))
					drop_reason = 1;
			} else {
				u32 tid_queued = *(u32 *)(memory + NI_TID_QUEUED + queue * 4) + grouped;
				u32 quota = *(volatile u32 *)(memory + RTL_AX_TX_WMM_QUOTA);
				u32 ac_index = macid * 4 + pe_tid_ac(tid);
				if (quota && tid_queued >= wmm_thresh &&
				    *(u32 *)(memory + RTL_AX_TX_NI_AC_PENDING + ac_index * 4) +
				    *(volatile u32 *)(memory + RTL_AX_TX_ARM_AC_PENDING + ac_index * 4) >= quota)
					drop_reason = 2;
				else if (tid_queued >= tid_limit ||
					 queued + grouped >= total_limit)
					drop_reason = 3;
			}
			if (drop_reason) {
				if (grouped) {
					queued += grouped;
					ni_enqueue(mailbox, memory, group, head, tail,
						   grouped, group_bytes, (u32)now, group_ack);
					grouped = 0; group_bytes = 0; group_ack = 0;
				}
				if (drop_tail) *(u32 *)uncached(drop_tail) = buffer;
				else drop_head = buffer;
				drop_tail = buffer;
				if (drop_reason == 2)
					(*(u32 *)(memory + RTL_AX_TX_WMM_QUOTA + 4))++;
				else
					mailbox[63]++;
				pe_log_mb(mailbox, RTL_PE_LOG_EV_SWQ_DROP, drop_reason, macid,
					  tid | (queued << 8), peer_queued);
				consumer = (consumer + 8) & mask;
				if (fence && consumer == target) crossed = 1;
				continue;
			}
		}
		{
			u32 low = ether1 >> 16 | ether2 << 16;
			u32 high = ether2 >> 16 | ether3 << 16;
			if (flow_packets && (macid != flow_peer || low != flow_low || high != flow_high)) {
				rtl_ax_traffic_flow_hit((void *)(memory + RTL_AX_TX_PEER_FLOWS + flow_peer * 256),
					flow_low, flow_high, now, flow_packets);
				flow_packets = 0;
			}
			flow_peer = macid; flow_low = low; flow_high = high; flow_packets++;
		}
		/* Reuse words already read for peer and flow classification. Skip
		 * A-MSDU prefix writes when A-MSDU is disabled for this peer. */
		u32 prefix_flag = 0;
		if (amsdu_on && length > 1000) {
			u32 *prefix = (void *)(ethernet - 8), body = length - 6;
			prefix[0] = ether0; prefix[1] = ether1; prefix[2] = ether2;
			prefix[3] = 0xaaaa0000U | (body & 255) << 8 | body >> 8;
			prefix[4] = 3;
			prefix_flag = NI_PREFIX_READY;
		}
		u32 ack_flag = (tcp_ack && (tcp_ack_opt & RTL_AX_PE_TCP_ACK_BYPASS)) ? NI_TCP_ACK : 0;
		if (ack_flag) {
			((volatile struct rtl_ax_pe_prof *)(memory + RTL_AX_PE_PROF))->pe1.tcp_ack_fast_hits++;
			group_ack = 1;
		}
		u32 *waiting = uncached(buffer);
		/* The queue link becomes the MPDU ownership chain when selected. */
		waiting[1] = (length & 0xffffU) | (header << 16) | prefix_flag | ack_flag;
		waiting[2] = now; waiting[3] = now >> 32;
		if (grouped) *(u32 *)uncached(tail) = buffer;
		else { head = buffer; group = queue; }
		tail = buffer; grouped++; group_bytes += length;
		consumer = (consumer + 8) & mask;
		if (fence && consumer == target) crossed = 1;
	}
	if (grouped) ni_enqueue(mailbox, memory, group, head, tail, grouped, group_bytes, (u32)now, group_ack);
	if (drop_head) {
		u32 id = RTL_AX_NI_DISCARD;
		u32 *owners = (void *)(memory + RTL_AX_NI_OWNERS);
		*(u32 *)uncached(drop_tail) = 0;
		owners[id * 2] = drop_head;
		owners[id * 2 + 1] = BIT(31);
		mailbox[30]++;
		mailbox[47] = id + 1;
	}
	if (flow_packets)
		rtl_ax_traffic_flow_hit((void *)(memory + RTL_AX_TX_PEER_FLOWS + flow_peer * 256),
			flow_low, flow_high, now, flow_packets);
	consumers[cos] = consumer; mailbox[26] = consumers[0];
	sync(); ni[mailbox[115] / 4 + cos] = consumer;
	/* A batch may pass the cutoff. Publish its queues and RD before ACK. */
	if (crossed) { sync(); mailbox[171] &= ~BIT(cos); }
	return count;
}


/* ARM publishes the generation and TID flags as one versioned command. */
static u32 __attribute__((section(".rxq"), noinline)) ni_ps_grant(
	u8 *memory, u32 macid, u32 *generation, u32 *flags, u32 *command)
{
	volatile u32 *version = (void *)(memory + RTL_AX_NI_PS_VERSION + macid * 4);
	volatile u32 *ps = (void *)(memory + 0xe800 + macid * 16);
	u32 before = *version;
	if (before & 1) return 0;
	/* An acknowledged command has no unconsumed grant content. Selection
	 * still samples sleep and validates this version before taking ownership. */
	if (before == ps[2]) {
		*generation = 0; *flags = 0; *command = before;
		return 1;
	}
	sync();
	*generation = ps[1]; *flags = ps[3]; *command = before;
	sync();
	return before == *version;
}

/* Strict IEEE 802.11e AC priority order (7, 6, 5, 4, 3, 0, 2, 1), 0 .rodata. */
static inline u32 ni_ps_pick_tid(u32 eligible)
{
	if (eligible & 0xc0U) return (eligible & BIT(7)) ? 7U : 6U;
	if (eligible & 0x30U) return (eligible & BIT(5)) ? 5U : 4U;
	if (eligible & 0x09U) return (eligible & BIT(3)) ? 3U : 0U;
	return (eligible & BIT(2)) ? 2U : 1U;
}

static void __attribute__((section(".rxq"), noinline, minsize)) ni_ps_scan(volatile u32 *mailbox, u8 *memory)
{
	/* A late grant also needs service when the entire NI queue is empty. */
	u32 macid = mailbox[RTL_AX_NI_PS_SCAN] + 1, generation, flags, command;
	if (macid == 128) macid = 1;
	mailbox[RTL_AX_NI_PS_SCAN] = macid;
	volatile u32 *version = (void *)(memory + RTL_AX_NI_PS_VERSION + macid * 4);
	volatile u32 *ack = (void *)(memory + 0xe800 + macid * 16 + 8);
	/* No command content is consumed on this path. A new publication
	 * is acquired by ni_ps_grant here or on the next scan. */
	if (*version == *ack) return;
	if (!ni_ps_grant(memory, macid, &generation, &flags, &command)) return;
	volatile u32 *ps = (void *)(memory + 0xe800 + macid * 16);
	if (command == ps[2]) return;
	for (u32 tid = 0; tid < 8; tid++)
		if ((flags >> 16 & BIT(tid)) &&
		    *(u32 *)(memory + NI_TID_QUEUED + (macid * 8 + tid) * 4)) return;
	ps[2] = command;
	*(volatile u32 *)(memory + RTL_AX_NI_PS_GRANT_STATE + macid * 8) = 0;
	if (generation) {
		volatile u32 *record = (void *)(memory + RTL_AX_NI_PS_CANCEL + macid * 8);
		record[0] = generation;
		sync(); record[1]++;
		mailbox[65]++;
		sync();
		pe_event(mailbox);
		pe_log_mb(mailbox, RTL_PE_LOG_EV_PS_EOSP, 0, macid, generation, flags);
	}
}

static u32 __attribute__((section(".rxq"), noinline)) ni_select(volatile u32 *mailbox, u8 *memory, u32 *request)
{
	if (!mailbox[38]) return 0;
	volatile u32 *owners = (void *)(memory + RTL_AX_NI_OWNERS);
	u32 *next_peer = (void *)(pe_cached(memory) + NI_PEER_NEXT), *prev_peer = (void *)(pe_cached(memory) + NI_PEER_PREV);
	u32 first = mailbox[170], node = first, sampled = 0;
	u64 now = 0;
	do {
		u32 macid = node - 1;
		volatile u32 *ps = (void *)(memory + 0xe800 + macid * 16);
		u32 retired = !macid || (mailbox[62] == 128 || mailbox[62] == macid) ||
			!*(volatile u32 *)(memory + NI_PEER_ROUTE + macid * 4);
		u32 *active = (void *)(pe_cached(memory) + NI_TID_ACTIVE + macid * 4), tids = *active;
		u32 generation = 0, grant_flags = 0, command = 0;
		if (!retired && !ni_ps_grant(memory, macid, &generation, &grant_flags, &command)) {
			node = next_peer[macid]; continue;
		}
		u32 ps_eligible = (!retired && ps[0] && command != ps[2]) ?
			(tids & ((grant_flags >> 16) & 0xffU)) : 0;
		u32 tid = ps_eligible ? ni_ps_pick_tid(ps_eligible) : mailbox[112];
		/* Rotate the active set so tid is tested first; for an active PS grant
		 * with eligible TIDs, tid is the highest-priority IEEE 802.11e TID. */
		for (tids = (tids >> tid | tids << (8 - tid)) & 255; tids;
		     tids >>= 1, tid = (tid + 1) & 7) {
			if (!(tids & 1)) continue;
			u32 *head = (void *)(pe_cached(memory) + NI_TID_HEAD + (macid * 8 + tid) * 4);
			u32 buffer = *head, *waiting = uncached(buffer);
			u32 asleep = ps[0];
			if (!retired && asleep && !sampled) { now = ni_tsf(mailbox); sampled = 1; }
			u32 discard = retired || (asleep &&
				now - ((u64)waiting[3] << 32 | waiting[2]) >=
				(u64)*(u32 *)(memory + RTL_AX_NI_PS_TIMEOUT + macid * 4) * 1000000);
			u32 m2u = waiting[1] & NI_M2U;
			if (m2u && (asleep || !rtl_ax_mc_current(memory, waiting[4]) ||
				    mailbox[78])) discard = 1;
			if (discard && mailbox[47]) continue;
			if (!discard && (!ni_owner_available(memory) ||
			    (asleep && (command == ps[2] || !((grant_flags >> 16) & BIT(tid)))))) continue;
			u32 ac_index = macid * 4 + pe_tid_ac(tid);
			if (!discard && !asleep) {
				u32 quota = *(volatile u32 *)(memory + RTL_AX_TX_WMM_QUOTA);
				if (quota &&
				    *(u32 *)(memory + RTL_AX_TX_NI_AC_PENDING + ac_index * 4) +
				    *(volatile u32 *)(memory + RTL_AX_TX_ARM_AC_PENDING + ac_index * 4) >= quota)
					continue;
			}
			u32 queue = macid * 8 + tid;
			u32 *batch = (void *)(memory + RTL_AX_TX_AMSDU_QUEUES + queue * 16);
			u32 policy = *(u32 *)(memory + RTL_AX_TX_PEER_AMSDU + macid * 4);
			u32 num = policy >> 16 & 255;
			if (!discard && !m2u && !asleep && num) {
				u32 count = *(u32 *)(memory + NI_TID_QUEUED + queue * 4);
				if (!batch[3] && !(waiting[1] & NI_TCP_ACK) &&
				    !rtl_ax_amsdu_queue_ready(policy, count, batch[0])) {
					const volatile struct rtl_ax_pe_mib *mib =
						(const volatile struct rtl_ax_pe_mib *)(memory + RTL_AX_PE_MIB);
					u32 stamp = *(volatile u32 *)(mailbox[2] + 0xc438);
					if (!batch[2] || (u32)(stamp - batch[1]) <
					    rtl_ax_amsdu_queue_timeout_mib(policy,
						mib->amsdu_timeout_us, mib->amsdu_short_timeout_us))
						continue;
					/* Keep expired tail frames eligible until the queue drains. */
				}
				if (policy & RTL_AX_AMSDU_BATCH) batch[3] = 1;
			}
			/* Retain the admitted sleep decision for this in-flight frame;
			 * a later transition cannot create or consume another PS grant. */
			if (!discard && command != *(volatile u32 *)(memory + RTL_AX_NI_PS_VERSION + macid * 4)) continue;
			/* Snapshot the protected AP template before taking ownership.
			 * A revoked generation cannot follow a reused MACID.
			 */
			const u32 *peer = (void *)(memory + 0xd000 + macid * 32);
			u32 peer_flags = peer[4], key = peer[5];
			/* Belt-and-suspenders: never emit plaintext if encryption is required. */
			if (!discard && (key & RTL_AX_TX_KEY_REQUIRED) && !(peer_flags & BIT(16)))
				discard = 1;
			if (discard && mailbox[47]) continue;
			if (m2u) {
				sync();
				if ((peer_flags >> 24) != macid ||
				    (peer_flags & (BIT(16) | BIT(23))) != BIT(16) ||
				    (((peer[2] >> 16) & 63) >= 30) ||
				    !rtl_ax_mc_current(memory, waiting[4]))
					discard = 1;
				if (discard && mailbox[47]) continue;
				if (discard) mailbox[RTL_AX_MC_REVOKED]++;
			}
			u32 id = discard ? RTL_AX_NI_DISCARD : ni_owner(memory), frames = 1;
			u32 tail_buffer = buffer, next_buffer = waiting[0], selected_bytes = waiting[1] & 65535;
			u32 details = macid << 8 | ((key >> 16) & 127) << 17 | BIT(15);
			owners[id * 2] = buffer;
			owners[id * 2 + 1] = details;
			*(u32 *)(pe_cached(memory) + RTL_AX_NI_TIDS + id * 4) = tid;
			if (discard) {
				owners[id * 2 + 1] |= BIT(31);
				mailbox[47] = id + 1; mailbox[63]++;
				*(volatile u32 *)(memory + RTL_AX_NI_PS_GRANT_STATE + macid * 8) = 0;
			} else {
				u32 metadata = waiting[1], length = metadata & 65535;
				/* Owner and channel are selected locally. Copy only live template
				 * fields; fixed assignments expose their reuse to the compiler. */
				request[2] = peer[2]; request[3] = peer[3];
				request[4] = peer_flags; request[5] = key;
				request[6] = peer[6]; request[7] = peer[7];
				request[0] = RTL_AX_NI_ID_BASE + id; request[1] = pe_tid_ac(tid);
				request[2] = BIT(24) | (request[2] & 0x3f0000) | (length + ((request[2] >> 16) & 63) + 8 - 14);
				request[4] = (request[4] & ~0x1fffU) | tid | pe_tid_indicator(tid) << 12;
				request[5] = (request[5] & ~255U) | *(u32 *)(memory + NI_PEER_BA + (macid * 8 + tid) * 4);
				request[8] = buffer + RTL_QM_HEADROOM + ((metadata >> 16) & 255);
				request[9] = length | (metadata & (NI_PREFIX_READY | NI_M2U | NI_TCP_ACK));
				if (m2u) request[10] = waiting[4];
				u32 caps = *(u32 *)(memory + 0xe200 + macid * 4);
				if (caps & BIT(17)) request[3] |= BIT(20);
				if (asleep) {
					volatile u32 *gstate = (void *)(memory +
							       RTL_AX_NI_PS_GRANT_STATE +
							       macid * 8);
					u32 rem;
					if (gstate[0] == command) {
						rem = gstate[1];
					} else {
						rem = (grant_flags >> 8) & 0x3fU;
						if (!rem) rem = 1U;
						gstate[0] = command;
					}
					u32 avail = (grant_flags >> 16) & 0xffU;
					u32 more_eligible = (next_buffer != 0) ||
						(((*active) & avail & ~BIT(tid)) != 0);
					if (rem) rem--;
					gstate[1] = rem;
					u32 is_last = !rem || !more_eligible;
					request[4] |= (more_eligible || (grant_flags & 2) ? BIT(19) : 0) |
						((grant_flags & 1) && is_last ? BIT(20) : 0);
					request[5] &= ~255U;
					if (is_last) {
						request[9] |= NI_PS_LAST;
						owners[id * 2 + 1] |= BIT(16);
						*(u32 *)(memory + RTL_AX_NI_GENERATIONS + id * 4) = generation;
						ps[2] = command;
						gstate[0] = 0;
						gstate[1] = 0;
					}
					mailbox[39]++;
					pe_log_mb(mailbox, RTL_PE_LOG_EV_PS_GRANT, tid, macid,
						  generation, (rem << 16) | (is_last << 8) | more_eligible);
				} else {
					if (ps[2] != command) {
						ps[2] = command;
						*(volatile u32 *)(memory + RTL_AX_NI_PS_GRANT_STATE + macid * 8) = 0;
					}
					u32 next = next_buffer, body = length + 8;
					u32 size = policy & 65535, max_big = num;
					u32 selected = length, big = length > 1000;
					u32 hdr_len = (request[2] >> 16) & 63;
					if (!m2u && (hdr_len == 26 || hdr_len == 32) &&
					    !(request[3] & BIT(19))) {
						u32 max_frames = rtl_ax_amsdu_queue_max_subframes(policy);
						while (next && frames < max_frames) {
							u32 *part = uncached(next), pad = (0U - body) & 3;
							u32 next_metadata = part[1], next_length = next_metadata & 65535;
							if ((next_metadata & NI_M2U) || selected + next_length > size ||
							    body + pad + next_length + 8 > (caps >> 18) ||
							    (big == max_big && next_length > 1000)) break;
							selected += next_length; selected_bytes += next_length; big += next_length > 1000;
							request[8 + frames * 2] = next + RTL_QM_HEADROOM + ((next_metadata >> 16) & 255);
							request[9 + frames * 2] = next_length | (next_metadata & NI_PREFIX_READY);
							if (next_metadata & NI_TCP_ACK) request[9] |= NI_TCP_ACK;
							body += pad + next_length + 8;
							tail_buffer = next; next = part[0]; frames++;
						}
					}
					if (frames > 1) {
						request[4] |= BIT(21);
						request[2] = frames << 24 | hdr_len << 16 | (hdr_len + body);
						next_buffer = next;
					}
				}
			}
			if (!discard)
				(*(u32 *)(memory + RTL_AX_TX_NI_AC_PENDING + ac_index * 4))++;
			/* Detach the existing FIFO prefix; no per-subframe relinking. */
			*(u32 *)uncached(tail_buffer) = 0;
			*head = next_buffer;
			mailbox[112] = (tid + 1) & 7;
			if (!*head) {
				*(u32 *)(pe_cached(memory) + NI_TID_TAIL + (macid * 8 + tid) * 4) = 0;
				*active &= ~BIT(tid);
			}
			u32 *queued = (void *)(memory + NI_PEER_QUEUED + macid * 4);
			/* Admission counts WPs, not the number of gathered MSDUs. */
			*queued -= frames; mailbox[38] -= frames; mailbox[30]++;
			(*(u32 *)(memory + NI_TID_QUEUED + queue * 4)) -= frames;
			batch[0] -= selected_bytes;
			if (!(policy & RTL_AX_AMSDU_BATCH) || !num ||
			    *(u32 *)(memory + NI_TID_QUEUED + queue * 4) < num ||
			    discard || asleep) batch[3] = 0;
			if (!*head) batch[1] = batch[2] = 0;
			mailbox[170] = next_peer[macid];
			if (!*queued) {
				if (next_peer[macid] == node) mailbox[170] = 0;
				else {
					next_peer[prev_peer[macid] - 1] = next_peer[macid];
					prev_peer[next_peer[macid] - 1] = prev_peer[macid];
				}
			}
			ni_peer_event(mailbox, memory, macid);
			if (discard && mailbox[78]) pe_event(mailbox);
			if (!discard) {
				(*(u32 *)(memory + 0x17000 + macid * 4)) += frames;
				(*(u32 *)(memory + 0x17200 + macid * 4)) |= BIT(tid);
				return frames;
			}
			return 0;
		}
		node = next_peer[macid];
	} while (node != first);
	return 0;
}
