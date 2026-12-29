/* SPDX-License-Identifier: GPL-2.0-only */
#define RX_STATUS RTL_AX_RX_WORK_STATUS
#define RX_SLOW_RING RTL_AX_RX_ARM_RING
#define RX_PEER_CONFIG 0x10000
#define RX_ARM_DONE BIT(30)
#define RX_NI_PENDING BIT(31)
#define RX_MPDU_BATCH 32
/* Transient return value only; never stored as payload ownership. */
#define RX_NI_BUSY BIT(29)
/* Non-overlapping reorder hint tag stored in RX_STATUS[28] (bits 19:12=read, 11:0=seq). */
#define RX_REORDER_HINT BIT(28)

static inline struct rtl_ax_rx_reorder_hdr *rx_reorder_hdr(u8 *memory)
{
	return (void *)(pe_cached(memory) + RTL_AX_RX_REORDER_STATE);
}

static inline struct rtl_ax_rx_reorder_stream *rx_reorder_streams(u8 *memory)
{
	return (void *)(pe_cached(memory) + RTL_AX_RX_REORDER_STATE +
			sizeof(struct rtl_ax_rx_reorder_hdr));
}

static inline struct rtl_ax_rx_reorder_ni_entry *rx_reorder_ni_q(u8 *memory)
{
	return (void *)(pe_cached(memory) + RTL_AX_RX_REORDER_NI_Q);
}

static inline volatile struct rtl_ax_rx_reorder_stats *rx_reorder_stats(u8 *memory)
{
	return (void *)(memory + RTL_AX_RX_REORDER_STATS);
}

static void __attribute__((section(".entry_tail"), noinline)) rx_idle_put(volatile u32 *mailbox, u8 *memory, u32 id,
	const u32 *addresses, u32 *last_cleared)
{
	u32 count = mailbox[RTL_AX_RX_IDLE_COUNT];
	u32 dma = addresses[id];
	*(volatile u32 *)uncached(dma) = 0;
	*last_cleared = dma;
	*(u32 *)(pe_cached(memory) + RTL_AX_RX_IDLE_IDS + count * 4) = id;
	mailbox[RTL_AX_RX_IDLE_COUNT] = count + 1;
}

static void __attribute__((section(".rxq"), noinline, minsize)) rx_idle_put_sync(
	volatile u32 *mailbox, u8 *memory, u32 id, const u32 *addresses)
{
	u32 last_cleared = 0;
	rx_idle_put(mailbox, memory, id, addresses, &last_cleared);
	if (last_cleared) {
		(void)*(volatile u32 *)uncached(last_cleared);
		sync();
	}
}

static void __attribute__((noinline)) rx_buffer_recycle(volatile u32 *mailbox, u8 *memory,
	const u32 *addresses, u32 *last_cleared)
{
	u32 *held = (void *)(pe_cached(memory) + RTL_AX_RX_NI_TAIL);
#pragma clang loop unroll(disable)
	for (u32 i = 0; i < 2; i++) {
		if (!held[i * 2]) continue;
		/* Stock NI completion retains the last two consumed descriptors. */
		if ((int)((mailbox[91] - held[i * 2 + 1] - 2) << 1) < 0) continue;
		rx_idle_put(mailbox, memory, held[i * 2] - 1, addresses, last_cleared);
		held[i * 2] = 0;
	}
}

static void __attribute__((noinline, minsize)) rx_reorder_ni_recycle(
	volatile u32 *mailbox, u8 *memory, const u32 *addresses, u32 *last_cleared)
{
	struct rtl_ax_rx_reorder_hdr *hdr = rx_reorder_hdr(memory);
	u32 head = hdr->ni_q_head, tail = hdr->ni_q_tail;
	if (head == tail) return;
	struct rtl_ax_rx_reorder_ni_entry *q = rx_reorder_ni_q(memory);
	u32 ni_read = mailbox[91];
	while (head != tail) {
		struct rtl_ax_rx_reorder_ni_entry *e = &q[head & RTL_AX_RX_REORDER_NI_MASK];
		if ((int)((ni_read - e->ni_end - 2) << 1) < 0) break;
		rx_idle_put(mailbox, memory, e->id, addresses, last_cleared);
		head++;
	}
	if (head != hdr->ni_q_head) {
		hdr->ni_q_head = head;
		rx_reorder_stats(memory)->ni_pending = tail - head;
	}
}

static void __attribute__((noinline)) rx_work_recycle(volatile u32 *mailbox, u8 *memory,
	const u32 *addresses, u32 *last_cleared)
{
	u32 read = mailbox[RTL_AX_RX_WORK_READ];
	u32 process = mailbox[RTL_AX_RX_WORK_PROCESS], ni_read = mailbox[91];
	while (read != process) {
		/* Acquire ARM completion before returning a payload to RXQ. */
		sync();
		u32 *status = (void *)(memory + RX_STATUS + read * 4);
		u32 owner = *status;
		u32 id = *(u32 *)(memory + RTL_AX_RX_WORK_IDS + read * 4) & ~RTL_AX_RX_WORK_OLD;
		if (owner & RX_NI_PENDING) {
			u32 end = owner & ~RX_NI_PENDING;
			if ((int)((ni_read - end) << 1) < 0) break;
			if ((int)((ni_read - end - 2) << 1) < 0) {
				u32 *held = (void *)(pe_cached(memory) + RTL_AX_RX_NI_TAIL);
				if (held[0] && held[2]) break;
				u32 index = held[0] ? 1 : 0;
				held[index * 2] = id + 1;
				held[index * 2 + 1] = end;
			} else rx_idle_put(mailbox, memory, id, addresses, last_cleared);
		} else if (owner == RTL_AX_RX_REORDER_HELD) {
			/* Payload ownership moved to PE0 reorder ring; do not idle_put. */
		} else {
			if (!(owner & RX_ARM_DONE)) break;
			rx_idle_put(mailbox, memory, id, addresses, last_cleared);
		}
		*status = 0;
		read = (read + 1) & 255;
	}
	mailbox[RTL_AX_RX_WORK_READ] = read;
}

static inline u8 *__attribute__((always_inline)) rx_prefix(u32 *out, const u8 *data, u32 words)
{
	/* Burst-read the small header via KSEG0 after invalidating stale lines;
	 * rx_ethernet_move() writes remain on KSEG1 uncached. */
	const u32 *in = (const void *)(((u32)data & ~0x20000000U) & ~3U);
	u32 start = (u32)in & ~31U;
	u32 end = ((u32)(in + words) - 1U) & ~31U;
	for (u32 line = start; line <= end; line += 32)
		__asm__ volatile("cache 0x11, 0(%0)" :: "r"(line) : "memory");
	sync();
#pragma clang loop unroll(full)
	for (u32 i = 0; i < words; i++) out[i] = in[i];
	return (u8 *)out + ((u32)data & 3);
}

/* Admission compares the staged WLAN prefix with eight-byte aligned
 * address records. Read each reference word once, ignoring record padding.
 * The staged prefix includes the two bytes after each six-byte address. */
static inline u32 __attribute__((always_inline)) rx_address_equal(const u8 *frame, const u32 *address)
{
	return ((const struct packed_word *)frame)->value == address[0] &&
		!((((const struct packed_word *)(frame + 4))->value ^ address[1]) & 0xffff);
}

static u32 __attribute__((section(".rxq"), noinline, minsize)) a4_db_rx_hit(
	u8 *tx_mem, const u8 *sa, u32 macid)
{
	return rtl_ax_a4_db_rx_hit(tx_mem, sa, macid);
}

static u32 __attribute__((section(".rxq"), noinline, minsize)) rx_frame(
	volatile u32 *mailbox, u8 *buffer, u8 **frame, u32 *length, u32 *station, u32 *prefix)
{
	u32 info = *(u32 *)buffer, wd = *(u32 *)(buffer + 4);
	u32 bytes = wd & 0x3fff, written = info & 0x3fff;
	u32 offset = 4 + (wd & BIT(31) ? 32 : 16) + ((wd >> 14) & 3) * 2 + ((wd >> 28) & 7) * 16;
	if (wd & BIT(23)) offset += 4;
	if ((wd >> 24 & 15) || (info & 0xc000) != 0xc000 ||
	    written > 12288 || offset + bytes > written || bytes < 54) return 0;
	if ((buffer[offset] & 0x0c) != 0x08) return 0;
	*length = 1;
	u32 crypto = *(u32 *)(buffer + 16);
	if (!(crypto & BIT(2)) || crypto & (BIT(1) | BIT(9) | BIT(10))) return 0;
	u8 *data = rx_prefix(prefix, buffer + offset, 12);
	u32 fc = data[0] | (u32)data[1] << 8;
	/* Check the DS direction against the admitted peer after MACID lookup. */
	if ((fc & 0x44ff) != 0x4088) return 0;
	if (data[22] & 15) return 0;
	u8 *memory = uncached(mailbox[187]);
	u8 *states = uncached(mailbox[106]);
	u32 macid = 128;
	/* Original RX WD5: MACID[23:16], address-CAM-valid[28]. */
	u32 wd5 = (wd & BIT(31)) ? *(u32 *)(buffer + 24) : 0;
	if (wd5 & BIT(28)) macid = (wd5 >> 16) & 255U;
	else for (u32 id = 1; id < 128; id++) {
		if (!(*(u32 *)(states + RX_PEER_CONFIG + id * 4) & BIT(31))) continue;
		u8 *address = memory + 0xe400 + id * 8;
		if (rx_address_equal(data + 10, (const u32 *)address)) { macid = id; break; }
	}
	if (macid >= 128) return 0;
	if (!*(volatile u32 *)(memory + 0x11a00 + macid * 4)) return 0;
	u32 config = *(u32 *)(states + RX_PEER_CONFIG + macid * 4);
	if (!(config & BIT(31))) return 0;
	u32 client = !!(*(u32 *)(memory + 0xd000 + macid * 32 + 16) & BIT(23));
	u32 a4 = !!(config & RTL_AX_RX_PEER_A4);
	u32 expected_ds = a4 ? 0x0300 : (client ? 0x0200 : 0x0100);
	if ((fc & 0x0300) != expected_ds) return 0;
	u8 *peer = memory + 0xe400 + macid * 8;
	const u32 *ap = (const u32 *)(memory + RTL_AX_TX_PEER_BSSID + macid * 8);
	u32 ap0 = ap[0], ap1 = ap[1];
	if (!(ap0 | (ap1 & 65535)) ||
	    ((const struct packed_word *)(data + 4))->value != ap0 ||
	    ((((const struct packed_word *)(data + 8))->value ^ ap1) & 0xffff) ||
	    !rx_address_equal(data + 10, (const u32 *)peer)) return 0;
	u32 qos_off = a4 ? 30 : 24;
	u32 header = (fc & 0x80 ? qos_off + 2 : qos_off) + ((fc & 0x8000) ? 4 : 0);
	/* mac80211 handles PS transitions and trigger-enabled U-APSD frames. */
	u32 sleeping = !!(fc & BIT(12));
	u32 old_sleeping = !!*(u32 *)(memory + 0xe800 + macid * 16);
	u32 trigger_tids = (config >> 16) & 255;
	if (!client && (sleeping != old_sleeping || (sleeping && (trigger_tids & BIT(data[qos_off] & 15))))) {
		mailbox[121]++;
		return 0;
	}
	if (data[header + 3] != (0x20 | (config & 3) << 6)) return 0;
	if (bytes < header + 28) return 0;
	*frame = buffer + offset; *length = bytes; *station = macid;
	return header;
}

static u32 __attribute__((section(".entry_tail"), noinline)) rx_protocol(const u8 *llc, u32 bytes)
{
	if (((const struct packed_word *)llc)->value != 0x0003aaaa) return 0;
	u32 type = ((const struct packed_word *)(llc + 4))->value;
	if (type == 0x00080000) return bytes >= 36 && llc[8] == 0x45 && (llc[17] == 6 || llc[17] == 17);
	return type == 0xdd860000 && bytes >= 56 && (llc[8] >> 4) == 6 && (llc[14] == 6 || llc[14] == 17);
}

/* RXBD shift and A-MSDU padding keep Ethernet headers halfword aligned.
 * Avoid split-word stores to uncached payload memory. Read all source words
 * first so the exact twelve-byte move also preserves overlapping headers. */
static inline void __attribute__((always_inline)) rx_ethernet_move(u8 *out, const u32 *in)
{
	u32 a = in[0], b = in[1], c = in[2];
	if (!((u32)out & 3)) {
		((u32 *)out)[0] = a; ((u32 *)out)[1] = b; ((u32 *)out)[2] = c;
	} else if (!((u32)out & 1)) {
		*(u16 *)out = a;
		*(u32 *)(out + 2) = (a >> 16) | (b << 16);
		*(u32 *)(out + 6) = (b >> 16) | (c << 16);
		*(u16 *)(out + 10) = c >> 16;
	} else {
		unaligned_word(out, a); unaligned_word(out + 4, b);
		unaligned_word(out + 8, c);
	}
}

static u32 __attribute__((section(".rxq"), noinline)) rx_cpu_epp_peak(volatile u32 *ni)
{
	u32 peak = 0;
	/* STATUS0 carries 4 x 8 COS non-empty bits for ARM CPU0..3. */
	u32 active = ni[0x659c / 4];
#pragma clang loop unroll(disable)
	for (u32 voq = 0; active; voq++, active >>= 1) {
		if (!(active & 1)) continue;
		/* Read RDPTR before WRPTR so concurrent ARM pops cannot make
		 * (wr - rd) underflow to ~511, and double-check STATUS0 before
		 * treating wr == rd as full rather than newly drained. */
		u32 rd = ni[0x7100 / 4 + voq];
		u32 wr = ni[0x7000 / 4 + voq];
		u32 used = ((wr - rd) & RTL_QM_EPP_RING_MASK) / RTL_QM_COMMAND_BYTES;
		if (!used && (ni[0x659c / 4] & BIT(voq))) {
			u32 rd2 = ni[0x7100 / 4 + voq];
			u32 wr2 = ni[0x7000 / 4 + voq];
			used = ((wr2 - rd2) & RTL_QM_EPP_RING_MASK) / RTL_QM_COMMAND_BYTES;
			if (!used && rd2 == rd && wr2 == wr && (ni[0x659c / 4] & BIT(voq)))
				used = RTL_QM_EPP_ENTRIES;
		}
		if (used > peak) peak = used;
	}
	return peak;
}

static u32 __attribute__((section(".rxq"), noinline, minsize)) rx_epp_retry(
	volatile u32 *mailbox, volatile u32 *ni, u32 write, u32 frames, u32 epp_gate, u32 *epp_peak)
{
	volatile u32 *vp = (void *)mailbox[88];
	u32 read = mailbox[91];
	u32 completed = (vp[0x1c / 4] - read) & RTL_AX_NI_TX_MASK;

	if (!completed) return 0;
	read += completed;
	mailbox[91] = read;
	/* Sample EPP after VP completion. The batch snapshot can count
	 * consumed descriptors both in flight and in the published EPPs. */
	u32 peak = rx_cpu_epp_peak(ni);
	*epp_peak = peak;
	return peak + ((write - read) & RTL_AX_NI_TX_MASK) + frames <= epp_gate;
}

/* PE0 keeps the latest PN/SN for one TID locally until it publishes the
 * batch. ARM only sees complete records and their matching global count. */
struct rx_uplink_batch {
	volatile u32 *state;
	volatile u32 *config_slot;
	volatile u32 *rate_slot;
	u32 config, next, pn_low, pn_high, rx_wd1;
	u32 mpdus, msdus, rx_bytes, ni_bytes;
	u32 epp_peak;
	u32 drain_budget;
	u32 now_tsf;
	u32 fe_on;
	u32 uplink_on;
	u32 reorder_ring;
	u32 epp_gate;
};

static inline u32 rx_batch_tsf(volatile u32 *mailbox, struct rx_uplink_batch *batch)
{
	u32 t = batch->now_tsf;
	if (!t) {
		t = *(volatile u32 *)(mailbox[2] + 0xc438) | 1U;
		batch->now_tsf = t;
	}
	return t;
}

struct rx_ni_plan {
	u32 addresses[3];
	u32 range;
};

static inline u32 rx_fe_enabled(void)
{
	volatile u32 *ni = (void *)0xb0000000;
	return (ni[0x2300 / 4] & (BIT(31) | BIT(13))) == (BIT(31) | BIT(13)) &&
	       (ni[0x38c4 / 4] & BIT(31));
}

static void __attribute__((section(".rxq"), noinline)) rx_uplink_publish(
	volatile u32 *mailbox, struct rx_uplink_batch *batch)
{
	volatile u32 *state = batch->state;
	if (!state) return;

	/* Never resurrect stale PN / BIT(31) after ARM PTK rekey, BA stop, or STA remove. */
	sync();
	if (*batch->config_slot != batch->config || !(state[0] & BIT(31))) {
		batch->state = 0;
		return;
	}
	u32 generation = state[6] + 1, previous = state[3];
	u32 accepted = previous + batch->mpdus;
	state[6] = generation; sync();
	state[1] = batch->pn_low; state[2] = batch->pn_high;
	state[0] = BIT(31) | batch->next;
	state[3] = accepted; state[4] += batch->rx_bytes; state[5] += batch->msdus;
	*batch->rate_slot = batch->rx_wd1;
	sync(); state[6] = generation + 1;
	mailbox[96] += batch->msdus; mailbox[97] += batch->ni_bytes;
	if ((previous ^ accepted) & ~1023U) pe_event(mailbox);
	batch->state = 0;
}

static void __attribute__((section(".rxq"), noinline, minsize)) rx_uplink_publish_expected(
	volatile u32 *mailbox, u8 *memory, volatile u32 *state,
	volatile u32 *config_slot, u32 config, u32 next_seq,
	struct rx_uplink_batch *batch, u32 notify_event)
{
	if (batch->state == state) {
		batch->next = next_seq & 4095U;
		return;
	}
	rx_uplink_publish(mailbox, batch);
	sync();
	if (*config_slot != config || !(state[0] & BIT(31))) return;
	u32 generation = state[6] + 1;
	state[6] = generation; sync();
	state[0] = BIT(31) | (next_seq & 4095U);
	sync();
	state[6] = generation + 1;
	rx_reorder_stats(memory)->sync_gen++;
	if (notify_event) pe_event(mailbox);
}

/* A batch owns all newly prepared NI descriptors until this publication.
 * Its exit also publishes a short tail before waiting for ARM/NI/reorder. */
static void __attribute__((section(".rxq"), noinline)) rx_ni_publish(volatile u32 *mailbox)
{
	volatile u32 *vp = (void *)mailbox[88];
	if (!vp) return;
	/* Complete the posted DDR descriptor batch across AXI before ringing NI DMA_LSO. */
	u32 last = (mailbox[90] - 1) & RTL_AX_NI_TX_MASK;
	(void)*(volatile u32 *)uncached(mailbox[89] + last * 8 + 4);
	sync();
	vp[0x18 / 4] = mailbox[90] & RTL_AX_NI_TX_MASK;
	vp[0x68 / 4] = 1;
}

static u32 __attribute__((section(".rxq"), noinline)) rx_uplink_plan(
	volatile u32 *mailbox, u8 *tx_mem, const u8 *buffer, const u8 *wire,
	const u8 *frame, u32 header, u32 length, u32 macid, u32 ds, u32 amsdu,
	struct rx_ni_plan *plan)
{
	u32 sub_prefix[9];
	u32 a4 = ds == 3, client = ds == 2;
	const u8 *data = wire + header + 8;
	u32 body = length - header - 20;
	if (!amsdu) {
		/* LLC + IPv4 + UDP is 36 bytes (56 bytes for IPv6). */
		const u8 *destination = frame + (client ? 4 : 16);
		const u8 *sa = frame + (a4 ? 24 : client ? 16 : 10);
		if (body < 36 || body + 6 > 2048 || (destination[0] & 1) ||
		    !rx_protocol(rx_prefix(sub_prefix, data, 5), body)) return 0;
		if (a4 && ((sa[0] & 1) || mac_equal(sa, frame + 4) ||
		    !a4_db_rx_hit(tx_mem, sa, macid))) {
			mailbox[RTL_AX_RX_A4_MISS]++;
			return 0;
		}
		u8 *addresses = (u8 *)plan[0].addresses;
		header_copy(addresses, destination, 6);
		header_copy(addresses + 6, sa, 6);
		plan[0].range = (u32)(data - 6 - buffer) | (body + 6) << 16;
		return 1;
	}
	u32 offset = 0, frames = 0;
	while (offset < body) {
		if (body - offset < 50 || frames >= 63U) return 0;
		u8 *sub = rx_prefix(sub_prefix, data + offset, 9);
		u32 bytes = (u32)sub[12] << 8 | sub[13];
		if (bytes < 36 || bytes + 6 > 2048 || bytes > body - offset - 14 ||
		    (sub[0] & 1) || !rx_protocol(sub + 14, bytes)) return 0;
		if (a4) {
			if ((sub[6] & 1) || mac_equal(sub + 6, frame + 4) ||
			    !a4_db_rx_hit(tx_mem, sub + 6, macid)) {
				mailbox[RTL_AX_RX_A4_MISS]++;
				return 0;
			}
		} else if (client ? !mac_equal(sub, frame + 4) : !mac_equal(sub + 6, frame + 10)) {
			/* Three-address STA receives sources behind the AP, addressed to self. */
			return 0;
		}
		plan[frames].addresses[0] = ((const struct packed_word *)sub)->value;
		plan[frames].addresses[1] = ((const struct packed_word *)(sub + 4))->value;
		plan[frames].addresses[2] = ((const struct packed_word *)(sub + 8))->value;
		plan[frames].range = (u32)(data + offset + 8 - buffer) | (bytes + 6) << 16;
		frames++;
		offset += bytes + 14;
		if (offset != body) offset = (offset + 3) & ~3U;
	}
	return offset == body ? frames : 0;
}

static u32 __attribute__((section(".rxq"), noinline)) rx_uplink_emit(
	volatile u32 *mailbox, u8 *rx_mem, u8 *buffer, u32 buffer_dma,
	u32 length, u32 macid, volatile u32 *state, volatile u32 *config_slot,
	u32 iv3, u32 sequence, u32 pn_low, u32 pn_high, u32 amsdu, u32 a4,
	const struct rx_ni_plan *plan, u32 frames, struct rx_uplink_batch *batch)
{
	volatile u32 *ni = (void *)0xb0000000;
	/* Stock retains two completed descriptors and requires more than two
	 * free slots before each submission. */
	u32 write = mailbox[90], read = mailbox[91], released = mailbox[118];
	if (read - released > 2) mailbox[118] = released = read - 2;
	u32 available = (released - write - 1) & RTL_AX_NI_TX_MASK;
	if (available < frames + 2U) {
		volatile u32 *vp = (void *)mailbox[88];
		u32 completed = (vp[0x1c / 4] - read) & RTL_AX_NI_TX_MASK;
		if (completed) {
			read += completed;
			mailbox[91] = read;
			batch->epp_peak = ~0U;
			if (read - released > 2) mailbox[118] = released = read - 2;
			available = (released - write - 1) & RTL_AX_NI_TX_MASK;
		}
		if (available < frames + 2U) {
			mailbox[111]++;
			return RX_NI_BUSY;
		}
	}
	u32 epp_gate = batch->epp_gate;
	u32 inflight = (write - read) & RTL_AX_NI_TX_MASK;
	if (batch->epp_peak == ~0U)
		batch->epp_peak = rx_cpu_epp_peak(ni);
	if (batch->epp_peak + inflight + frames > epp_gate) {
		batch->epp_peak = rx_cpu_epp_peak(ni);
		if (batch->epp_peak + inflight + frames > epp_gate &&
		    !rx_epp_retry(mailbox, ni, write, frames, epp_gate, &batch->epp_peak)) {
			mailbox[111]++;
			return RX_NI_BUSY;
		}
	}
	u32 config = *config_slot;
	if (!(config & BIT(31)) || iv3 != (0x20 | (config & 3) << 6) ||
	    !(state[0] & BIT(31)))
		return 0;
	u32 descriptor_base = mailbox[89];
	u32 total_bytes = 0;
	/* Commit only after every subframe and the NI allowance are valid. */
	for (u32 n = 0; n < frames; n++) {
		u32 bytes = plan[n].range >> 16;
		u8 *ethernet = buffer + (plan[n].range & 65535);
		rx_ethernet_move(ethernet, plan[n].addresses);
		u32 *descriptor = uncached(descriptor_base + ((write + n) & RTL_AX_NI_TX_MASK) * 8);
		descriptor[0] = buffer_dma + (u32)(ethernet - buffer);
		descriptor[1] = 0xa5000001U | bytes << 8 | ((config >> 8) & 63) << 1;
		total_bytes += bytes;
	}
	u32 pending = batch->state == state;
	if (pending && (*batch->config_slot != batch->config || !(state[0] & BIT(31)))) {
		batch->state = 0;
		pending = 0;
	}
	if (!pending) {
		rx_uplink_publish(mailbox, batch);
		batch->state = state;
		batch->config_slot = config_slot;
		batch->config = config;
		batch->rate_slot = (volatile u32 *)(uncached(mailbox[106]) + 0x10200 + macid * 4);
		batch->mpdus = batch->msdus = batch->rx_bytes = batch->ni_bytes = 0;
	}
	batch->next = (sequence + 1) & 4095;
	batch->pn_low = pn_low; batch->pn_high = pn_high;
	batch->rx_wd1 = *(u32 *)(buffer + 8);
	batch->mpdus++; batch->msdus += frames;
	batch->rx_bytes += length - 4; batch->ni_bytes += total_bytes;
	(*(u32 *)(rx_mem + RTL_AX_RX_PEER_BYTES + macid * 4)) += length - 4;
	if (amsdu) mailbox[113]++;
	if (a4) mailbox[RTL_AX_RX_A4_FRAMES] += frames;
	/* The batch publishes PN/SN before ringing the NI doorbell. */
	mailbox[90] = write + frames;
	return RX_NI_PENDING | ((write + frames) & ~RX_NI_PENDING);
}

static inline u32 rx_reorder_key(u32 macid, u32 tid)
{
	return BIT(31) | ((macid & 127U) << 4) | (tid & 15U);
}

static u32 __attribute__((noinline, minsize)) rx_reorder_find(
	const struct rtl_ax_rx_reorder_stream *streams, u32 key)
{
#pragma clang loop unroll(disable)
	for (u32 i = 0; i < RTL_AX_RX_REORDER_STREAMS; i++) {
		if (streams[i].key == key)
			return i;
	}
	return ~0U;
}

static void __attribute__((noinline, minsize)) rx_reorder_discard_stream(
	volatile u32 *mailbox, u8 *memory, const u32 *addresses, u32 sidx, u32 clear_key)
{
	struct rtl_ax_rx_reorder_hdr *hdr = rx_reorder_hdr(memory);
	struct rtl_ax_rx_reorder_stream *s = &rx_reorder_streams(memory)[sidx];
	u32 last_cleared = 0, dropped = 0;
	if (s->held_count) {
#pragma clang loop unroll(disable)
		for (u32 i = 0; i < RTL_AX_RX_REORDER_SLOTS; i++) {
			u32 v = s->slots[i];
			if (!v) continue;
			s->slots[i] = 0;
			rx_idle_put(mailbox, memory, v - 1, addresses, &last_cleared);
			dropped++;
		}
		if (last_cleared) {
			(void)*(volatile u32 *)uncached(last_cleared);
			sync();
		}
		hdr->held_total = hdr->held_total >= s->held_count ?
			hdr->held_total - s->held_count : 0;
		s->held_count = 0;
		hdr->held_mask &= ~BIT(sidx);
		if (!hdr->held_mask) hdr->drain_pending = 0;
		volatile struct rtl_ax_rx_reorder_stats *st = rx_reorder_stats(memory);
		st->held = hdr->held_total;
		st->drop += dropped;
	}
	if (clear_key) {
		s->key = 0;
		hdr->active_mask &= ~BIT(sidx);
	}
}

static void __attribute__((noinline, minsize)) rx_reorder_sync_stream(
	volatile u32 *mailbox, u8 *memory, const u32 *addresses,
	u32 sidx, u32 expected, u32 config, u32 now_tsf)
{
	struct rtl_ax_rx_reorder_hdr *hdr = rx_reorder_hdr(memory);
	struct rtl_ax_rx_reorder_stream *s = &rx_reorder_streams(memory)[sidx];
	if (s->config != config) {
		rx_reorder_discard_stream(mailbox, memory, addresses, sidx, 0);
		s->config = config;
		s->expected = expected;
		s->wait_tsf = now_tsf;
		return;
	}
	if (!s->held_count) {
		s->expected = expected;
		return;
	}
	if (s->expected == expected) return;
	u32 diff = (expected - s->expected) & 4095U;
	if (diff >= 2048U || diff >= RTL_AX_RX_REORDER_SLOTS) {
		rx_reorder_discard_stream(mailbox, memory, addresses, sidx, 0);
		s->expected = expected;
		s->wait_tsf = now_tsf;
		return;
	}
	u32 last_cleared = 0, dropped = 0;
#pragma clang loop unroll(disable)
	for (u32 step = 0; step < diff; step++) {
		u32 idx = (s->expected + step) & RTL_AX_RX_REORDER_SLOT_MASK;
		u32 v = s->slots[idx];
		if (!v) continue;
		s->slots[idx] = 0;
		rx_idle_put(mailbox, memory, v - 1, addresses, &last_cleared);
		dropped++;
	}
	if (last_cleared) {
		(void)*(volatile u32 *)uncached(last_cleared);
		sync();
	}
	if (dropped) {
		s->held_count = s->held_count >= dropped ? s->held_count - dropped : 0;
		hdr->held_total = hdr->held_total >= dropped ? hdr->held_total - dropped : 0;
		if (!s->held_count) hdr->held_mask &= ~BIT(sidx);
		volatile struct rtl_ax_rx_reorder_stats *st = rx_reorder_stats(memory);
		st->held = hdr->held_total;
		st->drop += dropped;
	}
	s->expected = expected;
	s->wait_tsf = now_tsf;
}

static u32 __attribute__((noinline, minsize)) rx_reorder_get_or_alloc(
	u8 *memory, u32 key, u32 config, u32 expected, u32 now_tsf)
{
	struct rtl_ax_rx_reorder_hdr *hdr = rx_reorder_hdr(memory);
	struct rtl_ax_rx_reorder_stream *streams = rx_reorder_streams(memory);
	u32 sidx = rx_reorder_find(streams, key);
	if (sidx < RTL_AX_RX_REORDER_STREAMS)
		return sidx;
	u32 victim = ~0U, oldest_age = 0;
#pragma clang loop unroll(disable)
	for (u32 i = 0; i < RTL_AX_RX_REORDER_STREAMS; i++) {
		if (!streams[i].key) {
			victim = i;
			break;
		}
		if (!streams[i].held_count) {
			u32 age = now_tsf - streams[i].last_tsf;
			if (victim == ~0U || age >= oldest_age) {
				oldest_age = age;
				victim = i;
			}
		}
	}
	if (victim >= RTL_AX_RX_REORDER_STREAMS)
		return ~0U;
	struct rtl_ax_rx_reorder_stream *s = &streams[victim];
	s->key = key;
	s->config = config;
	s->expected = expected;
	s->held_count = 0;
	s->wait_tsf = now_tsf;
	s->last_tsf = now_tsf;
	hdr->active_mask |= BIT(victim);
	return victim;
}

static u32 __attribute__((noinline, minsize)) rx_reorder_stream_valid(
	u8 *states, u8 *tx_mem, const struct rtl_ax_rx_reorder_stream *s)
{
	u32 macid = (s->key >> 4) & 127U, tid = s->key & 15U;
	volatile u32 *state = (void *)(states + (macid * 16 + tid) * 32);
	u32 config = *(volatile u32 *)(states + RX_PEER_CONFIG + macid * 4);
	return *(volatile u32 *)(tx_mem + 0x11a00 + macid * 4) &&
	       config == s->config && (config & BIT(31)) &&
	       (state[0] & BIT(31)) && state[7];
}

/* Deliver a single parked MPDU at sequence sn from stream sidx through NI.
 * Return values: 0=delivered, 1=dropped/replayed (slot cleared), 2=NI_BUSY
 * (slot untouched), 3=stream invalidated (rekey/BA stop/FE off). */
static u32 __attribute__((section(".rxq"), noinline, minsize)) rx_reorder_deliver_slot(
	volatile u32 *mailbox, u8 *memory, const u32 *addresses,
	u32 sidx, u32 sn, struct rx_uplink_batch *batch, u32 *submitted)
{
	struct rtl_ax_rx_reorder_hdr *hdr = rx_reorder_hdr(memory);
	struct rtl_ax_rx_reorder_stream *s = &rx_reorder_streams(memory)[sidx];
	u32 idx = sn & RTL_AX_RX_REORDER_SLOT_MASK;
	u32 v = s->slots[idx];
	if (!v) return 0;
	if (!batch->uplink_on)
		return 3;
	u32 macid = (s->key >> 4) & 127U, tid = s->key & 15U;
	u8 *states = uncached(mailbox[106]);
	u8 *tx_mem = uncached(mailbox[187]);
	volatile u32 *config_slot = (void *)(states + RX_PEER_CONFIG + macid * 4);
	volatile u32 *state = (void *)(states + (macid * 16 + tid) * 32);
	if (!rx_reorder_stream_valid(states, tx_mem, s))
		return 3;
	if ((u32)(hdr->ni_q_tail - hdr->ni_q_head) >= RTL_AX_RX_REORDER_NI_RING)
		return 2;
	u32 id = v - 1;
	u32 dma = addresses[id];
	u8 *buffer = uncached(dma);
	u32 prefix[12];
	u8 *wire;
	u32 length = 0, fmacid = 0;
	u32 header = rx_frame(mailbox, buffer, &wire, &length, &fmacid, prefix);
	if (!header || fmacid != macid)
		goto drop_slot;
	u8 *frame = (u8 *)prefix + ((u32)wire & 3);
	u32 ds = frame[1] & 3, a4 = ds == 3;
	u32 qc = frame[a4 ? 30 : 24];
	u32 ftid = qc & 15, amsdu = qc & 0x80;
	u32 fseq = (frame[22] | (u32)frame[23] << 8) >> 4;
	u8 *iv = frame + header;
	if (iv[3] != (0x20 | (s->config & 3) << 6))
		return 3;
	if (ftid != tid || fseq != sn)
		goto drop_slot;
	u32 pn_low = iv[0] | (u32)iv[1] << 8 | (u32)iv[4] << 16 | (u32)iv[5] << 24;
	u32 pn_high = iv[6] | (u32)iv[7] << 8;
	u32 pending = batch->state == state;
	if (pending && (*batch->config_slot != batch->config || !(state[0] & BIT(31)))) {
		batch->state = 0;
		pending = 0;
	}
	u32 last_high = pending ? batch->pn_high : state[2];
	u32 last_low = pending ? batch->pn_low : state[1];
	/* Spec-compliant CCMP monotonic PN check at strict SN release time. */
	if (pn_high < last_high || (pn_high == last_high && pn_low <= last_low)) {
		mailbox[110]++;
		goto drop_slot;
	}
	struct rx_ni_plan plan[63];
	u32 frames = rx_uplink_plan(mailbox, tx_mem, buffer, wire, frame,
				    header, length, macid, ds, amsdu, plan);
	if (!frames)
		goto drop_slot;
	u32 owner = rx_uplink_emit(mailbox, memory, buffer, dma, length, macid,
				   state, config_slot, iv[3], sn, pn_low, pn_high,
				   amsdu, a4, plan, frames, batch);
	if (owner == RX_NI_BUSY)
		return 2;
	if (!owner)
		return 3;
	/* Ownership moves from reorder slot -> reorder NI-inflight recycle ring. */
	s->slots[idx] = 0;
	s->held_count--;
	hdr->held_total--;
	if (!s->held_count) hdr->held_mask &= ~BIT(sidx);
	u32 tail = hdr->ni_q_tail;
	struct rtl_ax_rx_reorder_ni_entry *e = &rx_reorder_ni_q(memory)[tail & RTL_AX_RX_REORDER_NI_MASK];
	e->id = id;
	e->ni_end = owner & ~RX_NI_PENDING;
	hdr->ni_q_tail = tail + 1;
	volatile struct rtl_ax_rx_reorder_stats *st = rx_reorder_stats(memory);
	st->held = hdr->held_total;
	st->flush++;
	st->ni_pending = (tail + 1) - hdr->ni_q_head;
	if ((u32)(mailbox[90] - *submitted) >= 64U) {
		rx_uplink_publish(mailbox, batch);
		rx_ni_publish(mailbox);
		*submitted = mailbox[90];
	}
	return 0;
drop_slot:
	s->slots[idx] = 0;
	s->held_count--;
	hdr->held_total--;
	if (!s->held_count) hdr->held_mask &= ~BIT(sidx);
	{
		volatile struct rtl_ax_rx_reorder_stats *st = rx_reorder_stats(memory);
		st->held = hdr->held_total;
		st->drop++;
	}
	rx_idle_put_sync(mailbox, memory, id, addresses);
	return 1;
}

static u32 __attribute__((noinline, minsize)) rx_reorder_drain_contiguous(
	volatile u32 *mailbox, u8 *memory, const u32 *addresses,
	u32 sidx, struct rx_uplink_batch *batch, u32 *submitted)
{
	struct rtl_ax_rx_reorder_hdr *hdr = rx_reorder_hdr(memory);
	struct rtl_ax_rx_reorder_stream *s = &rx_reorder_streams(memory)[sidx];
	u32 orig_expected = s->expected, dropped_any = 0, rc = 0;
	while (s->held_count && s->slots[s->expected & RTL_AX_RX_REORDER_SLOT_MASK]) {
		if (!batch->drain_budget) {
			rc = 2U;
			break;
		}
		batch->drain_budget--;
		rc = rx_reorder_deliver_slot(mailbox, memory, addresses,
					     sidx, s->expected, batch, submitted);
		if (rc == 2U) break;
		if (rc == 3U) {
			rx_reorder_discard_stream(mailbox, memory, addresses, sidx, 1);
			return 3;
		}
		if (rc == 1U) dropped_any = 1;
		s->expected = (s->expected + 1U) & 4095U;
	}
	if (s->held_count && s->slots[s->expected & RTL_AX_RX_REORDER_SLOT_MASK])
		hdr->drain_pending = 1U;
	if (s->expected != orig_expected) {
		u32 now_tsf = rx_batch_tsf(mailbox, batch);
		s->wait_tsf = now_tsf;
		s->last_tsf = now_tsf;
		if (dropped_any) {
			u32 macid = (s->key >> 4) & 127U, tid = s->key & 15U;
			u8 *states = uncached(mailbox[106]);
			rx_uplink_publish_expected(mailbox, memory,
				(void *)(states + (macid * 16 + tid) * 32),
				(void *)(states + RX_PEER_CONFIG + macid * 4),
				s->config, s->expected, batch, 0);
		}
	}
	return rc == 2U ? 2U : 0U;
}

/* Deliver any held slots in [s->expected .. target_sn - 1] and advance
 * s->expected to target_sn, maintaining state[0]/batch->next == s->expected. */
static u32 __attribute__((noinline, minsize)) rx_reorder_advance_to(
	volatile u32 *mailbox, u8 *memory, const u32 *addresses,
	u32 sidx, u32 target_sn, struct rx_uplink_batch *batch,
	u32 *submitted, u32 notify_event)
{
	struct rtl_ax_rx_reorder_stream *s = &rx_reorder_streams(memory)[sidx];
	u32 macid = (s->key >> 4) & 127U, tid = s->key & 15U;
	u8 *states = uncached(mailbox[106]);
	volatile u32 *state = (void *)(states + (macid * 16 + tid) * 32);
	volatile u32 *config_slot = (void *)(states + RX_PEER_CONFIG + macid * 4);
	u32 orig_expected = s->expected, rc = 0, steps = 0;

	target_sn &= 4095U;
	while (s->expected != target_sn) {
		if (!s->held_count) {
			s->expected = target_sn;
			break;
		}
		if (steps >= RTL_AX_RX_REORDER_SLOTS) {
			rx_reorder_discard_stream(mailbox, memory, addresses, sidx, 0);
			s->expected = target_sn;
			break;
		}
		if (s->slots[s->expected & RTL_AX_RX_REORDER_SLOT_MASK]) {
			if (!batch->drain_budget) {
				rc = 2U;
				break;
			}
			batch->drain_budget--;
			rc = rx_reorder_deliver_slot(mailbox, memory, addresses,
						     sidx, s->expected, batch, submitted);
			if (rc == 2U) break;
			if (rc == 3U) {
				rx_reorder_discard_stream(mailbox, memory, addresses, sidx, 1);
				return 3;
			}
		}
		s->expected = (s->expected + 1U) & 4095U;
		steps++;
	}
	if (s->expected != orig_expected) {
		u32 now_tsf = rx_batch_tsf(mailbox, batch);
		s->wait_tsf = now_tsf;
		s->last_tsf = now_tsf;
		rx_uplink_publish_expected(mailbox, memory, state, config_slot,
					   s->config, s->expected, batch,
					   rc == 2U ? 0U : notify_event);
	}
	return rc == 2U ? 2U : 0U;
}

static u32 __attribute__((noinline, minsize)) rx_reorder_flush_stream_all(
	volatile u32 *mailbox, u8 *memory, const u32 *addresses,
	u32 sidx, struct rx_uplink_batch *batch, u32 *submitted)
{
	struct rtl_ax_rx_reorder_stream *s = &rx_reorder_streams(memory)[sidx];
	if (!s->held_count) return 0;
	u32 highest_off = 0, found = 0;
#pragma clang loop unroll(disable)
	for (u32 step = 0; step < RTL_AX_RX_REORDER_SLOTS; step++) {
		if (s->slots[(s->expected + step) & RTL_AX_RX_REORDER_SLOT_MASK]) {
			highest_off = step;
			found = 1;
		}
	}
	if (!found) {
		struct rtl_ax_rx_reorder_hdr *hdr = rx_reorder_hdr(memory);
		hdr->held_total = hdr->held_total >= s->held_count ?
			hdr->held_total - s->held_count : 0;
		s->held_count = 0;
		hdr->held_mask &= ~BIT(sidx);
		rx_reorder_stats(memory)->held = hdr->held_total;
		return 0;
	}
	u32 target = (s->expected + highest_off + 1U) & 4095U;
	return rx_reorder_advance_to(mailbox, memory, addresses, sidx, target,
				     batch, submitted, 0);
}

static u32 __attribute__((noinline, minsize)) rx_reorder_flush_macid(
	volatile u32 *mailbox, u8 *memory, const u32 *addresses,
	u32 macid, struct rx_uplink_batch *batch, u32 *submitted)
{
	struct rtl_ax_rx_reorder_hdr *hdr = rx_reorder_hdr(memory);
	struct rtl_ax_rx_reorder_stream *streams = rx_reorder_streams(memory);
	u32 mask = hdr->held_mask;
#pragma clang loop unroll(disable)
	for (u32 i = 0; mask; i++, mask >>= 1) {
		if (!(mask & 1U)) continue;
		if (((streams[i].key >> 4) & 127U) != macid) continue;
		u32 rc = rx_reorder_flush_stream_all(mailbox, memory, addresses,
						     i, batch, submitted);
		if (rc == 2U) return 2;
	}
	return 0;
}

/* Advance a stream with held_count > 0 across its missing head gap to the
 * next occupied slot and drain the contiguous run via NI. */
static u32 __attribute__((noinline, minsize)) rx_reorder_skip_gap(
	volatile u32 *mailbox, u8 *memory, const u32 *addresses,
	u32 sidx, struct rx_uplink_batch *batch, u32 *submitted, u32 count_timeout)
{
	struct rtl_ax_rx_reorder_hdr *hdr = rx_reorder_hdr(memory);
	struct rtl_ax_rx_reorder_stream *s = &rx_reorder_streams(memory)[sidx];
	u32 macid = (s->key >> 4) & 127U, tid = s->key & 15U;
	u8 *states = uncached(mailbox[106]);
	volatile u32 *state = (void *)(states + (macid * 16 + tid) * 32);
	volatile u32 *config_slot = (void *)(states + RX_PEER_CONFIG + macid * 4);
	u32 next_off = 0;
#pragma clang loop unroll(disable)
	for (u32 step = 1; step < RTL_AX_RX_REORDER_SLOTS; step++) {
		if (s->slots[(s->expected + step) & RTL_AX_RX_REORDER_SLOT_MASK]) {
			next_off = step;
			break;
		}
	}
	if (!next_off) {
		hdr->held_total = hdr->held_total >= s->held_count ?
			hdr->held_total - s->held_count : 0;
		s->held_count = 0;
		hdr->held_mask &= ~BIT(sidx);
		rx_reorder_stats(memory)->held = hdr->held_total;
		return 0;
	}
	u32 old_exp = s->expected;
	s->expected = (old_exp + next_off) & 4095U;
	s->wait_tsf = rx_batch_tsf(mailbox, batch);
	if (count_timeout) {
		rx_reorder_stats(memory)->timeout++;
		pe_log_mb(mailbox, RTL_PE_LOG_EV_REORDER_TMO, tid, macid, old_exp, s->expected);
	}
	rx_uplink_publish_expected(mailbox, memory, state, config_slot,
				   s->config, s->expected, batch, 0);
	return rx_reorder_drain_contiguous(mailbox, memory, addresses,
					   sidx, batch, submitted);
}

static u32 __attribute__((section(".rxq"), noinline, minsize)) rx_reorder_park(
	volatile u32 *mailbox, u8 *memory, const u32 *addresses,
	u32 macid, u32 tid, u32 config, u32 expected, u32 sequence, u32 id,
	struct rx_uplink_batch *batch, u32 *submitted)
{
	u32 now_tsf = rx_batch_tsf(mailbox, batch);
	u32 key = rx_reorder_key(macid, tid);
	u32 sidx = rx_reorder_get_or_alloc(memory, key, config, expected, now_tsf);
	if (sidx >= RTL_AX_RX_REORDER_STREAMS)
		return 0;
	rx_reorder_sync_stream(mailbox, memory, addresses, sidx, expected, config, now_tsf);
	struct rtl_ax_rx_reorder_hdr *hdr = rx_reorder_hdr(memory);
	struct rtl_ax_rx_reorder_stream *streams = rx_reorder_streams(memory);
	struct rtl_ax_rx_reorder_stream *s = &streams[sidx];
	u32 idx = sequence & RTL_AX_RX_REORDER_SLOT_MASK;
	if (s->slots[idx]) {
		rx_reorder_stats(memory)->drop++;
		return RX_ARM_DONE;
	}
	u32 ni_q_used = hdr->ni_q_tail - hdr->ni_q_head;
	if (hdr->held_total + ni_q_used >= RTL_AX_RX_REORDER_MAX_HELD) {
		/* Refresh NI completion once before applying backpressure. */
		if (ni_q_used && mailbox[88]) {
			volatile u32 *vp = (void *)mailbox[88];
			u32 completed = (vp[0x1c / 4] - mailbox[91]) & RTL_AX_NI_TX_MASK;
			if (completed) {
				mailbox[91] += completed;
				batch->epp_peak = ~0U;
			}
			u32 last_cleared = 0;
			rx_reorder_ni_recycle(mailbox, memory, addresses, &last_cleared);
			if (last_cleared) {
				(void)*(volatile u32 *)uncached(last_cleared);
				sync();
			}
			ni_q_used = hdr->ni_q_tail - hdr->ni_q_head;
		}
		if (hdr->held_total + ni_q_used >= RTL_AX_RX_REORDER_MAX_HELD) {
			if (!ni_q_used && hdr->held_mask) {
				/* All reserve buffers are parked in slots; release the
				 * oldest gap via NI so buffers recycle cleanly. */
				u32 mask = hdr->held_mask, oldest = sidx, max_age = 0;
#pragma clang loop unroll(disable)
				for (u32 i = 0; mask; i++, mask >>= 1) {
					if (!(mask & 1U)) continue;
					u32 age = now_tsf - streams[i].wait_tsf;
					if (age >= max_age) {
						max_age = age;
						oldest = i;
					}
				}
				rx_reorder_skip_gap(mailbox, memory, addresses,
						    oldest, batch, submitted, 0);
			}
			return RX_NI_BUSY;
		}
	}
	s->slots[idx] = (u16)(id + 1U);
	if (!s->held_count) {
		s->wait_tsf = now_tsf;
		hdr->held_mask |= BIT(sidx);
	}
	s->held_count++;
	s->last_tsf = now_tsf;
	hdr->held_total++;
	volatile struct rtl_ax_rx_reorder_stats *st = rx_reorder_stats(memory);
	st->held = hdr->held_total;
	if (hdr->held_total > st->peak) st->peak = hdr->held_total;
	st->park++;
	return RTL_AX_RX_REORDER_HELD;
}

/* Native Compressed BAR (fc == 0x84) SSN advance on PE0. */
static u32 __attribute__((section(".rxq"), noinline, minsize)) rx_handle_bar(
	volatile u32 *mailbox, u8 *memory, u8 *buffer, u32 wd,
	const u32 *addresses, struct rx_uplink_batch *batch, u32 *submitted)
{
	u32 info = *(u32 *)buffer;
	u32 bytes = wd & 0x3fff, written = info & 0x3fff;
	u32 offset = 4 + (wd & BIT(31) ? 32 : 16) + ((wd >> 14) & 3) * 2 + ((wd >> 28) & 7) * 16;
	if (wd & BIT(23)) offset += 4;
	if ((wd >> 24 & 15) || (info & 0xc000) != 0xc000 ||
	    written > 12288 || offset + bytes > written || bytes < 20) return 0;
	if (*(u32 *)(buffer + 16) & BIT(9)) return 0;
	u32 prefix[6];
	u8 *data = rx_prefix(prefix, buffer + offset, 6);
	if (data[0] != 0x84 || (data[1] & 0x43)) return 0;
	u32 bar_ctrl = data[16] | ((u32)data[17] << 8);
	/* Single-TID Compressed Bitmap BAR only (bit2=1, Multi-TID/GCR bits=0). */
	if ((bar_ctrl & 0x001eU) != 0x0004U) return 0;
	u32 tid = data[17] >> 4;
	u32 ssn = (data[18] | ((u32)data[19] << 8)) >> 4;
	u8 *tx_mem = uncached(mailbox[187]);
	u8 *states = uncached(mailbox[106]);
	u32 macid = 128;
	if ((wd & BIT(31)) && (*(u32 *)(buffer + 24) & BIT(28))) {
		macid = buffer[26];
	} else {
#pragma clang loop unroll(disable)
		for (u32 id = 1; id < 128; id++) {
			if (!(*(u32 *)(states + RX_PEER_CONFIG + id * 4) & BIT(31))) continue;
			if (rx_address_equal(data + 10, (const u32 *)(tx_mem + 0xe400 + id * 8))) {
				macid = id;
				break;
			}
		}
	}
	if (!macid || macid >= 128) return 0;
	if (!*(volatile u32 *)(tx_mem + 0x11a00 + macid * 4)) return 0;
	volatile u32 *config_slot = (void *)(states + RX_PEER_CONFIG + macid * 4);
	u32 config = *config_slot;
	if (!(config & BIT(31))) return 0;
	const u32 *ap = (const u32 *)(tx_mem + RTL_AX_TX_PEER_BSSID + macid * 8);
	const u32 *peer = (const u32 *)(tx_mem + 0xe400 + macid * 8);
	if (!(ap[0] | (ap[1] & 65535)) ||
	    !rx_address_equal(data + 4, ap) ||
	    !rx_address_equal(data + 10, peer)) return 0;
	volatile u32 *state = (void *)(states + (macid * 16 + tid) * 32);
	u32 pending = batch->state == state;
	if (pending && (*batch->config_slot != batch->config || !(state[0] & BIT(31)))) {
		batch->state = 0;
		pending = 0;
	}
	u32 ba = pending ? (BIT(31) | batch->next) : state[0];
	if (!(ba & BIT(31)) || !state[7]) return 0;
	u32 expected = ba & 4095U;
	u32 diff = (ssn - expected) & 4095U;
	u32 now_tsf = rx_batch_tsf(mailbox, batch);
	struct rtl_ax_rx_reorder_stream *streams = rx_reorder_streams(memory);
	u32 sidx = rx_reorder_find(streams, rx_reorder_key(macid, tid));
	if (sidx < RTL_AX_RX_REORDER_STREAMS)
		rx_reorder_sync_stream(mailbox, memory, addresses, sidx, expected, config, now_tsf);
	if (!diff || diff >= 2048U) {
		if (sidx < RTL_AX_RX_REORDER_STREAMS && streams[sidx].held_count)
			rx_reorder_drain_contiguous(mailbox, memory, addresses, sidx, batch, submitted);
		rx_reorder_stats(memory)->bar++;
		return RX_ARM_DONE;
	}
	if (sidx < RTL_AX_RX_REORDER_STREAMS && streams[sidx].held_count) {
		u32 rc = rx_reorder_advance_to(mailbox, memory, addresses, sidx,
					       ssn, batch, submitted, diff >= 512U);
		if (rc == 2U) return RX_NI_BUSY;
		if (rc == 3U) return 0;
		rx_reorder_drain_contiguous(mailbox, memory, addresses, sidx, batch, submitted);
	} else {
		if (sidx < RTL_AX_RX_REORDER_STREAMS) {
			streams[sidx].expected = ssn;
			streams[sidx].last_tsf = now_tsf;
		}
		rx_uplink_publish_expected(mailbox, memory, state, config_slot,
					   config, ssn, batch, diff >= 512U);
	}
	rx_reorder_stats(memory)->bar++;
	pe_log_mb(mailbox, RTL_PE_LOG_EV_BAR_ADV, tid, macid, expected, ssn);
	return RX_ARM_DONE;
}

static u32 __attribute__((section(".rxq"), noinline, minsize)) rx_reorder_poll(
	volatile u32 *mailbox, u8 *memory, const u32 *addresses,
	struct rx_uplink_batch *batch, u32 *submitted, u32 allow_timeout)
{
	struct rtl_ax_rx_reorder_hdr *hdr = rx_reorder_hdr(memory);
	u32 mask = hdr->held_mask;
	if (!mask) return 0;
	const volatile struct rtl_ax_pe_mib *mib =
		(const volatile struct rtl_ax_pe_mib *)(memory + RTL_AX_PE_MIB);
	u32 can_run = batch->uplink_on && batch->reorder_ring;
	if (!can_run) {
#pragma clang loop unroll(disable)
		for (u32 i = 0; mask; i++, mask >>= 1) {
			if (mask & 1U)
				rx_reorder_discard_stream(mailbox, memory, addresses, i, 1);
		}
		hdr->drain_pending = 0;
		return 0;
	}
	u32 barrier = mailbox[RTL_AX_RX_ARM_BARRIER];
	if (barrier && mailbox[94] == mailbox[95]) {
		mailbox[RTL_AX_RX_ARM_BARRIER] = 0;
		barrier = 0;
	}
	u8 *states = uncached(mailbox[106]);
	u8 *tx_mem = uncached(mailbox[187]);
	struct rtl_ax_rx_reorder_stream *streams = rx_reorder_streams(memory);
	u32 timeout_us = allow_timeout ?
		(mib->rx_reorder_timeout_us ? mib->rx_reorder_timeout_us :
		 (mailbox[2] == 0xb2000000U ? 60000U : 16000U)) : 0;
	u32 now_tsf = rx_batch_tsf(mailbox, batch);
	u32 busy = 0;
#pragma clang loop unroll(disable)
	for (u32 i = 0; mask; i++, mask >>= 1) {
		if (!(mask & 1U)) continue;
		struct rtl_ax_rx_reorder_stream *s = &streams[i];
		if (!rx_reorder_stream_valid(states, tx_mem, s)) {
			rx_reorder_discard_stream(mailbox, memory, addresses, i, 1);
			continue;
		}
		if (barrier) {
			if (s->slots[s->expected & RTL_AX_RX_REORDER_SLOT_MASK])
				hdr->drain_pending = 1U;
			continue;
		}
		u32 macid = (s->key >> 4) & 127U, tid = s->key & 15U;
		volatile u32 *state = (void *)(states + (macid * 16 + tid) * 32);
		u32 pending = batch->state == state;
		if (pending && (*batch->config_slot != batch->config || !(state[0] & BIT(31)))) {
			batch->state = 0;
			pending = 0;
		}
		u32 ba = pending ? (BIT(31) | batch->next) : state[0];
		rx_reorder_sync_stream(mailbox, memory, addresses, i, ba & 4095U, s->config, now_tsf);
		if (!s->held_count) continue;
		if (s->slots[s->expected & RTL_AX_RX_REORDER_SLOT_MASK]) {
			if (rx_reorder_drain_contiguous(mailbox, memory, addresses, i, batch, submitted) == 2U) {
				busy = 2U;
				break;
			}
			continue;
		}
		if (allow_timeout && (u32)(now_tsf - s->wait_tsf) >= timeout_us) {
			if (rx_reorder_skip_gap(mailbox, memory, addresses, i, batch, submitted, 1) == 2U) {
				busy = 2U;
				break;
			}
		}
	}
	return busy;
}

static u32 __attribute__((section(".rxq"), noinline, minsize)) rx_reorder_flush_for_frame(
	volatile u32 *mailbox, u8 *memory, const u8 *buffer, u32 wd,
	const u32 *addresses, struct rx_uplink_batch *batch, u32 *submitted)
{
	u32 info = *(u32 *)buffer;
	u32 bytes = wd & 0x3fff, written = info & 0x3fff;
	u32 offset = 4 + (wd & BIT(31) ? 32 : 16) + ((wd >> 14) & 3) * 2 + ((wd >> 28) & 7) * 16;
	if (wd & BIT(23)) offset += 4;
	if ((info & 0xc000) != 0xc000 || written > 12288 ||
	    offset + bytes > written || bytes < 16) return 0;
	u32 macid = 0;
	if ((wd & BIT(31)) && (*(u32 *)(buffer + 24) & BIT(28))) {
		macid = buffer[26];
	} else {
		struct rtl_ax_rx_reorder_hdr *hdr = rx_reorder_hdr(memory);
		struct rtl_ax_rx_reorder_stream *streams = rx_reorder_streams(memory);
		u8 *tx_mem = uncached(mailbox[187]);
		u32 mask = hdr->held_mask;
#pragma clang loop unroll(disable)
		for (u32 i = 0; mask; i++, mask >>= 1) {
			if (!(mask & 1U)) continue;
			u32 smacid = (streams[i].key >> 4) & 127U;
			if (mac_equal(buffer + offset + 10, tx_mem + 0xe400 + smacid * 8)) {
				macid = smacid;
				break;
			}
		}
	}
	if (!macid || macid >= 128U) return 0;
	return rx_reorder_flush_macid(mailbox, memory, addresses, macid, batch, submitted);
}

static u32 __attribute__((section(".rxq"), noinline)) rx_uplink(
	volatile u32 *mailbox, u8 *buffer, u32 buffer_dma, u32 id, u32 *reorder,
	u32 *no_ba, u32 *keep_held, u32 no_ba_only, struct rx_uplink_batch *batch,
	const u32 *addresses, u32 *submitted)
{
	if (!batch->uplink_on) return 0;
	u8 *rx_mem = (u8 *)mailbox - MAILBOX_OFFSET;
	u32 reorder_ring = batch->reorder_ring;
	u32 prefix[12];
	u8 *wire; u32 length = 0, macid;
	u32 header = rx_frame(mailbox, buffer, &wire, &length, &macid, prefix);
	if (!header) {
		if (length) {
			mailbox[107]++;
			return 0;
		}
		if (!no_ba_only && reorder_ring) {
			u32 wd = *(u32 *)(buffer + 4);
			u32 offset = 4 + (wd & BIT(31) ? 32 : 16) + ((wd >> 14) & 3) * 2 +
				((wd >> 28) & 7) * 16 + (wd & BIT(23) ? 4 : 0);
			if (!((wd >> 24) & 15) && offset < 12268U && buffer[offset] == 0x84)
				return rx_handle_bar(mailbox, rx_mem, buffer, wd,
						     addresses, batch, submitted);
		}
		return 0;
	}
	u8 *frame = (u8 *)prefix + ((u32)wire & 3);
	u32 ds = frame[1] & 3, a4 = ds == 3;
	u32 qc = frame[a4 ? 30 : 24];
	u32 tid = qc & 15, amsdu = qc & 0x80;
	u32 sequence = (frame[22] | (u32)frame[23] << 8) >> 4;
	u8 *states = uncached(mailbox[106]);
	u8 *tx_mem = uncached(mailbox[187]);
	volatile u32 *config_slot = (void *)(states + RX_PEER_CONFIG + macid * 4);
	volatile u32 *state = (void *)(states + (macid * 16 + tid) * 32);
	u8 *iv = frame + header;
	u32 pn_low = iv[0] | (u32)iv[1] << 8 | (u32)iv[4] << 16 | (u32)iv[5] << 24;
	u32 pn_high = iv[6] | (u32)iv[7] << 8;
	u32 pending = batch->state == state;
	if (pending && (*batch->config_slot != batch->config || !(state[0] & BIT(31)))) {
		batch->state = 0;
		pending = 0;
	}
	u32 ba = pending ? BIT(31) | batch->next : state[0];
	if (!(ba & BIT(31))) {
		mailbox[108]++;
		if (no_ba) *no_ba = 1;
		return 0;
	}
	/* In no_ba batching mode, hold shortcut-eligible frames until ARM drains RX_SLOW_RING. */
	if (no_ba_only) return RX_NI_BUSY;
	u32 expected = ba & 4095U, out_of_order = expected != sequence;
	u32 last_high = pending ? batch->pn_high : state[2];
	u32 replay = pn_high < last_high ||
		(pn_high == last_high && pn_low <= (pending ? batch->pn_low : state[1]));
	struct rx_ni_plan plan[63];
	u32 frames = 0;

	if (out_of_order) {
		u32 diff = (sequence - expected) & 4095U;
		/* A retried MPDU already behind the BA head and accepted PN is
		 * a duplicate. Recycle it without counting OOO or serializing through ARM. */
		if ((frame[1] & 8) && diff >= 2048U && replay) {
			if (reorder_ring) rx_reorder_stats(rx_mem)->drop++;
			return RX_ARM_DONE;
		}
		if (!reorder_ring) {
			u32 order = ((macid * 16 + tid) << 12) | expected;
			u32 key = BIT(23) | (mailbox[RTL_AX_RX_WORK_PROCESS] << 24) | order;
			if (*(u32 *)(pe_cached(rx_mem) + RTL_AX_RX_REORDER_SEARCH) == key) {
				*reorder = order;
				return 0;
			}
			mailbox[109]++;
			if (diff >= state[7]) return 0;
			if (replay) { mailbox[110]++; return 0; }
			if (!rx_uplink_plan(mailbox, tx_mem, buffer, wire, frame,
					    header, length, macid, ds, amsdu, plan))
				return 0;
			*reorder = order;
			return 0;
		}
		/* Native PE0 per-TID BA reorder ring path. */
		if (diff >= 2048U) {
			if (replay) mailbox[110]++;
			if (keep_held) *keep_held = 1;
			return 0;
		}
		mailbox[109]++;
		u32 win = state[7];
		if (!win) return 0;
		if (win > RTL_AX_RX_REORDER_SLOTS) win = RTL_AX_RX_REORDER_SLOTS;
		frames = rx_uplink_plan(mailbox, tx_mem, buffer, wire, frame,
					header, length, macid, ds, amsdu, plan);
		u32 config = *config_slot;
		u32 skey = rx_reorder_key(macid, tid);
		struct rtl_ax_rx_reorder_stream *streams = rx_reorder_streams(rx_mem);
		if (!frames) {
			/* Non-shortcut OOO QoS Data (ARP/ICMP/EAPOL/A4-miss):
			 * deliver held slots < sequence first so ARM gets sequence in-order. */
			u32 sidx = rx_reorder_find(streams, skey);
			if (sidx < RTL_AX_RX_REORDER_STREAMS && streams[sidx].held_count) {
				u32 now_tsf = rx_batch_tsf(mailbox, batch);
				rx_reorder_sync_stream(mailbox, rx_mem, addresses, sidx,
						       expected, config, now_tsf);
				if (diff < win) {
					u32 rc = rx_reorder_advance_to(mailbox, rx_mem, addresses,
								       sidx, sequence, batch,
								       submitted, 0);
					if (rc == 2U) return RX_NI_BUSY;
					if (rc == 0U) {
						u32 idx = sequence & RTL_AX_RX_REORDER_SLOT_MASK;
						u32 dup = streams[sidx].slots[idx];
						if (dup) {
							struct rtl_ax_rx_reorder_hdr *hdr = rx_reorder_hdr(rx_mem);
							streams[sidx].slots[idx] = 0;
							streams[sidx].held_count--;
							hdr->held_total--;
							if (!streams[sidx].held_count)
								hdr->held_mask &= ~BIT(sidx);
							rx_reorder_stats(rx_mem)->held = hdr->held_total;
							rx_reorder_stats(rx_mem)->drop++;
							rx_idle_put_sync(mailbox, rx_mem, dup - 1, addresses);
						}
						if (keep_held) *keep_held = 1;
					}
				} else {
					if (rx_reorder_flush_stream_all(mailbox, rx_mem, addresses,
									sidx, batch, submitted) == 2U)
						return RX_NI_BUSY;
				}
			}
			return 0;
		}
		if (diff >= win) {
			u32 sidx = rx_reorder_find(streams, skey);
			if (sidx < RTL_AX_RX_REORDER_STREAMS && streams[sidx].held_count &&
			    diff < 512U && !replay) {
				u32 now_tsf = rx_batch_tsf(mailbox, batch);
				rx_reorder_sync_stream(mailbox, rx_mem, addresses, sidx,
						       expected, config, now_tsf);
				u32 new_exp = (sequence - win + 1U) & 4095U;
				u32 rc = rx_reorder_advance_to(mailbox, rx_mem, addresses,
							       sidx, new_exp, batch,
							       submitted, 0);
				if (rc == 2U) return RX_NI_BUSY;
				if (rc == 3U) return 0;
				if (rx_reorder_drain_contiguous(mailbox, rx_mem, addresses,
								sidx, batch, submitted) == 3U)
					return 0;
				expected = streams[sidx].expected;
				diff = (sequence - expected) & 4095U;
				if (diff >= 2048U) {
					rx_reorder_stats(rx_mem)->drop++;
					return RX_ARM_DONE;
				}
				if (!diff) {
					/* Window advance caught up to sequence: emit in-order. */
					pending = batch->state == state;
					last_high = pending ? batch->pn_high : state[2];
					replay = pn_high < last_high ||
						(pn_high == last_high &&
						 pn_low <= (pending ? batch->pn_low : state[1]));
					if (replay) { mailbox[110]++; return 0; }
					goto emit_in_order;
				}
			} else {
				if (replay) { mailbox[110]++; return 0; }
				if (sidx < RTL_AX_RX_REORDER_STREAMS && streams[sidx].held_count) {
					if (rx_reorder_flush_stream_all(mailbox, rx_mem, addresses,
									sidx, batch, submitted) == 2U)
						return RX_NI_BUSY;
				}
				return 0;
			}
		}
		/* 0 < diff < win: park shortcut-eligible MPDU; PN check deferred to release. */
		u32 parked = rx_reorder_park(mailbox, rx_mem, addresses, macid, tid,
					     config, expected, sequence, id, batch, submitted);
		if (parked) return parked;
		/* All 8 reorder streams busy with held frames: fall back to lookahead. */
		if (replay) { mailbox[110]++; return 0; }
		*reorder = ((macid * 16 + tid) << 12) | expected;
		return 0;
	}

	/* In-order path (sequence == expected). */
	if (replay) {
		mailbox[110]++;
		if (keep_held) *keep_held = 1;
		return 0;
	}
	frames = rx_uplink_plan(mailbox, tx_mem, buffer, wire, frame,
				header, length, macid, ds, amsdu, plan);
	if (!frames) {
		/* Non-shortcut in-order frame: keep held slots > expected parked;
		 * ARM will advance state[0] to expected + 1 and PE0 will drain them. */
		if (keep_held) *keep_held = 1;
		return 0;
	}
emit_in_order:
	{
		u32 owner = rx_uplink_emit(mailbox, rx_mem, buffer, buffer_dma,
					   length, macid, state, config_slot,
					   iv[3], sequence, pn_low, pn_high,
					   amsdu, a4, plan, frames, batch);
		if (owner == RX_NI_BUSY || !owner)
			return owner;
		/* Fast single-load check: almost always 0 when no gaps are open. */
		if (rx_reorder_hdr(rx_mem)->held_mask) {
			struct rtl_ax_rx_reorder_stream *streams = rx_reorder_streams(rx_mem);
			u32 sidx = rx_reorder_find(streams, rx_reorder_key(macid, tid));
			if (sidx < RTL_AX_RX_REORDER_STREAMS && streams[sidx].held_count) {
				u32 next_exp = (sequence + 1U) & 4095U;
				u32 now_tsf = rx_batch_tsf(mailbox, batch);
				rx_reorder_sync_stream(mailbox, rx_mem, addresses, sidx,
						       next_exp, *config_slot, now_tsf);
				rx_reorder_drain_contiguous(mailbox, rx_mem, addresses,
							    sidx, batch, submitted);
			}
		}
		return owner;
	}
}

/* Drop CRC32-error and foreign OBSS unicast Wi-Fi frames directly on PE0. */
static u32 __attribute__((section(".rxq"), noinline, minsize)) rx_can_drop(
	const u8 *buffer, u32 wd)
{
	u32 info = *(u32 *)buffer;
	u32 written = info & 0x3fff;
	if ((info & 0xc000) != 0xc000 || written < 20 || written > 12288)
		return 0;
	u32 crypto = *(u32 *)(buffer + 16);
	if (crypto & BIT(9))
		return 1;
	u32 offset = 4 + (wd & BIT(31) ? 32 : 16) + ((wd >> 14) & 3) * 2 +
		((wd >> 28) & 7) * 16 + (wd & BIT(23) ? 4 : 0);
	u32 len = wd & 0x3fff;
	if (!len)
		return 1;
	return len >= 10 && offset + len <= written &&
	       !(crypto & BIT(0)) && !(buffer[offset + 4] & 1);
}

/* Abort a reorder scan on a non-shortcut frame only if it is a BAR, PS-Poll,
 * or PS/U-APSD transition for the same STA whose BA gap we are resolving. */
static u32 __attribute__((section(".rxq"), noinline, minsize)) rx_reorder_must_abort(
	volatile u32 *mailbox, const u8 *buffer, u32 wd, u32 order_macid)
{
	if ((wd >> 24) & 15) return 0;
	u32 info = *(u32 *)buffer;
	u32 written = info & 0x3fff, len = wd & 0x3fff;
	u32 offset = 4 + (wd & BIT(31) ? 32 : 16) + ((wd >> 14) & 3) * 2 +
		((wd >> 28) & 7) * 16 + (wd & BIT(23) ? 4 : 0);
	if ((info & 0xc000) != 0xc000 || written < 20 || written > 12288 ||
	    offset + len > written || len < 16) return 0;
	if (*(u32 *)(buffer + 16) & BIT(9)) return 0;
	u8 *tx_mem = uncached(mailbox[187]);
	u32 same_sta;
	if ((wd & BIT(31)) && (*(u32 *)(buffer + 24) & BIT(28)))
		same_sta = buffer[26] == order_macid;
	else
		same_sta = mac_equal(buffer + offset + 10, tx_mem + 0xe400 + order_macid * 8);
	if (!same_sta) return 0;
	u32 fc0 = buffer[offset], fsub = fc0 & 0xfc;
	if (fsub == 0x84 || fsub == 0xa4) return 1;
	if ((fc0 & 0x0c) == 0x08 || (fc0 & 0x0c) == 0x00) {
		u32 client = !!(*(u32 *)(tx_mem + 0xd000 + order_macid * 32 + 16) & BIT(23));
		if (!client) {
			u32 sleeping = !!(buffer[offset + 1] & BIT(4));
			u32 old_sleeping = !!*(u32 *)(tx_mem + 0xe800 + order_macid * 16);
			if (sleeping != old_sleeping) return 1;
			if (sleeping && (fsub == 0x88 || fsub == 0xc8)) {
				u32 qos_off = (buffer[offset + 1] & 3) == 3 ? 30 : 24;
				u32 config = *(u32 *)(uncached(mailbox[106]) + RX_PEER_CONFIG + order_macid * 4);
				if (len > qos_off && (((config >> 16) & 255) & BIT(buffer[offset + qos_off] & 15)))
					return 1;
			}
		}
	}
	return 0;
}

static u32 __attribute__((section(".rxq"), noinline, minsize)) rx_needs_arm_barrier(
	volatile u32 *mailbox, const u8 *buffer, u32 wd)
{
	u32 type = (wd >> 24) & 15;
	if (type) return !(BIT(type) & (BIT(1) | BIT(8) | BIT(10)));
	u32 crypto = *(u32 *)(buffer + 16);
	if (crypto & BIT(9)) return 0;
	u32 info = *(u32 *)buffer;
	u32 written = info & 0x3fff;
	u32 offset = 4 + (wd & BIT(31) ? 32 : 16) + ((wd >> 14) & 3) * 2 +
		((wd >> 28) & 7) * 16 + (wd & BIT(23) ? 4 : 0);
	u32 len = wd & 0x3fff;
	if ((info & 0xc000) != 0xc000 || written > 12288 ||
	    offset + len > written || len < 2)
		return 1;
	/* Foreign unicast frames (A1_MATCH=0) cannot update our STA state. */
	if (len >= 10 && !(crypto & BIT(0)) && !(buffer[offset + 4] & 1))
		return 0;
	u32 fc = buffer[offset] & 0xfc;
	/* Unprotected, unfragmented Beacons and Probe Req/Resp neither enter
	 * QoS reorder nor change unicast peer PS. */
	if ((fc == 0x80 || fc == 0x40 || fc == 0x50) && len >= 24 &&
	    !(buffer[offset + 1] & 0x47) && !(buffer[offset + 22] & 15)) return 0;
	/* Unprotected, unfragmented, awake VHT/HE Action No Ack (e.g. SU-BFER
	 * compressed beamforming reports) are consumed by BB/MAC hardware and
	 * must not trigger global PE0 Barrier 1 stalls or BA reorder flushes. */
	if (fc == 0xe0 && len >= 25 &&
	    !(buffer[offset + 1] & 0x54) && !(buffer[offset + 22] & 15) &&
	    (buffer[offset + 24] == 21 || buffer[offset + 24] == 30)) return 0;
	/* Legacy non-QoS Data from an awake non-shortcut STA stays strictly FIFO
	 * on RX_SLOW_RING and must never trigger a global PE0 Barrier 1 stall. */
	if (fc == 0x08 && !(buffer[offset + 1] & 0x10) && len >= 24 &&
	    (wd & BIT(31)) && (*(u32 *)(buffer + 24) & BIT(28))) {
		u32 mid = buffer[26];
		u32 states_dma = mailbox[106];
		u32 tx_dma = mailbox[187];
		if (mid && mid < 128U && states_dma && tx_dma &&
		    !(*(volatile u32 *)(uncached(states_dma) + RX_PEER_CONFIG + mid * 4) & BIT(31)) &&
		    !*(volatile u32 *)(uncached(tx_dma) + 0xe800 + mid * 16))
			return 0;
	}
	/* Stock control dispatch handles BAR/PS-Poll separately. These four
	 * control subtypes do not advance receive PN/SN or peer PS state. */
	return fc != 0xb4 && fc != 0xc4 && fc != 0xd4 && fc != 0x94;
}

static u32 __attribute__((section(".rxq"), noinline, minsize)) rx_reorder(
	volatile u32 *mailbox, u8 *memory, u32 read, u32 order, struct rx_uplink_batch *batch,
	const u32 *addresses, u32 *submitted)
{
	const volatile struct rtl_ax_pe_mib *mib =
		(const volatile struct rtl_ax_pe_mib *)(memory + RTL_AX_PE_MIB);
	u32 search_limit = mib->rx_reorder_search_limit ? mib->rx_reorder_search_limit : 16U;
	u32 timeout_us = mib->rx_reorder_timeout_us ? mib->rx_reorder_timeout_us :
		(mailbox[2] == 0xb2000000U ? 60000U : 16000U);
	u32 write = mailbox[RTL_AX_RX_WORK_WRITE];
	u32 *search = (void *)(pe_cached(memory) + RTL_AX_RX_REORDER_SEARCH);
	/* Reuse a scan only for the same capture head and BA expectation. */
	u32 key = BIT(23) | (read << 24) | order;
	volatile u32 *bar = (void *)mailbox[2];
	/* Port0 TSF runs in microseconds. Allow a short RX retry to complete
	 * before transferring the entire TID to mac80211's reorder queue. */
	if (search[0] != key) search[2] = bar[0xc438 / 4];
	u32 scan = search[0] == key ? search[1] : (read + 1) & 255;
	search[0] = key;
	sync();
	u8 *states = uncached(mailbox[106]);
	/* Resume beyond this turn's budget; the original BA window is not16. */
	for (u32 budget = 0;
	     scan != write && budget < search_limit; scan = (scan + 1) & 255, budget++) {
		u32 *status = (void *)(memory + RX_STATUS + scan * 4);
		u32 hint = *status;
		if ((hint & RX_NI_PENDING) || hint == RX_ARM_DONE ||
		    hint == RTL_AX_RX_REORDER_HELD) continue;
		/* Hints apply only while this head owns the scan. Its ARM
		 * fallback may change PS/key state before a later head runs.
		 * A candidate always repeats full admission and PN checks. */
		if ((hint & RX_REORDER_HINT) && ((hint >> 12) & 255) == read &&
		    (hint & 4095) != (order & 4095)) continue;
		u32 item = *(u32 *)(memory + RTL_AX_RX_WORK_IDS + scan * 4);
		u32 id = item & ~RTL_AX_RX_WORK_OLD;
		u32 dma = addresses[id];
		u8 *buffer = uncached(dma), *wire;
		u32 wd = *(u32 *)(buffer + 4);
		if (!rx_needs_arm_barrier(mailbox, buffer, wd)) continue;
		u32 prefix[12], bytes, macid;
		if (!rx_frame(mailbox, buffer, &wire, &bytes, &macid, prefix)) {
			if (rx_reorder_must_abort(mailbox, buffer, wd, order >> 16))
				return 0;
			continue;
		}
		u8 *frame = (u8 *)prefix + ((u32)wire & 3);
		u32 ftid = frame[(frame[1] & 3) == 3 ? 30 : 24] & 15;
		u32 same_tid = macid == (order >> 16) && ftid == ((order >> 12) & 15);
		u32 sequence = (frame[22] | (u32)frame[23] << 8) >> 4;
		if (same_tid && sequence != (order & 4095)) {
			*status = RX_REORDER_HINT | (read << 12) | sequence;
			continue;
		}
		if (!same_tid) {
			volatile u32 *other_state = (void *)(states + (macid * 16 + ftid) * 32);
			u32 other_ba = batch->state == other_state ? (BIT(31) | batch->next) : other_state[0];
			if (!(other_ba & BIT(31)) || (other_ba & 4095) != sequence)
				continue;
		}
		/* Each station/TID has independent reorder state. Commit an unrelated
		 * frame only through its complete NI/PN/SN validation. */
		u32 unused = 0, owner = rx_uplink(mailbox, buffer, dma, id, &unused,
						  0, 0, 0, batch, addresses, submitted);
		if (owner == RX_NI_BUSY) {
			/* Retry this untouched slot, not the previous head's cursor. */
			search[1] = scan;
			return 1;
		}
		if (!owner) {
			if (same_tid) return 0;
			continue;
		}
		*status = owner;
		mailbox[191]++;
		if (same_tid) return 1;
		mailbox[RTL_AX_RX_CROSS_TID]++;
	}
	search[1] = scan;
	if (scan != write) return 1;
	/* Capture's cached producer may have been exhausted before another
	 * DMA batch arrived. Check that batch before handing the gap to ARM. */
	if (((write + 1) & 255) != mailbox[RTL_AX_RX_WORK_READ] &&
	    write == mailbox[RTL_AX_RX_WORK_WRITE] &&
	    mailbox[81] == mailbox[RTL_AX_RX_HW_PRODUCER]) {
		mailbox[RTL_AX_RX_HW_PRODUCER] = (bar[0x1218 / 4] >> 16) & 1023;
	}
	/* Finish PE0's known capture batch before giving an SN gap to ARM.
	 * A full work ring must fall back so ARM can release its head. */
	u32 expired = (u32)(bar[0xc438 / 4] - search[2]) >= timeout_us;
	if (((write + 1) & 255) != mailbox[RTL_AX_RX_WORK_READ] &&
	    (write != mailbox[RTL_AX_RX_WORK_WRITE] ||
	     mailbox[81] != mailbox[RTL_AX_RX_HW_PRODUCER] ||
	     !expired))
		return 1;
	if (expired)
		((volatile struct rtl_ax_pe_prof *)(memory + RTL_AX_PE_PROF))->pe0.rx_reorder_expired++;
	return 0;
}

static void __attribute__((noinline, minsize)) rx_status_poll(volatile u32 *mailbox)
{
	volatile u32 *bar = (void *)mailbox[2];
	mailbox[RTL_AX_RX_HW_PRODUCER] = (bar[0x1218 / 4] >> 16) & 1023;
	u32 rdu = bar[0x10b4 / 4] & (BIT(19) | BIT(20));
	if (rdu) {
		mailbox[RTL_AX_RX_RDU] += !!(rdu & BIT(19));
		mailbox[RTL_AX_RPQ_RDU] += !!(rdu & BIT(20));
		bar[0x10b4 / 4] = rdu;
	}
}

static void __attribute__((noinline)) rx_completion_poll(volatile u32 *mailbox, const u32 *addresses)
{
	u8 *memory = (u8 *)mailbox - MAILBOX_OFFSET;
	u32 last_cleared = 0;
	if (mailbox[88]) {
		volatile u32 *vp = (void *)mailbox[88];
		mailbox[91] += ((vp[0x1c / 4] - mailbox[91]) & RTL_AX_NI_TX_MASK);
	}
	rx_buffer_recycle(mailbox, memory, addresses, &last_cleared);
	rx_reorder_ni_recycle(mailbox, memory, addresses, &last_cleared);
	rx_work_recycle(mailbox, memory, addresses, &last_cleared);
	if (last_cleared) {
		/* Drain all cleared RXBD tags to DDR once before pe_rxq() re-exposes them. */
		(void)*(volatile u32 *)uncached(last_cleared);
		sync();
	}
}

static void __attribute__((noinline)) pe_rxq(volatile u32 *mailbox, u32 budget, const u32 *addresses)
{
	if (!mailbox[80]) return;
	u8 *memory = (u8 *)mailbox - MAILBOX_OFFSET;
	u32 slot = mailbox[81], write = mailbox[RTL_AX_RX_WORK_WRITE];
	u32 read = mailbox[RTL_AX_RX_WORK_READ], count = mailbox[RTL_AX_RX_IDLE_COUNT];
	u32 tag = mailbox[82], captured = 0, descriptors = mailbox[134];
	u32 *map = (void *)(pe_cached(memory) + RTL_AX_RX_SLOT_MAP);
	u32 *idle = (void *)(pe_cached(memory) + RTL_AX_RX_IDLE_IDS);
	u32 *work = (void *)(memory + RTL_AX_RX_WORK_IDS);
	volatile u32 *last_desc = 0;
	/* PE0 alone changes these cursors. Publish once after the capture batch;
	 * processing and ARM handoff cannot consume it before this call returns. */
	for (; captured < budget; captured++) {
		if (slot == mailbox[RTL_AX_RX_HW_PRODUCER]) rx_status_poll(mailbox);
		u32 next = (write + 1) & 255;
		if (next == read || mailbox[RTL_AX_RX_HW_PRODUCER] == slot || !count) break;
		u32 id = map[slot];
		u32 info = *(volatile u32 *)uncached(addresses[id]);
		u32 next_tag = tag == 8191 ? 1 : tag + 1;
		if (((info >> 16) & 8191) != next_tag) {
			/* RDU remains observable even inside a cached producer batch. */
			rx_status_poll(mailbox);
			break;
		}
		sync();
		work[write] = id | (rtl_ax_rx_epoch_old(&mailbox[RTL_AX_PE_DFS_EPOCH], slot) ? RTL_AX_RX_WORK_OLD : 0);
		u32 replacement = idle[--count];
		map[slot] = replacement;
		volatile u32 *descriptor = uncached(descriptors + slot * 8);
		descriptor[1] = addresses[replacement];
		last_desc = descriptor;
		write = next;
		tag = next_tag;
		slot = (slot + 1) & 255;
	}
	if (!captured) return;
	/* Drain the DDR RXBD address batch once before returning slots to PCIe. */
	(void)last_desc[1];
	sync();
	mailbox[RTL_AX_RX_IDLE_COUNT] = count;
	mailbox[RTL_AX_RX_WORK_WRITE] = write;
	mailbox[82] = tag;
	mailbox[86] += captured;
	mailbox[81] = slot;
}

static void __attribute__((noinline)) rx_notify_done(volatile u32 *mailbox)
{
	if (mailbox[83] == mailbox[81]) return;
	/* Stock _phl_refill_rxbd updates the batch before notify_rxdone.
	 * Publish on every exit, including a short/unready/full work batch. */
	sync();
	*(volatile u16 *)(mailbox[2] + 0x1218) = mailbox[81];
	mailbox[83] = mailbox[81];
}

static void __attribute__((section(".rxq"), noinline)) pe_rxq_batch(volatile u32 *mailbox, const u32 *addresses)
{
	/* Capture does not process work. One completion snapshot supplies the
	 * entire batch; newer NI/ARM releases are collected on the next turn. */
	rx_completion_poll(mailbox, addresses);
	pe_rxq(mailbox, RX_MPDU_BATCH, addresses);
	rx_notify_done(mailbox);
}

/* Decide whether a PPDU_STAT report can be skipped while NI uplink is active.
 * Reports paired with an ARM-delivered management frame always pass through so
 * rtw89 populates scan/mgmt RSSI without touching per-MACID 8 ms clocks. */
static u32 __attribute__((section(".rxq"), noinline, minsize)) rx_physts_skip(
	volatile u32 *mailbox, u8 *memory, const u8 *buffer, u32 wd,
	struct rx_uplink_batch *batch)
{
	u32 band = (wd >> 22) & 1;

	if (pe_cached(memory)[RTL_AX_RX_MGMT_PPDU + band] == (8U | ((*(u32 *)(buffer + 8) >> 4) & 7)))
		return 0;
	if (!(wd & BIT(23)) || ((mailbox[94] - mailbox[95]) & 255) >= 192)
		return 1;
	u32 bytes = wd & 0x3fff;
	u32 offset = 4 + (wd & BIT(31) ? 32 : 16) +
		((wd >> 14) & 3) * 2 + ((wd >> 28) & 7) * 16;
	if (bytes < 12 || offset + bytes > (*(u32 *)buffer & 0x3fff))
		return 1;
	u32 macid = (buffer[offset] & 15) && (buffer[offset + 8] & 1) &&
		buffer[offset + 9] < 128 ? buffer[offset + 9] : 0;
	u32 now = rx_batch_tsf(mailbox, batch);
	u32 phy_offset = 0, user = 0;
	int ra = rtl_ax_ppdu_ra_layout(buffer + offset, bytes,
		*(u32 *)(buffer + 8) & 15,
		!!(*(u32 *)(buffer + 16) & BIT(0)), &phy_offset, &user) > 0;
	int cfo = ra && (buffer[offset + phy_offset + 8] & 31) == 1 &&
		(user & BIT(1)) && !(user & BIT(4));
	u32 *last = (void *)(memory + RTL_AX_RX_PHYSTS_QUALIFIED_TSF +
		macid * RTL_AX_RX_PHYSTS_CLOCKS * sizeof(u32));
	u32 interval = ((const volatile struct rtl_ax_pe_mib *)(memory + RTL_AX_PE_MIB))->rx_physts_interval_us;
	if (!interval) interval = RTL_AX_RX_PHYSTS_INTERVAL_US;

	/* Occupancy <192 reserves room before any clock advances. */
	if ((last[0] && now - last[0] < interval) &&
	    !(ra && (!last[1] || now - last[1] >= interval)) &&
	    !(cfo && (!last[2] || now - last[2] >= interval)))
		return 1;
	last[0] = now;
	if (ra) last[1] = now;
	if (cfo) last[2] = now;
	return 0;
}

/* Mirror rtw89_core_rx()'s pending management-frame queue per band once a
 * work item commits (never before an ARM-ring-full retry). */
static void __attribute__((section(".rxq"), noinline, minsize)) rx_mgmt_ppdu_track(
	u8 *memory, const u8 *buffer, u32 wd, u32 delivered)
{
	u8 *slot = pe_cached(memory) + RTL_AX_RX_MGMT_PPDU + ((wd >> 22) & 1);
	u32 type = (wd >> 24) & 15;

	if (!type) {
		u32 cnt = (*(u32 *)(buffer + 8) >> 4) & 7;
		if (delivered && (wd & BIT(31)) &&
		    (*(u32 *)buffer & 0x3fff) >= 36 &&
		    !(*(u32 *)(buffer + 20) & 3))
			*slot = 8U | cnt;
		else if (*slot != (8U | cnt))
			*slot = 0;
	} else if (type == 1 && delivered) {
		*slot = 0;
	}
}

static u32 __attribute__((section(".rxq"), noinline, minsize)) pe_rx_work(
	volatile u32 *mailbox, struct rx_uplink_batch *batch, const u32 *addresses,
	u32 *submitted)
{
	u8 *memory = (u8 *)mailbox - MAILBOX_OFFSET;
	/* Only receive-state handlers serialize subsequent WLAN data.
	 * Barrier 1 = hard wait for ARM (active-shortcut fallback, BAR, PS, mgmt).
	 * Barrier 2 = no_ba batching (up to 32 consecutive no_ba/non-barrier frames
	 * in strict FIFO order without allowing shortcutted frames to overtake). */
	u32 software_only = 0, no_ba_batch = 0;
	u32 barrier = mailbox[RTL_AX_RX_ARM_BARRIER];
	if (barrier) {
		if (mailbox[94] == mailbox[95]) {
			mailbox[RTL_AX_RX_ARM_BARRIER] = 0;
			barrier = 0;
		} else {
			if (batch->fe_on) {
				if (barrier == 1U || ((mailbox[94] - mailbox[95]) & 255) >= 32U)
					return 0;
				no_ba_batch = 1;
			} else {
				/* With FE disabled, the ARM ring preserves the order. Keep
				 * the barrier set so re-enabling FE waits for its entire prefix. */
				software_only = 1;
			}
		}
	}
	u32 read = mailbox[RTL_AX_RX_WORK_PROCESS];
	if (read == mailbox[RTL_AX_RX_WORK_WRITE]) return 0;
	/* Lookahead may forward a frame or finish discarding an old retry. */
	u32 completed = *(u32 *)(memory + RX_STATUS + read * 4);
	if ((completed & RX_NI_PENDING) || completed == RX_ARM_DONE ||
	    completed == RTL_AX_RX_REORDER_HELD) {
		if (no_ba_batch) return 0;
		goto advance;
	}
	u32 item = *(u32 *)(memory + RTL_AX_RX_WORK_IDS + read * 4), id = item & ~RTL_AX_RX_WORK_OLD;
	u32 buffer_dma = addresses[id];
	u8 *buffer = uncached(buffer_dma);
	u32 wd = *(u32 *)(buffer + 4), type = (wd >> 24) & 15;
	u32 drop_fast = ((item & RTL_AX_RX_WORK_OLD) && type == 8) ||
		(!type && (!(wd & 0x3fff) ||
		 (((*(u32 *)(buffer + 16) & (BIT(0) | BIT(9))) != BIT(0)) &&
		  rx_can_drop(buffer, wd))));
	u32 physts_skip = !drop_fast && type == 1 && !software_only && mailbox[88] && mailbox[93] ?
		rx_physts_skip(mailbox, memory, buffer, wd, batch) : 0;
	u32 reorder = 0, no_ba = 0, keep_held = 0;
	u32 owner = (drop_fast || physts_skip) ? RX_ARM_DONE :
		(software_only || type) ? 0 :
		rx_uplink(mailbox, buffer, buffer_dma, id, &reorder, &no_ba,
			  &keep_held, no_ba_batch, batch, addresses, submitted);
	/* NI congestion (or shortcut-eligible frame behind a no_ba batch) retains
	 * the untouched head until NI or ARM drains. */
	if (owner == RX_NI_BUSY) return 0;
	if (reorder) {
		u32 prof_on = ((const volatile struct rtl_ax_pe_mib *)(memory + RTL_AX_PE_MIB))->prof_enable;
		u32 pt0 = prof_on ? wfo_hw_ns() : 0;
		u32 retry = rx_reorder(mailbox, memory, read, reorder, batch, addresses, submitted);
		if (prof_on)
			pe_prof_end(&((volatile struct rtl_ax_pe_prof *)(memory + RTL_AX_PE_PROF))->pe0.rx_reorder, pt0);
		if (retry) return 0;
	}
	if (!owner) {
		u32 need_b = rx_needs_arm_barrier(mailbox, buffer, wd);
		if (!no_ba && !keep_held && !type && !software_only &&
		    rx_reorder_hdr(memory)->held_mask && need_b) {
			if (rx_reorder_flush_for_frame(mailbox, memory, buffer, wd,
						       addresses, batch, submitted) == 2U)
				return 0;
		}
		u32 producer = mailbox[94];
		if (((producer + 1) & 255) == mailbox[95]) return 0;
		/* The ARM exception handler synchronizes PN/SN before dispatch. */
		rx_uplink_publish(mailbox, batch);
		*(u32 *)(memory + RX_STATUS + read * 4) = 0;
		u32 next_barrier = no_ba ? 2U : (need_b ? 1U : 0U);
		*(u32 *)(memory + RX_SLOW_RING + producer * 4) = read;
		sync();
		mailbox[94] = (producer + 1) & 255;
		if (next_barrier == 1U || (next_barrier == 2U && !barrier)) {
			mailbox[RTL_AX_RX_ARM_BARRIER] = next_barrier;
			if (next_barrier == 1U) {
				u32 bmid = (!type && (wd & BIT(31)) &&
					    (*(u32 *)(buffer + 24) & BIT(28))) ? buffer[26] : 0;
				pe_log_mb(mailbox, RTL_PE_LOG_EV_BARRIER, type, bmid,
					  wd, *(u32 *)(buffer + 16));
			}
		}
		sync();
		if (producer == mailbox[95]) pe_event(mailbox);
	} else {
		*(u32 *)(memory + RX_STATUS + read * 4) = owner;
	}
	if (*(u32 *)(pe_cached(memory) + RTL_AX_RX_MGMT_PPDU) || (!owner && !type && (wd & BIT(31))))
		rx_mgmt_ppdu_track(memory, buffer, wd, !owner);
	/* The next capture turn may recycle payloads behind this cursor. */
advance:
	*(u32 *)(pe_cached(memory) + RTL_AX_RX_REORDER_SEARCH) = 0;
	mailbox[RTL_AX_RX_WORK_PROCESS] = (read + 1) & 255;
	return 1;
}

static void __attribute__((section(".rxq"), noinline)) pe_rx_work_batch(volatile u32 *mailbox, const u32 *addresses)
{
	u8 *memory = (u8 *)mailbox - MAILBOX_OFFSET;
	struct rtl_ax_rx_reorder_hdr *hdr = rx_reorder_hdr(memory);
	u32 has_work = mailbox[RTL_AX_RX_WORK_PROCESS] != mailbox[RTL_AX_RX_WORK_WRITE];
	u32 has_held = hdr->held_mask;
	if (!has_work && !has_held) return;
	const volatile struct rtl_ax_pe_mib *mib =
		(const volatile struct rtl_ax_pe_mib *)(memory + RTL_AX_PE_MIB);
	struct rx_uplink_batch batch;
	batch.state = 0;
	batch.epp_peak = ~0U;
	batch.drain_budget = RX_MPDU_BATCH;
	batch.now_tsf = 0;
	batch.fe_on = rx_fe_enabled();
	batch.uplink_on = mailbox[88] && mailbox[93] && batch.fe_on;
	batch.reorder_ring = mib->rx_reorder_ring;
	batch.epp_gate = mib->rx_epp_gate ? mib->rx_epp_gate : RTL_QM_EPP_GATE;
	u32 submitted = mailbox[90];
	u32 pre_busy = 0;
	if (has_held && hdr->drain_pending) {
		hdr->drain_pending = 0;
		pre_busy = rx_reorder_poll(mailbox, memory, addresses, &batch, &submitted, 0);
	}
	if (has_work && !pre_busy) {
#pragma clang loop unroll(disable)
		while (batch.drain_budget) {
			if (!pe_rx_work(mailbox, &batch, addresses, &submitted)) break;
			if (batch.drain_budget) batch.drain_budget--;
			if ((u32)(mailbox[90] - submitted) >= 64U) {
				rx_uplink_publish(mailbox, &batch);
				rx_ni_publish(mailbox);
				submitted = mailbox[90];
			}
		}
	}
	if (hdr->held_mask && !pre_busy && !hdr->drain_pending) {
		if (!batch.drain_budget) batch.drain_budget = 4U;
		rx_reorder_poll(mailbox, memory, addresses, &batch, &submitted, 1);
	}
	rx_uplink_publish(mailbox, &batch);
	if (submitted != mailbox[90]) rx_ni_publish(mailbox);
}
