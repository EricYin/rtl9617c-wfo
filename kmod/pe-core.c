// SPDX-License-Identifier: GPL-2.0-only
/*
 * Realtek RTL9617C Packet Engine (PE0/PE1) firmware loader for Wi-Fi Hardware
 * Offload (WFO). Reset, SRAM and ATU sequencing follows taurus_pe_reset and
 * PonWRT v0.9.0 pe-core.
 */
#include <linux/export.h>
#include <linux/firmware.h>
#include <linux/kobject.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/slab.h>
#include <linux/rtl9617c/pe_probe.h>

#define RTL9617C_PE_RX_FW		"rtl9617c/pe-radio-rx.bin"
#define RTL9617C_PE_TX_FW		"rtl9617c/pe-radio-tx.bin"
MODULE_FIRMWARE(RTL9617C_PE_RX_FW);
MODULE_FIRMWARE(RTL9617C_PE_TX_FW);
#define RTL9617C_PE_FW_MIN_BYTES	0x388U
#define RTL9617C_PE_FW_MAX_BYTES	0x8000U

#define TAURUS_GLB_BIST_OFF		0x004U
#define TAURUS_GLB_RST_OFF		0x098U
#define TAURUS_GLB_CFG_OFF		0x0c0U
#define TAURUS_GLB_CFG_PD_OFFLOAD(c)	BIT(28 + (c))
#define TAURUS_GLB_PEDIV_OFF		0x210U
#define TAURUS_GLB_FPLL0_REG_OFF	0x240U
#define TAURUS_GLB_PEDIV_ADDR		0xf4320210UL
#define TAURUS_GLB_FPLL0_OFF		0x30U
#define TAURUS_PEDIV_FPLL_DIV_MASK	0x3fU
#define TAURUS_PEDIV_FPLL_DIV_DEF	0x04U
#define TAURUS_PEDIV_OFFLOAD_SEL_BIT	BIT(6)
#define TAURUS_FPLL_RSTB_MASK		(0x3U << 10)
#define TAURUS_RST_ALL_RCPU_MASK	(BIT(20) | BIT(21))

static u32 pe_probe_read_reset(struct pe_probe *pe)
{
	u32 val = 0;

	if (pe->glb) {
		regmap_read(pe->glb, TAURUS_GLB_RST_OFF, &val);
		return val;
	}
	return readl(pe->reset);
}

static int pe_probe_access(struct pe_probe *pe, u32 command)
{
	u32 state;

	writel(command, pe->atu);
	return readl_poll_timeout(pe->atu, state,
				  !(state & (BIT(30) | BIT(31))), 1, 10000);
}

static void pe_probe_reset(struct pe_probe *pe, u32 bits)
{
	if (pe->glb) {
		u32 val = 0;

		regmap_update_bits(pe->glb, TAURUS_GLB_RST_OFF,
				   pe->reset_mask, bits);
		regmap_read(pe->glb, TAURUS_GLB_RST_OFF, &val);
		return;
	}
	writel((readl(pe->reset) & ~pe->reset_mask) | bits, pe->reset);
	readl(pe->reset);
}

static void pe_probe_ungate_clk(struct pe_probe *pe)
{
	if (pe->glb) {
		u32 val = 0;

		regmap_update_bits(pe->glb, TAURUS_GLB_CFG_OFF,
				   TAURUS_GLB_CFG_PD_OFFLOAD(pe->core), 0);
		regmap_read(pe->glb, TAURUS_GLB_CFG_OFF, &val);
		return;
	}
	{
		void __iomem *cfg = ioremap(0xf4320000UL + TAURUS_GLB_CFG_OFF, 4);

		if (cfg) {
			writel(readl(cfg) & ~TAURUS_GLB_CFG_PD_OFFLOAD(pe->core), cfg);
			readl(cfg);
			iounmap(cfg);
		}
	}
}

/*
 * Quiesce one or both live Taroko PE cores into an on-chip IMEM-only spin loop
 * (zero external AXI reads/writes) before asserting TAURUS_GLB_RST_OFF.
 * Asserting PE wrapper reset while a live core has an in-flight AXI transaction
 * to DDR/NI/PCIe can permanently wedge that core's SoC AXI crossbar port.
 */
static void pe_probe_park_engines_locked(struct pe_probe * const engines[2])
{
	unsigned int core, pending = 0;
	ktime_t deadline;

	for (core = 0; core < 2; core++) {
		struct pe_probe *pe = engines[core];
		u8 *ctrl;

		if (!pe || !pe->memory || !pe->configured)
			continue;
		if (pe_probe_read_reset(pe) & BIT(20 + pe->core))
			continue;
		ctrl = pe->memory + PE_PROBE_MAILBOX;
		dma_rmb();
		if (get_unaligned_le32(ctrl) != PE_PROBE_MAGIC)
			continue;
		if (get_unaligned_le32(ctrl + 36))
			continue;
		if (get_unaligned_le32(ctrl + PE_PROBE_DEBUG_CMD_WORD * 4) ==
		    PE_PROBE_DEBUG_PARKED)
			continue;
		put_unaligned_le32(PE_PROBE_DEBUG_PARK,
				   ctrl + PE_PROBE_DEBUG_CMD_WORD * 4);
		pending |= BIT(core);
	}
	if (!pending)
		return;

	dma_wmb();
	deadline = ktime_add_ms(ktime_get(), 25);
	while (pending) {
		for (core = 0; core < 2; core++) {
			struct pe_probe *pe = engines[core];
			u8 *ctrl;
			u32 cmd;

			if (!(pending & BIT(core)))
				continue;
			ctrl = pe->memory + PE_PROBE_MAILBOX;
			dma_rmb();
			cmd = get_unaligned_le32(ctrl +
						 PE_PROBE_DEBUG_CMD_WORD * 4);
			if (cmd == PE_PROBE_DEBUG_PARKED ||
			    get_unaligned_le32(ctrl + 36))
				pending &= ~BIT(core);
		}
		if (!pending)
			break;
		if (ktime_after(ktime_get(), deadline))
			break;
		usleep_range(20, 50);
	}

	/* Allow parked core's uncached read-back + sync to enter IMEM spin. */
	udelay(50);

	for (core = 0; core < 2; core++) {
		if (pending & BIT(core))
			pr_info("rtl9617c-pe-radio: PE%u IMEM park timed out (core hung?); resetting anyway\n",
				engines[core]->core);
	}
}

static void pe_probe_core_stop(struct pe_probe *pe)
{
	struct pe_probe *pair[2] = { NULL, NULL };

	if (!pe->configured)
		return;
	pair[pe->core < 2 ? pe->core : 0] = pe;
	pe_probe_park_engines_locked(pair);
	/* Assert RCPU reset first so MIPS core halts before PE wrapper reset. */
	pe_probe_reset(pe, BIT(20 + pe->core));
	udelay(100);
	pe_probe_reset(pe, pe->reset_mask);
	writel(readl(pe->ram) | BIT(5), pe->ram);
	readl(pe->ram);
	udelay(1000);
}

static void pe_probe_ensure_fpll_clk(struct pe_probe *pe)
{
	void __iomem *clk_regs;
	u32 pediv = 0, fpll0 = 0, rst;

	if (pe->glb) {
		u32 mask = TAURUS_PEDIV_OFFLOAD_SEL_BIT, val = 0;

		regmap_read(pe->glb, TAURUS_GLB_PEDIV_OFF, &pediv);
		if (!(pediv & TAURUS_PEDIV_OFFLOAD_SEL_BIT))
			return;
		regmap_read(pe->glb, TAURUS_GLB_FPLL0_REG_OFF, &fpll0);
		rst = pe_probe_read_reset(pe);
		if (!(fpll0 & TAURUS_FPLL_RSTB_MASK) ||
		    (rst & TAURUS_RST_ALL_RCPU_MASK) != TAURUS_RST_ALL_RCPU_MASK) {
			pr_warn("rtl9617c-pe-radio: PE%u keeping PEDIV.offload_sel=1 (fpll0=0x%08x rst=0x%08x)\n",
				pe->core, fpll0, rst);
			return;
		}
		if (!(pediv & TAURUS_PEDIV_FPLL_DIV_MASK)) {
			mask |= TAURUS_PEDIV_FPLL_DIV_MASK;
			val |= TAURUS_PEDIV_FPLL_DIV_DEF;
		}
		regmap_update_bits(pe->glb, TAURUS_GLB_PEDIV_OFF, mask, val);
		regmap_read(pe->glb, TAURUS_GLB_PEDIV_OFF, &pediv);
		udelay(20);
		pr_info("rtl9617c-pe-radio: PE%u switched PE clock mux from CPLL to FPLL (PEDIV=0x%08x)\n",
			pe->core, pediv);
		return;
	}

	clk_regs = ioremap(TAURUS_GLB_PEDIV_ADDR, 0x34);
	if (!clk_regs)
		return;

	pediv = readl(clk_regs);
	if (!(pediv & TAURUS_PEDIV_OFFLOAD_SEL_BIT))
		goto out;

	/*
	 * Switch shared mux_pe from CPLL (div_c2f) back to FPLL (div_fpll)
	 * only when FPLL is active and both Taroko RCPU cores are held in
	 * reset so an active sibling PE is never glitched.
	 */
	fpll0 = readl(clk_regs + TAURUS_GLB_FPLL0_OFF);
	rst = pe_probe_read_reset(pe);
	if (!(fpll0 & TAURUS_FPLL_RSTB_MASK) ||
	    (rst & TAURUS_RST_ALL_RCPU_MASK) != TAURUS_RST_ALL_RCPU_MASK) {
		pr_warn("rtl9617c-pe-radio: PE%u keeping PEDIV.offload_sel=1 (fpll0=0x%08x rst=0x%08x)\n",
			pe->core, fpll0, rst);
		goto out;
	}

	if (!(pediv & TAURUS_PEDIV_FPLL_DIV_MASK))
		pediv |= TAURUS_PEDIV_FPLL_DIV_DEF;
	pediv &= ~TAURUS_PEDIV_OFFLOAD_SEL_BIT;
	writel(pediv, clk_regs);
	readl(clk_regs);
	udelay(20);
	pr_info("rtl9617c-pe-radio: PE%u switched PE clock mux from CPLL to FPLL (PEDIV=0x%08x)\n",
		pe->core, readl(clk_regs));
out:
	iounmap(clk_regs);
}

static struct pe_probe *pe_engines[2];
static struct pe_probe *pe_slot_owner[2][2];
static unsigned int pe_engine_users[2];
static bool pe_slot_used[2][2];
static bool pe_engine_hw_dirty[2];
/*
 * Lock ordering (strictly acyclic):
 *   pe_lifecycle_lock -> kernfs (sysfs create/remove) -> pe_engine_lock -> pe_fault_lock
 * stats_show() only takes pe_engine_lock, never pe_lifecycle_lock;
 * recover_store() takes no locks at all; and
 * device_create_file()/device_remove_file()/platform_device_unregister() are
 * never called while holding pe_engine_lock.
 */
static DEFINE_MUTEX(pe_lifecycle_lock);
static DEFINE_MUTEX(pe_engine_lock);
static DEFINE_SPINLOCK(pe_fault_lock);
static u32 pe_fault_notify_address;
static u32 pe_pelog_mask = RTL_PE_LOG_DEFAULT_MASK;
static u32 pe_last_exc_cause[2];
static u32 pe_last_exc_epc[2];
static u32 pe_last_exc_badvaddr[2];
static u32 pe_last_exc_status[2];
static const struct pe_probe_wdt_ops *pe_wdt_ops;

void pe_probe_set_wdt_ops(const struct pe_probe_wdt_ops *ops)
{
	WRITE_ONCE(pe_wdt_ops, ops);
}

static void pe_probe_read_stats_locked(unsigned int core,
				       const struct pe_probe *pe_engine,
				       struct pe_probe_core_stats *out)
{
	unsigned long flags;

	memset(out, 0, sizeof(*out));
	if (pe_engine && pe_engine->memory && pe_engine->configured) {
		const u8 *ctrl = pe_engine->memory + PE_PROBE_MAILBOX;
		u32 magic, fault;

		out->configured = true;
		dma_rmb();
		magic = get_unaligned_le32(ctrl);
		fault = get_unaligned_le32(ctrl + 36);

		out->fault = (fault != 0);
		out->running = (magic == PE_PROBE_MAGIC && !out->fault);
		out->cp0_prid = get_unaligned_le32(ctrl + 48 * 4);
		out->heartbeat = get_unaligned_le32(ctrl + 150 * 4);
		out->uptime_ms = get_unaligned_le32(ctrl + 151 * 4);
		out->window_cycles = get_unaligned_le32(ctrl + 152 * 4);
		out->busy_cycles = get_unaligned_le32(ctrl + 153 * 4);
		out->util_permille = min_t(u32,
					   get_unaligned_le32(ctrl + 154 * 4),
					   1000U);
		if (out->fault) {
			out->exc_cause = get_unaligned_le32(ctrl + 20);
			out->exc_epc = get_unaligned_le32(ctrl + 24);
			out->exc_badvaddr = get_unaligned_le32(ctrl + 28);
			out->exc_status = get_unaligned_le32(ctrl + 32);
			return;
		}
		if (out->running)
			return;
	}

	if (core < 2) {
		spin_lock_irqsave(&pe_fault_lock, flags);
		out->exc_cause = pe_last_exc_cause[core];
		out->exc_epc = pe_last_exc_epc[core];
		out->exc_badvaddr = pe_last_exc_badvaddr[core];
		out->exc_status = pe_last_exc_status[core];
		spin_unlock_irqrestore(&pe_fault_lock, flags);
	}
}

int pe_probe_get_core_stats(unsigned int core, struct pe_probe_core_stats *out)
{
	struct pe_probe *pe_engine;

	if (core >= 2 || !out)
		return -EINVAL;

	mutex_lock(&pe_engine_lock);
	pe_engine = pe_engines[core];
	pe_probe_read_stats_locked(core, pe_engine, out);
	mutex_unlock(&pe_engine_lock);
	return pe_engine ? 0 : -ENODEV;
}

static ssize_t stats_show(struct device *dev, struct device_attribute *attr,
			  char *buf)
{
	struct platform_device *pdev = to_platform_device(dev);
	struct pe_probe_core_stats st;
	const struct pe_probe_wdt_ops *ops;
	const char *state;
	int len = 0;

	if (pdev->id < 0 || pdev->id >= 2)
		return -ENODEV;

	pe_probe_get_core_stats((unsigned int)pdev->id, &st);
	state = st.fault ? "fault" : (st.running ? "running" : "stopped");

	len += sysfs_emit_at(buf, len, "state=%s\n", state);
	len += sysfs_emit_at(buf, len, "mode=wifi_wfo\n");
	len += sysfs_emit_at(buf, len, "cp0_prid=0x%08x\n", st.cp0_prid);
	len += sysfs_emit_at(buf, len, "heartbeat=%u\n", st.heartbeat);
	len += sysfs_emit_at(buf, len, "uptime_ms=%u\n", st.uptime_ms);
	len += sysfs_emit_at(buf, len, "window_cycles=%u\n", st.window_cycles);
	len += sysfs_emit_at(buf, len, "busy_cycles=%u\n", st.busy_cycles);
	len += sysfs_emit_at(buf, len, "util_permille=%u\n", st.util_permille);
	len += sysfs_emit_at(buf, len, "hb_interval_ms=100\n");
	len += sysfs_emit_at(buf, len, "exc_cause=0x%08x\n", st.exc_cause);
	len += sysfs_emit_at(buf, len, "exc_epc=0x%08x\n", st.exc_epc);
	len += sysfs_emit_at(buf, len, "exc_badvaddr=0x%08x\n", st.exc_badvaddr);
	len += sysfs_emit_at(buf, len, "exc_status=0x%08x\n", st.exc_status);

	ops = READ_ONCE(pe_wdt_ops);
	if (ops && ops->get_info) {
		struct pe_probe_wdt_info wdt = {};

		ops->get_info(&wdt);
		len += sysfs_emit_at(buf, len, "watchdog_state=%s\n",
				     wdt.state ? wdt.state : "unknown");
		len += sysfs_emit_at(buf, len, "recovery_count=%u\n",
				     wdt.recoveries);
		len += sysfs_emit_at(buf, len, "recovery_failures=%u\n",
				     wdt.failures);
		len += sysfs_emit_at(buf, len, "hang_count=%u\n",
				     wdt.hangs);
		len += sysfs_emit_at(buf, len, "fault_count=%u\n",
				     wdt.faults);
		len += sysfs_emit_at(buf, len, "last_recovery_reason=%s\n",
				     wdt.last_reason ? wdt.last_reason : "none");
		len += sysfs_emit_at(buf, len, "last_recovery_ms=%u\n",
				     wdt.last_ms);
	}
	return len;
}
static DEVICE_ATTR_RO(stats);

static ssize_t recover_store(struct device *dev, struct device_attribute *attr,
			     const char *buf, size_t count)
{
	struct platform_device *pdev = to_platform_device(dev);
	const struct pe_probe_wdt_ops *ops;

	if (pdev->id < 0 || pdev->id >= 2)
		return -ENODEV;

	/* Never hold pe-core locks here: request_recover schedules async work. */
	ops = READ_ONCE(pe_wdt_ops);
	if (!ops || !ops->request_recover)
		return -EOPNOTSUPP;
	ops->request_recover((unsigned int)pdev->id, "sysfs");
	return count;
}
static DEVICE_ATTR_WO(recover);

static void pe_probe_core_free(struct pe_probe *pe)
{
	unsigned int index, i;

	pe_probe_core_stop(pe);
	if (pe->configured || (pe->core < 2 && pe_engine_hw_dirty[pe->core])) {
		for (index = 0; index < 6; index++) {
			for (i = 0; i < 7; i++)
				writel(pe->entries[index][i],
				       pe->atu + 4 + i * 4);
			pe_probe_access(pe, (pe->staging[0] & 255) |
					(index << 24) | BIT(31));
		}
		writel(pe->ram_saved, pe->ram);
		/* Keep the PE core held in reset after teardown; never un-reset
		 * it before freeing its ATU/coherent DDR backing memory.
		 */
		pe_probe_reset(pe, pe->reset_mask);
		writel(readl(pe->ram) | BIT(5), pe->ram);
		udelay(1000);
		pe->configured = false;
		if (pe->core < 2)
			pe_engine_hw_dirty[pe->core] = false;
	}
	if (pe->staging_saved) {
		for (i = 1; i < 8; i++)
			writel(pe->staging[i], pe->atu + i * 4);
		writel(pe->staging[0] & ~(BIT(30) | BIT(31)), pe->atu);
	}
	if (pe->memory)
		dma_free_coherent(&pe->device->dev, PE_PROBE_BYTES,
				  pe->memory, pe->dma);
	if (pe->recover_file && pe->device) {
		device_remove_file(&pe->device->dev, &dev_attr_recover);
		pe->recover_file = false;
	}
	if (pe->stats_file && pe->device) {
		device_remove_file(&pe->device->dev, &dev_attr_stats);
		pe->stats_file = false;
	}
	if (pe->device)
		platform_device_unregister(pe->device);
	if (pe->ram)
		iounmap(pe->ram);
	if (pe->debug)
		iounmap(pe->debug);
	if (pe->atu)
		iounmap(pe->atu);
	if (pe->reset)
		iounmap(pe->reset);
}

static bool pe_probe_dma_overlaps_atu(u64 start, u64 end)
{
	static const struct {
		u64 base;
		u64 len;
	} atu_windows[] = {
		{ 0x0fc00000ULL, 0x00010000ULL },
		{ 0x10000000ULL, 0x00100000ULL },
		{ 0x11000000ULL, 0x00100000ULL },
		{ 0x12000000ULL, 0x00100000ULL },
		{ 0x13000000ULL, 0x00100000ULL },
		{ 0x1fc00000ULL, 0x00010000ULL },
	};
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(atu_windows); i++) {
		if (start < atu_windows[i].base + atu_windows[i].len &&
		    end > atu_windows[i].base)
			return true;
	}
	return false;
}

static void *pe_probe_dma_alloc_safe(struct device *dev, size_t size,
				     dma_addr_t *dma_out, size_t align)
{
	struct {
		void *mem;
		dma_addr_t dma;
	} rejected[16];
	unsigned int nrej = 0, i;
	void *ret = NULL;

	for (i = 0; i < ARRAY_SIZE(rejected); i++) {
		dma_addr_t dma = 0;
		void *mem = dma_alloc_coherent(dev, size, &dma, GFP_KERNEL);

		if (!mem)
			break;
		if ((!align || IS_ALIGNED(dma, align)) &&
		    (u64)dma + size >= (u64)dma &&
		    (u64)dma + size <= 0x20000000ULL &&
		    !pe_probe_dma_overlaps_atu(dma, (u64)dma + size)) {
			*dma_out = dma;
			ret = mem;
			break;
		}
		rejected[nrej].mem = mem;
		rejected[nrej].dma = dma;
		nrej++;
	}
	for (i = 0; i < nrej; i++)
		dma_free_coherent(dev, size, rejected[i].mem, rejected[i].dma);
	return ret;
}

static int pe_probe_core_alloc(struct pe_probe *pe)
{
	unsigned int i, index;
	int ret;

	struct regmap *glb;

	glb = syscon_regmap_lookup_by_compatible("realtek,taurus-soc");
	if (!IS_ERR(glb))
		pe->glb = glb;
	else
		pe->reset = ioremap(0xf4320098, 4);
	pe->reset_mask = BIT(18 + pe->core) | BIT(20 + pe->core);
	pe->atu = ioremap(0x90300000 + pe->core * 0x100, 0x20);
	pe->ram = ioremap(0x9030306c + pe->core * 8, 4);
	pe->debug = ioremap(0x90303050, 8);
	if ((!pe->glb && !pe->reset) || !pe->atu || !pe->ram || !pe->debug)
		return -ENOMEM;

	/* Ungate PE clock before reading SRAM/ATU registers to avoid SError/timeout */
	pe_probe_ungate_clk(pe);

	pe->reset_saved = pe_probe_read_reset(pe);
	pe->ram_saved = readl(pe->ram);
	for (i = 0; i < 8; i++)
		pe->staging[i] = readl(pe->atu + i * 4);

	/* Fail gracefully if wired rtl9617c-pe.ko or bootloader already owns PE. */
	if (!(pe->reset_saved & BIT(20 + pe->core)) || (pe->staging[0] & 14))
		return -EBUSY;

	pe->staging_saved = true;

	for (index = 0; index < 6; index++) {
		ret = pe_probe_access(pe, (pe->staging[0] & 255) |
				      (index << 24) | BIT(30));
		if (ret)
			return ret;
		for (i = 0; i < 7; i++)
			pe->entries[index][i] = readl(pe->atu + 4 + i * 4);
	}

	pe->device = platform_device_register_simple("rtl9617c-pe-radio",
						     pe->core, NULL, 0);
	if (IS_ERR(pe->device)) {
		ret = PTR_ERR(pe->device);
		pe->device = NULL;
		return ret;
	}
	ret = device_create_file(&pe->device->dev, &dev_attr_stats);
	if (!ret)
		pe->stats_file = true;
	ret = device_create_file(&pe->device->dev, &dev_attr_recover);
	if (!ret)
		pe->recover_file = true;
	ret = dma_coerce_mask_and_coherent(&pe->device->dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;
	pe->memory = pe_probe_dma_alloc_safe(&pe->device->dev, PE_PROBE_BYTES,
					     &pe->dma, SZ_64K);
	if (!pe->memory) {
		pr_err("rtl9617c-pe-radio: PE%u failed to allocate safe 512M non-ATU engine DMA\n",
		       pe->core);
		return -ENOMEM;
	}
	memset(pe->memory, 0, PE_PROBE_BYTES);
	return 0;
}

/*
 * Program the Taroko CP3 ATU windows. Windows 2 and 3 are the radio BAR2
 * apertures for slot 0 and slot 1. Because each PE engine is shared by both
 * radios, both BAR2 values must be present at the same time; using only the
 * most recently registered slot leaves the other radio pointed at the
 * RTL9617C default and makes its first PE BAR read hang.
 */
static int pe_probe_program_atu_window(struct pe_probe *pe, unsigned int index)
{
	/*
	 * Stock DSP CP3 windows use 28-bit addresses:
	 *  0: 0x1fc00000 -> pe->dma         (reset vector, 64 KiB)
	 *  1: 0x10000000 -> 0xf4300000      (NI/QM/PER MMIO, 1 MiB)
	 *  2: 0x11000000 -> radio slot 0 BAR2 (1 MiB)
	 *  3: 0x12000000 -> radio slot 1 BAR2 (1 MiB)
	 *  4: 0x13000000 -> 0xf7000000      (DMA LSO MMIO, 1 MiB)
	 *  5: 0x0fc00000 -> pe->dma         (IMEM fill alias, 64 KiB)
	 */
	static const u32 input[]  = { 0x1fc0, 0x1000, 0x1100, 0x1200, 0x1300, 0x0fc0 };
	static const u32 output[] = { 0,      0xf430, 0xa040, 0xb040, 0xf700, 0 };
	unsigned int i;
	u32 out;

	if (index >= 6)
		return -EINVAL;

	out = output[index];
	if (index == 2 && pe->bar2_phys[0])
		out = pe->bar2_phys[0] >> 16;
	else if (index == 3 && pe->bar2_phys[1])
		out = pe->bar2_phys[1] >> 16;

	writel(input[index], pe->atu + 4);
	writel(index && index != 5 ? 0xfff0 : 0xffff, pe->atu + 8);
	writel(index && index != 5 ? out : pe->dma >> 16,
	       pe->atu + 12);
	for (i = 3; i < 7; i++)
		writel(pe->entries[0][i], pe->atu + 4 + i * 4);
	return pe_probe_access(pe, (pe->staging[0] & 255) | 63 |
			       (index << 24) | BIT(31));
}

static int pe_probe_program_atu(struct pe_probe *pe)
{
	unsigned int index;
	int ret;

	for (index = 0; index < 6; index++) {
		ret = pe_probe_program_atu_window(pe, index);
		if (ret)
			return ret;
	}
	return 0;
}

int pe_probe_set_bar(struct pe_probe *pe, u32 bar2_phys)
{
	struct pe_probe *pe_engine;
	int ret = 0;

	if (!pe || pe->core >= 2 || pe->slot >= 2 || !pe->device)
		return -EINVAL;
	/* Radio BAR2 is 1 MiB aligned; ATU window output uses its high 16 bits. */
	if (!bar2_phys || !IS_ALIGNED(bar2_phys, SZ_1M))
		return -EINVAL;

	mutex_lock(&pe_engine_lock);
	pe->bar2_phys[pe->slot] = bar2_phys;
	pe_engine = pe_engines[pe->core];
	if (pe_engine) {
		pe_engine->bar2_phys[pe->slot] = bar2_phys;
		/*
		 * A radio may register after the shared engine was already booted
		 * for the other slot. Update only this slot's window (2 + slot)
		 * so we never disturb live ATU windows 0, 1, 4, 5 or the peer
		 * radio's active window while the PE is executing.
		 */
		if (pe_engine->configured)
			ret = pe_probe_program_atu_window(pe_engine, 2 + pe->slot);
	}
	mutex_unlock(&pe_engine_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(pe_probe_set_bar);

static int pe_probe_core_start(struct pe_probe *pe)
{
	void __iomem *bist;
	u32 bist_control;
	int ret;

	pe->configured = true;
	if (pe->core < 2)
		pe_engine_hw_dirty[pe->core] = true;
	pe_probe_ungate_clk(pe);
	pe_probe_core_stop(pe);
	pe_probe_ensure_fpll_clk(pe);

	if (pe->glb) {
		regmap_update_bits(pe->glb, TAURUS_GLB_BIST_OFF, BIT(18), 0);
		regmap_read(pe->glb, TAURUS_GLB_BIST_OFF, &bist_control);
	} else {
		bist = ioremap(0xf4320004, 4);
		if (!bist)
			return -ENOMEM;
		bist_control = readl(bist);
		writel(bist_control & ~BIT(18), bist);
		readl(bist);
		iounmap(bist);
	}

	ret = pe_probe_program_atu(pe);
	if (ret)
		return ret;

	writel(readl(pe->ram) & ~BIT(5), pe->ram);
	pe_probe_reset(pe, BIT(20 + pe->core));
	udelay(1000);
	pe_probe_reset(pe, 0);
	return 0;
}

unsigned int pe_probe_report_faults(void)
{
	unsigned int core, mask = 0;
	unsigned long flags;

	spin_lock_irqsave(&pe_fault_lock, flags);
	for (core = 0; core < 2; core++) {
		struct pe_probe *pe = READ_ONCE(pe_engines[core]);
		u8 *control;
		u32 cause, epc, badvaddr, status;

		if (!pe || !pe->configured)
			continue;
		control = pe->memory + PE_PROBE_MAILBOX;
		if (!get_unaligned_le32(control + 36))
			continue;
		dma_rmb();
		mask |= BIT(core);
		if (pe->fault_reported)
			continue;
		pe->fault_reported = true;
		cause = get_unaligned_le32(control + 20);
		epc = get_unaligned_le32(control + 24);
		badvaddr = get_unaligned_le32(control + 28);
		status = get_unaligned_le32(control + 32);
		pe_last_exc_cause[core] = cause;
		pe_last_exc_epc[core] = epc;
		pe_last_exc_badvaddr[core] = badvaddr;
		pe_last_exc_status[core] = status;
		pr_err("rtl9617c-pe-radio: PE%u exception Cause=%08x EPC=%08x BadVAddr=%08x Status=%08x AXI_ctrl=%08x AXI_debug=%08x\n",
		       core, cause, epc, badvaddr, status,
		       readl(pe->debug), readl(pe->debug + 4));
	}
	spin_unlock_irqrestore(&pe_fault_lock, flags);
	return mask;
}

int pe_probe_inject_debug(unsigned int core, u32 cmd)
{
	struct pe_probe *pe_engine;
	int ret = 0;

	if (core >= 2)
		return -EINVAL;

	mutex_lock(&pe_engine_lock);
	pe_engine = pe_engines[core];
	if (!pe_engine || !pe_engine->memory || !pe_engine->configured) {
		ret = -ENODEV;
	} else {
		put_unaligned_le32(cmd, pe_engine->memory + PE_PROBE_MAILBOX +
				   PE_PROBE_DEBUG_CMD_WORD * 4);
		dma_wmb();
	}
	mutex_unlock(&pe_engine_lock);
	return ret;
}

void pe_probe_uevent(unsigned int core, char *envp[])
{
	struct pe_probe *pe_engine;
	struct device *dev = NULL;

	if (core >= 2)
		return;

	mutex_lock(&pe_engine_lock);
	pe_engine = pe_engines[core];
	if (pe_engine && pe_engine->device)
		dev = get_device(&pe_engine->device->dev);
	mutex_unlock(&pe_engine_lock);

	if (!dev)
		return;
	kobject_uevent_env(&dev->kobj, KOBJ_CHANGE, envp);
	put_device(dev);
}

void pe_probe_fault_notify(u32 address)
{
	unsigned int core;

	mutex_lock(&pe_engine_lock);
	pe_fault_notify_address = address;
	for (core = 0; core < 2; core++)
		if (pe_engines[core])
			put_unaligned_le32(address,
					   pe_engines[core]->memory +
					   PE_PROBE_MAILBOX + 40);
	dma_wmb();
	mutex_unlock(&pe_engine_lock);
}

int pe_probe_alloc(struct pe_probe *pe, unsigned int slot, unsigned int core)
{
	struct pe_probe *pe_engine;
	bool new_engine = false;
	size_t ctx_bytes;
	unsigned long flags;
	int ret;

	if (core >= 2 || slot >= 2)
		return -EINVAL;

	memset(pe, 0, sizeof(*pe));
	pe->core = core;
	ctx_bytes = core == 1 ? PE_PROBE_TX_BYTES : PE_PROBE_BYTES;

	mutex_lock(&pe_lifecycle_lock);
	if (pe_slot_used[core][slot]) {
		ret = -EBUSY;
		goto unlock_lifecycle;
	}
	pe_engine = pe_engines[core];
	if (!pe_engine) {
		pe_engine = kzalloc(sizeof(*pe_engine), GFP_KERNEL);
		if (!pe_engine) {
			ret = -ENOMEM;
			goto unlock_lifecycle;
		}
		pe_engine->core = core;
		ret = pe_probe_core_alloc(pe_engine);
		if (ret) {
			pe_probe_core_free(pe_engine);
			kfree(pe_engine);
			goto unlock_lifecycle;
		}
		new_engine = true;
	}

	pe->device = pe_engine->device;
	pe->glb = pe_engine->glb;
	pe->reset = pe_engine->reset;
	pe->atu = pe_engine->atu;
	pe->ram = pe_engine->ram;
	pe->slot = slot;
	pe->memory = pe_probe_dma_alloc_safe(&pe->device->dev, ctx_bytes,
					     &pe->dma, PAGE_SIZE);
	if (!pe->memory) {
		pr_err("rtl9617c-pe-radio: PE%u slot %u failed to allocate safe 512M non-ATU context DMA\n",
		       core, slot);
		if (new_engine) {
			pe_probe_core_free(pe_engine);
			kfree(pe_engine);
		}
		pe->device = NULL;
		ret = -ENOMEM;
		goto unlock_lifecycle;
	}
	memset(pe->memory, 0, ctx_bytes);

	mutex_lock(&pe_engine_lock);
	spin_lock_irqsave(&pe_fault_lock, flags);
	pe_engines[core] = pe_engine;
	spin_unlock_irqrestore(&pe_fault_lock, flags);
	pe_engine_users[core]++;
	pe_slot_used[core][slot] = true;
	pe_slot_owner[core][slot] = pe;
	mutex_unlock(&pe_engine_lock);

	ret = 0;
unlock_lifecycle:
	mutex_unlock(&pe_lifecycle_lock);
	return ret;
}

static int pe_probe_stop_locked(struct pe_probe *pe);

static int pe_probe_boot_engine_locked(struct pe_probe *pe_engine,
				       unsigned int core)
{
	const struct firmware *fw = NULL;
	const char *image;
	const u32 *program;
	u32 address, status;
	int ret;

	if (pe_engine->configured)
		return 0;

	image = core ? RTL9617C_PE_TX_FW : RTL9617C_PE_RX_FW;
	ret = request_firmware(&fw, image, &pe_engine->device->dev);
	if (ret) {
		pr_err("rtl9617c-pe-radio: failed to load %s: %d\n",
		       image, ret);
		return ret;
	}
	if (fw->size < RTL9617C_PE_FW_MIN_BYTES || (fw->size & 3) ||
	    fw->size > RTL9617C_PE_FW_MAX_BYTES) {
		pr_err("rtl9617c-pe-radio: invalid firmware size %zu\n",
		       fw->size);
		release_firmware(fw);
		return -EINVAL;
	}

	mutex_lock(&pe_engine_lock);
	pe_engine->fault_reported = false;
	memset(pe_engine->memory, 0, PE_PROBE_BYTES);
	put_unaligned_le32(RTL_PE_LOG_MAGIC,
			   pe_engine->memory + RTL_PE_LOG_OFFSET + 0);
	put_unaligned_le32(RTL_PE_LOG_MASK,
			   pe_engine->memory + RTL_PE_LOG_OFFSET + 4);
	put_unaligned_le32(0,
			   pe_engine->memory + RTL_PE_LOG_OFFSET + 8);
	put_unaligned_le32(READ_ONCE(pe_pelog_mask),
			   pe_engine->memory + RTL_PE_LOG_OFFSET + 12);
	program = (const u32 *)fw->data;
	memcpy(pe_engine->memory, fw->data, fw->size);
	put_unaligned_le32(pe_fault_notify_address,
			   pe_engine->memory + PE_PROBE_MAILBOX + 40);
	address = (u32)(pe_engine->dma + PE_PROBE_MAILBOX) | 0xa0000000U;
	put_unaligned_le32(le32_to_cpu((__force __le32)program[0]) | (address >> 16),
			   pe_engine->memory);
	put_unaligned_le32(le32_to_cpu((__force __le32)program[1]) | (address & 0xffff),
			   pe_engine->memory + 4);
	if (!(le32_to_cpu((__force __le32)program[2]) & 0xffffU))
		put_unaligned_le32(le32_to_cpu((__force __le32)program[2]) |
				   (((u32)pe_engine->dma | 0x80000000U) >> 16),
				   pe_engine->memory + 8);
	put_unaligned_le32(le32_to_cpu((__force __le32)program[0x380 / 4]) |
			   (address >> 16),
			   pe_engine->memory + 0x380);
	put_unaligned_le32(le32_to_cpu((__force __le32)program[0x384 / 4]) |
			   (address & 0xffff),
			   pe_engine->memory + 0x384);
	release_firmware(fw);
	dma_wmb();

	ret = pe_probe_core_start(pe_engine);
	if (ret) {
		pe_probe_core_stop(pe_engine);
		pe_engine->configured = false;
		mutex_unlock(&pe_engine_lock);
		return ret;
	}
	mutex_unlock(&pe_engine_lock);

	ret = read_poll_timeout(get_unaligned_le32, status,
				status == PE_PROBE_MAGIC ||
				get_unaligned_le32(pe_engine->memory +
						   PE_PROBE_MAILBOX + 36),
				10, 100000, false,
				pe_engine->memory + PE_PROBE_MAILBOX);
	if (get_unaligned_le32(pe_engine->memory + PE_PROBE_MAILBOX + 36)) {
		pe_probe_report_faults();
		ret = -EIO;
	}
	if (ret) {
		pr_err("rtl9617c-pe-radio: PE%u boot timeout (status=%08x rst=%08x ram=%08x AXI_ctrl=%08x AXI_debug=%08x)\n",
		       core, status,
		       pe_probe_read_reset(pe_engine),
		       readl(pe_engine->ram),
		       readl(pe_engine->debug),
		       readl(pe_engine->debug + 4));
		mutex_lock(&pe_engine_lock);
		pe_probe_core_stop(pe_engine);
		pe_engine->configured = false;
		mutex_unlock(&pe_engine_lock);
		return ret;
	}
	{
		unsigned long fflags;

		spin_lock_irqsave(&pe_fault_lock, fflags);
		pe_last_exc_cause[core] = 0;
		pe_last_exc_epc[core] = 0;
		pe_last_exc_badvaddr[core] = 0;
		pe_last_exc_status[core] = 0;
		spin_unlock_irqrestore(&pe_fault_lock, fflags);
	}
	pr_info("rtl9617c-pe-radio: PE%u booted (%s, magic=%08x, dma=%pad)\n",
		core, image, status, &pe_engine->dma);
	return 0;
}

int pe_probe_prepare(struct pe_probe *pe)
{
	struct pe_probe *pe_engine;
	int ret;

	if (!pe || pe->core >= 2 || !pe->memory)
		return -EINVAL;

	mutex_lock(&pe_lifecycle_lock);
	pe_engine = pe_engines[pe->core];
	if (!pe_engine) {
		ret = -ENODEV;
		goto unlock;
	}
	ret = pe_probe_boot_engine_locked(pe_engine, pe->core);
unlock:
	mutex_unlock(&pe_lifecycle_lock);
	return ret;
}

int pe_probe_start(struct pe_probe *pe)
{
	struct pe_probe *pe_engine;
	u8 *control;
	u32 status, generation;
	int ret;

	if (!pe || pe->core >= 2 || !pe->memory)
		return -EINVAL;

	mutex_lock(&pe_lifecycle_lock);
	pe_engine = pe_engines[pe->core];
	if (!pe_engine) {
		ret = -ENODEV;
		goto unlock;
	}

	ret = pe_probe_boot_engine_locked(pe_engine, pe->core);
	if (ret)
		goto unlock;

	control = pe_engine->memory + PE_PROBE_MAILBOX;
	generation = get_unaligned_le32(control + (142 + pe->slot) * 4) + 1;
	put_unaligned_le32((u32)(pe->dma + PE_PROBE_MAILBOX) | 0xa0000000U,
			   control + (140 + pe->slot) * 4);
	dma_wmb();
	put_unaligned_le32(generation, control + (142 + pe->slot) * 4);
	pe->attached = true;
	ret = read_poll_timeout(get_unaligned_le32, status,
				status == PE_PROBE_MAGIC, 10, 100000, false,
				pe->memory + PE_PROBE_MAILBOX);
	if (ret) {
		pe_probe_report_faults();
		pr_err("rtl9617c-pe-radio: PE%u slot %u attach timeout (status=%08x)\n",
		       pe->core, pe->slot, status);
		/*
		 * Symmetrically detach the slot on attach timeout; if stop also
		 * fails, pe->attached stays true so teardown retains DMA buffers.
		 */
		pe_probe_stop_locked(pe);
	}
unlock:
	mutex_unlock(&pe_lifecycle_lock);
	return ret;
}

static int pe_probe_stop_locked_timeout(struct pe_probe *pe,
					unsigned int timeout_us)
{
	struct pe_probe *pe_engine;
	u8 *control;
	u32 generation, status;
	int ret;

	if (!pe || !pe->attached)
		return 0;

	pe_engine = pe_engines[pe->core];
	if (!pe_engine) {
		pe->attached = false;
		return 0;
	}
	control = pe_engine->memory + PE_PROBE_MAILBOX;
	dma_rmb();
	if (get_unaligned_le32(control + 36)) {
		pe_probe_report_faults();
		return -EIO;
	}
	generation = get_unaligned_le32(control + (142 + pe->slot) * 4) + 1;
	put_unaligned_le32(0, control + (140 + pe->slot) * 4);
	dma_wmb();
	put_unaligned_le32(generation, control + (142 + pe->slot) * 4);
	ret = read_poll_timeout(get_unaligned_le32, status,
				status == generation ||
				get_unaligned_le32(control + 36),
				10, timeout_us, false,
				control + (144 + pe->slot) * 4);
	if (get_unaligned_le32(control + 36)) {
		pe_probe_report_faults();
		ret = -EIO;
	}
	if (!ret)
		pe->attached = false;
	return ret;
}

static int pe_probe_stop_locked(struct pe_probe *pe)
{
	return pe_probe_stop_locked_timeout(pe, 100000);
}

int pe_probe_stop_timeout(struct pe_probe *pe, unsigned int timeout_us)
{
	int ret;

	if (!pe || !pe->attached)
		return 0;

	mutex_lock(&pe_lifecycle_lock);
	ret = pe_probe_stop_locked_timeout(pe, timeout_us);
	mutex_unlock(&pe_lifecycle_lock);
	return ret;
}

int pe_probe_stop(struct pe_probe *pe)
{
	return pe_probe_stop_timeout(pe, 100000);
}

bool pe_probe_quiesce_for_free(struct pe_probe *pe)
{
	struct pe_probe *pe_engine;
	bool last_user;
	int ret;

	if (!pe || pe->core >= 2 || !pe->memory)
		return true;

	mutex_lock(&pe_lifecycle_lock);
	ret = pe_probe_stop_locked(pe);

	mutex_lock(&pe_engine_lock);
	pe_engine = pe_engines[pe->core];
	last_user = (!pe_engine || pe_engine_users[pe->core] <= 1);
	if (pe_engine && last_user) {
		pe_probe_core_stop(pe_engine);
		pe_engine->configured = false;
		pe->attached = false;
	}
	mutex_unlock(&pe_engine_lock);
	mutex_unlock(&pe_lifecycle_lock);

	/*
	 * Note: when ret != 0 && !last_user, pe->attached intentionally stays
	 * true so pe_probe_free() retries stop and retains pe->memory + slot
	 * reservation if the PE core is still running for another radio.
	 */
	return (!ret || last_user);
}

void pe_probe_halt_all(void)
{
	unsigned int core;

	mutex_lock(&pe_lifecycle_lock);
	mutex_lock(&pe_engine_lock);
	for (core = 0; core < 2; core++) {
		if (pe_engines[core]) {
			pe_probe_core_stop(pe_engines[core]);
			pe_engines[core]->configured = false;
		}
	}
	mutex_unlock(&pe_engine_lock);
	mutex_unlock(&pe_lifecycle_lock);
}

void pe_probe_force_halt_all(void)
{
	struct pe_probe *engines[2];
	unsigned int core, slot;
	unsigned long flags;

	mutex_lock(&pe_lifecycle_lock);
	mutex_lock(&pe_engine_lock);
	engines[0] = pe_engines[0];
	engines[1] = pe_engines[1];

	/* Park any still-running PE cores into IMEM before asserting reset. */
	pe_probe_park_engines_locked(engines);

	spin_lock_irqsave(&pe_fault_lock, flags);
	for (core = 0; core < 2; core++) {
		if (pe_engines[core]) {
			pe_engines[core]->configured = false;
			pe_engines[core]->fault_reported = false;
		}
	}
	spin_unlock_irqrestore(&pe_fault_lock, flags);

	/* Staged reset: halt Taroko RCPU cores first, then assert PE wrapper reset. */
	for (core = 0; core < 2; core++) {
		if (engines[core])
			pe_probe_reset(engines[core], BIT(20 + core));
	}
	udelay(100);

	for (core = 0; core < 2; core++) {
		struct pe_probe *pe_engine = engines[core];

		if (pe_engine) {
			pe_probe_reset(pe_engine, pe_engine->reset_mask);
			writel(readl(pe_engine->ram) | BIT(5), pe_engine->ram);
			readl(pe_engine->ram);
			/* Preserve pe_engine->bar2_phys[0..1] and pe_engine_hw_dirty
			 * so pe_probe_core_free() still restores saved ATU entries. */
		}
		for (slot = 0; slot < 2; slot++) {
			if (pe_slot_used[core][slot] && !pe_slot_owner[core][slot])
				pe_slot_used[core][slot] = false;
		}
	}
	udelay(1000);
	mutex_unlock(&pe_engine_lock);
	mutex_unlock(&pe_lifecycle_lock);
}

void pe_probe_force_detach_slot(struct pe_probe *pe)
{
	struct pe_probe *pe_engine;
	size_t ctx_bytes;

	if (!pe || pe->core >= 2 || !pe->memory)
		return;

	ctx_bytes = pe->core == 1 ? PE_PROBE_TX_BYTES : PE_PROBE_BYTES;
	mutex_lock(&pe_lifecycle_lock);
	mutex_lock(&pe_engine_lock);
	pe_engine = pe_engines[pe->core];
	if (WARN_ON(pe_engine && pe_engine->configured)) {
		mutex_unlock(&pe_engine_lock);
		mutex_unlock(&pe_lifecycle_lock);
		return;
	}
	pe->attached = false;
	memset(pe->memory, 0, ctx_bytes);
	dma_wmb();
	mutex_unlock(&pe_engine_lock);
	mutex_unlock(&pe_lifecycle_lock);
}

void pe_probe_free(struct pe_probe *pe)
{
	struct pe_probe *pe_engine;
	struct pe_probe *detached_engine = NULL;
	size_t ctx_bytes;
	unsigned long flags;
	int ret;

	if (!pe || !pe->memory)
		return;

	mutex_lock(&pe_lifecycle_lock);
	ret = pe_probe_stop_locked(pe);
	if (ret) {
		pr_warn("rtl9617c-pe-radio: PE%u slot %u stop failed (%d); continuing teardown\n",
			pe->core, pe->slot, ret);
		pe->attached = false;
	}

	ctx_bytes = pe->core == 1 ? PE_PROBE_TX_BYTES : PE_PROBE_BYTES;
	mutex_lock(&pe_engine_lock);
	if (pe->core < 2 && pe->slot < 2 &&
	    pe_slot_owner[pe->core][pe->slot] == pe)
		pe_slot_owner[pe->core][pe->slot] = NULL;
	pe_engine = pe_engines[pe->core];
	if (pe_engine && pe_engine_users[pe->core] > 0 &&
	    !--pe_engine_users[pe->core]) {
		spin_lock_irqsave(&pe_fault_lock, flags);
		pe_engines[pe->core] = NULL;
		spin_unlock_irqrestore(&pe_fault_lock, flags);
		detached_engine = pe_engine;
	}
	/* Only release slot reservations if PE cleanly detached or core is halting. */
	if (pe->core < 2) {
		if (detached_engine) {
			pe_slot_used[pe->core][0] = false;
			pe_slot_used[pe->core][1] = false;
			pe_slot_owner[pe->core][0] = NULL;
			pe_slot_owner[pe->core][1] = NULL;
		} else if (pe->slot < 2 && !ret) {
			pe_slot_used[pe->core][pe->slot] = false;
		}
	}
	mutex_unlock(&pe_engine_lock);

	/* Hold PE core in reset before releasing coherent DMA buffers */
	if (detached_engine)
		pe_probe_core_stop(detached_engine);

	/*
	 * If slot stop failed/timed out while another radio still holds the PE
	 * core running (!detached_engine), do NOT free pe->memory while hardware
	 * may still DMA to it; leaking the coherent buffer prevents live DMA UAF.
	 */
	if (!ret || detached_engine) {
		dma_free_coherent(&pe->device->dev, ctx_bytes, pe->memory, pe->dma);
	} else {
		pr_err("rtl9617c-pe-radio: PE%u slot %u still active after stop failure (%d); retaining %zu-byte coherent DMA buffer to avoid live DMA UAF\n",
		       pe->core, pe->slot, ret, ctx_bytes);
	}
	pe->memory = NULL;
	pe->device = NULL;

	/* Free sysfs/platform device and core resources OUTSIDE pe_engine_lock */
	if (detached_engine) {
		pe_probe_core_free(detached_engine);
		kfree(detached_engine);
	}
	mutex_unlock(&pe_lifecycle_lock);
}

void *pe_probe_engine_memory(struct pe_probe *pe)
{
	struct pe_probe *pe_engine;

	if (!pe || pe->core >= 2)
		return NULL;
	pe_engine = READ_ONCE(pe_engines[pe->core]);
	return pe_engine ? pe_engine->memory : NULL;
}

u32 pe_probe_get_pelog_mask(void)
{
	return READ_ONCE(pe_pelog_mask);
}

void pe_probe_set_pelog_mask(u32 mask)
{
	unsigned int core;

	WRITE_ONCE(pe_pelog_mask, mask);
	mutex_lock(&pe_engine_lock);
	for (core = 0; core < 2; core++) {
		struct pe_probe *pe_engine = pe_engines[core];

		if (!pe_engine || !pe_engine->memory)
			continue;
		put_unaligned_le32(mask,
				   pe_engine->memory + RTL_PE_LOG_OFFSET + 12);
	}
	dma_wmb();
	mutex_unlock(&pe_engine_lock);
}

int pe_probe_read_pelog(unsigned int core, struct rtl_pe_log_hdr *hdr_out,
			struct rtl_pe_log_entry *entries_out,
			unsigned int max_entries, unsigned int *count_out)
{
	struct pe_probe *pe_engine;
	const u8 *base, *ring;
	u32 magic, mask, wr_idx, count, start, i;

	if (core >= 2 || !hdr_out || !count_out)
		return -EINVAL;

	memset(hdr_out, 0, sizeof(*hdr_out));
	*count_out = 0;

	mutex_lock(&pe_engine_lock);
	pe_engine = pe_engines[core];
	if (!pe_engine || !pe_engine->memory) {
		mutex_unlock(&pe_engine_lock);
		return -ENODEV;
	}

	base = pe_engine->memory + RTL_PE_LOG_OFFSET;
	dma_rmb();
	magic = get_unaligned_le32(base + 0);
	mask = get_unaligned_le32(base + 4);
	wr_idx = get_unaligned_le32(base + 8);
	hdr_out->magic = magic;
	hdr_out->mask = mask;
	hdr_out->wr_idx = wr_idx;
	hdr_out->enable_mask = get_unaligned_le32(base + 12);
	hdr_out->drops = get_unaligned_le32(base + 16);

	if (magic == RTL_PE_LOG_MAGIC && mask == RTL_PE_LOG_MASK &&
	    entries_out && max_entries) {
		u32 wr_idx2, span;

		dma_rmb();
		ring = pe_engine->memory + RTL_PE_LOG_RING_OFFSET;
		count = min_t(u32, wr_idx,
			      min_t(u32, RTL_PE_LOG_ENTRIES, max_entries));
		start = wr_idx - count;
		for (i = 0; i < count; i++) {
			const u8 *slot = ring +
					 (((start + i) & RTL_PE_LOG_MASK) << 4);

			entries_out[i].ts = get_unaligned_le32(slot + 0);
			entries_out[i].meta = get_unaligned_le32(slot + 4);
			entries_out[i].arg0 = get_unaligned_le32(slot + 8);
			entries_out[i].arg1 = get_unaligned_le32(slot + 12);
		}
		dma_rmb();
		wr_idx2 = get_unaligned_le32(base + 8);
		span = (u32)(wr_idx2 - start);
		if (span > RTL_PE_LOG_ENTRIES) {
			/* Also trim the in-progress slot at wr_idx2 to avoid torn reads. */
			u32 trim = min_t(u32, count,
					 span - RTL_PE_LOG_ENTRIES + 1U);

			hdr_out->drops += trim;
			if (trim >= count) {
				count = 0;
			} else {
				memmove(entries_out, entries_out + trim,
					(count - trim) * sizeof(*entries_out));
				count -= trim;
			}
		}
		*count_out = count;
	}
	mutex_unlock(&pe_engine_lock);
	return 0;
}

