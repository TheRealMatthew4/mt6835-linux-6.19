// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2020 MediaTek Inc.
 */

#include <linux/delay.h>
#include <linux/math64.h>
#include <linux/mutex.h>
#include <linux/of_address.h>
#include <linux/bitfield.h>
#include <linux/cpufreq.h>
#include <linux/energy_model.h>
#include <linux/init.h>
#include <linux/iopoll.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/regulator/consumer.h>
#include <linux/slab.h>

#define LUT_MAX_ENTRIES			32U
#define BOOST_MAX_OPPS			8
#define LUT_FREQ			GENMASK(11, 0)
#define LUT_ROW_SIZE			0x4
#define CPUFREQ_HW_STATUS		BIT(0)
#define SVS_HW_STATUS			BIT(1)
#define POLL_USEC			1000
#define TIMEOUT_USEC			300000

#define FDVFS_FDIV_HZ (26 * 1000)

enum {
	REG_FREQ_LUT_TABLE,
	REG_FREQ_ENABLE,
	REG_FREQ_PERF_STATE,
	REG_FREQ_HW_STATE,
	REG_EM_POWER_TBL,
	REG_FREQ_LATENCY,

	REG_ARRAY_SIZE,
};

struct mtk_cpufreq_priv {
	struct device *dev;
	const struct mtk_cpufreq_variant *variant;
	void __iomem *fdvfs;
};

/*
 * Boost OPPs above the hardware LUT (MT6835 "vegas"). The firmware (MCUPM) only knows
 * its own table, so for a boost OPP the driver parks the domain at the LUT's top level,
 * then raises the rail itself and re-programs the cluster PLL while the cluster runs
 * from MAINPLL through the mcusys mux (glitch-free, as mediatek-cpufreq's
 * "intermediate" clock). Boost OPPs are ordinary table entries, so the scheduler's
 * reference frequency (capacity_freq_ref) is the real top; while boost is disabled a
 * frequency QoS cap holds the domain at the LUT top (CPUFREQ_BOOST_FREQ entries would
 * leave schedutil's reference at the LUT top and it would never pick them).
 */
struct mtk_cpufreq_boost {
	void __iomem *pll_con1;		/* cluster PLL CON1: PCW 21:0, postdiv 26:24, PCW_CHG 31 */
	void __iomem *mux;		/* mcusys cluster clock mux, bits 10:9 */
	struct regulator *proc, *sram;
	u32 khz[BOOST_MAX_OPPS], uv[BOOST_MAX_OPPS];
	int nr;
	u32 sram_gap_uv, sram_max_uv;
	int stock_proc_uv, stock_sram_uv;
	u32 cur_khz;			/* boost OPP in force, 0 = hardware LUT */
	struct mutex lock;
	struct freq_qos_request cap;	/* LUT top while boost is disabled */
};

struct mtk_cpufreq_domain {
	struct mtk_cpufreq_priv *parent;
	struct mtk_cpufreq_boost *boost;
	struct cpufreq_frequency_table *table;
	void __iomem *reg_bases[REG_ARRAY_SIZE];
	struct resource *res;
	void __iomem *base;
	int nr_opp;
};

struct mtk_cpufreq_variant {
	int (*init)(struct mtk_cpufreq_priv *priv);
	const u16 reg_offsets[REG_ARRAY_SIZE];
	const bool is_hybrid_dvfs;
};

static const struct mtk_cpufreq_variant cpufreq_mtk_base_variant = {
	.reg_offsets = {
		[REG_FREQ_LUT_TABLE]	= 0x0,
		[REG_FREQ_ENABLE]	= 0x84,
		[REG_FREQ_PERF_STATE]	= 0x88,
		[REG_FREQ_HW_STATE]	= 0x8c,
		[REG_EM_POWER_TBL]	= 0x90,
		[REG_FREQ_LATENCY]	= 0x110,
	},
};

static int mtk_cpufreq_hw_mt8196_init(struct mtk_cpufreq_priv *priv)
{
	priv->fdvfs = devm_of_iomap(priv->dev, priv->dev->of_node, 0, NULL);
	if (IS_ERR(priv->fdvfs))
		return dev_err_probe(priv->dev, PTR_ERR(priv->fdvfs),
				     "failed to get fdvfs iomem\n");

	return 0;
}

static const struct mtk_cpufreq_variant cpufreq_mtk_mt8196_variant = {
	.init = mtk_cpufreq_hw_mt8196_init,
	.reg_offsets = {
		[REG_FREQ_LUT_TABLE]	= 0x0,
		[REG_FREQ_ENABLE]	= 0x84,
		[REG_FREQ_PERF_STATE]	= 0x88,
		[REG_FREQ_HW_STATE]	= 0x8c,
		[REG_EM_POWER_TBL]	= 0x90,
		[REG_FREQ_LATENCY]	= 0x114,
	},
	.is_hybrid_dvfs = true,
};

static int __maybe_unused
mtk_cpufreq_get_cpu_power(struct device *cpu_dev, unsigned long *uW,
			  unsigned long *KHz)
{
	struct mtk_cpufreq_domain *data;
	struct cpufreq_policy *policy;
	int i;

	policy = cpufreq_cpu_get_raw(cpu_dev->id);
	if (!policy)
		return -EINVAL;

	data = policy->driver_data;

	for (i = 0; i < data->nr_opp; i++) {
		if (data->table[i].frequency < *KHz)
			break;
	}
	i--;

	*KHz = data->table[i].frequency;
	if (data->boost) {
		struct mtk_cpufreq_boost *b = data->boost;
		u64 top_uw = readl_relaxed(data->reg_bases[REG_EM_POWER_TBL]);
		u64 top_khz = data->table[b->nr].frequency;

		if (i < b->nr) {
			/* P ~ f * V^2, from the LUT top (stock voltage taken as 800 mV) */
			*uW = div64_u64(top_uw * *KHz / 1000 * b->uv[i] / 1000 * b->uv[i] / 1000,
					top_khz / 1000 * 800 * 800);
			return 0;
		}
		i -= b->nr;
	}
	/* Provide micro-Watts value to the Energy Model */
	*uW = readl_relaxed(data->reg_bases[REG_EM_POWER_TBL] +
			    i * LUT_ROW_SIZE);

	return 0;
}

static void mtk_cpufreq_hw_fdvfs_switch(unsigned int target_freq,
					struct cpufreq_policy *policy)
{
	struct mtk_cpufreq_domain *data = policy->driver_data;
	struct mtk_cpufreq_priv *priv = data->parent;
	unsigned int cpu;

	target_freq = DIV_ROUND_UP(target_freq, FDVFS_FDIV_HZ);
	for_each_cpu(cpu, policy->real_cpus) {
		writel_relaxed(target_freq, priv->fdvfs + cpu * 4);
	}
}

#define BOOST_FIN_MHZ		26

/*
 * Entering boost from below the LUT top: the firmware ramps (and may hop) the PLL and
 * rail on its own; re-programming during that ramp crashed the phone. Wait until the
 * PLL sits at the top and the rail reads steady, then settle boost_settle_ms more.
 */
static unsigned int boost_settle_ms = 100;
module_param(boost_settle_ms, uint, 0644);
static unsigned int boost_rail_us = 20000;	/* minimum wait after raising the rail */
module_param(boost_rail_us, uint, 0644);
static unsigned int boost_lock_us = 500;	/* PLL relock/overshoot settle on MAINPLL */
module_param(boost_lock_us, uint, 0644);
static bool boost_trace;
module_param(boost_trace, bool, 0644);
#define btrace(fmt, ...) do { if (boost_trace) pr_info("cpuboost: " fmt "\n", ##__VA_ARGS__); } while (0)
#define BOOST_MUX_SHIFT		9
#define BOOST_MUX_PLL		1
#define BOOST_MUX_MAINPLL	2

static u32 boost_pll_khz(struct mtk_cpufreq_boost *b)
{
	u32 v = readl(b->pll_con1);

	return (u32)(((u64)BOOST_FIN_MHZ * 1000 * (v & GENMASK(21, 0))) >> 14) >> ((v >> 24) & 7);
}

static void boost_mux(struct mtk_cpufreq_boost *b, u32 sel)
{
	u32 v = readl(b->mux);

	writel((v & ~(3U << BOOST_MUX_SHIFT)) | (sel << BOOST_MUX_SHIFT), b->mux);
	udelay(5);
}

#define BOOST_PCW_CHG		BIT(31)

/*
 * Re-program the PLL while the cluster runs from MAINPLL (2184 MHz). PCW_CHG (bit 31)
 * is not cleared by the hardware: a new PCW only relocks properly on a 0 -> 1 edge.
 * Writing a new PCW with the bit already set (no edge) hung the phone every time.
 */
static int boost_pll_set(struct mtk_cpufreq_boost *b, u32 khz)
{
	u64 pcw = ((u64)khz << 14) / (BOOST_FIN_MHZ * 1000);
	u32 v = readl(b->pll_con1);

	if ((v >> 24) & 7)		/* top level runs undivided; anything else is unexpected */
		return -EBUSY;
	btrace("pll %u kHz: con1=%08x mux=%08x -> mainpll", khz, v, readl(b->mux));
	boost_mux(b, BOOST_MUX_MAINPLL);
	v = (v & ~(GENMASK(21, 0) | BOOST_PCW_CHG)) | (u32)pcw;
	writel(v, b->pll_con1);			/* new PCW, PCW_CHG low */
	udelay(2);
	writel(v | BOOST_PCW_CHG, b->pll_con1);	/* rising edge: apply */
	usleep_range(boost_lock_us, boost_lock_us + 100);	/* lock + settle, CPU on MAINPLL */
	btrace("pcw applied (con1=%08x), back to pll", readl(b->pll_con1));
	boost_mux(b, BOOST_MUX_PLL);
	btrace("pll done");
	return 0;
}

static int boost_set_rail(struct mtk_cpufreq_boost *b, int proc_uv, int sram_uv, bool up)
{
	int ret;

	int old_uv = regulator_get_voltage(b->proc);

	btrace("rail %s proc %d sram %d", up ? "up" : "down", proc_uv, sram_uv);
	if (up) {
		ret = regulator_set_voltage(b->sram, sram_uv, sram_uv);
		if (!ret)
			ret = regulator_set_voltage(b->proc, proc_uv, proc_uv);
		if (!ret) {
			/*
			 * The regulator call returns before the buck has slewed: raising the
			 * clock right after it hung the phone (818 -> 900 mV, then 3 GHz within
			 * 0.15 ms; 2 ms was still too short). Wait for the ramp, and never
			 * less than boost_rail_us.
			 */
			int t = old_uv > 0 ? regulator_set_voltage_time(b->proc, old_uv, proc_uv) : 0;

			t = max(t, (int)boost_rail_us);
			usleep_range(t, t + 500);
			btrace("rail settled (%d us)", t);
		}
	} else {
		ret = regulator_set_voltage(b->proc, proc_uv, proc_uv);
		if (!ret)
			ret = regulator_set_voltage(b->sram, sram_uv, sram_uv);
	}
	return ret;
}

/* Called with b->lock held. LUT entry 0 is the firmware's top level. */
static int boost_enter(struct mtk_cpufreq_domain *data, int i)
{
	struct mtk_cpufreq_boost *b = data->boost;
	u32 top = data->table[b->nr].frequency;
	int proc = b->uv[i], sram = min(proc + (int)b->sram_gap_uv, (int)b->sram_max_uv);
	int ret, n;

	btrace("enter %u kHz (from %u)", b->khz[i], b->cur_khz);
	if (!b->cur_khz) {
		int last = -1, steady = 0, uv;

		/* park on the firmware's top level and wait until it is really there */
		writel_relaxed(0, data->reg_bases[REG_FREQ_PERF_STATE]);
		for (n = 0; n < 200 && steady < 10; n++) {	/* up to ~1 s */
			usleep_range(5000, 6000);
			uv = regulator_get_voltage(b->proc);
			if (boost_pll_khz(b) + 10000 >= top && uv == last)
				steady++;
			else
				steady = 0;
			last = uv;
		}
		if (steady < 10)
			return -ETIMEDOUT;
		btrace("at top after %d polls, settling", n);
		msleep(boost_settle_ms);
		if (boost_pll_khz(b) + 10000 < top)
			return -EAGAIN;
		b->stock_proc_uv = regulator_get_voltage(b->proc);
		b->stock_sram_uv = regulator_get_voltage(b->sram);
	}
	if (proc >= regulator_get_voltage(b->proc)) {
		ret = boost_set_rail(b, proc, sram, true);
		if (!ret)
			ret = boost_pll_set(b, b->khz[i]);
	} else {
		ret = boost_pll_set(b, b->khz[i]);
		if (!ret)
			ret = boost_set_rail(b, proc, sram, false);
	}
	if (!ret)
		b->cur_khz = b->khz[i];
	return ret;
}

/* Called with b->lock held: back to the firmware's top level, then to its LUT. */
static void boost_exit(struct mtk_cpufreq_domain *data)
{
	struct mtk_cpufreq_boost *b = data->boost;

	if (!b->cur_khz)
		return;
	btrace("exit from %u kHz", b->cur_khz);
	/* if the PLL could not be put back, keep the raised rail: the firmware then steps
	 * down from a voltage that is high enough for anything (clock first, rail after) */
	if (!boost_pll_set(b, data->table[b->nr].frequency))
		boost_set_rail(b, b->stock_proc_uv, b->stock_sram_uv, false);
	else
		pr_warn_ratelimited("cpufreq-hw: boost exit PLL restore failed, rail kept\n");
	b->cur_khz = 0;
}

static int mtk_cpufreq_hw_target_index(struct cpufreq_policy *policy,
				       unsigned int index)
{
	struct mtk_cpufreq_domain *data = policy->driver_data;
	unsigned int target_freq;

	if (data->boost) {
		struct mtk_cpufreq_boost *b = data->boost;
		int ret = 0;

		mutex_lock(&b->lock);
		if (index < b->nr) {
			ret = boost_enter(data, index);
			if (ret)
				pr_warn_ratelimited("cpufreq-hw: boost to %u kHz failed: %d\n",
						    b->khz[index], ret);
		} else {
			boost_exit(data);
			writel_relaxed(index - b->nr, data->reg_bases[REG_FREQ_PERF_STATE]);
		}
		mutex_unlock(&b->lock);
		return ret;
	}

	if (data->parent->fdvfs) {
		target_freq = policy->freq_table[index].frequency;
		mtk_cpufreq_hw_fdvfs_switch(target_freq, policy);
	} else {
		writel_relaxed(index, data->reg_bases[REG_FREQ_PERF_STATE]);
	}

	return 0;
}

static unsigned int mtk_cpufreq_hw_get(unsigned int cpu)
{
	struct mtk_cpufreq_domain *data;
	struct cpufreq_policy *policy;
	unsigned int index;

	policy = cpufreq_cpu_get_raw(cpu);
	if (!policy)
		return 0;

	data = policy->driver_data;

	if (data->boost && data->boost->cur_khz)
		return boost_pll_khz(data->boost);

	index = readl_relaxed(data->reg_bases[REG_FREQ_PERF_STATE]);
	index = min(index, LUT_MAX_ENTRIES - 1);
	if (data->boost)
		index += data->boost->nr;

	return data->table[index].frequency;
}

static unsigned int mtk_cpufreq_hw_fast_switch(struct cpufreq_policy *policy,
					       unsigned int target_freq)
{
	struct mtk_cpufreq_domain *data = policy->driver_data;
	unsigned int index;

	index = cpufreq_table_find_index_dl(policy, target_freq, false);

	if (data->parent->fdvfs)
		mtk_cpufreq_hw_fdvfs_switch(target_freq, policy);
	else
		writel_relaxed(index, data->reg_bases[REG_FREQ_PERF_STATE]);

	return policy->freq_table[index].frequency;
}

static int mtk_cpu_create_freq_table(struct platform_device *pdev,
				     struct mtk_cpufreq_domain *data)
{
	struct device *dev = &pdev->dev;
	u32 temp, i, j, freq, prev_freq = 0;
	int nb = data->boost ? data->boost->nr : 0;
	void __iomem *base_table;

	data->table = devm_kcalloc(dev, LUT_MAX_ENTRIES + BOOST_MAX_OPPS + 1,
				   sizeof(*data->table), GFP_KERNEL);
	if (!data->table)
		return -ENOMEM;

	/* boost OPPs first (descending, like the LUT) */
	for (j = 0; j < nb; j++) {
		data->table[j].frequency = data->boost->khz[j];
	}

	base_table = data->reg_bases[REG_FREQ_LUT_TABLE];

	for (i = 0; i < LUT_MAX_ENTRIES; i++) {
		temp = readl_relaxed(base_table + (i * LUT_ROW_SIZE));
		freq = FIELD_GET(LUT_FREQ, temp) * 1000;

		if (freq == prev_freq)
			break;

		data->table[nb + i].frequency = freq;

		dev_dbg(dev, "index=%d freq=%d\n", i, data->table[nb + i].frequency);

		prev_freq = freq;
	}

	/* drop boost OPPs that are not above the LUT's top */
	if (nb && i && data->boost->khz[nb - 1] <= data->table[nb].frequency) {
		dev_err(dev, "boost OPPs must be above the LUT top, ignoring them\n");
		memmove(&data->table[0], &data->table[nb], i * sizeof(*data->table));
		data->boost = NULL;
		nb = 0;
	}

	data->table[nb + i].frequency = CPUFREQ_TABLE_END;
	data->nr_opp = nb + i;

	return 0;
}

/* "mediatek,boost-domain", "mediatek,boost-opps" (<kHz uV> pairs, descending),
 * boost-proc-supply, boost-sram-supply, reg entries 2 (PLL CON1) and 3 (mcusys mux). */
static int mtk_cpu_boost_init(struct platform_device *pdev,
			      struct mtk_cpufreq_domain *data, int domain)
{
	struct device *dev = &pdev->dev;
	struct device_node *np = dev->of_node;
	struct mtk_cpufreq_boost *b;
	u32 dom, pairs[2 * BOOST_MAX_OPPS];
	int n, i;

	if (of_property_read_u32(np, "mediatek,boost-domain", &dom) || dom != domain)
		return 0;
	n = of_property_count_u32_elems(np, "mediatek,boost-opps");
	if (n < 2 || n % 2 || n > 2 * BOOST_MAX_OPPS)
		return dev_err_probe(dev, -EINVAL, "bad mediatek,boost-opps\n");

	b = devm_kzalloc(dev, sizeof(*b), GFP_KERNEL);
	if (!b)
		return -ENOMEM;
	of_property_read_u32_array(np, "mediatek,boost-opps", pairs, n);
	b->nr = n / 2;
	for (i = 0; i < b->nr; i++) {
		b->khz[i] = pairs[2 * i];
		b->uv[i] = pairs[2 * i + 1];
	}
	b->sram_gap_uv = 100000;
	b->sram_max_uv = 1000000;
	of_property_read_u32(np, "mediatek,boost-sram-gap-microvolt", &b->sram_gap_uv);
	of_property_read_u32(np, "mediatek,boost-sram-max-microvolt", &b->sram_max_uv);

	b->proc = devm_regulator_get(dev, "boost-proc");
	if (IS_ERR(b->proc))
		return dev_err_probe(dev, PTR_ERR(b->proc), "boost-proc supply\n");
	b->sram = devm_regulator_get(dev, "boost-sram");
	if (IS_ERR(b->sram))
		return dev_err_probe(dev, PTR_ERR(b->sram), "boost-sram supply\n");
	b->pll_con1 = of_iomap(np, 2);	/* shared with the clock drivers: no region claim */
	b->mux = of_iomap(np, 3);
	if (!b->pll_con1 || !b->mux)
		return dev_err_probe(dev, -ENOMEM, "boost registers\n");
	mutex_init(&b->lock);
	data->boost = b;
	dev_info(dev, "domain %d: %d boost OPPs up to %u kHz\n", domain, b->nr, b->khz[0]);
	return 0;
}

static int mtk_cpu_resources_init(struct platform_device *pdev,
				  struct cpufreq_policy *policy,
				  struct mtk_cpufreq_priv *priv)
{
	struct mtk_cpufreq_domain *data;
	struct device *dev = &pdev->dev;
	struct resource *res;
	struct of_phandle_args args;
	void __iomem *base;
	int ret, i;
	int index;

	data = devm_kzalloc(dev, sizeof(*data), GFP_KERNEL);
	if (!data)
		return -ENOMEM;

	ret = of_perf_domain_get_sharing_cpumask(policy->cpu, "performance-domains",
						 "#performance-domain-cells",
						 policy->cpus, &args);
	if (ret < 0)
		return ret;

	index = args.args[0];
	of_node_put(args.np);

	/*
	 * In a cpufreq with hybrid DVFS, such as the MT8196, the first declared
	 * register range is for FDVFS, followed by the frequency domain MMIOs.
	 */
	if (priv->variant->is_hybrid_dvfs)
		index++;

	data->parent = priv;

	res = platform_get_resource(pdev, IORESOURCE_MEM, index);
	if (!res) {
		dev_err(dev, "failed to get mem resource %d\n", index);
		return -ENODEV;
	}

	if (!request_mem_region(res->start, resource_size(res), res->name)) {
		dev_err(dev, "failed to request resource %pR\n", res);
		return -EBUSY;
	}

	base = ioremap(res->start, resource_size(res));
	if (!base) {
		dev_err(dev, "failed to map resource %pR\n", res);
		ret = -ENOMEM;
		goto release_region;
	}

	data->base = base;
	data->res = res;

	for (i = REG_FREQ_LUT_TABLE; i < REG_ARRAY_SIZE; i++)
		data->reg_bases[i] = base + priv->variant->reg_offsets[i];

	ret = mtk_cpu_boost_init(pdev, data, args.args[0]);
	if (ret) {
		iounmap(base);
		goto release_region;
	}

	ret = mtk_cpu_create_freq_table(pdev, data);
	if (ret) {
		dev_info(dev, "Domain-%d failed to create freq table\n", index);
		return ret;
	}

	policy->freq_table = data->table;
	policy->driver_data = data;

	return 0;
release_region:
	release_mem_region(res->start, resource_size(res));
	return ret;
}

static int mtk_cpufreq_hw_cpu_init(struct cpufreq_policy *policy)
{
	struct platform_device *pdev = cpufreq_get_driver_data();
	int sig, pwr_hw = CPUFREQ_HW_STATUS | SVS_HW_STATUS;
	struct mtk_cpufreq_domain *data;
	unsigned int latency;
	int ret;

	/* Get the bases of cpufreq for domains */
	ret = mtk_cpu_resources_init(pdev, policy, platform_get_drvdata(pdev));
	if (ret) {
		dev_info(&pdev->dev, "CPUFreq resource init failed\n");
		return ret;
	}

	data = policy->driver_data;

	latency = readl_relaxed(data->reg_bases[REG_FREQ_LATENCY]) * 1000;
	if (!latency)
		latency = CPUFREQ_DEFAULT_TRANSITION_LATENCY_NS;

	policy->cpuinfo.transition_latency = latency;
	/* boost OPPs change regulators (may sleep): no fast switch for that domain */
	policy->fast_switch_possible = !data->boost;
	if (data->boost) {
		ret = freq_qos_add_request(&policy->constraints, &data->boost->cap,
					   FREQ_QOS_MAX, data->table[data->boost->nr].frequency);
		if (ret < 0)
			return ret;
		policy->boost_supported = true;
	}

	/* HW should be in enabled state to proceed now */
	writel_relaxed(0x1, data->reg_bases[REG_FREQ_ENABLE]);
	if (readl_poll_timeout(data->reg_bases[REG_FREQ_HW_STATE], sig,
			       (sig & pwr_hw) == pwr_hw, POLL_USEC,
			       TIMEOUT_USEC)) {
		if (!(sig & CPUFREQ_HW_STATUS)) {
			pr_info("cpufreq hardware of CPU%d is not enabled\n",
				policy->cpu);
			return -ENODEV;
		}

		pr_info("SVS of CPU%d is not enabled\n", policy->cpu);
	}

	return 0;
}

static void mtk_cpufreq_hw_cpu_exit(struct cpufreq_policy *policy)
{
	struct mtk_cpufreq_domain *data = policy->driver_data;
	struct resource *res = data->res;
	void __iomem *base = data->base;

	if (data->boost) {
		mutex_lock(&data->boost->lock);
		boost_exit(data);
		mutex_unlock(&data->boost->lock);
		freq_qos_remove_request(&data->boost->cap);
	}

	/* HW should be in paused state now */
	writel_relaxed(0x0, data->reg_bases[REG_FREQ_ENABLE]);
	iounmap(base);
	release_mem_region(res->start, resource_size(res));
}

static void mtk_cpufreq_register_em(struct cpufreq_policy *policy)
{
	struct em_data_callback em_cb = EM_DATA_CB(mtk_cpufreq_get_cpu_power);
	struct mtk_cpufreq_domain *data = policy->driver_data;

	em_dev_register_perf_domain(get_cpu_device(policy->cpu), data->nr_opp,
				    &em_cb, policy->cpus, true);
}

/* boost on: lift the QoS cap to the boost top; off: hold the LUT top */
static int mtk_cpufreq_hw_set_boost(struct cpufreq_policy *policy, int state)
{
	struct mtk_cpufreq_domain *data = policy->driver_data;
	struct mtk_cpufreq_boost *b = data ? data->boost : NULL;
	int ret;

	if (!b)
		return 0;
	ret = freq_qos_update_request(&b->cap, state ? b->khz[0] : data->table[b->nr].frequency);
	return ret < 0 ? ret : 0;
}

static struct cpufreq_driver cpufreq_mtk_hw_driver = {
	.flags		= CPUFREQ_NEED_INITIAL_FREQ_CHECK |
			  CPUFREQ_HAVE_GOVERNOR_PER_POLICY |
			  CPUFREQ_IS_COOLING_DEV,
	.verify		= cpufreq_generic_frequency_table_verify,
	.target_index	= mtk_cpufreq_hw_target_index,
	.get		= mtk_cpufreq_hw_get,
	.init		= mtk_cpufreq_hw_cpu_init,
	.exit		= mtk_cpufreq_hw_cpu_exit,
	.register_em	= mtk_cpufreq_register_em,
	.fast_switch	= mtk_cpufreq_hw_fast_switch,
	.set_boost	= mtk_cpufreq_hw_set_boost,
	.name		= "mtk-cpufreq-hw",
};

static int mtk_cpufreq_hw_driver_probe(struct platform_device *pdev)
{
	struct mtk_cpufreq_priv *priv;
	const void *data;
	int ret, cpu;
	struct device *cpu_dev;
	struct regulator *cpu_reg;

	/* Make sure that all CPU supplies are available before proceeding. */
	for_each_present_cpu(cpu) {
		cpu_dev = get_cpu_device(cpu);
		if (!cpu_dev)
			return dev_err_probe(&pdev->dev, -EPROBE_DEFER,
					     "Failed to get cpu%d device\n", cpu);

		cpu_reg = devm_regulator_get(cpu_dev, "cpu");
		if (IS_ERR(cpu_reg))
			return dev_err_probe(&pdev->dev, PTR_ERR(cpu_reg),
					     "CPU%d regulator get failed\n", cpu);
	}


	data = of_device_get_match_data(&pdev->dev);
	if (!data)
		return -EINVAL;

	priv = devm_kzalloc(&pdev->dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	priv->variant = data;
	priv->dev = &pdev->dev;

	if (priv->variant->init) {
		ret = priv->variant->init(priv);
		if (ret)
			return ret;
	}

	platform_set_drvdata(pdev, priv);
	cpufreq_mtk_hw_driver.driver_data = pdev;

	ret = cpufreq_register_driver(&cpufreq_mtk_hw_driver);
	if (ret)
		dev_err(&pdev->dev, "CPUFreq HW driver failed to register\n");

	return ret;
}

static void mtk_cpufreq_hw_driver_remove(struct platform_device *pdev)
{
	cpufreq_unregister_driver(&cpufreq_mtk_hw_driver);
}

static const struct of_device_id mtk_cpufreq_hw_match[] = {
	{ .compatible = "mediatek,cpufreq-hw", .data = &cpufreq_mtk_base_variant },
	{ .compatible = "mediatek,mt8196-cpufreq-hw", .data = &cpufreq_mtk_mt8196_variant },
	{}
};
MODULE_DEVICE_TABLE(of, mtk_cpufreq_hw_match);

static struct platform_driver mtk_cpufreq_hw_driver = {
	.probe = mtk_cpufreq_hw_driver_probe,
	.remove = mtk_cpufreq_hw_driver_remove,
	.driver = {
		.name = "mtk-cpufreq-hw",
		.of_match_table = mtk_cpufreq_hw_match,
	},
};
module_platform_driver(mtk_cpufreq_hw_driver);

MODULE_AUTHOR("Hector Yuan <hector.yuan@mediatek.com>");
MODULE_DESCRIPTION("Mediatek cpufreq-hw driver");
MODULE_LICENSE("GPL v2");
