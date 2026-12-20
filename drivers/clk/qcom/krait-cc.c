// SPDX-License-Identifier: GPL-2.0
// Copyright (c) 2018, The Linux Foundation. All rights reserved.

#include <linux/kernel.h>
#include <linux/init.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/property.h>
#include <linux/cpufreq.h>
#include <linux/mutex.h>
#include <linux/pm.h>
#include <linux/pm_domain.h>
#include <linux/pm_runtime.h>
#include <linux/regulator/consumer.h>
#include <linux/err.h>
#include <linux/io.h>
#include <linux/of.h>
#include <linux/clk.h>
#include <linux/clk-provider.h>
#include <linux/slab.h>

#include "clk-krait.h"

enum {
	cpu0_mux = 0,
	cpu1_mux,
	cpu2_mux,
	cpu3_mux,
	l2_mux,

	clks_max,
};

static unsigned int sec_mux_map[] = {
	2,
	0,
};

static unsigned int pri_mux_map[] = {
	1,
	2,
	0,
};

/*
 * Notifier function for switching the muxes to safe parent
 * while the hfpll is getting reprogrammed.
 */
static int krait_notifier_cb(struct notifier_block *nb,
			     unsigned long event,
			     void *data)
{
	int ret = 0;
	struct krait_mux_clk *mux = container_of(nb, struct krait_mux_clk,
						 clk_nb);
	/* Switch to safe parent */
	if (event == PRE_RATE_CHANGE) {
		mux->old_index = krait_mux_clk_ops.get_parent(&mux->hw);
		ret = krait_mux_clk_ops.set_parent(&mux->hw, mux->safe_sel);
		mux->reparent = false;
	/*
	 * By the time POST_RATE_CHANGE notifier is called,
	 * clk framework itself would have changed the parent for the new rate.
	 * Only otherwise, put back to the old parent.
	 */
	} else if (event == POST_RATE_CHANGE) {
		if (!mux->reparent)
			ret = krait_mux_clk_ops.set_parent(&mux->hw,
							   mux->old_index);
	}

	return notifier_from_errno(ret);
}

static int krait_notifier_register(struct device *dev, struct clk *clk,
				   struct krait_mux_clk *mux)
{
	int ret = 0;

	mux->clk_nb.notifier_call = krait_notifier_cb;
	ret = devm_clk_notifier_register(dev, clk, &mux->clk_nb);
	if (ret)
		dev_err(dev, "failed to register clock notifier: %d\n", ret);

	return ret;
}

static struct clk_hw *
krait_add_div(struct device *dev, int id, const char *s, unsigned int offset)
{
	struct krait_div2_clk *div;
	static struct clk_parent_data p_data[1];
	struct clk_init_data init = {
		.num_parents = ARRAY_SIZE(p_data),
		.ops = &krait_div2_clk_ops,
		.flags = CLK_SET_RATE_PARENT,
	};
	struct clk_hw *clk;
	char *parent_name;
	int cpu, ret;

	div = devm_kzalloc(dev, sizeof(*div), GFP_KERNEL);
	if (!div)
		return ERR_PTR(-ENOMEM);

	div->width = 2;
	div->shift = 6;
	div->lpl = id >= 0;
	div->offset = offset;
	div->hw.init = &init;

	init.name = kasprintf(GFP_KERNEL, "hfpll%s_div", s);
	if (!init.name)
		return ERR_PTR(-ENOMEM);

	init.parent_data = p_data;
	parent_name = kasprintf(GFP_KERNEL, "hfpll%s", s);
	if (!parent_name) {
		clk = ERR_PTR(-ENOMEM);
		goto err_parent_name;
	}

	p_data[0].fw_name = parent_name;
	p_data[0].name = parent_name;

	ret = devm_clk_hw_register(dev, &div->hw);
	if (ret) {
		clk = ERR_PTR(ret);
		goto err_clk;
	}

	clk = &div->hw;

	/* clk-krait ignore any rate change if mux is not flagged as enabled */
	if (id < 0)
		for_each_online_cpu(cpu)
			clk_prepare_enable(div->hw.clk);
	else
		clk_prepare_enable(div->hw.clk);

err_clk:
	kfree(parent_name);
err_parent_name:
	kfree(init.name);

	return clk;
}

static struct clk_hw *
krait_add_sec_mux(struct device *dev, int id, const char *s,
		  unsigned int offset, bool unique_aux)
{
	int cpu, ret;
	struct krait_mux_clk *mux;
	static struct clk_parent_data sec_mux_list[2] = {
		{ .name = "qsb", .fw_name = "qsb" },
		{ .index = -1 },
	};
	struct clk_init_data init = {
		.parent_data = sec_mux_list,
		.num_parents = ARRAY_SIZE(sec_mux_list),
		.ops = &krait_mux_clk_ops,
		.flags = CLK_SET_RATE_PARENT,
	};
	struct clk_hw *clk;
	char *parent_name;

	mux = devm_kzalloc(dev, sizeof(*mux), GFP_KERNEL);
	if (!mux)
		return ERR_PTR(-ENOMEM);

	mux->offset = offset;
	mux->lpl = id >= 0;
	mux->mask = 0x3;
	mux->shift = 2;
	mux->parent_map = sec_mux_map;
	mux->hw.init = &init;
	mux->safe_sel = 0;

	/* Checking for qcom,krait-cc-v1 or qcom,krait-cc-v2 is not
	 * enough to limit this to apq/ipq8064. Directly check machine
	 * compatible to correctly handle this errata.
	 */
	if (of_machine_is_compatible("qcom,ipq8064") ||
	    of_machine_is_compatible("qcom,apq8064"))
		mux->disable_sec_src_gating = true;

	init.name = kasprintf(GFP_KERNEL, "krait%s_sec_mux", s);
	if (!init.name)
		return ERR_PTR(-ENOMEM);

	if (unique_aux) {
		parent_name = kasprintf(GFP_KERNEL, "acpu%s_aux", s);
		if (!parent_name) {
			clk = ERR_PTR(-ENOMEM);
			goto err_aux;
		}
		sec_mux_list[1].fw_name = parent_name;
		sec_mux_list[1].name = parent_name;
	} else {
		sec_mux_list[1].name = "acpu_aux";
	}

	ret = devm_clk_hw_register(dev, &mux->hw);
	if (ret) {
		clk = ERR_PTR(ret);
		goto err_clk;
	}

	clk = &mux->hw;

	ret = krait_notifier_register(dev, mux->hw.clk, mux);
	if (ret) {
		clk = ERR_PTR(ret);
		goto err_clk;
	}

	/* clk-krait ignore any rate change if mux is not flagged as enabled */
	if (id < 0)
		for_each_online_cpu(cpu)
			clk_prepare_enable(mux->hw.clk);
	else
		clk_prepare_enable(mux->hw.clk);

err_clk:
	if (unique_aux)
		kfree(parent_name);
err_aux:
	kfree(init.name);
	return clk;
}

static struct clk_hw *
krait_add_pri_mux(struct device *dev, struct clk_hw *hfpll_div, struct clk_hw *sec_mux,
		  int id, const char *s, unsigned int offset)
{
	int ret;
	struct krait_mux_clk *mux;
	static struct clk_parent_data p_data[3];
	struct clk_init_data init = {
		.parent_data = p_data,
		.num_parents = ARRAY_SIZE(p_data),
		.ops = &krait_mux_clk_ops,
		.flags = CLK_SET_RATE_PARENT,
	};
	struct clk_hw *clk;
	char *hfpll_name;

	mux = devm_kzalloc(dev, sizeof(*mux), GFP_KERNEL);
	if (!mux)
		return ERR_PTR(-ENOMEM);

	mux->mask = 0x3;
	mux->shift = 0;
	mux->offset = offset;
	mux->lpl = id >= 0;
	mux->parent_map = pri_mux_map;
	mux->hw.init = &init;
	mux->safe_sel = 2;

	init.name = kasprintf(GFP_KERNEL, "krait%s_pri_mux", s);
	if (!init.name)
		return ERR_PTR(-ENOMEM);

	hfpll_name = kasprintf(GFP_KERNEL, "hfpll%s", s);
	if (!hfpll_name) {
		clk = ERR_PTR(-ENOMEM);
		goto err_hfpll;
	}

	p_data[0].fw_name = hfpll_name;
	p_data[0].name = hfpll_name;

	p_data[1].hw = hfpll_div;
	p_data[2].hw = sec_mux;

	ret = devm_clk_hw_register(dev, &mux->hw);
	if (ret) {
		clk = ERR_PTR(ret);
		goto err_clk;
	}

	clk = &mux->hw;

	ret = krait_notifier_register(dev, mux->hw.clk, mux);
	if (ret)
		clk = ERR_PTR(ret);

err_clk:
	kfree(hfpll_name);
err_hfpll:
	kfree(init.name);
	return clk;
}

/* id < 0 for L2, otherwise id == physical CPU number */
static struct clk_hw *krait_add_clks(struct device *dev, int id, bool unique_aux)
{
	struct clk_hw *hfpll_div, *sec_mux, *pri_mux;
	unsigned int offset;
	void *p = NULL;
	const char *s;

	if (id >= 0) {
		offset = 0x4501 + (0x1000 * id);
		s = p = kasprintf(GFP_KERNEL, "%d", id);
		if (!s)
			return ERR_PTR(-ENOMEM);
	} else {
		offset = 0x500;
		s = "_l2";
	}

	hfpll_div = krait_add_div(dev, id, s, offset);
	if (IS_ERR(hfpll_div)) {
		pri_mux = hfpll_div;
		goto err;
	}

	sec_mux = krait_add_sec_mux(dev, id, s, offset, unique_aux);
	if (IS_ERR(sec_mux)) {
		pri_mux = sec_mux;
		goto err;
	}

	pri_mux = krait_add_pri_mux(dev, hfpll_div, sec_mux, id, s, offset);

err:
	kfree(p);
	return pri_mux;
}

static struct clk *krait_of_get(struct of_phandle_args *clkspec, void *data)
{
	unsigned int idx = clkspec->args[0];
	struct clk **clks = data;

	if (idx >= clks_max) {
		pr_err("%s: invalid clock index %d\n", __func__, idx);
		return ERR_PTR(-EINVAL);
	}

	return clks[idx] ? : ERR_PTR(-ENODEV);
}

static const struct of_device_id krait_cc_match_table[] = {
	{ .compatible = "qcom,krait-cc-v1", (void *)1UL },
	{ .compatible = "qcom,krait-cc-v2" },
	{}
};
MODULE_DEVICE_TABLE(of, krait_cc_match_table);

static struct clk *krait_l2_clk;
static struct clk *krait_cpu_clks[4];
static struct device *krait_l2_dev;
static struct regulator *krait_l2_reg;
static DEFINE_MUTEX(krait_l2_lock);
static unsigned int krait_cpu_active[4];
static unsigned int krait_cpu_floor[4];
static unsigned int krait_cur_l2_khz;
static unsigned int krait_cur_lvl;
static int krait_cur_uv;
static unsigned int krait_saved_l2_khz;
static unsigned int krait_saved_lvl;
static int krait_saved_uv;
static bool krait_pm_saved;

#define KRAIT_L2_MAX_UV 1150000

static void krait_l2_map(unsigned int max_cpu_khz, unsigned int *l2_khz,
			 unsigned int *vddcx_level, int *min_uv)
{
	if (max_cpu_khz <= 652800) {
		*l2_khz = 576000;
		*vddcx_level = 4;
		*min_uv = 785000;
	} else if (max_cpu_khz <= 960000) {
		*l2_khz = 729600;
		*vddcx_level = 4;
		*min_uv = 805000;
	} else if (max_cpu_khz <= 1497600) {
		*l2_khz = 1036800;
		*vddcx_level = 6;
		*min_uv = 845000;
	} else if (max_cpu_khz <= 1881600) {
		*l2_khz = 1497600;
		*vddcx_level = 6;
		*min_uv = 910000;
	} else {
		*l2_khz = 1728000;
		*vddcx_level = 6;
		*min_uv = 995000;
	}
}

static int krait_l2_khz_to_uv(unsigned int l2_khz)
{
	if (l2_khz <= 576000)
		return 785000;
	if (l2_khz <= 729600)
		return 805000;
	if (l2_khz <= 1036800)
		return 845000;
	if (l2_khz <= 1497600)
		return 910000;
	return 995000;
}

static unsigned int krait_max_khz_locked(const unsigned int arr[4])
{
	unsigned int cpu, max_cpu = 0;

	for (cpu = 0; cpu < 4; cpu++) {
		if (cpu_online(cpu) && arr[cpu] > max_cpu)
			max_cpu = arr[cpu];
	}
	return max_cpu;
}

static void krait_l2_apply_locked(unsigned int target_l2, unsigned int target_lvl,
				  int target_uv)
{
	/* Raise VDDCX_AO first whenever active CPU or target L2 needs a higher corner */
	if (krait_l2_dev && krait_l2_dev->pm_domain && target_lvl > krait_cur_lvl) {
		if (!dev_pm_genpd_set_performance_state(krait_l2_dev, target_lvl))
			krait_cur_lvl = target_lvl;
	}

	if (target_l2 > krait_cur_l2_khz) {
		if (krait_l2_reg && target_uv > krait_cur_uv) {
			if (!regulator_set_voltage(krait_l2_reg, target_uv, KRAIT_L2_MAX_UV))
				krait_cur_uv = target_uv;
		}
		if (!clk_set_rate(krait_l2_clk, (unsigned long)target_l2 * 1000UL))
			krait_cur_l2_khz = target_l2;
	} else if (target_l2 < krait_cur_l2_khz) {
		if (!clk_set_rate(krait_l2_clk, (unsigned long)target_l2 * 1000UL)) {
			krait_cur_l2_khz = target_l2;
			if (krait_l2_reg && target_uv != krait_cur_uv) {
				if (!regulator_set_voltage(krait_l2_reg, target_uv, KRAIT_L2_MAX_UV))
					krait_cur_uv = target_uv;
			}
		}
	} else if (krait_l2_reg && target_uv != krait_cur_uv) {
		if (!regulator_set_voltage(krait_l2_reg, target_uv, KRAIT_L2_MAX_UV))
			krait_cur_uv = target_uv;
	}

	/* Lower VDDCX_AO only after both L2 (if lowered cleanly) and active CPUs allow it */
	if (krait_l2_dev && krait_l2_dev->pm_domain &&
	    target_lvl < krait_cur_lvl && krait_cur_l2_khz <= target_l2) {
		if (!dev_pm_genpd_set_performance_state(krait_l2_dev, target_lvl))
			krait_cur_lvl = target_lvl;
	}
}

static int krait_l2_cpufreq_notifier(struct notifier_block *nb,
				     unsigned long val, void *data)
{
	struct cpufreq_freqs *freqs = data;
	unsigned int cpu, max_active, max_floor;
	unsigned int target_l2, dummy_l2, target_lvl, l2_lvl;
	int target_uv, dummy_uv;

	if (!krait_l2_clk || !freqs || !freqs->policy)
		return NOTIFY_OK;

	mutex_lock(&krait_l2_lock);

	if (val == CPUFREQ_PRECHANGE) {
		for_each_cpu(cpu, freqs->policy->cpus) {
			if (cpu < 4) {
				krait_cpu_active[cpu] = max(freqs->old, freqs->new);
				krait_cpu_floor[cpu] = freqs->new;
			}
		}
		max_active = krait_max_khz_locked(krait_cpu_active);
		max_floor = krait_max_khz_locked(krait_cpu_floor);

		krait_l2_map(max_active, &dummy_l2, &target_lvl, &dummy_uv);
		krait_l2_map(max_floor, &target_l2, &l2_lvl, &target_uv);
		target_lvl = max(target_lvl, l2_lvl);

		if (freqs->new < freqs->old && target_l2 < krait_cur_l2_khz) {
			/* Scale L2/s5 down before CPU drops, keeping cx_ao >= active CPU */
			krait_l2_apply_locked(target_l2, target_lvl, target_uv);
		} else {
			/* Scaling up: raise cx_ao (and s5 if needed) BEFORE CPU raises rate */
			krait_l2_apply_locked(krait_cur_l2_khz, target_lvl,
					      max(krait_cur_uv, target_uv));
		}
	} else if (val == CPUFREQ_POSTCHANGE) {
		for_each_cpu(cpu, freqs->policy->cpus) {
			if (cpu < 4) {
				krait_cpu_active[cpu] = freqs->new;
				krait_cpu_floor[cpu] = freqs->new;
			}
		}
		max_active = krait_max_khz_locked(krait_cpu_active);
		max_floor = krait_max_khz_locked(krait_cpu_floor);
		krait_l2_map(max_active, &dummy_l2, &target_lvl, &dummy_uv);
		krait_l2_map(max_floor, &target_l2, &l2_lvl, &target_uv);
		target_lvl = max(target_lvl, l2_lvl);
		krait_l2_apply_locked(target_l2, target_lvl, target_uv);
	}

	mutex_unlock(&krait_l2_lock);
	return NOTIFY_OK;
}

static struct notifier_block krait_l2_nb = {
	.notifier_call = krait_l2_cpufreq_notifier,
};

static int krait_cc_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct regulator *l2_reg = NULL;

	if (of_machine_is_compatible("qcom,msm8974")) {
		l2_reg = devm_regulator_get_optional(dev, "l2");
		if (IS_ERR(l2_reg)) {
			if (PTR_ERR(l2_reg) == -EPROBE_DEFER)
				return -EPROBE_DEFER;
			l2_reg = NULL;
		}
	}
	unsigned long cur_rate, aux_rate;
	int cpu;
	struct clk_hw *mux, *l2_pri_mux;
	struct clk *clk, **clks;
	bool unique_aux = !!device_get_match_data(dev);

	/* Rate is 1 because 0 causes problems for __clk_mux_determine_rate */
	clk = clk_register_fixed_rate(dev, "qsb", NULL, 0, 1);
	if (IS_ERR(clk))
		return PTR_ERR(clk);

	if (!unique_aux) {
		clk = clk_register_fixed_factor(dev, "acpu_aux",
						"gpll0_vote", 0, 1, 2);
		if (IS_ERR(clk))
			return PTR_ERR(clk);
	}

	/* Krait configurations have at most 4 CPUs and one L2 */
	clks = devm_kcalloc(dev, clks_max, sizeof(*clks), GFP_KERNEL);
	if (!clks)
		return -ENOMEM;

	for_each_possible_cpu(cpu) {
		mux = krait_add_clks(dev, cpu, unique_aux);
		if (IS_ERR(mux))
			return PTR_ERR(mux);
		clks[cpu] = mux->clk;
	}

	l2_pri_mux = krait_add_clks(dev, -1, unique_aux);
	if (IS_ERR(l2_pri_mux))
		return PTR_ERR(l2_pri_mux);
	clks[l2_mux] = l2_pri_mux->clk;

	/*
	 * We don't want the CPU or L2 clocks to be turned off at late init
	 * if CPUFREQ or HOTPLUG configs are disabled. So, bump up the
	 * refcount of these clocks. Any cpufreq/hotplug manager can assume
	 * that the clocks have already been prepared and enabled by the time
	 * they take over.
	 */
	for_each_online_cpu(cpu) {
		clk_prepare_enable(clks[l2_mux]);
		WARN(clk_prepare_enable(clks[cpu]),
		     "Unable to turn on CPU%d clock", cpu);
	}

	/*
	 * Force reinit of HFPLLs and muxes to overwrite any potential
	 * incorrect configuration of HFPLLs and muxes by the bootloader.
	 * While at it, also make sure the cores are running at known rates
	 * and print the current rate.
	 *
	 * The clocks are set to aux clock rate first to make sure the
	 * secondary mux is not sourcing off of QSB. The rate is then set to
	 * two different rates to force a HFPLL reinit under all
	 * circumstances.
	 */
	cur_rate = clk_get_rate(clks[l2_mux]);
	aux_rate = of_machine_is_compatible("qcom,msm8974") ? 300000000 : 384000000;
	if (cur_rate < aux_rate) {
		pr_info("L2 @ Undefined rate. Forcing new rate.\n");
		cur_rate = aux_rate;
	}
	clk_set_rate(clks[l2_mux], aux_rate);
	clk_set_rate(clks[l2_mux], 2);
	clk_set_rate(clks[l2_mux], cur_rate);
	pr_info("L2 @ %lu KHz\n", clk_get_rate(clks[l2_mux]) / 1000);
	for_each_possible_cpu(cpu) {
		clk = clks[cpu];
		cur_rate = clk_get_rate(clk);
		if (cur_rate < aux_rate) {
			pr_info("CPU%d @ Undefined rate. Forcing new rate.\n", cpu);
			cur_rate = aux_rate;
		}

		clk_set_rate(clk, aux_rate);
		clk_set_rate(clk, 2);
		clk_set_rate(clk, cur_rate);
		pr_info("CPU%d @ %lu KHz\n", cpu, clk_get_rate(clk) / 1000);
	}

	of_clk_add_provider(dev->of_node, krait_of_get, clks);

	if (of_machine_is_compatible("qcom,msm8974")) {
		unsigned int cpu, init_lvl = 6;
		struct clk *l2_sec;

		/*
		 * On MSM8974 (unique_aux=false), all 5 sec_muxes (krait0..3 + l2) have
		 * parents [qsb (1 Hz), acpu_aux (300 MHz)]. Park all 5 on acpu_aux so
		 * qsb is never used during HFPLL rate changes.
		 */
		l2_sec = __clk_lookup("krait_l2_sec_mux");
		{
			struct clk *cpu_aux = __clk_lookup("acpu_aux");
			static const char *const cpu_sec_names[4] = {
				"krait0_sec_mux", "krait1_sec_mux",
				"krait2_sec_mux", "krait3_sec_mux",
			};
			if (cpu_aux) {
				clk_prepare_enable(cpu_aux);
				if (l2_sec) {
					clk_prepare_enable(l2_sec);
					clk_set_parent(l2_sec, cpu_aux);
				}
				for (cpu = 0; cpu < 4; cpu++) {
					struct clk *csec = __clk_lookup(cpu_sec_names[cpu]);
					if (csec) {
						clk_prepare_enable(csec);
						clk_set_parent(csec, cpu_aux);
					}
				}
			}
		}

		krait_l2_clk = clks[l2_mux];
		krait_l2_dev = dev;
		krait_cur_l2_khz = clk_get_rate(krait_l2_clk) / 1000;
		{
			unsigned int max_boot_khz = krait_cur_l2_khz;
			unsigned int dummy_l2;
			int init_uv, dummy_uv;

			for (cpu = 0; cpu < 4; cpu++) {
				unsigned int r = clk_get_rate(clks[cpu]) / 1000;

				krait_cpu_clks[cpu] = clks[cpu];
				krait_cpu_active[cpu] = r;
				krait_cpu_floor[cpu] = r;
				if (cpu_online(cpu) && r > max_boot_khz)
					max_boot_khz = r;
			}

			krait_l2_map(max_boot_khz, &dummy_l2, &init_lvl, &dummy_uv);
			init_uv = max(dummy_uv, krait_l2_khz_to_uv(krait_cur_l2_khz));

			if (dev->pm_domain) {
				pm_runtime_enable(dev);
				pm_runtime_get_sync(dev);
				if (!dev_pm_genpd_set_performance_state(dev, init_lvl))
					krait_cur_lvl = init_lvl;
			}

			krait_l2_reg = l2_reg;
			if (krait_l2_reg) {
				if (!regulator_set_voltage(krait_l2_reg, init_uv, KRAIT_L2_MAX_UV))
					krait_cur_uv = init_uv;
				if (regulator_enable(krait_l2_reg))
					dev_warn(dev, "krait-cc: failed to enable l2-supply\n");
			}
		}

		cpufreq_register_notifier(&krait_l2_nb, CPUFREQ_TRANSITION_NOTIFIER);
		pr_info("krait-cc: L2 scaling active (%u kHz, cx_ao %u, s5 %d uV, sec_mux %lu MHz)\n",
			krait_cur_l2_khz, krait_cur_lvl, krait_cur_uv,
			l2_sec ? clk_get_rate(l2_sec) / 1000000UL : 0UL);
	}

	return 0;
}

static int __maybe_unused krait_cc_suspend_late(struct device *dev)
{
	unsigned int cpu, max_real_khz = 0;
	unsigned int target_l2, target_lvl;
	int target_uv;

	(void)dev;
	if (!krait_l2_clk)
		return 0;

	mutex_lock(&krait_l2_lock);
	krait_saved_l2_khz = krait_cur_l2_khz;
	krait_saved_lvl = krait_cur_lvl;
	krait_saved_uv = krait_cur_uv;
	krait_pm_saved = true;

	for (cpu = 0; cpu < 4; cpu++) {
		if (cpu_online(cpu) && krait_cpu_clks[cpu]) {
			unsigned int r = clk_get_rate(krait_cpu_clks[cpu]) / 1000;

			if (r > max_real_khz)
				max_real_khz = r;
		}
	}
	if (!max_real_khz)
		max_real_khz = 300000;

	krait_l2_map(max_real_khz, &target_l2, &target_lvl, &target_uv);
	if (target_l2 < krait_cur_l2_khz || target_lvl < krait_cur_lvl ||
	    target_uv < krait_cur_uv)
		krait_l2_apply_locked(target_l2, target_lvl, target_uv);

	mutex_unlock(&krait_l2_lock);
	return 0;
}

static int __maybe_unused krait_cc_resume_early(struct device *dev)
{
	(void)dev;
	if (!krait_l2_clk)
		return 0;

	mutex_lock(&krait_l2_lock);
	if (krait_pm_saved) {
		krait_pm_saved = false;
		krait_l2_apply_locked(krait_saved_l2_khz, krait_saved_lvl,
				      krait_saved_uv);
	}
	mutex_unlock(&krait_l2_lock);
	return 0;
}

static const struct dev_pm_ops krait_cc_pm_ops = {
	SET_LATE_SYSTEM_SLEEP_PM_OPS(krait_cc_suspend_late, krait_cc_resume_early)
};

static struct platform_driver krait_cc_driver = {
	.probe = krait_cc_probe,
	.driver = {
		.name = "krait-cc",
		.of_match_table = krait_cc_match_table,
		.pm = &krait_cc_pm_ops,
	},
};
module_platform_driver(krait_cc_driver);

MODULE_DESCRIPTION("Krait CPU Clock Driver");
MODULE_LICENSE("GPL v2");
MODULE_ALIAS("platform:krait-cc");
