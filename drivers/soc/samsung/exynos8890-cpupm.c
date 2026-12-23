// SPDX-License-Identifier: GPL-2.0
/*
 * Exynos 8890: SoC side of the per-core power-down idle state ("C2").
 *
 * The state itself is plain device tree (idle-states, PSCI CPU_SUSPEND with
 * power state 0x00010000) and the stock cpuidle-psci driver.  This file adds
 * what Samsung's Galaxy S7 kernel does around that call
 * (drivers/cpuidle/cpuidle-exynos64.c exynos_enter_c2(),
 * drivers/soc/samsung/exynos-powermode.c enter_c2()/wakeup_from_c2(),
 * drivers/soc/samsung/exynos-pmu.c exynos_cpu_down()/exynos_cpu_up()):
 *
 *   entry: PMU <CPU>_CONFIGURATION[3:0] = 0, then CPU_SUSPEND
 *   the call came back (no power-down happened, a few percent of the
 *   entries): flush_tlb_all(), then <CPU>_CONFIGURATION[3:0] = 0xf
 *   woken up after a power-down: nothing, the firmware has restored it
 *   restart or power-off: cpuidle is paused (exynos_cpuidle_reboot_notifier())
 *
 * Without the TLB flush after a refused entry the 5.10 port of this phone
 * froze or jumped to address 0 under Android.
 *
 * and, once at boot, the PMU options of pwrcal_syspwr_init()
 * (pwrcal/S5E8890/S5E8890-syspwr.c) that concern the CPUs:
 * init_pmu_cpu_option(), init_pmu_l2_option(), init_pmu_up_scheduler().
 *
 * Not here, on purpose: cluster power-down (CPUSEQUENCER_OPTION, PSCI
 * affinity level 1) and the system idle modes (SICD).  CPUSEQUENCER_OPTION
 * is only read.
 */
#define pr_fmt(fmt) "exynos8890-cpupm: " fmt

#include <linux/cpu.h>
#include <linux/cpuidle.h>
#include <linux/cpumask.h>
#include <linux/debugfs.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/moduleparam.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/percpu.h>
#include <linux/reboot.h>
#include <linux/seq_file.h>
#include <linux/smp.h>
#include <linux/soc/samsung/exynos8890-cpupm.h>
#include <asm/cputype.h>
#include <asm/smp_plat.h>
#include <asm/tlbflush.h>

/* PMU, per core: index = (MPIDR Aff1 << 2) | Aff0, Mongoose 0-3, A53 4-7 */
#define PMU_CPU_CONFIGURATION(n)	(0x2000 + (n) * 0x80)
#define PMU_CPU_STATUS(n)		(0x2004 + (n) * 0x80)
#define PMU_CPU_OPTION(n)		(0x2008 + (n) * 0x80)
#define PMU_CPU_DURATION0(n)		(0x2010 + (n) * 0x80)
#define CPU_LOCAL_PWR_CFG		0xf
/* per cluster: 0 Mongoose, 1 A53 */
#define PMU_NONCPU_OPTION(c)		(0x2408 + (c) * 0x20)
#define PMU_NONCPU_DURATION0(c)		(0x2410 + (c) * 0x20)
#define PMU_CPUSEQUENCER_OPTION(c)	(0x2488 + (c) * 0x20)
#define PMU_L2_OPTION(c)		(0x2608 + (c) * 0x20)
#define PMU_UP_SCHEDULER		0x0120

/* <CPU>_OPTION */
#define EMULATION			BIT(31)
#define ENABLE_DBGNOPWRDWN		BIT(30)
#define USE_SMPEN			BIT(28)
#define DBGPWRDWNREQ_EMULATION		BIT(27)
#define RESET_EMULATION			BIT(26)
#define CLAMP_EMULATION			BIT(25)
#define USE_STANDBYWFE			BIT(24)
#define IGNORE_OUTPUT_UPDATE_DONE	BIT(20)
#define REQ_LAST_CPU			BIT(17)
#define USE_STANDBYWFI			BIT(16)
#define SKIP_DBGPWRDWN			BIT(15)
#define USE_DELAYED_RESET_ASSERTION	BIT(12)
#define ENABLE_GPR_CPUPWRUP		BIT(9)
#define ENABLE_AUTO_WAKEUP_INT_REQ	BIT(8)
#define USE_IRQCPU_FOR_PWRUP		BIT(5)
#define USE_IRQCPU_FOR_PWRDOWN		BIT(4)
#define USE_MEMPWR_FEEDBACK		BIT(3)
#define USE_MEMPWR_COUNTER		BIT(2)
#define USE_SC_FEEDBACK			BIT(1)
#define USE_SC_COUNTER			BIT(0)
/* <CLUSTER>_L2_OPTION */
#define USE_AUTOMATIC_L2FLUSHREQ	BIT(17)
#define USE_STANDBYWFIL2		BIT(16)
#define USE_RETENTION			BIT(4)
/* UP_SCHEDULER */
#define ENABLE_MNGS_CPU			BIT(0)
#define ENABLE_APOLLO_CPU		BIT(1)

#define CPU_OPTION_CLEAR (EMULATION | ENABLE_DBGNOPWRDWN |		\
	DBGPWRDWNREQ_EMULATION | RESET_EMULATION | CLAMP_EMULATION |	\
	USE_STANDBYWFE | IGNORE_OUTPUT_UPDATE_DONE | REQ_LAST_CPU |	\
	SKIP_DBGPWRDWN | USE_DELAYED_RESET_ASSERTION |			\
	ENABLE_GPR_CPUPWRUP | USE_IRQCPU_FOR_PWRUP |			\
	USE_IRQCPU_FOR_PWRDOWN | USE_MEMPWR_COUNTER | USE_SC_FEEDBACK)
#define CPU_OPTION_SET (USE_SMPEN | USE_STANDBYWFI |			\
	ENABLE_AUTO_WAKEUP_INT_REQ | USE_MEMPWR_FEEDBACK | USE_SC_COUNTER)

#define C2_STATE_INDEX	1	/* the only state after WFI */

DEFINE_STATIC_KEY_FALSE(exynos8890_cpupm_key);

struct cpupm_cpu {
	void __iomem *config;
	unsigned long entered;
	unsigned long refused;	/* CPU_SUSPEND returned */
	unsigned long blocked;	/* switched off by parameter */
	bool mngs;
};

static DEFINE_PER_CPU(struct cpupm_cpu, cpupm_cpu);
static void __iomem *pmu;
static bool late_done;
static DEFINE_MUTEX(cpupm_lock);

static bool enable = true;
module_param(enable, bool, 0444);
MODULE_PARM_DESC(enable, "0: no PMU setup and no core power-down at all");

/* [0] apollo (cpu0-3), [1] mngs (cpu4-7); read in the idle path */
static bool cluster_on[2] = { true, true };

static void cpupm_apply(void)
{
	int cpu;

	if (!late_done)
		return;
	for_each_possible_cpu(cpu) {
		struct cpuidle_device *dev = per_cpu(cpuidle_devices, cpu);
		struct cpuidle_driver *drv = cpuidle_get_cpu_driver(dev);
		bool on = enable && cluster_on[per_cpu(cpupm_cpu, cpu).mngs];

		if (!dev || !drv || drv->state_count <= C2_STATE_INDEX)
			continue;
		cpuidle_driver_state_disabled(drv, C2_STATE_INDEX, !on);
	}
}

static int cluster_param_set(const char *val, const struct kernel_param *kp)
{
	int ret;

	mutex_lock(&cpupm_lock);
	ret = param_set_bool(val, kp);
	if (!ret)
		cpupm_apply();
	mutex_unlock(&cpupm_lock);
	return ret;
}

static const struct kernel_param_ops cluster_param_ops = {
	.set = cluster_param_set,
	.get = param_get_bool,
};
module_param_cb(apollo, &cluster_param_ops, &cluster_on[0], 0644);
MODULE_PARM_DESC(apollo, "Core power-down in idle for cpu0-3 (default 1)");
module_param_cb(mngs, &cluster_param_ops, &cluster_on[1], 0644);
MODULE_PARM_DESC(mngs, "Core power-down in idle for cpu4-7 (default 1)");

/*
 * Both run in the idle path with interrupts off and RCU not watching: raw
 * accessors, nothing that can be traced.  Each CPU only writes its own
 * register.
 */
notrace int __exynos8890_cpupm_enter(void)
{
	struct cpupm_cpu *c = this_cpu_ptr(&cpupm_cpu);

	if (unlikely(!c->config || !cluster_on[c->mngs])) {
		c->blocked++;
		return -EPERM;
	}
	__raw_writel(__raw_readl(c->config) & ~CPU_LOCAL_PWR_CFG, c->config);
	c->entered++;
	return 0;
}

notrace void __exynos8890_cpupm_abort(void)
{
	struct cpupm_cpu *c = this_cpu_ptr(&cpupm_cpu);

	flush_tlb_all();
	__raw_writel(__raw_readl(c->config) | CPU_LOCAL_PWR_CFG, c->config);
	c->refused++;
}

static void pmu_update(unsigned int reg, u32 clear, u32 set)
{
	u32 old = readl(pmu + reg), val = (old & ~clear) | set;

	if (val != old)
		writel(val, pmu + reg);
}

/* init_pmu_l2_option(), init_pmu_cpu_option(), init_pmu_up_scheduler() */
static void __init cpupm_pmu_init(void)
{
	unsigned int i;

	for (i = 0; i < 2; i++) {
		pmu_update(PMU_NONCPU_OPTION(i), USE_SC_FEEDBACK, USE_SC_COUNTER);
		pmu_update(PMU_NONCPU_DURATION0(i), 0xf << 8, 0x3 << 8);
		pmu_update(PMU_NONCPU_DURATION0(i), 0xf << 4, 0x3 << 4);
		pmu_update(PMU_L2_OPTION(i),
			   USE_AUTOMATIC_L2FLUSHREQ | USE_RETENTION,
			   USE_STANDBYWFIL2);
	}
	for (i = 0; i < 8; i++) {
		pmu_update(PMU_CPU_OPTION(i), CPU_OPTION_CLEAR, CPU_OPTION_SET);
		pmu_update(PMU_CPU_DURATION0(i), 0xf << 8, 0x3 << 8);
		pmu_update(PMU_CPU_DURATION0(i), 0xf << 4, 0x3 << 4);
	}
	pmu_update(PMU_UP_SCHEDULER, 0, ENABLE_MNGS_CPU);
	pmu_update(PMU_UP_SCHEDULER, 0, ENABLE_APOLLO_CPU);
}

static void cpupm_show_regs(struct seq_file *s)
{
	unsigned int i;

	for (i = 0; i < 8; i++) {
		u32 cfg = readl(pmu + PMU_CPU_CONFIGURATION(i));
		u32 st = readl(pmu + PMU_CPU_STATUS(i));
		u32 opt = readl(pmu + PMU_CPU_OPTION(i));
		u32 dur = readl(pmu + PMU_CPU_DURATION0(i));

		if (s)
			seq_printf(s, "pmu core %u (%s%u): config %#x status %#x option %#010x duration0 %#x\n",
				   i, i < 4 ? "mngs" : "apollo", i & 3, cfg,
				   st, opt, dur);
		else
			pr_info("pmu core %u (%s%u): config %#x status %#x option %#010x duration0 %#x\n",
				i, i < 4 ? "mngs" : "apollo", i & 3, cfg, st,
				opt, dur);
	}
	for (i = 0; i < 2; i++) {
		u32 nc = readl(pmu + PMU_NONCPU_OPTION(i));
		u32 nd = readl(pmu + PMU_NONCPU_DURATION0(i));
		u32 l2 = readl(pmu + PMU_L2_OPTION(i));
		u32 seq = readl(pmu + PMU_CPUSEQUENCER_OPTION(i));

		if (s)
			seq_printf(s, "pmu %s: noncpu option %#x duration0 %#x, l2 option %#x, cpusequencer option %#x\n",
				   i ? "apollo" : "mngs", nc, nd, l2, seq);
		else
			pr_info("pmu %s: noncpu option %#x duration0 %#x, l2 option %#x, cpusequencer option %#x\n",
				i ? "apollo" : "mngs", nc, nd, l2, seq);
	}
	if (s)
		seq_printf(s, "pmu up_scheduler %#x\n",
			   readl(pmu + PMU_UP_SCHEDULER));
	else
		pr_info("pmu up_scheduler %#x\n", readl(pmu + PMU_UP_SCHEDULER));
}

static int stats_show(struct seq_file *s, void *unused)
{
	int cpu;

	seq_printf(s, "enable %d apollo %d mngs %d\n", enable, cluster_on[0],
		   cluster_on[1]);
	seq_puts(s, "cpu  entered  refused  blocked   (refused: CPU_SUSPEND returned, TLB flushed)\n");
	for_each_possible_cpu(cpu) {
		struct cpupm_cpu *c = &per_cpu(cpupm_cpu, cpu);

		seq_printf(s, "%3d %8lu %8lu %8lu\n", cpu, c->entered,
			   c->refused, c->blocked);
	}
	cpupm_show_regs(s);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(stats);

static int __init exynos8890_cpupm_init(void)
{
	struct device_node *np;
	int cpu;

	if (!of_machine_is_compatible("samsung,exynos8890"))
		return 0;
	np = of_find_compatible_node(NULL, NULL, "samsung,exynos8890-pmu");
	if (!np)
		return 0;
	pmu = of_iomap(np, 0);
	of_node_put(np);
	if (!pmu)
		return -ENOMEM;

	pr_info("as the boot loader left it:\n");
	cpupm_show_regs(NULL);
	if (enable) {
		cpupm_pmu_init();
		pr_info("after Samsung's CPU power options:\n");
		cpupm_show_regs(NULL);
	} else {
		pr_info("disabled by parameter: PMU untouched, no core power-down\n");
	}

	for_each_possible_cpu(cpu) {
		struct cpupm_cpu *c = &per_cpu(cpupm_cpu, cpu);
		u64 mpidr = cpu_logical_map(cpu);
		unsigned int n = MPIDR_AFFINITY_LEVEL(mpidr, 1) << 2 |
				 MPIDR_AFFINITY_LEVEL(mpidr, 0);

		if (n >= 8) {
			pr_err("cpu%d: unexpected MPIDR %#llx\n", cpu, mpidr);
			continue;
		}
		c->mngs = n < 4;
		if (enable)
			c->config = pmu + PMU_CPU_CONFIGURATION(n);
	}
	/* From here on every powering-down CPU_SUSPEND goes through the hooks */
	static_branch_enable(&exynos8890_cpupm_key);
	debugfs_create_file("stats", 0444,
			    debugfs_create_dir("exynos8890-cpupm", NULL), NULL,
			    &stats_fops);
	return 0;
}
subsys_initcall(exynos8890_cpupm_init);

/*
 * exynos_cpuidle_reboot_notifier(): no core is powered down any more once a
 * restart or power-off has begun; the idle loop falls back to WFI.
 */
static int cpupm_reboot(struct notifier_block *nb, unsigned long event,
			void *cmd)
{
	if (event == SYS_RESTART || event == SYS_POWER_OFF)
		cpuidle_pause();
	return NOTIFY_OK;
}

static struct notifier_block cpupm_reboot_nb = {
	.notifier_call = cpupm_reboot,
};

/* cpuidle-psci has registered its states by now: apply the switches */
static int __init exynos8890_cpupm_late_init(void)
{
	if (!pmu)
		return 0;
	mutex_lock(&cpupm_lock);
	late_done = true;
	cpupm_apply();
	mutex_unlock(&cpupm_lock);
	register_reboot_notifier(&cpupm_reboot_nb);
	return 0;
}
late_initcall(exynos8890_cpupm_late_init);
