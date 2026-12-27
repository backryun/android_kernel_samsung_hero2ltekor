// SPDX-License-Identifier: GPL-2.0
/*
 * Exynos 8890: read the boot loader's ECT and this chip's ASV fuses.
 *
 * Read-only.  The boot loader leaves the ECT ("PARA" table: DVFS levels,
 * PLL settings, voltage tables for every ASV group) in RAM and names the
 * place in the /ect node (parameter_address, parameter_size), as Samsung's
 * early_init_dt_scan_ect() expects it.  Samsung's kernel reserves that RAM
 * with memblock_reserve(); here a /reserved-memory node with the compatible
 * below has to cover it, otherwise the table is not trusted.
 *
 * The ASV groups are five words at 0x101E9000.  They are not readable from
 * the normal world; Samsung's asv_get_asvinfo() asks the secure monitor
 * (exynos_smc_readsfr(): SMC_CMD_REG with the address as "read SFR" id) and
 * so does this driver.  Nothing is written anywhere.
 */
#define pr_fmt(fmt) "exynos8890-ect: " fmt

#include <linux/arm-smccc.h>
#include <linux/debugfs.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/kernel.h>
#include <linux/moduleparam.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/seq_file.h>
#include <linux/slab.h>
#include <linux/soc/samsung/exynos8890-ect.h>

#define ASV_INFO_ADDR_BASE	0x101E9000
/* include/linux/smc.h of the vendor kernel */
#define SMC_CMD_REG		((u32)-101)
#define SMC_REG_ID_SFR_R(addr)	((0x3U << 30) | ((addr) >> 2))

static bool asv_smc = true;
module_param(asv_smc, bool, 0444);
MODULE_PARM_DESC(asv_smc, "Read the ASV fuses through the secure monitor (default on)");

static struct ect8890 ect;
static bool ect_ok;
static phys_addr_t ect_phys;
static size_t ect_size;
static struct asv8890_fuse fuse;
static bool fuse_ok;
static long fuse_err;
static u32 table_ver;
static struct exynos8890_cluster_table cluster[EXYNOS8890_NR_CLUSTERS];
static bool cluster_ok[EXYNOS8890_NR_CLUSTERS];

/*
 * The voltage domains other than the CPU clusters whose tables are worked
 * out for this unit, for consumers that must check a clock setting against
 * the voltage the boot loader left on the rail.
 */
static const char * const domain_name[] = {
	"dvfs_int", "dvfs_cam", "dvfs_disp", "dvfs_g3d", "dvs_g3dm",
};
static struct exynos8890_domain_table domain[ARRAY_SIZE(domain_name)];
static bool domain_ok[ARRAY_SIZE(domain_name)];

const struct exynos8890_cluster_table *
exynos8890_ect_cluster(enum exynos8890_cluster c)
{
	if (c >= EXYNOS8890_NR_CLUSTERS || !cluster_ok[c])
		return NULL;
	return &cluster[c];
}
EXPORT_SYMBOL_GPL(exynos8890_ect_cluster);

/*
 * The table of one voltage domain for this chip, by its name in
 * domain_name[].  NULL if the ECT or the fuses could not be read.
 */
const struct exynos8890_domain_table *exynos8890_ect_domain(const char *name)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(domain_name); i++)
		if (domain_ok[i] && !strcmp(domain_name[i], name))
			return &domain[i];
	return NULL;
}
EXPORT_SYMBOL_GPL(exynos8890_ect_domain);

const struct asv8890_fuse *exynos8890_asv_fuse(void)
{
	return fuse_ok ? &fuse : NULL;
}
EXPORT_SYMBOL_GPL(exynos8890_asv_fuse);

/* The tables as the boot loader left them, NULL if they could not be read */
const struct ect8890 *exynos8890_ect(void)
{
	return ect_ok ? &ect : NULL;
}
EXPORT_SYMBOL_GPL(exynos8890_ect);

/* exynos_smc_readsfr() of the vendor kernel: x0 = 0 and the value in x2 */
static int asv_read_fuse_words(u32 *raw)
{
	struct arm_smccc_res res;
	unsigned int i;

	for (i = 0; i < ASV8890_FUSE_WORDS; i++) {
		arm_smccc_smc(SMC_CMD_REG,
			      SMC_REG_ID_SFR_R(ASV_INFO_ADDR_BASE + 4 * i),
			      0, 0, 0, 0, 0, 0, &res);
		if (res.a0) {
			fuse_err = (long)res.a0;
			return -EIO;
		}
		raw[i] = (u32)res.a2;
	}
	return 0;
}

static void show_domain_fuse(struct seq_file *s, const char *name,
			     const struct asv8890_domain_fuse *d)
{
	seq_printf(s, "  %-7s group %2u modifier %+d ssa10 %u ssa11 %u ssa0 %u\n",
		   name, d->group, d->modified, d->ssa10, d->ssa11, d->ssa0);
}

static int summary_show(struct seq_file *s, void *unused)
{
	u32 i;

	seq_printf(s, "ECT at %pa size %#zx, version %s, total %#x, %u blocks\n",
		   &ect_phys, ect_size, ect.version, ect.total_size,
		   ect.num_blocks);
	seq_puts(s, "DVFS domains:\n");
	for (i = 0; i < ect.num_dvfs; i++) {
		const struct ect8890_dvfs_domain *d = &ect.dvfs[i];

		seq_printf(s, "  %-12s %2u levels %2u clocks %7u-%7u kHz boot level %d resume level %d\n",
			   d->name, d->num_levels, d->num_clocks, d->min_khz,
			   d->max_khz, d->boot_level, d->resume_level);
	}
	seq_puts(s, "ASV domains:\n");
	for (i = 0; i < ect.num_asv; i++) {
		const struct ect8890_asv_domain *d = &ect.asv[i];
		u32 t;

		seq_printf(s, "  %-12s %2u levels %2u groups, table versions",
			   d->name, d->num_levels, d->num_groups);
		for (t = 0; t < d->num_tables; t++)
			seq_printf(s, " %d", d->table[t].version);
		seq_putc(s, '\n');
	}
	seq_printf(s, "PLLs: %u, GEN tables: %u, MARGIN domains: %u, memory timing keys: %u\n",
		   ect.num_pll, ect.num_gen, ect.num_margin, ect.num_timing);

	if (!fuse_ok) {
		if (!asv_smc)
			seq_puts(s, "ASV fuses: not read (asv_smc=0)\n");
		else
			seq_printf(s, "ASV fuses: read failed, monitor returned %ld\n",
				   fuse_err);
		return 0;
	}
	seq_printf(s, "ASV fuse words (0x%08x, via SMC): %08x %08x %08x %08x %08x\n",
		   ASV_INFO_ADDR_BASE, fuse.raw[0], fuse.raw[1], fuse.raw[2],
		   fuse.raw[3], fuse.raw[4]);
	seq_printf(s, "ASV table version: fused %u (%s), used %u\n",
		   fuse.table_ver, fuse.fused ? "groups fused" : "NOT fused",
		   table_ver);
	show_domain_fuse(s, "mngs", &fuse.mngs);
	show_domain_fuse(s, "apollo", &fuse.apollo);
	show_domain_fuse(s, "g3d", &fuse.g3d);
	show_domain_fuse(s, "mif", &fuse.mif);
	show_domain_fuse(s, "int", &fuse.intr);
	show_domain_fuse(s, "disp", &fuse.disp);
	show_domain_fuse(s, "cp", &fuse.cp);
	seq_printf(s, "PMIC tracking fuses (vthr/delta): mngs %u/%u apollo %u/%u int %u/%u mif %u/%u g3dm %u,%u; g3d mcs %u,%u\n",
		   fuse.mngs_vthr, fuse.mngs_delta, fuse.apollo_vthr,
		   fuse.apollo_delta, fuse.int_vthr, fuse.int_delta,
		   fuse.mif_vthr, fuse.mif_delta, fuse.g3dm_vthr1,
		   fuse.g3dm_vthr2, fuse.g3d_mcs0, fuse.g3d_mcs1);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(summary);

static int cluster_show(struct seq_file *s, void *unused)
{
	enum exynos8890_cluster c = (uintptr_t)s->private;
	const struct exynos8890_cluster_table *t = &cluster[c];
	u32 lv;

	if (!cluster_ok[c]) {
		seq_puts(s, "no table (ECT or fuses not readable)\n");
		return 0;
	}
	seq_printf(s, "%s: ASV table version %u, group %u, margin up to %u uV, ASV limits %u-%u kHz, boot level %d\n",
		   t->name, t->table_ver, t->group, t->margin_uv_max,
		   t->asv_min_level >= 0 ? t->khz[t->asv_min_level] : 0,
		   t->asv_max_level >= 0 ? t->khz[t->asv_max_level] : 0,
		   t->dvfs->boot_level);
	seq_puts(s, "level      kHz       uV  asv\n");
	for (lv = 0; lv < t->num_levels; lv++)
		seq_printf(s, "L%-4u %8u %8u  %s\n", lv, t->khz[lv], t->uv[lv],
			   t->asv_en[lv] ? "on" : "off");
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(cluster);

static int domain_show(struct seq_file *s, void *unused)
{
	unsigned int i = (uintptr_t)s->private;
	const struct exynos8890_domain_table *t = &domain[i];
	u32 lv, c;

	if (!domain_ok[i]) {
		seq_puts(s, "no table (ECT or fuses not readable)\n");
		return 0;
	}
	seq_printf(s, "%s: ASV table version %u, group %u (%s fuses), margin up to %u uV, boot level %d\n",
		   t->name, t->table_ver, t->group, t->fuse_name,
		   t->margin_uv_max, t->dvfs->boot_level);
	seq_puts(s, "level      kHz       uV  asv  dvfs  clocks");
	for (c = 0; c < t->dvfs->num_clocks; c++)
		seq_printf(s, " %s", t->dvfs->clock[c]);
	seq_putc(s, '\n');
	for (lv = 0; lv < t->num_levels; lv++) {
		seq_printf(s, "L%-4u %8u %8u  %-3s  %-4s ", lv, t->khz[lv],
			   t->uv[lv], t->asv_en[lv] ? "on" : "off",
			   t->dvfs->level_en[lv] ? "on" : "off");
		for (c = 0; c < t->dvfs->num_clocks; c++)
			seq_printf(s, " %u",
				   t->dvfs->value[lv * t->dvfs->num_clocks + c]);
		seq_putc(s, '\n');
	}
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(domain);

/* The table of the version in use, every group, without margin and SSA */
static int asv_tables_show(struct seq_file *s, void *unused)
{
	u32 i, t, lv, g;

	for (i = 0; i < ect.num_asv; i++) {
		const struct ect8890_asv_domain *d = &ect.asv[i];

		for (t = 0; t < d->num_tables; t++) {
			const struct ect8890_asv_table *tb = &d->table[t];

			if (tb->version < 0 || (u32)tb->version != table_ver)
				continue;
			seq_printf(s, "%s table %d (uV, groups 0-%u)\n",
				   d->name, tb->version, d->num_groups - 1);
			for (lv = 0; lv < d->num_levels; lv++) {
				seq_printf(s, "%5u %s", d->level_mhz[lv],
					   !tb->level_en || tb->level_en[lv] ?
					   "on " : "off");
				for (g = 0; g < d->num_groups; g++)
					seq_printf(s, " %7u",
						   tb->uv[lv * d->num_groups + g]);
				seq_putc(s, '\n');
			}
		}
	}
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(asv_tables);

static int dvfs_show(struct seq_file *s, void *unused)
{
	u32 i, lv, c;

	for (i = 0; i < ect.num_dvfs; i++) {
		const struct ect8890_dvfs_domain *d = &ect.dvfs[i];

		seq_printf(s, "%s:", d->name);
		for (c = 0; c < d->num_clocks; c++)
			seq_printf(s, " %s", d->clock[c]);
		seq_putc(s, '\n');
		for (lv = 0; lv < d->num_levels; lv++) {
			seq_printf(s, "  %8u %s", d->level_khz[lv],
				   d->level_en[lv] ? "on " : "off");
			for (c = 0; c < d->num_clocks; c++)
				seq_printf(s, " %u",
					   d->value[lv * d->num_clocks + c]);
			seq_putc(s, '\n');
		}
	}
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(dvfs);

static int pll_show(struct seq_file *s, void *unused)
{
	u32 i, r;

	for (i = 0; i < ect.num_pll; i++) {
		const struct ect8890_pll *p = &ect.pll[i];

		seq_printf(s, "%s type %u\n", p->name, p->type);
		for (r = 0; r < p->num_rates; r++)
			seq_printf(s, "  %10u Hz p %u m %u s %u k %u\n",
				   p->rate[r].hz, p->rate[r].p, p->rate[r].m,
				   p->rate[r].s, p->rate[r].k);
	}
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(pll);

static void __init ect_debugfs(void)
{
	struct dentry *dir = debugfs_create_dir("exynos8890-ect", NULL);
	unsigned int i;

	debugfs_create_file("summary", 0444, dir, NULL, &summary_fops);
	debugfs_create_file("apollo", 0444, dir,
			    (void *)(uintptr_t)EXYNOS8890_APOLLO, &cluster_fops);
	debugfs_create_file("mngs", 0444, dir,
			    (void *)(uintptr_t)EXYNOS8890_MNGS, &cluster_fops);
	for (i = 0; i < ARRAY_SIZE(domain_name); i++)
		debugfs_create_file(domain_name[i], 0444, dir,
				    (void *)(uintptr_t)i, &domain_fops);
	debugfs_create_file("asv_tables", 0444, dir, NULL, &asv_tables_fops);
	debugfs_create_file("dvfs", 0444, dir, NULL, &dvfs_fops);
	debugfs_create_file("pll", 0444, dir, NULL, &pll_fops);
}

/*
 * Where the table is: /ect as the boot loader (or the board file) states
 * it, accepted only inside the reserved region.  Without the /ect node the
 * reserved region itself is used.
 */
static int __init ect_locate(struct resource *res)
{
	struct device_node *np;
	u32 addr, size;
	int ret;

	np = of_find_compatible_node(NULL, NULL, "samsung,exynos8890-ect");
	if (!np) {
		pr_info("no reserved-memory node for the ECT, not reading it\n");
		return -ENODEV;
	}
	ret = of_address_to_resource(np, 0, res);
	of_node_put(np);
	if (ret)
		return ret;

	np = of_find_node_by_path("/ect");
	if (!np)
		return 0;
	ret = of_property_read_u32(np, "parameter_address", &addr);
	if (!ret)
		ret = of_property_read_u32(np, "parameter_size", &size);
	of_node_put(np);
	if (ret)
		return 0;
	if (addr < res->start || !size ||
	    (u64)addr + size > (u64)res->end + 1) {
		pr_err("/ect says %#x size %#x, outside the reserved %pR: not reading it\n",
		       addr, size, res);
		return -EINVAL;
	}
	res->start = addr;
	res->end = addr + size - 1;
	return 0;
}

static int __init exynos8890_ect_init(void)
{
	static const char * const cname[] = { "apollo", "mngs" };
	struct resource res;
	u32 raw[ASV8890_FUSE_WORDS];
	void *blob;
	u32 i, lv;
	int ret, c;

	if (!of_machine_is_compatible("samsung,exynos8890"))
		return 0;
	if (ect_locate(&res))
		return 0;

	ect_phys = res.start;
	ect_size = resource_size(&res);
	blob = memremap(ect_phys, ect_size, MEMREMAP_WB);
	if (!blob) {
		pr_err("cannot map %pR\n", &res);
		return 0;
	}
	ret = ect8890_parse(blob, ect_size, &ect);
	memunmap(blob);
	if (ret) {
		pr_err("%s at %pa (%d)\n", ret == -ENODEV ?
		       "no PARA signature" : "malformed table", &ect_phys, ret);
		return 0;
	}
	ect_ok = true;

	pr_info("ECT at %pa size %#zx, version %s, total %#x, %u blocks\n",
		&ect_phys, ect_size, ect.version, ect.total_size,
		ect.num_blocks);
	for (i = 0; i < ect.num_dvfs; i++)
		pr_info("DVFS %-12s %2u levels %2u clocks %7u-%7u kHz boot level %d\n",
			ect.dvfs[i].name, ect.dvfs[i].num_levels,
			ect.dvfs[i].num_clocks, ect.dvfs[i].min_khz,
			ect.dvfs[i].max_khz, ect.dvfs[i].boot_level);

	ect_debugfs();

	if (!asv_smc) {
		pr_info("ASV fuses not read (asv_smc=0)\n");
		return 0;
	}
	ret = asv_read_fuse_words(raw);
	if (ret) {
		pr_err("ASV fuse read refused by the secure monitor (%ld)\n",
		       fuse_err);
		return 0;
	}
	asv8890_decode_fuse(raw, &fuse);
	if (asv8890_table_version(&ect, &fuse, &table_ver)) {
		pr_err("no ASV block in the ECT\n");
		return 0;
	}
	fuse_ok = true;

	pr_info("ASV fuse words %08x %08x %08x %08x %08x\n",
		raw[0], raw[1], raw[2], raw[3], raw[4]);
	pr_info("ASV table version %u (fused %u, %s); groups mngs %u%+d apollo %u%+d g3d %u%+d mif %u%+d int %u%+d disp %u%+d\n",
		table_ver, fuse.table_ver,
		fuse.fused ? "groups fused" : "NOT fused",
		fuse.mngs.group, fuse.mngs.modified,
		fuse.apollo.group, fuse.apollo.modified,
		fuse.g3d.group, fuse.g3d.modified,
		fuse.mif.group, fuse.mif.modified,
		fuse.intr.group, fuse.intr.modified,
		fuse.disp.group, fuse.disp.modified);
	pr_info("ASV ssa10/ssa11/ssa0: mngs %u/%u/%u apollo %u/%u/%u; PMIC vthr/delta: mngs %u/%u apollo %u/%u\n",
		fuse.mngs.ssa10, fuse.mngs.ssa11, fuse.mngs.ssa0,
		fuse.apollo.ssa10, fuse.apollo.ssa11, fuse.apollo.ssa0,
		fuse.mngs_vthr, fuse.mngs_delta,
		fuse.apollo_vthr, fuse.apollo_delta);

	for (c = EXYNOS8890_NR_CLUSTERS - 1; c >= 0; c--) {
		struct exynos8890_cluster_table *t = &cluster[c];

		ret = asv8890_cluster_table(&ect, &fuse, table_ver, c, t);
		if (ret) {
			pr_err("%s: no voltage table (%d)\n", cname[c], ret);
			continue;
		}
		pr_info("%s: table version %u group %u, margin up to %u uV, ASV limits %u-%u kHz\n",
			t->name, t->table_ver, t->group, t->margin_uv_max,
			t->asv_min_level >= 0 ? t->khz[t->asv_min_level] : 0,
			t->asv_max_level >= 0 ? t->khz[t->asv_max_level] : 0);
		for (lv = 0; lv < t->num_levels; lv++)
			pr_info("%s L%-2u %7u kHz %7u uV%s\n", t->name, lv,
				t->khz[lv], t->uv[lv],
				t->asv_en[lv] ? "" : "  (off in the ASV table)");
		cluster_ok[c] = true;
	}

	for (i = 0; i < ARRAY_SIZE(domain_name); i++) {
		struct exynos8890_domain_table *t = &domain[i];

		ret = asv8890_domain_table(&ect, &fuse, table_ver,
					   domain_name[i], t);
		if (ret) {
			pr_err("%s: no voltage table (%d)\n", domain_name[i],
			       ret);
			continue;
		}
		pr_info("%s: table version %u group %u (%s fuses), margin up to %u uV, %u levels %u-%u kHz, %u-%u uV\n",
			t->name, t->table_ver, t->group, t->fuse_name,
			t->margin_uv_max, t->num_levels,
			t->khz[t->num_levels - 1], t->khz[0],
			t->uv[t->num_levels - 1], t->uv[0]);
		/*
		 * The camera domain shares its rail with the display: its
		 * levels are what the camera driver checks the rail against.
		 */
		if (!strcmp(t->name, "dvfs_cam"))
			for (lv = 0; lv < t->num_levels; lv++)
				pr_info("%s L%-2u %7u kHz %7u uV%s\n", t->name,
					lv, t->khz[lv], t->uv[lv],
					t->asv_en[lv] ? "" :
					"  (off in the ASV table)");
		domain_ok[i] = true;
	}
	return 0;
}
subsys_initcall(exynos8890_ect_init);
