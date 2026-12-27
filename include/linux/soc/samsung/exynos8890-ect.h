/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Exynos 8890: the boot loader's ECT ("PARA") tables and this chip's ASV
 * fuses, read-only.
 */
#ifndef __LINUX_SOC_EXYNOS8890_ECT_H
#define __LINUX_SOC_EXYNOS8890_ECT_H

#include <linux/types.h>

#define ECT8890_NAME_LEN	64
#define ECT8890_MAX_DOMAINS	16
#define ECT8890_MAX_LEVELS	64
#define ECT8890_MAX_CLOCKS	96
#define ECT8890_MAX_GROUPS	16
#define ECT8890_MAX_TABLES	32
#define ECT8890_MAX_PLLS	32
#define ECT8890_MAX_PLL_RATES	64
#define ECT8890_MAX_GEN		32
#define ECT8890_MAX_GEN_CELLS	1024
#define ECT8890_MAX_TIMING	64
#define ECT8890_MAX_TIMING_PARAMS	64
#define ECT8890_MAX_MINLOCK	8
#define ECT8890_PMIC_STEP_UV	6250

struct ect8890_dvfs_domain {
	char name[ECT8890_NAME_LEN];
	u32 max_khz;
	u32 min_khz;
	s32 boot_level;
	s32 resume_level;
	u32 num_clocks;
	u32 num_levels;
	char (*clock)[ECT8890_NAME_LEN];	/* [num_clocks] */
	u32 *level_khz;				/* [num_levels] */
	s32 *level_en;				/* [num_levels] */
	u32 *value;				/* [num_levels * num_clocks] */
};

struct ect8890_asv_table {
	s32 version;
	s32 boot_level;
	s32 resume_level;
	s32 *level_en;		/* [num_levels], NULL before parser version 2 */
	u32 *uv;		/* [num_levels * num_groups] */
};

struct ect8890_asv_domain {
	char name[ECT8890_NAME_LEN];
	u32 num_groups;
	u32 num_levels;
	u32 num_tables;
	u32 *level_mhz;		/* [num_levels] */
	struct ect8890_asv_table *table;
};

struct ect8890_pll_rate {
	u32 hz;
	u32 p, m, s, k;
};

struct ect8890_pll {
	char name[ECT8890_NAME_LEN];
	u32 type;
	u32 num_rates;
	struct ect8890_pll_rate *rate;
};

struct ect8890_gen_table {
	char name[ECT8890_NAME_LEN];
	u32 num_cols;
	u32 num_rows;
	u32 *cell;		/* [num_rows * num_cols] */
};

struct ect8890_margin_domain {
	char name[ECT8890_NAME_LEN];
	u32 num_groups;
	u32 num_levels;
	u32 *uv;		/* [num_levels * num_groups] */
};

/*
 * TIMING block, one entry per key of the memory chips.  The lowest byte of
 * the key says what the values are: 1 = memory controller settings of each
 * MIF level, 3 = microvolts to add to each MIF level.
 */
struct ect8890_timing {
	u64 key;
	u32 num_params;
	u32 num_levels;
	u32 *value;		/* [num_levels * num_params] */
};

/*
 * MINLOCK block: the slowest memory (sub) for each speed of a CPU cluster
 * (main), fastest first.  Domains "dvfs_little" and "dvfs_big".
 */
struct ect8890_minlock_level {
	u32 main_khz;
	u32 sub_khz;
};

struct ect8890_minlock {
	char name[ECT8890_NAME_LEN];
	u32 num_levels;
	struct ect8890_minlock_level *level;
};

struct ect8890 {
	char version[5];
	u32 total_size;
	u32 num_blocks;

	u32 num_dvfs;
	struct ect8890_dvfs_domain *dvfs;
	u32 num_asv;
	struct ect8890_asv_domain *asv;
	u32 num_pll;
	struct ect8890_pll *pll;
	u32 num_gen;
	struct ect8890_gen_table *gen;
	u32 num_margin;
	struct ect8890_margin_domain *margin;
	u32 num_timing;
	struct ect8890_timing *timing;
	u32 num_minlock;
	struct ect8890_minlock *minlock;
};

/* One voltage domain of the fuse block at 0x101E9000 (asv_tbl_info) */
struct asv8890_domain_fuse {
	u8 group;		/* 4 bits */
	s8 modified;		/* 4 bits, signed */
	u8 ssa10;		/* 2 bits */
	u8 ssa11;		/* 2 bits */
	u8 ssa0;		/* 4 bits */
};

#define ASV8890_FUSE_WORDS	5

struct asv8890_fuse {
	u32 raw[ASV8890_FUSE_WORDS];
	struct asv8890_domain_fuse mngs, apollo, g3d, mif, intr, disp, cp;
	u8 table_ver;		/* as fused */
	bool fused;
	u8 mngs_vthr, mngs_delta;
	u8 apollo_vthr, apollo_delta;
	u8 g3dm_vthr1, g3dm_vthr2;
	u8 int_vthr, int_delta;
	u8 mif_vthr, mif_delta;
	u8 g3d_mcs0, g3d_mcs1;
};

enum exynos8890_cluster {
	EXYNOS8890_APOLLO,	/* cpu0-3, Cortex-A53, ECT "dvfs_little" */
	EXYNOS8890_MNGS,	/* cpu4-7, Mongoose M1, ECT "dvfs_big" */
	EXYNOS8890_NR_CLUSTERS,
};

/* What the ECT and the fuses say about one CPU cluster of this chip */
struct exynos8890_cluster_table {
	const char *name;			/* "apollo" / "mngs" */
	const struct ect8890_dvfs_domain *dvfs;	/* dividers per level */
	const struct ect8890_pll *pll;		/* P/M/S per rate */
	u32 num_levels;
	u32 khz[ECT8890_MAX_LEVELS];
	u32 uv[ECT8890_MAX_LEVELS];	/* table + margin + SSA, this unit */
	bool asv_en[ECT8890_MAX_LEVELS];	/* level enabled in the ASV table */
	u32 table_ver;			/* table version used */
	u32 group;			/* group used (fuse + modifier) */
	s32 asv_max_level;		/* fastest enabled level, -1 if none */
	s32 asv_min_level;
	u32 margin_uv_max;		/* largest MARGIN entry applied */
};

/*
 * What the ECT and the fuses say about one voltage domain (ECT name
 * "dvfs_int", "dvfs_cam", ...): the clock settings of each level and the
 * voltage this unit needs for it.
 */
struct exynos8890_domain_table {
	const char *name;			/* ECT name */
	const char *fuse_name;			/* fuses used: "int", "disp" */
	const struct ect8890_dvfs_domain *dvfs;	/* clock values per level */
	u32 num_levels;
	u32 khz[ECT8890_MAX_LEVELS];
	u32 uv[ECT8890_MAX_LEVELS];	/* table + margin + SSA, this unit */
	bool asv_en[ECT8890_MAX_LEVELS];	/* level enabled in the ASV table */
	u32 table_ver;			/* table version used */
	u32 group;			/* group used (fuse + modifier) */
	s32 asv_max_level;		/* fastest enabled level, -1 if none */
	s32 asv_min_level;
	u32 margin_uv_max;		/* largest MARGIN entry applied */
};

int ect8890_parse(const u8 *blob, size_t size, struct ect8890 *ect);
void ect8890_free(struct ect8890 *ect);
void asv8890_decode_fuse(const u32 *raw, struct asv8890_fuse *fuse);
int asv8890_table_version(const struct ect8890 *ect,
			  const struct asv8890_fuse *fuse, u32 *ver);
int asv8890_domain_table(const struct ect8890 *ect,
			 const struct asv8890_fuse *fuse, u32 table_ver,
			 const char *name, struct exynos8890_domain_table *out);
/* dvfs_mif; key: what the boot loader left about the memory chips */
int asv8890_mif_table(const struct ect8890 *ect,
		      const struct asv8890_fuse *fuse, u32 table_ver, u64 key,
		      struct exynos8890_domain_table *out);
int asv8890_cluster_table(const struct ect8890 *ect,
			  const struct asv8890_fuse *fuse, u32 table_ver,
			  enum exynos8890_cluster cluster,
			  struct exynos8890_cluster_table *out);
const struct ect8890_dvfs_domain *ect8890_find_dvfs(const struct ect8890 *ect,
						    const char *name);
const struct ect8890_asv_domain *ect8890_find_asv(const struct ect8890 *ect,
						  const char *name);
const struct ect8890_pll *ect8890_find_pll(const struct ect8890 *ect,
					   const char *name);
const struct ect8890_gen_table *ect8890_find_gen(const struct ect8890 *ect,
						 const char *name);
const struct ect8890_margin_domain *
ect8890_find_margin(const struct ect8890 *ect, const char *name);
const struct ect8890_timing *ect8890_find_timing(const struct ect8890 *ect,
						 u64 key);
const struct ect8890_minlock *
ect8890_find_minlock(const struct ect8890 *ect, const char *name);

#if IS_ENABLED(CONFIG_EXYNOS8890_ECT)
/*
 * NULL until the ECT was parsed and the fuses were read; the table then
 * stays valid for the life of the kernel.
 */
const struct exynos8890_cluster_table *
exynos8890_ect_cluster(enum exynos8890_cluster cluster);
const struct exynos8890_domain_table *exynos8890_ect_domain(const char *name);
const struct asv8890_fuse *exynos8890_asv_fuse(void);
const struct ect8890 *exynos8890_ect(void);
#else
static inline const struct exynos8890_cluster_table *
exynos8890_ect_cluster(enum exynos8890_cluster cluster)
{
	return NULL;
}

static inline const struct exynos8890_domain_table *
exynos8890_ect_domain(const char *name)
{
	return NULL;
}

static inline const struct asv8890_fuse *exynos8890_asv_fuse(void)
{
	return NULL;
}

static inline const struct ect8890 *exynos8890_ect(void)
{
	return NULL;
}
#endif

#endif
