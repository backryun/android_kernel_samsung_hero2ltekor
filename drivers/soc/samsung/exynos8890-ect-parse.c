// SPDX-License-Identifier: GPL-2.0
/*
 * Exynos 8890 ECT ("PARA") parser and ASV table selection.
 *
 * The format and the selection rules are those of Samsung's Galaxy S7
 * kernel (drivers/soc/samsung/ect_parser.c and
 * pwrcal/S5E8890/S5E8890-asv.c).  Unlike that parser this one copies what
 * it reads and checks every offset and count against the size of the
 * region, because the table comes from outside the kernel.
 *
 * Nothing here touches hardware.
 */
#include <linux/errno.h>
#include <linux/kernel.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/types.h>
#include <linux/soc/samsung/exynos8890-ect.h>

struct ect_cur {
	const u8 *base;		/* start of the block, offsets count from here */
	size_t size;		/* bytes available from base */
	size_t off;
};

static int cur_u32(struct ect_cur *c, u32 *v)
{
	const u8 *p;

	if (c->off > c->size || c->size - c->off < 4)
		return -EINVAL;
	p = c->base + c->off;
	*v = p[0] | (u32)p[1] << 8 | (u32)p[2] << 16 | (u32)p[3] << 24;
	c->off += 4;
	return 0;
}

static int cur_s32(struct ect_cur *c, s32 *v)
{
	u32 u;
	int ret = cur_u32(c, &u);

	*v = (s32)u;
	return ret;
}

static int cur_u8(struct ect_cur *c, u8 *v)
{
	if (c->off >= c->size)
		return -EINVAL;
	*v = c->base[c->off++];
	return 0;
}

/* A count that is used as an array size: 0..max */
static int cur_count(struct ect_cur *c, u32 max, u32 *v)
{
	s32 n;

	if (cur_s32(c, &n) || n < 0 || (u32)n > max)
		return -EINVAL;
	*v = n;
	return 0;
}

/* u32 length (without the NUL), the bytes, padding to four */
static int cur_string(struct ect_cur *c, char *out)
{
	u32 len, adv, n;

	if (cur_u32(c, &len) || len >= ECT8890_NAME_LEN)
		return -EINVAL;
	len++;
	adv = round_up(len, 4);
	if (c->size - c->off < adv)
		return -EINVAL;
	n = strnlen((const char *)c->base + c->off, len);
	if (n >= ECT8890_NAME_LEN)
		return -EINVAL;
	memcpy(out, c->base + c->off, n);
	out[n] = '\0';
	c->off += adv;
	return 0;
}

static int cur_at(const struct ect_cur *parent, u32 offset, struct ect_cur *c)
{
	if (offset >= parent->size)
		return -EINVAL;
	c->base = parent->base + offset;
	c->size = parent->size - offset;
	c->off = 0;
	return 0;
}

/* parser version, version string, number of entries, then name + offset each */
struct ect_dir {
	u32 parser_version;
	u32 num;
	char (*name)[ECT8890_NAME_LEN];
	u32 *offset;
};

static void dir_free(struct ect_dir *d)
{
	kfree(d->name);
	kfree(d->offset);
}

static int dir_read(struct ect_cur *c, u32 max, struct ect_dir *d)
{
	u32 version, i;

	memset(d, 0, sizeof(*d));
	if (cur_u32(c, &d->parser_version) || cur_u32(c, &version) ||
	    cur_count(c, max, &d->num))
		return -EINVAL;
	if (!d->num)
		return 0;
	d->name = kcalloc(d->num, sizeof(*d->name), GFP_KERNEL);
	d->offset = kcalloc(d->num, sizeof(*d->offset), GFP_KERNEL);
	if (!d->name || !d->offset) {
		dir_free(d);
		return -ENOMEM;
	}
	for (i = 0; i < d->num; i++) {
		if (cur_string(c, d->name[i]) || cur_u32(c, &d->offset[i])) {
			dir_free(d);
			return -EINVAL;
		}
	}
	return 0;
}

static int parse_dvfs_domain(struct ect_cur *c, u32 pv,
			     struct ect8890_dvfs_domain *d)
{
	u32 i, n;

	if (cur_u32(c, &d->max_khz) || cur_u32(c, &d->min_khz))
		return -EINVAL;
	d->boot_level = -1;
	d->resume_level = -1;
	if (pv >= 2 &&
	    (cur_s32(c, &d->boot_level) || cur_s32(c, &d->resume_level)))
		return -EINVAL;
	if (cur_count(c, ECT8890_MAX_CLOCKS, &d->num_clocks) ||
	    cur_count(c, ECT8890_MAX_LEVELS, &d->num_levels))
		return -EINVAL;
	if (!d->num_clocks || !d->num_levels) {
		d->num_clocks = 0;
		d->num_levels = 0;
		return 0;
	}

	n = d->num_levels * d->num_clocks;
	d->clock = kcalloc(d->num_clocks, sizeof(*d->clock), GFP_KERNEL);
	d->level_khz = kcalloc(d->num_levels, sizeof(u32), GFP_KERNEL);
	d->level_en = kcalloc(d->num_levels, sizeof(s32), GFP_KERNEL);
	d->value = kcalloc(n, sizeof(u32), GFP_KERNEL);
	if (!d->clock || !d->level_khz || !d->level_en || !d->value)
		return -ENOMEM;

	for (i = 0; i < d->num_clocks; i++)
		if (cur_string(c, d->clock[i]))
			return -EINVAL;
	for (i = 0; i < d->num_levels; i++)
		if (cur_u32(c, &d->level_khz[i]) || cur_s32(c, &d->level_en[i]))
			return -EINVAL;
	for (i = 0; i < n; i++)
		if (cur_u32(c, &d->value[i]))
			return -EINVAL;
	return 0;
}

static int parse_dvfs(struct ect_cur *blk, struct ect8890 *ect)
{
	struct ect_cur c = *blk, dc;
	struct ect_dir dir;
	u32 i;
	int ret;

	ret = dir_read(&c, ECT8890_MAX_DOMAINS, &dir);
	if (ret)
		return ret;
	ect->dvfs = kcalloc(dir.num ?: 1, sizeof(*ect->dvfs), GFP_KERNEL);
	if (!ect->dvfs) {
		ret = -ENOMEM;
		goto out;
	}
	ect->num_dvfs = dir.num;
	for (i = 0; i < dir.num; i++) {
		strscpy(ect->dvfs[i].name, dir.name[i], ECT8890_NAME_LEN);
		ret = cur_at(blk, dir.offset[i], &dc);
		if (!ret)
			ret = parse_dvfs_domain(&dc, dir.parser_version,
						&ect->dvfs[i]);
		if (ret)
			break;
	}
out:
	dir_free(&dir);
	return ret;
}

static int parse_asv_domain(struct ect_cur *c, u32 pv,
			    struct ect8890_asv_domain *d)
{
	u32 i, t, n;

	if (cur_count(c, ECT8890_MAX_GROUPS, &d->num_groups) ||
	    cur_count(c, ECT8890_MAX_LEVELS, &d->num_levels) ||
	    cur_count(c, ECT8890_MAX_TABLES, &d->num_tables))
		return -EINVAL;
	if (!d->num_groups || !d->num_levels || !d->num_tables) {
		d->num_groups = 0;
		d->num_levels = 0;
		d->num_tables = 0;
		return 0;
	}

	n = d->num_groups * d->num_levels;
	d->level_mhz = kcalloc(d->num_levels, sizeof(u32), GFP_KERNEL);
	d->table = kcalloc(d->num_tables, sizeof(*d->table), GFP_KERNEL);
	if (!d->level_mhz || !d->table)
		return -ENOMEM;
	for (i = 0; i < d->num_levels; i++)
		if (cur_u32(c, &d->level_mhz[i]))
			return -EINVAL;

	for (t = 0; t < d->num_tables; t++) {
		struct ect8890_asv_table *tb = &d->table[t];

		if (cur_s32(c, &tb->version))
			return -EINVAL;
		tb->boot_level = -1;
		tb->resume_level = -1;
		if (pv >= 2) {
			if (cur_s32(c, &tb->boot_level) ||
			    cur_s32(c, &tb->resume_level))
				return -EINVAL;
			tb->level_en = kcalloc(d->num_levels, sizeof(s32),
					       GFP_KERNEL);
			if (!tb->level_en)
				return -ENOMEM;
			for (i = 0; i < d->num_levels; i++)
				if (cur_s32(c, &tb->level_en[i]))
					return -EINVAL;
		}
		tb->uv = kcalloc(n, sizeof(u32), GFP_KERNEL);
		if (!tb->uv)
			return -ENOMEM;
		for (i = 0; i < n; i++) {
			if (pv >= 3) {
				u8 step;

				if (cur_u8(c, &step))
					return -EINVAL;
				tb->uv[i] = step * ECT8890_PMIC_STEP_UV;
			} else if (cur_u32(c, &tb->uv[i])) {
				return -EINVAL;
			}
		}
	}
	return 0;
}

static int parse_asv(struct ect_cur *blk, struct ect8890 *ect)
{
	struct ect_cur c = *blk, dc;
	struct ect_dir dir;
	u32 i;
	int ret;

	ret = dir_read(&c, ECT8890_MAX_DOMAINS, &dir);
	if (ret)
		return ret;
	ect->asv = kcalloc(dir.num ?: 1, sizeof(*ect->asv), GFP_KERNEL);
	if (!ect->asv) {
		ret = -ENOMEM;
		goto out;
	}
	ect->num_asv = dir.num;
	for (i = 0; i < dir.num; i++) {
		strscpy(ect->asv[i].name, dir.name[i], ECT8890_NAME_LEN);
		ret = cur_at(blk, dir.offset[i], &dc);
		if (!ret)
			ret = parse_asv_domain(&dc, dir.parser_version,
					       &ect->asv[i]);
		if (ret)
			break;
	}
out:
	dir_free(&dir);
	return ret;
}

static int parse_pll(struct ect_cur *blk, struct ect8890 *ect)
{
	struct ect_cur c = *blk, pc;
	struct ect_dir dir;
	u32 i, j;
	int ret;

	ret = dir_read(&c, ECT8890_MAX_PLLS, &dir);
	if (ret)
		return ret;
	ect->pll = kcalloc(dir.num ?: 1, sizeof(*ect->pll), GFP_KERNEL);
	if (!ect->pll) {
		ret = -ENOMEM;
		goto out;
	}
	ect->num_pll = dir.num;
	for (i = 0; i < dir.num; i++) {
		struct ect8890_pll *p = &ect->pll[i];

		strscpy(p->name, dir.name[i], ECT8890_NAME_LEN);
		ret = -EINVAL;
		if (cur_at(blk, dir.offset[i], &pc) ||
		    cur_u32(&pc, &p->type) ||
		    cur_count(&pc, ECT8890_MAX_PLL_RATES, &p->num_rates))
			goto out;
		p->rate = kcalloc(p->num_rates ?: 1, sizeof(*p->rate),
				  GFP_KERNEL);
		if (!p->rate) {
			ret = -ENOMEM;
			goto out;
		}
		for (j = 0; j < p->num_rates; j++) {
			struct ect8890_pll_rate *r = &p->rate[j];

			if (cur_u32(&pc, &r->hz) || cur_u32(&pc, &r->p) ||
			    cur_u32(&pc, &r->m) || cur_u32(&pc, &r->s) ||
			    cur_u32(&pc, &r->k))
				goto out;
		}
	}
	ret = 0;
out:
	dir_free(&dir);
	return ret;
}

static int parse_gen(struct ect_cur *blk, struct ect8890 *ect)
{
	struct ect_cur c = *blk, gc;
	struct ect_dir dir;
	u32 i, j, n;
	int ret;

	ret = dir_read(&c, ECT8890_MAX_GEN, &dir);
	if (ret)
		return ret;
	ect->gen = kcalloc(dir.num ?: 1, sizeof(*ect->gen), GFP_KERNEL);
	if (!ect->gen) {
		ret = -ENOMEM;
		goto out;
	}
	ect->num_gen = dir.num;
	for (i = 0; i < dir.num; i++) {
		struct ect8890_gen_table *g = &ect->gen[i];

		strscpy(g->name, dir.name[i], ECT8890_NAME_LEN);
		ret = -EINVAL;
		if (cur_at(blk, dir.offset[i], &gc) ||
		    cur_count(&gc, ECT8890_MAX_GEN_CELLS, &g->num_cols) ||
		    cur_count(&gc, ECT8890_MAX_GEN_CELLS, &g->num_rows))
			goto out;
		n = g->num_cols * g->num_rows;
		if (n > ECT8890_MAX_GEN_CELLS)
			goto out;
		g->cell = kcalloc(n ?: 1, sizeof(u32), GFP_KERNEL);
		if (!g->cell) {
			ret = -ENOMEM;
			goto out;
		}
		for (j = 0; j < n; j++)
			if (cur_u32(&gc, &g->cell[j]))
				goto out;
	}
	ret = 0;
out:
	dir_free(&dir);
	return ret;
}

static int parse_margin(struct ect_cur *blk, struct ect8890 *ect)
{
	struct ect_cur c = *blk, mc;
	struct ect_dir dir;
	u32 i, j, n;
	int ret;

	ret = dir_read(&c, ECT8890_MAX_DOMAINS, &dir);
	if (ret)
		return ret;
	ect->margin = kcalloc(dir.num ?: 1, sizeof(*ect->margin), GFP_KERNEL);
	if (!ect->margin) {
		ret = -ENOMEM;
		goto out;
	}
	ect->num_margin = dir.num;
	for (i = 0; i < dir.num; i++) {
		struct ect8890_margin_domain *m = &ect->margin[i];

		strscpy(m->name, dir.name[i], ECT8890_NAME_LEN);
		ret = -EINVAL;
		if (cur_at(blk, dir.offset[i], &mc) ||
		    cur_count(&mc, ECT8890_MAX_GROUPS, &m->num_groups) ||
		    cur_count(&mc, ECT8890_MAX_LEVELS, &m->num_levels))
			goto out;
		n = m->num_groups * m->num_levels;
		m->uv = kcalloc(n ?: 1, sizeof(u32), GFP_KERNEL);
		if (!m->uv) {
			ret = -ENOMEM;
			goto out;
		}
		for (j = 0; j < n; j++) {
			if (dir.parser_version >= 2) {
				u8 step;

				if (cur_u8(&mc, &step))
					goto out;
				m->uv[j] = step * ECT8890_PMIC_STEP_UV;
			} else if (cur_u32(&mc, &m->uv[j])) {
				goto out;
			}
		}
	}
	ret = 0;
out:
	dir_free(&dir);
	return ret;
}

static int parse_timing(struct ect_cur *blk, struct ect8890 *ect)
{
	struct ect_cur c = *blk, tc;
	u32 pv, version, i, j, n, lo, hi, offset;

	if (cur_u32(&c, &pv) || cur_u32(&c, &version) ||
	    cur_count(&c, ECT8890_MAX_TIMING, &n))
		return -EINVAL;
	ect->timing = kcalloc(n ?: 1, sizeof(*ect->timing), GFP_KERNEL);
	if (!ect->timing)
		return -ENOMEM;
	ect->num_timing = n;
	for (i = 0; i < n; i++) {
		struct ect8890_timing *t = &ect->timing[i];

		hi = 0;
		if (cur_u32(&c, &lo) || (pv >= 3 && cur_u32(&c, &hi)) ||
		    cur_u32(&c, &offset) || cur_at(blk, offset, &tc) ||
		    cur_count(&tc, ECT8890_MAX_TIMING_PARAMS, &t->num_params) ||
		    cur_count(&tc, ECT8890_MAX_LEVELS, &t->num_levels))
			return -EINVAL;
		t->key = (u64)hi << 32 | lo;
		t->value = kcalloc(t->num_params * t->num_levels ?: 1,
				   sizeof(u32), GFP_KERNEL);
		if (!t->value)
			return -ENOMEM;
		for (j = 0; j < t->num_params * t->num_levels; j++)
			if (cur_u32(&tc, &t->value[j]))
				return -EINVAL;
	}
	return 0;
}

static int parse_minlock(struct ect_cur *blk, struct ect8890 *ect)
{
	struct ect_cur c = *blk, dc;
	struct ect_dir dir;
	u32 i, j;
	int ret;

	ret = dir_read(&c, ECT8890_MAX_MINLOCK, &dir);
	if (ret)
		return ret;
	ect->minlock = kcalloc(dir.num ?: 1, sizeof(*ect->minlock),
			       GFP_KERNEL);
	if (!ect->minlock) {
		ret = -ENOMEM;
		goto out;
	}
	ect->num_minlock = dir.num;
	for (i = 0; i < dir.num; i++) {
		struct ect8890_minlock *d = &ect->minlock[i];

		strscpy(d->name, dir.name[i], ECT8890_NAME_LEN);
		ret = -EINVAL;
		if (cur_at(blk, dir.offset[i], &dc) ||
		    cur_count(&dc, ECT8890_MAX_LEVELS, &d->num_levels))
			goto out;
		d->level = kcalloc(d->num_levels ?: 1, sizeof(*d->level),
				   GFP_KERNEL);
		if (!d->level) {
			ret = -ENOMEM;
			goto out;
		}
		for (j = 0; j < d->num_levels; j++)
			if (cur_u32(&dc, &d->level[j].main_khz) ||
			    cur_u32(&dc, &d->level[j].sub_khz))
				goto out;
	}
	ret = 0;
out:
	dir_free(&dir);
	return ret;
}

void ect8890_free(struct ect8890 *ect)
{
	u32 i, t;

	for (i = 0; ect->dvfs && i < ect->num_dvfs; i++) {
		kfree(ect->dvfs[i].clock);
		kfree(ect->dvfs[i].level_khz);
		kfree(ect->dvfs[i].level_en);
		kfree(ect->dvfs[i].value);
	}
	for (i = 0; ect->asv && i < ect->num_asv; i++) {
		struct ect8890_asv_domain *d = &ect->asv[i];

		for (t = 0; d->table && t < d->num_tables; t++) {
			kfree(d->table[t].level_en);
			kfree(d->table[t].uv);
		}
		kfree(d->table);
		kfree(d->level_mhz);
	}
	for (i = 0; ect->pll && i < ect->num_pll; i++)
		kfree(ect->pll[i].rate);
	for (i = 0; ect->gen && i < ect->num_gen; i++)
		kfree(ect->gen[i].cell);
	for (i = 0; ect->margin && i < ect->num_margin; i++)
		kfree(ect->margin[i].uv);
	for (i = 0; ect->timing && i < ect->num_timing; i++)
		kfree(ect->timing[i].value);
	for (i = 0; ect->minlock && i < ect->num_minlock; i++)
		kfree(ect->minlock[i].level);
	kfree(ect->dvfs);
	kfree(ect->asv);
	kfree(ect->pll);
	kfree(ect->gen);
	kfree(ect->margin);
	kfree(ect->timing);
	kfree(ect->minlock);
	memset(ect, 0, sizeof(*ect));
}

/*
 * Header: "PARA", four version characters, total size, number of blocks;
 * then per block a name and its offset from the start of the table.
 * -ENODEV if the signature is missing, -EINVAL if anything points outside
 * the table.
 */
int ect8890_parse(const u8 *blob, size_t size, struct ect8890 *ect)
{
	struct ect_cur top = { .base = blob, .size = size }, c, blk;
	char name[ECT8890_NAME_LEN];
	u32 sign, version, offset, i;
	int ret;

	memset(ect, 0, sizeof(*ect));
	c = top;
	if (cur_u32(&c, &sign) || sign != 0x41524150)	/* "PARA" */
		return -ENODEV;
	if (cur_u32(&c, &version) || cur_u32(&c, &ect->total_size) ||
	    cur_count(&c, 64, &ect->num_blocks))
		return -EINVAL;
	if (ect->total_size < c.off || ect->total_size > size)
		return -EINVAL;
	memcpy(ect->version, blob + 4, 4);
	for (i = 0; i < 4; i++)
		if (ect->version[i] < 0x20 || ect->version[i] > 0x7e)
			ect->version[i] = '?';
	top.size = ect->total_size;
	c.size = ect->total_size;

	for (i = 0; i < ect->num_blocks; i++) {
		ret = -EINVAL;
		if (cur_string(&c, name) || cur_u32(&c, &offset) ||
		    cur_at(&top, offset, &blk))
			goto err;
		ret = 0;
		if (!strcmp(name, "DVFS") && !ect->dvfs)
			ret = parse_dvfs(&blk, ect);
		else if (!strcmp(name, "ASV") && !ect->asv)
			ret = parse_asv(&blk, ect);
		else if (!strcmp(name, "PLL") && !ect->pll)
			ret = parse_pll(&blk, ect);
		else if (!strcmp(name, "GEN") && !ect->gen)
			ret = parse_gen(&blk, ect);
		else if (!strcmp(name, "MARGIN") && !ect->margin)
			ret = parse_margin(&blk, ect);
		else if (!strcmp(name, "TIMING") && !ect->timing)
			ret = parse_timing(&blk, ect);
		else if (!strcmp(name, "MINLOCK") && !ect->minlock)
			ret = parse_minlock(&blk, ect);
		if (ret)
			goto err;
	}
	return 0;
err:
	ect8890_free(ect);
	return ret;
}

#define ECT_FIND(what, type, list, count)				\
const struct type *ect8890_find_##what(const struct ect8890 *ect,	\
				       const char *name)		\
{									\
	u32 i;								\
									\
	for (i = 0; i < ect->count; i++)				\
		if (!strcmp(ect->list[i].name, name))			\
			return &ect->list[i];				\
	return NULL;							\
}

ECT_FIND(dvfs, ect8890_dvfs_domain, dvfs, num_dvfs)
ECT_FIND(asv, ect8890_asv_domain, asv, num_asv)
ECT_FIND(pll, ect8890_pll, pll, num_pll)
ECT_FIND(gen, ect8890_gen_table, gen, num_gen)
ECT_FIND(margin, ect8890_margin_domain, margin, num_margin)
ECT_FIND(minlock, ect8890_minlock, minlock, num_minlock)

const struct ect8890_timing *ect8890_find_timing(const struct ect8890 *ect,
						 u64 key)
{
	u32 i;

	for (i = 0; i < ect->num_timing; i++)
		if (ect->timing[i].key == key)
			return &ect->timing[i];
	return NULL;
}

static void decode_domain(u32 half, struct asv8890_domain_fuse *d)
{
	d->group = half & 0xf;
	d->modified = (half >> 4) & 0xf;
	if (d->modified & 0x8)
		d->modified -= 16;
	d->ssa10 = (half >> 8) & 0x3;
	d->ssa11 = (half >> 10) & 0x3;
	d->ssa0 = (half >> 12) & 0xf;
}

/* struct asv_tbl_info of S5E8890-asv.c, five little-endian words */
void asv8890_decode_fuse(const u32 *raw, struct asv8890_fuse *f)
{
	memset(f, 0, sizeof(*f));
	memcpy(f->raw, raw, sizeof(f->raw));
	decode_domain(raw[0] & 0xffff, &f->mngs);
	decode_domain(raw[0] >> 16, &f->apollo);
	decode_domain(raw[1] & 0xffff, &f->g3d);
	decode_domain(raw[1] >> 16, &f->mif);
	decode_domain(raw[2] & 0xffff, &f->intr);
	decode_domain(raw[2] >> 16, &f->disp);
	f->table_ver = raw[3] & 0x7f;
	f->fused = (raw[3] >> 7) & 1;
	decode_domain(raw[3] >> 16, &f->cp);
	f->mngs_vthr = raw[4] & 3;
	f->mngs_delta = (raw[4] >> 2) & 3;
	f->apollo_vthr = (raw[4] >> 4) & 3;
	f->apollo_delta = (raw[4] >> 6) & 3;
	f->g3dm_vthr1 = (raw[4] >> 8) & 3;
	f->g3dm_vthr2 = (raw[4] >> 10) & 3;
	f->int_vthr = (raw[4] >> 12) & 3;
	f->int_delta = (raw[4] >> 14) & 3;
	f->mif_vthr = (raw[4] >> 16) & 3;
	f->mif_delta = (raw[4] >> 18) & 3;
	f->g3d_mcs0 = (raw[4] >> 20) & 0xf;
	f->g3d_mcs1 = (raw[4] >> 24) & 0xf;
}

static const struct ect8890_asv_table *
asv_find_table(const struct ect8890_asv_domain *d, u32 ver, u32 *max_ver)
{
	const struct ect8890_asv_table *found = NULL;
	u32 t;

	*max_ver = 0;
	for (t = 0; t < d->num_tables; t++) {
		if (d->table[t].version >= 0 &&
		    (u32)d->table[t].version > *max_ver)
			*max_ver = d->table[t].version;
		if (d->table[t].version >= 0 &&
		    (u32)d->table[t].version == ver && !found)
			found = &d->table[t];
	}
	return found;
}

/*
 * Table version as S5E8890-asv.c settles it: 3 for a chip without fused
 * groups; a version no domain table carries is replaced by the highest
 * one (asv_set_freq_limit(), two passes over the domains in this order,
 * then asv_voltage_init_table()).
 */
int asv8890_table_version(const struct ect8890 *ect,
			  const struct asv8890_fuse *fuse, u32 *ver)
{
	static const char * const order[] = {
		"dvfs_big", "dvfs_little", "dvfs_g3d", "dvfs_mif",
		"dvfs_int", "dvfs_disp", "dvfs_cam",
	};
	u32 v = fuse->fused ? fuse->table_ver : 3, max_ver;
	unsigned int pass, i;

	if (!ect->num_asv)
		return -ENODEV;
	for (pass = 0; pass < 2; pass++) {
		for (i = 0; i < ARRAY_SIZE(order); i++) {
			const struct ect8890_asv_domain *d;

			d = ect8890_find_asv(ect, order[i]);
			if (d && !asv_find_table(d, v, &max_ver))
				v = max_ver;
		}
	}
	*ver = v;
	return 0;
}

/*
 * Which fuses and which SSA parameter table belong to an ECT voltage domain:
 * get_asv_group() and get_asv_voltage() of S5E8890-asv.c.  The camera
 * domain uses the display's group and SSA fuses there, and so does this.
 * dvs_g3dm is the rail of the GPU's memories for each GPU level.
 * dvfs_mif also depends on the memory chips: see asv8890_mif_table().
 */
static const struct {
	const char *name;
	size_t fuse;		/* offset in struct asv8890_fuse */
	const char *fuse_name;
	const char *ssa;
} asv8890_domains[] = {
	{ "dvfs_big", offsetof(struct asv8890_fuse, mngs), "mngs", "SSA_BIG" },
	{ "dvfs_little", offsetof(struct asv8890_fuse, apollo), "apollo",
	  "SSA_LITTLE" },
	{ "dvfs_g3d", offsetof(struct asv8890_fuse, g3d), "g3d", "SSA_G3D" },
	{ "dvs_g3dm", offsetof(struct asv8890_fuse, g3d), "g3d", "SSA_G3D" },
	{ "dvfs_mif", offsetof(struct asv8890_fuse, mif), "mif", "SSA_MIF" },
	{ "dvfs_int", offsetof(struct asv8890_fuse, intr), "int", "SSA_INT" },
	{ "dvfs_cam", offsetof(struct asv8890_fuse, disp), "disp", "SSA_CAM" },
	{ "dvfs_disp", offsetof(struct asv8890_fuse, disp), "disp",
	  "SSA_DISP" },
};

/* MAX_VOLT_OF_MIF of S5E8890-asv.c */
#define ASV8890_MIF_MAX_UV	1000000U

/*
 * Frequency -> voltage of one voltage domain for this chip:
 * get_asv_voltage() + asv_voltage_init_table() + asv_ssa_init() of
 * S5E8890-asv.c, with the levels of the DVFS block.  chips: what the memory
 * chips need on top, or NULL.
 */
static int domain_table(const struct ect8890 *ect,
			const struct asv8890_fuse *fuse, u32 table_ver,
			const char *name, const struct ect8890_timing *chips,
			struct exynos8890_domain_table *out)
{
	const struct asv8890_domain_fuse *df = NULL;
	const struct ect8890_asv_domain *asv;
	const struct ect8890_margin_domain *margin;
	const struct ect8890_gen_table *ssa = NULL;
	const struct ect8890_asv_table *tb;
	u32 subgrp = 256, ssa0_base = 0, ssa0_off = 0, ssa1[8] = { 0 };
	u32 lv, max_ver, i, prev = U32_MAX;
	int group;

	memset(out, 0, sizeof(*out));
	for (i = 0; i < ARRAY_SIZE(asv8890_domains); i++) {
		if (strcmp(asv8890_domains[i].name, name))
			continue;
		out->name = asv8890_domains[i].name;
		out->fuse_name = asv8890_domains[i].fuse_name;
		df = (const void *)fuse + asv8890_domains[i].fuse;
		ssa = ect8890_find_gen(ect, asv8890_domains[i].ssa);
		break;
	}
	if (!df)
		return -EOPNOTSUPP;

	asv = ect8890_find_asv(ect, name);
	margin = ect8890_find_margin(ect, name);
	out->dvfs = ect8890_find_dvfs(ect, name);
	if (!out->dvfs || !asv)
		return -ENODEV;
	if (!asv->num_levels || asv->num_levels != out->dvfs->num_levels ||
	    asv->num_levels > ECT8890_MAX_LEVELS)
		return -EINVAL;

	tb = asv_find_table(asv, table_ver, &max_ver);
	if (!tb)
		return -ENOENT;

	group = df->group + df->modified;
	if (group < 0 || (u32)group >= asv->num_groups)
		return -ERANGE;
	if (margin && (margin->num_levels != asv->num_levels ||
		       (u32)group >= margin->num_groups))
		return -EINVAL;

	if (chips && chips->num_params * chips->num_levels < asv->num_levels)
		return -EINVAL;

	if (ssa) {
		u32 row = table_ver;

		if (ssa->num_cols < 12 || !ssa->num_rows)
			return -EINVAL;
		if (row >= ssa->num_rows)
			row = ssa->num_rows - 1;
		subgrp = ssa->cell[row * ssa->num_cols + 1];
		ssa0_base = ssa->cell[row * ssa->num_cols + 2];
		ssa0_off = ssa->cell[row * ssa->num_cols + 3];
		for (i = 0; i < 8; i++)
			ssa1[i] = ssa->cell[row * ssa->num_cols + 4 + i];
	}
	/* The GPU's memories have a floor from their own fuses instead of SSA0 */
	if (!strcmp(name, "dvs_g3dm")) {
		ssa0_base = 750000 +
			    50000 * max(fuse->g3dm_vthr1, fuse->g3dm_vthr2);
		ssa0_off = 0;
	}

	out->num_levels = asv->num_levels;
	out->table_ver = table_ver;
	out->group = group;
	out->asv_max_level = -1;
	out->asv_min_level = asv->num_levels - 1;
	for (lv = 0; lv < asv->num_levels; lv++) {
		u32 uv = tb->uv[lv * asv->num_groups + group];

		if (out->dvfs->level_khz[lv] != asv->level_mhz[lv] * 1000)
			return -EINVAL;
		if (margin) {
			u32 m = margin->uv[lv * margin->num_groups + group];

			uv += m;
			if (m > out->margin_uv_max)
				out->margin_uv_max = m;
		}
		/* A slower level never gets more than the one above it */
		if (chips) {
			uv = min(uv + chips->value[lv], ASV8890_MIF_MAX_UV);
			uv = min(uv, prev);
			prev = uv;
		}
		uv += lv < subgrp ? ssa1[df->ssa10 & 3] : ssa1[(df->ssa11 & 3) + 4];
		if (ssa0_base && uv < ssa0_base + df->ssa0 * ssa0_off)
			uv = ssa0_base + df->ssa0 * ssa0_off;

		out->khz[lv] = out->dvfs->level_khz[lv];
		out->uv[lv] = uv;
		out->asv_en[lv] = tb->level_en ? tb->level_en[lv] != 0 : true;
	}
	/* get_max_min_freq_lv(): the first run of enabled levels */
	for (lv = 0; lv < asv->num_levels; lv++) {
		if (out->asv_max_level == -1 && out->asv_en[lv])
			out->asv_max_level = lv;
		if (out->asv_max_level != -1 && !out->asv_en[lv]) {
			out->asv_min_level = lv - 1;
			break;
		}
	}
	return 0;
}

/* Every domain but dvfs_mif, whose voltages depend on the memory chips */
int asv8890_domain_table(const struct ect8890 *ect,
			 const struct asv8890_fuse *fuse, u32 table_ver,
			 const char *name, struct exynos8890_domain_table *out)
{
	if (!strcmp(name, "dvfs_mif"))
		return -EOPNOTSUPP;
	return domain_table(ect, fuse, table_ver, name, NULL, out);
}

int asv8890_mif_table(const struct ect8890 *ect,
		      const struct asv8890_fuse *fuse, u32 table_ver, u64 key,
		      struct exynos8890_domain_table *out)
{
	return domain_table(ect, fuse, table_ver, "dvfs_mif",
			    ect8890_find_timing(ect, (key & ~0xffULL) | 0x3),
			    out);
}

/* The same for a CPU cluster, with the PLL settings of its clock */
int asv8890_cluster_table(const struct ect8890 *ect,
			  const struct asv8890_fuse *fuse, u32 table_ver,
			  enum exynos8890_cluster cluster,
			  struct exynos8890_cluster_table *out)
{
	const bool big = cluster == EXYNOS8890_MNGS;
	struct exynos8890_domain_table *t;
	int ret;

	memset(out, 0, sizeof(*out));
	out->name = big ? "mngs" : "apollo";
	out->dvfs = ect8890_find_dvfs(ect, big ? "dvfs_big" : "dvfs_little");
	out->pll = ect8890_find_pll(ect, big ? "MNGS_PLL" : "APOLLO_PLL");
	if (!out->dvfs || !out->pll)
		return -ENODEV;

	t = kzalloc(sizeof(*t), GFP_KERNEL);
	if (!t)
		return -ENOMEM;
	ret = asv8890_domain_table(ect, fuse, table_ver,
				   big ? "dvfs_big" : "dvfs_little", t);
	if (!ret) {
		out->num_levels = t->num_levels;
		memcpy(out->khz, t->khz, sizeof(out->khz));
		memcpy(out->uv, t->uv, sizeof(out->uv));
		memcpy(out->asv_en, t->asv_en, sizeof(out->asv_en));
		out->table_ver = t->table_ver;
		out->group = t->group;
		out->asv_max_level = t->asv_max_level;
		out->asv_min_level = t->asv_min_level;
		out->margin_uv_max = t->margin_uv_max;
	}
	kfree(t);
	return ret;
}
