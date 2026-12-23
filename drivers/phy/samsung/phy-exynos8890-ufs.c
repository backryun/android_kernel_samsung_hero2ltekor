// SPDX-License-Identifier: GPL-2.0-only
/*
 * UFS PHY driver data for the Samsung Exynos 8890 (embedded UFS, FSYS0)
 *
 * Samsung's 3.18 kernel for the 8890 (drivers/scsi/ufs/ufs-exynos.c) does not
 * use its built-in tables: exynos_ufs_populate_dt_phy_cfg() replaces them with
 * the tables of the device tree ("phy-init", "calib-of-hs-rate-b", ...).  The
 * PMA entries below are those of the SM-G935K (hero2ltekor) stock device tree;
 * the PCS/UniPro entries of the same tables are written by the host driver
 * (exynos8890_* hooks in drivers/ufs/host/ufs-exynos.c).
 *
 * The stock tables carry a power mode mask per entry.  This driver writes
 * every entry of a table regardless of the mode, so only the entries for the
 * mode the phone runs (HS gear 3, one lane, the board has one lane) are
 * listed.  The entries left out are:
 *   pre power mode change, HS-G1/G2:	TRSV 0x35 = 0x40
 *   after power mode change, PWM:	COMN 0x15 = 0x00
 */
#include "phy-samsung-ufs.h"

/* PMU: UFS_PHY_CONTROL (stock: ufs-phy-sys, 0x105c0724), bit 0 = not isolated */
#define EXYNOS8890_EMBEDDED_COMBO_PHY_CTRL		0x724
#define EXYNOS8890_EMBEDDED_COMBO_PHY_CTRL_MASK		0x1
#define EXYNOS8890_EMBEDDED_COMBO_PHY_CTRL_EN		BIT(0)

/* stock: ufs-wait-cdr-lock = <0x6e> */
#define EXYNOS8890_EMBEDDED_COMBO_PHY_CDR_LOCK_STATUS	0x6e

/* stock "phy-init", PHY_PMA_COMN/PHY_PMA_TRSV entries */
static const struct samsung_ufs_phy_cfg exynos8890_pre_init_cfg[] = {
	PHY_COMN_REG_CFG(0x00f, 0xfa, PWR_MODE_ANY),
	PHY_COMN_REG_CFG(0x010, 0x82, PWR_MODE_ANY),
	PHY_COMN_REG_CFG(0x011, 0x1e, PWR_MODE_ANY),
	PHY_COMN_REG_CFG(0x012, 0x80, PWR_MODE_ANY),
	PHY_COMN_REG_CFG(0x017, 0x94, PWR_MODE_ANY),
	PHY_TRSV_REG_CFG(0x034, 0x31, PWR_MODE_ANY),
	PHY_TRSV_REG_CFG(0x035, 0x40, PWR_MODE_ANY),
	PHY_TRSV_REG_CFG(0x038, 0x3f, PWR_MODE_ANY),
	PHY_TRSV_REG_CFG(0x049, 0x00, PWR_MODE_ANY),
	PHY_TRSV_REG_CFG(0x04a, 0x10, PWR_MODE_ANY),
	PHY_TRSV_REG_CFG(0x04c, 0x5b, PWR_MODE_ANY),
	PHY_TRSV_REG_CFG(0x05c, 0x14, PWR_MODE_ANY),
	END_UFS_PHY_CFG
};

/* stock "calib-of-hs-rate-a" = "calib-of-hs-rate-b", HS-G3 one lane entries */
static const struct samsung_ufs_phy_cfg exynos8890_pre_pwr_hs_cfg[] = {
	PHY_TRSV_REG_CFG(0x034, 0x32, PWR_MODE_HS_G3_ANY),
	PHY_TRSV_REG_CFG(0x035, 0x42, PWR_MODE_HS_G3_ANY),
	PHY_TRSV_REG_CFG(0x037, 0x43, PWR_MODE_HS_G3_ANY),
	END_UFS_PHY_CFG
};

/*
 * stock "post-calib-of-hs-rate-a" = "post-calib-of-hs-rate-b" (HS-G2/G3 one
 * lane).  Samsung then waits for PLL lock (COMN 0x1e bit 5) and CDR lock
 * (TRSV 0x6e bit 4), which samsung_ufs_phy_wait_for_lock_acq() does here.
 */
static const struct samsung_ufs_phy_cfg exynos8890_post_pwr_hs_cfg[] = {
	PHY_TRSV_REG_CFG(0x049, 0x02, PWR_MODE_HS_G3_ANY),
	PHY_TRSV_REG_CFG(0x04a, 0x37, PWR_MODE_HS_G3_ANY),
	END_UFS_PHY_CFG
};

static const struct samsung_ufs_phy_cfg *exynos8890_ufs_phy_cfgs[CFG_TAG_MAX] = {
	[CFG_PRE_INIT]		= exynos8890_pre_init_cfg,
	[CFG_PRE_PWR_HS]	= exynos8890_pre_pwr_hs_cfg,
	[CFG_POST_PWR_HS]	= exynos8890_post_pwr_hs_cfg,
};

/* the PLL reference is the 26 MHz oscillator, there is no gate for it */
static const char * const exynos8890_ufs_phy_clks[] = {
	"tx0_symbol_clk", "rx0_symbol_clk",
};

const struct samsung_ufs_phy_drvdata exynos8890_ufs_phy = {
	.cfgs = exynos8890_ufs_phy_cfgs,
	.isol = {
		.offset = EXYNOS8890_EMBEDDED_COMBO_PHY_CTRL,
		.mask = EXYNOS8890_EMBEDDED_COMBO_PHY_CTRL_MASK,
		.en = EXYNOS8890_EMBEDDED_COMBO_PHY_CTRL_EN,
	},
	.clk_list = exynos8890_ufs_phy_clks,
	.num_clks = ARRAY_SIZE(exynos8890_ufs_phy_clks),
	.cdr_lock_status_offset = EXYNOS8890_EMBEDDED_COMBO_PHY_CDR_LOCK_STATUS,
	.wait_for_cdr = samsung_ufs_phy_wait_for_lock_acq,
};
