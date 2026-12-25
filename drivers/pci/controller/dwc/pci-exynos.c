// SPDX-License-Identifier: GPL-2.0
/*
 * PCIe host controller driver for Samsung Exynos SoCs
 *
 * Copyright (C) 2013-2020 Samsung Electronics Co., Ltd.
 *		https://www.samsung.com
 *
 * Author: Jingoo Han <jg1.han@samsung.com>
 *	   Jaehoon Chung <jh80.chung@samsung.com>
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/interrupt.h>
#include <linux/iopoll.h>
#include <linux/kernel.h>
#include <linux/init.h>
#include <linux/pci.h>
#include <linux/mfd/syscon.h>
#include <linux/platform_device.h>
#include <linux/phy/phy.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/of.h>

#include "pcie-designware.h"

#define to_exynos_pcie(x)	dev_get_drvdata((x)->dev)

/* PCIe ELBI registers */
#define PCIE_IRQ_PULSE			0x000
#define IRQ_INTA_ASSERT			BIT(0)
#define IRQ_INTB_ASSERT			BIT(2)
#define IRQ_INTC_ASSERT			BIT(4)
#define IRQ_INTD_ASSERT			BIT(6)
#define PCIE_IRQ_LEVEL			0x004
#define PCIE_IRQ_SPECIAL		0x008
#define PCIE_IRQ_EN_PULSE		0x00c
#define PCIE_IRQ_EN_LEVEL		0x010
#define PCIE_IRQ_EN_SPECIAL		0x014
#define PCIE_SW_WAKE			0x018
#define PCIE_BUS_EN			BIT(1)
#define PCIE_CORE_RESET			0x01c
#define PCIE_CORE_RESET_ENABLE		BIT(0)
#define PCIE_STICKY_RESET		0x020
#define PCIE_NONSTICKY_RESET		0x024
#define PCIE_APP_INIT_RESET		0x028
#define PCIE_APP_LTSSM_ENABLE		0x02c
#define PCIE_ELBI_RDLH_LINKUP		0x074
#define PCIE_ELBI_XMLH_LINKUP		BIT(4)
#define PCIE_ELBI_LTSSM_ENABLE		0x1
#define PCIE_ELBI_SLV_AWMISC		0x11c
#define PCIE_ELBI_SLV_ARMISC		0x120
#define PCIE_ELBI_SLV_DBI_ENABLE	BIT(21)

/*
 * Exynos8890. The registers above up to PCIE_ELBI_RDLH_LINKUP are the same,
 * except that there is no PCIE_CORE_RESET, PCIE_STICKY_RESET,
 * PCIE_NONSTICKY_RESET or PCIE_APP_INIT_RESET, and the DBI needs no sideband
 * switch. Offsets and values are those of Samsung's kernel for the Galaxy S7
 * (drivers/pci/host/pci-exynos.c, pci-exynos8890_cal.c); it has no names for
 * the reset, PCS and sysreg registers, the ones here describe what its
 * comments say.
 */
#define EXYNOS8890_PCIE_L1_BUG_FIX_ENABLE	0x038
#define EXYNOS8890_PCIE_LTSSM_STATE		GENMASK(4, 0)
#define EXYNOS8890_PCIE_LTSSM_RCVRY_LOCK	0x0d
#define EXYNOS8890_PCIE_LTSSM_L1_IDLE		0x14
#define EXYNOS8890_PCIE_APP_REQ_EXIT_L1_MODE	0x0f4
#define EXYNOS8890_PCIE_EXIT_L1_HW_MODE		BIT(0)
#define EXYNOS8890_PCIE_L1_REQ_NAK_MASTER	BIT(4)
#define EXYNOS8890_PCIE_LINKDOWN_RST_CTRL_SEL	0x1b8
#define EXYNOS8890_PCIE_LINKDOWN_RST_MANUAL	BIT(1)
#define EXYNOS8890_PCIE_SOFT_CORE_RESET		0x1d0
#define EXYNOS8890_PCIE_PCS_GLOBAL_RESET	0x288
#define EXYNOS8890_PCIE_PHY_COMMON_RESET	0x28c
#define EXYNOS8890_PCIE_MAC_COMMON_RESET	0x290
#define EXYNOS8890_PCIE_QCH_SEL			0x2c8
#define EXYNOS8890_PCIE_QCH_CLOCK_GATING	GENMASK(1, 0)
#define EXYNOS8890_PCIE_QCH_CLOCK_NOT_GATING	0x3

/* Exynos8890 PCS registers */
#define EXYNOS8890_PCS_L1SS_TIMEOUT		0x00c
#define EXYNOS8890_PCS_L1SS_TIMEOUT_PRGM	BIT(4)
#define EXYNOS8890_PCS_RX_ELECIDLE		0x0ec
#define EXYNOS8890_PCS_RX_ELECIDLE_IGNORE	BIT(3)
#define EXYNOS8890_PCS_TX_LATENCY		0x0f8

/* Exynos8890 FSYS1 sysreg, controller 0 */
#define EXYNOS8890_FSYS1_PCIE0_CTRL0		0x1044
#define EXYNOS8890_FSYS1_PCIE0_CTRL3		0x1050

/* Exynos8890 port logic registers that the DesignWare core leaves alone */
#define EXYNOS8890_PCIE_AUX_CLK_FREQ		0xb40
#define EXYNOS8890_PCIE_L1_SUBSTATES		0xb44

#define EXYNOS_PCIE_MAX_PHY_CLKS		3

/* Samsung's kernel gives the link 20 ms, ten times */
#define EXYNOS8890_PCIE_LINK_WAIT_US		20000
#define EXYNOS8890_PCIE_LINK_TRIES		10

struct exynos_pcie;

/**
 * struct exynos_pcie_variant - what differs between the SoCs
 * @dwc_ops: DesignWare core callbacks
 * @host_ops: DesignWare host callbacks
 * @bus_clks: clocks to keep running; all clocks of the node if not given
 * @phy_clks: clocks that come out of the PHY, for @init to turn on once the
 *	      PHY runs
 * @get_resources: optional, what the variant needs on top of the common
 *		   resources
 * @init: bring the PHY and the controller up, as far as dw_pcie_setup_rc()
 * @deinit: undo @init
 */
struct exynos_pcie_variant {
	const struct dw_pcie_ops	*dwc_ops;
	const struct dw_pcie_host_ops	*host_ops;
	const char * const		*bus_clks;
	unsigned int			num_bus_clks;
	const char * const		*phy_clks;
	unsigned int			num_phy_clks;
	int (*get_resources)(struct exynos_pcie *ep,
			     struct platform_device *pdev);
	int (*init)(struct exynos_pcie *ep);
	void (*deinit)(struct exynos_pcie *ep);
};

struct exynos_pcie {
	struct dw_pcie			pci;
	const struct exynos_pcie_variant *variant;
	struct clk_bulk_data		*clks;
	struct clk_bulk_data		phy_clks[EXYNOS_PCIE_MAX_PHY_CLKS];
	struct phy			*phy;
	struct regulator_bulk_data	supplies[2];
	struct regulator		*vpcie3v3;
	struct gpio_desc		*reset_gpio;
	void __iomem			*pcs_base;
	struct regmap			*fsysreg;
	bool				up;
};

static void exynos_pcie_writel(void __iomem *base, u32 val, u32 reg)
{
	writel(val, base + reg);
}

static u32 exynos_pcie_readl(void __iomem *base, u32 reg)
{
	return readl(base + reg);
}

static void exynos_pcie_sideband_dbi_w_mode(struct exynos_pcie *ep, bool on)
{
	struct dw_pcie *pci = &ep->pci;
	u32 val;

	val = exynos_pcie_readl(pci->elbi_base, PCIE_ELBI_SLV_AWMISC);
	if (on)
		val |= PCIE_ELBI_SLV_DBI_ENABLE;
	else
		val &= ~PCIE_ELBI_SLV_DBI_ENABLE;
	exynos_pcie_writel(pci->elbi_base, val, PCIE_ELBI_SLV_AWMISC);
}

static void exynos_pcie_sideband_dbi_r_mode(struct exynos_pcie *ep, bool on)
{
	struct dw_pcie *pci = &ep->pci;
	u32 val;

	val = exynos_pcie_readl(pci->elbi_base, PCIE_ELBI_SLV_ARMISC);
	if (on)
		val |= PCIE_ELBI_SLV_DBI_ENABLE;
	else
		val &= ~PCIE_ELBI_SLV_DBI_ENABLE;
	exynos_pcie_writel(pci->elbi_base, val, PCIE_ELBI_SLV_ARMISC);
}

static void exynos_pcie_assert_core_reset(struct exynos_pcie *ep)
{
	struct dw_pcie *pci = &ep->pci;
	u32 val;

	val = exynos_pcie_readl(pci->elbi_base, PCIE_CORE_RESET);
	val &= ~PCIE_CORE_RESET_ENABLE;
	exynos_pcie_writel(pci->elbi_base, val, PCIE_CORE_RESET);
	exynos_pcie_writel(pci->elbi_base, 0, PCIE_STICKY_RESET);
	exynos_pcie_writel(pci->elbi_base, 0, PCIE_NONSTICKY_RESET);
}

static void exynos_pcie_deassert_core_reset(struct exynos_pcie *ep)
{
	struct dw_pcie *pci = &ep->pci;
	u32 val;

	val = exynos_pcie_readl(pci->elbi_base, PCIE_CORE_RESET);
	val |= PCIE_CORE_RESET_ENABLE;

	exynos_pcie_writel(pci->elbi_base, val, PCIE_CORE_RESET);
	exynos_pcie_writel(pci->elbi_base, 1, PCIE_STICKY_RESET);
	exynos_pcie_writel(pci->elbi_base, 1, PCIE_NONSTICKY_RESET);
	exynos_pcie_writel(pci->elbi_base, 1, PCIE_APP_INIT_RESET);
	exynos_pcie_writel(pci->elbi_base, 0, PCIE_APP_INIT_RESET);
}

static int exynos_pcie_start_link(struct dw_pcie *pci)
{
	u32 val;

	val = exynos_pcie_readl(pci->elbi_base, PCIE_SW_WAKE);
	val &= ~PCIE_BUS_EN;
	exynos_pcie_writel(pci->elbi_base, val, PCIE_SW_WAKE);

	/* assert LTSSM enable */
	exynos_pcie_writel(pci->elbi_base, PCIE_ELBI_LTSSM_ENABLE,
			  PCIE_APP_LTSSM_ENABLE);
	return 0;
}

static void exynos_pcie_clear_irq_pulse(struct exynos_pcie *ep)
{
	struct dw_pcie *pci = &ep->pci;

	u32 val = exynos_pcie_readl(pci->elbi_base, PCIE_IRQ_PULSE);

	exynos_pcie_writel(pci->elbi_base, val, PCIE_IRQ_PULSE);
}

static irqreturn_t exynos_pcie_irq_handler(int irq, void *arg)
{
	struct exynos_pcie *ep = arg;

	exynos_pcie_clear_irq_pulse(ep);
	return IRQ_HANDLED;
}

static void exynos_pcie_enable_irq_pulse(struct exynos_pcie *ep)
{
	struct dw_pcie *pci = &ep->pci;

	u32 val = IRQ_INTA_ASSERT | IRQ_INTB_ASSERT |
		  IRQ_INTC_ASSERT | IRQ_INTD_ASSERT;

	exynos_pcie_writel(pci->elbi_base, val, PCIE_IRQ_EN_PULSE);
	exynos_pcie_writel(pci->elbi_base, 0, PCIE_IRQ_EN_LEVEL);
	exynos_pcie_writel(pci->elbi_base, 0, PCIE_IRQ_EN_SPECIAL);
}

static u32 exynos_pcie_read_dbi(struct dw_pcie *pci, void __iomem *base,
				u32 reg, size_t size)
{
	struct exynos_pcie *ep = to_exynos_pcie(pci);
	u32 val;

	exynos_pcie_sideband_dbi_r_mode(ep, true);
	dw_pcie_read(base + reg, size, &val);
	exynos_pcie_sideband_dbi_r_mode(ep, false);
	return val;
}

static void exynos_pcie_write_dbi(struct dw_pcie *pci, void __iomem *base,
				  u32 reg, size_t size, u32 val)
{
	struct exynos_pcie *ep = to_exynos_pcie(pci);

	exynos_pcie_sideband_dbi_w_mode(ep, true);
	dw_pcie_write(base + reg, size, val);
	exynos_pcie_sideband_dbi_w_mode(ep, false);
}

static int exynos_pcie_rd_own_conf(struct pci_bus *bus, unsigned int devfn,
				   int where, int size, u32 *val)
{
	struct dw_pcie *pci = to_dw_pcie_from_pp(bus->sysdata);

	if (PCI_SLOT(devfn))
		return PCIBIOS_DEVICE_NOT_FOUND;

	*val = dw_pcie_read_dbi(pci, where, size);
	return PCIBIOS_SUCCESSFUL;
}

static int exynos_pcie_wr_own_conf(struct pci_bus *bus, unsigned int devfn,
				   int where, int size, u32 val)
{
	struct dw_pcie *pci = to_dw_pcie_from_pp(bus->sysdata);

	if (PCI_SLOT(devfn))
		return PCIBIOS_DEVICE_NOT_FOUND;

	dw_pcie_write_dbi(pci, where, size, val);
	return PCIBIOS_SUCCESSFUL;
}

static struct pci_ops exynos_pci_ops = {
	.read = exynos_pcie_rd_own_conf,
	.write = exynos_pcie_wr_own_conf,
};

static bool exynos_pcie_link_up(struct dw_pcie *pci)
{
	u32 val = exynos_pcie_readl(pci->elbi_base, PCIE_ELBI_RDLH_LINKUP);

	return val & PCIE_ELBI_XMLH_LINKUP;
}

static int exynos5433_pcie_init(struct exynos_pcie *ep)
{
	exynos_pcie_assert_core_reset(ep);

	phy_init(ep->phy);
	phy_power_on(ep->phy);

	exynos_pcie_deassert_core_reset(ep);
	exynos_pcie_enable_irq_pulse(ep);

	return 0;
}

static void exynos5433_pcie_deinit(struct exynos_pcie *ep)
{
	exynos_pcie_assert_core_reset(ep);
	phy_power_off(ep->phy);
	phy_exit(ep->phy);
}

static int exynos_pcie_init(struct exynos_pcie *ep)
{
	int ret;

	ret = ep->variant->init(ep);
	if (!ret)
		ep->up = true;

	return ret;
}

static void exynos_pcie_deinit(struct exynos_pcie *ep)
{
	if (!ep->up)
		return;

	ep->variant->deinit(ep);
	ep->up = false;
}

static int exynos_pcie_host_init(struct dw_pcie_rp *pp)
{
	struct dw_pcie *pci = to_dw_pcie_from_pp(pp);
	struct exynos_pcie *ep = to_exynos_pcie(pci);

	pp->bridge->ops = &exynos_pci_ops;

	return exynos_pcie_init(ep);
}

static const struct dw_pcie_host_ops exynos_pcie_host_ops = {
	.init = exynos_pcie_host_init,
};

/* Exynos8890 specific functions */
/*
 * The common code would read the state from the DBI, also when there is no
 * link, and that is when the DBI must not be used.
 */
static enum dw_pcie_ltssm exynos8890_pcie_get_ltssm(struct dw_pcie *pci)
{
	u32 val = exynos_pcie_readl(pci->elbi_base, PCIE_ELBI_RDLH_LINKUP);

	return FIELD_GET(EXYNOS8890_PCIE_LTSSM_STATE, val);
}

static bool exynos8890_pcie_link_up(struct dw_pcie *pci)
{
	u32 val = exynos8890_pcie_get_ltssm(pci);

	return val >= EXYNOS8890_PCIE_LTSSM_RCVRY_LOCK &&
	       val <= EXYNOS8890_PCIE_LTSSM_L1_IDLE;
}

static void exynos8890_pcie_pcs_rx_elecidle_ignore(struct exynos_pcie *ep,
						   bool ignore)
{
	u32 val = readl(ep->pcs_base + EXYNOS8890_PCS_RX_ELECIDLE);

	if (ignore)
		val |= EXYNOS8890_PCS_RX_ELECIDLE_IGNORE;
	else
		val &= ~EXYNOS8890_PCS_RX_ELECIDLE_IGNORE;
	writel(val, ep->pcs_base + EXYNOS8890_PCS_RX_ELECIDLE);
}

static void exynos8890_pcie_stop_link(struct dw_pcie *pci)
{
	exynos_pcie_writel(pci->elbi_base, 0, PCIE_APP_LTSSM_ENABLE);
}

/* The resets are active low: pulse, then leave released */
static void exynos8890_pcie_pulse_reset(struct exynos_pcie *ep, u32 reg)
{
	struct dw_pcie *pci = &ep->pci;

	exynos_pcie_writel(pci->elbi_base, 1, reg);
	udelay(10);
	exynos_pcie_writel(pci->elbi_base, 0, reg);
	udelay(10);
	exynos_pcie_writel(pci->elbi_base, 1, reg);
	udelay(10);
}

/*
 * The order of the steps is the one of Samsung's kernel (exynos_pcie_poweron()
 * and exynos_pcie_establish_link()), which is the only description of this
 * hardware there is.
 */
static int exynos8890_pcie_init(struct exynos_pcie *ep)
{
	struct dw_pcie *pci = &ep->pci;
	u32 val;
	int ret;

	/* PHY out of isolation and out of power-down */
	ret = phy_init(ep->phy);
	if (ret)
		return ret;

	/* The DBI is used below while the receiver sees no partner yet */
	exynos8890_pcie_pcs_rx_elecidle_ignore(ep, true);

	exynos_pcie_writel(pci->elbi_base, 0, EXYNOS8890_PCIE_SOFT_CORE_RESET);
	udelay(20);
	exynos_pcie_writel(pci->elbi_base, 1, EXYNOS8890_PCIE_SOFT_CORE_RESET);

	gpiod_set_value_cansleep(ep->reset_gpio, 0);
	usleep_range(18000, 20000);

	/* L1 exit by hardware, link down reset by software, clocks not gated */
	val = exynos_pcie_readl(pci->elbi_base,
				EXYNOS8890_PCIE_APP_REQ_EXIT_L1_MODE);
	val |= EXYNOS8890_PCIE_EXIT_L1_HW_MODE |
	       EXYNOS8890_PCIE_L1_REQ_NAK_MASTER;
	exynos_pcie_writel(pci->elbi_base, val,
			   EXYNOS8890_PCIE_APP_REQ_EXIT_L1_MODE);
	exynos_pcie_writel(pci->elbi_base, EXYNOS8890_PCIE_LINKDOWN_RST_MANUAL,
			   EXYNOS8890_PCIE_LINKDOWN_RST_CTRL_SEL);
	val = exynos_pcie_readl(pci->elbi_base, EXYNOS8890_PCIE_QCH_SEL);
	val &= ~EXYNOS8890_PCIE_QCH_CLOCK_GATING;
	val |= EXYNOS8890_PCIE_QCH_CLOCK_NOT_GATING;
	exynos_pcie_writel(pci->elbi_base, val, EXYNOS8890_PCIE_QCH_SEL);

	/* PHY configuration, between its resets */
	regmap_update_bits(ep->fsysreg, EXYNOS8890_FSYS1_PCIE0_CTRL0,
			   BIT(1), 0);
	regmap_update_bits(ep->fsysreg, EXYNOS8890_FSYS1_PCIE0_CTRL3,
			   GENMASK(7, 1), 0x3 << 2);

	exynos8890_pcie_pulse_reset(ep, EXYNOS8890_PCIE_PCS_GLOBAL_RESET);

	ret = phy_power_on(ep->phy);
	if (ret)
		goto err_phy_exit;

	writel(0x70, ep->pcs_base + EXYNOS8890_PCS_TX_LATENCY);
	val = readl(ep->pcs_base + EXYNOS8890_PCS_L1SS_TIMEOUT);
	val |= EXYNOS8890_PCS_L1SS_TIMEOUT_PRGM;
	writel(val, ep->pcs_base + EXYNOS8890_PCS_L1SS_TIMEOUT);

	exynos8890_pcie_pulse_reset(ep, EXYNOS8890_PCIE_MAC_COMMON_RESET);
	exynos8890_pcie_pulse_reset(ep, EXYNOS8890_PCIE_PHY_COMMON_RESET);

	/* The PHY runs: from the oscillator to the clocks it puts out */
	ret = clk_bulk_prepare_enable(ep->variant->num_phy_clks, ep->phy_clks);
	if (ret)
		goto err_phy_power_off;

	val = exynos_pcie_readl(pci->elbi_base, PCIE_SW_WAKE);
	val &= ~PCIE_BUS_EN;
	exynos_pcie_writel(pci->elbi_base, val, PCIE_SW_WAKE);

	exynos_pcie_writel(pci->elbi_base, 1,
			   EXYNOS8890_PCIE_L1_BUG_FIX_ENABLE);

	/* Auxiliary clock 26 MHz; L1.2 timing */
	dw_pcie_writel_dbi(pci, EXYNOS8890_PCIE_AUX_CLK_FREQ, 26);
	dw_pcie_writel_dbi(pci, EXYNOS8890_PCIE_L1_SUBSTATES, 0xd2);

	exynos_pcie_enable_irq_pulse(ep);

	return 0;

err_phy_power_off:
	phy_power_off(ep->phy);
err_phy_exit:
	gpiod_set_value_cansleep(ep->reset_gpio, 1);
	phy_exit(ep->phy);
	return ret;
}

static void exynos8890_pcie_deinit(struct exynos_pcie *ep)
{
	gpiod_set_value_cansleep(ep->reset_gpio, 1);
	exynos8890_pcie_stop_link(&ep->pci);
	phy_power_off(ep->phy);
	clk_bulk_disable_unprepare(ep->variant->num_phy_clks, ep->phy_clks);
	phy_exit(ep->phy);
}

/*
 * The only device behind this controller is soldered to the board, and the
 * DBI must not be used while the PCS waits for a partner (see
 * EXYNOS8890_PCS_RX_ELECIDLE). So unlike the common code, which goes on to
 * enumerate without a link, wait for the link here and fail if there is none.
 * Like Samsung's kernel, start over from the resets when training does not
 * finish in time.
 */
static int exynos8890_pcie_start_link(struct dw_pcie *pci)
{
	struct exynos_pcie *ep = to_exynos_pcie(pci);
	unsigned int try;
	bool up;
	int ret;

	for (try = 1; ; try++) {
		/* The DBI is set up; look at the receiver again */
		exynos8890_pcie_pcs_rx_elecidle_ignore(ep, false);

		exynos_pcie_writel(pci->elbi_base, PCIE_ELBI_LTSSM_ENABLE,
				   PCIE_APP_LTSSM_ENABLE);

		if (!read_poll_timeout(exynos8890_pcie_link_up, up, up, 100,
				       EXYNOS8890_PCIE_LINK_WAIT_US, false,
				       pci))
			return 0;

		dev_info(pci->dev, "no link, try %u, LTSSM state %#x\n", try,
			 exynos_pcie_readl(pci->elbi_base,
					   PCIE_ELBI_RDLH_LINKUP));
		if (try == EXYNOS8890_PCIE_LINK_TRIES)
			break;

		exynos_pcie_deinit(ep);
		ret = exynos_pcie_init(ep);
		if (ret)
			return ret;
		ret = dw_pcie_setup_rc(&pci->pp);
		if (ret)
			return ret;
	}

	exynos8890_pcie_stop_link(pci);
	exynos8890_pcie_pcs_rx_elecidle_ignore(ep, true);

	return -ETIMEDOUT;
}

/*
 * The controller reports MSIs in PCIE_IRQ_LEVEL, which is kept masked, and
 * nothing here would pass them on. Do not offer the MSI controller of the
 * DesignWare core, so that devices use INTx, as they do with Samsung's
 * kernel on the Galaxy S7.
 */
static int exynos8890_pcie_msi_init(struct dw_pcie_rp *pp)
{
	return 0;
}

static const struct dw_pcie_host_ops exynos8890_pcie_host_ops = {
	.init = exynos_pcie_host_init,
	.msi_init = exynos8890_pcie_msi_init,
};

static int exynos_add_pcie_port(struct exynos_pcie *ep,
				       struct platform_device *pdev)
{
	struct dw_pcie *pci = &ep->pci;
	struct dw_pcie_rp *pp = &pci->pp;
	struct device *dev = &pdev->dev;
	int ret;

	pp->irq = platform_get_irq(pdev, 0);
	if (pp->irq < 0)
		return pp->irq;

	ret = devm_request_irq(dev, pp->irq, exynos_pcie_irq_handler,
			       IRQF_SHARED, "exynos-pcie", ep);
	if (ret) {
		dev_err(dev, "failed to request irq\n");
		return ret;
	}

	pp->ops = ep->variant->host_ops;
	pp->msi_irq[0] = -ENODEV;

	ret = dw_pcie_host_init(pp);
	if (ret) {
		dev_err(dev, "failed to initialize host\n");
		return ret;
	}

	return 0;
}

static const struct dw_pcie_ops exynos5433_dw_pcie_ops = {
	.read_dbi = exynos_pcie_read_dbi,
	.write_dbi = exynos_pcie_write_dbi,
	.link_up = exynos_pcie_link_up,
	.start_link = exynos_pcie_start_link,
};

static const struct exynos_pcie_variant exynos5433_pcie_variant = {
	.dwc_ops	= &exynos5433_dw_pcie_ops,
	.host_ops	= &exynos_pcie_host_ops,
	.init		= exynos5433_pcie_init,
	.deinit		= exynos5433_pcie_deinit,
};

/*
 * The PCS and sysreg steps and PERST# are part of exynos8890_pcie_init(). The
 * PCS block is the "phy" region of the DesignWare binding; the PHY proper has
 * a driver and a node of its own.
 */
static int exynos8890_pcie_get_resources(struct exynos_pcie *ep,
					 struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;

	ep->pcs_base = devm_platform_ioremap_resource_byname(pdev, "phy");
	if (IS_ERR(ep->pcs_base))
		return PTR_ERR(ep->pcs_base);

	ep->fsysreg = syscon_regmap_lookup_by_phandle(dev->of_node,
						      "samsung,fsys-sysreg");
	if (IS_ERR(ep->fsysreg))
		return dev_err_probe(dev, PTR_ERR(ep->fsysreg),
				     "FSYS sysreg regmap lookup failed\n");

	/* PERST# stays asserted until the variant's init */
	ep->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(ep->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(ep->reset_gpio),
				     "failed to get the reset GPIO\n");

	return 0;
}

static const struct dw_pcie_ops exynos8890_dw_pcie_ops = {
	.link_up = exynos8890_pcie_link_up,
	.get_ltssm = exynos8890_pcie_get_ltssm,
	.start_link = exynos8890_pcie_start_link,
	.stop_link = exynos8890_pcie_stop_link,
};

static const char * const exynos8890_pcie_bus_clks[] = {
	"pclk", "mstr", "slv", "dbi", "bridge", "pcs", "phy",
};

static const char * const exynos8890_pcie_phy_clks[] = {
	"phy_refclk", "phy_tx0", "phy_rx0",
};

static const struct exynos_pcie_variant exynos8890_pcie_variant = {
	.dwc_ops	= &exynos8890_dw_pcie_ops,
	.host_ops	= &exynos8890_pcie_host_ops,
	.bus_clks	= exynos8890_pcie_bus_clks,
	.num_bus_clks	= ARRAY_SIZE(exynos8890_pcie_bus_clks),
	.phy_clks	= exynos8890_pcie_phy_clks,
	.num_phy_clks	= ARRAY_SIZE(exynos8890_pcie_phy_clks),
	.get_resources	= exynos8890_pcie_get_resources,
	.init		= exynos8890_pcie_init,
	.deinit		= exynos8890_pcie_deinit,
};

static void exynos_pcie_disable_bus_clks(void *data)
{
	struct exynos_pcie *ep = data;

	clk_bulk_disable_unprepare(ep->variant->num_bus_clks, ep->clks);
}

static int exynos_pcie_get_clks(struct exynos_pcie *ep)
{
	const struct exynos_pcie_variant *variant = ep->variant;
	struct device *dev = ep->pci.dev;
	unsigned int i;
	int ret;

	if (!variant->num_bus_clks)
		return devm_clk_bulk_get_all_enabled(dev, &ep->clks);

	for (i = 0; i < variant->num_phy_clks; i++)
		ep->phy_clks[i].id = variant->phy_clks[i];
	ret = devm_clk_bulk_get(dev, variant->num_phy_clks, ep->phy_clks);
	if (ret)
		return ret;

	ep->clks = devm_kcalloc(dev, variant->num_bus_clks, sizeof(*ep->clks),
				GFP_KERNEL);
	if (!ep->clks)
		return -ENOMEM;
	for (i = 0; i < variant->num_bus_clks; i++)
		ep->clks[i].id = variant->bus_clks[i];
	ret = devm_clk_bulk_get(dev, variant->num_bus_clks, ep->clks);
	if (ret)
		return ret;

	ret = clk_bulk_prepare_enable(variant->num_bus_clks, ep->clks);
	if (ret)
		return ret;

	return devm_add_action_or_reset(dev, exynos_pcie_disable_bus_clks, ep);
}

static int exynos_pcie_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct exynos_pcie *ep;
	struct device_node *np = dev->of_node;
	int ret;

	ep = devm_kzalloc(dev, sizeof(*ep), GFP_KERNEL);
	if (!ep)
		return -ENOMEM;

	ep->variant = of_device_get_match_data(dev);
	if (!ep->variant)
		return -ENODEV;

	ep->pci.dev = dev;
	ep->pci.ops = ep->variant->dwc_ops;

	ep->phy = devm_of_phy_get(dev, np, NULL);
	if (IS_ERR(ep->phy))
		return PTR_ERR(ep->phy);

	if (ep->variant->get_resources) {
		ret = ep->variant->get_resources(ep, pdev);
		if (ret)
			return ret;
	}

	ret = exynos_pcie_get_clks(ep);
	if (ret < 0)
		return ret;

	/* Power of the device behind the link, if the board switches it */
	ep->vpcie3v3 = devm_regulator_get_optional(dev, "vpcie3v3");
	if (IS_ERR(ep->vpcie3v3)) {
		if (PTR_ERR(ep->vpcie3v3) != -ENODEV)
			return PTR_ERR(ep->vpcie3v3);
		ep->vpcie3v3 = NULL;
	}

	ep->supplies[0].supply = "vdd18";
	ep->supplies[1].supply = "vdd10";
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(ep->supplies),
				      ep->supplies);
	if (ret)
		return ret;

	ret = regulator_bulk_enable(ARRAY_SIZE(ep->supplies), ep->supplies);
	if (ret)
		return ret;

	if (ep->vpcie3v3) {
		ret = regulator_enable(ep->vpcie3v3);
		if (ret)
			goto fail_vpcie3v3;
	}

	platform_set_drvdata(pdev, ep);

	ret = exynos_add_pcie_port(ep, pdev);
	if (ret < 0)
		goto fail_probe;

	return 0;

fail_probe:
	exynos_pcie_deinit(ep);
	if (ep->vpcie3v3)
		regulator_disable(ep->vpcie3v3);
fail_vpcie3v3:
	regulator_bulk_disable(ARRAY_SIZE(ep->supplies), ep->supplies);

	return ret;
}

static void exynos_pcie_remove(struct platform_device *pdev)
{
	struct exynos_pcie *ep = platform_get_drvdata(pdev);

	dw_pcie_host_deinit(&ep->pci.pp);
	exynos_pcie_deinit(ep);
	if (ep->vpcie3v3)
		regulator_disable(ep->vpcie3v3);
	regulator_bulk_disable(ARRAY_SIZE(ep->supplies), ep->supplies);
}

static int exynos_pcie_suspend_noirq(struct device *dev)
{
	struct exynos_pcie *ep = dev_get_drvdata(dev);

	exynos_pcie_deinit(ep);
	regulator_bulk_disable(ARRAY_SIZE(ep->supplies), ep->supplies);

	return 0;
}

static int exynos_pcie_resume_noirq(struct device *dev)
{
	struct exynos_pcie *ep = dev_get_drvdata(dev);
	struct dw_pcie *pci = &ep->pci;
	struct dw_pcie_rp *pp = &pci->pp;
	int ret;

	ret = regulator_bulk_enable(ARRAY_SIZE(ep->supplies), ep->supplies);
	if (ret)
		return ret;

	/* exynos_pcie_host_init controls ep->phy */
	ret = exynos_pcie_host_init(pp);
	if (ret)
		return ret;
	dw_pcie_setup_rc(pp);
	ret = dw_pcie_start_link(pci);
	if (ret)
		return ret;
	return dw_pcie_wait_for_link(pci);
}

static const struct dev_pm_ops exynos_pcie_pm_ops = {
	NOIRQ_SYSTEM_SLEEP_PM_OPS(exynos_pcie_suspend_noirq,
				  exynos_pcie_resume_noirq)
};

static const struct of_device_id exynos_pcie_of_match[] = {
	{
		.compatible = "samsung,exynos5433-pcie",
		.data = &exynos5433_pcie_variant,
	},
	{
		.compatible = "samsung,exynos8890-pcie",
		.data = &exynos8890_pcie_variant,
	},
	{ },
};

static struct platform_driver exynos_pcie_driver = {
	.probe		= exynos_pcie_probe,
	.remove		= exynos_pcie_remove,
	.driver = {
		.name	= "exynos-pcie",
		.of_match_table = exynos_pcie_of_match,
		.pm		= &exynos_pcie_pm_ops,
	},
};
module_platform_driver(exynos_pcie_driver);
MODULE_DESCRIPTION("Samsung Exynos PCIe host controller driver");
MODULE_LICENSE("GPL v2");
MODULE_DEVICE_TABLE(of, exynos_pcie_of_match);
