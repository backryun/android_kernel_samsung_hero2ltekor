/* linux/arch/arm/mach-exynos/setup-fimc-is.c
 *
 * Copyright (c) 2011 Samsung Electronics Co., Ltd.
 *		http://www.samsung.com/
 *
 * FIMC-IS gpio and clock configuration
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 as
 * published by the Free Software Foundation.
*/

#include <linux/kernel.h>
#include <linux/types.h>
#include <linux/clk.h>
#include <linux/err.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include <linux/string.h>

#include <exynos-fimc-is.h>

/*------------------------------------------------------*/
/*		Common control				*/
/*------------------------------------------------------*/

/*
 * HERO2: the names are Samsung's. On their kernel each name is one clock of
 * their clock driver, which hides a whole register sequence behind it (the
 * "pwrcal" virtual clocks): a gate with the muxes and dividers before it.
 * Here a name stands for a group of clocks of the mainline clock driver:
 * every entry of the device's "clocks" whose "clock-names" string equals the
 * name belongs to the group, so the device tree repeats a name once per
 * clock. Enabling and disabling act on the whole group (in the order of the
 * device tree, and back), the rate on its first clock, see fimc_is_set_rate(). A
 * name that the device tree does not have is an empty group; that is not an
 * error, it is said once at lookup.
 *
 * All groups are looked up in the node of the FIMC-IS device
 * (fimc_is@14370000), also those that the sensor and preprocessor devices
 * switch.
 *
 * Not done here any more, compared with Samsung's kernel: no register of a
 * clock controller is read or written by this file (their debug dump of
 * CMU_TOP/CAM0/CAM1/ISP0/ISP1 is removed), and nothing sets a parent.
 */
#define REGISTER_CLK(name) {name, NULL, 0}

struct fimc_is_clk fimc_is_clk_list[] = {
	REGISTER_CLK("oscclk"),
	REGISTER_CLK("gate_fimc_isp0"),
	REGISTER_CLK("gate_fimc_tpu"),
	REGISTER_CLK("isp0"),
	REGISTER_CLK("isp0_tpu"),
	REGISTER_CLK("isp0_trex"),
	REGISTER_CLK("pxmxdx_isp0_pxl"),
	REGISTER_CLK("gate_fimc_isp1"),
	REGISTER_CLK("isp1"),
	REGISTER_CLK("isp_sensor0"),
	REGISTER_CLK("isp_sensor1"),
	REGISTER_CLK("isp_sensor2"),
	REGISTER_CLK("isp_sensor3"),
	REGISTER_CLK("gate_csis0"),
	REGISTER_CLK("gate_csis1"),
	REGISTER_CLK("gate_fimc_bns"),
	REGISTER_CLK("gate_fimc_3aa0"),
	REGISTER_CLK("gate_fimc_3aa1"),
	REGISTER_CLK("gate_hpm"),
	REGISTER_CLK("pxmxdx_csis0"),
	REGISTER_CLK("pxmxdx_csis1"),
	REGISTER_CLK("pxmxdx_csis2"),
	REGISTER_CLK("pxmxdx_csis3"),
	REGISTER_CLK("pxmxdx_3aa0"),
	REGISTER_CLK("pxmxdx_3aa1"),
	REGISTER_CLK("pxmxdx_trex"),
	REGISTER_CLK("hs0_csis0_rx_byte"),
	REGISTER_CLK("hs1_csis0_rx_byte"),
	REGISTER_CLK("hs2_csis0_rx_byte"),
	REGISTER_CLK("hs3_csis0_rx_byte"),
	REGISTER_CLK("hs0_csis1_rx_byte"),
	REGISTER_CLK("hs1_csis1_rx_byte"),
	REGISTER_CLK("gate_isp_cpu"),
	REGISTER_CLK("gate_csis2"),
	REGISTER_CLK("gate_csis3"),
	REGISTER_CLK("gate_fimc_vra"),
	REGISTER_CLK("gate_mc_scaler"),
	REGISTER_CLK("gate_i2c0_isp"),
	REGISTER_CLK("gate_i2c1_isp"),
	REGISTER_CLK("gate_i2c2_isp"),
	REGISTER_CLK("gate_i2c3_isp"),
	REGISTER_CLK("gate_wdt_isp"),
	REGISTER_CLK("gate_mcuctl_isp"),
	REGISTER_CLK("gate_uart_isp"),
	REGISTER_CLK("gate_pdma_isp"),
	REGISTER_CLK("gate_pwm_isp"),
	REGISTER_CLK("gate_spi0_isp"),
	REGISTER_CLK("gate_spi1_isp"),
	REGISTER_CLK("isp_spi0"),
	REGISTER_CLK("isp_spi1"),
	REGISTER_CLK("isp_uart"),
	REGISTER_CLK("gate_sclk_pwm_isp"),
	REGISTER_CLK("gate_sclk_uart_isp"),
	REGISTER_CLK("cam1_arm"),
	REGISTER_CLK("cam1_vra"),
	REGISTER_CLK("cam1_trex"),
	REGISTER_CLK("cam1_bus"),
	REGISTER_CLK("cam1_peri"),
	REGISTER_CLK("cam1_csis2"),
	REGISTER_CLK("cam1_csis3"),
	REGISTER_CLK("cam1_scl"),
	REGISTER_CLK("cam1_phy0_csis2"),
	REGISTER_CLK("cam1_phy1_csis2"),
	REGISTER_CLK("cam1_phy2_csis2"),
	REGISTER_CLK("cam1_phy3_csis2"),
	REGISTER_CLK("cam1_phy0_csis3"),
	REGISTER_CLK("mipi_dphy_m4s4"),
};

static struct fimc_is_clk *fimc_is_clk_find(const char *name)
{
	u32 index;

	for (index = 0; index < ARRAY_SIZE(fimc_is_clk_list); index++) {
		if (!strcmp(name, fimc_is_clk_list[index].name))
			return &fimc_is_clk_list[index];
	}

	pr_err("[@][ERR] %s: clk_target_list is NULL : %s\n", __func__, name);

	return NULL;
}

/*
 * The rate is set on, and read from, the first clock of a group only: the
 * device tree lists the divider first for the names that get a rate
 * (isp_sensor0..3, isp_spi0, isp_spi1, isp_uart). The gates and muxes of
 * CMU_TOP do not pass a rate on to their parent, and a mux asked for a rate
 * could pick another parent, which this driver must not cause.
 */
int fimc_is_set_rate(struct device *dev,
	const char *name, ulong frequency)
{
	struct fimc_is_clk *group = fimc_is_clk_find(name);
	int ret;

	if (!group)
		return -EINVAL;

	if (!group->num)
		return 0;

	ret = clk_set_rate(group->clks[0], frequency);
	if (ret)
		pr_err("[@][ERR] %s: clk_set_rate is fail(%s, %d)\n", __func__, name, ret);

	return ret;
}

/* utility function to get rate with DT */
ulong fimc_is_get_rate(struct device *dev,
	const char *name)
{
	struct fimc_is_clk *group = fimc_is_clk_find(name);
	ulong frequency;

	if (!group || !group->num)
		return 0;

	frequency = clk_get_rate(group->clks[0]);
	pr_info("[@] %s : %lu Hz\n", name, frequency);

	return frequency;
}

/* utility function to eable with DT */
int  fimc_is_enable(struct device *dev,
	const char *name)
{
	struct fimc_is_clk *group = fimc_is_clk_find(name);
	unsigned int i;
	int ret;

	if (!group)
		return -EINVAL;

	for (i = 0; i < group->num; i++) {
		ret = clk_prepare_enable(group->clks[i]);
		if (ret) {
			pr_err("[@][ERR] %s: clk_prepare_enable is fail(%s[%u], %d)\n",
			       __func__, name, i, ret);
			while (i--)
				clk_disable_unprepare(group->clks[i]);
			return ret;
		}
	}

	return 0;
}

/* utility function to disable with DT */
int fimc_is_disable(struct device *dev,
	const char *name)
{
	struct fimc_is_clk *group = fimc_is_clk_find(name);
	unsigned int i;

	if (!group)
		return -EINVAL;

	for (i = group->num; i--; )
		clk_disable_unprepare(group->clks[i]);

	return 0;
}

int exynos8890_fimc_is_print_clk(struct device *dev);

int exynos8890_fimc_is_clk_gate(u32 clk_gate_id, bool is_on)
{
	return 0;
}

int exynos8890_fimc_is_uart_gate(struct device *dev, bool mask)
{
	return 0;
}

static void exynos8890_fimc_is_put_clk(void)
{
	struct fimc_is_clk *group;
	u32 index;

	for (index = 0; index < ARRAY_SIZE(fimc_is_clk_list); ++index) {
		group = &fimc_is_clk_list[index];

		while (group->num)
			clk_put(group->clks[--group->num]);

		kfree(group->clks);
		group->clks = NULL;
	}
}

int exynos8890_fimc_is_get_clk(struct device *dev)
{
	struct device_node *np = dev->of_node;
	struct fimc_is_clk *group;
	const char *name;
	struct clk *clk;
	u32 index;
	int count, i, n, ret;

	if (!np)
		return -ENODEV;

	/* a probe that was deferred after this point comes here again */
	exynos8890_fimc_is_put_clk();

	count = of_property_count_strings(np, "clock-names");
	if (count < 0)
		count = 0;

	for (index = 0; index < ARRAY_SIZE(fimc_is_clk_list); ++index) {
		group = &fimc_is_clk_list[index];

		n = 0;
		for (i = 0; i < count; i++) {
			if (!of_property_read_string_index(np, "clock-names", i, &name) &&
			    !strcmp(name, group->name))
				n++;
		}

		if (!n) {
			pr_debug("[@] %s: no clock named %s in the device tree\n",
				 __func__, group->name);
			continue;
		}

		group->clks = kcalloc(n, sizeof(*group->clks), GFP_KERNEL);
		if (!group->clks) {
			ret = -ENOMEM;
			goto p_err;
		}

		for (i = 0; i < count; i++) {
			if (of_property_read_string_index(np, "clock-names", i, &name) ||
			    strcmp(name, group->name))
				continue;

			clk = of_clk_get(np, i);
			if (IS_ERR(clk)) {
				ret = PTR_ERR(clk);
				if (ret != -EPROBE_DEFER)
					pr_err("[@][ERR] %s: could not lookup clock : %s (%d of the node, %d)\n",
					       __func__, group->name, i, ret);
				goto p_err;
			}

			group->clks[group->num++] = clk;
		}
	}

	return 0;

p_err:
	exynos8890_fimc_is_put_clk();

	return ret;
}

int exynos8890_fimc_is_cfg_clk(struct device *dev)
{
	pr_debug("%s\n", __func__);

	/* Clock Gating */
	exynos8890_fimc_is_uart_gate(dev, false);

	return 0;
}

int exynos8890_fimc_is_clk_on(struct device *dev)
{
	int ret = 0;
	struct exynos_platform_fimc_is *pdata;

	pdata = dev_get_platdata(dev);
	if (!pdata)
		return -EINVAL;

	if (pdata->clock_on) {
		ret = pdata->clk_off(dev);
		if (ret) {
			pr_err("clk_off is fail(%d)\n", ret);
			goto p_err;
		}
	}

	/* CAM0 */
	//fimc_is_enable(dev, "gate_csis0");
	//fimc_is_enable(dev, "gate_csis1");
	fimc_is_enable(dev, "gate_fimc_bns");
	fimc_is_enable(dev, "gate_fimc_3aa0");
	fimc_is_enable(dev, "gate_fimc_3aa1");
	fimc_is_enable(dev, "gate_hpm");
	//fimc_is_enable(dev, "pxmxdx_csis0");
	//fimc_is_enable(dev, "pxmxdx_csis1");
	fimc_is_enable(dev, "pxmxdx_csis2");
	fimc_is_enable(dev, "pxmxdx_csis3");
	fimc_is_enable(dev, "pxmxdx_3aa0");
	fimc_is_enable(dev, "pxmxdx_3aa1");
	//fimc_is_enable(dev, "pxmxdx_trex");
	//fimc_is_enable(dev, "hs0_csis0_rx_byte");
	//fimc_is_enable(dev, "hs1_csis0_rx_byte");
	//fimc_is_enable(dev, "hs2_csis0_rx_byte");
	//fimc_is_enable(dev, "hs3_csis0_rx_byte");
	//fimc_is_enable(dev, "hs0_csis1_rx_byte");
	//fimc_is_enable(dev, "hs1_csis1_rx_byte");

	/* CAM1 */
	fimc_is_enable(dev, "gate_isp_cpu");
	//fimc_is_enable(dev, "gate_csis2");
	//fimc_is_enable(dev, "gate_csis3");
	fimc_is_enable(dev, "gate_fimc_vra");
	fimc_is_enable(dev, "gate_mc_scaler");
	fimc_is_enable(dev, "gate_i2c0_isp");
	fimc_is_enable(dev, "gate_i2c1_isp");
	fimc_is_enable(dev, "gate_i2c2_isp");
	fimc_is_enable(dev, "gate_i2c3_isp");
	fimc_is_enable(dev, "gate_wdt_isp");
	fimc_is_enable(dev, "gate_mcuctl_isp");
	fimc_is_enable(dev, "gate_uart_isp");
	fimc_is_enable(dev, "gate_pdma_isp");
	fimc_is_enable(dev, "gate_pwm_isp");
	fimc_is_enable(dev, "gate_spi0_isp");
	fimc_is_enable(dev, "gate_spi1_isp");
	fimc_is_enable(dev, "isp_spi0");
	fimc_is_enable(dev, "isp_spi1");
	fimc_is_enable(dev, "isp_uart");
	fimc_is_enable(dev, "gate_sclk_pwm_isp");
	fimc_is_enable(dev, "gate_sclk_uart_isp");
	fimc_is_enable(dev, "cam1_arm");
	fimc_is_enable(dev, "cam1_vra");
	//fimc_is_enable(dev, "cam1_trex");
	//fimc_is_enable(dev, "cam1_bus");
	fimc_is_enable(dev, "cam1_peri");
	//fimc_is_enable(dev, "cam1_csis2");
	//fimc_is_enable(dev, "cam1_csis3");
	fimc_is_enable(dev, "cam1_scl");
	//fimc_is_enable(dev, "cam1_phy0_csis2");
	//fimc_is_enable(dev, "cam1_phy1_csis2");
	//fimc_is_enable(dev, "cam1_phy2_csis2");
	//fimc_is_enable(dev, "cam1_phy3_csis2");
	//fimc_is_enable(dev, "cam1_phy0_csis3");

	fimc_is_set_rate(dev, "isp_spi0", 100 * 1000000);
	fimc_is_set_rate(dev, "isp_spi1", 100 * 1000000);
	fimc_is_set_rate(dev, "isp_uart", 132 * 1000000);

	/* ISP0 */
	fimc_is_enable(dev, "gate_fimc_isp0");
	fimc_is_enable(dev, "gate_fimc_tpu");
	fimc_is_enable(dev, "isp0");
	fimc_is_enable(dev, "isp0_tpu");
	fimc_is_enable(dev, "isp0_trex");
	fimc_is_enable(dev, "pxmxdx_isp0_pxl");

	/* ISP1 */
	fimc_is_enable(dev, "gate_fimc_isp1");
	fimc_is_enable(dev, "isp1");

#ifdef DBG_DUMPCMU
	exynos8890_fimc_is_print_clk(dev);
#endif

	pdata->clock_on = true;

p_err:
	return 0;
}

int exynos8890_fimc_is_clk_off(struct device *dev)
{
	int ret = 0;
	struct exynos_platform_fimc_is *pdata;

	pdata = dev_get_platdata(dev);
	if (!pdata)
		return -EINVAL;

	if (!pdata->clock_on) {
		pr_err("clk_off is fail(already off)\n");
		ret = -EINVAL;
		goto p_err;
	}

	/* CAM0 */
	//fimc_is_disable(dev, "gate_csis0");
	//fimc_is_disable(dev, "gate_csis1");
	fimc_is_disable(dev, "gate_fimc_bns");
	fimc_is_disable(dev, "gate_fimc_3aa0");
	fimc_is_disable(dev, "gate_fimc_3aa1");
	fimc_is_disable(dev, "gate_hpm");
	//fimc_is_disable(dev, "pxmxdx_csis0");
	//fimc_is_disable(dev, "pxmxdx_csis1");
	fimc_is_disable(dev, "pxmxdx_csis2");
	fimc_is_disable(dev, "pxmxdx_csis3");
	fimc_is_disable(dev, "pxmxdx_3aa0");
	fimc_is_disable(dev, "pxmxdx_3aa1");
	//fimc_is_disable(dev, "pxmxdx_trex");
	//fimc_is_disable(dev, "hs0_csis0_rx_byte");
	//fimc_is_disable(dev, "hs1_csis0_rx_byte");
	//fimc_is_disable(dev, "hs2_csis0_rx_byte");
	//fimc_is_disable(dev, "hs3_csis0_rx_byte");
	//fimc_is_disable(dev, "hs0_csis1_rx_byte");
	//fimc_is_disable(dev, "hs1_csis1_rx_byte");

	/* CAM1 */
	fimc_is_disable(dev, "gate_isp_cpu");
	//fimc_is_disable(dev, "gate_csis2");
	//fimc_is_disable(dev, "gate_csis3");
	fimc_is_disable(dev, "gate_fimc_vra");
	fimc_is_disable(dev, "gate_mc_scaler");
	fimc_is_disable(dev, "gate_i2c0_isp");
	fimc_is_disable(dev, "gate_i2c1_isp");
	fimc_is_disable(dev, "gate_i2c2_isp");
	fimc_is_disable(dev, "gate_i2c3_isp");
	fimc_is_disable(dev, "gate_wdt_isp");
	fimc_is_disable(dev, "gate_mcuctl_isp");
	fimc_is_disable(dev, "gate_uart_isp");
	fimc_is_disable(dev, "gate_pdma_isp");
	fimc_is_disable(dev, "gate_pwm_isp");
	fimc_is_disable(dev, "gate_spi0_isp");
	fimc_is_disable(dev, "gate_spi1_isp");
	fimc_is_disable(dev, "isp_spi0");
	fimc_is_disable(dev, "isp_spi1");
	fimc_is_disable(dev, "isp_uart");
	fimc_is_disable(dev, "gate_sclk_pwm_isp");
	fimc_is_disable(dev, "gate_sclk_uart_isp");
	fimc_is_disable(dev, "cam1_arm");
	fimc_is_disable(dev, "cam1_vra");
	//fimc_is_disable(dev, "cam1_trex");
	//fimc_is_disable(dev, "cam1_bus");
	fimc_is_disable(dev, "cam1_peri");
	//fimc_is_disable(dev, "cam1_csis2");
	//fimc_is_disable(dev, "cam1_csis3");
	fimc_is_disable(dev, "cam1_scl");
	//fimc_is_disable(dev, "cam1_phy0_csis2");
	//fimc_is_disable(dev, "cam1_phy1_csis2");
	//fimc_is_disable(dev, "cam1_phy2_csis2");
	//fimc_is_disable(dev, "cam1_phy3_csis2");
	//fimc_is_disable(dev, "cam1_phy0_csis3");

	/* ISP0 */
	fimc_is_disable(dev, "gate_fimc_isp0");
	fimc_is_disable(dev, "gate_fimc_tpu");
	fimc_is_disable(dev, "isp0");
	fimc_is_disable(dev, "isp0_tpu");
	fimc_is_disable(dev, "isp0_trex");
	fimc_is_disable(dev, "pxmxdx_isp0_pxl");

	/* ISP1 */
	fimc_is_disable(dev, "gate_fimc_isp1");
	fimc_is_disable(dev, "isp1");

	pdata->clock_on = false;

p_err:
	return 0;
}

int exynos8890_fimc_is_print_clk(struct device *dev)
{
	printk(KERN_DEBUG "#################### ISP0 clock ####################\n");
	fimc_is_get_rate(dev, "isp0");
	fimc_is_get_rate(dev, "isp0_tpu");
	fimc_is_get_rate(dev, "isp0_trex");
	fimc_is_get_rate(dev, "pxmxdx_isp0_pxl");

	printk(KERN_DEBUG "#################### ISP1 clock ####################\n");
	fimc_is_get_rate(dev, "gate_fimc_isp1");
	fimc_is_get_rate(dev, "isp1");

	printk(KERN_DEBUG "#################### SENSOR clock ####################\n");
	fimc_is_get_rate(dev, "isp_sensor0");
	fimc_is_get_rate(dev, "isp_sensor1");
	fimc_is_get_rate(dev, "isp_sensor2");
	fimc_is_get_rate(dev, "isp_sensor3");

	printk(KERN_DEBUG "#################### CAM0 clock ####################\n");
	fimc_is_get_rate(dev, "gate_csis0");
	fimc_is_get_rate(dev, "gate_csis1");
	fimc_is_get_rate(dev, "gate_fimc_bns");
	fimc_is_get_rate(dev, "gate_fimc_3aa0");
	fimc_is_get_rate(dev, "gate_fimc_3aa1");
	fimc_is_get_rate(dev, "gate_hpm");
	fimc_is_get_rate(dev, "pxmxdx_csis0");
	fimc_is_get_rate(dev, "pxmxdx_csis1");
	fimc_is_get_rate(dev, "pxmxdx_csis2");
	fimc_is_get_rate(dev, "pxmxdx_csis3");
	fimc_is_get_rate(dev, "pxmxdx_3aa0");
	fimc_is_get_rate(dev, "pxmxdx_3aa1");
	fimc_is_get_rate(dev, "pxmxdx_trex");
	fimc_is_get_rate(dev, "hs0_csis0_rx_byte");
	fimc_is_get_rate(dev, "hs1_csis0_rx_byte");
	fimc_is_get_rate(dev, "hs2_csis0_rx_byte");
	fimc_is_get_rate(dev, "hs3_csis0_rx_byte");
	fimc_is_get_rate(dev, "hs0_csis1_rx_byte");
	fimc_is_get_rate(dev, "hs1_csis1_rx_byte");

	printk(KERN_DEBUG "#################### CAM1 clock ####################\n");
	fimc_is_get_rate(dev, "gate_isp_cpu");
	fimc_is_get_rate(dev, "gate_csis2");
	fimc_is_get_rate(dev, "gate_csis3");
	fimc_is_get_rate(dev, "gate_fimc_vra");
	fimc_is_get_rate(dev, "gate_mc_scaler");
	fimc_is_get_rate(dev, "gate_i2c0_isp");
	fimc_is_get_rate(dev, "gate_i2c1_isp");
	fimc_is_get_rate(dev, "gate_i2c2_isp");
	fimc_is_get_rate(dev, "gate_i2c3_isp");
	fimc_is_get_rate(dev, "gate_wdt_isp");
	fimc_is_get_rate(dev, "gate_mcuctl_isp");
	fimc_is_get_rate(dev, "gate_uart_isp");
	fimc_is_get_rate(dev, "gate_pdma_isp");
	fimc_is_get_rate(dev, "gate_pwm_isp");
	fimc_is_get_rate(dev, "gate_spi0_isp");
	fimc_is_get_rate(dev, "gate_spi1_isp");
	fimc_is_get_rate(dev, "isp_spi0");
	fimc_is_get_rate(dev, "isp_spi1");
	fimc_is_get_rate(dev, "isp_uart");
	fimc_is_get_rate(dev, "gate_sclk_pwm_isp");
	fimc_is_get_rate(dev, "gate_sclk_uart_isp");
	fimc_is_get_rate(dev, "cam1_arm");
	fimc_is_get_rate(dev, "cam1_vra");
	fimc_is_get_rate(dev, "cam1_trex");
	fimc_is_get_rate(dev, "cam1_bus");
	fimc_is_get_rate(dev, "cam1_peri");
	fimc_is_get_rate(dev, "cam1_csis2");
	fimc_is_get_rate(dev, "cam1_csis3");
	fimc_is_get_rate(dev, "cam1_scl");
	fimc_is_get_rate(dev, "cam1_phy0_csis2");
	fimc_is_get_rate(dev, "cam1_phy1_csis2");
	fimc_is_get_rate(dev, "cam1_phy2_csis2");
	fimc_is_get_rate(dev, "cam1_phy3_csis2");
	fimc_is_get_rate(dev, "cam1_phy0_csis3");

	return 0;
}

/* Wrapper functions */
int exynos_fimc_is_clk_get(struct device *dev)
{
	return exynos8890_fimc_is_get_clk(dev);
}

int exynos_fimc_is_clk_cfg(struct device *dev)
{
	exynos8890_fimc_is_cfg_clk(dev);
	return 0;
}

int exynos_fimc_is_clk_on(struct device *dev)
{
	exynos8890_fimc_is_clk_on(dev);
	return 0;
}

int exynos_fimc_is_clk_off(struct device *dev)
{
	exynos8890_fimc_is_clk_off(dev);
	return 0;
}

int exynos_fimc_is_print_clk(struct device *dev)
{
	exynos8890_fimc_is_print_clk(dev);
	return 0;
}

int exynos_fimc_is_set_user_clk_gate(u32 group_id, bool is_on,
	u32 user_scenario_id,
	unsigned long msk_state,
	struct exynos_fimc_is_clk_gate_info *gate_info)
{
	return 0;
}

int exynos_fimc_is_clk_gate(u32 clk_gate_id, bool is_on)
{
	exynos8890_fimc_is_clk_gate(clk_gate_id, is_on);
	return 0;
}
