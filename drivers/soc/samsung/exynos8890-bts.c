// SPDX-License-Identifier: GPL-2.0
/*
 * Exynos 8890: static bus QoS (BTS) settings of the stock kernel.
 *
 * Each bus master reaches the memory through a TREX port with a QoS block in
 * front. Stock programs every port at boot and after system sleep (the
 * BS_DEFAULT table): display and camera as real-time masters with a timeout,
 * the modem above them, everything else at a low priority. It also sets the
 * urgency thresholds and virtual channels of the two CCORE TREX blocks.
 * Without this the camera sensor DMA competes at the reset priority and its
 * FIFO overflows under load. The ports sit in the bus blocks (BUS0, BUS1,
 * CCORE), not in a switchable power domain: stock writes them after system
 * sleep whatever state MFC, G3D or the camera are in.
 *
 * Second device: while CAM0 is on, stock lowers one command token of the SCI
 * (in CCORE, always on). It follows CAM0 through genpd notifications.
 *
 * Values from Samsung's 3.18 drivers/bts/bts-exynos8890.c (exynos8_bts[],
 * bts_trex_init(), exynos_bts_scitoken_setting()) and cal_bts8890.c
 * (bts_settrexqos_mo*()). Scenario switching and the MIF/INT requests of the
 * stock driver are left out.
 */
#include <linux/io.h>
#include <linux/mod_devicetable.h>
#include <linux/notifier.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/pm_domain.h>
#include <linux/pm_runtime.h>
#include <linux/spinlock.h>

/* TREX port QoS block */
#define TBTS_CON		0x0000
#define TBTS_TKNUPBOUND		0x0010
#define TBTS_TKNLOBOUND		0x0014
#define TBTS_DEMTH		0x0070
#define TBTS_PRMTH		0x0074
#define TBTS_DEMQOS		0x0080
#define TBTS_DEFQOS		0x0084
#define TBTS_PRMQOS		0x0088
#define TBTS_TIMEOUT		0x0090
#define TBTS_RCON		0x0100
#define TBTS_WCON		0x0200
#define TBTS_MASK		0x2010
#define TBTS_EMERGENTID		0x2014

#define TBTS_XCON_MO_BLOCKING	0x11		/* MO mode, blocking on */
#define TBTS_CON_ON		0x1001		/* timeout, QoS on */
#define TBTS_CON_ON_URGENT	0x101101	/* the same plus urgent */

/* CCORE TREX block */
#define TREX_VC_NUM0		0x0050

/* SCI */
#define SCI_CMDTOKEN		0x00ec
#define SCI_CMDTOKEN_CAM0_ON	0x10101117
#define SCI_CMDTOKEN_CAM0_OFF	0x10101127

/*
 * One port. mo is the outstanding transaction limit, timeout the QoS timeout
 * of a real-time master (0: not written).
 */
struct exynos8890_bts_port {
	const char *name;	/* reg-names entry */
	u8 qos;
	u16 mo;
	u8 timeout;
	u32 con;
};

#define RT(_name, _qos, _mo, _timeout, _con) \
	{ .name = _name, .qos = _qos, .mo = _mo, .timeout = _timeout, .con = _con }
#define NRT(_name, _qos, _mo) \
	{ .name = _name, .qos = _qos, .mo = _mo, .con = TBTS_CON_ON }

static const struct exynos8890_bts_port exynos8890_bts_ports[] = {
	RT("disp0-0", 0x8, 0x10, 0x40, TBTS_CON_ON),
	RT("disp0-1", 0x8, 0x10, 0x40, TBTS_CON_ON),
	RT("disp1-0", 0x8, 0x10, 0x40, TBTS_CON_ON),
	RT("disp1-1", 0x8, 0x10, 0x40, TBTS_CON_ON),
	RT("isp0", 0xa, 0x10, 0x10, TBTS_CON_ON),
	RT("cam0", 0xa, 0x10, 0x10, TBTS_CON_ON),
	NRT("cam1", 0xa, 0x10),
	RT("cp", 0xc, 0x10, 0x10, TBTS_CON_ON_URGENT),
	NRT("mfc0", 0x4, 0x8),
	NRT("mfc1", 0x4, 0x8),
	NRT("g3d0", 0x4, 0x10),
	NRT("g3d1", 0x4, 0x10),
	NRT("fsys0", 0x4, 0x4),
	NRT("fsys1", 0x4, 0x4),
	NRT("mscl0", 0x4, 0x4),
	NRT("mscl1", 0x4, 0x4),
};

struct exynos8890_bts_reg {
	u16 offset;
	u32 val;
};

/* bts_trex_init(), the same for both CCORE TREX blocks */
static const struct exynos8890_bts_reg exynos8890_bts_trex_init[] = {
	{ 0x000, 0x0b070000 },	/* SCI_CTRL */
	{ 0x010, 0x00200000 },	/* READ_QURGENT */
	{ 0x030, 0x00200000 },	/* WRITE_QURGENT */
	{ 0x050, 0x2a55a954 },	/* VC_NUM0 */
	{ 0x054, 0x00000ca0 },	/* VC_NUM1 */
	{ 0x100, 0x04040404 },	/* TH_IMM0..6 */
	{ 0x104, 0x04040404 },
	{ 0x108, 0x04040404 },
	{ 0x10c, 0x04040404 },
	{ 0x110, 0x04040404 },
	{ 0x114, 0x04040004 },
	{ 0x118, 0x00040404 },
	{ 0x200, 0x02020202 },	/* TH_HIGH0..6 */
	{ 0x204, 0x02020202 },
	{ 0x208, 0x02020202 },
	{ 0x20c, 0x02020202 },
	{ 0x210, 0x02020202 },
	{ 0x214, 0x02020002 },
	{ 0x218, 0x00020202 },
};

static const char * const exynos8890_bts_trex_names[] = {
	"trex-ccore0", "trex-ccore1",
};

struct exynos8890_bts {
	void __iomem *port[ARRAY_SIZE(exynos8890_bts_ports)];
	void __iomem *trex[ARRAY_SIZE(exynos8890_bts_trex_names)];
};

/* bts_settrexqos_mo(), _mo_rt() and _mo_cp() with bypass off */
static void exynos8890_bts_write_port(const struct exynos8890_bts_port *port,
				      void __iomem *base)
{
	writel(0, base + TBTS_CON);
	writel(0, base + TBTS_RCON);
	writel(0, base + TBTS_WCON);
	writel(port->mo, base + TBTS_TKNUPBOUND);
	writel(port->mo, base + TBTS_TKNLOBOUND);
	writel(port->mo, base + TBTS_DEMTH);
	writel(port->mo, base + TBTS_PRMTH);
	writel(port->qos, base + TBTS_DEMQOS);
	writel(port->qos, base + TBTS_DEFQOS);
	writel(port->qos, base + TBTS_PRMQOS);
	if (port->timeout)
		writel(port->timeout, base + TBTS_TIMEOUT);
	writel(TBTS_XCON_MO_BLOCKING, base + TBTS_RCON);
	writel(TBTS_XCON_MO_BLOCKING, base + TBTS_WCON);
	writel(0, base + TBTS_EMERGENTID);
	writel(0, base + TBTS_MASK);
	writel(port->con, base + TBTS_CON);
}

static void exynos8890_bts_write_trex(void __iomem *base)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(exynos8890_bts_trex_init); i++)
		writel(exynos8890_bts_trex_init[i].val,
		       base + exynos8890_bts_trex_init[i].offset);
}

/* Stock order: the CCORE TREX blocks first, then the ports */
static int exynos8890_bts_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct exynos8890_bts *bts;
	u32 before;
	int i;

	bts = devm_kzalloc(dev, sizeof(*bts), GFP_KERNEL);
	if (!bts)
		return -ENOMEM;

	for (i = 0; i < ARRAY_SIZE(bts->trex); i++) {
		bts->trex[i] = devm_platform_ioremap_resource_byname(pdev,
						exynos8890_bts_trex_names[i]);
		if (IS_ERR(bts->trex[i]))
			return PTR_ERR(bts->trex[i]);
	}
	for (i = 0; i < ARRAY_SIZE(bts->port); i++) {
		bts->port[i] = devm_platform_ioremap_resource_byname(pdev,
						exynos8890_bts_ports[i].name);
		if (IS_ERR(bts->port[i]))
			return PTR_ERR(bts->port[i]);
	}
	platform_set_drvdata(pdev, bts);

	for (i = 0; i < ARRAY_SIZE(bts->trex); i++) {
		before = readl(bts->trex[i] + TREX_VC_NUM0);
		exynos8890_bts_write_trex(bts->trex[i]);
		dev_info(dev, "%s programmed: VC_NUM0 %#x -> %#x\n",
			 exynos8890_bts_trex_names[i], before,
			 readl(bts->trex[i] + TREX_VC_NUM0));
	}
	for (i = 0; i < ARRAY_SIZE(bts->port); i++) {
		const struct exynos8890_bts_port *port = &exynos8890_bts_ports[i];
		u32 con = readl(bts->port[i] + TBTS_CON);

		before = readl(bts->port[i] + TBTS_DEFQOS);
		exynos8890_bts_write_port(port, bts->port[i]);
		dev_info(dev, "%s programmed: DEFQOS %#x -> %#x, CON %#x -> %#x\n",
			 port->name, before, readl(bts->port[i] + TBTS_DEFQOS),
			 con, readl(bts->port[i] + TBTS_CON));
	}

	return 0;
}

/* The bus blocks lose their state in system sleep */
static int exynos8890_bts_resume(struct device *dev)
{
	struct exynos8890_bts *bts = dev_get_drvdata(dev);
	int i;

	for (i = 0; i < ARRAY_SIZE(bts->trex); i++)
		exynos8890_bts_write_trex(bts->trex[i]);
	for (i = 0; i < ARRAY_SIZE(bts->port); i++)
		exynos8890_bts_write_port(&exynos8890_bts_ports[i], bts->port[i]);

	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(exynos8890_bts_pm_ops, NULL, exynos8890_bts_resume);

static const struct of_device_id exynos8890_bts_of_match[] = {
	{ .compatible = "samsung,exynos8890-bts" },
	{ }
};

static struct platform_driver exynos8890_bts_driver = {
	.probe = exynos8890_bts_probe,
	.driver = {
		.name = "exynos8890-bts",
		.of_match_table = exynos8890_bts_of_match,
		.pm = pm_sleep_ptr(&exynos8890_bts_pm_ops),
		.suppress_bind_attrs = true,
	},
};
builtin_platform_driver(exynos8890_bts_driver);

/*
 * SCI command token, CAM0 on or off. The device is attached to CAM0; it is
 * runtime suspended at once so that it does not hold the domain on.
 */
struct exynos8890_bts_cam0 {
	void __iomem *sci;
	struct notifier_block nb;
	spinlock_t lock;	/* on and the register agree */
	bool on;
};

static void exynos8890_bts_cam0_write(struct exynos8890_bts_cam0 *cam0)
{
	writel(cam0->on ? SCI_CMDTOKEN_CAM0_ON : SCI_CMDTOKEN_CAM0_OFF,
	       cam0->sci + SCI_CMDTOKEN);
}

static void exynos8890_bts_cam0_set(struct exynos8890_bts_cam0 *cam0, bool on)
{
	spin_lock(&cam0->lock);
	cam0->on = on;
	exynos8890_bts_cam0_write(cam0);
	spin_unlock(&cam0->lock);
}

/* Stock: token lowered before CAM0 goes on, raised after it went off */
static int exynos8890_bts_cam0_notify(struct notifier_block *nb,
				      unsigned long action, void *data)
{
	struct exynos8890_bts_cam0 *cam0 =
		container_of(nb, struct exynos8890_bts_cam0, nb);

	switch (action) {
	case GENPD_NOTIFY_PRE_ON:
	case GENPD_NOTIFY_ON:
		exynos8890_bts_cam0_set(cam0, true);
		break;
	case GENPD_NOTIFY_OFF:
		exynos8890_bts_cam0_set(cam0, false);
		break;
	}

	return NOTIFY_OK;
}

static int exynos8890_bts_cam0_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct exynos8890_bts_cam0 *cam0;
	u32 before;
	int ret;

	cam0 = devm_kzalloc(dev, sizeof(*cam0), GFP_KERNEL);
	if (!cam0)
		return -ENOMEM;

	cam0->sci = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(cam0->sci))
		return PTR_ERR(cam0->sci);
	spin_lock_init(&cam0->lock);
	cam0->nb.notifier_call = exynos8890_bts_cam0_notify;
	platform_set_drvdata(pdev, cam0);

	/*
	 * The platform core powered CAM0 on to attach the device. Active, the
	 * device holds it on until the driver core idles it after probe.
	 */
	ret = devm_pm_runtime_set_active_enabled(dev);
	if (ret)
		return ret;

	before = readl(cam0->sci + SCI_CMDTOKEN);
	exynos8890_bts_cam0_set(cam0, true);
	dev_info(dev, "sci programmed: CMDTOKEN %#x -> %#x (CAM0 on)\n",
		 before, readl(cam0->sci + SCI_CMDTOKEN));

	ret = dev_pm_genpd_add_notifier(dev, &cam0->nb);
	if (ret)
		return dev_err_probe(dev, ret, "no CAM0 notifications\n");

	return 0;
}

/* In case the SCI lost the token in system sleep */
static int exynos8890_bts_cam0_resume(struct device *dev)
{
	struct exynos8890_bts_cam0 *cam0 = dev_get_drvdata(dev);

	spin_lock(&cam0->lock);
	exynos8890_bts_cam0_write(cam0);
	spin_unlock(&cam0->lock);

	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(exynos8890_bts_cam0_pm_ops, NULL,
				exynos8890_bts_cam0_resume);

static const struct of_device_id exynos8890_bts_cam0_of_match[] = {
	{ .compatible = "samsung,exynos8890-bts-cam0" },
	{ }
};

static struct platform_driver exynos8890_bts_cam0_driver = {
	.probe = exynos8890_bts_cam0_probe,
	.driver = {
		.name = "exynos8890-bts-cam0",
		.of_match_table = exynos8890_bts_cam0_of_match,
		.pm = pm_sleep_ptr(&exynos8890_bts_cam0_pm_ops),
		.suppress_bind_attrs = true,
	},
};
builtin_platform_driver(exynos8890_bts_cam0_driver);
