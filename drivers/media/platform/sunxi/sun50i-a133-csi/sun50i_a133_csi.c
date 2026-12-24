// SPDX-License-Identifier: GPL-2.0-only
/*
 * Allwinner A100/A133 camera receiver: MIPI D-PHY, MIPI port and parser
 *
 * The register layout follows the vendor's "sunxi-vin" driver.
 *
 * There is no path to memory yet. The receiver is started through debugfs and
 * counts the frames that arrive.
 */

#include <linux/clk.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/reset.h>
#include <linux/seq_file.h>
#include <linux/spinlock.h>

#include <media/media-device.h>
#include <media/mipi-csi2.h>
#include <media/v4l2-async.h>
#include <media/v4l2-device.h>
#include <media/v4l2-fwnode.h>
#include <media/v4l2-subdev.h>

/* Clock gates of the sub-blocks */
#define CSI_CCU_MODE			0x0000
#define CSI_CCU_MODE_MCSI		BIT(0)
#define CSI_CCU_MODE_POST		BIT(1)
#define CSI_CCU_MODE_GATING_DISABLE	BIT(31)
#define CSI_CCU_PARSER_CLK		0x0004
#define CSI_CCU_PARSER_CLK_PARSER0	BIT(0)
#define CSI_CCU_PARSER_CLK_COMBO0	BIT(8)

#define CSI_TOP_EN			0x0800
#define CSI_TOP_EN_TOP			BIT(0)

/* Parser 0 */
#define CSI_PRS_EN			0x1000
#define CSI_PRS_EN_PRS			BIT(0)
#define CSI_PRS_EN_MODE_MCSI		BIT(1)
#define CSI_PRS_EN_PCLK			BIT(15)
#define CSI_PRS_EN_MCSI			BIT(31)
#define CSI_PRS_MCSI_IF			0x1008
#define CSI_PRS_CAP			0x100c
#define CSI_PRS_CAP_CH0_VIDEO		BIT(1)
#define CSI_PRS_CH0_INFMT		0x1024
#define CSI_PRS_CH0_INFMT_RAW		0
#define CSI_PRS_CH0_HSIZE		0x1028
#define CSI_PRS_CH0_VSIZE		0x102c
#define CSI_PRS_SIZE(len)		((len) << 16)
#define CSI_PRS_CH0_INPUT_SIZE		0x1034

/* D-PHY, common part */
#define CSI_PHY_TOP			0xa000
#define CSI_PHY_TOP_PWDNZ		BIT(0)
#define CSI_PHY_TOP_RSTN		BIT(1)
#define CSI_PHY_TOP_VREF_EN		BIT(2)
#define CSI_PHY_TOP_LVLDO_EN		BIT(3)
#define CSI_PHY_TOP_VREF_0P2(v)		((v) << 8)
#define CSI_PHY_TOP_VREF_0P9(v)		((v) << 10)
#define CSI_PHY_TRESCAL			0xa004
#define CSI_PHY_TRESCAL_AUTO		BIT(0)
#define CSI_PHY_TRESCAL_RESETN		BIT(2)
#define CSI_PHY_TRESCAL_SET(v)		((v) << 4)

/* D-PHY A */
#define CSI_PHY_CTL			0xa100
#define CSI_PHY_CTL_EN			BIT(0)
#define CSI_PHY_CTL_DATA_LANES(m)	((m) << 4)
#define CSI_PHY_CTL_CLK_LANE		BIT(8)
#define CSI_PHY_CTL_LP_PEFI		BIT(12)
#define CSI_PHY_CTL_HS_PEFI(v)		((v) << 16)
#define CSI_PHY_CTL_IBIAS_EN		BIT(26)
#define CSI_PHY_OFSCAL0			0xa108
#define CSI_PHY_OFSCAL0_SOFT		BIT(12)
#define CSI_PHY_OFSCAL1			0xa10c
#define CSI_PHY_OFSCAL1_SET(v)		((v) << 20)
#define CSI_PHY_DESKEW			0xa114
#define CSI_PHY_TERM			0xa120
#define CSI_PHY_HS			0xa124
#define CSI_PHY_S2P			0xa128
#define CSI_PHY_S2P_WIDTH(v)		((v) << 8)
#define CSI_PHY_S2P_DELAY(v)		((v) << 16)
#define CSI_PHY_MIPIRX			0xa12c
#define CSI_PHY_MIPIRX_LP_DATA(m)	((m) << 8)
#define CSI_PHY_MIPIRX_LP_CLK		BIT(12)
#define CSI_PHY_MIPIRX_LP_DEBOUNCE	BIT(16)

/* MIPI port 0 */
#define CSI_PORT_CTL			0xb000
#define CSI_PORT_CTL_EN			BIT(0)
#define CSI_PORT_CTL_LANES(n)		((n) << 8)
#define CSI_PORT_CTL_TWO_PIXELS		BIT(31)
#define CSI_PORT_LANE_MAP		0xb004
#define CSI_PORT_LANE_MAP_1TO1		0x3210
#define CSI_PORT_MIPI_CFG		0xb100
#define CSI_PORT_MIPI_CFG_UNPACK	BIT(0)
#define CSI_PORT_MIPI_DI		0xb108
#define CSI_PORT_MIPI_TRIG		0xb110
#define CSI_PORT_MIPI_TRIG_SYNC		GENMASK(3, 0)
#define CSI_PORT_MIPI_TRIG_IMAGE	GENMASK(19, 17)
/* The next two are not in the vendor's driver, bits found by testing */
#define CSI_PORT_INT_EN			0xb114
#define CSI_PORT_INT_STA		0xb118
#define CSI_PORT_INT_FRAME_START	BIT(2)
#define CSI_PORT_INT_FRAME_END		BIT(3)

#define CSI_MOD_RATE			300000000
#define CSI_MAX_LANES			4

struct a133_csi {
	struct device *dev;
	void __iomem *regs;
	struct clk *bus_clk;
	struct clk *mod_clk;
	struct reset_control *reset;
	int irq;

	struct media_device mdev;
	struct v4l2_device v4l2_dev;
	struct v4l2_async_notifier notifier;
	struct v4l2_subdev *sensor;
	unsigned int sensor_pad;
	unsigned int num_lanes;

	struct mutex lock;	/* starting and stopping, sensor */
	bool streaming;
	struct dentry *debugfs;

	spinlock_t stats_lock;	/* everything below */
	unsigned int frames;
	unsigned int frame_ends;
	ktime_t first;
	ktime_t last;
	u32 size;
};

static void a133_csi_set(struct a133_csi *csi, u32 reg, u32 bits)
{
	writel(readl(csi->regs + reg) | bits, csi->regs + reg);
}

static irqreturn_t a133_csi_irq(int irq, void *data)
{
	struct a133_csi *csi = data;
	ktime_t now = ktime_get();
	u32 status;

	/* The line bits are always set, they have no interrupt enabled */
	status = readl(csi->regs + CSI_PORT_INT_STA) &
		 readl(csi->regs + CSI_PORT_INT_EN);
	if (!status)
		return IRQ_NONE;

	writel(status, csi->regs + CSI_PORT_INT_STA);

	guard(spinlock)(&csi->stats_lock);

	if (status & CSI_PORT_INT_FRAME_START) {
		if (!csi->frames)
			csi->first = now;
		csi->last = now;
		csi->frames++;
	}

	if (status & CSI_PORT_INT_FRAME_END) {
		csi->frame_ends++;
		csi->size = readl(csi->regs + CSI_PRS_CH0_INPUT_SIZE);
	}

	return IRQ_HANDLED;
}

/*
 * Reading or writing a register of a sub-block whose clock is off hangs the
 * whole SoC. Everything that touches registers has to run between these two.
 */
static int a133_csi_power_on(struct a133_csi *csi)
{
	int ret;

	ret = clk_set_rate(csi->mod_clk, CSI_MOD_RATE);
	if (ret)
		return ret;

	ret = reset_control_deassert(csi->reset);
	if (ret)
		return ret;

	ret = clk_prepare_enable(csi->bus_clk);
	if (ret)
		goto err_reset;

	ret = clk_prepare_enable(csi->mod_clk);
	if (ret)
		goto err_bus;

	writel(CSI_CCU_MODE_MCSI | CSI_CCU_MODE_POST, csi->regs + CSI_CCU_MODE);
	writel(CSI_CCU_PARSER_CLK_PARSER0 | CSI_CCU_PARSER_CLK_COMBO0,
	       csi->regs + CSI_CCU_PARSER_CLK);
	a133_csi_set(csi, CSI_TOP_EN, CSI_TOP_EN_TOP);

	return 0;

err_bus:
	clk_disable_unprepare(csi->bus_clk);
err_reset:
	reset_control_assert(csi->reset);
	return ret;
}

static void a133_csi_power_off(struct a133_csi *csi)
{
	clk_disable_unprepare(csi->mod_clk);
	clk_disable_unprepare(csi->bus_clk);
	reset_control_assert(csi->reset);
}

static void a133_csi_phy_start(struct a133_csi *csi)
{
	u32 lanes = GENMASK(csi->num_lanes - 1, 0);
	u32 val;

	val = CSI_PHY_TOP_VREF_0P9(1) | CSI_PHY_TOP_VREF_0P2(2);
	writel(val, csi->regs + CSI_PHY_TOP);
	writel(CSI_PHY_TRESCAL_AUTO | CSI_PHY_TRESCAL_SET(0xe),
	       csi->regs + CSI_PHY_TRESCAL);
	val |= CSI_PHY_TOP_PWDNZ;
	writel(val, csi->regs + CSI_PHY_TOP);
	val |= CSI_PHY_TOP_RSTN;
	writel(val, csi->regs + CSI_PHY_TOP);
	val |= CSI_PHY_TOP_VREF_EN | CSI_PHY_TOP_LVLDO_EN;
	writel(val, csi->regs + CSI_PHY_TOP);
	a133_csi_set(csi, CSI_PHY_TRESCAL, CSI_PHY_TRESCAL_RESETN);

	writel(CSI_PHY_CTL_DATA_LANES(lanes) | CSI_PHY_CTL_CLK_LANE |
	       CSI_PHY_CTL_LP_PEFI | CSI_PHY_CTL_HS_PEFI(4) |
	       CSI_PHY_CTL_IBIAS_EN, csi->regs + CSI_PHY_CTL);
	writel(CSI_PHY_OFSCAL0_SOFT, csi->regs + CSI_PHY_OFSCAL0);
	writel(CSI_PHY_OFSCAL1_SET(0x13), csi->regs + CSI_PHY_OFSCAL1);
	/* The PHY switches termination and high speed mode on its own */
	writel(0, csi->regs + CSI_PHY_DESKEW);
	writel(0, csi->regs + CSI_PHY_TERM);
	writel(0, csi->regs + CSI_PHY_HS);
	writel(CSI_PHY_S2P_WIDTH(3) | CSI_PHY_S2P_DELAY(0x28),
	       csi->regs + CSI_PHY_S2P);
	writel(CSI_PHY_MIPIRX_LP_DATA(lanes) | CSI_PHY_MIPIRX_LP_CLK |
	       CSI_PHY_MIPIRX_LP_DEBOUNCE, csi->regs + CSI_PHY_MIPIRX);
	a133_csi_set(csi, CSI_PHY_CTL, CSI_PHY_CTL_EN);
}

static void a133_csi_port_start(struct a133_csi *csi, u8 data_type)
{
	u32 ctl = CSI_PORT_CTL_LANES(csi->num_lanes) | CSI_PORT_CTL_TWO_PIXELS;

	writel(ctl, csi->regs + CSI_PORT_CTL);
	writel(CSI_PORT_LANE_MAP_1TO1 & GENMASK(4 * csi->num_lanes - 1, 0),
	       csi->regs + CSI_PORT_LANE_MAP);
	writel(CSI_PORT_MIPI_CFG_UNPACK, csi->regs + CSI_PORT_MIPI_CFG);
	writel(data_type, csi->regs + CSI_PORT_MIPI_DI);
	writel(CSI_PORT_MIPI_TRIG_SYNC | CSI_PORT_MIPI_TRIG_IMAGE,
	       csi->regs + CSI_PORT_MIPI_TRIG);
	writel(~0, csi->regs + CSI_PORT_INT_STA);
	writel(CSI_PORT_INT_FRAME_START | CSI_PORT_INT_FRAME_END,
	       csi->regs + CSI_PORT_INT_EN);
	writel(ctl | CSI_PORT_CTL_EN, csi->regs + CSI_PORT_CTL);
}

static void a133_csi_parser_start(struct a133_csi *csi, u32 width, u32 height)
{
	u32 en = CSI_PRS_EN_PCLK | CSI_PRS_EN_PRS | CSI_PRS_EN_MODE_MCSI;

	writel(en, csi->regs + CSI_PRS_EN);
	writel(0, csi->regs + CSI_PRS_MCSI_IF);
	writel(en | CSI_PRS_EN_MCSI, csi->regs + CSI_PRS_EN);
	writel(CSI_PRS_CH0_INFMT_RAW, csi->regs + CSI_PRS_CH0_INFMT);
	writel(CSI_PRS_SIZE(width), csi->regs + CSI_PRS_CH0_HSIZE);
	writel(CSI_PRS_SIZE(height), csi->regs + CSI_PRS_CH0_VSIZE);
	writel(CSI_PRS_CAP_CH0_VIDEO, csi->regs + CSI_PRS_CAP);
}

static void a133_csi_hw_stop(struct a133_csi *csi)
{
	writel(0, csi->regs + CSI_PORT_INT_EN);
	writel(0, csi->regs + CSI_PORT_CTL);
	writel(0, csi->regs + CSI_PHY_CTL);
	writel(0, csi->regs + CSI_PRS_CAP);
	writel(0, csi->regs + CSI_PRS_EN);
	writel(0, csi->regs + CSI_PHY_TOP);
}

static int a133_csi_start(struct a133_csi *csi)
{
	struct v4l2_subdev_format fmt = {
		.which = V4L2_SUBDEV_FORMAT_ACTIVE,
	};
	u8 data_type;
	int ret;

	lockdep_assert_held(&csi->lock);

	if (csi->streaming)
		return 0;
	if (!csi->sensor)
		return -ENODEV;

	fmt.pad = csi->sensor_pad;
	ret = v4l2_subdev_call_state_active(csi->sensor, pad, get_fmt, &fmt);
	if (ret)
		return ret;

	switch (fmt.format.code) {
	case MEDIA_BUS_FMT_SBGGR8_1X8:
		data_type = MIPI_CSI2_DT_RAW8;
		break;
	case MEDIA_BUS_FMT_SBGGR10_1X10:
		data_type = MIPI_CSI2_DT_RAW10;
		break;
	default:
		return -EPIPE;
	}

	ret = a133_csi_power_on(csi);
	if (ret)
		return ret;

	scoped_guard(spinlock_irq, &csi->stats_lock) {
		csi->frames = 0;
		csi->frame_ends = 0;
		csi->size = 0;
	}

	a133_csi_phy_start(csi);
	a133_csi_port_start(csi, data_type);
	a133_csi_parser_start(csi, fmt.format.width, fmt.format.height);
	enable_irq(csi->irq);

	ret = v4l2_subdev_call(csi->sensor, video, s_stream, 1);
	if (ret) {
		dev_err(csi->dev, "failed to start the sensor: %d\n", ret);
		disable_irq(csi->irq);
		a133_csi_hw_stop(csi);
		a133_csi_power_off(csi);
		return ret;
	}

	csi->streaming = true;

	return 0;
}

static void a133_csi_stop(struct a133_csi *csi)
{
	lockdep_assert_held(&csi->lock);

	if (!csi->streaming)
		return;

	v4l2_subdev_call(csi->sensor, video, s_stream, 0);
	/* Waits for a running handler, which needs the clocks */
	disable_irq(csi->irq);
	a133_csi_hw_stop(csi);
	a133_csi_power_off(csi);
	csi->streaming = false;
}

static int a133_csi_stream_get(void *data, u64 *val)
{
	struct a133_csi *csi = data;

	guard(mutex)(&csi->lock);
	*val = csi->streaming;

	return 0;
}

static int a133_csi_stream_set(void *data, u64 val)
{
	struct a133_csi *csi = data;

	guard(mutex)(&csi->lock);
	if (val)
		return a133_csi_start(csi);
	a133_csi_stop(csi);

	return 0;
}
DEFINE_DEBUGFS_ATTRIBUTE(a133_csi_stream_fops, a133_csi_stream_get,
			 a133_csi_stream_set, "%llu\n");

static int a133_csi_status_show(struct seq_file *s, void *unused)
{
	struct a133_csi *csi = s->private;
	unsigned int frames, ends;
	u64 rate = 0;
	s64 us;
	u32 size;

	scoped_guard(spinlock_irq, &csi->stats_lock) {
		frames = csi->frames;
		ends = csi->frame_ends;
		size = csi->size;
		us = ktime_us_delta(csi->last, csi->first);
	}

	if (frames > 1 && us > 0)
		rate = div64_u64((frames - 1) * 100000000ULL, us);

	seq_printf(s, "frames %u\nframe ends %u\nsize %ux%u\n", frames, ends,
		   size & 0xffff, size >> 16);
	seq_printf(s, "rate %llu.%02llu\n", rate / 100, rate % 100);

	return 0;
}
DEFINE_SHOW_ATTRIBUTE(a133_csi_status);

static struct a133_csi *notifier_to_csi(struct v4l2_async_notifier *notifier)
{
	return container_of(notifier, struct a133_csi, notifier);
}

static int a133_csi_bound(struct v4l2_async_notifier *notifier,
			  struct v4l2_subdev *sd,
			  struct v4l2_async_connection *asc)
{
	struct a133_csi *csi = notifier_to_csi(notifier);
	int pad;

	pad = media_entity_get_fwnode_pad(&sd->entity, sd->fwnode,
					  MEDIA_PAD_FL_SOURCE);
	if (pad < 0)
		return pad;

	guard(mutex)(&csi->lock);
	csi->sensor = sd;
	csi->sensor_pad = pad;

	return 0;
}

static void a133_csi_unbind(struct v4l2_async_notifier *notifier,
			    struct v4l2_subdev *sd,
			    struct v4l2_async_connection *asc)
{
	struct a133_csi *csi = notifier_to_csi(notifier);

	guard(mutex)(&csi->lock);
	a133_csi_stop(csi);
	csi->sensor = NULL;
}

static int a133_csi_complete(struct v4l2_async_notifier *notifier)
{
	struct a133_csi *csi = notifier_to_csi(notifier);

	return v4l2_device_register_subdev_nodes(&csi->v4l2_dev);
}

static const struct v4l2_async_notifier_operations a133_csi_notifier_ops = {
	.bound = a133_csi_bound,
	.unbind = a133_csi_unbind,
	.complete = a133_csi_complete,
};

static int a133_csi_parse_endpoint(struct a133_csi *csi)
{
	struct v4l2_fwnode_endpoint vep = {
		.bus_type = V4L2_MBUS_CSI2_DPHY,
	};
	struct v4l2_async_connection *asc;
	struct fwnode_handle *ep;
	unsigned int i;
	int ret;

	ep = fwnode_graph_get_endpoint_by_id(dev_fwnode(csi->dev), 0, 0, 0);
	if (!ep)
		return dev_err_probe(csi->dev, -ENODEV, "no endpoint\n");

	ret = v4l2_fwnode_endpoint_parse(ep, &vep);
	if (ret)
		goto out;

	csi->num_lanes = vep.bus.mipi_csi2.num_data_lanes;
	if (!csi->num_lanes || csi->num_lanes > CSI_MAX_LANES) {
		ret = -EINVAL;
		goto out;
	}

	for (i = 0; i < csi->num_lanes; i++) {
		if (vep.bus.mipi_csi2.data_lanes[i] != i + 1) {
			dev_err(csi->dev, "lanes can't be reordered\n");
			ret = -EINVAL;
			goto out;
		}
	}

	asc = v4l2_async_nf_add_fwnode_remote(&csi->notifier, ep,
					      struct v4l2_async_connection);
	ret = PTR_ERR_OR_ZERO(asc);
out:
	fwnode_handle_put(ep);
	return ret;
}

static int a133_csi_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct a133_csi *csi;
	int ret;

	csi = devm_kzalloc(dev, sizeof(*csi), GFP_KERNEL);
	if (!csi)
		return -ENOMEM;

	csi->dev = dev;
	platform_set_drvdata(pdev, csi);
	spin_lock_init(&csi->stats_lock);
	ret = devm_mutex_init(dev, &csi->lock);
	if (ret)
		return ret;

	csi->regs = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(csi->regs))
		return PTR_ERR(csi->regs);

	csi->bus_clk = devm_clk_get(dev, "bus");
	if (IS_ERR(csi->bus_clk))
		return dev_err_probe(dev, PTR_ERR(csi->bus_clk), "no bus clock\n");

	csi->mod_clk = devm_clk_get(dev, "mod");
	if (IS_ERR(csi->mod_clk))
		return dev_err_probe(dev, PTR_ERR(csi->mod_clk), "no module clock\n");

	csi->reset = devm_reset_control_get_exclusive(dev, NULL);
	if (IS_ERR(csi->reset))
		return dev_err_probe(dev, PTR_ERR(csi->reset), "no reset\n");

	csi->irq = platform_get_irq(pdev, 0);
	if (csi->irq < 0)
		return csi->irq;

	/* The handler reads registers, so it may only run while streaming */
	ret = devm_request_irq(dev, csi->irq, a133_csi_irq, IRQF_NO_AUTOEN,
			       dev_name(dev), csi);
	if (ret)
		return ret;

	csi->mdev.dev = dev;
	strscpy(csi->mdev.model, "Allwinner A133 CSI", sizeof(csi->mdev.model));
	media_device_init(&csi->mdev);
	csi->v4l2_dev.mdev = &csi->mdev;

	ret = v4l2_device_register(dev, &csi->v4l2_dev);
	if (ret)
		goto err_mdev;

	v4l2_async_nf_init(&csi->notifier, &csi->v4l2_dev);
	csi->notifier.ops = &a133_csi_notifier_ops;

	ret = a133_csi_parse_endpoint(csi);
	if (ret)
		goto err_nf;

	ret = media_device_register(&csi->mdev);
	if (ret)
		goto err_nf;

	ret = v4l2_async_nf_register(&csi->notifier);
	if (ret)
		goto err_media;

	csi->debugfs = debugfs_create_dir(dev_name(dev), NULL);
	debugfs_create_file_unsafe("stream", 0600, csi->debugfs, csi,
				   &a133_csi_stream_fops);
	debugfs_create_file("status", 0400, csi->debugfs, csi,
			    &a133_csi_status_fops);

	return 0;

err_media:
	media_device_unregister(&csi->mdev);
err_nf:
	v4l2_async_nf_cleanup(&csi->notifier);
	v4l2_device_unregister(&csi->v4l2_dev);
err_mdev:
	media_device_cleanup(&csi->mdev);
	return ret;
}

static void a133_csi_remove(struct platform_device *pdev)
{
	struct a133_csi *csi = platform_get_drvdata(pdev);

	debugfs_remove_recursive(csi->debugfs);
	/* Unbinds the sensor, which stops the stream */
	v4l2_async_nf_unregister(&csi->notifier);
	v4l2_async_nf_cleanup(&csi->notifier);
	media_device_unregister(&csi->mdev);
	v4l2_device_unregister(&csi->v4l2_dev);
	media_device_cleanup(&csi->mdev);
}

static int a133_csi_suspend(struct device *dev)
{
	struct a133_csi *csi = dev_get_drvdata(dev);

	guard(mutex)(&csi->lock);
	a133_csi_stop(csi);

	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(a133_csi_pm_ops, a133_csi_suspend, NULL);

static const struct of_device_id a133_csi_of_match[] = {
	{ .compatible = "allwinner,sun50i-a133-csi" },
	{ }
};
MODULE_DEVICE_TABLE(of, a133_csi_of_match);

static struct platform_driver a133_csi_driver = {
	.probe = a133_csi_probe,
	.remove = a133_csi_remove,
	.driver = {
		.name = "sun50i-a133-csi",
		.of_match_table = a133_csi_of_match,
		.pm = pm_sleep_ptr(&a133_csi_pm_ops),
	},
};
module_platform_driver(a133_csi_driver);

MODULE_DESCRIPTION("Allwinner A133 MIPI camera receiver");
MODULE_LICENSE("GPL");
