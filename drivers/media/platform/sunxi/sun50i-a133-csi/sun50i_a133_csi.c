// SPDX-License-Identifier: GPL-2.0-only
/*
 * Allwinner A100/A133 camera interface
 *
 * The register layout follows the vendor's "sunxi-vin" driver.
 *
 * A frame takes this way:
 *
 *   MIPI D-PHY -> MIPI port -> parser -> ISP -> scaler (VIPP) -> DMA
 *
 * Raw pictures pass the ISP and the scaler unchanged. Both only need their
 * clocks for that, so this driver doesn't use their registers.
 *
 * There are two inputs with a PHY, port and parser each. They share the rest of
 * the way here, so only one can run at a time. Each has its own video device.
 */

#include <linux/clk.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/list.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/property.h>
#include <linux/reset.h>
#include <linux/spinlock.h>

#include <media/media-device.h>
#include <media/mipi-csi2.h>
#include <media/v4l2-async.h>
#include <media/v4l2-common.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-dev.h>
#include <media/v4l2-device.h>
#include <media/v4l2-event.h>
#include <media/v4l2-fh.h>
#include <media/v4l2-fwnode.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-subdev.h>
#include <media/videobuf2-dma-contig.h>
#include <media/videobuf2-v4l2.h>

/* Clock gates of the sub-blocks */
#define CSI_CCU_MODE			0x0000
#define CSI_CCU_MODE_MCSI		BIT(0)
#define CSI_CCU_MODE_POST		BIT(1)
#define CSI_CCU_PARSER_CLK		0x0004
#define CSI_CCU_PARSER_CLK_PARSER(i)	BIT(i)
#define CSI_CCU_PARSER_CLK_COMBO0	BIT(8)

#define CSI_CCU_ISP_CLK			0x0008
#define CSI_CCU_ISP_CLK_ISP0		BIT(0)
#define CSI_CCU_ISP_CLK_BRIDGE0		BIT(4)
#define CSI_CCU_POST_CLK		0x000c
#define CSI_CCU_POST_CLK_DMA0		BIT(0)
#define CSI_CCU_POST_CLK_VIPP0		BIT(8)
#define CSI_CCU_POST_CLK_POST0		BIT(16)

#define CSI_TOP_EN			0x0800
#define CSI_TOP_EN_TOP			BIT(0)
#define CSI_TOP_EN_ISP_BRIDGE		BIT(3)
#define CSI_TOP_ISP0_INPUT0		0x0830
#define CSI_TOP_ISP0_INPUT0_PARSER(i)	((i) * 4)
#define CSI_TOP_VIPP0_INPUT		0x08a0
#define CSI_TOP_MBUS_REQ_MAX		0x08f0
#define CSI_TOP_MBUS_REQ_MAX_ALL	0x0f0f0f

/* Parser, 0x1000 between the two */
#define CSI_PRS_EN(i)			(0x1000 + (i) * 0x1000)
#define CSI_PRS_EN_PRS			BIT(0)
#define CSI_PRS_EN_MODE_MCSI		BIT(1)
#define CSI_PRS_EN_PCLK			BIT(15)
#define CSI_PRS_EN_MCSI			BIT(31)
#define CSI_PRS_MCSI_IF(i)			(0x1008 + (i) * 0x1000)
#define CSI_PRS_CAP(i)			(0x100c + (i) * 0x1000)
#define CSI_PRS_CAP_CH0_VIDEO		BIT(1)
#define CSI_PRS_CH0_INFMT(i)		(0x1024 + (i) * 0x1000)
#define CSI_PRS_CH0_INFMT_RAW		0
#define CSI_PRS_CH0_HSIZE(i)		(0x1028 + (i) * 0x1000)
#define CSI_PRS_CH0_VSIZE(i)		(0x102c + (i) * 0x1000)
#define CSI_PRS_SIZE(len)		((len) << 16)

/* DMA 0 */
#define CSI_DMA_EN			0x9000
#define CSI_DMA_EN_TOP			BIT(0)
#define CSI_DMA_EN_DMA			BIT(4)
#define CSI_DMA_EN_FRAME_COUNT		BIT(5)
#define CSI_DMA_CFG			0x9004
#define CSI_DMA_CFG_FIELD_EITHER	(2 << 10)
#define CSI_DMA_CFG_FMT(v)		((v) << 16)
#define CSI_DMA_HSIZE			0x9010
#define CSI_DMA_VSIZE			0x9014
#define CSI_DMA_SIZE(len)		((len) << 16)
#define CSI_DMA_BUF0			0x9020
#define CSI_DMA_ADDR(addr)		((u32)((addr) >> 2))
#define CSI_DMA_BUF_LEN			0x9038
#define CSI_DMA_FLIP_SIZE		0x903c
#define CSI_DMA_INT_EN			0x9050
#define CSI_DMA_INT_STA			0x9054
#define CSI_DMA_INT_FRAME_DONE		BIT(1)
#define CSI_DMA_INT_FIFO_OVERFLOW	GENMASK(4, 2)
#define CSI_DMA_INT_HBLANK_OVERFLOW	BIT(6)
#define CSI_DMA_INT_VSYNC		BIT(7)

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

/* D-PHY A, 0x100 before B */
#define CSI_PHY_CTL(i)			(0xa100 + (i) * 0x100)
#define CSI_PHY_CTL_EN			BIT(0)
#define CSI_PHY_CTL_DATA_LANES(m)	((m) << 4)
#define CSI_PHY_CTL_CLK_LANE		BIT(8)
#define CSI_PHY_CTL_LP_PEFI		BIT(12)
#define CSI_PHY_CTL_HS_PEFI(v)		((v) << 16)
#define CSI_PHY_CTL_IBIAS_EN		BIT(26)
#define CSI_PHY_OFSCAL0(i)			(0xa108 + (i) * 0x100)
#define CSI_PHY_OFSCAL0_SOFT		BIT(12)
#define CSI_PHY_OFSCAL1(i)			(0xa10c + (i) * 0x100)
#define CSI_PHY_OFSCAL1_SET(v)		((v) << 20)
#define CSI_PHY_DESKEW(i)			(0xa114 + (i) * 0x100)
#define CSI_PHY_TERM(i)			(0xa120 + (i) * 0x100)
#define CSI_PHY_HS(i)			(0xa124 + (i) * 0x100)
#define CSI_PHY_S2P(i)			(0xa128 + (i) * 0x100)
#define CSI_PHY_S2P_WIDTH(v)		((v) << 8)
#define CSI_PHY_S2P_DELAY(v)		((v) << 16)
#define CSI_PHY_MIPIRX(i)			(0xa12c + (i) * 0x100)
#define CSI_PHY_MIPIRX_LP_DATA(m)	((m) << 8)
#define CSI_PHY_MIPIRX_LP_CLK		BIT(12)
#define CSI_PHY_MIPIRX_LP_DEBOUNCE	BIT(16)

/* MIPI port, 0x400 between the two */
#define CSI_PORT_CTL(i)			(0xb000 + (i) * 0x400)
#define CSI_PORT_CTL_EN			BIT(0)
#define CSI_PORT_CTL_LANES(n)		((n) << 8)
#define CSI_PORT_CTL_TWO_PIXELS		BIT(31)
#define CSI_PORT_LANE_MAP(i)		(0xb004 + (i) * 0x400)
#define CSI_PORT_LANE_MAP_PHY(i)	((i) ? 0x7654 : 0x3210)
#define CSI_PORT_MIPI_CFG(i)		(0xb100 + (i) * 0x400)
#define CSI_PORT_MIPI_CFG_UNPACK	BIT(0)
#define CSI_PORT_MIPI_DI(i)		(0xb108 + (i) * 0x400)
#define CSI_PORT_MIPI_TRIG(i)		(0xb110 + (i) * 0x400)
#define CSI_PORT_MIPI_TRIG_SYNC		GENMASK(3, 0)
#define CSI_PORT_MIPI_TRIG_IMAGE	GENMASK(19, 17)

#define CSI_MOD_RATE			300000000
#define CSI_MAX_LANES			4
#define CSI_NUM_INPUTS			2

struct a133_csi_format {
	u32 pixelformat;
	u32 code;
	u8 data_type;
	u8 dma_format;
	u8 bytes_per_pixel;
};

/*
 * The DMA format has to fit the data: with 10 bit data, the 8 bit one also writes
 * 16 bits per pixel, twice as much as the buffer can hold.
 */
static const struct a133_csi_format a133_csi_formats[] = {
	{ V4L2_PIX_FMT_SBGGR8, MEDIA_BUS_FMT_SBGGR8_1X8, MIPI_CSI2_DT_RAW8, 0, 1 },
	{ V4L2_PIX_FMT_SBGGR10, MEDIA_BUS_FMT_SBGGR10_1X10, MIPI_CSI2_DT_RAW10, 1, 2 },
	{ V4L2_PIX_FMT_SGBRG10, MEDIA_BUS_FMT_SGBRG10_1X10, MIPI_CSI2_DT_RAW10, 1, 2 },
	{ V4L2_PIX_FMT_SGRBG10, MEDIA_BUS_FMT_SGRBG10_1X10, MIPI_CSI2_DT_RAW10, 1, 2 },
	{ V4L2_PIX_FMT_SRGGB10, MEDIA_BUS_FMT_SRGGB10_1X10, MIPI_CSI2_DT_RAW10, 1, 2 },
};

struct a133_csi_buffer {
	struct vb2_v4l2_buffer vb;
	struct list_head list;
};

struct a133_csi;

struct a133_csi_input {
	struct a133_csi *csi;
	unsigned int index;

	struct video_device *vdev;
	struct media_pad pad;
	struct vb2_queue queue;
	struct list_head buffers;	/* protected by csi->buf_lock */
	struct v4l2_subdev *sensor;
	unsigned int sensor_pad;
	unsigned int num_lanes;		/* 0: not used */

	struct v4l2_ctrl_handler ctrls;	/* those of the sensor, and the focus */
	struct v4l2_subdev *lens;	/* while streaming, if there is one */

	const struct a133_csi_format *fmt;
	struct v4l2_pix_format pix;
};

struct a133_csi_connection {
	struct v4l2_async_connection base;
	struct a133_csi_input *input;
};

struct a133_csi {
	struct device *dev;
	void __iomem *regs;
	struct clk *bus_clk;
	struct clk *mod_clk;
	struct clk *isp_clk;
	struct clk *ram_clk;
	struct reset_control *reset;
	int irq;

	struct media_device mdev;
	struct v4l2_device v4l2_dev;
	struct v4l2_async_notifier notifier;
	struct a133_csi_input inputs[CSI_NUM_INPUTS];

	struct mutex lock;		/* video devices and queues */
	struct a133_csi_input *cur;	/* the one that is streaming */
	bool running;

	spinlock_t buf_lock;		/* everything below */
	struct a133_csi_buffer *active;	/* being written */
	struct a133_csi_buffer *next;	/* in the address register */
	unsigned int sequence;
};

static void a133_csi_set(struct a133_csi *csi, u32 reg, u32 bits)
{
	writel(readl(csi->regs + reg) | bits, csi->regs + reg);
}

static void a133_csi_set_next(struct a133_csi *csi, struct a133_csi_buffer *buf)
{
	dma_addr_t addr = vb2_dma_contig_plane_dma_addr(&buf->vb.vb2_buf, 0);

	lockdep_assert_held(&csi->buf_lock);

	csi->next = buf;
	writel(CSI_DMA_ADDR(addr), csi->regs + CSI_DMA_BUF0);
}

static irqreturn_t a133_csi_irq(int irq, void *data)
{
	struct a133_csi *csi = data;
	u64 now = ktime_get_ns();
	u32 status;

	status = readl(csi->regs + CSI_DMA_INT_STA) &
		 readl(csi->regs + CSI_DMA_INT_EN);
	if (!status)
		return IRQ_NONE;

	writel(status, csi->regs + CSI_DMA_INT_STA);

	guard(spinlock)(&csi->buf_lock);

	if (status & (CSI_DMA_INT_FIFO_OVERFLOW | CSI_DMA_INT_HBLANK_OVERFLOW))
		dev_warn_ratelimited(csi->dev, "overflow, status %#x\n", status);

	/* If both are pending, the end belongs to the previous frame */
	if (status & CSI_DMA_INT_FRAME_DONE) {
		struct a133_csi_buffer *buf = csi->active;

		/* Without a new buffer, the next frame overwrites this one */
		if (buf && buf != csi->next) {
			buf->vb.vb2_buf.timestamp = now;
			buf->vb.sequence = csi->sequence - 1;
			buf->vb.field = V4L2_FIELD_NONE;
			vb2_set_plane_payload(&buf->vb.vb2_buf, 0,
					      csi->cur->pix.sizeimage);
			vb2_buffer_done(&buf->vb.vb2_buf, VB2_BUF_STATE_DONE);
			csi->active = NULL;
		}
	}

	/* The hardware has just taken over the address for this frame */
	if (status & CSI_DMA_INT_VSYNC) {
		struct a133_csi_buffer *buf;

		/* The end of the last frame was missed: use its buffer again */
		if (csi->active && csi->active != csi->next)
			list_add_tail(&csi->active->list,
				      &csi->cur->buffers);

		csi->sequence++;
		csi->active = csi->next;

		buf = list_first_entry_or_null(&csi->cur->buffers,
					       struct a133_csi_buffer, list);
		if (buf) {
			list_del(&buf->list);
			a133_csi_set_next(csi, buf);
		}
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

	ret = clk_set_rate(csi->isp_clk, CSI_MOD_RATE);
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

	ret = clk_prepare_enable(csi->isp_clk);
	if (ret)
		goto err_mod;

	ret = clk_prepare_enable(csi->ram_clk);
	if (ret)
		goto err_isp;

	writel(CSI_CCU_MODE_MCSI | CSI_CCU_MODE_POST, csi->regs + CSI_CCU_MODE);
	writel(CSI_CCU_PARSER_CLK_PARSER(csi->cur->index) |
	       CSI_CCU_PARSER_CLK_COMBO0, csi->regs + CSI_CCU_PARSER_CLK);
	writel(CSI_CCU_ISP_CLK_ISP0 | CSI_CCU_ISP_CLK_BRIDGE0,
	       csi->regs + CSI_CCU_ISP_CLK);
	writel(CSI_CCU_POST_CLK_DMA0 | CSI_CCU_POST_CLK_VIPP0 |
	       CSI_CCU_POST_CLK_POST0, csi->regs + CSI_CCU_POST_CLK);

	/* Parser to ISP 0 to scaler 0, which always feeds DMA 0 */
	writel(CSI_TOP_EN_TOP | CSI_TOP_EN_ISP_BRIDGE, csi->regs + CSI_TOP_EN);
	writel(CSI_TOP_ISP0_INPUT0_PARSER(csi->cur->index),
	       csi->regs + CSI_TOP_ISP0_INPUT0);
	writel(0, csi->regs + CSI_TOP_VIPP0_INPUT);
	writel(CSI_TOP_MBUS_REQ_MAX_ALL, csi->regs + CSI_TOP_MBUS_REQ_MAX);

	return 0;

err_isp:
	clk_disable_unprepare(csi->isp_clk);
err_mod:
	clk_disable_unprepare(csi->mod_clk);
err_bus:
	clk_disable_unprepare(csi->bus_clk);
err_reset:
	reset_control_assert(csi->reset);
	return ret;
}

static void a133_csi_power_off(struct a133_csi *csi)
{
	clk_disable_unprepare(csi->ram_clk);
	clk_disable_unprepare(csi->isp_clk);
	clk_disable_unprepare(csi->mod_clk);
	clk_disable_unprepare(csi->bus_clk);
	reset_control_assert(csi->reset);
}

static void a133_csi_phy_start(struct a133_csi *csi)
{
	u32 lanes = GENMASK(csi->cur->num_lanes - 1, 0);
	unsigned int i = csi->cur->index;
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
	       CSI_PHY_CTL_IBIAS_EN, csi->regs + CSI_PHY_CTL(i));
	writel(CSI_PHY_OFSCAL0_SOFT, csi->regs + CSI_PHY_OFSCAL0(i));
	writel(CSI_PHY_OFSCAL1_SET(0x13), csi->regs + CSI_PHY_OFSCAL1(i));
	/* The PHY switches termination and high speed mode on its own */
	writel(0, csi->regs + CSI_PHY_DESKEW(i));
	writel(0, csi->regs + CSI_PHY_TERM(i));
	writel(0, csi->regs + CSI_PHY_HS(i));
	writel(CSI_PHY_S2P_WIDTH(3) | CSI_PHY_S2P_DELAY(0x28),
	       csi->regs + CSI_PHY_S2P(i));
	writel(CSI_PHY_MIPIRX_LP_DATA(lanes) | CSI_PHY_MIPIRX_LP_CLK |
	       CSI_PHY_MIPIRX_LP_DEBOUNCE, csi->regs + CSI_PHY_MIPIRX(i));
	a133_csi_set(csi, CSI_PHY_CTL(i), CSI_PHY_CTL_EN);
}

static void a133_csi_port_start(struct a133_csi *csi)
{
	struct a133_csi_input *input = csi->cur;
	unsigned int i = input->index;
	u32 ctl = CSI_PORT_CTL_LANES(input->num_lanes) | CSI_PORT_CTL_TWO_PIXELS;

	writel(ctl, csi->regs + CSI_PORT_CTL(i));
	writel(CSI_PORT_LANE_MAP_PHY(i) & GENMASK(4 * input->num_lanes - 1, 0),
	       csi->regs + CSI_PORT_LANE_MAP(i));
	writel(CSI_PORT_MIPI_CFG_UNPACK, csi->regs + CSI_PORT_MIPI_CFG(i));
	writel(input->fmt->data_type, csi->regs + CSI_PORT_MIPI_DI(i));
	writel(CSI_PORT_MIPI_TRIG_SYNC | CSI_PORT_MIPI_TRIG_IMAGE,
	       csi->regs + CSI_PORT_MIPI_TRIG(i));
	writel(ctl | CSI_PORT_CTL_EN, csi->regs + CSI_PORT_CTL(i));
}

static void a133_csi_parser_start(struct a133_csi *csi)
{
	struct a133_csi_input *input = csi->cur;
	unsigned int i = input->index;
	u32 en = CSI_PRS_EN_PCLK | CSI_PRS_EN_PRS | CSI_PRS_EN_MODE_MCSI;

	writel(en, csi->regs + CSI_PRS_EN(i));
	writel(0, csi->regs + CSI_PRS_MCSI_IF(i));
	writel(en | CSI_PRS_EN_MCSI, csi->regs + CSI_PRS_EN(i));
	writel(CSI_PRS_CH0_INFMT_RAW, csi->regs + CSI_PRS_CH0_INFMT(i));
	writel(CSI_PRS_SIZE(input->pix.width), csi->regs + CSI_PRS_CH0_HSIZE(i));
	writel(CSI_PRS_SIZE(input->pix.height), csi->regs + CSI_PRS_CH0_VSIZE(i));
	writel(CSI_PRS_CAP_CH0_VIDEO, csi->regs + CSI_PRS_CAP(i));
}

static void a133_csi_dma_start(struct a133_csi *csi)
{
	struct a133_csi_input *input = csi->cur;
	u32 irqs = CSI_DMA_INT_FRAME_DONE | CSI_DMA_INT_FIFO_OVERFLOW |
		   CSI_DMA_INT_HBLANK_OVERFLOW | CSI_DMA_INT_VSYNC;
	u32 en = CSI_DMA_EN_DMA | CSI_DMA_EN_FRAME_COUNT;

	writel(CSI_DMA_CFG_FIELD_EITHER | CSI_DMA_CFG_FMT(input->fmt->dma_format),
	       csi->regs + CSI_DMA_CFG);
	writel(CSI_DMA_SIZE(input->pix.width), csi->regs + CSI_DMA_HSIZE);
	writel(CSI_DMA_SIZE(input->pix.height), csi->regs + CSI_DMA_VSIZE);
	writel(input->pix.bytesperline | input->pix.bytesperline << 16,
	       csi->regs + CSI_DMA_BUF_LEN);
	writel(input->pix.width | input->pix.height << 16,
	       csi->regs + CSI_DMA_FLIP_SIZE);
	writel(en, csi->regs + CSI_DMA_EN);

	scoped_guard(spinlock_irq, &csi->buf_lock) {
		struct a133_csi_buffer *buf;

		/* vb2 doesn't start with less than min_queued_buffers */
		buf = list_first_entry(&input->buffers, struct a133_csi_buffer,
				       list);
		list_del(&buf->list);
		csi->active = NULL;
		a133_csi_set_next(csi, buf);
	}

	writel(en | CSI_DMA_EN_TOP, csi->regs + CSI_DMA_EN);
	writel(~0, csi->regs + CSI_DMA_INT_STA);
	writel(irqs, csi->regs + CSI_DMA_INT_EN);
}

/* Stop the hardware and put the buffers it had back in front of the queue */
static void a133_csi_hw_stop(struct a133_csi *csi)
{
	struct a133_csi_input *input = csi->cur;
	unsigned int i = input->index;

	/* Waits for a running handler, which needs the clocks */
	disable_irq(csi->irq);

	writel(0, csi->regs + CSI_PRS_CAP(i));
	writel(0, csi->regs + CSI_PRS_EN(i));
	writel(0, csi->regs + CSI_PORT_CTL(i));
	writel(0, csi->regs + CSI_PHY_CTL(i));
	writel(0, csi->regs + CSI_PHY_TOP);
	writel(0, csi->regs + CSI_DMA_INT_EN);
	writel(0, csi->regs + CSI_DMA_EN);
	a133_csi_power_off(csi);

	guard(spinlock_irq)(&csi->buf_lock);
	if (csi->next)
		list_add(&csi->next->list, &input->buffers);
	if (csi->active && csi->active != csi->next)
		list_add(&csi->active->list, &input->buffers);
	csi->next = NULL;
	csi->active = NULL;
}

/*
 * Focus motor
 *
 * Programs that only know the video device can use the motor through a control
 * of it. The motor has power while the camera is streaming.
 */

static void a133_csi_lens_start(struct a133_csi_input *input)
{
	struct media_link *link;

	list_for_each_entry(link, &input->sensor->entity.links, list) {
		struct media_entity *entity;

		if ((link->flags & MEDIA_LNK_FL_LINK_TYPE) !=
		    MEDIA_LNK_FL_ANCILLARY_LINK)
			continue;

		entity = gobj_to_entity(link->gobj1);
		if (entity->function != MEDIA_ENT_F_LENS)
			continue;

		input->lens = media_entity_to_v4l2_subdev(entity);
		break;
	}

	/* Pictures are possible without it */
	if (input->lens && pm_runtime_resume_and_get(input->lens->dev) < 0)
		input->lens = NULL;
}

static void a133_csi_lens_stop(struct a133_csi_input *input)
{
	if (input->lens)
		pm_runtime_put(input->lens->dev);
	input->lens = NULL;
}

static int a133_csi_s_ctrl(struct v4l2_ctrl *ctrl)
{
	struct a133_csi_input *input =
		container_of(ctrl->handler, struct a133_csi_input, ctrls);
	struct v4l2_ctrl *focus;

	if (ctrl->id != V4L2_CID_FOCUS_ABSOLUTE)
		return -EINVAL;

	if (!input->lens)
		return 0;

	focus = v4l2_ctrl_find(input->lens->ctrl_handler, ctrl->id);

	return focus ? v4l2_ctrl_s_ctrl(focus, ctrl->val) : -EINVAL;
}

static const struct v4l2_ctrl_ops a133_csi_ctrl_ops = {
	.s_ctrl = a133_csi_s_ctrl,
};

static int a133_csi_init_controls(struct a133_csi_input *input)
{
	struct v4l2_ctrl_handler *ctrls = &input->ctrls;
	struct v4l2_ctrl *focus;

	v4l2_ctrl_handler_init(ctrls, 1);

	if (device_property_present(input->sensor->dev, "lens-focus")) {
		focus = v4l2_ctrl_new_std(ctrls, &a133_csi_ctrl_ops,
					  V4L2_CID_FOCUS_ABSOLUTE,
					  0, 1023, 1, 0);
		/* Somebody else may have moved it */
		if (focus)
			focus->flags |= V4L2_CTRL_FLAG_EXECUTE_ON_WRITE;
	}

	v4l2_ctrl_add_handler(ctrls, input->sensor->ctrl_handler, NULL, true);
	if (ctrls->error) {
		int ret = ctrls->error;

		v4l2_ctrl_handler_free(ctrls);
		return ret;
	}

	return 0;
}

static int a133_csi_start(struct a133_csi *csi)
{
	int ret;

	ret = a133_csi_power_on(csi);
	if (ret)
		return ret;

	a133_csi_phy_start(csi);
	a133_csi_port_start(csi);
	a133_csi_dma_start(csi);
	a133_csi_parser_start(csi);
	enable_irq(csi->irq);

	ret = v4l2_subdev_call(csi->cur->sensor, video, s_stream, 1);
	if (ret) {
		dev_err(csi->dev, "failed to start the sensor: %d\n", ret);
		a133_csi_hw_stop(csi);
		return ret;
	}

	a133_csi_lens_start(csi->cur);
	csi->running = true;

	return 0;
}

static void a133_csi_stop(struct a133_csi *csi)
{
	if (!csi->running)
		return;

	a133_csi_lens_stop(csi->cur);
	v4l2_subdev_call(csi->cur->sensor, video, s_stream, 0);
	a133_csi_hw_stop(csi);
	csi->running = false;
}

/* Buffer queue */

static int a133_csi_queue_setup(struct vb2_queue *vq, unsigned int *num_buffers,
				unsigned int *num_planes, unsigned int sizes[],
				struct device *alloc_devs[])
{
	struct a133_csi_input *input = vb2_get_drv_priv(vq);

	if (*num_planes)
		return sizes[0] < input->pix.sizeimage ? -EINVAL : 0;

	*num_planes = 1;
	sizes[0] = input->pix.sizeimage;

	return 0;
}

static int a133_csi_buf_prepare(struct vb2_buffer *vb)
{
	struct a133_csi_input *input = vb2_get_drv_priv(vb->vb2_queue);

	if (vb2_plane_size(vb, 0) < input->pix.sizeimage)
		return -EINVAL;

	return 0;
}

static struct a133_csi_buffer *vb_to_buffer(struct vb2_buffer *vb)
{
	return container_of(to_vb2_v4l2_buffer(vb), struct a133_csi_buffer, vb);
}

static void a133_csi_buf_queue(struct vb2_buffer *vb)
{
	struct a133_csi_input *input = vb2_get_drv_priv(vb->vb2_queue);

	guard(spinlock_irqsave)(&input->csi->buf_lock);
	list_add_tail(&vb_to_buffer(vb)->list, &input->buffers);
}

static void a133_csi_return_buffers(struct a133_csi_input *input,
				    enum vb2_buffer_state state)
{
	struct a133_csi_buffer *buf, *tmp;

	guard(spinlock_irq)(&input->csi->buf_lock);
	list_for_each_entry_safe(buf, tmp, &input->buffers, list) {
		list_del(&buf->list);
		vb2_buffer_done(&buf->vb.vb2_buf, state);
	}
}

static int a133_csi_start_streaming(struct vb2_queue *vq, unsigned int count)
{
	struct a133_csi_input *input = vb2_get_drv_priv(vq);
	struct a133_csi *csi = input->csi;
	int ret;

	if (csi->cur) {
		ret = -EBUSY;
		goto err_buffers;
	}

	ret = video_device_pipeline_alloc_start(input->vdev);
	if (ret)
		goto err_buffers;

	csi->cur = input;
	csi->sequence = 0;
	ret = a133_csi_start(csi);
	if (ret)
		goto err_pipeline;

	return 0;

err_pipeline:
	csi->cur = NULL;
	video_device_pipeline_stop(input->vdev);
err_buffers:
	a133_csi_return_buffers(input, VB2_BUF_STATE_QUEUED);
	return ret;
}

static void a133_csi_stop_streaming(struct vb2_queue *vq)
{
	struct a133_csi_input *input = vb2_get_drv_priv(vq);

	a133_csi_stop(input->csi);
	input->csi->cur = NULL;
	video_device_pipeline_stop(input->vdev);
	a133_csi_return_buffers(input, VB2_BUF_STATE_ERROR);
}

static const struct vb2_ops a133_csi_vb2_ops = {
	.queue_setup = a133_csi_queue_setup,
	.buf_prepare = a133_csi_buf_prepare,
	.buf_queue = a133_csi_buf_queue,
	.start_streaming = a133_csi_start_streaming,
	.stop_streaming = a133_csi_stop_streaming,
};

/* Video device: the sensor decides about sizes, so ask it */

static bool a133_csi_sensor_has(struct a133_csi_input *input, u32 code)
{
	struct v4l2_subdev_mbus_code_enum mce = {
		.which = V4L2_SUBDEV_FORMAT_ACTIVE,
		.pad = input->sensor_pad,
	};

	while (!v4l2_subdev_call_state_active(input->sensor, pad,
					      enum_mbus_code, &mce)) {
		if (mce.code == code)
			return true;
		mce.index++;
	}

	return false;
}

/* The format with this number, of those the sensor can deliver */
static const struct a133_csi_format *
a133_csi_get_format(struct a133_csi_input *input, unsigned int index)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(a133_csi_formats); i++)
		if (a133_csi_sensor_has(input, a133_csi_formats[i].code) &&
		    !index--)
			return &a133_csi_formats[i];

	return NULL;
}

static const struct a133_csi_format *
a133_csi_find_format(struct a133_csi_input *input, u32 pixelformat)
{
	const struct a133_csi_format *fmt;
	unsigned int i;

	for (i = 0; (fmt = a133_csi_get_format(input, i)); i++)
		if (fmt->pixelformat == pixelformat)
			return fmt;

	return NULL;
}

static int a133_csi_fill_format(const struct a133_csi_format *fmt,
				const struct v4l2_mbus_framefmt *mbus,
				struct v4l2_pix_format *pix)
{
	if (mbus->code != fmt->code)
		return -EPIPE;

	v4l2_fill_pix_format(pix, mbus);
	pix->pixelformat = fmt->pixelformat;
	pix->field = V4L2_FIELD_NONE;
	pix->bytesperline = pix->width * fmt->bytes_per_pixel;
	pix->sizeimage = pix->bytesperline * pix->height;

	return 0;
}

static int a133_csi_querycap(struct file *file, void *priv,
			     struct v4l2_capability *cap)
{
	strscpy(cap->driver, "sun50i-a133-csi", sizeof(cap->driver));
	strscpy(cap->card, "Allwinner A133 camera", sizeof(cap->card));

	return 0;
}

static int a133_csi_enum_fmt(struct file *file, void *priv,
			     struct v4l2_fmtdesc *f)
{
	struct a133_csi_input *input = video_drvdata(file);
	const struct a133_csi_format *fmt;

	fmt = a133_csi_get_format(input, f->index);
	if (!fmt)
		return -EINVAL;

	f->pixelformat = fmt->pixelformat;

	return 0;
}

static int a133_csi_g_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct a133_csi_input *input = video_drvdata(file);

	f->fmt.pix = input->pix;

	return 0;
}

static int a133_csi_sensor_size(struct a133_csi_input *input, u32 code,
				unsigned int index, u32 *width, u32 *height)
{
	struct v4l2_subdev_frame_size_enum fse = {
		.which = V4L2_SUBDEV_FORMAT_ACTIVE,
		.index = index,
		.pad = input->sensor_pad,
		.code = code,
	};
	int ret;

	ret = v4l2_subdev_call_state_active(input->sensor, pad, enum_frame_size,
					    &fse);
	if (ret)
		return ret;

	*width = fse.max_width;
	*height = fse.max_height;

	return 0;
}

static int a133_csi_try_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct a133_csi_input *input = video_drvdata(file);
	struct v4l2_pix_format *pix = &f->fmt.pix;
	const struct a133_csi_format *fmt;
	struct v4l2_mbus_framefmt mbus;
	u32 width, height, best_width = 0, best_height = 0;
	u64 error, best = U64_MAX;
	unsigned int i;

	fmt = a133_csi_find_format(input, pix->pixelformat) ?:
	      a133_csi_get_format(input, 0);
	if (!fmt)
		return -EINVAL;

	/* The nearest size, like sensors choose it */
	for (i = 0; !a133_csi_sensor_size(input, fmt->code, i, &width, &height); i++) {
		error = (u64)abs_diff(width, pix->width) +
			abs_diff(height, pix->height);
		if (error < best) {
			best = error;
			best_width = width;
			best_height = height;
		}
	}
	if (!best_width)
		return -EINVAL;

	mbus = (struct v4l2_mbus_framefmt) {
		.width = best_width,
		.height = best_height,
		.code = fmt->code,
		.colorspace = V4L2_COLORSPACE_RAW,
	};

	return a133_csi_fill_format(fmt, &mbus, pix);
}

static int a133_csi_apply_fmt(struct a133_csi_input *input,
			      const struct a133_csi_format *fmt,
			      struct v4l2_pix_format *pix)
{
	struct v4l2_subdev_format sfmt = {
		.which = V4L2_SUBDEV_FORMAT_ACTIVE,
		.pad = input->sensor_pad,
	};
	struct v4l2_subdev_state *state;
	int ret;

	v4l2_fill_mbus_format(&sfmt.format, pix, fmt->code);
	state = v4l2_subdev_lock_and_get_active_state(input->sensor);
	ret = v4l2_subdev_call(input->sensor, pad, set_fmt, NULL, state, &sfmt);
	if (state)
		v4l2_subdev_unlock_state(state);
	if (ret)
		return ret;

	ret = a133_csi_fill_format(fmt, &sfmt.format, pix);
	if (ret)
		return ret;

	input->fmt = fmt;
	input->pix = *pix;

	return 0;
}

static int a133_csi_s_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct a133_csi_input *input = video_drvdata(file);
	int ret;

	if (vb2_is_busy(&input->queue))
		return -EBUSY;

	ret = a133_csi_try_fmt(file, priv, f);
	if (ret)
		return ret;

	return a133_csi_apply_fmt(input,
				  a133_csi_find_format(input, f->fmt.pix.pixelformat),
				  &f->fmt.pix);
}

static int a133_csi_enum_framesizes(struct file *file, void *priv,
				    struct v4l2_frmsizeenum *fsize)
{
	struct a133_csi_input *input = video_drvdata(file);
	const struct a133_csi_format *fmt;

	fmt = a133_csi_find_format(input, fsize->pixel_format);
	if (!fmt)
		return -EINVAL;

	fsize->type = V4L2_FRMSIZE_TYPE_DISCRETE;

	return a133_csi_sensor_size(input, fmt->code, fsize->index,
				    &fsize->discrete.width,
				    &fsize->discrete.height);
}

static int a133_csi_enum_input(struct file *file, void *priv,
			       struct v4l2_input *inp)
{
	if (inp->index)
		return -EINVAL;

	inp->type = V4L2_INPUT_TYPE_CAMERA;
	strscpy(inp->name, "Camera", sizeof(inp->name));

	return 0;
}

static int a133_csi_g_input(struct file *file, void *priv, unsigned int *i)
{
	*i = 0;

	return 0;
}

static int a133_csi_s_input(struct file *file, void *priv, unsigned int i)
{
	return i ? -EINVAL : 0;
}

static const struct v4l2_ioctl_ops a133_csi_ioctl_ops = {
	.vidioc_querycap = a133_csi_querycap,
	.vidioc_enum_fmt_vid_cap = a133_csi_enum_fmt,
	.vidioc_g_fmt_vid_cap = a133_csi_g_fmt,
	.vidioc_try_fmt_vid_cap = a133_csi_try_fmt,
	.vidioc_s_fmt_vid_cap = a133_csi_s_fmt,
	.vidioc_enum_framesizes = a133_csi_enum_framesizes,
	.vidioc_enum_input = a133_csi_enum_input,
	.vidioc_g_input = a133_csi_g_input,
	.vidioc_s_input = a133_csi_s_input,
	.vidioc_reqbufs = vb2_ioctl_reqbufs,
	.vidioc_create_bufs = vb2_ioctl_create_bufs,
	.vidioc_prepare_buf = vb2_ioctl_prepare_buf,
	.vidioc_querybuf = vb2_ioctl_querybuf,
	.vidioc_qbuf = vb2_ioctl_qbuf,
	.vidioc_dqbuf = vb2_ioctl_dqbuf,
	.vidioc_expbuf = vb2_ioctl_expbuf,
	.vidioc_streamon = vb2_ioctl_streamon,
	.vidioc_streamoff = vb2_ioctl_streamoff,
	.vidioc_subscribe_event = v4l2_ctrl_subscribe_event,
	.vidioc_unsubscribe_event = v4l2_event_unsubscribe,
};

static const struct v4l2_file_operations a133_csi_fops = {
	.owner = THIS_MODULE,
	.open = v4l2_fh_open,
	.release = vb2_fop_release,
	.poll = vb2_fop_poll,
	.mmap = vb2_fop_mmap,
	.unlocked_ioctl = video_ioctl2,
};

static int a133_csi_register_video(struct a133_csi_input *input)
{
	struct v4l2_pix_format pix = { .width = 8192, .height = 8192 };
	const struct a133_csi_format *fmt;
	struct video_device *vdev;
	int ret;

	fmt = a133_csi_get_format(input, 0);
	if (!fmt) {
		dev_err(input->csi->dev, "no known format from %s\n",
			input->sensor->name);
		return -EINVAL;
	}

	/* Start with the largest size */
	ret = a133_csi_apply_fmt(input, fmt, &pix);
	if (ret)
		return ret;

	ret = a133_csi_init_controls(input);
	if (ret)
		return ret;

	vdev = video_device_alloc();
	if (!vdev) {
		ret = -ENOMEM;
		goto err_controls;
	}

	snprintf(vdev->name, sizeof(vdev->name), "sun50i-a133-csi%u",
		 input->index);
	vdev->fops = &a133_csi_fops;
	vdev->ioctl_ops = &a133_csi_ioctl_ops;
	vdev->release = video_device_release;
	vdev->v4l2_dev = &input->csi->v4l2_dev;
	vdev->ctrl_handler = &input->ctrls;
	vdev->queue = &input->queue;
	vdev->lock = &input->csi->lock;
	vdev->device_caps = V4L2_CAP_VIDEO_CAPTURE | V4L2_CAP_STREAMING;
	video_set_drvdata(vdev, input);

	input->pad.flags = MEDIA_PAD_FL_SINK;
	ret = media_entity_pads_init(&vdev->entity, 1, &input->pad);
	if (ret)
		goto err_release;

	input->vdev = vdev;
	ret = video_register_device(vdev, VFL_TYPE_VIDEO, -1);
	if (ret)
		goto err_release;

	/* Links need both entities to be registered */
	ret = media_create_pad_link(&input->sensor->entity, input->sensor_pad,
				    &vdev->entity, 0,
				    MEDIA_LNK_FL_ENABLED | MEDIA_LNK_FL_IMMUTABLE);
	if (ret) {
		input->vdev = NULL;
		vb2_video_unregister_device(vdev);
		goto err_controls;
	}

	return 0;

err_release:
	input->vdev = NULL;
	video_device_release(vdev);
err_controls:
	v4l2_ctrl_handler_free(&input->ctrls);
	return ret;
}

static struct a133_csi_input *
connection_to_input(struct v4l2_async_connection *asc)
{
	return container_of(asc, struct a133_csi_connection, base)->input;
}

/* A camera can be used without waiting for the other one */
static int a133_csi_bound(struct v4l2_async_notifier *notifier,
			  struct v4l2_subdev *sd,
			  struct v4l2_async_connection *asc)
{
	struct a133_csi_input *input = connection_to_input(asc);
	int pad, ret;

	pad = media_entity_get_fwnode_pad(&sd->entity, sd->fwnode,
					  MEDIA_PAD_FL_SOURCE);
	if (pad < 0)
		return pad;

	input->sensor = sd;
	input->sensor_pad = pad;

	ret = a133_csi_register_video(input);
	if (ret)
		input->sensor = NULL;

	return ret;
}

static void a133_csi_unbind(struct v4l2_async_notifier *notifier,
			    struct v4l2_subdev *sd,
			    struct v4l2_async_connection *asc)
{
	struct a133_csi_input *input = connection_to_input(asc);

	/* This also stops a running stream */
	if (input->vdev) {
		vb2_video_unregister_device(input->vdev);
		v4l2_ctrl_handler_free(&input->ctrls);
	}
	input->vdev = NULL;
	input->sensor = NULL;
}

static int a133_csi_complete(struct v4l2_async_notifier *notifier)
{
	/* For the focus motor, which isn't part of the video device */
	return v4l2_device_register_subdev_nodes(notifier->v4l2_dev);
}

static const struct v4l2_async_notifier_operations a133_csi_notifier_ops = {
	.bound = a133_csi_bound,
	.unbind = a133_csi_unbind,
	.complete = a133_csi_complete,
};

static int a133_csi_parse_endpoint(struct a133_csi_input *input)
{
	struct v4l2_fwnode_endpoint vep = {
		.bus_type = V4L2_MBUS_CSI2_DPHY,
	};
	struct a133_csi *csi = input->csi;
	struct a133_csi_connection *conn;
	struct fwnode_handle *ep;
	unsigned int i;
	int ret;

	ep = fwnode_graph_get_endpoint_by_id(dev_fwnode(csi->dev),
					     input->index, 0, 0);
	if (!ep)
		return 0;

	ret = v4l2_fwnode_endpoint_parse(ep, &vep);
	if (ret)
		goto out;

	input->num_lanes = vep.bus.mipi_csi2.num_data_lanes;
	if (!input->num_lanes || input->num_lanes > CSI_MAX_LANES) {
		ret = -EINVAL;
		goto out;
	}

	for (i = 0; i < input->num_lanes; i++) {
		if (vep.bus.mipi_csi2.data_lanes[i] != i + 1) {
			dev_err(csi->dev, "lanes can't be reordered\n");
			ret = -EINVAL;
			goto out;
		}
	}

	conn = v4l2_async_nf_add_fwnode_remote(&csi->notifier, ep,
					       struct a133_csi_connection);
	if (IS_ERR(conn))
		ret = PTR_ERR(conn);
	else
		conn->input = input;
out:
	fwnode_handle_put(ep);
	return ret;
}

static int a133_csi_init_queue(struct a133_csi_input *input)
{
	struct vb2_queue *queue = &input->queue;

	INIT_LIST_HEAD(&input->buffers);

	queue->type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
	queue->io_modes = VB2_MMAP | VB2_DMABUF;
	queue->dev = input->csi->dev;
	queue->drv_priv = input;
	queue->buf_struct_size = sizeof(struct a133_csi_buffer);
	queue->ops = &a133_csi_vb2_ops;
	queue->mem_ops = &vb2_dma_contig_memops;
	queue->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC;
	queue->min_queued_buffers = 2;
	queue->lock = &input->csi->lock;
	/* Programs that read the pictures with the CPU can ask for cached memory */
	queue->allow_cache_hints = 1;

	return vb2_queue_init(queue);
}

static int a133_csi_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct a133_csi *csi;
	unsigned int i;
	int ret;

	csi = devm_kzalloc(dev, sizeof(*csi), GFP_KERNEL);
	if (!csi)
		return -ENOMEM;

	csi->dev = dev;
	platform_set_drvdata(pdev, csi);
	spin_lock_init(&csi->buf_lock);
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

	csi->isp_clk = devm_clk_get(dev, "isp");
	if (IS_ERR(csi->isp_clk))
		return dev_err_probe(dev, PTR_ERR(csi->isp_clk), "no ISP clock\n");

	csi->ram_clk = devm_clk_get(dev, "ram");
	if (IS_ERR(csi->ram_clk))
		return dev_err_probe(dev, PTR_ERR(csi->ram_clk), "no RAM clock\n");

	csi->reset = devm_reset_control_array_get_exclusive(dev);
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

	for (i = 0; i < CSI_NUM_INPUTS; i++) {
		csi->inputs[i].csi = csi;
		csi->inputs[i].index = i;
		ret = a133_csi_init_queue(&csi->inputs[i]);
		if (ret)
			return ret;
	}

	csi->mdev.dev = dev;
	strscpy(csi->mdev.model, "Allwinner A133 CSI", sizeof(csi->mdev.model));
	media_device_init(&csi->mdev);
	csi->v4l2_dev.mdev = &csi->mdev;

	ret = v4l2_device_register(dev, &csi->v4l2_dev);
	if (ret)
		goto err_mdev;

	v4l2_async_nf_init(&csi->notifier, &csi->v4l2_dev);
	csi->notifier.ops = &a133_csi_notifier_ops;

	for (i = 0; i < CSI_NUM_INPUTS; i++) {
		ret = a133_csi_parse_endpoint(&csi->inputs[i]);
		if (ret)
			goto err_nf;
	}

	ret = media_device_register(&csi->mdev);
	if (ret)
		goto err_nf;

	ret = v4l2_async_nf_register(&csi->notifier);
	if (ret)
		goto err_media;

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

static int a133_csi_resume(struct device *dev)
{
	struct a133_csi *csi = dev_get_drvdata(dev);
	int ret;

	guard(mutex)(&csi->lock);
	if (!csi->cur)
		return 0;

	ret = a133_csi_start(csi);
	if (ret)
		vb2_queue_error(&csi->cur->queue);

	return ret;
}

static DEFINE_SIMPLE_DEV_PM_OPS(a133_csi_pm_ops, a133_csi_suspend,
				a133_csi_resume);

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
		.suppress_bind_attrs = true,
		.pm = pm_sleep_ptr(&a133_csi_pm_ops),
	},
};
module_platform_driver(a133_csi_driver);

MODULE_DESCRIPTION("Allwinner A133 camera interface");
MODULE_LICENSE("GPL");
