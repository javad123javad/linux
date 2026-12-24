// SPDX-License-Identifier: GPL-2.0-only
/*
 * GalaxyCore GC02M2 image sensor
 *
 * The register values follow the drivers of Allwinner and Rockchip.
 */

#include <linux/array_size.h>
#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/math64.h>
#include <linux/minmax.h>
#include <linux/module.h>
#include <linux/pm_runtime.h>
#include <linux/property.h>
#include <linux/regulator/consumer.h>

#include <media/v4l2-cci.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-fwnode.h>
#include <media/v4l2-subdev.h>

/* On all pages */
#define GC02M2_PAGE_REG			CCI_REG8(0xfe)
#define GC02M2_CHIP_ID_REG		CCI_REG16(0xf0)
#define GC02M2_CHIP_ID			0x02f0

/* Page 0 */
#define GC02M2_EXPOSURE_REG		CCI_REG16(0x03)
/* Flipping moves the window by a pixel, the order of the colours stays */
#define GC02M2_CODE			MEDIA_BUS_FMT_SRGGB10_1X10

#define GC02M2_FLIP_REG			CCI_REG8(0x17)
#define GC02M2_FLIP_BASE		BIT(7)
#define GC02M2_FLIP_H			BIT(0)
#define GC02M2_FLIP_V			BIT(1)
#define GC02M2_STREAM_REG		CCI_REG8(0x3e)
#define GC02M2_STREAM_ON		0x90
#define GC02M2_FRAME_LENGTH_REG		CCI_REG16(0x41)
#define GC02M2_PREGAIN_REG		CCI_REG16(0xb1)
#define GC02M2_AGAIN_REG		CCI_REG8(0xb6)

#define GC02M2_WIDTH			1600
#define GC02M2_HEIGHT			1200
#define GC02M2_LINE_LENGTH		2192
#define GC02M2_FRAME_LENGTH		1268
#define GC02M2_FRAME_LENGTH_MAX		0x3fff
#define GC02M2_EXPOSURE_MIN		4
#define GC02M2_EXPOSURE_MARGIN		16
#define GC02M2_GAIN_ONE			1024
#define GC02M2_GAIN_MAX			(32 * GC02M2_GAIN_ONE)

#define GC02M2_XCLK_RATE		24000000
#define GC02M2_LINK_FREQ		336000000
#define GC02M2_PIXEL_RATE		84000000

static const s64 gc02m2_link_freqs[] = { GC02M2_LINK_FREQ };

static const char * const gc02m2_supply_names[] = { "iovdd", "dvdd", "avdd" };

/* Gain of each step of the analog amplifier, the rest is done digitally */
static const u16 gc02m2_again[] = {
	1024, 1536, 2035, 2519, 3165, 3626, 4147, 4593,
	5095, 5697, 6270, 6714, 7210, 7686, 8214, 10337,
};

static const struct cci_reg_sequence gc02m2_init_regs[] = {
	{ CCI_REG8(0xfc), 0x01 },
	{ CCI_REG8(0xf4), 0x41 },
	{ CCI_REG8(0xf5), 0xc0 },
	{ CCI_REG8(0xf6), 0x44 },
	{ CCI_REG8(0xf8), 0x38 },
	{ CCI_REG8(0xf9), 0x82 },
	{ CCI_REG8(0xfa), 0x00 },
	{ CCI_REG8(0xfd), 0x80 },
	{ CCI_REG8(0xfc), 0x81 },
	{ CCI_REG8(0xfe), 0x03 },
	{ CCI_REG8(0x01), 0x0b },
	{ CCI_REG8(0xf7), 0x01 },
	{ CCI_REG8(0xfc), 0x80 },
	{ CCI_REG8(0xfc), 0x80 },
	{ CCI_REG8(0xfc), 0x80 },
	{ CCI_REG8(0xfc), 0x8e },
	{ CCI_REG8(0xfe), 0x00 },
	{ CCI_REG8(0x87), 0x09 },
	{ CCI_REG8(0xee), 0x72 },
	{ CCI_REG8(0xfe), 0x01 },
	{ CCI_REG8(0x8c), 0x90 },
	{ CCI_REG8(0xfe), 0x00 },
	{ CCI_REG8(0x90), 0x00 },
	{ CCI_REG8(0x03), 0x04 },
	{ CCI_REG8(0x04), 0x7d },
	{ CCI_REG8(0x41), 0x04 },
	{ CCI_REG8(0x42), 0xf4 },
	{ CCI_REG8(0x05), 0x04 },
	{ CCI_REG8(0x06), 0x48 },
	{ CCI_REG8(0x07), 0x00 },
	{ CCI_REG8(0x08), 0x18 },
	{ CCI_REG8(0x9d), 0x18 },
	{ CCI_REG8(0x09), 0x00 },
	{ CCI_REG8(0x0a), 0x02 },
	{ CCI_REG8(0x0d), 0x04 },
	{ CCI_REG8(0x0e), 0xbc },
	{ CCI_REG8(0x17), 0x80 },
	{ CCI_REG8(0x19), 0x04 },
	{ CCI_REG8(0x24), 0x00 },
	{ CCI_REG8(0x56), 0x20 },
	{ CCI_REG8(0x5b), 0x00 },
	{ CCI_REG8(0x5e), 0x01 },
	{ CCI_REG8(0x21), 0x3c },
	{ CCI_REG8(0x44), 0x20 },
	{ CCI_REG8(0xcc), 0x01 },
	{ CCI_REG8(0x1a), 0x04 },
	{ CCI_REG8(0x1f), 0x11 },
	{ CCI_REG8(0x27), 0x30 },
	{ CCI_REG8(0x2b), 0x00 },
	{ CCI_REG8(0x33), 0x00 },
	{ CCI_REG8(0x53), 0x90 },
	{ CCI_REG8(0xe6), 0x50 },
	{ CCI_REG8(0x39), 0x07 },
	{ CCI_REG8(0x43), 0x04 },
	{ CCI_REG8(0x46), 0x2a },
	{ CCI_REG8(0x7c), 0xa0 },
	{ CCI_REG8(0xd0), 0xbe },
	{ CCI_REG8(0xd1), 0x40 },
	{ CCI_REG8(0xd2), 0x40 },
	{ CCI_REG8(0xd3), 0xb3 },
	{ CCI_REG8(0xde), 0x1c },
	{ CCI_REG8(0xcd), 0x06 },
	{ CCI_REG8(0xce), 0x6f },
	{ CCI_REG8(0xfc), 0x88 },
	{ CCI_REG8(0xfe), 0x10 },
	{ CCI_REG8(0xfe), 0x00 },
	{ CCI_REG8(0xfc), 0x8e },
	{ CCI_REG8(0xfe), 0x00 },
	{ CCI_REG8(0xfe), 0x00 },
	{ CCI_REG8(0xfe), 0x00 },
	{ CCI_REG8(0xfe), 0x00 },
	{ CCI_REG8(0xfc), 0x88 },
	{ CCI_REG8(0xfe), 0x10 },
	{ CCI_REG8(0xfe), 0x00 },
	{ CCI_REG8(0xfc), 0x8e },
	{ CCI_REG8(0xfe), 0x04 },
	{ CCI_REG8(0xe0), 0x01 },
	{ CCI_REG8(0xfe), 0x00 },
	{ CCI_REG8(0xfe), 0x01 },
	{ CCI_REG8(0x53), 0x54 },
	{ CCI_REG8(0x87), 0x53 },
	{ CCI_REG8(0x89), 0x03 },
	{ CCI_REG8(0xfe), 0x00 },
	{ CCI_REG8(0xb0), 0x74 },
	{ CCI_REG8(0xb1), 0x13 },
	{ CCI_REG8(0xb2), 0xe7 },
	{ CCI_REG8(0xb6), 0x08 },
	{ CCI_REG8(0xfe), 0x04 },
	{ CCI_REG8(0xd8), 0x00 },
	{ CCI_REG8(0xc0), 0x40 },
	{ CCI_REG8(0xc0), 0x00 },
	{ CCI_REG8(0xc0), 0x00 },
	{ CCI_REG8(0xc0), 0x00 },
	{ CCI_REG8(0xc0), 0x60 },
	{ CCI_REG8(0xc0), 0x00 },
	{ CCI_REG8(0xc0), 0xc0 },
	{ CCI_REG8(0xc0), 0x2a },
	{ CCI_REG8(0xc0), 0x80 },
	{ CCI_REG8(0xc0), 0x00 },
	{ CCI_REG8(0xc0), 0x00 },
	{ CCI_REG8(0xc0), 0x40 },
	{ CCI_REG8(0xc0), 0xa0 },
	{ CCI_REG8(0xc0), 0x00 },
	{ CCI_REG8(0xc0), 0x90 },
	{ CCI_REG8(0xc0), 0x19 },
	{ CCI_REG8(0xc0), 0xc0 },
	{ CCI_REG8(0xc0), 0x00 },
	{ CCI_REG8(0xc0), 0xd0 },
	{ CCI_REG8(0xc0), 0x2f },
	{ CCI_REG8(0xc0), 0xe0 },
	{ CCI_REG8(0xc0), 0x00 },
	{ CCI_REG8(0xc0), 0x90 },
	{ CCI_REG8(0xc0), 0x39 },
	{ CCI_REG8(0xc0), 0x00 },
	{ CCI_REG8(0xc0), 0x01 },
	{ CCI_REG8(0xc0), 0x20 },
	{ CCI_REG8(0xc0), 0x04 },
	{ CCI_REG8(0xc0), 0x20 },
	{ CCI_REG8(0xc0), 0x01 },
	{ CCI_REG8(0xc0), 0xe0 },
	{ CCI_REG8(0xc0), 0x0f },
	{ CCI_REG8(0xc0), 0x40 },
	{ CCI_REG8(0xc0), 0x01 },
	{ CCI_REG8(0xc0), 0xe0 },
	{ CCI_REG8(0xc0), 0x1a },
	{ CCI_REG8(0xc0), 0x60 },
	{ CCI_REG8(0xc0), 0x01 },
	{ CCI_REG8(0xc0), 0x20 },
	{ CCI_REG8(0xc0), 0x25 },
	{ CCI_REG8(0xc0), 0x80 },
	{ CCI_REG8(0xc0), 0x01 },
	{ CCI_REG8(0xc0), 0xa0 },
	{ CCI_REG8(0xc0), 0x2c },
	{ CCI_REG8(0xc0), 0xa0 },
	{ CCI_REG8(0xc0), 0x01 },
	{ CCI_REG8(0xc0), 0xe0 },
	{ CCI_REG8(0xc0), 0x32 },
	{ CCI_REG8(0xc0), 0xc0 },
	{ CCI_REG8(0xc0), 0x01 },
	{ CCI_REG8(0xc0), 0x20 },
	{ CCI_REG8(0xc0), 0x38 },
	{ CCI_REG8(0xc0), 0xe0 },
	{ CCI_REG8(0xc0), 0x01 },
	{ CCI_REG8(0xc0), 0x60 },
	{ CCI_REG8(0xc0), 0x3c },
	{ CCI_REG8(0xc0), 0x00 },
	{ CCI_REG8(0xc0), 0x02 },
	{ CCI_REG8(0xc0), 0xa0 },
	{ CCI_REG8(0xc0), 0x40 },
	{ CCI_REG8(0xc0), 0x80 },
	{ CCI_REG8(0xc0), 0x02 },
	{ CCI_REG8(0xc0), 0x18 },
	{ CCI_REG8(0xc0), 0x5c },
	{ CCI_REG8(0xfe), 0x00 },
	{ CCI_REG8(0x9f), 0x10 },
	{ CCI_REG8(0xfe), 0x00 },
	{ CCI_REG8(0x26), 0x20 },
	{ CCI_REG8(0xfe), 0x01 },
	{ CCI_REG8(0x40), 0x22 },
	{ CCI_REG8(0x46), 0x7f },
	{ CCI_REG8(0x49), 0x0f },
	{ CCI_REG8(0x4a), 0xf0 },
	{ CCI_REG8(0xfe), 0x04 },
	{ CCI_REG8(0x14), 0x80 },
	{ CCI_REG8(0x15), 0x80 },
	{ CCI_REG8(0x16), 0x80 },
	{ CCI_REG8(0x17), 0x80 },
	{ CCI_REG8(0xfe), 0x01 },
	{ CCI_REG8(0x41), 0x20 },
	{ CCI_REG8(0x4c), 0x00 },
	{ CCI_REG8(0x4d), 0x0c },
	{ CCI_REG8(0x44), 0x08 },
	{ CCI_REG8(0x48), 0x03 },
	{ CCI_REG8(0xfe), 0x01 },
	{ CCI_REG8(0x90), 0x01 },
	{ CCI_REG8(0x91), 0x00 },
	{ CCI_REG8(0x92), 0x06 },
	{ CCI_REG8(0x93), 0x00 },
	{ CCI_REG8(0x94), 0x06 },
	{ CCI_REG8(0x95), 0x04 },
	{ CCI_REG8(0x96), 0xb0 },
	{ CCI_REG8(0x97), 0x06 },
	{ CCI_REG8(0x98), 0x40 },
	{ CCI_REG8(0xfe), 0x03 },
	{ CCI_REG8(0x01), 0x23 },
	{ CCI_REG8(0x03), 0xce },
	{ CCI_REG8(0x04), 0x48 },
	{ CCI_REG8(0x15), 0x00 },
	{ CCI_REG8(0x21), 0x10 },
	{ CCI_REG8(0x22), 0x05 },
	{ CCI_REG8(0x23), 0x20 },
	{ CCI_REG8(0x25), 0x20 },
	{ CCI_REG8(0x26), 0x08 },
	{ CCI_REG8(0x29), 0x06 },
	{ CCI_REG8(0x2a), 0x0a },
	{ CCI_REG8(0x2b), 0x08 },
	{ CCI_REG8(0xfe), 0x01 },
	{ CCI_REG8(0x8c), 0x10 },
	{ CCI_REG8(0xfe), 0x00 },
	{ CCI_REG8(0x3e), 0x00 },
	{ CCI_REG8(0xfe), 0x00 },
	{ CCI_REG8(0x3e), 0x90 },
};

struct gc02m2 {
	struct device *dev;
	struct regmap *regmap;
	struct v4l2_subdev sd;
	struct media_pad pad;

	struct clk *xclk;
	struct regulator_bulk_data supplies[ARRAY_SIZE(gc02m2_supply_names)];
	struct gpio_desc *reset_gpio;
	struct gpio_desc *powerdown_gpio;

	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *exposure;
	struct v4l2_ctrl *hflip;
	struct v4l2_ctrl *vflip;
};

static struct gc02m2 *sd_to_gc02m2(struct v4l2_subdev *sd)
{
	return container_of(sd, struct gc02m2, sd);
}

/* Power */

static int gc02m2_power_on(struct device *dev)
{
	struct gc02m2 *sensor = sd_to_gc02m2(dev_get_drvdata(dev));
	int ret;

	ret = regulator_bulk_enable(ARRAY_SIZE(sensor->supplies),
				    sensor->supplies);
	if (ret)
		return ret;

	ret = clk_prepare_enable(sensor->xclk);
	if (ret) {
		regulator_bulk_disable(ARRAY_SIZE(sensor->supplies),
				       sensor->supplies);
		return ret;
	}

	usleep_range(200, 400);
	gpiod_set_value_cansleep(sensor->powerdown_gpio, 0);
	usleep_range(200, 400);
	gpiod_set_value_cansleep(sensor->reset_gpio, 0);
	usleep_range(1000, 2000);

	return 0;
}

static int gc02m2_power_off(struct device *dev)
{
	struct gc02m2 *sensor = sd_to_gc02m2(dev_get_drvdata(dev));

	gpiod_set_value_cansleep(sensor->reset_gpio, 1);
	gpiod_set_value_cansleep(sensor->powerdown_gpio, 1);
	clk_disable_unprepare(sensor->xclk);
	regulator_bulk_disable(ARRAY_SIZE(sensor->supplies), sensor->supplies);

	return 0;
}

/* Controls */

static int gc02m2_set_gain(struct gc02m2 *sensor, u32 gain)
{
	unsigned int i = ARRAY_SIZE(gc02m2_again) - 1;
	int ret = 0;

	while (i && gc02m2_again[i] > gain)
		i--;

	cci_write(sensor->regmap, GC02M2_AGAIN_REG, i, &ret);
	cci_write(sensor->regmap, GC02M2_PREGAIN_REG,
		  gain * GC02M2_GAIN_ONE / gc02m2_again[i], &ret);

	return ret;
}

static int gc02m2_s_ctrl(struct v4l2_ctrl *ctrl)
{
	struct gc02m2 *sensor = container_of(ctrl->handler, struct gc02m2,
					     ctrls);
	int ret = 0;

	if (ctrl->id == V4L2_CID_VBLANK) {
		int max = GC02M2_HEIGHT + ctrl->val - GC02M2_EXPOSURE_MARGIN;

		ret = __v4l2_ctrl_modify_range(sensor->exposure,
					       GC02M2_EXPOSURE_MIN, max, 1,
					       sensor->exposure->default_value);
		if (ret)
			return ret;
	}

	if (!pm_runtime_get_if_in_use(sensor->dev))
		return 0;

	cci_write(sensor->regmap, GC02M2_PAGE_REG, 0, &ret);

	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
		cci_write(sensor->regmap, GC02M2_EXPOSURE_REG, ctrl->val, &ret);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		if (!ret)
			ret = gc02m2_set_gain(sensor, ctrl->val);
		break;
	case V4L2_CID_VBLANK:
		cci_write(sensor->regmap, GC02M2_FRAME_LENGTH_REG,
			  GC02M2_HEIGHT + ctrl->val, &ret);
		break;
	case V4L2_CID_HFLIP:
		cci_write(sensor->regmap, GC02M2_FLIP_REG, GC02M2_FLIP_BASE |
			  (sensor->hflip->val ? GC02M2_FLIP_H : 0) |
			  (sensor->vflip->val ? GC02M2_FLIP_V : 0), &ret);
		break;
	default:
		ret = -EINVAL;
		break;
	}

	pm_runtime_put(sensor->dev);

	return ret;
}

static const struct v4l2_ctrl_ops gc02m2_ctrl_ops = {
	.s_ctrl = gc02m2_s_ctrl,
};

static int gc02m2_init_controls(struct gc02m2 *sensor)
{
	const struct v4l2_ctrl_ops *ops = &gc02m2_ctrl_ops;
	struct v4l2_ctrl_handler *ctrls = &sensor->ctrls;
	struct v4l2_fwnode_device_properties props;
	struct v4l2_ctrl *ctrl;
	int ret;

	ret = v4l2_fwnode_device_parse(sensor->dev, &props);
	if (ret)
		return ret;

	v4l2_ctrl_handler_init(ctrls, 10);

	ctrl = v4l2_ctrl_new_int_menu(ctrls, NULL, V4L2_CID_LINK_FREQ, 0, 0,
				      gc02m2_link_freqs);
	if (ctrl)
		ctrl->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	v4l2_ctrl_new_std(ctrls, NULL, V4L2_CID_PIXEL_RATE, GC02M2_PIXEL_RATE,
			  GC02M2_PIXEL_RATE, 1, GC02M2_PIXEL_RATE);

	ctrl = v4l2_ctrl_new_std(ctrls, NULL, V4L2_CID_HBLANK,
				 GC02M2_LINE_LENGTH - GC02M2_WIDTH,
				 GC02M2_LINE_LENGTH - GC02M2_WIDTH, 1,
				 GC02M2_LINE_LENGTH - GC02M2_WIDTH);
	if (ctrl)
		ctrl->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	/* Before the vertical blanking, which changes its range */
	sensor->exposure =
		v4l2_ctrl_new_std(ctrls, ops, V4L2_CID_EXPOSURE,
				  GC02M2_EXPOSURE_MIN,
				  GC02M2_FRAME_LENGTH - GC02M2_EXPOSURE_MARGIN,
				  1, 1000);
	v4l2_ctrl_new_std(ctrls, ops, V4L2_CID_VBLANK,
			  GC02M2_FRAME_LENGTH - GC02M2_HEIGHT,
			  GC02M2_FRAME_LENGTH_MAX - GC02M2_HEIGHT, 1,
			  GC02M2_FRAME_LENGTH - GC02M2_HEIGHT);
	v4l2_ctrl_new_std(ctrls, ops, V4L2_CID_ANALOGUE_GAIN, GC02M2_GAIN_ONE,
			  GC02M2_GAIN_MAX, 1, 2 * GC02M2_GAIN_ONE);
	sensor->hflip = v4l2_ctrl_new_std(ctrls, ops, V4L2_CID_HFLIP,
					  0, 1, 1, 0);
	sensor->vflip = v4l2_ctrl_new_std(ctrls, ops, V4L2_CID_VFLIP,
					  0, 1, 1, 0);
	v4l2_ctrl_new_fwnode_properties(ctrls, ops, &props);

	if (ctrls->error) {
		ret = ctrls->error;
		v4l2_ctrl_handler_free(ctrls);
		return ret;
	}

	v4l2_ctrl_cluster(2, &sensor->hflip);
	sensor->sd.ctrl_handler = ctrls;

	return 0;
}

/* Subdevice */

static void gc02m2_fill_format(struct gc02m2 *sensor,
			       struct v4l2_mbus_framefmt *fmt)
{
	*fmt = (struct v4l2_mbus_framefmt) {
		.width = GC02M2_WIDTH,
		.height = GC02M2_HEIGHT,
		.code = GC02M2_CODE,
		.field = V4L2_FIELD_NONE,
		.colorspace = V4L2_COLORSPACE_RAW,
		.ycbcr_enc = V4L2_YCBCR_ENC_601,
		.quantization = V4L2_QUANTIZATION_FULL_RANGE,
		.xfer_func = V4L2_XFER_FUNC_NONE,
	};
}

static int gc02m2_enum_mbus_code(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index)
		return -EINVAL;

	code->code = GC02M2_CODE;

	return 0;
}

static int gc02m2_enum_frame_size(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state,
				  struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->index || fse->code != GC02M2_CODE)
		return -EINVAL;

	fse->min_width = GC02M2_WIDTH;
	fse->max_width = GC02M2_WIDTH;
	fse->min_height = GC02M2_HEIGHT;
	fse->max_height = GC02M2_HEIGHT;

	return 0;
}

static int gc02m2_set_fmt(struct v4l2_subdev *sd,
			  const struct v4l2_subdev_client_info *ci,
			  struct v4l2_subdev_state *state,
			  struct v4l2_subdev_format *fmt)
{
	gc02m2_fill_format(sd_to_gc02m2(sd), &fmt->format);
	*v4l2_subdev_state_get_format(state, 0) = fmt->format;

	return 0;
}

static int gc02m2_enable_streams(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state, u32 pad,
				 u64 streams_mask)
{
	struct gc02m2 *sensor = sd_to_gc02m2(sd);
	int ret;

	ret = pm_runtime_resume_and_get(sensor->dev);
	if (ret)
		return ret;

	ret = cci_multi_reg_write(sensor->regmap, gc02m2_init_regs,
				  ARRAY_SIZE(gc02m2_init_regs), NULL);
	if (ret)
		goto err_power;

	ret = __v4l2_ctrl_handler_setup(sensor->sd.ctrl_handler);
	if (ret)
		goto err_power;

	cci_write(sensor->regmap, GC02M2_PAGE_REG, 0, &ret);
	cci_write(sensor->regmap, GC02M2_STREAM_REG, GC02M2_STREAM_ON, &ret);
	if (ret)
		goto err_power;

	return 0;

err_power:
	pm_runtime_put(sensor->dev);
	return ret;
}

static int gc02m2_disable_streams(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state, u32 pad,
				  u64 streams_mask)
{
	struct gc02m2 *sensor = sd_to_gc02m2(sd);
	int ret = 0;

	cci_write(sensor->regmap, GC02M2_PAGE_REG, 0, &ret);
	cci_write(sensor->regmap, GC02M2_STREAM_REG, 0, &ret);
	pm_runtime_put(sensor->dev);

	return ret;
}

static int gc02m2_init_state(struct v4l2_subdev *sd,
			     struct v4l2_subdev_state *state)
{
	gc02m2_fill_format(sd_to_gc02m2(sd),
			   v4l2_subdev_state_get_format(state, 0));

	return 0;
}

static const struct v4l2_subdev_video_ops gc02m2_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops gc02m2_pad_ops = {
	.enum_mbus_code = gc02m2_enum_mbus_code,
	.enum_frame_size = gc02m2_enum_frame_size,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = gc02m2_set_fmt,
	.enable_streams = gc02m2_enable_streams,
	.disable_streams = gc02m2_disable_streams,
};

static const struct v4l2_subdev_ops gc02m2_subdev_ops = {
	.video = &gc02m2_video_ops,
	.pad = &gc02m2_pad_ops,
};

static const struct v4l2_subdev_internal_ops gc02m2_internal_ops = {
	.init_state = gc02m2_init_state,
};

/* Driver */

static int gc02m2_check_endpoint(struct device *dev)
{
	struct v4l2_fwnode_endpoint vep = {
		.bus_type = V4L2_MBUS_CSI2_DPHY,
	};
	struct fwnode_handle *ep;
	unsigned long freqs;
	int ret;

	ep = fwnode_graph_get_next_endpoint(dev_fwnode(dev), NULL);
	if (!ep)
		return dev_err_probe(dev, -ENODEV, "no endpoint\n");

	ret = v4l2_fwnode_endpoint_alloc_parse(ep, &vep);
	fwnode_handle_put(ep);
	if (ret)
		return ret;

	if (vep.bus.mipi_csi2.num_data_lanes != 1)
		ret = dev_err_probe(dev, -EINVAL, "needs one data lane\n");
	else
		ret = v4l2_link_freq_to_bitmap(dev, vep.link_frequencies,
					       vep.nr_of_link_frequencies,
					       gc02m2_link_freqs,
					       ARRAY_SIZE(gc02m2_link_freqs),
					       &freqs);

	v4l2_fwnode_endpoint_free(&vep);

	return ret;
}

static int gc02m2_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct gc02m2 *sensor;
	unsigned int i;
	u64 id;
	int ret;

	ret = gc02m2_check_endpoint(dev);
	if (ret)
		return ret;

	sensor = devm_kzalloc(dev, sizeof(*sensor), GFP_KERNEL);
	if (!sensor)
		return -ENOMEM;

	sensor->dev = dev;
	sensor->regmap = devm_cci_regmap_init_i2c(client, 8);
	if (IS_ERR(sensor->regmap))
		return PTR_ERR(sensor->regmap);

	sensor->xclk = devm_v4l2_sensor_clk_get(dev, NULL);
	if (IS_ERR(sensor->xclk))
		return dev_err_probe(dev, PTR_ERR(sensor->xclk), "no clock\n");

	if (clk_get_rate(sensor->xclk) != GC02M2_XCLK_RATE)
		return dev_err_probe(dev, -EINVAL, "clock is not 24 MHz\n");

	for (i = 0; i < ARRAY_SIZE(gc02m2_supply_names); i++)
		sensor->supplies[i].supply = gc02m2_supply_names[i];
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(sensor->supplies),
				      sensor->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "no supplies\n");

	sensor->reset_gpio = devm_gpiod_get_optional(dev, "reset",
						     GPIOD_OUT_HIGH);
	if (IS_ERR(sensor->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(sensor->reset_gpio),
				     "no reset GPIO\n");

	sensor->powerdown_gpio = devm_gpiod_get_optional(dev, "powerdown",
							 GPIOD_OUT_HIGH);
	if (IS_ERR(sensor->powerdown_gpio))
		return dev_err_probe(dev, PTR_ERR(sensor->powerdown_gpio),
				     "no power down GPIO\n");

	v4l2_i2c_subdev_init(&sensor->sd, client, &gc02m2_subdev_ops);

	ret = gc02m2_power_on(dev);
	if (ret)
		return dev_err_probe(dev, ret, "failed to power on\n");

	ret = cci_read(sensor->regmap, GC02M2_CHIP_ID_REG, &id, NULL);
	if (!ret && id != GC02M2_CHIP_ID) {
		dev_err(dev, "unexpected chip ID %#llx\n", id);
		ret = -ENODEV;
	}
	if (ret)
		goto err_power;

	ret = gc02m2_init_controls(sensor);
	if (ret)
		goto err_power;

	sensor->sd.internal_ops = &gc02m2_internal_ops;
	sensor->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	sensor->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	sensor->pad.flags = MEDIA_PAD_FL_SOURCE;
	ret = media_entity_pads_init(&sensor->sd.entity, 1, &sensor->pad);
	if (ret)
		goto err_ctrls;

	sensor->sd.state_lock = sensor->ctrls.lock;
	ret = v4l2_subdev_init_finalize(&sensor->sd);
	if (ret)
		goto err_entity;

	pm_runtime_set_active(dev);
	pm_runtime_enable(dev);

	ret = v4l2_async_register_subdev_sensor(&sensor->sd);
	if (ret)
		goto err_pm;

	pm_runtime_idle(dev);

	return 0;

err_pm:
	pm_runtime_disable(dev);
	pm_runtime_set_suspended(dev);
	v4l2_subdev_cleanup(&sensor->sd);
err_entity:
	media_entity_cleanup(&sensor->sd.entity);
err_ctrls:
	v4l2_ctrl_handler_free(&sensor->ctrls);
err_power:
	gc02m2_power_off(dev);
	return ret;
}

static void gc02m2_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct gc02m2 *sensor = sd_to_gc02m2(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(&sensor->ctrls);

	pm_runtime_disable(&client->dev);
	if (!pm_runtime_status_suspended(&client->dev))
		gc02m2_power_off(&client->dev);
	pm_runtime_set_suspended(&client->dev);
}

static DEFINE_RUNTIME_DEV_PM_OPS(gc02m2_pm_ops, gc02m2_power_off,
				 gc02m2_power_on, NULL);

static const struct of_device_id gc02m2_of_match[] = {
	{ .compatible = "galaxycore,gc02m2" },
	{ }
};
MODULE_DEVICE_TABLE(of, gc02m2_of_match);

static struct i2c_driver gc02m2_driver = {
	.driver = {
		.name = "gc02m2",
		.of_match_table = gc02m2_of_match,
		.pm = pm_ptr(&gc02m2_pm_ops),
	},
	.probe = gc02m2_probe,
	.remove = gc02m2_remove,
};
module_i2c_driver(gc02m2_driver);

MODULE_DESCRIPTION("GalaxyCore GC02M2 image sensor driver");
MODULE_LICENSE("GPL");
