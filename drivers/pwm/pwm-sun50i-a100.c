// SPDX-License-Identifier: GPL-2.0
/*
 * PWM driver for the Allwinner A100/A133 PWM controller.
 *
 * This controller has a different register layout from the one handled by
 * pwm-sun4i: per channel-pair clock configuration, a global gating/bypass
 * and enable register, and per channel control and period registers.
 *
 * Limitations:
 * - The clock source and the 2^M divider are shared by the two channels of
 *   a pair. Changing the period of one channel may change the divider used
 *   by its sibling.
 * - Only the 24 MHz oscillator is used as clock source.
 * - A period or duty change takes effect at the end of the current period;
 *   disabling stops the output immediately, in its inactive level.
 */

#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/io.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/pwm.h>
#include <linux/reset.h>
#include <linux/spinlock.h>

#define PWM_PCCR(ch)			(0x20 + 4 * ((ch) / 2))
#define PWM_PCCR_SRC_SEL		GENMASK(8, 7)
#define PWM_PCCR_SRC_HOSC		0
#define PWM_PCCR_DIV_M			GENMASK(3, 0)
#define PWM_PCCR_DIV_M_MAX		8

#define PWM_PCGR			0x40
#define PWM_PCGR_GATING(ch)		BIT(ch)
#define PWM_PCGR_BYPASS(ch)		BIT(16 + (ch))

#define PWM_PER				0x80
#define PWM_PER_EN(ch)			BIT(ch)

#define PWM_PCR(ch)			(0x100 + 0x20 * (ch))
#define PWM_PCR_ACT_STA			BIT(8)
#define PWM_PCR_PRESCAL_K		GENMASK(7, 0)
#define PWM_PCR_PRESCAL_K_MAX		255

#define PWM_PPR(ch)			(0x104 + 0x20 * (ch))
#define PWM_PPR_ENTIRE_CYCLE		GENMASK(31, 16)
#define PWM_PPR_ACT_CYCLE		GENMASK(15, 0)
#define PWM_PPR_CYCLES_MAX		65536

#define PWM_NUM_CHANNELS		8

struct sun50i_a100_pwm {
	void __iomem *base;
	struct clk *bus_clk;
	struct clk *hosc_clk;
	struct reset_control *rst;
	spinlock_t lock;
};

static inline struct sun50i_a100_pwm *to_a100_pwm(struct pwm_chip *chip)
{
	return pwmchip_get_drvdata(chip);
}

static int sun50i_a100_pwm_get_state(struct pwm_chip *chip,
				     struct pwm_device *pwm,
				     struct pwm_state *state)
{
	struct sun50i_a100_pwm *priv = to_a100_pwm(chip);
	unsigned int ch = pwm->hwpwm;
	u32 pccr, pcr, ppr, per;
	u64 rate, div, entire, act;

	pccr = readl(priv->base + PWM_PCCR(ch));
	pcr = readl(priv->base + PWM_PCR(ch));
	ppr = readl(priv->base + PWM_PPR(ch));
	per = readl(priv->base + PWM_PER);

	rate = clk_get_rate(priv->hosc_clk);
	if (!rate)
		return -EINVAL;

	div = (u64)(FIELD_GET(PWM_PCR_PRESCAL_K, pcr) + 1)
		<< FIELD_GET(PWM_PCCR_DIV_M, pccr);
	entire = FIELD_GET(PWM_PPR_ENTIRE_CYCLE, ppr) + 1;
	act = FIELD_GET(PWM_PPR_ACT_CYCLE, ppr);

	state->enabled = !!(per & PWM_PER_EN(ch));
	state->polarity = (pcr & PWM_PCR_ACT_STA) ? PWM_POLARITY_NORMAL :
						    PWM_POLARITY_INVERSED;
	state->period = DIV64_U64_ROUND_UP(entire * div * NSEC_PER_SEC, rate);
	state->duty_cycle = DIV64_U64_ROUND_UP(min(act, entire) * div *
					       NSEC_PER_SEC, rate);

	return 0;
}

static int sun50i_a100_pwm_apply(struct pwm_chip *chip, struct pwm_device *pwm,
				 const struct pwm_state *state)
{
	struct sun50i_a100_pwm *priv = to_a100_pwm(chip);
	unsigned int ch = pwm->hwpwm;
	unsigned int m, k = 0;
	u64 rate, cycles, entire, act;
	u32 val;

	if (!state->enabled) {
		spin_lock(&priv->lock);
		val = readl(priv->base + PWM_PER);
		writel(val & ~PWM_PER_EN(ch), priv->base + PWM_PER);
		val = readl(priv->base + PWM_PCGR);
		writel(val & ~PWM_PCGR_GATING(ch), priv->base + PWM_PCGR);
		spin_unlock(&priv->lock);
		return 0;
	}

	rate = clk_get_rate(priv->hosc_clk);

	/* Period in input clock cycles, rounded down */
	cycles = mul_u64_u64_div_u64(rate, state->period, NSEC_PER_SEC);
	if (!cycles)
		return -EINVAL;

	/* Smallest total divider 2^m * (k + 1) that fits the 16-bit counter */
	for (m = 0; m <= PWM_PCCR_DIV_M_MAX; m++) {
		u64 d = DIV64_U64_ROUND_UP(cycles, (u64)PWM_PPR_CYCLES_MAX << m);

		if (d <= PWM_PCR_PRESCAL_K_MAX + 1) {
			k = d ? d - 1 : 0;
			break;
		}
	}
	if (m > PWM_PCCR_DIV_M_MAX) {
		m = PWM_PCCR_DIV_M_MAX;
		k = PWM_PCR_PRESCAL_K_MAX;
	}

	entire = div64_u64(cycles, (u64)(k + 1) << m);
	entire = clamp_t(u64, entire, 1, PWM_PPR_CYCLES_MAX);
	act = mul_u64_u64_div_u64(rate, state->duty_cycle,
				  (u64)NSEC_PER_SEC * ((u64)(k + 1) << m));
	act = min(act, entire);

	spin_lock(&priv->lock);

	val = readl(priv->base + PWM_PCCR(ch));
	val &= ~(PWM_PCCR_SRC_SEL | PWM_PCCR_DIV_M);
	val |= FIELD_PREP(PWM_PCCR_SRC_SEL, PWM_PCCR_SRC_HOSC) |
	       FIELD_PREP(PWM_PCCR_DIV_M, m);
	writel(val, priv->base + PWM_PCCR(ch));

	val = readl(priv->base + PWM_PCR(ch));
	val &= ~(PWM_PCR_PRESCAL_K | PWM_PCR_ACT_STA);
	val |= FIELD_PREP(PWM_PCR_PRESCAL_K, k);
	if (state->polarity == PWM_POLARITY_NORMAL)
		val |= PWM_PCR_ACT_STA;
	writel(val, priv->base + PWM_PCR(ch));

	writel(FIELD_PREP(PWM_PPR_ENTIRE_CYCLE, entire - 1) |
	       FIELD_PREP(PWM_PPR_ACT_CYCLE, act),
	       priv->base + PWM_PPR(ch));

	val = readl(priv->base + PWM_PCGR);
	val &= ~PWM_PCGR_BYPASS(ch);
	val |= PWM_PCGR_GATING(ch);
	writel(val, priv->base + PWM_PCGR);

	val = readl(priv->base + PWM_PER);
	writel(val | PWM_PER_EN(ch), priv->base + PWM_PER);

	spin_unlock(&priv->lock);

	return 0;
}

static const struct pwm_ops sun50i_a100_pwm_ops = {
	.apply = sun50i_a100_pwm_apply,
	.get_state = sun50i_a100_pwm_get_state,
};

static void sun50i_a100_pwm_assert_reset(void *data)
{
	reset_control_assert(data);
}

static int sun50i_a100_pwm_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct sun50i_a100_pwm *priv;
	struct pwm_chip *chip;
	int ret;

	chip = devm_pwmchip_alloc(dev, PWM_NUM_CHANNELS, sizeof(*priv));
	if (IS_ERR(chip))
		return PTR_ERR(chip);
	priv = to_a100_pwm(chip);
	spin_lock_init(&priv->lock);

	priv->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(priv->base))
		return PTR_ERR(priv->base);

	priv->bus_clk = devm_clk_get_enabled(dev, "bus");
	if (IS_ERR(priv->bus_clk))
		return dev_err_probe(dev, PTR_ERR(priv->bus_clk),
				     "failed to get bus clock\n");

	priv->hosc_clk = devm_clk_get_enabled(dev, "hosc");
	if (IS_ERR(priv->hosc_clk))
		return dev_err_probe(dev, PTR_ERR(priv->hosc_clk),
				     "failed to get hosc clock\n");

	priv->rst = devm_reset_control_get_exclusive(dev, NULL);
	if (IS_ERR(priv->rst))
		return dev_err_probe(dev, PTR_ERR(priv->rst),
				     "failed to get reset control\n");

	ret = reset_control_deassert(priv->rst);
	if (ret)
		return dev_err_probe(dev, ret, "failed to deassert reset\n");

	ret = devm_add_action_or_reset(dev, sun50i_a100_pwm_assert_reset,
				       priv->rst);
	if (ret)
		return ret;

	chip->ops = &sun50i_a100_pwm_ops;

	ret = devm_pwmchip_add(dev, chip);
	if (ret)
		return dev_err_probe(dev, ret, "failed to add PWM chip\n");

	return 0;
}

static const struct of_device_id sun50i_a100_pwm_dt_ids[] = {
	{ .compatible = "allwinner,sun50i-a100-pwm" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, sun50i_a100_pwm_dt_ids);

static struct platform_driver sun50i_a100_pwm_driver = {
	.driver = {
		.name = "sun50i-a100-pwm",
		.of_match_table = sun50i_a100_pwm_dt_ids,
	},
	.probe = sun50i_a100_pwm_probe,
};
module_platform_driver(sun50i_a100_pwm_driver);

MODULE_DESCRIPTION("Allwinner A100/A133 PWM driver");
MODULE_AUTHOR("Javad Rahimipetroudi <javad321javad@gmail.com>");
MODULE_LICENSE("GPL");
