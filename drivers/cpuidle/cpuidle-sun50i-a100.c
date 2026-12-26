// SPDX-License-Identifier: GPL-2.0-only
/*
 * CPU idle driver for Allwinner A100/A133
 *
 * The open source firmware (TF-A) does not implement CPU_SUSPEND on these
 * chips, so there is nothing deeper than WFI. Without a cpuidle driver,
 * however, suspend-to-idle cannot stop the timekeeping: CLOCK_MONOTONIC goes on
 * while user space is frozen, and timers wake the CPUs. The second state is the
 * same WFI, offered for suspend-to-idle only.
 */

#include <linux/cpuidle.h>
#include <linux/init.h>
#include <linux/of.h>

#include <asm/proc-fns.h>

static __cpuidle int sun50i_a100_enter_wfi(struct cpuidle_device *dev,
					   struct cpuidle_driver *drv, int index)
{
	cpu_do_idle();

	return index;
}

static struct cpuidle_driver sun50i_a100_idle_driver = {
	.name = "sun50i_a100_idle",
	.states = {
		{
			.enter			= sun50i_a100_enter_wfi,
			.exit_latency		= 1,
			.target_residency	= 1,
			.name			= "WFI",
			.desc			= "ARM WFI",
		},
		{
			.enter			= sun50i_a100_enter_wfi,
			.enter_s2idle		= sun50i_a100_enter_wfi,
			.exit_latency		= 2,
			/* never worth it for the governor */
			.target_residency	= INT_MAX,
			.name			= "WFI-S2IDLE",
			.desc			= "ARM WFI, time stopped",
		},
	},
	.state_count = 2,
};

static int __init sun50i_a100_idle_init(void)
{
	struct device_node *cpu, *states;

	if (!of_machine_is_compatible("allwinner,sun50i-a100"))
		return -ENODEV;

	/* Leave CPUs with real idle states to the PSCI driver */
	cpu = of_get_cpu_node(0, NULL);
	states = of_parse_phandle(cpu, "cpu-idle-states", 0);
	of_node_put(cpu);
	of_node_put(states);
	if (states)
		return -ENODEV;

	return cpuidle_register(&sun50i_a100_idle_driver, NULL);
}
device_initcall(sun50i_a100_idle_init);
