/*
 * Copyright (c) 2018 Realtek Semiconductor Corp.
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 and
 * only version 2 as published by the Free Software Foundation.
 */

#include <soc/realtek/rtk_chip.h>
#include <linux/module.h>
#include <linux/io.h>
#include <linux/sys_soc.h>
#include <linux/init.h>

#define SB2_BASE_ADDR 0x9801A000
#define CHIP_ID 0x00000200
#define CHIP_REV 0x00000204

#define RTD16xx_CHIP_A00 (0x00000000)
#define RTD16xx_CHIP_A01 (0x00010000)

int get_rtd_chip_id(void) {
	int chip_id = CHIP_ID_RTD1619;
	return chip_id;
}
EXPORT_SYMBOL(get_rtd_chip_id);

int get_rtd_chip_revision(void) {
	int chip_revision = RTD_CHIP_A00;
	void __iomem *chip_revision_addr = ioremap(SB2_BASE_ADDR + CHIP_REV, 0x4);

	int val = readl(chip_revision_addr);

	iounmap(chip_revision_addr);

	switch (val) {
	case (RTD16xx_CHIP_A00):
		return RTD_CHIP_A00;
	case (RTD16xx_CHIP_A01):
		return RTD_CHIP_A01;
	default:
		printk("%s: Not define chip revision 0x%x\n", __func__, val);
	}
	return chip_revision;
}
EXPORT_SYMBOL(get_rtd_chip_revision);

/*
 * Register soc_device so that drivers using soc_device_match()
 * (e.g., rtk-sdcard) can identify the RTD1619 chip.
 */
static int __init rtd16xx_soc_device_init(void)
{
	struct soc_device_attribute *attrs;
	struct soc_device *soc_dev;

	attrs = kzalloc(sizeof(*attrs), GFP_KERNEL);
	if (!attrs)
		return -ENOMEM;

	attrs->family = "Realtek Thor";
	attrs->soc_id = "RTD1619";

	soc_dev = soc_device_register(attrs);
	if (IS_ERR(soc_dev)) {
		pr_err("rtd16xx: soc_device_register failed: %ld\n",
		       PTR_ERR(soc_dev));
		kfree(attrs);
		return PTR_ERR(soc_dev);
	}

	pr_info("rtd16xx: registered soc_device family='%s' soc_id='%s'\n",
		attrs->family, attrs->soc_id);
	return 0;
}
arch_initcall(rtd16xx_soc_device_init);
