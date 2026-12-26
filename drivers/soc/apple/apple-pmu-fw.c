// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * Apple Abbey/Club PMU firmware SPMI mailbox driver (ApplePMUFirmwareDriver).
 *
 * Grounded in kernelcache.mac16g.macho:
 * - ApplePMUFirmwareDriver::mailboxTransactionGated (0xfffffe0009c4a71c)
 * - ApplePMUFirmwareDriver::setCPMSRate             (0xfffffe0009c4ad78)
 * - ApplePMUFirmwareDriver::setCPMSVDDDroopThreshold(0xfffffe0009c4ae64)
 *
 * Shares the parent apple-spmi-nvmem regmap on the PMIC (0-0e Abbey), using
 * only the dedicated firmware-validated 11-byte mailbox at fw-mcom-address
 * (0x2b60 on J713 Abbey):
 *   +0x00..+0x04 : TRANSMIT0..4 (le32 payload + u8 opcode in 1..15)
 *   +0x05        : TRANSMIT_INTR (write 0x01 to ring PMU MCU doorbell)
 *   +0x06..+0x0a : RECEIVE0..4  (le32 response + u8 response opcode)
 *   +0x0a        : RECEIVE_EVENT (write 0x0f to clear before TX; read to ack)
 *
 * Note: On J713 (M4 MacBook Air), EDT /arm-io/nub-spmi0/btm omits
 * config-auto-rate-change-flag and /ppm omits function-btm-vthr, so macOS
 * never sends opcodes 0x04/0x05 (Abbey J713 firmware replies 0x03) and Abbey
 * streams IFtb + 0mtb/1mtb autonomously; host_irq (0x2b08) remains available.
 */

#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/interrupt.h>
#include <linux/jiffies.h>
#include <linux/kernel.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/regmap.h>
#include <linux/soc/apple/pmu-fw.h>
#include <linux/sysfs.h>
#include <linux/unaligned.h>

#define PMU_FW_MCOM_TX0		0x00
#define PMU_FW_MCOM_TX_INTR	0x05
#define PMU_FW_MCOM_RX0		0x06
#define PMU_FW_MCOM_RX_EVENT	0x0a

#define PMU_FW_OP_SET_CPMS_RATE	0x04
#define PMU_FW_OP_SET_VDD_DROOP	0x05
#define PMU_FW_RSP_CPMS_RATE	0x06
#define PMU_FW_RSP_VDD_DROOP	0x07

#define PMU_FW_TIMEOUT_MS	250
#define APPLE_PMU_FW_MAX_DEVS	2

struct apple_pmu_fw {
	struct device *dev;
	struct regmap *map;
	unsigned int index;
	u16 mcom_addr;
	u16 host_irq_addr;
	int irq;
	struct mutex lock;
	struct completion done;
	bool sleeping;
	bool suspended;
	bool has_auto_rate;
	bool has_vthr;
	u16 cpms_rate_ms;
	u32 vdd_droop_mv;
	u64 tx_count;
	u64 rx_count;
	u64 irq_count;
	int last_err;
	u8 last_rx[5];
};

static DEFINE_MUTEX(apple_pmu_fw_global_lock);
static struct apple_pmu_fw *apple_pmu_fw_devs[APPLE_PMU_FW_MAX_DEVS];

static irqreturn_t apple_pmu_fw_irq(int irq, void *data)
{
	struct apple_pmu_fw *fw = data;

	fw->irq_count++;
	if (READ_ONCE(fw->sleeping))
		complete(&fw->done);
	return IRQ_HANDLED;
}

static int apple_pmu_fw_xfer_locked(struct apple_pmu_fw *fw,
				    const u8 tx[5], u8 rx[5])
{
	unsigned int ev = 0;
	int ret;

	lockdep_assert_held(&fw->lock);

	if (fw->suspended)
		return -EBUSY;
	if (tx[4] < 1 || tx[4] > 15)
		return -EINVAL;

	reinit_completion(&fw->done);
	WRITE_ONCE(fw->sleeping, true);

	/* 1. Clear RECEIVE_EVENT (0x0f -> mcom + 0x0a) */
	ret = regmap_write(fw->map, fw->mcom_addr + PMU_FW_MCOM_RX_EVENT, 0x0f);
	if (ret)
		goto out;

	/* 2. Write 5-byte payload + opcode to TRANSMIT0..4 (mcom + 0x00) */
	ret = regmap_bulk_write(fw->map, fw->mcom_addr + PMU_FW_MCOM_TX0, tx, 5);
	if (ret)
		goto out;

	/* 3. Ring doorbell (0x01 -> TRANSMIT_INTR at mcom + 0x05) */
	ret = regmap_write(fw->map, fw->mcom_addr + PMU_FW_MCOM_TX_INTR, 0x01);
	if (ret)
		goto out;

	fw->tx_count++;

	/* 4. Wait for mailbox IRQ, with bounded polling fallback */
	if (fw->irq > 0) {
		if (!wait_for_completion_timeout(&fw->done,
						 msecs_to_jiffies(PMU_FW_TIMEOUT_MS))) {
			/* Check whether firmware replied without firing IRQ */
			ret = regmap_bulk_read(fw->map,
					       fw->mcom_addr + PMU_FW_MCOM_RX0,
					       rx, 5);
			if (ret)
				goto out;
			if (!rx[4]) {
				ret = -ETIMEDOUT;
				goto out;
			}
			goto ack_event;
		}
	} else {
		unsigned long deadline = jiffies + msecs_to_jiffies(100);

		for (;;) {
			ret = regmap_bulk_read(fw->map,
					       fw->mcom_addr + PMU_FW_MCOM_RX0,
					       rx, 5);
			if (ret)
				goto out;
			if (rx[4])
				goto ack_event;
			if (time_after(jiffies, deadline)) {
				ret = -ETIMEDOUT;
				goto out;
			}
			usleep_range(500, 1500);
		}
	}

	/* 5. Read 5-byte response from RECEIVE0..4 (mcom + 0x06) */
	ret = regmap_bulk_read(fw->map, fw->mcom_addr + PMU_FW_MCOM_RX0, rx, 5);
	if (ret)
		goto out;

ack_event:
	/* 6. Read RECEIVE_EVENT (mcom + 0x0a) to acknowledge */
	(void)regmap_read(fw->map, fw->mcom_addr + PMU_FW_MCOM_RX_EVENT, &ev);
	memcpy(fw->last_rx, rx, 5);
	fw->rx_count++;
	ret = 0;

out:
	WRITE_ONCE(fw->sleeping, false);
	fw->last_err = ret;
	return ret;
}

static int apple_pmu_fw_set_rate_inst(struct apple_pmu_fw *fw, u16 rate_ms)
{
	u8 tx[5] = {}, rx[5] = {};
	int ret;

	if (rate_ms < 1 || rate_ms > 1000)
		return -EINVAL;

	put_unaligned_le32((u32)rate_ms, tx);
	tx[4] = PMU_FW_OP_SET_CPMS_RATE;

	mutex_lock(&fw->lock);
	ret = apple_pmu_fw_xfer_locked(fw, tx, rx);
	if (!ret && rx[4] != PMU_FW_RSP_CPMS_RATE)
		ret = -EPROTO;
	if (!ret)
		fw->cpms_rate_ms = rate_ms;
	fw->last_err = ret;
	mutex_unlock(&fw->lock);
	return ret;
}

static int apple_pmu_fw_set_droop_inst(struct apple_pmu_fw *fw, u32 mv)
{
	u8 tx[5] = {}, rx[5] = {};
	int ret;

	if (mv < 6000 || mv > 30000)
		return -EINVAL;

	/* Q16.16 millivolts (AppleBTMAONPMUAgent::updateVthresold: mv << 16) */
	put_unaligned_le32(mv << 16, tx);
	tx[4] = PMU_FW_OP_SET_VDD_DROOP;

	mutex_lock(&fw->lock);
	ret = apple_pmu_fw_xfer_locked(fw, tx, rx);
	if (!ret && rx[4] != PMU_FW_RSP_VDD_DROOP)
		ret = -EPROTO;
	if (!ret)
		fw->vdd_droop_mv = mv;
	fw->last_err = ret;
	mutex_unlock(&fw->lock);
	return ret;
}

bool apple_pmu_fw_available(void)
{
	unsigned int i;
	bool avail = false;

	mutex_lock(&apple_pmu_fw_global_lock);
	for (i = 0; i < APPLE_PMU_FW_MAX_DEVS; i++) {
		if (apple_pmu_fw_devs[i]) {
			avail = true;
			break;
		}
	}
	mutex_unlock(&apple_pmu_fw_global_lock);
	return avail;
}
EXPORT_SYMBOL_GPL(apple_pmu_fw_available);

bool apple_pmu_fw_supports_auto_rate(void)
{
	unsigned int i;
	bool sup = false;

	mutex_lock(&apple_pmu_fw_global_lock);
	for (i = 0; i < APPLE_PMU_FW_MAX_DEVS; i++) {
		if (apple_pmu_fw_devs[i] && apple_pmu_fw_devs[i]->has_auto_rate) {
			sup = true;
			break;
		}
	}
	mutex_unlock(&apple_pmu_fw_global_lock);
	return sup;
}
EXPORT_SYMBOL_GPL(apple_pmu_fw_supports_auto_rate);

bool apple_pmu_fw_supports_vdd_droop(void)
{
	unsigned int i;
	bool sup = false;

	mutex_lock(&apple_pmu_fw_global_lock);
	for (i = 0; i < APPLE_PMU_FW_MAX_DEVS; i++) {
		if (apple_pmu_fw_devs[i] && apple_pmu_fw_devs[i]->has_vthr) {
			sup = true;
			break;
		}
	}
	mutex_unlock(&apple_pmu_fw_global_lock);
	return sup;
}
EXPORT_SYMBOL_GPL(apple_pmu_fw_supports_vdd_droop);

int apple_pmu_fw_set_cpms_rate(u16 rate_ms)
{
	unsigned int i;
	int ret = -ENODEV;

	mutex_lock(&apple_pmu_fw_global_lock);
	for (i = 0; i < APPLE_PMU_FW_MAX_DEVS; i++) {
		struct apple_pmu_fw *fw = apple_pmu_fw_devs[i];
		int err;

		if (!fw)
			continue;
		err = apple_pmu_fw_set_rate_inst(fw, rate_ms);
		if (ret == -ENODEV || err)
			ret = err;
	}
	mutex_unlock(&apple_pmu_fw_global_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(apple_pmu_fw_set_cpms_rate);

int apple_pmu_fw_set_vdd_droop_mv(u32 mv)
{
	unsigned int i;
	int ret = -ENODEV;

	mutex_lock(&apple_pmu_fw_global_lock);
	for (i = 0; i < APPLE_PMU_FW_MAX_DEVS; i++) {
		struct apple_pmu_fw *fw = apple_pmu_fw_devs[i];
		int err;

		if (!fw)
			continue;
		err = apple_pmu_fw_set_droop_inst(fw, mv);
		if (ret == -ENODEV || err)
			ret = err;
	}
	mutex_unlock(&apple_pmu_fw_global_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(apple_pmu_fw_set_vdd_droop_mv);

static int apple_pmu_fw_write_host_irq_inst(struct apple_pmu_fw *fw,
					    u8 trigger_id)
{
	int ret;

	mutex_lock(&fw->lock);
	if (fw->suspended) {
		ret = -EBUSY;
	} else {
		ret = regmap_write(fw->map, fw->host_irq_addr, trigger_id);
		fw->last_err = ret;
	}
	mutex_unlock(&fw->lock);
	return ret;
}

int apple_pmu_fw_write_host_irq(u8 trigger_id)
{
	unsigned int i;
	int ret = -ENODEV;

	mutex_lock(&apple_pmu_fw_global_lock);
	for (i = 0; i < APPLE_PMU_FW_MAX_DEVS; i++) {
		struct apple_pmu_fw *fw = apple_pmu_fw_devs[i];
		int err;

		if (!fw)
			continue;
		err = apple_pmu_fw_write_host_irq_inst(fw, trigger_id);
		if (ret == -ENODEV || err)
			ret = err;
	}
	mutex_unlock(&apple_pmu_fw_global_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(apple_pmu_fw_write_host_irq);

static ssize_t host_irq_store(struct device *dev,
			      struct device_attribute *attr,
			      const char *buf, size_t count)
{
	struct apple_pmu_fw *fw = dev_get_drvdata(dev);
	u8 val;
	int ret;

	ret = kstrtou8(buf, 0, &val);
	if (ret)
		return ret;
	ret = apple_pmu_fw_write_host_irq_inst(fw, val);
	return ret ? ret : count;
}
static DEVICE_ATTR_WO(host_irq);

static ssize_t cpms_rate_ms_show(struct device *dev,
				 struct device_attribute *attr, char *buf)
{
	struct apple_pmu_fw *fw = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%u\n", READ_ONCE(fw->cpms_rate_ms));
}

static ssize_t cpms_rate_ms_store(struct device *dev,
				  struct device_attribute *attr,
				  const char *buf, size_t count)
{
	struct apple_pmu_fw *fw = dev_get_drvdata(dev);
	u16 val;
	int ret;

	ret = kstrtou16(buf, 0, &val);
	if (ret)
		return ret;
	ret = apple_pmu_fw_set_rate_inst(fw, val);
	return ret ? ret : count;
}
static DEVICE_ATTR_RW(cpms_rate_ms);

static ssize_t vdd_droop_mv_show(struct device *dev,
				 struct device_attribute *attr, char *buf)
{
	struct apple_pmu_fw *fw = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%u\n", READ_ONCE(fw->vdd_droop_mv));
}

static ssize_t vdd_droop_mv_store(struct device *dev,
				  struct device_attribute *attr,
				  const char *buf, size_t count)
{
	struct apple_pmu_fw *fw = dev_get_drvdata(dev);
	u32 val;
	int ret;

	ret = kstrtou32(buf, 0, &val);
	if (ret)
		return ret;
	ret = apple_pmu_fw_set_droop_inst(fw, val);
	return ret ? ret : count;
}
static DEVICE_ATTR_RW(vdd_droop_mv);

static ssize_t status_show(struct device *dev,
			   struct device_attribute *attr, char *buf)
{
	struct apple_pmu_fw *fw = dev_get_drvdata(dev);

	return sysfs_emit(buf,
			  "mcom=0x%04x host_irq=0x%04x irq=%d tx=%llu rx=%llu irqs=%llu rate_ms=%u droop_mv=%u last_err=%d rx_raw=%02x%02x%02x%02x:%02x\n",
			  fw->mcom_addr, fw->host_irq_addr, fw->irq,
			  fw->tx_count, fw->rx_count, fw->irq_count,
			  fw->cpms_rate_ms, fw->vdd_droop_mv, fw->last_err,
			  fw->last_rx[0], fw->last_rx[1], fw->last_rx[2],
			  fw->last_rx[3], fw->last_rx[4]);
}
static DEVICE_ATTR_RO(status);

static struct attribute *apple_pmu_fw_attrs[] = {
	&dev_attr_cpms_rate_ms.attr,
	&dev_attr_vdd_droop_mv.attr,
	&dev_attr_host_irq.attr,
	&dev_attr_status.attr,
	NULL,
};
ATTRIBUTE_GROUPS(apple_pmu_fw);

static void apple_pmu_fw_unregister(void *data)
{
	struct apple_pmu_fw *fw = data;
	unsigned int i;

	mutex_lock(&apple_pmu_fw_global_lock);
	for (i = 0; i < APPLE_PMU_FW_MAX_DEVS; i++) {
		if (apple_pmu_fw_devs[i] == fw)
			apple_pmu_fw_devs[i] = NULL;
	}
	mutex_unlock(&apple_pmu_fw_global_lock);
}

static int apple_pmu_fw_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct apple_pmu_fw *fw;
	u32 mcom = 0x2b60, hirq = 0x2b08, idx = 0;
	unsigned int slot;
	int ret;

	fw = devm_kzalloc(dev, sizeof(*fw), GFP_KERNEL);
	if (!fw)
		return -ENOMEM;

	fw->dev = dev;
	fw->map = dev_get_regmap(dev->parent, NULL);
	if (!fw->map)
		return dev_err_probe(dev, -EPROBE_DEFER, "PMIC regmap unavailable\n");

	of_property_read_u32(dev->of_node, "apple,mcom-address", &mcom);
	of_property_read_u32(dev->of_node, "apple,host-irq-address", &hirq);
	if (mcom > 0xfff0)
		return -EINVAL;
	fw->mcom_addr = (u16)mcom;
	fw->host_irq_addr = (u16)hirq;
	fw->has_auto_rate = of_property_read_bool(dev->of_node, "apple,btm-auto-rate");
	fw->has_vthr = of_property_read_bool(dev->of_node, "apple,btm-vthr");

	ret = devm_mutex_init(dev, &fw->lock);
	if (ret)
		return ret;
	init_completion(&fw->done);

	fw->irq = platform_get_irq_optional(pdev, 0);
	if (fw->irq == -EPROBE_DEFER)
		return -EPROBE_DEFER;
	if (fw->irq > 0) {
		ret = devm_request_threaded_irq(dev, fw->irq, NULL,
						apple_pmu_fw_irq,
						IRQF_ONESHOT,
						"apple-pmu-fw", fw);
		if (ret) {
			dev_warn(dev, "SPMI mailbox IRQ %d unavailable (%d), using poll\n",
				 fw->irq, ret);
			fw->irq = 0;
		}
	} else {
		fw->irq = 0;
	}

	platform_set_drvdata(pdev, fw);
	mutex_lock(&apple_pmu_fw_global_lock);
	if (!of_property_read_u32(dev->of_node, "apple,pmu-index", &idx) &&
	    idx < APPLE_PMU_FW_MAX_DEVS && !apple_pmu_fw_devs[idx]) {
		slot = idx;
	} else {
		for (slot = 0; slot < APPLE_PMU_FW_MAX_DEVS; slot++) {
			if (!apple_pmu_fw_devs[slot])
				break;
		}
	}
	if (slot >= APPLE_PMU_FW_MAX_DEVS) {
		mutex_unlock(&apple_pmu_fw_global_lock);
		return -ENOSPC;
	}
	fw->index = slot;
	apple_pmu_fw_devs[slot] = fw;
	mutex_unlock(&apple_pmu_fw_global_lock);

	ret = devm_add_action_or_reset(dev, apple_pmu_fw_unregister, fw);
	if (ret)
		return ret;

	device_enable_async_suspend(dev);
	dev_info(dev, "PMU%u firmware mailbox ready (mcom=0x%04x, irq=%d, auto_rate=%u, vthr=%u)\n",
		 fw->index, fw->mcom_addr, fw->irq,
		 fw->has_auto_rate, fw->has_vthr);
	return 0;
}

static int apple_pmu_fw_suspend(struct device *dev)
{
	struct apple_pmu_fw *fw = dev_get_drvdata(dev);

	mutex_lock(&fw->lock);
	fw->suspended = true;
	mutex_unlock(&fw->lock);
	return 0;
}

static int apple_pmu_fw_resume(struct device *dev)
{
	struct apple_pmu_fw *fw = dev_get_drvdata(dev);

	mutex_lock(&fw->lock);
	fw->suspended = false;
	mutex_unlock(&fw->lock);
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(apple_pmu_fw_pm_ops,
				apple_pmu_fw_suspend, apple_pmu_fw_resume);

static const struct of_device_id apple_pmu_fw_of_match[] = {
	{ .compatible = "apple,abbey-pmu-fw" },
	{ .compatible = "apple,pmu-fw" },
	{}
};
MODULE_DEVICE_TABLE(of, apple_pmu_fw_of_match);

static struct platform_driver apple_pmu_fw_driver = {
	.probe = apple_pmu_fw_probe,
	.driver = {
		.name = "apple-pmu-fw",
		.of_match_table = apple_pmu_fw_of_match,
		.dev_groups = apple_pmu_fw_groups,
		.pm = pm_sleep_ptr(&apple_pmu_fw_pm_ops),
	},
};
module_platform_driver(apple_pmu_fw_driver);

MODULE_DESCRIPTION("Apple Abbey PMU firmware SPMI mailbox driver");
MODULE_LICENSE("Dual MIT/GPL");
