// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * Apple always-on power telemetry (AON PTD).
 *
 * Firmware publishes battery measurements and a package thermal budget in
 * separate records. Read only the records named by the device tree through
 * the fourth (peek) aperture, which does not consume updates.
 */

#include <linux/align.h>
#include <linux/bitfield.h>
#include <linux/hwmon.h>
#include <linux/io.h>
#include <linux/kernel.h>
#include <linux/ktime.h>
#include <linux/limits.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/soc/apple/aon-ptd.h>
#include <linux/string.h>
#include <linux/sysfs.h>
#include <linux/units.h>

#define PTD_PEEK_WINDOW		3
#define PTD_SLOT_SIZE		16

/* The battery record: "IFtb", layout version 1, four slots. */
#define PTD_BATT_ID		0x49467462
#define PTD_BATT_MIN_SLOTS	4

#define PTD_BUDGET_ID		0x32504352 /* directory bytes "2PCR" */
#define PTD_BUDGET_VALID	BIT_ULL(1)

/* Words read, from byte 0x10 of the record; see enum ptd_batt_word. */
#define PTD_BATT_FIRST		0x10
#define PTD_BATT_WORDS		2

/* Two identical back-to-back reads make a sample; give up after this many. */
#define PTD_READ_TRIES		8
/* Serve repeated sysfs reads from one sample instead of polling MMIO. */
#define PTD_CACHE_NS		(10 * NSEC_PER_MSEC)

enum ptd_batt_word {
	PTD_BATT_VOLT,		/* 0x10: unsigned Q16.16 millivolts */
	PTD_SYS_POWER,		/* 0x14: unsigned Q16.16 watts */
};

struct apple_ptd_sample {
	u64 word[2];
};

typedef void (*apple_ptd_read_fn)(void *ctx, struct apple_ptd_sample *out);

struct apple_ptd {
	void __iomem *battery;
	void __iomem *budget;
	void __iomem *btm_wc;
	void __iomem *btm_vdd;
	void __iomem *btm_pi[4];
	u32 battery_slots;
	u32 btm_wc_slots;
	u32 btm_vdd_slots;
	u32 btm_pi_slots[4];
	struct mutex lock;	/* protects sample, valid and stamp */
	struct apple_ptd_sample sample;
	bool valid;
	ktime_t stamp;
};

struct apple_ptd_record {
	u32 id;
	u32 version;
	u32 start;
	u32 slots;
};

static int apple_ptd_validate(const struct apple_ptd_record *battery,
			      const struct apple_ptd_record *budget,
			      resource_size_t window)
{
	u64 capacity = window / PTD_SLOT_SIZE;
	u64 battery_end = 0;

	if (!battery && !budget)
		return -ENODEV;

	if (battery) {
		battery_end = (u64)battery->start + battery->slots;
		if (battery->id != PTD_BATT_ID || battery->version != 1 ||
		    battery->slots < PTD_BATT_MIN_SLOTS ||
		    battery_end > capacity ||
		    (u64)battery->start * PTD_SLOT_SIZE > U32_MAX)
			return -EINVAL;
	}

	if (budget) {
		if (budget->id != PTD_BUDGET_ID || budget->version != 1 ||
		    budget->slots != 1 || budget->start >= capacity ||
		    (u64)budget->start * PTD_SLOT_SIZE > U32_MAX)
			return -EINVAL;
		if (battery && budget->start >= battery->start && budget->start < battery_end)
			return -EINVAL;
	}

	return 0;
}

/*
 * The producer updates the record while we read it, and nothing orders a
 * multi-word read against that. Take a sample only when two back-to-back
 * reads agree.
 */
static int apple_ptd_stable_read(apple_ptd_read_fn read, void *ctx,
				 struct apple_ptd_sample *out)
{
	struct apple_ptd_sample a, b;
	unsigned int i;

	for (i = 0; i < PTD_READ_TRIES; i++) {
		read(ctx, &a);
		read(ctx, &b);
		if (!memcmp(&a, &b, sizeof(a))) {
			*out = a;
			return 0;
		}
	}
	return -EAGAIN;
}

/* Unsigned Q16.16 to @scale units per unit, truncated. */
static int apple_ptd_uq16(u32 raw, u32 scale, long *val)
{
	u64 v = ((u64)raw * scale) >> 16;

	if (v > LONG_MAX)
		return -EOVERFLOW;
	*val = v;
	return 0;
}

static int apple_ptd_convert(const struct apple_ptd_sample *s,
			     enum hwmon_sensor_types type, int channel,
			     long *val)
{
	if (channel)
		return -EOPNOTSUPP;

	switch (type) {
	case hwmon_in:
		/* The voltage word is already in millivolts. */
		return apple_ptd_uq16(s->word[PTD_BATT_VOLT], 1, val);
	case hwmon_power:
		return apple_ptd_uq16(s->word[PTD_SYS_POWER], MICRO, val);
	case hwmon_curr: {
		long mv = 0, uw = 0;
		int ret;

		ret = apple_ptd_uq16(s->word[PTD_BATT_VOLT], 1, &mv);
		if (ret)
			return ret;
		ret = apple_ptd_uq16(s->word[PTD_SYS_POWER], MICRO, &uw);
		if (ret)
			return ret;
		*val = mv > 0 ? (uw / mv) : 0;
		return 0;
	}
	default:
		return -EOPNOTSUPP;
	}
}

static void apple_ptd_peek(void *ctx, struct apple_ptd_sample *out)
{
	struct apple_ptd *ptd = ctx;
	void __iomem *base = ptd->battery + PTD_BATT_FIRST;
	unsigned int i;

	for (i = 0; i < PTD_BATT_WORDS; i++)
		out->word[i] = readl(base + 4 * i);
}

static void apple_ptd_peek_budget(void *ctx, struct apple_ptd_sample *out)
{
	struct apple_ptd *ptd = ctx;

	out->word[0] = readq(ptd->budget);
	out->word[1] = readq(ptd->budget + sizeof(u64));
}

/* Convert positive finite binary16 watts to whole microwatts. */
static int apple_ptd_budget_uw(const struct apple_ptd_sample *s, u64 *value)
{
	u16 raw = s->word[0];
	int exponent = FIELD_GET(GENMASK(14, 10), raw);
	u64 mantissa = FIELD_GET(GENMASK(9, 0), raw);
	int shift;

	if (!(s->word[1] & PTD_BUDGET_VALID) || !raw ||
	    (raw & BIT(15)) || exponent == 31)
		return -ENODATA;

	if (exponent)
		mantissa += BIT(10);
	shift = max(exponent, 1) - 25;
	mantissa *= MICRO;
	*value = shift < 0 ? mantissa >> -shift : mantissa << shift;
	return 0;
}

static int apple_ptd_read(struct device *dev, enum hwmon_sensor_types type,
			  u32 attr, int channel, long *val)
{
	struct apple_ptd *ptd = dev_get_drvdata(dev);
	ktime_t now = ktime_get_boottime();
	struct apple_ptd_sample sample;
	u64 budget;
	int ret = 0;

	if (type == hwmon_power && attr == hwmon_power_cap) {
		ret = apple_ptd_stable_read(apple_ptd_peek_budget, ptd, &sample);
		if (ret)
			return ret;
		ret = apple_ptd_budget_uw(&sample, &budget);
		if (!ret)
			*val = budget;
		return ret;
	}

	mutex_lock(&ptd->lock);
	if (!ptd->valid || ktime_to_ns(ktime_sub(now, ptd->stamp)) >= PTD_CACHE_NS) {
		ret = apple_ptd_stable_read(apple_ptd_peek, ptd, &ptd->sample);
		ptd->valid = !ret;
		ptd->stamp = now;
	}
	if (!ret)
		ret = apple_ptd_convert(&ptd->sample, type, channel, val);
	mutex_unlock(&ptd->lock);
	return ret;
}

static int apple_ptd_read_string(struct device *dev,
				 enum hwmon_sensor_types type, u32 attr,
				 int channel, const char **str)
{
	const struct apple_ptd *ptd = dev_get_drvdata(dev);

	if (type == hwmon_in)
		*str = "Battery";
	else if (type == hwmon_curr)
		*str = "Battery current";
	else if (ptd->battery && !channel)
		*str = "Battery power";
	else
		*str = "Package Thermal Budget";
	return 0;
}

static umode_t apple_ptd_is_visible(const void *data,
				    enum hwmon_sensor_types type, u32 attr,
				    int channel)
{
	const struct apple_ptd *ptd = data;

	if (type == hwmon_in || type == hwmon_curr)
		return ptd->battery ? 0444 : 0;
	if (type != hwmon_power)
		return 0;
	if (!channel && ptd->battery)
		return attr == hwmon_power_cap ? 0 : 0444;
	if (ptd->budget && channel == !!ptd->battery && attr != hwmon_power_input)
		return 0444;
	return 0;
}

static const struct hwmon_channel_info * const apple_ptd_info[] = {
	HWMON_CHANNEL_INFO(in, HWMON_I_INPUT | HWMON_I_LABEL),
	HWMON_CHANNEL_INFO(curr, HWMON_C_INPUT | HWMON_C_LABEL),
	HWMON_CHANNEL_INFO(power, HWMON_P_INPUT | HWMON_P_CAP | HWMON_P_LABEL,
			   HWMON_P_CAP | HWMON_P_LABEL),
	NULL
};

static const struct hwmon_ops apple_ptd_ops = {
	.is_visible = apple_ptd_is_visible,
	.read = apple_ptd_read,
	.read_string = apple_ptd_read_string,
};

static const struct hwmon_chip_info apple_ptd_chip = {
	.ops = &apple_ptd_ops,
	.info = apple_ptd_info,
};

static int apple_ptd_parse(struct device_node *np, const char *name,
			   struct apple_ptd_record *record)
{
	u32 row[4];
	int ret;

	ret = of_property_read_variable_u32_array(np, name, row, ARRAY_SIZE(row),
						  ARRAY_SIZE(row));
	if (ret < 0)
		return -EINVAL;

	record->id = row[0];
	record->version = row[1];
	record->start = row[2];
	record->slots = row[3];
	return 0;
}

static DEFINE_MUTEX(apple_ptd_budget_lock);
static struct apple_ptd *apple_ptd_budget_dev;

static void apple_ptd_budget_unregister(void *data)
{
	struct apple_ptd *ptd = data;

	mutex_lock(&apple_ptd_budget_lock);
	if (apple_ptd_budget_dev == ptd)
		apple_ptd_budget_dev = NULL;
	mutex_unlock(&apple_ptd_budget_lock);
}

/**
 * apple_aon_ptd_read_power_budget_mw() - read firmware package thermal budget
 * @mw: receives the package thermal budget in milliwatts on success
 *
 * Reads the AON-PTD "2PCR" (RCP2) peek record published by SMC firmware.
 * Return: 0 on success, -ENODEV if no budget record is bound, -ENODATA if
 * the record is invalid/empty, or -EAGAIN if unstable.
 */
int apple_aon_ptd_read_power_budget_mw(unsigned int *mw)
{
	struct apple_ptd_sample sample;
	u64 uw;
	int ret;

	if (!mw)
		return -EINVAL;

	mutex_lock(&apple_ptd_budget_lock);
	if (!apple_ptd_budget_dev || !apple_ptd_budget_dev->budget) {
		ret = -ENODEV;
		goto out;
	}
	ret = apple_ptd_stable_read(apple_ptd_peek_budget,
				    apple_ptd_budget_dev, &sample);
	if (ret)
		goto out;
	ret = apple_ptd_budget_uw(&sample, &uw);
	if (!ret) {
		u64 m = uw / 1000ULL;

		*mw = m > UINT_MAX ? UINT_MAX : (unsigned int)m;
	}
out:
	mutex_unlock(&apple_ptd_budget_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(apple_aon_ptd_read_power_budget_mw);

/**
 * apple_aon_ptd_read_battery() - read live AON-PTD "IFtb" battery telemetry
 * @voltage_mv: receives filtered battery voltage in mV
 * @power_mw: receives filtered battery-side power in mW
 *
 * Reads the hardware-updated "IFtb" peek record with zero SMC IPC.
 */
int apple_aon_ptd_read_battery_full(struct apple_aon_ptd_battery *out)
{
	struct apple_ptd_sample sample;
	long mv = 0, uw = 0;
	int ret;

	if (!out)
		return -EINVAL;
	memset(out, 0, sizeof(*out));

	mutex_lock(&apple_ptd_budget_lock);
	if (!apple_ptd_budget_dev || !apple_ptd_budget_dev->battery) {
		ret = -ENODEV;
		goto out;
	}
	ret = apple_ptd_stable_read(apple_ptd_peek, apple_ptd_budget_dev,
				    &sample);
	if (ret)
		goto out;
	ret = apple_ptd_convert(&sample, hwmon_in, 0, &mv);
	if (!ret)
		ret = apple_ptd_convert(&sample, hwmon_power, 0, &uw);
	if (!ret) {
		out->voltage_mv = mv > 0 ? (unsigned int)mv : 0;
		out->power_mw = uw > 0 ? (unsigned int)(uw / 1000L) : 0;
		out->current_ma = (mv > 0 && uw > 0) ? (unsigned int)(uw / mv) : 0;
	}
out:
	mutex_unlock(&apple_ptd_budget_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(apple_aon_ptd_read_battery_full);

int apple_aon_ptd_read_battery(unsigned int *voltage_mv, unsigned int *power_mw)
{
	struct apple_aon_ptd_battery b;
	int ret;

	if (!voltage_mv || !power_mw)
		return -EINVAL;
	ret = apple_aon_ptd_read_battery_full(&b);
	if (ret)
		return ret;
	*voltage_mv = b.voltage_mv;
	*power_mw = b.power_mw;
	return 0;
}
EXPORT_SYMBOL_GPL(apple_aon_ptd_read_battery);

static int apple_ptd_stable_slots(void __iomem *base, unsigned int nslots,
				  u32 *words_out)
{
	u32 a[8], b[8];
	unsigned int i, s;

	if (!base || !nslots || nslots > 4)
		return -ENODEV;

	for (i = 0; i < PTD_READ_TRIES; i++) {
		for (s = 0; s < nslots; s++) {
			a[s * 2] = readl(base + s * PTD_SLOT_SIZE);
			a[s * 2 + 1] = readl(base + s * PTD_SLOT_SIZE + 4);
		}
		for (s = 0; s < nslots; s++) {
			b[s * 2] = readl(base + s * PTD_SLOT_SIZE);
			b[s * 2 + 1] = readl(base + s * PTD_SLOT_SIZE + 4);
		}
		if (!memcmp(a, b, nslots * 2 * sizeof(u32))) {
			memcpy(words_out, a, nslots * 2 * sizeof(u32));
			return 0;
		}
	}
	return -EAGAIN;
}

static int apple_ptd_sq16_scale(u32 raw, s64 scale)
{
	s64 v = ((s64)(s32)raw * scale) >> 16;

	return clamp_t(s64, v, INT_MIN, INT_MAX);
}

/**
 * apple_aon_ptd_read_btm() - read Abbey BTM peek records (IFtb, CWtb, 0vtb)
 * @out: receives filtered battery, worst-case peak/droop, and VddMain telemetry
 *
 * Uses strictly the read-only peek aperture (reg[3], zero side effects, zero
 * SMC IPC), matching AppleBTMAONPMUAgent::readFilterData / readWorstCaseData /
 * readVddMainData.
 */
int apple_aon_ptd_read_btm(struct apple_aon_ptd_btm *out)
{
	u32 w[8];
	int ret;

	if (!out)
		return -EINVAL;
	memset(out, 0, sizeof(*out));

	mutex_lock(&apple_ptd_budget_lock);
	if (!apple_ptd_budget_dev || !apple_ptd_budget_dev->battery) {
		ret = -ENODEV;
		goto out;
	}

	/* IFtb: slot 0 = (filt_mv, filt_i_a), slot 1 = (batt_mv, batt_p_w) */
	ret = apple_ptd_stable_slots(apple_ptd_budget_dev->battery, 2, w);
	if (ret)
		goto out;
	out->filt_mv = w[0] >> 16;
	out->filt_ma = apple_ptd_sq16_scale(w[1], 1000);
	out->batt_mv = w[2] >> 16;
	out->batt_mw = (unsigned int)(((u64)w[3] * 1000ULL) >> 16);

	/* 0mtb..3mtb (1 slot each): primary & secondary PMU PI droop controllers */
	{
		unsigned int ch;

		for (ch = 0; ch < ARRAY_SIZE(apple_ptd_budget_dev->btm_pi); ch++) {
			u32 pi_w[2];
			int integ;
			u32 eff;

			if (!apple_ptd_budget_dev->btm_pi[ch])
				continue;
			if (apple_ptd_stable_slots(apple_ptd_budget_dev->btm_pi[ch],
						   1, pi_w))
				continue;
			/*
			 * AppleBTMAONPMUAgent::readPICtrl (0xfffffe00091d7014):
			 * w[0] = signed Q16.16 integrator * 1e6
			 * w[1] & 0xffffff = unsigned Q8.16 control effort * 1e6
			 */
			integ = clamp_t(int, apple_ptd_sq16_scale(pi_w[0], 1000000LL),
					-1000000, 1000000);
			eff = min_t(u64,
				    (((u64)(pi_w[1] & 0xffffffU) * 1000000ULL) >> 16),
				    1000000ULL);
			if (!out->pi_valid || eff > out->pi_eff_ppm) {
				out->pi_valid = true;
				out->pi_eff_ppm = eff;
				out->pi_int_ppm = integ;
			}
		}
	}

	/* CWtb (3 slots): peak I, V@peakI, flags, min V droop, I@minV, flags */
	if (apple_ptd_budget_dev->btm_wc &&
	    apple_ptd_budget_dev->btm_wc_slots >= 3 &&
	    !apple_ptd_stable_slots(apple_ptd_budget_dev->btm_wc, 3, w)) {
		unsigned int min_mv = w[3] >> 16;

		if (min_mv >= 6000 && min_mv <= 30000) {
			out->wc_valid = true;
			out->wc_peak_ma = apple_ptd_sq16_scale(w[0], 1000);
			out->wc_v_at_peak_mv = w[1] >> 16;
			out->wc_min_mv = min_mv;
			out->wc_i_at_min_ma = apple_ptd_sq16_scale(w[4], 1000);
		}
	}

	/* 0vtb (1 slot): VddMain1 (Q16.16 mV), VddMain2 (Q16.16 mV) */
	if (apple_ptd_budget_dev->btm_vdd &&
	    !apple_ptd_stable_slots(apple_ptd_budget_dev->btm_vdd, 1, w)) {
		int v1 = apple_ptd_sq16_scale(w[0], 1);
		int v2 = apple_ptd_sq16_scale(w[1], 1);

		if (v1 >= 2000 && v1 <= 30000) {
			out->vdd_valid = true;
			out->vdd_main_1_mv = v1;
			out->vdd_main_2_mv = v2;
		}
	}
out:
	mutex_unlock(&apple_ptd_budget_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(apple_aon_ptd_read_btm);

static ssize_t apple_ptd_dump_words(void __iomem *base, u32 slots, char *buf)
{
	unsigned int i, nwords;
	int len = 0;

	if (!base || !slots)
		return -ENODEV;
	nwords = min_t(unsigned int, slots * (PTD_SLOT_SIZE / 4), 64U);
	for (i = 0; i < nwords; i++)
		len += sysfs_emit_at(buf, len, "%s0x%08x",
				     (i % 4 == 0) ? (i ? "\n" : "") : " ",
				     readl(base + i * 4));
	len += sysfs_emit_at(buf, len, "\n");
	return len;
}

static ssize_t iftb_raw_show(struct device *dev, struct device_attribute *attr,
			     char *buf)
{
	struct apple_ptd *ptd = dev_get_drvdata(dev);

	return apple_ptd_dump_words(ptd->battery, ptd->battery_slots, buf);
}
static DEVICE_ATTR_RO(iftb_raw);

static ssize_t cwtb_raw_show(struct device *dev, struct device_attribute *attr,
			     char *buf)
{
	struct apple_ptd *ptd = dev_get_drvdata(dev);

	return apple_ptd_dump_words(ptd->btm_wc, ptd->btm_wc_slots, buf);
}
static DEVICE_ATTR_RO(cwtb_raw);

static ssize_t vdd_raw_show(struct device *dev, struct device_attribute *attr,
			    char *buf)
{
	struct apple_ptd *ptd = dev_get_drvdata(dev);

	return apple_ptd_dump_words(ptd->btm_vdd, ptd->btm_vdd_slots, buf);
}
static DEVICE_ATTR_RO(vdd_raw);

static ssize_t pi0_raw_show(struct device *dev, struct device_attribute *attr,
			    char *buf)
{
	struct apple_ptd *ptd = dev_get_drvdata(dev);

	return apple_ptd_dump_words(ptd->btm_pi[0], ptd->btm_pi_slots[0], buf);
}
static DEVICE_ATTR_RO(pi0_raw);

static ssize_t pi1_raw_show(struct device *dev, struct device_attribute *attr,
			    char *buf)
{
	struct apple_ptd *ptd = dev_get_drvdata(dev);

	return apple_ptd_dump_words(ptd->btm_pi[1], ptd->btm_pi_slots[1], buf);
}
static DEVICE_ATTR_RO(pi1_raw);

static struct attribute *apple_ptd_attrs[] = {
	&dev_attr_iftb_raw.attr,
	&dev_attr_cwtb_raw.attr,
	&dev_attr_vdd_raw.attr,
	&dev_attr_pi0_raw.attr,
	&dev_attr_pi1_raw.attr,
	NULL,
};

static umode_t apple_ptd_attr_is_visible(struct kobject *kobj,
					 struct attribute *attr, int n)
{
	struct apple_ptd *ptd = dev_get_drvdata(kobj_to_dev(kobj));

	if (attr == &dev_attr_iftb_raw.attr)
		return ptd->battery ? attr->mode : 0;
	if (attr == &dev_attr_cwtb_raw.attr)
		return ptd->btm_wc ? attr->mode : 0;
	if (attr == &dev_attr_vdd_raw.attr)
		return ptd->btm_vdd ? attr->mode : 0;
	if (attr == &dev_attr_pi0_raw.attr)
		return ptd->btm_pi[0] ? attr->mode : 0;
	if (attr == &dev_attr_pi1_raw.attr)
		return ptd->btm_pi[1] ? attr->mode : 0;
	return attr->mode;
}

static const struct attribute_group apple_ptd_attr_group = {
	.attrs = apple_ptd_attrs,
	.is_visible = apple_ptd_attr_is_visible,
};

static const struct attribute_group *apple_ptd_attr_groups[] = {
	&apple_ptd_attr_group,
	NULL,
};

static void apple_ptd_try_map_opt(struct device_node *np, const char *prop,
				  void __iomem *peek, resource_size_t window,
				  u32 min_slots, u32 max_slots,
				  void __iomem **base_out, u32 *slots_out)
{
	struct apple_ptd_record rec;
	u64 cap = window / PTD_SLOT_SIZE;

	if (!of_property_present(np, prop) || apple_ptd_parse(np, prop, &rec))
		return;
	if (rec.slots < min_slots || rec.slots > max_slots ||
	    (u64)rec.start + rec.slots > cap)
		return;
	*base_out = peek + (u64)rec.start * PTD_SLOT_SIZE;
	*slots_out = rec.slots;
}

static int apple_ptd_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct apple_ptd_record battery, budget;
	struct device_node *np = dev->of_node;
	bool has_battery, has_budget;
	void __iomem *peek;
	struct device *hwmon;
	struct apple_ptd *ptd;
	struct resource *res;
	int ret;

	has_battery = of_property_present(np, "apple,battery-record");
	has_budget = of_property_present(np, "apple,power-budget-record");
	if (!has_budget && !has_battery)
		return -ENODEV;
	if (has_battery && apple_ptd_parse(np, "apple,battery-record", &battery))
		return dev_err_probe(dev, -EINVAL, "invalid battery record row\n");
	if (has_budget && apple_ptd_parse(np, "apple,power-budget-record", &budget))
		return dev_err_probe(dev, -EINVAL, "invalid budget record row\n");

	ptd = devm_kzalloc(dev, sizeof(*ptd), GFP_KERNEL);
	if (!ptd)
		return -ENOMEM;

	res = platform_get_resource(pdev, IORESOURCE_MEM, PTD_PEEK_WINDOW);
	if (!res)
		return dev_err_probe(dev, -EINVAL, "no peek window\n");
	if (has_budget && !IS_ALIGNED(res->start, sizeof(u64)))
		return dev_err_probe(dev, -EINVAL, "misaligned peek window\n");

	ret = apple_ptd_validate(has_battery ? &battery : NULL,
				 has_budget ? &budget : NULL, resource_size(res));
	if (ret)
		return dev_err_probe(dev, ret, "invalid telemetry record layout\n");

	peek = devm_ioremap_resource(dev, res);
	if (IS_ERR(peek))
		return PTR_ERR(peek);
	if (has_battery) {
		ptd->battery = peek + (u64)battery.start * PTD_SLOT_SIZE;
		ptd->battery_slots = battery.slots;
	}
	if (has_budget)
		ptd->budget = peek + (u64)budget.start * PTD_SLOT_SIZE;
	apple_ptd_try_map_opt(np, "apple,btm-wc-record", peek, resource_size(res),
			      3, 8, &ptd->btm_wc, &ptd->btm_wc_slots);
	apple_ptd_try_map_opt(np, "apple,btm-vdd-record", peek, resource_size(res),
			      1, 4, &ptd->btm_vdd, &ptd->btm_vdd_slots);
	apple_ptd_try_map_opt(np, "apple,btm-pi0-record", peek, resource_size(res),
			      1, 2, &ptd->btm_pi[0], &ptd->btm_pi_slots[0]);
	apple_ptd_try_map_opt(np, "apple,btm-pi1-record", peek, resource_size(res),
			      1, 2, &ptd->btm_pi[1], &ptd->btm_pi_slots[1]);
	apple_ptd_try_map_opt(np, "apple,btm-pi2-record", peek, resource_size(res),
			      1, 2, &ptd->btm_pi[2], &ptd->btm_pi_slots[2]);
	apple_ptd_try_map_opt(np, "apple,btm-pi3-record", peek, resource_size(res),
			      1, 2, &ptd->btm_pi[3], &ptd->btm_pi_slots[3]);

	ret = devm_mutex_init(dev, &ptd->lock);
	if (ret)
		return ret;

	platform_set_drvdata(pdev, ptd);
	hwmon = devm_hwmon_device_register_with_info(dev, "apple_aon_ptd", ptd,
						     &apple_ptd_chip,
						     apple_ptd_attr_groups);
	if (IS_ERR(hwmon))
		return PTR_ERR(hwmon);

	if (has_budget || has_battery) {
		mutex_lock(&apple_ptd_budget_lock);
		apple_ptd_budget_dev = ptd;
		mutex_unlock(&apple_ptd_budget_lock);
		ret = devm_add_action_or_reset(dev, apple_ptd_budget_unregister, ptd);
		if (ret)
			return ret;
	}

	device_enable_async_suspend(dev);
	return 0;
}

static const struct of_device_id apple_ptd_of_match[] = {
	{ .compatible = "apple,t6041-aon-ptd" },
	{ .compatible = "apple,t6050-aon-ptd" },
	{ .compatible = "apple,t8132-aon-ptd" },
	{ .compatible = "apple,t8142-aon-ptd" },
	{ .compatible = "apple,t8152-aon-ptd" },
	{}
};
MODULE_DEVICE_TABLE(of, apple_ptd_of_match);

static struct platform_driver apple_ptd_driver = {
	.probe = apple_ptd_probe,
	.driver = {
		.name = "apple-aon-ptd-hwmon",
		.of_match_table = apple_ptd_of_match,
	},
};
module_platform_driver(apple_ptd_driver);

#if IS_ENABLED(CONFIG_SENSORS_APPLE_AON_PTD_KUNIT_TEST)
#include "apple-aon-ptd-hwmon-test.c"
#endif

MODULE_DESCRIPTION("Apple AON PTD read-only power telemetry");
MODULE_LICENSE("Dual MIT/GPL");
