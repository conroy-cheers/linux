// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * Apple SMC Power/Battery Management Driver
 *
 * This driver exposes battery telemetry (voltage, current, temperature, health)
 * and AC adapter status provided by the Apple SMC (System Management Controller)
 * on Apple Silicon systems.
 *
 * Copyright The Asahi Linux Contributors
 */

#include <linux/bitfield.h>
#include <linux/ctype.h>
#include <linux/delay.h>
#include <linux/devm-helpers.h>
#include <linux/ktime.h>
#include <linux/limits.h>
#include <linux/math64.h>
#include <linux/minmax.h>
#include <linux/module.h>
#include <linux/mfd/macsmc.h>
#include <linux/mutex.h>
#include <linux/notifier.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/power_supply.h>
#include <linux/reboot.h>
#include <linux/seq_buf.h>
#include <linux/soc/apple/macsmc-battery.h>
#include <linux/suspend.h>
#include <linux/sysfs.h>
#include <linux/umh.h>
#include <linux/workqueue.h>

#include <kunit/static_stub.h>

#define MAX_STRING_LENGTH 256

/*
 * The SMC reports charge in mAh (Coulombs) but energy in mWh (Joules).
 * We lack a register for "Nominal Voltage" or "Energy Accumulator".
 * We use a fixed 3.8V/cell constant to approximate energy stats for userspace,
 * derived from empirical data across supported MacBook models.
 */
#define MACSMC_NOMINAL_CELL_VOLTAGE_MV 3800

/* SMC Key Flags */
#define CHNC_BATTERY_FULL	BIT(0)
#define CHNC_NO_CHARGER		BIT(7)
#define CHNC_NOCHG_CH0C		BIT(14)
#define CHNC_NOCHG_CH0B_CH0K	BIT(15)
#define CHNC_BATTERY_FULL_2	BIT(18)
#define CHNC_BMS_BUSY		BIT(23)
#define CHNC_CHLS_LIMIT		BIT(24)
#define CHNC_NOAC_CH0J		BIT(53)
#define CHNC_NOAC_CH0I		BIT(54)

#define CH0R_LOWER_FLAGS	GENMASK(15, 0)
#define CH0R_NOAC_CH0I		BIT(0)
#define CH0R_NOAC_DISCONNECTED	BIT(4)
#define CH0R_NOAC_CH0J		BIT(5)
#define CH0R_BMS_BUSY		BIT(8)
#define CH0R_NOAC_CH0K		BIT(9)
#define CH0R_NOAC_CHWA		BIT(11)

#define CH0X_CH0C		BIT(0)
#define CH0X_CH0B		BIT(1)

#define ACSt_CAN_BOOT_AP	BIT(2)
#define ACSt_CAN_BOOT_IBOOT	BIT(1)

#define CHWA_CHLS_FIXED_START_OFFSET	5
#define CHLS_MIN_END_THRESHOLD		10
#define CHLS_FORCE_DISCHARGE		0x100
/* Hold the charge at the CHLS limit instead of charging through to full */
#define CHLS_HOLD			0x200
#define CHLS_LIMIT_MASK			0xff
/* CH0J: 1 cuts external power inflow, the system runs from the battery */
#define CH0J_INFLOW_OFF			1
/* CHIE: bit 3 (0x08) cuts external power inflow on modern Apple Silicon SMC */
#define CHIE_INFLOW_OFF			BIT(3)
#define CHWA_FIXED_END_THRESHOLD	80
/* Round to the nearer of the fixed limit and 100%. Keep the limit on a tie. */
#define CHWA_END_MIDPOINT		((CHWA_FIXED_END_THRESHOLD + 100) / 2)

#define MACSMC_MAX_BATT_PROPS		50
#define MACSMC_MAX_AC_PROPS		10

/* What the SMC recorded about the last shutdown the battery forced */
struct macsmc_shutdown_record {
	bool valid;
	bool upo_reboot;		/* UPOR */
	u8 error_flags;			/* UQd0, or UPOF */
	u16 nominal_mah;		/* UQK0, or UBNC */
	u64 timestamp;			/* UB0T */
};

struct macsmc_power {
	struct device *dev;
	struct apple_smc *smc;

	/*
	 * Serializes the charge settings: the CHLS threshold and behaviour
	 * setters each read, modify and write bits of the same key.
	 */
	struct mutex charge_lock;

	struct power_supply_desc ac_desc;
	struct power_supply_desc batt_desc;

	struct power_supply *batt;
	struct power_supply *ac;

	char model_name[MAX_STRING_LENGTH];
	char serial_number[MAX_STRING_LENGTH];
	char mfg_date[MAX_STRING_LENGTH];

	/* Supported feature flags based on SMC key presence */
	bool has_chwa; /* Charge limit (Modern firmware) */
	bool has_chls; /* Charge limit (Older firmware) */
	bool has_ch0i; /* Force discharge (Older firmware) */
	bool has_ch0c; /* Inhibit charge (Older firmware) */
	bool has_chte; /* Inhibit charge (Modern firmware) */
	bool has_ch0j; /* Inflow off: force discharge where CH0I is absent */
	bool has_chie; /* External inflow enable/disable key (0x08 cuts inflow) */
	/*
	 * Where neither CHTE nor CH0C exists, inhibit-charge stops charging
	 * with CHLS_HOLD and a low limit; the user's own CHLS limit is
	 * kept here meanwhile and restored when the hold ends. It is kept in
	 * RAM only: the SMC has no spare key for it. If the driver binds while
	 * a hold from an earlier boot or binding is still set, the earlier
	 * limit is unknown, so the end threshold reads 100 and ending the hold
	 * leaves no limit. Userspace that sets both should set the limit again.
	 */
	u8 chls_user_limit;
	/* Battery critical key (BCF0) is 1 byte (Modern firmware) */
	bool fw_ge_27;
	/*
	 * Remaining charge key (B0RM) is in native byte order rather than the
	 * gas gauge's big-endian pass-through. This comes with the 1-byte BCF0
	 * firmware, but J700 firmware has a native B0RM and a 4-byte BCF0.
	 */
	bool b0rm_native;
	/* B0AC is a signed 16-bit current: a negative one while charging is net discharge */
	bool status_from_current;

	u8 num_cells;
	int nominal_voltage_mv;
	bool has_b0nc;
	bool has_cell_volt;
	bool has_cell_minmax;
	bool has_cell_r;
	bool has_br0w;
	bool has_ra_table;
	bool has_cell_qmax;
	bool has_cell_dod;
	bool has_chem_id;
	bool has_bimx;
	bool has_cell_temps;
	bool has_lifetime;
	bool has_tb0t;
	bool has_chis;
	bool has_bitv;
	bool has_upoc;
	bool has_upof;
	bool has_upor;
	bool has_upos;
	bool has_upot;
	bool has_btra;
	bool has_btrs;
	bool has_btrt;
	bool has_b0ps;
	bool has_b0ss;
	bool has_b0s1;
	bool has_b0sr;
	bool has_chps;
	bool has_bltp;
	bool has_bdbi;
	bool has_bdfu;
	bool has_ac_info;
	bool has_acid;
	bool has_aclc;
	bool has_accf;
	bool has_acdl;
	bool thermal_charge_throttled;
	u64 ra_cache_ns;
	bool ra_cache_valid;
	unsigned int ra_cache_mohm[MACSMC_BATT_RA_POINTS];
	unsigned int vcut_mv_cache;
	u32 chem_id_cache;
	struct macsmc_shutdown_record last_shutdown;

	struct notifier_block nb;
	struct work_struct critical_work;
	bool emergency_shutdown_triggered;
	bool orderly_shutdown_triggered;

	struct delayed_work dbg_log_work;
#ifdef CONFIG_HIBERNATION
	struct {
		bool chls_valid;
		u16 chls;
		bool chwa_valid;
		bool chwa;
	} hib_saved;
#endif
};

static int macsmc_log_power_set(const char *val, const struct kernel_param *kp);
static int macsmc_log_power_get(char *buf, const struct kernel_param *kp);

static const struct kernel_param_ops macsmc_log_power_ops = {
	.set = macsmc_log_power_set,
	.get = macsmc_log_power_get,
};

static DEFINE_MUTEX(macsmc_power_dbg_lock);
static bool log_power;
module_param_cb(log_power, &macsmc_log_power_ops, &log_power, 0644);
MODULE_PARM_DESC(log_power, "Periodically log power consumption for debugging");

#define POWER_LOG_INTERVAL (HZ)

static struct macsmc_power *g_power;

#define FLT_EXP_BIAS	127
#define FLT_EXP_MASK	GENMASK(30, 23)
#define FLT_MANT_BIAS	23
#define FLT_MANT_MASK	GENMASK(22, 0)
#define FLT_SIGN_MASK	BIT(31)
/*
 * Many sensors report their data as IEEE-754 floats. No other SMC function uses
 * them.
 */
static int apple_smc_read_f32_scaled(struct apple_smc *smc, smc_key key,
				     int *p, int scale)
{
	u32 fval;
	u64 val;
	int ret, exp;

	BUILD_BUG_ON(scale <= 0);

	ret = apple_smc_read_u32(smc, key, &fval);
	if (ret < 0)
		return ret;

	exp = FIELD_GET(FLT_EXP_MASK, fval);
	if (exp == 0xff)
		return -ENODATA;

	val = fval & FLT_MANT_MASK;
	if (exp)
		val |= BIT(23);
	else
		exp = 1;
	exp -= FLT_EXP_BIAS + FLT_MANT_BIAS;
	val *= scale;

	if (exp > 63)
		val = U64_MAX;
	else if (exp < -63)
		val = 0;
	else if (exp < 0)
		val >>= -exp;
	else if (exp != 0 && (val & ~((1ULL << (64 - exp)) - 1))) /* overflow */
		val = U64_MAX;
	else
		val <<= exp;

	if (fval & FLT_SIGN_MASK) {
		if (val >= (u64)INT_MAX + 1)
			*p = INT_MIN;
		else
			*p = -(int)val;
	} else {
		if (val > INT_MAX)
			*p = INT_MAX;
		else
			*p = (int)val;
	}

	return 0;
}

static void macsmc_dbg_value(struct seq_buf *log, const char *name, bool valid,
			     int value, const char *unit)
{
	if (seq_buf_used(log))
		seq_buf_putc(log, ' ');
	if (valid)
		seq_buf_printf(log, "%s %d%s", name, value, unit);
	else
		seq_buf_printf(log, "%s NA", name);
}

static void macsmc_dbg_format(struct macsmc_power *power, struct seq_buf *log)
{
	static const struct {
		smc_key key;
		const char *name;
	} rails[] = {
		{ SMC_KEY(PDTR), "In" },
		{ SMC_KEY(PSTR), "Sys" },
		{ SMC_KEY(PMVR), "3V8" },
		{ SMC_KEY(PHPC), "PHPC" },
		{ SMC_KEY(PSVR), "CLVR" },
		{ SMC_KEY(PPMC), "MPMU" },
		{ SMC_KEY(PPSC), "SPMU" },
	};
	int ret, mw = 0;
	u16 minutes = 0;
	u8 charge = 0;
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(rails); i++) {
		ret = apple_smc_read_f32_scaled(power->smc, rails[i].key, &mw, 1000);
		macsmc_dbg_value(log, rails[i].name, !ret, mw, "mW");
	}

	ret = apple_smc_read_s32(power->smc, SMC_KEY(B0AP), &mw);
	macsmc_dbg_value(log, "Batt", !ret, mw, "mW");
	ret = apple_smc_read_u8(power->smc, SMC_KEY(BUIC), &charge);
	macsmc_dbg_value(log, "Charge", !ret, charge, "%");
	ret = apple_smc_read_u16(power->smc, SMC_KEY(B0TE), &minutes);
	macsmc_dbg_value(log, "Tempty", !ret && minutes != U16_MAX, minutes, "m");
	ret = apple_smc_read_u16(power->smc, SMC_KEY(B0TF), &minutes);
	macsmc_dbg_value(log, "Tfull", !ret && minutes != U16_MAX, minutes, "m");
}

static void macsmc_do_dbg(struct macsmc_power *power)
{
	DECLARE_SEQ_BUF(log, 256);

	macsmc_dbg_format(power, &log);
	dev_info(power->dev, "%s\n", seq_buf_str(&log));
}

/*
 * The status to report where the SMC flags say the battery is charging. A
 * charge-capable adapter can be online while the system draws more than it
 * supplies (a low-power USB-C source, or a heavy load on a small adapter),
 * and the battery then drains: B0AC, the battery current, is negative.
 * CHCE and CHCC describe the adapter, not the battery, so the battery
 * current decides.
 */
static int macsmc_battery_charging_status(struct macsmc_power *power)
{
	s16 current_ma;

	if (power->status_from_current &&
	    !apple_smc_read_s16(power->smc, SMC_KEY(B0AC), &current_ma) &&
	    current_ma < 0)
		return POWER_SUPPLY_STATUS_DISCHARGING;

	return POWER_SUPPLY_STATUS_CHARGING;
}

static int macsmc_battery_get_status(struct macsmc_power *power)
{
	u64 nocharge_flags;
	u32 nopower_flags;
	u16 ac_current;
	int charge_limit = 0;
	bool limited = false;
	bool flag;
	int ret;

	/*
	 * B0AV (Voltage) is fundamental. If we can't read it, we assume the
	 * battery is gone. CHCE (Hardware charger present) / CHCC (Hardware
	 * charger capable) are fundamental status flags.
	 * BSFC (System full charge) / CHSC (System charging) are fundamental
	 * status flags.
	 */

	/* Check if power input is inhibited (e.g. BMS balancing cycle) */
	ret = apple_smc_read_u32(power->smc, SMC_KEY(CH0R), &nopower_flags);
	if (!ret && (nopower_flags & CH0R_LOWER_FLAGS & ~CH0R_BMS_BUSY))
		return POWER_SUPPLY_STATUS_DISCHARGING;

	/* Check if charger is present */
	ret = apple_smc_read_flag(power->smc, SMC_KEY(CHCE), &flag);
	if (ret < 0)
		return ret;
	if (!flag)
		return POWER_SUPPLY_STATUS_DISCHARGING;

	/* Check if AC is charge capable */
	ret = apple_smc_read_flag(power->smc, SMC_KEY(CHCC), &flag);
	if (ret < 0)
		return ret;
	if (!flag)
		return POWER_SUPPLY_STATUS_DISCHARGING;

	/* Check if AC input limit is too low */
	ret = apple_smc_read_u16(power->smc, SMC_KEY(AC-i), &ac_current);
	if (!ret && ac_current < 100)
		return POWER_SUPPLY_STATUS_DISCHARGING;

	/* Check if battery is full */
	ret = apple_smc_read_flag(power->smc, SMC_KEY(BSFC), &flag);
	if (ret < 0)
		return ret;
	if (flag)
		return POWER_SUPPLY_STATUS_FULL;

	/* Check for user-defined charge limits */
	if (power->has_chls) {
		u16 vu16;

		scoped_guard(mutex, &power->charge_lock)
			ret = apple_smc_read_u16(power->smc, SMC_KEY(CHLS), &vu16);
		if (ret == 0 && (vu16 & 0xff) >= CHLS_MIN_END_THRESHOLD)
			charge_limit = (vu16 & 0xff) - CHWA_CHLS_FIXED_START_OFFSET;
	} else if (power->has_chwa) {
		scoped_guard(mutex, &power->charge_lock)
			ret = apple_smc_read_flag(power->smc, SMC_KEY(CHWA), &flag);
		if (ret == 0 && flag)
			charge_limit = CHWA_FIXED_END_THRESHOLD - CHWA_CHLS_FIXED_START_OFFSET;
	}

	if (charge_limit > 0) {
		u8 buic = 0;

		if (apple_smc_read_u8(power->smc, SMC_KEY(BUIC), &buic) >= 0 &&
		    buic >= charge_limit)
			limited = true;
	}

	/* Check charging inhibitors */
	ret = apple_smc_read_u64(power->smc, SMC_KEY(CHNC), &nocharge_flags);
	if (!ret) {
		/*
		 * A PD contract is in place (CHCE, CHCC) but no power reaches the
		 * charger input (CHIS 0): nothing inhibits charging, the battery
		 * runs the system and drains. That is discharging, not an
		 * inhibited charge, and it wins over a stale full flag too.
		 */
		if (nocharge_flags & CHNC_NO_CHARGER)
			return POWER_SUPPLY_STATUS_DISCHARGING;
		if (nocharge_flags & CHNC_BATTERY_FULL)
			return POWER_SUPPLY_STATUS_FULL;
		/* BMS busy shows up as inhibit, but we treat it as charging */
		else if (nocharge_flags == CHNC_BMS_BUSY && !limited)
			return macsmc_battery_charging_status(power);
		else if (nocharge_flags)
			return POWER_SUPPLY_STATUS_NOT_CHARGING;
		else
			return macsmc_battery_charging_status(power);
	}

	/* Fallback: System charging flag */
	ret = apple_smc_read_flag(power->smc, SMC_KEY(CHSC), &flag);
	if (ret < 0)
		return ret;
	if (!flag)
		return POWER_SUPPLY_STATUS_NOT_CHARGING;

	return macsmc_battery_charging_status(power);
}

static int macsmc_power_read_chte(struct macsmc_power *power, u8 *buf)
{
	if (IS_ENABLED(CONFIG_MACSMC_POWER_KUNIT_TEST))
		KUNIT_STATIC_STUB_REDIRECT(macsmc_power_read_chte, power, buf);

	return apple_smc_read(power->smc, SMC_KEY(CHTE), buf, 4);
}

/*
 * Whether a CHLS value holds a charge limit, as the threshold getter reads
 * it. Force discharge is only ever written together with a limit: without
 * one there is nothing to discharge to.
 */
static bool macsmc_chls_has_limit(u16 chls)
{
	u8 limit = chls & 0xff;

	return limit >= CHLS_MIN_END_THRESHOLD && limit < 100;
}

/* CHLS_HOLD is this driver's inhibit-charge only where no other key does it */
static bool macsmc_chls_holds(const struct macsmc_power *power, u16 chls)
{
	return !power->has_chte && !power->has_ch0c && (chls & CHLS_HOLD);
}

static unsigned int macsmc_battery_charge_behaviours(struct macsmc_power *power)
{
	unsigned int behaviours = 0;

	if (power->has_ch0i || power->has_ch0j || power->has_chie)
		behaviours |= BIT(POWER_SUPPLY_CHARGE_BEHAVIOUR_FORCE_DISCHARGE);
	if (power->has_chte || power->has_ch0c || power->has_chls)
		behaviours |= BIT(POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE);
	if (power->has_chls)
		behaviours |= BIT(POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO_DISCHARGE);

	/* Every supported override can be released by selecting auto. */
	if (behaviours)
		behaviours |= BIT(POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO);

	return behaviours;
}

static int macsmc_battery_get_charge_behaviour_locked(struct macsmc_power *power)
{
	int ret;
	u8 val8;
	u8 chte_buf[4];
	u16 vu16;

	lockdep_assert_held(&power->charge_lock);

	if (power->has_chie) {
		ret = apple_smc_read_u8(power->smc, SMC_KEY(CHIE), &val8);
		if (ret)
			return ret;
		if (val8 & CHIE_INFLOW_OFF)
			return POWER_SUPPLY_CHARGE_BEHAVIOUR_FORCE_DISCHARGE;
	}

	if (power->has_ch0i) {
		ret = apple_smc_read_u8(power->smc, SMC_KEY(CH0I), &val8);
		if (ret)
			return ret;
		if (val8 & CH0R_NOAC_CH0I)
			return POWER_SUPPLY_CHARGE_BEHAVIOUR_FORCE_DISCHARGE;
	} else if (power->has_ch0j) {
		u32 nopower_flags;

		/* CH0J is a command key: its state is reported in CH0R */
		ret = apple_smc_read_u32(power->smc, SMC_KEY(CH0R), &nopower_flags);
		if (ret)
			return ret;
		if (nopower_flags & CH0R_NOAC_CH0J)
			return POWER_SUPPLY_CHARGE_BEHAVIOUR_FORCE_DISCHARGE;
	}

	if (power->has_chte) {
		ret = macsmc_power_read_chte(power, chte_buf);
		if (ret < 0)
			return ret;
		if (ret != sizeof(chte_buf)) {
			memset(chte_buf, 0, sizeof(chte_buf));
			return -EIO;
		}

		if (chte_buf[0] == 0x01)
			return POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE;
	} else if (power->has_ch0c) {
		ret = apple_smc_read_u8(power->smc, SMC_KEY(CH0C), &val8);
		if (ret)
			return ret;
		if (val8 & CH0X_CH0C)
			return POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE;
	}

	if (power->has_chls) {
		ret = apple_smc_read_u16(power->smc, SMC_KEY(CHLS), &vu16);
		if (ret)
			return ret;
		if (macsmc_chls_holds(power, vu16))
			return POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE;
		/* The bit without a limit discharges to nothing: report auto */
		if ((vu16 & CHLS_FORCE_DISCHARGE) && macsmc_chls_has_limit(vu16))
			return POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO_DISCHARGE;
	}

	return POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO;
}

static int macsmc_battery_get_charge_behaviour(struct macsmc_power *power)
{
	guard(mutex)(&power->charge_lock);
	return macsmc_battery_get_charge_behaviour_locked(power);
}

/*
 * Let external power in again: clear every key that can cut it. Try them all,
 * so that a fault on one does not leave another set, and report the first error.
 */
static int macsmc_battery_inflow_on(struct macsmc_power *power)
{
	int ret, err = 0;

	lockdep_assert_held(&power->charge_lock);

	if (power->has_chie) {
		ret = apple_smc_write_u8(power->smc, SMC_KEY(CHIE), 0);
		if (ret < 0)
			err = ret;
	}
	if (power->has_ch0i) {
		ret = apple_smc_write_u8(power->smc, SMC_KEY(CH0I), 0);
		if (ret < 0 && !err)
			err = ret;
	} else if (power->has_ch0j) {
		ret = apple_smc_write_u8(power->smc, SMC_KEY(CH0J), 0);
		if (ret < 0 && !err)
			err = ret;
	}
	return err;
}

static bool macsmc_chie_key_usable(const struct apple_smc_key_info *info)
{
	return info->size == sizeof(u8) &&
	       (info->flags & (APPLE_SMC_READABLE | APPLE_SMC_WRITABLE)) ==
	       (APPLE_SMC_READABLE | APPLE_SMC_WRITABLE);
}

static bool macsmc_b0nc_key_usable(const struct apple_smc_key_info *info)
{
	return info->type_code == __SMC_KEY('u', 'i', '1', '6') &&
	       info->size == sizeof(u16) &&
	       (info->flags & APPLE_SMC_READABLE);
}

/*
 * Stop charging where the SMC has no plain inhibit key: set CHLS_HOLD with the
 * lowest CHLS limit. A battery above the limit is neither charged nor drained.
 * The reported charge (BUIC) is no limit to use here: it can stay several
 * percent above the charge that the SMC compares, which then goes on charging.
 * The user's own limit is kept and restored when the hold ends.
 */
static int macsmc_battery_hold_charge(struct macsmc_power *power)
{
	u16 chls;
	int ret;

	lockdep_assert_held(&power->charge_lock);

	ret = apple_smc_read_u16(power->smc, SMC_KEY(CHLS), &chls);
	if (ret)
		return ret;
	ret = macsmc_battery_inflow_on(power);
	if (ret < 0)
		return ret;
	if (!(chls & CHLS_HOLD))
		power->chls_user_limit = chls & CHLS_LIMIT_MASK;
	return apple_smc_write_u16(power->smc, SMC_KEY(CHLS), CHLS_HOLD | CHLS_MIN_END_THRESHOLD);
}

static int macsmc_battery_set_charge_behaviour(struct macsmc_power *power, int val)
{
	u16 vu16 = 0;
	int ret;

	lockdep_assert_held(&power->charge_lock);

	switch (val) {
	case POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO_DISCHARGE:
		if (!power->has_chls)
			return -EOPNOTSUPP;
		fallthrough;
	case POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO:
		/*
		 * Read the shared limit before changing any inhibitor, so that a
		 * refusal leaves every setting as it was.
		 */
		if (power->has_chls) {
			ret = apple_smc_read_u16(power->smc, SMC_KEY(CHLS), &vu16);
			if (ret)
				return ret;
			/* Ending a hold gives the user's own limit back */
			if (macsmc_chls_holds(power, vu16))
				vu16 = (vu16 & ~(CHLS_HOLD | CHLS_LIMIT_MASK)) |
				       power->chls_user_limit;
			if (val == POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO_DISCHARGE &&
			    !macsmc_chls_has_limit(vu16))
				return -EINVAL;
		}

		/*
		 * Reset all inhibitors to a known-good 'auto' state. A write
		 * reply carries the SMC's response size, which may echo the
		 * request length: only a negative value is a failure.
		 */
		ret = macsmc_battery_inflow_on(power);
		if (ret < 0)
			return ret;

		if (power->has_chte) {
			ret = apple_smc_write_u32(power->smc, SMC_KEY(CHTE), 0);
			if (ret < 0)
				return ret;
		} else if (power->has_ch0c) {
			ret = apple_smc_write_u8(power->smc, SMC_KEY(CH0C), 0);
			if (ret < 0)
				return ret;
		}

		/* Set or clear force-discharge to the CHLS charge limit */
		if (power->has_chls) {
			if (val == POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO_DISCHARGE)
				vu16 |= CHLS_FORCE_DISCHARGE;
			else
				vu16 &= ~CHLS_FORCE_DISCHARGE;
			return apple_smc_write_u16(power->smc, SMC_KEY(CHLS), vu16);
		}
		return 0;

	case POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE:
		if (power->has_chte || power->has_ch0c) {
			ret = macsmc_battery_inflow_on(power);
			if (ret < 0)
				return ret;
		}
		if (power->has_chte)
			return apple_smc_write_u32(power->smc, SMC_KEY(CHTE), 1);
		else if (power->has_ch0c)
			return apple_smc_write_u8(power->smc, SMC_KEY(CH0C), 1);
		else if (power->has_chls)
			return macsmc_battery_hold_charge(power);
		else
			return -EOPNOTSUPP;

	case POWER_SUPPLY_CHARGE_BEHAVIOUR_FORCE_DISCHARGE:
		if (power->has_chie) {
			if (power->has_ch0i) {
				ret = apple_smc_write_u8(power->smc, SMC_KEY(CH0I), 0);
				if (ret < 0)
					return ret;
			} else if (power->has_ch0j) {
				ret = apple_smc_write_u8(power->smc, SMC_KEY(CH0J), 0);
				if (ret < 0)
					return ret;
			}
			return apple_smc_write_u8(power->smc, SMC_KEY(CHIE),
						  CHIE_INFLOW_OFF);
		}
		if (power->has_ch0i)
			return apple_smc_write_u8(power->smc, SMC_KEY(CH0I), 1);
		if (power->has_ch0j)
			return apple_smc_write_u8(power->smc, SMC_KEY(CH0J),
						  CH0J_INFLOW_OFF);
		return -EOPNOTSUPP;

	default:
		return -EINVAL;
	}
}

static int macsmc_battery_get_date(const char *s, int *out)
{
	if (!isdigit(s[0]) || !isdigit(s[1]))
		return -ENODATA;

	*out = (s[0] - '0') * 10 + s[1] - '0';
	return 0;
}

static int macsmc_battery_read_bcf0(struct macsmc_power *power, u32 *val)
{
	u8 tval = 0;
	int ret;

	if (power->fw_ge_27) {
		ret = apple_smc_read_u8(power->smc, SMC_KEY(BCF0), &tval);
		*val = tval;
		return ret;
	}

	return apple_smc_read_u32(power->smc, SMC_KEY(BCF0), val);
}

static int macsmc_battery_get_capacity_level(struct macsmc_power *power)
{
	bool flag;
	u32 val;
	int ret;

	/* Check for emergency shutdown condition */
	if (macsmc_battery_read_bcf0(power, &val) >= 0 && val)
		return POWER_SUPPLY_CAPACITY_LEVEL_CRITICAL;

	/* Check AC status for whether we could boot in this state */
	if (apple_smc_read_u32(power->smc, SMC_KEY(ACSt), &val) >= 0) {
		if (!(val & ACSt_CAN_BOOT_IBOOT))
			return POWER_SUPPLY_CAPACITY_LEVEL_CRITICAL;

		if (!(val & ACSt_CAN_BOOT_AP))
			return POWER_SUPPLY_CAPACITY_LEVEL_LOW;
	}

	/* BSFC = Battery System Full Charge */
	ret = apple_smc_read_flag(power->smc, SMC_KEY(BSFC), &flag);
	if (ret < 0)
		return POWER_SUPPLY_CAPACITY_LEVEL_UNKNOWN;

	if (flag)
		return POWER_SUPPLY_CAPACITY_LEVEL_FULL;
	else
		return POWER_SUPPLY_CAPACITY_LEVEL_NORMAL;
}

static void macsmc_battery_init_cells(struct macsmc_power *power)
{
	u8 cells;

	if (apple_smc_read_u8(power->smc, SMC_KEY(BNCB), &cells) || !cells)
		return;

	power->num_cells = cells;
	power->nominal_voltage_mv = MACSMC_NOMINAL_CELL_VOLTAGE_MV * cells;
}

static u16 macsmc_b0rm_to_mah(struct macsmc_power *power, u16 b0rm)
{
	return power->b0rm_native ? b0rm : swab16(b0rm);
}

/*
 * BAAC is an accumulated battery current counter in mA*s (millicoulombs),
 * while POWER_SUPPLY_PROP_CHARGE_COUNTER is in uAh (1 mA*s = 5/18 uAh).
 */
static int macsmc_baac_to_uah(s64 baac)
{
	s32 rem;
	s64 q = div_s64_rem(baac, 18, &rem);
	s64 uah = q * 5 + (rem * 5) / 18;

	return clamp_t(s64, uah, INT_MIN, INT_MAX);
}

static int macsmc_battery_read_charge_counter(struct macsmc_power *power,
					      int *uah)
{
	s64 vs64;
	int ret;

	ret = apple_smc_read_s64(power->smc, SMC_KEY(BAAC), &vs64);
	if (ret < 0)
		return ret;

	*uah = macsmc_baac_to_uah(vs64);
	return 0;
}

/* Scale the SMC reading before narrowing to the power supply ABI. */
static int macsmc_power_scale(s64 value, int scale)
{
	return clamp_t(s64, value * scale, INT_MIN, INT_MAX);
}

/*
 * Read an unsigned 16-bit milli-unit SMC key (mV, mA, mAh) into the micro-unit
 * power supply ABI. *val is left unchanged when the read fails.
 */
static int macsmc_read_u16_milli(struct apple_smc *smc, smc_key key, int *val)
{
	u16 v;
	int ret;

	ret = apple_smc_read_u16(smc, key, &v);
	if (ret < 0)
		return ret;
	*val = v * 1000;
	return 0;
}

static int macsmc_battery_get_property(struct power_supply *psy,
				       enum power_supply_property psp,
				       union power_supply_propval *val)
{
	struct macsmc_power *power = power_supply_get_drvdata(psy);
	int ret = 0;
	u8 vu8;
	u16 vu16;
	s16 vs16;
	s32 vs32;
	bool flag;

	if (!power->num_cells &&
	    (psp == POWER_SUPPLY_PROP_VOLTAGE_MAX_DESIGN ||
	     psp == POWER_SUPPLY_PROP_ENERGY_FULL_DESIGN ||
	     psp == POWER_SUPPLY_PROP_ENERGY_FULL ||
	     psp == POWER_SUPPLY_PROP_ENERGY_NOW))
		return -ENODATA;

	switch (psp) {
	case POWER_SUPPLY_PROP_STATUS:
		ret = macsmc_battery_get_status(power);
		if (ret < 0)
			break;
		val->intval = ret;
		ret = 0;
		break;
	case POWER_SUPPLY_PROP_PRESENT:
		val->intval = 1;
		break;
	case POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR:
		ret = macsmc_battery_get_charge_behaviour(power);
		if (ret < 0)
			break;
		val->intval = ret;
		ret = 0;
		break;
	case POWER_SUPPLY_PROP_TIME_TO_EMPTY_NOW:
		ret = apple_smc_read_u16(power->smc, SMC_KEY(B0TE), &vu16);
		if (ret < 0)
			break;
		if (vu16 == U16_MAX)
			return -ENODATA;
		val->intval = vu16 * 60;
		break;
	case POWER_SUPPLY_PROP_TIME_TO_FULL_NOW:
		ret = apple_smc_read_u16(power->smc, SMC_KEY(B0TF), &vu16);
		if (ret < 0)
			break;
		if (vu16 == U16_MAX)
			return -ENODATA;
		val->intval = vu16 * 60;
		break;
	case POWER_SUPPLY_PROP_CAPACITY:
		ret = apple_smc_read_u8(power->smc, SMC_KEY(BUIC), &vu8);
		if (ret < 0)
			break;
		val->intval = vu8;
		break;
	case POWER_SUPPLY_PROP_CAPACITY_LEVEL:
		ret = macsmc_battery_get_capacity_level(power);
		if (ret < 0)
			break;
		val->intval = ret;
		ret = 0;
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		ret = macsmc_read_u16_milli(power->smc, SMC_KEY(B0AV), &val->intval);
		break;
	case POWER_SUPPLY_PROP_CURRENT_NOW:
		ret = apple_smc_read_s16(power->smc, SMC_KEY(B0AC), &vs16);
		if (ret < 0)
			break;
		val->intval = vs16 * 1000;
		break;
	case POWER_SUPPLY_PROP_POWER_NOW:
		ret = apple_smc_read_s32(power->smc, SMC_KEY(B0AP), &vs32);
		if (ret < 0)
			break;
		val->intval = macsmc_power_scale(vs32, 1000);
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_MIN_DESIGN:
		ret = macsmc_read_u16_milli(power->smc, SMC_KEY(BITV), &val->intval);
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_MAX_DESIGN:
		/* Calculate total max design voltage from per-cell maximum voltage */
		ret = apple_smc_read_u16(power->smc, SMC_KEY(BVVN), &vu16);
		if (ret < 0)
			break;
		val->intval = macsmc_power_scale(vu16, 1000 * power->num_cells);
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_MIN:
		/* Lifetime min */
		ret = apple_smc_read_s16(power->smc, SMC_KEY(BLPM), &vs16);
		if (ret < 0)
			break;
		val->intval = vs16 * 1000;
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_MAX:
		/* Lifetime max */
		ret = apple_smc_read_s16(power->smc, SMC_KEY(BLPX), &vs16);
		if (ret < 0)
			break;
		val->intval = vs16 * 1000;
		break;
	case POWER_SUPPLY_PROP_CHARGE_TERM_CURRENT:
		ret = macsmc_read_u16_milli(power->smc, SMC_KEY(B0RC), &val->intval);
		break;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT_MAX:
		ret = macsmc_read_u16_milli(power->smc, SMC_KEY(B0RI), &val->intval);
		break;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE:
		ret = macsmc_read_u16_milli(power->smc, SMC_KEY(B0RV), &val->intval);
		break;
	case POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN:
		ret = macsmc_read_u16_milli(power->smc, SMC_KEY(B0DC), &val->intval);
		break;
	case POWER_SUPPLY_PROP_CHARGE_FULL:
		ret = macsmc_read_u16_milli(power->smc, SMC_KEY(B0FC), &val->intval);
		break;
	case POWER_SUPPLY_PROP_CHARGE_NOW:
		ret = apple_smc_read_u16(power->smc, SMC_KEY(B0RM), &vu16);
		if (ret < 0)
			break;
		val->intval = macsmc_b0rm_to_mah(power, vu16) * 1000;
		break;
	case POWER_SUPPLY_PROP_ENERGY_FULL_DESIGN:
		ret = apple_smc_read_u16(power->smc, SMC_KEY(B0DC), &vu16);
		if (ret < 0)
			break;
		val->intval = macsmc_power_scale(vu16, power->nominal_voltage_mv);
		break;
	case POWER_SUPPLY_PROP_ENERGY_FULL:
		ret = apple_smc_read_u16(power->smc, SMC_KEY(B0FC), &vu16);
		if (ret < 0)
			break;
		val->intval = macsmc_power_scale(vu16, power->nominal_voltage_mv);
		break;
	case POWER_SUPPLY_PROP_ENERGY_NOW:
		ret = apple_smc_read_u16(power->smc, SMC_KEY(B0RM), &vu16);
		if (ret < 0)
			break;
		vu16 = macsmc_b0rm_to_mah(power, vu16);
		val->intval = macsmc_power_scale(vu16, power->nominal_voltage_mv);
		break;
	case POWER_SUPPLY_PROP_TEMP:
		ret = apple_smc_read_u16(power->smc, SMC_KEY(B0AT), &vu16);
		if (ret < 0)
			break;
		val->intval = vu16 - 2732; /* Kelvin x10 to Celsius x10 */
		break;
	case POWER_SUPPLY_PROP_CHARGE_COUNTER:
		ret = macsmc_battery_read_charge_counter(power, &val->intval);
		break;
	case POWER_SUPPLY_PROP_CYCLE_COUNT:
		ret = apple_smc_read_u16(power->smc, SMC_KEY(B0CT), &vu16);
		if (ret < 0)
			break;
		val->intval = vu16;
		break;
	case POWER_SUPPLY_PROP_SCOPE:
		val->intval = POWER_SUPPLY_SCOPE_SYSTEM;
		break;
	case POWER_SUPPLY_PROP_HEALTH:
		flag = false;
		ret = apple_smc_read_flag(power->smc, SMC_KEY(BBAD), &flag);
		if (ret < 0)
			break;
		val->intval = flag ? POWER_SUPPLY_HEALTH_DEAD : POWER_SUPPLY_HEALTH_GOOD;
		break;
	case POWER_SUPPLY_PROP_MODEL_NAME:
		val->strval = power->model_name;
		break;
	case POWER_SUPPLY_PROP_SERIAL_NUMBER:
		val->strval = power->serial_number;
		break;
	case POWER_SUPPLY_PROP_MANUFACTURE_YEAR:
		ret = macsmc_battery_get_date(&power->mfg_date[0], &val->intval);
		/* The SMC reports the manufacture year as an offset from 1992. */
		if (!ret)
			val->intval += 1992;
		break;
	case POWER_SUPPLY_PROP_MANUFACTURE_MONTH:
		ret = macsmc_battery_get_date(&power->mfg_date[2], &val->intval);
		break;
	case POWER_SUPPLY_PROP_MANUFACTURE_DAY:
		ret = macsmc_battery_get_date(&power->mfg_date[4], &val->intval);
		break;
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD:
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD:
		if (power->has_chls) {
			guard(mutex)(&power->charge_lock);
			ret = apple_smc_read_u16(power->smc, SMC_KEY(CHLS), &vu16);
			if (ret < 0)
				return ret;
			val->intval = vu16 & CHLS_LIMIT_MASK;
			if (macsmc_chls_holds(power, vu16))
				val->intval = power->chls_user_limit;
			if (val->intval < CHLS_MIN_END_THRESHOLD || val->intval >= 100)
				val->intval = 100;
		} else if (power->has_chwa) {
			guard(mutex)(&power->charge_lock);
			flag = false;
			ret = apple_smc_read_flag(power->smc, SMC_KEY(CHWA), &flag);
			if (ret < 0)
				return ret;
			val->intval = flag ? CHWA_FIXED_END_THRESHOLD : 100;
		} else {
			return -EINVAL;
		}
		if (psp == POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD &&
		    ret >= 0 && val->intval < 100 && val->intval >= CHLS_MIN_END_THRESHOLD)
			val->intval -= CHWA_CHLS_FIXED_START_OFFSET;
		break;
	default:
		return -EINVAL;
	}

	return ret;
}

static int macsmc_battery_set_charge_property(struct macsmc_power *power,
					      enum power_supply_property psp,
					      const union power_supply_propval *val)
{
	lockdep_assert_held(&power->charge_lock);

	switch (psp) {
	case POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR:
		power->thermal_charge_throttled = false;
		return macsmc_battery_set_charge_behaviour(power, val->intval);
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD:
		if (val->intval < 0 || val->intval > 100)
			return -EINVAL;

		if (power->has_chls) {
			u16 kval;
			int ret;

			/* Preserve the force-discharge (auto-discharge) charge_behaviour */
			ret = apple_smc_read_u16(power->smc, SMC_KEY(CHLS), &kval);
			if (ret)
				return ret;
			if (macsmc_chls_holds(power, kval)) {
				/* Applied when the hold ends */
				if (val->intval < CHLS_MIN_END_THRESHOLD)
					power->chls_user_limit = CHLS_MIN_END_THRESHOLD;
				else if (val->intval < 100)
					power->chls_user_limit = val->intval;
				else
					power->chls_user_limit = 0;
				return 0;
			}
			kval &= CHLS_FORCE_DISCHARGE;
			if (val->intval < CHLS_MIN_END_THRESHOLD)
				kval |= CHLS_MIN_END_THRESHOLD;
			else if (val->intval < 100)
				kval |= val->intval & 0xff;
			else
				kval = 0; /* No limit: auto-discharge ends with it */
			return apple_smc_write_u16(power->smc, SMC_KEY(CHLS), kval);
		} else if (power->has_chwa) {
			return apple_smc_write_flag(power->smc, SMC_KEY(CHWA),
						    val->intval <= CHWA_END_MIDPOINT);
		} else {
			return -EINVAL;
		}
	default:
		return -EINVAL;
	}
}

static int macsmc_battery_set_property(struct power_supply *psy,
				       enum power_supply_property psp,
				       const union power_supply_propval *val)
{
	struct macsmc_power *power = power_supply_get_drvdata(psy);
	int ret;

	guard(mutex)(&power->charge_lock);
	ret = macsmc_battery_set_charge_property(power, psp, val);
	/* A write's reply size is not an error, and nothing for sysfs to see */
	return ret < 0 ? ret : 0;
}

static int macsmc_battery_property_is_writeable(struct power_supply *psy,
						enum power_supply_property psp)
{
	struct macsmc_power *power = power_supply_get_drvdata(psy);

	switch (psp) {
	case POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR:
		return true;
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD:
		/* The start threshold follows the end threshold on both keys. */
		return power->has_chwa || power->has_chls;
	default:
		return false;
	}
}

static const struct power_supply_desc macsmc_battery_desc_template = {
	.name			= "macsmc-battery",
	.type			= POWER_SUPPLY_TYPE_BATTERY,
	.get_property		= macsmc_battery_get_property,
	.set_property		= macsmc_battery_set_property,
	.property_is_writeable	= macsmc_battery_property_is_writeable,
};

static int macsmc_battery_read_nominal(struct macsmc_power *power, u32 *uah)
{
	u16 vu16;
	int ret;

	ret = apple_smc_read_u16(power->smc, SMC_KEY(B0NC), &vu16);
	if (ret < 0)
		return ret;

	*uah = (u32)vu16 * 1000;
	return 0;
}

static const smc_key macsmc_cell_v_keys[MACSMC_BATT_MAX_CELLS] = {
	SMC_KEY(BC1V), SMC_KEY(BC2V), SMC_KEY(BC3V),
	SMC_KEY(BC4V), SMC_KEY(BC5V), SMC_KEY(BC6V),
};

static const smc_key macsmc_cell_r_keys[MACSMC_BATT_MAX_CELLS] = {
	SMC_KEY(BR1W), SMC_KEY(BR2W), SMC_KEY(BR3W),
	SMC_KEY(BR4W), SMC_KEY(BR5W), SMC_KEY(BR6W),
};

static const smc_key macsmc_cell_qmax_keys[MACSMC_BATT_MAX_CELLS] = {
	SMC_KEY(BQX1), SMC_KEY(BQX2), SMC_KEY(BQX3),
	SMC_KEY(BQX4), SMC_KEY(BQX5), SMC_KEY(BQX6),
};

static const smc_key macsmc_cell_dod_keys[MACSMC_BATT_MAX_CELLS] = {
	SMC_KEY(BQD1), SMC_KEY(BQD2), SMC_KEY(BQD3),
	SMC_KEY(BQD4), SMC_KEY(BQD5), SMC_KEY(BQD6),
};

static const smc_key macsmc_ra_keys[MACSMC_BATT_RA_POINTS] = {
	SMC_KEY(BR00), SMC_KEY(BR01), SMC_KEY(BR02), SMC_KEY(BR03), SMC_KEY(BR04),
	SMC_KEY(BR05), SMC_KEY(BR06), SMC_KEY(BR07), SMC_KEY(BR08), SMC_KEY(BR09),
	SMC_KEY(BR10), SMC_KEY(BR11), SMC_KEY(BR12), SMC_KEY(BR13), SMC_KEY(BR14),
};

static unsigned int macsmc_battery_cell_count(const struct macsmc_power *power)
{
	if (!power->num_cells)
		return 0;
	return min_t(unsigned int, power->num_cells, MACSMC_BATT_MAX_CELLS);
}

static int macsmc_battery_read_pack_r_mohm(struct macsmc_power *power,
					   unsigned int *cell_r,
					   unsigned int *pack_r)
{
	unsigned int n = macsmc_battery_cell_count(power);
	unsigned int i, sum = 0;
	u16 r;

	if (!n)
		return -ENODATA;
	if (power->has_cell_r) {
		for (i = 0; i < n; i++) {
			if (apple_smc_read_u16(power->smc, macsmc_cell_r_keys[i], &r) < 0 ||
			    r < 5 || r > 2000)
				return -EIO;
			if (cell_r)
				cell_r[i] = r;
			sum += r;
		}
		if (pack_r)
			*pack_r = sum;
		return 0;
	}
	if (power->has_br0w) {
		if (apple_smc_read_u16(power->smc, SMC_KEY(BR0W), &r) < 0 ||
		    r < 5 || r > 2000)
			return -EIO;
		if (cell_r) {
			for (i = 0; i < n; i++)
				cell_r[i] = r;
		}
		if (pack_r)
			*pack_r = (unsigned int)r * n;
		return 0;
	}
	return -ENODATA;
}

static ssize_t charge_full_nominal_show(struct device *dev,
					struct device_attribute *attr,
					char *buf)
{
	struct power_supply *psy = to_power_supply(dev);
	struct macsmc_power *power = power_supply_get_drvdata(psy);
	u32 uah;
	int ret;

	ret = macsmc_battery_read_nominal(power, &uah);
	if (ret < 0)
		return ret;

	return sysfs_emit(buf, "%u\n", uah);
}
static DEVICE_ATTR_RO(charge_full_nominal);

static ssize_t cell_voltages_uv_show(struct device *dev,
				     struct device_attribute *attr, char *buf)
{
	struct macsmc_power *power = power_supply_get_drvdata(to_power_supply(dev));
	unsigned int i, n = macsmc_battery_cell_count(power);
	int len = 0;

	for (i = 0; i < n; i++) {
		u16 mv;

		if (apple_smc_read_u16(power->smc, macsmc_cell_v_keys[i], &mv) < 0)
			return -EIO;
		len += sysfs_emit_at(buf, len, "%s%u", i ? " " : "",
				     (unsigned int)mv * 1000U);
	}
	len += sysfs_emit_at(buf, len, "\n");
	return len;
}
static DEVICE_ATTR_RO(cell_voltages_uv);

static ssize_t voltage_cell_min_uv_show(struct device *dev,
					struct device_attribute *attr, char *buf)
{
	struct macsmc_power *power = power_supply_get_drvdata(to_power_supply(dev));
	u16 mv;
	int ret;

	ret = apple_smc_read_u16(power->smc, SMC_KEY(BCMW), &mv);
	if (ret < 0)
		return ret;
	return sysfs_emit(buf, "%u\n", (unsigned int)mv * 1000U);
}
static DEVICE_ATTR_RO(voltage_cell_min_uv);

static ssize_t voltage_cell_max_uv_show(struct device *dev,
					struct device_attribute *attr, char *buf)
{
	struct macsmc_power *power = power_supply_get_drvdata(to_power_supply(dev));
	u16 mv;
	int ret;

	ret = apple_smc_read_u16(power->smc, SMC_KEY(BCMV), &mv);
	if (ret < 0)
		return ret;
	return sysfs_emit(buf, "%u\n", (unsigned int)mv * 1000U);
}
static DEVICE_ATTR_RO(voltage_cell_max_uv);

static ssize_t voltage_cell_delta_uv_show(struct device *dev,
					  struct device_attribute *attr, char *buf)
{
	struct macsmc_power *power = power_supply_get_drvdata(to_power_supply(dev));
	u16 vmax, vmin;
	int ret;

	ret = apple_smc_read_u16(power->smc, SMC_KEY(BCMV), &vmax);
	if (ret < 0)
		return ret;
	ret = apple_smc_read_u16(power->smc, SMC_KEY(BCMW), &vmin);
	if (ret < 0)
		return ret;
	return sysfs_emit(buf, "%u\n",
			  vmax > vmin ? (unsigned int)(vmax - vmin) * 1000U : 0U);
}
static DEVICE_ATTR_RO(voltage_cell_delta_uv);

static ssize_t cell_resistance_mohm_show(struct device *dev,
					 struct device_attribute *attr, char *buf)
{
	struct macsmc_power *power = power_supply_get_drvdata(to_power_supply(dev));
	unsigned int cell_r[MACSMC_BATT_MAX_CELLS] = {};
	unsigned int i, n = macsmc_battery_cell_count(power);
	int ret, len = 0;

	ret = macsmc_battery_read_pack_r_mohm(power, cell_r, NULL);
	if (ret < 0)
		return ret;
	for (i = 0; i < n; i++)
		len += sysfs_emit_at(buf, len, "%s%u", i ? " " : "", cell_r[i]);
	len += sysfs_emit_at(buf, len, "\n");
	return len;
}
static DEVICE_ATTR_RO(cell_resistance_mohm);

static ssize_t resistance_mohm_show(struct device *dev,
				    struct device_attribute *attr, char *buf)
{
	struct macsmc_power *power = power_supply_get_drvdata(to_power_supply(dev));
	unsigned int pack_r = 0;
	int ret;

	ret = macsmc_battery_read_pack_r_mohm(power, NULL, &pack_r);
	if (ret < 0)
		return ret;
	return sysfs_emit(buf, "%u\n", pack_r);
}
static DEVICE_ATTR_RO(resistance_mohm);

static ssize_t ra_table_mohm_show(struct device *dev,
				  struct device_attribute *attr, char *buf)
{
	struct macsmc_power *power = power_supply_get_drvdata(to_power_supply(dev));
	unsigned int i;
	int len = 0;

	for (i = 0; i < MACSMC_BATT_RA_POINTS; i++) {
		u16 r;

		if (apple_smc_read_u16(power->smc, macsmc_ra_keys[i], &r) < 0)
			return -EIO;
		len += sysfs_emit_at(buf, len, "%s%u", i ? " " : "", r);
	}
	len += sysfs_emit_at(buf, len, "\n");
	return len;
}
static DEVICE_ATTR_RO(ra_table_mohm);

static ssize_t cell_qmax_uah_show(struct device *dev,
				  struct device_attribute *attr, char *buf)
{
	struct macsmc_power *power = power_supply_get_drvdata(to_power_supply(dev));
	unsigned int i, n = macsmc_battery_cell_count(power);
	int len = 0;

	for (i = 0; i < n; i++) {
		u16 mah;

		if (apple_smc_read_u16(power->smc, macsmc_cell_qmax_keys[i], &mah) < 0)
			return -EIO;
		len += sysfs_emit_at(buf, len, "%s%u", i ? " " : "",
				     (unsigned int)mah * 1000U);
	}
	len += sysfs_emit_at(buf, len, "\n");
	return len;
}
static DEVICE_ATTR_RO(cell_qmax_uah);

static ssize_t cell_dod_show(struct device *dev,
			     struct device_attribute *attr, char *buf)
{
	struct macsmc_power *power = power_supply_get_drvdata(to_power_supply(dev));
	unsigned int i, n = macsmc_battery_cell_count(power);
	int len = 0;

	for (i = 0; i < n; i++) {
		u16 dod;

		if (apple_smc_read_u16(power->smc, macsmc_cell_dod_keys[i], &dod) < 0)
			return -EIO;
		len += sysfs_emit_at(buf, len, "%s%u", i ? " " : "", dod);
	}
	len += sysfs_emit_at(buf, len, "\n");
	return len;
}
static DEVICE_ATTR_RO(cell_dod);

static ssize_t chem_id_show(struct device *dev,
			    struct device_attribute *attr, char *buf)
{
	struct macsmc_power *power = power_supply_get_drvdata(to_power_supply(dev));
	u8 raw[4];
	int ret;

	ret = apple_smc_read(power->smc, SMC_KEY(B0CI), raw, sizeof(raw));
	if (ret < 0)
		return ret;
	return sysfs_emit(buf, "0x%02x%02x%02x%02x\n",
			  raw[0], raw[1], raw[2], raw[3]);
}
static DEVICE_ATTR_RO(chem_id);

static ssize_t max_instant_power_mw_show(struct device *dev,
					 struct device_attribute *attr, char *buf)
{
	struct macsmc_power *power = power_supply_get_drvdata(to_power_supply(dev));
	u16 val;
	int ret;

	ret = apple_smc_read_u16(power->smc, SMC_KEY(BIMX), &val);
	if (ret < 0)
		return ret;
	return sysfs_emit(buf, "%u\n", val);
}
static DEVICE_ATTR_RO(max_instant_power_mw);

static ssize_t cell_temps_dc_show(struct device *dev,
				  struct device_attribute *attr, char *buf)
{
	struct macsmc_power *power = power_supply_get_drvdata(to_power_supply(dev));
	u16 t1, t2;
	int ret;

	ret = apple_smc_read_u16(power->smc, SMC_KEY(B1AT), &t1);
	if (ret < 0)
		return ret;
	ret = apple_smc_read_u16(power->smc, SMC_KEY(B2AT), &t2);
	if (ret < 0)
		return ret;
	return sysfs_emit(buf, "%u %u\n", t1, t2);
}
static DEVICE_ATTR_RO(cell_temps_dc);

static ssize_t lifetime_stats_show(struct device *dev,
				   struct device_attribute *attr, char *buf)
{
	struct macsmc_power *power = power_supply_get_drvdata(to_power_supply(dev));
	s16 cm = 0, cx = 0, ic = 0, id = 0, tm = 0, tx = 0, ta = 0;
	u32 to = 0;
	s32 ts = 0;

	apple_smc_read_s16(power->smc, SMC_KEY(BLCM), &cm);
	apple_smc_read_s16(power->smc, SMC_KEY(BLCX), &cx);
	apple_smc_read_s16(power->smc, SMC_KEY(BLIC), &ic);
	apple_smc_read_s16(power->smc, SMC_KEY(BLID), &id);
	apple_smc_read_s16(power->smc, SMC_KEY(BLTM), &tm);
	apple_smc_read_s16(power->smc, SMC_KEY(BLTX), &tx);
	apple_smc_read_s16(power->smc, SMC_KEY(BLTA), &ta);
	apple_smc_read_u32(power->smc, SMC_KEY(BLTO), &to);
	apple_smc_read_s32(power->smc, SMC_KEY(BLTS), &ts);

	return sysfs_emit(buf,
		"cell_min_mv=%d cell_max_mv=%d max_chg_ma=%d max_dsg_ma=%d temp_min_c=%d temp_max_c=%d temp_avg_dc=%d op_time=%u state_time=%d\n",
		cm, cx, ic, id, tm, tx, ta, to, ts);
}
static DEVICE_ATTR_RO(lifetime_stats);

static ssize_t upo_count_show(struct device *dev,
			      struct device_attribute *attr, char *buf)
{
	struct macsmc_power *power = power_supply_get_drvdata(to_power_supply(dev));
	u16 cnt = 0;
	int ret;

	ret = apple_smc_read_u16(power->smc, SMC_KEY(UPOC), &cnt);
	if (ret < 0)
		return ret;
	return sysfs_emit(buf, "%u\n", cnt);
}
static DEVICE_ATTR_RO(upo_count);

static ssize_t upo_flags_show(struct device *dev,
			      struct device_attribute *attr, char *buf)
{
	struct macsmc_power *power = power_supply_get_drvdata(to_power_supply(dev));
	u8 flg = 0;
	int ret;

	ret = apple_smc_read_u8(power->smc, SMC_KEY(UPOF), &flg);
	if (ret < 0)
		return ret;
	return sysfs_emit(buf, "0x%02x\n", flg);
}
static DEVICE_ATTR_RO(upo_flags);

static ssize_t pack_status_show(struct device *dev,
				struct device_attribute *attr, char *buf)
{
	struct macsmc_power *power = power_supply_get_drvdata(to_power_supply(dev));
	u8 raw[2] = {};
	int ret;

	ret = apple_smc_read(power->smc, SMC_KEY(B0PS), raw, sizeof(raw));
	if (ret < 0)
		return ret;
	return sysfs_emit(buf, "0x%02x%02x\n", raw[0], raw[1]);
}
static DEVICE_ATTR_RO(pack_status);

static ssize_t safety_status_show(struct device *dev,
				  struct device_attribute *attr, char *buf)
{
	struct macsmc_power *power = power_supply_get_drvdata(to_power_supply(dev));
	u16 st = 0;
	s16 s1 = 0, sr = 0;
	int ret;

	ret = apple_smc_read_u16(power->smc, SMC_KEY(B0SS), &st);
	if (ret < 0)
		return ret;
	if (power->has_b0s1)
		apple_smc_read_s16(power->smc, SMC_KEY(B0S1), &s1);
	if (power->has_b0sr)
		apple_smc_read_s16(power->smc, SMC_KEY(B0SR), &sr);
	return sysfs_emit(buf, "0x%04x s1=%d sr=%d\n", st, s1, sr);
}
static DEVICE_ATTR_RO(safety_status);

static ssize_t charger_power_state_show(struct device *dev,
					struct device_attribute *attr, char *buf)
{
	struct macsmc_power *power = power_supply_get_drvdata(to_power_supply(dev));
	u32 st = 0;
	int ret;

	ret = apple_smc_read_u32(power->smc, SMC_KEY(CHPS), &st);
	if (ret < 0)
		return ret;
	return sysfs_emit(buf, "0x%08x\n", st);
}
static DEVICE_ATTR_RO(charger_power_state);

static ssize_t macsmc_hex_blob_show(struct apple_smc *smc, smc_key key,
				    size_t max_len, char *buf)
{
	u8 raw[112];
	size_t n = min(max_len, sizeof(raw));
	int ret;

	ret = apple_smc_read(smc, key, raw, n);
	if (ret < 0)
		return ret;
	return sysfs_emit(buf, "%*phN\n", ret, raw);
}

static ssize_t lifetime_raw_show(struct device *dev,
				 struct device_attribute *attr, char *buf)
{
	struct macsmc_power *power = power_supply_get_drvdata(to_power_supply(dev));

	return macsmc_hex_blob_show(power->smc, SMC_KEY(BLTP), 112, buf);
}
static DEVICE_ATTR_RO(lifetime_raw);

static ssize_t diag_info_show(struct device *dev,
			      struct device_attribute *attr, char *buf)
{
	struct macsmc_power *power = power_supply_get_drvdata(to_power_supply(dev));

	return macsmc_hex_blob_show(power->smc, SMC_KEY(BDBI), 17, buf);
}
static DEVICE_ATTR_RO(diag_info);

static ssize_t date_of_first_use_show(struct device *dev,
				      struct device_attribute *attr, char *buf)
{
	struct macsmc_power *power = power_supply_get_drvdata(to_power_supply(dev));

	return macsmc_hex_blob_show(power->smc, SMC_KEY(BDFU), 8, buf);
}
static DEVICE_ATTR_RO(date_of_first_use);

static ssize_t btra_raw_show(struct device *dev,
			     struct device_attribute *attr, char *buf)
{
	struct macsmc_power *power = power_supply_get_drvdata(to_power_supply(dev));

	return macsmc_hex_blob_show(power->smc, SMC_KEY(BTRA), 20, buf);
}
static DEVICE_ATTR_RO(btra_raw);

static ssize_t btrs_pct_show(struct device *dev,
			     struct device_attribute *attr, char *buf)
{
	struct macsmc_power *power = power_supply_get_drvdata(to_power_supply(dev));
	u8 val = 100;
	int ret;

	ret = apple_smc_read_u8(power->smc, SMC_KEY(BTRS), &val);
	if (ret < 0)
		return ret;
	return sysfs_emit(buf, "%u\n", val);
}
static DEVICE_ATTR_RO(btrs_pct);

static ssize_t btrt_mc_show(struct device *dev,
			    struct device_attribute *attr, char *buf)
{
	struct macsmc_power *power = power_supply_get_drvdata(to_power_supply(dev));
	int val = 0;
	int ret;

	ret = apple_smc_read_f32_scaled(power->smc, SMC_KEY(BTRT), &val, 1000);
	if (ret < 0)
		return ret;
	return sysfs_emit(buf, "%d\n", val);
}
static DEVICE_ATTR_RO(btrt_mc);

static ssize_t upo_status_show(struct device *dev,
			       struct device_attribute *attr, char *buf)
{
	struct macsmc_power *power = power_supply_get_drvdata(to_power_supply(dev));
	bool upor = false;
	u8 upos = 0, upot = 0;

	if (power->has_upor)
		apple_smc_read_flag(power->smc, SMC_KEY(UPOR), &upor);
	if (power->has_upos)
		apple_smc_read_u8(power->smc, SMC_KEY(UPOS), &upos);
	if (power->has_upot)
		apple_smc_read_u8(power->smc, SMC_KEY(UPOT), &upot);
	return sysfs_emit(buf, "recovery=%u status=0x%02x thresh=%u\n",
			  upor ? 1U : 0U, upos, upot);
}
static DEVICE_ATTR_RO(upo_status);

/*
 * The SMC keeps a record of a shutdown the battery forced until it is told to
 * drop it. As on macOS: take it once at boot, publish it, then clear it. It is
 * for diagnosis only and does not change the power budget.
 */
static void macsmc_battery_take_shutdown_record(struct macsmc_power *power)
{
	struct macsmc_shutdown_record *rec = &power->last_shutdown;
	struct apple_smc *smc = power->smc;
	int ret;

	if (!apple_smc_key_exists(smc, SMC_KEY(UB0C)))
		return;

	ret = apple_smc_read_u8(smc, SMC_KEY(UQd0), &rec->error_flags);
	if (ret < 0)
		ret = apple_smc_read_u8(smc, SMC_KEY(UPOF), &rec->error_flags);
	if (ret < 0)
		dev_warn(power->dev, "failed to read the shutdown record: %d\n", ret);

	if (apple_smc_read_u16(smc, SMC_KEY(UQK0), &rec->nominal_mah) < 0)
		apple_smc_read_u16(smc, SMC_KEY(UBNC), &rec->nominal_mah);

	rec->valid = ret >= 0 && (rec->error_flags || rec->nominal_mah);
	if (rec->valid) {
		apple_smc_read_flag(smc, SMC_KEY(UPOR), &rec->upo_reboot);
		apple_smc_read_u64(smc, SMC_KEY(UB0T), &rec->timestamp);
		dev_info(power->dev,
			 "last battery shutdown: unexpected=%u errors=%#x nominal=%u mAh time=%llu\n",
			 rec->upo_reboot, rec->error_flags, rec->nominal_mah,
			 rec->timestamp);
	}

	ret = apple_smc_write_u8(smc, SMC_KEY(UB0C), 1);
	if (ret < 0)
		dev_warn(power->dev, "failed to clear the shutdown record: %d\n", ret);
}

static ssize_t last_shutdown_show(struct device *dev,
				  struct device_attribute *attr, char *buf)
{
	struct macsmc_power *power = power_supply_get_drvdata(to_power_supply(dev));
	const struct macsmc_shutdown_record *rec = &power->last_shutdown;

	if (!rec->valid)
		return sysfs_emit(buf, "none\n");
	return sysfs_emit(buf, "unexpected=%u errors=0x%02x nominal_mah=%u time=%llu\n",
			  rec->upo_reboot, rec->error_flags, rec->nominal_mah,
			  rec->timestamp);
}
static DEVICE_ATTR_RO(last_shutdown);

static struct attribute *macsmc_battery_attrs[] = {
	&dev_attr_charge_full_nominal.attr,
	&dev_attr_cell_voltages_uv.attr,
	&dev_attr_voltage_cell_min_uv.attr,
	&dev_attr_voltage_cell_max_uv.attr,
	&dev_attr_voltage_cell_delta_uv.attr,
	&dev_attr_cell_resistance_mohm.attr,
	&dev_attr_resistance_mohm.attr,
	&dev_attr_ra_table_mohm.attr,
	&dev_attr_cell_qmax_uah.attr,
	&dev_attr_cell_dod.attr,
	&dev_attr_chem_id.attr,
	&dev_attr_max_instant_power_mw.attr,
	&dev_attr_cell_temps_dc.attr,
	&dev_attr_lifetime_stats.attr,
	&dev_attr_upo_count.attr,
	&dev_attr_upo_flags.attr,
	&dev_attr_upo_status.attr,
	&dev_attr_last_shutdown.attr,
	&dev_attr_btra_raw.attr,
	&dev_attr_btrs_pct.attr,
	&dev_attr_btrt_mc.attr,
	&dev_attr_pack_status.attr,
	&dev_attr_safety_status.attr,
	&dev_attr_charger_power_state.attr,
	&dev_attr_lifetime_raw.attr,
	&dev_attr_diag_info.attr,
	&dev_attr_date_of_first_use.attr,
	NULL,
};

static umode_t macsmc_battery_attr_is_visible(struct kobject *kobj,
					      struct attribute *attr, int n)
{
	struct device *dev = kobj_to_dev(kobj);
	struct power_supply *psy = to_power_supply(dev);
	struct macsmc_power *power = power_supply_get_drvdata(psy);

	if (attr == &dev_attr_charge_full_nominal.attr)
		return power->has_b0nc ? attr->mode : 0;
	if (attr == &dev_attr_cell_voltages_uv.attr)
		return power->has_cell_volt ? attr->mode : 0;
	if (attr == &dev_attr_voltage_cell_min_uv.attr ||
	    attr == &dev_attr_voltage_cell_max_uv.attr ||
	    attr == &dev_attr_voltage_cell_delta_uv.attr)
		return power->has_cell_minmax ? attr->mode : 0;
	if (attr == &dev_attr_cell_resistance_mohm.attr ||
	    attr == &dev_attr_resistance_mohm.attr)
		return (power->has_cell_r || power->has_br0w) ? attr->mode : 0;
	if (attr == &dev_attr_ra_table_mohm.attr)
		return power->has_ra_table ? attr->mode : 0;
	if (attr == &dev_attr_cell_qmax_uah.attr)
		return power->has_cell_qmax ? attr->mode : 0;
	if (attr == &dev_attr_cell_dod.attr)
		return power->has_cell_dod ? attr->mode : 0;
	if (attr == &dev_attr_chem_id.attr)
		return power->has_chem_id ? attr->mode : 0;
	if (attr == &dev_attr_max_instant_power_mw.attr)
		return power->has_bimx ? attr->mode : 0;
	if (attr == &dev_attr_cell_temps_dc.attr)
		return power->has_cell_temps ? attr->mode : 0;
	if (attr == &dev_attr_lifetime_stats.attr)
		return power->has_lifetime ? attr->mode : 0;
	if (attr == &dev_attr_upo_count.attr)
		return power->has_upoc ? attr->mode : 0;
	if (attr == &dev_attr_upo_flags.attr)
		return power->has_upof ? attr->mode : 0;
	if (attr == &dev_attr_upo_status.attr)
		return (power->has_upor || power->has_upos || power->has_upot) ? attr->mode : 0;
	if (attr == &dev_attr_btra_raw.attr)
		return power->has_btra ? attr->mode : 0;
	if (attr == &dev_attr_btrs_pct.attr)
		return power->has_btrs ? attr->mode : 0;
	if (attr == &dev_attr_btrt_mc.attr)
		return power->has_btrt ? attr->mode : 0;
	if (attr == &dev_attr_pack_status.attr)
		return power->has_b0ps ? attr->mode : 0;
	if (attr == &dev_attr_safety_status.attr)
		return power->has_b0ss ? attr->mode : 0;
	if (attr == &dev_attr_charger_power_state.attr)
		return power->has_chps ? attr->mode : 0;
	if (attr == &dev_attr_lifetime_raw.attr)
		return power->has_bltp ? attr->mode : 0;
	if (attr == &dev_attr_diag_info.attr)
		return power->has_bdbi ? attr->mode : 0;
	if (attr == &dev_attr_date_of_first_use.attr)
		return power->has_bdfu ? attr->mode : 0;
	return attr->mode;
}

static const struct attribute_group macsmc_battery_group = {
	.attrs = macsmc_battery_attrs,
	.is_visible = macsmc_battery_attr_is_visible,
};

static const struct attribute_group *macsmc_battery_groups[] = {
	&macsmc_battery_group,
	NULL,
};

/* The bound battery of the SMC at @smc. */
static struct macsmc_power *macsmc_power_battery_locked(const struct device_node *smc)
{
	lockdep_assert_held(&macsmc_power_dbg_lock);
	if (!g_power || !g_power->batt || !smc || g_power->smc->dev->of_node != smc)
		return NULL;
	return g_power;
}

int macsmc_battery_get_telemetry(const struct device_node *smc,
				 struct macsmc_battery_telemetry *out)
{
	struct macsmc_power *power;
	unsigned int i, n;
	u8 buic;
	u16 vu16;
	s16 vs16;
	s32 vs32;
	u32 vu32;
	int temp_mc;
	u64 now;

	memset(out, 0, sizeof(*out));
	out->soc_pct = -1;
	out->temp_dc = 250;

	guard(mutex)(&macsmc_power_dbg_lock);
	power = macsmc_power_battery_locked(smc);
	if (!power)
		return -ENODEV;

	n = macsmc_battery_cell_count(power);
	out->num_cells = n;
	out->on_ac = true;
	if (power->has_chis && !apple_smc_read_u32(power->smc, SMC_KEY(CHIS), &vu32))
		out->on_ac = vu32 != 0;
	if (!apple_smc_read_u8(power->smc, SMC_KEY(BUIC), &buic) && buic <= 100)
		out->soc_pct = buic;

	if (power->has_tb0t &&
	    !apple_smc_read_f32_scaled(power->smc, SMC_KEY(TB0T), &temp_mc, 1000) &&
	    temp_mc >= -30000 && temp_mc <= 90000) {
		out->temp_dc = temp_mc / 100;
	} else if (!apple_smc_read_u16(power->smc, SMC_KEY(B0AT), &vu16) &&
		   vu16 >= 2431 && vu16 <= 3631) {
		out->temp_dc = (int)vu16 - 2731;
	}

	if (!apple_smc_read_u16(power->smc, SMC_KEY(B0AV), &vu16))
		out->pack_mv = vu16;
	if (!apple_smc_read_s16(power->smc, SMC_KEY(B0AC), &vs16))
		out->pack_ma = vs16;
	if (!apple_smc_read_s32(power->smc, SMC_KEY(B0AP), &vs32))
		out->pack_mw = vs32;

	if (power->has_cell_volt) {
		for (i = 0; i < n; i++) {
			if (!apple_smc_read_u16(power->smc, macsmc_cell_v_keys[i], &vu16))
				out->cell_mv[i] = vu16;
		}
	}
	if (power->has_cell_minmax) {
		if (!apple_smc_read_u16(power->smc, SMC_KEY(BCMW), &vu16) &&
		    vu16 >= 2500 && vu16 <= 4600)
			out->cell_min_mv = vu16;
		if (!apple_smc_read_u16(power->smc, SMC_KEY(BCMV), &vu16) &&
		    vu16 >= 2500 && vu16 <= 4600)
			out->cell_max_mv = vu16;
	}

	macsmc_battery_read_pack_r_mohm(power, out->cell_r_mohm, &out->pack_r_mohm);

	/* Refresh slow-changing RaTable (BR00..BR14), BITV, and ChemID every 60 s */
	now = ktime_get_ns();
	if (!power->ra_cache_ns || now - power->ra_cache_ns >= 60ULL * NSEC_PER_SEC) {
		if (power->has_bitv &&
		    !apple_smc_read_u16(power->smc, SMC_KEY(BITV), &vu16) &&
		    vu16 >= 6000 && vu16 <= 15000)
			power->vcut_mv_cache = vu16;
		if (power->has_chem_id) {
			u8 raw[4];

			if (apple_smc_read(power->smc, SMC_KEY(B0CI), raw, sizeof(raw)) == 4)
				power->chem_id_cache = ((u32)raw[0] << 24) |
						       ((u32)raw[1] << 16) |
						       ((u32)raw[2] << 8) | raw[3];
		}
		if (power->has_ra_table) {
			bool ok = true;

			for (i = 0; i < MACSMC_BATT_RA_POINTS; i++) {
				if (apple_smc_read_u16(power->smc, macsmc_ra_keys[i], &vu16) < 0 ||
				    vu16 < 5 || vu16 > 3000) {
					ok = false;
					break;
				}
				power->ra_cache_mohm[i] = vu16;
			}
			power->ra_cache_valid = ok;
		}
		power->ra_cache_ns = now;
	}

	out->vcut_mv = power->vcut_mv_cache;
	out->chem_id = power->chem_id_cache;
	out->btrs_pct = 100;
	if (power->has_btrs && !apple_smc_read_u8(power->smc, SMC_KEY(BTRS), &buic) &&
	    buic <= 100)
		out->btrs_pct = buic;
	if (power->has_btrt)
		apple_smc_read_f32_scaled(power->smc, SMC_KEY(BTRT), &out->btrt_mc, 1000);
	if (power->has_b0ps) {
		u8 raw[2];

		if (apple_smc_read(power->smc, SMC_KEY(B0PS), raw, sizeof(raw)) == 2)
			out->pack_status = ((u16)raw[0] << 8) | raw[1];
	}
	if (power->has_b0ss && !apple_smc_read_u16(power->smc, SMC_KEY(B0SS), &vu16))
		out->safety_status = vu16;
	if (power->has_chps && !apple_smc_read_u32(power->smc, SMC_KEY(CHPS), &vu32))
		out->charger_power_state = vu32;
	if (power->ra_cache_valid) {
		memcpy(out->ra_table_mohm, power->ra_cache_mohm,
		       sizeof(out->ra_table_mohm));
		out->ra_table_valid = true;
	}
	return 0;
}
EXPORT_SYMBOL_GPL(macsmc_battery_get_telemetry);

/*
 * Pause or resume charging for the thermal governor. The hold stays recorded
 * until the SMC took the write that ends it, so a caller that gets an error can
 * simply ask again.
 */
static int macsmc_battery_set_thermal_hold(struct macsmc_power *power, bool hold)
{
	int ret;

	lockdep_assert_held(&power->charge_lock);

	if (hold == power->thermal_charge_throttled)
		return 0;
	if (hold) {
		ret = macsmc_battery_get_charge_behaviour_locked(power);
		if (ret < 0)
			return ret;
		/* Never override explicit user inhibit/force-discharge/auto-discharge */
		if (ret != POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO)
			return 0;
	}
	ret = macsmc_battery_set_charge_behaviour(power, hold ?
						  POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE :
						  POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO);
	if (ret < 0)
		return ret;
	power->thermal_charge_throttled = hold;
	return 1;
}

int macsmc_power_set_thermal_charge_limit(const struct device_node *smc, bool throttle)
{
	struct macsmc_power *power;
	int ret;

	guard(mutex)(&macsmc_power_dbg_lock);
	power = macsmc_power_battery_locked(smc);
	if (!power)
		return -ENODEV;

	scoped_guard(mutex, &power->charge_lock)
		ret = macsmc_battery_set_thermal_hold(power, throttle);
	if (ret > 0)
		power_supply_changed(power->batt);
	return min(ret, 0);
}
EXPORT_SYMBOL_GPL(macsmc_power_set_thermal_charge_limit);

static ssize_t adapter_info_show(struct device *dev,
				 struct device_attribute *attr, char *buf)
{
	struct macsmc_power *power = power_supply_get_drvdata(to_power_supply(dev));
	u16 ac_i = 0;
	u8 ac_n = 0, acap = 0, ac_p = 0, ac_q = 0, ac_r = 0, ac_t = 0;
	u8 acid = 0, aclc = 0, accf = 0, acdl = 0;

	apple_smc_read_u16(power->smc, SMC_KEY(AC-I), &ac_i);
	apple_smc_read_u8(power->smc, SMC_KEY(AC-N), &ac_n);
	apple_smc_read_u8(power->smc, SMC_KEY(ACAP), &acap);
	apple_smc_read_u8(power->smc, SMC_KEY(AC-P), &ac_p);
	apple_smc_read_u8(power->smc, SMC_KEY(AC-Q), &ac_q);
	apple_smc_read_u8(power->smc, SMC_KEY(AC-R), &ac_r);
	apple_smc_read_u8(power->smc, SMC_KEY(AC-T), &ac_t);
	if (power->has_acid)
		apple_smc_read_u8(power->smc, SMC_KEY(ACID), &acid);
	if (power->has_aclc)
		apple_smc_read_u8(power->smc, SMC_KEY(ACLC), &aclc);
	if (power->has_accf)
		apple_smc_read_u8(power->smc, SMC_KEY(ACCF), &accf);
	if (power->has_acdl)
		apple_smc_read_u8(power->smc, SMC_KEY(ACDL), &acdl);

	return sysfs_emit(buf,
			  "current_ma=%u ports=%u power_state=%u p=%u q=%u r=%u t=%u id=%u lc=%u cf=%u dl=0x%02x\n",
			  ac_i, ac_n, acap, ac_p, ac_q, ac_r, ac_t, acid, aclc, accf, acdl);
}
static DEVICE_ATTR_RO(adapter_info);

static struct attribute *macsmc_ac_attrs[] = {
	&dev_attr_adapter_info.attr,
	NULL,
};

static umode_t macsmc_ac_attr_is_visible(struct kobject *kobj,
					 struct attribute *attr, int n)
{
	struct device *dev = kobj_to_dev(kobj);
	struct power_supply *psy = to_power_supply(dev);
	struct macsmc_power *power = power_supply_get_drvdata(psy);

	if (attr == &dev_attr_adapter_info.attr)
		return power->has_ac_info ? attr->mode : 0;
	return attr->mode;
}

static const struct attribute_group macsmc_ac_group = {
	.attrs = macsmc_ac_attrs,
	.is_visible = macsmc_ac_attr_is_visible,
};

static const struct attribute_group *macsmc_ac_groups[] = {
	&macsmc_ac_group,
	NULL,
};

/*
 * PDTR is the power the system takes from the adapter (DC in) now, in watts.
 * With ACPW (what the adapter may deliver) it tells how much of the adapter is
 * in use; the battery's own power_now tells how much of that goes to charging.
 */
static int macsmc_ac_read_power_now(struct macsmc_power *power, int *uw)
{
	return apple_smc_read_f32_scaled(power->smc, SMC_KEY(PDTR), uw, 1000000);
}

static int macsmc_ac_get_property(struct power_supply *psy,
				  enum power_supply_property psp,
				  union power_supply_propval *val)
{
	struct macsmc_power *power = power_supply_get_drvdata(psy);
	int ret = 0;
	u32 vu32;

	switch (psp) {
	case POWER_SUPPLY_PROP_ONLINE:
		ret = apple_smc_read_u32(power->smc, SMC_KEY(CHIS), &vu32);
		if (ret < 0)
			break;
		val->intval = !!vu32;
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		ret = macsmc_read_u16_milli(power->smc, SMC_KEY(AC-n), &val->intval);
		break;
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
		ret = macsmc_read_u16_milli(power->smc, SMC_KEY(AC-i), &val->intval);
		break;
	case POWER_SUPPLY_PROP_INPUT_POWER_LIMIT:
		ret = apple_smc_read_u32(power->smc, SMC_KEY(ACPW), &vu32);
		if (ret < 0)
			break;
		val->intval = macsmc_power_scale(vu32, 1000);
		break;
	case POWER_SUPPLY_PROP_POWER_NOW:
		ret = macsmc_ac_read_power_now(power, &val->intval);
		break;
	default:
		return -EINVAL;
	}

	return ret;
}

static const struct power_supply_desc macsmc_ac_desc_template = {
	.name			= "macsmc-ac",
	.type			= POWER_SUPPLY_TYPE_MAINS,
	.get_property		= macsmc_ac_get_property,
};

static int macsmc_log_power_get(char *buf, const struct kernel_param *kp)
{
	guard(mutex)(&macsmc_power_dbg_lock);
	return param_get_bool(buf, kp);
}

static int macsmc_log_power_set(const char *val, const struct kernel_param *kp)
{
	bool enabled;
	int ret;

	ret = kstrtobool(val, &enabled);
	if (ret < 0)
		return ret;

	guard(mutex)(&macsmc_power_dbg_lock);
	WRITE_ONCE(log_power, enabled);
	if (g_power) {
		if (enabled)
			schedule_delayed_work(&g_power->dbg_log_work, 0);
		else
			cancel_delayed_work(&g_power->dbg_log_work);
	}

	return 0;
}

static void macsmc_dbg_work(struct work_struct *wrk)
{
	struct macsmc_power *power = container_of(to_delayed_work(wrk),
						  struct macsmc_power, dbg_log_work);

	if (!READ_ONCE(log_power))
		return;

	macsmc_do_dbg(power);

	guard(mutex)(&macsmc_power_dbg_lock);
	if (READ_ONCE(log_power) && g_power == power)
		schedule_delayed_work(&power->dbg_log_work, POWER_LOG_INTERVAL);
}

/*
 * From the freezer to the thaw no helper can run: orderly_poweroff() would fail
 * to start /sbin/poweroff and cut the power at once. The event ended the sleep,
 * so user space is back shortly. Go on without it if it is not.
 */
#define MACSMC_USERSPACE_WAIT	(10 * HZ)

static void macsmc_power_wait_userspace(void)
{
	if (usermodehelper_read_lock_wait(MACSMC_USERSPACE_WAIT) > 0)
		usermodehelper_read_unlock();
}

static void macsmc_power_orderly_poweroff(void)
{
	KUNIT_STATIC_STUB_REDIRECT(macsmc_power_orderly_poweroff);
	orderly_poweroff(true);
}

static void macsmc_power_critical_work(struct work_struct *wrk)
{
	struct macsmc_power *power = container_of(wrk, struct macsmc_power, critical_work);
	u16 bitv, b0av;
	u32 bcf0;

	if (!power->batt)
		return;

	/* Not when shutting down: helpers are off for good then. */
	if (system_state <= SYSTEM_RUNNING || system_state == SYSTEM_SUSPEND)
		macsmc_power_wait_userspace();

	/*
	 * Avoid duplicate atempts at emergency shutdown
	 */
	if (power->emergency_shutdown_triggered || system_state > SYSTEM_RUNNING)
		return;

	/*
	 * EMERGENCY: Check voltage vs design minimum.
	 * If we are below BITV, the battery is physically exhausted.
	 * We must shut down NOW to protect the filesystem.
	 */
	if (apple_smc_read_u16(power->smc, SMC_KEY(BITV), &bitv) >= 0 &&
	    apple_smc_read_u16(power->smc, SMC_KEY(B0AV), &b0av) >= 0 &&
	    b0av < bitv) {
		power->emergency_shutdown_triggered = true;
		dev_emerg(power->dev,
			  "Battery voltage (%d mV) below design minimum (%d mV)! Emergency shutdown.\n",
			  b0av, bitv);

		/*
		 * Shutdown is now imminent. Kick userspace again and give it some
		 * brief time to (hopefully) flush what's needed, before forcing.
		 */
		hw_protection_trigger("Battery voltage below design minimum", 1500);
	}

	/*
	 * Avoid duplicate attempts at orderly shutdown.
	 * Voltage check is above this as we may want to
	 * "upgrade" an orderly shutdown to a critical power
	 * off if voltage drops.
	 */
	if (power->orderly_shutdown_triggered || system_state > SYSTEM_RUNNING)
		return;

	/*
	 * Check if SMC flagged the battery as empty.
	 * We trigger a graceful shutdown to let the OS save data.
	 */
	if (macsmc_battery_read_bcf0(power, &bcf0) == 0 && bcf0 != 0) {
		power->orderly_shutdown_triggered = true;
		dev_crit(power->dev, "Battery critical (empty flag set). Triggering orderly shutdown.\n");
		macsmc_power_orderly_poweroff();
	}
}

static int macsmc_power_event(struct notifier_block *nb, unsigned long event, void *data)
{
	struct macsmc_power *power = container_of(nb, struct macsmc_power, nb);

	/*
	 * SMC Event IDs are correlated to physical events (e.g. charger
	 * connect/disconnect) but the exact meaning of each ID is predicted.
	 * 0x71... indicates power/battery events.
	 */
	if ((event & 0xffffff00) == 0x71010100 || /* Charger status change */
	    (event & 0xffff0000) == 0x71060000 || /* Port charge state change */
	    (event & 0xffff0000) == 0x71130000) { /* Connector insert/remove event */
		/*
		 * Let a charger plugged in or removed end s2idle if user space
		 * enabled power/wakeup. In deep sleep, the SMC driver decides
		 * which port events are a full wake and which a dark one.
		 */
		if ((event & 0xffff0000) == 0x71130000 &&
		    pm_suspend_target_state == PM_SUSPEND_TO_IDLE &&
		    device_may_wakeup(power->dev))
			pm_wakeup_dev_event(power->dev, 0, true);

		if (power->batt)
			power_supply_changed(power->batt);
		if (power->ac)
			power_supply_changed(power->ac);
		return NOTIFY_OK;
	} else if (event == 0x71020000) {
		/* Critical battery warning. It ends a sleep, to shut down properly. */
		if (power->batt) {
			pm_system_wakeup();
			schedule_work(&power->critical_work);
		}
		return NOTIFY_OK;
	} else if ((event & 0xffff0000) == 0x72010000) {
		/* Button event handled by macsmc-hid, but let's do a debug print */
		if (READ_ONCE(log_power))
			macsmc_do_dbg(power);
		return NOTIFY_OK;
	}

	return NOTIFY_DONE;
}

static int macsmc_read_identity(struct apple_smc *smc, smc_key key,
			       char *out, size_t capacity)
{
	struct apple_smc_key_info info;
	int ret;

	if (!capacity)
		return -EINVAL;
	out[0] = '\0';
	ret = apple_smc_get_key_info(smc, key, &info);
	if (ret < 0)
		return ret;
	if (!info.size || info.size >= capacity || !(info.flags & APPLE_SMC_READABLE))
		return -EINVAL;
	/* SMC read requests must describe this key, not the destination buffer. */
	ret = apple_smc_read(smc, key, out, info.size);
	if (ret != info.size) {
		out[0] = '\0';
		return ret < 0 ? ret : -EIO;
	}
	out[info.size] = '\0';
	return 0;
}

static bool macsmc_power_smc_quirk(const struct device_node *smc_np,
				   const char *prop)
{
	if (!smc_np)
		return false;

	return of_property_read_bool(smc_np, prop) ||
	       of_device_is_compatible(smc_np, "apple,t8140-smc");
}

static int macsmc_power_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct apple_smc *smc;
	struct power_supply_config psy_cfg = {};
	struct apple_smc_key_info info;
	struct macsmc_power *power;
	bool has_battery = false;
	bool has_ac_adapter = false;
	int ret = -ENODEV;
	bool flag;
	u16 vu16;
	u32 val32;
	enum power_supply_property *props;
	size_t nprops;

	if (!dev->parent)
		return dev_err_probe(dev, -ENODEV, "Missing SMC parent\n");
	smc = dev_get_drvdata(dev->parent);
	if (!smc)
		return -ENODEV;

	power = devm_kzalloc_obj(dev, *power);
	if (!power)
		return -ENOMEM;

	power->dev = dev;
	power->smc = smc;
	ret = devm_mutex_init(dev, &power->charge_lock);
	if (ret)
		return ret;
	dev_set_drvdata(dev, power);

	ret = devm_work_autocancel(dev, &power->critical_work, macsmc_power_critical_work);
	if (ret)
		return ret;
	INIT_DELAYED_WORK(&power->dbg_log_work, macsmc_dbg_work);

	/*
	 * Check for battery presence.
	 * B0AV is a fundamental key.
	 */
	if (apple_smc_read_u16(power->smc, SMC_KEY(B0AV), &vu16) == 0 &&
	    macsmc_battery_get_status(power) > POWER_SUPPLY_STATUS_UNKNOWN)
		has_battery = true;

	/*
	 * Check for AC adapter presence.
	 * CHIS is a fundamental key.
	 */
	if (apple_smc_key_exists(smc, SMC_KEY(CHIS)))
		has_ac_adapter = true;

	if (!has_battery && !has_ac_adapter)
		return -ENODEV;

	if (has_battery) {
		power->batt_desc = macsmc_battery_desc_template;
		props = devm_kzalloc_objs(dev, enum power_supply_property,
					  MACSMC_MAX_BATT_PROPS);
		if (!props)
			return -ENOMEM;

		nprops = 0;

		/* Fundamental properties */
		props[nprops++] = POWER_SUPPLY_PROP_STATUS;
		props[nprops++] = POWER_SUPPLY_PROP_PRESENT;
		props[nprops++] = POWER_SUPPLY_PROP_VOLTAGE_NOW;
		props[nprops++] = POWER_SUPPLY_PROP_CURRENT_NOW;
		props[nprops++] = POWER_SUPPLY_PROP_POWER_NOW;
		props[nprops++] = POWER_SUPPLY_PROP_CAPACITY;
		props[nprops++] = POWER_SUPPLY_PROP_CAPACITY_LEVEL;
		props[nprops++] = POWER_SUPPLY_PROP_TEMP;
		props[nprops++] = POWER_SUPPLY_PROP_CYCLE_COUNT;
		props[nprops++] = POWER_SUPPLY_PROP_HEALTH;
		props[nprops++] = POWER_SUPPLY_PROP_SCOPE;
		props[nprops++] = POWER_SUPPLY_PROP_MODEL_NAME;
		props[nprops++] = POWER_SUPPLY_PROP_SERIAL_NUMBER;
		/*
		 * BMDT is normally the manufacture date as YYMMDD from 1992.
		 * Where the SMC does not follow that layout (described by
		 * apple,no-battery-mfg-date on the SMC node, or legacy
		 * apple,t8140-smc DTBs), leave the date out rather than report
		 * a wrong one: the key reads as six ASCII digits with the same
		 * type, size and flags as on standard machines.
		 */
		if (!macsmc_power_smc_quirk(dev->parent->of_node,
					    "apple,no-battery-mfg-date")) {
			props[nprops++] = POWER_SUPPLY_PROP_MANUFACTURE_YEAR;
			props[nprops++] = POWER_SUPPLY_PROP_MANUFACTURE_MONTH;
			props[nprops++] = POWER_SUPPLY_PROP_MANUFACTURE_DAY;
		}

		/* Extended properties usually present */
		props[nprops++] = POWER_SUPPLY_PROP_TIME_TO_EMPTY_NOW;
		props[nprops++] = POWER_SUPPLY_PROP_TIME_TO_FULL_NOW;
		if (apple_smc_key_exists(smc, SMC_KEY(BITV)))
			props[nprops++] = POWER_SUPPLY_PROP_VOLTAGE_MIN_DESIGN;
		props[nprops++] = POWER_SUPPLY_PROP_VOLTAGE_MAX_DESIGN;
		props[nprops++] = POWER_SUPPLY_PROP_VOLTAGE_MIN;
		props[nprops++] = POWER_SUPPLY_PROP_VOLTAGE_MAX;
		if (apple_smc_key_exists(smc, SMC_KEY(B0RC)))
			props[nprops++] = POWER_SUPPLY_PROP_CHARGE_TERM_CURRENT;
		if (apple_smc_key_exists(smc, SMC_KEY(B0RI)))
			props[nprops++] = POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT_MAX;
		if (apple_smc_key_exists(smc, SMC_KEY(B0RV)))
			props[nprops++] = POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE;
		props[nprops++] = POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN;
		props[nprops++] = POWER_SUPPLY_PROP_CHARGE_FULL;
		props[nprops++] = POWER_SUPPLY_PROP_CHARGE_NOW;
		props[nprops++] = POWER_SUPPLY_PROP_ENERGY_FULL_DESIGN;
		props[nprops++] = POWER_SUPPLY_PROP_ENERGY_FULL;
		props[nprops++] = POWER_SUPPLY_PROP_ENERGY_NOW;
		props[nprops++] = POWER_SUPPLY_PROP_CHARGE_COUNTER;

		/* Detect features based on key availability */
		if (apple_smc_key_exists(smc, SMC_KEY(CHTE)))
			power->has_chte = true;
		if (apple_smc_key_exists(smc, SMC_KEY(CH0C)))
			power->has_ch0c = true;
		if (apple_smc_key_exists(smc, SMC_KEY(CH0I)))
			power->has_ch0i = true;
		else if (apple_smc_key_exists(smc, SMC_KEY(CH0J)))
			power->has_ch0j = true;
		if (!power->has_ch0i &&
		    apple_smc_get_key_info(smc, SMC_KEY(CHIE), &info) >= 0 &&
		    macsmc_chie_key_usable(&info))
			power->has_chie = true;

		ret = apple_smc_get_key_info(power->smc, SMC_KEY(BCF0), &info);
		if (ret) {
			dev_err(&pdev->dev, "Failed to determine BCF0 key size\n");
			return ret;
		}
		if (info.size == 1)
			power->fw_ge_27 = true;
		else if (info.size == 4)
			power->fw_ge_27 = false;
		else {
			dev_err(&pdev->dev, "Unexpected BCF0 key size %d\n", info.size);
			return -EIO;
		}

		power->b0rm_native = power->fw_ge_27 ||
				     macsmc_power_smc_quirk(dev->parent->of_node,
							    "apple,b0rm-native");
		/*
		 * CURRENT_NOW reports B0AC as a signed 16-bit mA value, negative
		 * while the battery discharges. Let its sign decide the
		 * charging status wherever the SMC reports B0AC with that type.
		 */
		power->status_from_current =
			!apple_smc_get_key_info(power->smc, SMC_KEY(B0AC), &info) &&
			info.type_code == __SMC_KEY('s', 'i', '1', '6') &&
			info.size == sizeof(s16);

		/*
		 * Preserve firmware charge policy until userspace changes it:
		 * the inhibitors (CHTE, CH0C, CH0I) and CH0K/CH0B persist in the
		 * SMC, and binding the driver is not a request to reset them.
		 */
		/* Detect charge limit method (CHWA vs CHLS) */
		if (apple_smc_read_flag(power->smc, SMC_KEY(CHWA), &flag) == 0)
			power->has_chwa = true;
		else if (apple_smc_read_u16(power->smc, SMC_KEY(CHLS), &vu16) >= 0)
			power->has_chls = true;

		if (power->has_chls && (vu16 & CHLS_FORCE_DISCHARGE) &&
		    !macsmc_chls_has_limit(vu16))
			dev_warn(dev, "CHLS force-discharge without a limit; select charge_behaviour=auto to clear\n");
		if (power->has_chls && macsmc_chls_holds(power, vu16))
			dev_info(dev, "CHLS holds the charge from an earlier boot; the charge limit before it is not known\n");

		/*
		 * CHLS carries auto-discharge, so a CHLS-only Mac can select auto
		 * to leave it as well.
		 */
		power->batt_desc.charge_behaviours =
			macsmc_battery_charge_behaviours(power);
		if (power->batt_desc.charge_behaviours)
			props[nprops++] = POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR;

		if (power->has_chwa || power->has_chls) {
			props[nprops++] = POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD;
			props[nprops++] = POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD;
		}

		if (nprops > MACSMC_MAX_BATT_PROPS)
			return -ENOMEM;

		power->batt_desc.properties = props;
		power->batt_desc.num_properties = nprops;

		/* Fetch identity strings */
		macsmc_read_identity(smc, SMC_KEY(BMDN), power->model_name,
				     sizeof(power->model_name));
		macsmc_read_identity(smc, SMC_KEY(BMSN), power->serial_number,
				     sizeof(power->serial_number));
		macsmc_read_identity(smc, SMC_KEY(BMDT), power->mfg_date,
				     sizeof(power->mfg_date));

		macsmc_battery_init_cells(power);

		/* Probe extended per-cell, impedance, RaTable & lifetime SMC keys */
		{
			unsigned int ci, nc = macsmc_battery_cell_count(power);

			power->has_chis = apple_smc_key_exists(smc, SMC_KEY(CHIS));
			power->has_tb0t = apple_smc_key_exists(smc, SMC_KEY(TB0T));
			power->has_bitv = apple_smc_key_exists(smc, SMC_KEY(BITV));
			power->has_br0w = apple_smc_key_exists(smc, SMC_KEY(BR0W));
			power->has_cell_minmax =
				apple_smc_key_exists(smc, SMC_KEY(BCMW)) &&
				apple_smc_key_exists(smc, SMC_KEY(BCMV));
			power->has_chem_id = apple_smc_key_exists(smc, SMC_KEY(B0CI));
			power->has_bimx = apple_smc_key_exists(smc, SMC_KEY(BIMX));
			power->has_cell_temps =
				apple_smc_key_exists(smc, SMC_KEY(B1AT)) &&
				apple_smc_key_exists(smc, SMC_KEY(B2AT));
			power->has_lifetime =
				apple_smc_key_exists(smc, SMC_KEY(BLCM)) &&
				apple_smc_key_exists(smc, SMC_KEY(BLCX));
			power->has_upoc = apple_smc_key_exists(smc, SMC_KEY(UPOC));
			power->has_upof = apple_smc_key_exists(smc, SMC_KEY(UPOF));
			power->has_upor = apple_smc_key_exists(smc, SMC_KEY(UPOR));
			power->has_upos = apple_smc_key_exists(smc, SMC_KEY(UPOS));
			power->has_upot = apple_smc_key_exists(smc, SMC_KEY(UPOT));
			power->has_btra = apple_smc_key_exists(smc, SMC_KEY(BTRA));
			power->has_btrs = apple_smc_key_exists(smc, SMC_KEY(BTRS));
			power->has_btrt = apple_smc_key_exists(smc, SMC_KEY(BTRT));
			power->has_b0ps = apple_smc_key_exists(smc, SMC_KEY(B0PS));
			power->has_b0ss = apple_smc_key_exists(smc, SMC_KEY(B0SS));
			power->has_b0s1 = apple_smc_key_exists(smc, SMC_KEY(B0S1));
			power->has_b0sr = apple_smc_key_exists(smc, SMC_KEY(B0SR));
			power->has_chps = apple_smc_key_exists(smc, SMC_KEY(CHPS));
			power->has_bltp = apple_smc_key_exists(smc, SMC_KEY(BLTP));
			power->has_bdbi = apple_smc_key_exists(smc, SMC_KEY(BDBI));
			power->has_bdfu = apple_smc_key_exists(smc, SMC_KEY(BDFU));

			if (nc > 0) {
				bool v_ok = true, r_ok = true, q_ok = true, d_ok = true;

				for (ci = 0; ci < nc; ci++) {
					if (!apple_smc_key_exists(smc, macsmc_cell_v_keys[ci]))
						v_ok = false;
					if (!apple_smc_key_exists(smc, macsmc_cell_r_keys[ci]))
						r_ok = false;
					if (!apple_smc_key_exists(smc, macsmc_cell_qmax_keys[ci]))
						q_ok = false;
					if (!apple_smc_key_exists(smc, macsmc_cell_dod_keys[ci]))
						d_ok = false;
				}
				power->has_cell_volt = v_ok;
				power->has_cell_r = r_ok;
				power->has_cell_qmax = q_ok;
				power->has_cell_dod = d_ok;
			}
			power->has_ra_table = true;
			for (ci = 0; ci < MACSMC_BATT_RA_POINTS; ci++) {
				if (!apple_smc_key_exists(smc, macsmc_ra_keys[ci])) {
					power->has_ra_table = false;
					break;
				}
			}
		}

		macsmc_battery_take_shutdown_record(power);

		/* Enable critical shutdown notifications by reading status once */
		macsmc_battery_read_bcf0(power, &val32);

		psy_cfg = (struct power_supply_config){
			.drv_data = power,
			.attr_grp = macsmc_battery_groups,
		};
		/*
		 * Only expose B0NC where gas-gauge capacities are known to be
		 * native little-endian; older 4-byte-BCF0 firmware has not been
		 * checked for B0NC byte order.
		 */
		if (power->b0rm_native &&
		    apple_smc_get_key_info(power->smc, SMC_KEY(B0NC), &info) >= 0 &&
		    macsmc_b0nc_key_usable(&info))
			power->has_b0nc = true;

		power->batt = devm_power_supply_register(dev, &power->batt_desc, &psy_cfg);
		if (IS_ERR(power->batt)) {
			dev_err_probe(dev, PTR_ERR(power->batt),
				      "Failed to register battery\n");
			/* Don't return failure yet; try AC registration first */
			power->batt = NULL;
		}
	}

	if (has_ac_adapter) {
		power->ac_desc = macsmc_ac_desc_template;
		props = devm_kzalloc_objs(dev, enum power_supply_property,
					  MACSMC_MAX_AC_PROPS);
		if (!props)
			return -ENOMEM;

		nprops = 0;

		/* Online status is fundamental */
		props[nprops++] = POWER_SUPPLY_PROP_ONLINE;

		/* Input power limits are usually available */
		if (apple_smc_key_exists(power->smc, SMC_KEY(ACPW)))
			props[nprops++] = POWER_SUPPLY_PROP_INPUT_POWER_LIMIT;

		if (apple_smc_key_exists(power->smc, SMC_KEY(PDTR)))
			props[nprops++] = POWER_SUPPLY_PROP_POWER_NOW;

		/* macOS 15.4+ firmware dropped legacy AC keys (AC-n, AC-i) */
		if (apple_smc_read_u16(power->smc, SMC_KEY(AC-n), &vu16) >= 0) {
			props[nprops++] = POWER_SUPPLY_PROP_VOLTAGE_NOW;
			props[nprops++] = POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT;
		}

		if (nprops > MACSMC_MAX_AC_PROPS)
			return -ENOMEM;

		power->ac_desc.properties = props;
		power->ac_desc.num_properties = nprops;

		power->has_acid = apple_smc_key_exists(power->smc, SMC_KEY(ACID));
		power->has_aclc = apple_smc_key_exists(power->smc, SMC_KEY(ACLC));
		power->has_accf = apple_smc_key_exists(power->smc, SMC_KEY(ACCF));
		power->has_acdl = apple_smc_key_exists(power->smc, SMC_KEY(ACDL));
		power->has_ac_info =
			apple_smc_key_exists(power->smc, SMC_KEY(AC-I)) ||
			apple_smc_key_exists(power->smc, SMC_KEY(AC-N)) ||
			apple_smc_key_exists(power->smc, SMC_KEY(ACAP)) ||
			power->has_acid;

		psy_cfg = (struct power_supply_config){
			.drv_data = power,
			.attr_grp = macsmc_ac_groups,
		};
		power->ac = devm_power_supply_register(dev, &power->ac_desc, &psy_cfg);
		if (IS_ERR(power->ac)) {
			dev_err_probe(dev, PTR_ERR(power->ac),
				      "Failed to register AC adapter\n");
			power->ac = NULL;
		}
	}

	/* Final check: did we register anything? */
	if (!power->batt && !power->ac)
		return -ENODEV;

	/* Waking for the charger is opt-in through power/wakeup. */
	device_set_wakeup_capable(dev, true);

	/* Both work items were set up above, before anything can queue them. */
	power->nb.notifier_call = macsmc_power_event;
	blocking_notifier_chain_register(&smc->event_handlers, &power->nb);

	mutex_lock(&macsmc_power_dbg_lock);
	g_power = power;
	if (log_power)
		schedule_delayed_work(&power->dbg_log_work, 0);
	mutex_unlock(&macsmc_power_dbg_lock);

	device_enable_async_suspend(dev);
	return 0;
}

static void macsmc_power_remove(struct platform_device *pdev)
{
	struct macsmc_power *power = dev_get_drvdata(&pdev->dev);

	/*
	 * Stop new work first: the notifier queues the critical work and the
	 * log_power parameter queues the log through g_power. The debug work
	 * re-arms itself, so disable it and wait, as devm frees power next.
	 */
	blocking_notifier_chain_unregister(&power->smc->event_handlers, &power->nb);
	mutex_lock(&macsmc_power_dbg_lock);
	if (g_power == power)
		g_power = NULL;
	mutex_unlock(&macsmc_power_dbg_lock);

	scoped_guard(mutex, &power->charge_lock) {
		int ret = macsmc_battery_set_thermal_hold(power, false);

		if (ret < 0)
			dev_err(&pdev->dev, "failed to resume charging: %d\n", ret);
	}

	disable_delayed_work_sync(&power->dbg_log_work);
	cancel_work_sync(&power->critical_work);
	device_init_wakeup(&pdev->dev, false);
}

/*
 * The charge moved while asleep, and an event's uevent that ran before the SMC
 * was back found nothing to report.
 */
static void macsmc_power_complete(struct device *dev)
{
	struct macsmc_power *power = dev_get_drvdata(dev);

	if (power->batt)
		power_supply_changed(power->batt);
	if (power->ac)
		power_supply_changed(power->ac);
}

#ifdef CONFIG_HIBERNATION
static int macsmc_power_freeze(struct device *dev)
{
	struct macsmc_power *power = dev_get_drvdata(dev);
	u16 chls;
	bool chwa;

	guard(mutex)(&power->charge_lock);
	power->hib_saved.chls_valid = false;
	power->hib_saved.chwa_valid = false;

	if (power->has_chls &&
	    apple_smc_read_u16(power->smc, SMC_KEY(CHLS), &chls) == 0) {
		power->hib_saved.chls = chls;
		power->hib_saved.chls_valid = true;
	} else if (power->has_chwa &&
		   apple_smc_read_flag(power->smc, SMC_KEY(CHWA), &chwa) == 0) {
		power->hib_saved.chwa = chwa;
		power->hib_saved.chwa_valid = true;
	}
	return 0;
}

static int macsmc_power_restore(struct device *dev)
{
	struct macsmc_power *power = dev_get_drvdata(dev);
	int ret;

	if (!pm_hibernate_restored_cold())
		return 0;

	guard(mutex)(&power->charge_lock);
	if (power->hib_saved.chls_valid) {
		ret = apple_smc_write_u16(power->smc, SMC_KEY(CHLS),
					  power->hib_saved.chls);
		if (ret < 0)
			dev_warn(dev, "hibernation restore: failed to restore CHLS (%#x): %d\n",
				 power->hib_saved.chls, ret);
		power->hib_saved.chls_valid = false;
	} else if (power->hib_saved.chwa_valid) {
		ret = apple_smc_write_flag(power->smc, SMC_KEY(CHWA),
					   power->hib_saved.chwa);
		if (ret < 0)
			dev_warn(dev, "hibernation restore: failed to restore CHWA (%u): %d\n",
				 power->hib_saved.chwa, ret);
		power->hib_saved.chwa_valid = false;
	}
	return 0;
}
#endif

static const struct dev_pm_ops macsmc_power_pm_ops = {
#ifdef CONFIG_HIBERNATION
	.freeze = macsmc_power_freeze,
	.poweroff = macsmc_power_freeze,
	.restore = macsmc_power_restore,
#endif
	.complete = pm_sleep_ptr(macsmc_power_complete),
};

static const struct platform_device_id macsmc_power_id[] = {
	{ .name = "macsmc-power" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(platform, macsmc_power_id);

static struct platform_driver macsmc_power_driver = {
	.driver = {
		.name = "macsmc-power",
		.pm = pm_sleep_ptr(&macsmc_power_pm_ops),
	},
	.id_table = macsmc_power_id,
	.probe = macsmc_power_probe,
	.remove = macsmc_power_remove,
};
module_platform_driver(macsmc_power_driver);

MODULE_LICENSE("Dual MIT/GPL");
MODULE_DESCRIPTION("Apple SMC battery and power management driver");
MODULE_AUTHOR("Hector Martin <marcan@marcan.st>");
MODULE_AUTHOR("Michael Reeves <michael.reeves077@gmail.com>");

#if IS_ENABLED(CONFIG_MACSMC_POWER_KUNIT_TEST)
#include "macsmc-power-test.c"
#endif
