// SPDX-License-Identifier: GPL-2.0-only
/*
 * Maxim MAX77779 battery charger: I2C/SPMI status, bypass-charging inhibit,
 * JEITA temperature guard, 8-state thermal cooling with strictest-wins
 * multi-voter arbitration, and fail-closed USB-C overheat VBUS isolation.
 *
 * Register map (8-bit registers):
 *   CHG_INT_OK     (0xb6): BIT(6) CHGIN_OK, BIT(5) WCIN_OK
 *   CHG_DETAILS_01 (0xb8): GENMASK(3, 0) CHG_DTLS
 *   CHG_CNFG_00    (0xbc): GENMASK(3, 0) MODE (0x4 BUCK_ONLY, 0x5 CHG_BUCK)
 *   CHG_CNFG_02    (0xbe): GENMASK(5, 0) CHGCC (fast-charge current)
 *   CHG_CNFG_04    (0xc0): GENMASK(5, 0) CHG_CV_PRM (float voltage, CHGPROT)
 *   CHG_CNFG_06    (0xc2): GENMASK(3, 2) CHGPROT (0b11 unlock, 0b00 lock)
 *   CHG_CNFG_09    (0xc5): GENMASK(6, 0) CHGIN_ILIM (USB input current limit)
 *   CHG_CNFG_12    (0xc8): BIT(5) CHGINSEL (hardware CHGIN input enable)
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/i2c.h>
#include <linux/minmax.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/power_supply.h>
#include <linux/regmap.h>
#include <linux/spmi.h>
#include <linux/thermal.h>
#include <linux/usb/tcpci.h>
#include <linux/workqueue.h>

#define MAX77779_CHG_INT_OK		0xb6
#define  MAX77779_CHGIN_OK		BIT(6)
#define  MAX77779_WCIN_OK		BIT(5)
#define  MAX77779_INPUT_OK		(MAX77779_CHGIN_OK | MAX77779_WCIN_OK)
#define MAX77779_CHG_DETAILS_01		0xb8
#define  MAX77779_CHG_DTLS		GENMASK(3, 0)
#define MAX77779_CHG_CNFG_00		0xbc
#define  MAX77779_MODE			GENMASK(3, 0)
#define  MAX77779_MODE_BUCK		0x4
#define  MAX77779_MODE_CHG_BUCK		0x5
#define MAX77779_CHG_CNFG_02		0xbe
#define  MAX77779_CHGCC			GENMASK(5, 0)
#define MAX77779_CHG_CNFG_04		0xc0
#define  MAX77779_CHG_CV_PRM		GENMASK(5, 0)
#define MAX77779_CHG_CNFG_06		0xc2
#define  MAX77779_CHGPROT		GENMASK(3, 2)
#define  MAX77779_CHGPROT_UNLOCK	0x3
#define  MAX77779_CHGPROT_LOCK		0x0
#define MAX77779_CHG_CNFG_09		0xc5
#define  MAX77779_CHGIN_ILIM		GENMASK(6, 0)
#define MAX77779_CHG_CNFG_12		0xc8
#define  MAX77779_CHGINSEL		BIT(5)

/* Standard USB-C TCPCI ROLE_CTRL value to open both CC pins (remove Rd) */
#define MAX77779_TCPC_ROLE_OPEN		\
	(FIELD_PREP(TCPC_ROLE_CTRL_CC2, TCPC_ROLE_CTRL_CC_OPEN) | \
	 FIELD_PREP(TCPC_ROLE_CTRL_CC1, TCPC_ROLE_CTRL_CC_OPEN))
#define MAX77779_TCPC_ROLE_SINK_RD	\
	(FIELD_PREP(TCPC_ROLE_CTRL_CC2, TCPC_ROLE_CTRL_CC_RD) | \
	 FIELD_PREP(TCPC_ROLE_CTRL_CC1, TCPC_ROLE_CTRL_CC_RD))

#define MAX77779_POLL_MS		10000
#define MAX77779_GUARD_PERIOD_MS	30000
#define MAX77779_GUARD_RETRY_MS		2000
#define MAX77779_USBC_PERIOD_MS		5000
#define MAX77779_USBC_FAST_MS		1000

/* Hard safety ceilings without negotiated USB-PD higher-power contract */
#define MAX77779_SAFE_ICL_MAX_UA	1500000
#define MAX77779_SAFE_ICL_NO_GAUGE_UA	500000
#define MAX77779_SAFE_CC_MAX_UA		1500000
#define MAX77779_SAFE_CV_DEFAULT_MV	4400
#define MAX77779_CV_MIN_MV		4000
#define MAX77779_CV_MAX_MV		4500
#define MAX77779_CV_STEP_MV		10

/* Continuous-USB 80%/75% bypass charging defaults */
#define MAX77779_SOC_START_DEFAULT	75
#define MAX77779_SOC_END_DEFAULT	80

/* JEITA temperature guard: 6 bands in [0.0, 50.0) C, 2.0 C hysteresis */
#define MAX77779_JEITA_NBANDS		6
#define MAX77779_JEITA_HYST_DECIC	20

/* USB-C connector overheat monitor thresholds (millidegrees Celsius) */
#define MAX77779_USBC_CUTOFF_MC		52000
#define MAX77779_USBC_ABS_CUTOFF_MC	57000
#define MAX77779_USBC_DELTA_MC		2000
#define MAX77779_USBC_RELEASE_MC	48000
#define MAX77779_USBC_FAIL_LIMIT	3
#define MAX77779_USBC_RELEASE_SAMPLES	2
#define MAX77779_TEMP_VALID_MIN_MC	(-200000)
#define MAX77779_TEMP_VALID_MAX_MC	200000

/* 8-state cooling device (0..7) */
#define MAX77779_CDEV_STATE_UNRESTRICTED	0
#define MAX77779_CDEV_STATE_INHIBIT		6
#define MAX77779_CDEV_STATE_USBC_DISCONNECT	7
#define MAX77779_CDEV_MAX_STATE			7

static bool temp_guard = true;
module_param(temp_guard, bool, 0644);
MODULE_PARM_DESC(temp_guard,
		 "Enable 6-band JEITA battery temperature protection (default on)");

static bool continuous_usb_limit = true;
module_param(continuous_usb_limit, bool, 0644);
MODULE_PARM_DESC(continuous_usb_limit,
		 "Enable 80%/75% continuous-USB buck-only bypass charging (default on)");

static char guard_psy[32] = "max77779-battery";
module_param_string(guard_psy, guard_psy, sizeof(guard_psy), 0444);
MODULE_PARM_DESC(guard_psy,
		 "Battery power supply read by JEITA and SoC bypass guards");

/* CHG_DETAILS_01.CHG_DTLS */
enum {
	MAX77779_DTLS_DEAD_BATTERY = 0x0,
	MAX77779_DTLS_FAST_CC = 0x1,
	MAX77779_DTLS_FAST_CV = 0x2,
	MAX77779_DTLS_TOP_OFF = 0x3,
	MAX77779_DTLS_DONE = 0x4,
};

struct max77779_jeita_band {
	int min_decic;
	int max_decic;
	u32 cv_mv;
	u32 cc_ua;
	u8 restrict_rank;	/* higher = more restrictive */
};

/*
 * 6-band JEITA envelope:
 *   < 0.0 C or >= 50.0 C : hard inhibit (MODE = 0x4 BUCK_ONLY)
 *   0.0 - 10.0 C         : CC <= 1500 mA
 *   10.0 - 20.0 C        : CC <= 1500 mA
 *   20.0 - 42.0 C        : nominal (up to charge_control_end_threshold)
 *   42.0 - 46.0 C        : CV <= 4.30 V, CC <= 1500 mA (inhibit if Vcell >= 4.30 V)
 *   46.0 - 48.0 C        : CV <= 4.20 V, CC <= 1000 mA (inhibit if Vcell >= 4.20 V)
 *   48.0 - 50.0 C        : CV <= 4.20 V, CC <= 1000 mA (inhibit if Vcell >= 4.20 V)
 */
static const struct max77779_jeita_band max77779_jeita_bands[MAX77779_JEITA_NBANDS] = {
	{   0, 100, 4400, 1500000, 1 },
	{ 100, 200, 4400, 1500000, 1 },
	{ 200, 420, 4400, 1500000, 0 },
	{ 420, 460, 4300, 1500000, 2 },
	{ 460, 480, 4200, 1000000, 3 },
	{ 480, 500, 4200, 1000000, 4 },
};

/* Input current limit caps (uA) for cooling states 0..7 */
static const u32 max77779_cdev_icl_ua[MAX77779_CDEV_MAX_STATE + 1] = {
	1500000,	/* 0: unrestricted USB */
	1200000,	/* 1 */
	 900000,	/* 2 */
	 700000,	/* 3 */
	 500000,	/* 4 */
	 300000,	/* 5 */
	1500000,	/* 6: BUCK-ONLY bypass (0 mA to battery, VBUS supplies VSYS) */
	      0,	/* 7: USB-C overheat disconnect + CHGINSEL=0 */
};

struct max77779_charger {
	struct device *dev;
	struct regmap *map;
	struct power_supply *psy;
	struct thermal_cooling_device *cdev;
	struct delayed_work poll;
	struct delayed_work guard_work;
	struct delayed_work usbc_work;
	/* Serialises all vote channels and hardware register updates */
	struct mutex lock;

	bool is_spmi;
	bool usbc_guard_enabled;
	bool usbc_boot_unverified;
	bool usbc_latched_fault;
	unsigned int usbc_read_fail_cnt;
	unsigned int usbc_cool_streak;
	bool tcpc_detached;
	u8 tcpc_saved_role_ctrl;
	bool tcpc_role_saved;

	/* Independent multi-voter channels (strictest-wins arbitration) */
	u8 kernel_usbc_overheat_vote;	/* 0 or 7 (highest precedence) */
	u8 kernel_jeita_vote;		/* 0 or 6 */
	u8 kernel_thermal_cdev_vote;	/* 0..7 */
	u8 userspace_psy_vote;		/* 0..6 */

	/* JEITA & SoC bypass guard state */
	int jeita_band;			/* -2 uninitialized, -1 inhibited, 0..5 */
	bool jeita_sensor_lost;
	u32 jeita_cv_mv;
	u32 jeita_cc_ua;
	bool soc_inhibit;
	int charge_start_threshold;
	int charge_end_threshold;

	/* Userspace power_supply requests */
	int userspace_behaviour;
	u32 userspace_icl_ua;
	u32 userspace_cc_ua;

	/* Effective hardware state */
	u8 effective_state;
	bool effective_inhibit;
	bool effective_chgin_isolated;
	u32 effective_icl_ua;
	u32 effective_cc_ua;
	u32 effective_cv_mv;
	unsigned int last;
};

static bool max77779_charger_readable(struct device *dev, unsigned int reg)
{
	return reg >= MAX77779_CHG_INT_OK && reg <= MAX77779_CHG_CNFG_12;
}

static bool max77779_charger_writeable(struct device *dev, unsigned int reg)
{
	switch (reg) {
	case MAX77779_CHG_CNFG_00:
	case MAX77779_CHG_CNFG_02:
	case MAX77779_CHG_CNFG_04:
	case MAX77779_CHG_CNFG_06:
	case MAX77779_CHG_CNFG_09:
	case MAX77779_CHG_CNFG_12:
		return true;
	default:
		return false;
	}
}

static const struct regmap_config max77779_charger_regmap = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = MAX77779_CHG_CNFG_12,
	.readable_reg = max77779_charger_readable,
	.writeable_reg = max77779_charger_writeable,
	.cache_type = REGCACHE_NONE,
};

static u32 max77779_ilim_to_ua(unsigned int regval)
{
	if (!regval)
		return 0;
	if (regval < 4)
		return 100000;
	return 125000 + (regval - 4) * 25000;
}

static unsigned int max77779_ua_to_ilim(u32 ua)
{
	unsigned int sel;

	if (ua < 100000)
		return 0;
	if (ua < 125000)
		return 3;
	sel = 4 + (ua - 125000) / 25000;
	return min_t(unsigned int, sel, 0x7f);
}

static u32 max77779_chgcc_to_ua(unsigned int regval)
{
	if (!regval)
		return 0;
	if (regval < 3)
		return 133000;
	if (regval >= 0x3c)
		return 4000000;
	return 133000 + (regval - 2) * 66670;
}

static unsigned int max77779_ua_to_chgcc(u32 ua)
{
	unsigned int sel;

	if (ua < 133000)
		return 0;
	if (ua < 200000)
		return 2;
	if (ua >= 4000000)
		return 0x3c;
	sel = 2 + (ua - 133000) / 66670;
	return min_t(unsigned int, sel, 0x3c);
}

static u32 max77779_cv_to_mv(unsigned int regval)
{
	return MAX77779_CV_MIN_MV + regval * MAX77779_CV_STEP_MV;
}

static unsigned int max77779_mv_to_cv(u32 mv)
{
	u32 clamped = clamp_t(u32, mv, MAX77779_CV_MIN_MV, MAX77779_CV_MAX_MV);

	return (clamped - MAX77779_CV_MIN_MV) / MAX77779_CV_STEP_MV;
}

static int max77779_chg_prot_write(struct max77779_charger *chg,
				   unsigned int reg, unsigned int mask,
				   unsigned int val)
{
	int ret, relock_ret;

	ret = regmap_update_bits(chg->map, MAX77779_CHG_CNFG_06,
				 MAX77779_CHGPROT,
				 FIELD_PREP(MAX77779_CHGPROT,
					    MAX77779_CHGPROT_UNLOCK));
	if (ret)
		return ret;

	ret = regmap_update_bits(chg->map, reg, mask, val);

	relock_ret = regmap_update_bits(chg->map, MAX77779_CHG_CNFG_06,
					MAX77779_CHGPROT,
					FIELD_PREP(MAX77779_CHGPROT,
						   MAX77779_CHGPROT_LOCK));
	return ret ? ret : relock_ret;
}

static int max77779_charger_set_tcpc_detach(struct max77779_charger *chg,
					    bool detach)
{
#if IS_ENABLED(CONFIG_SPMI)
	struct device_node *tcpc_np;
	struct spmi_device *tcpc;
	u8 role_ctrl, cmd;
	int ret = 0;

	if (!chg->is_spmi)
		return 0;

	tcpc_np = of_parse_phandle(chg->dev->of_node, "maxim,tcpc", 0);
	if (!tcpc_np)
		tcpc_np = of_parse_phandle(chg->dev->of_node, "max77779,tcpc", 0);
	if (!tcpc_np)
		return 0;

	tcpc = spmi_find_device_by_of_node(tcpc_np);
	of_node_put(tcpc_np);
	if (!tcpc)
		return -ENODEV;

	if (detach) {
		if (!chg->tcpc_role_saved) {
			u8 cur = 0;

			if (!spmi_ext_register_read(tcpc, TCPC_ROLE_CTRL,
						    &cur, 1) &&
			    (cur & (TCPC_ROLE_CTRL_CC2 | TCPC_ROLE_CTRL_CC1)) !=
			    MAX77779_TCPC_ROLE_OPEN) {
				chg->tcpc_saved_role_ctrl = cur;
				chg->tcpc_role_saved = true;
			}
		}

		/* Disable sink/source VBUS switches and open CC1/CC2 (remove Rd) */
		cmd = TCPC_CMD_DISABLE_SINK_VBUS;
		ret = spmi_ext_register_write(tcpc, TCPC_COMMAND, &cmd, 1);
		if (!ret) {
			cmd = TCPC_CMD_DISABLE_SRC_VBUS;
			ret = spmi_ext_register_write(tcpc, TCPC_COMMAND,
						      &cmd, 1);
		}
		if (!ret) {
			role_ctrl = MAX77779_TCPC_ROLE_OPEN;
			ret = spmi_ext_register_write(tcpc, TCPC_ROLE_CTRL,
						      &role_ctrl, 1);
		}
		if (!ret)
			chg->tcpc_detached = true;
	} else {
		bool need_reattach = chg->tcpc_detached;

		if (!need_reattach) {
			u8 cur = 0;

			if (!spmi_ext_register_read(tcpc, TCPC_ROLE_CTRL,
						    &cur, 1) &&
			    (cur & (TCPC_ROLE_CTRL_CC2 | TCPC_ROLE_CTRL_CC1)) ==
			    MAX77779_TCPC_ROLE_OPEN)
				need_reattach = true;
		}
		if (need_reattach) {
			role_ctrl = chg->tcpc_role_saved ?
				chg->tcpc_saved_role_ctrl :
				MAX77779_TCPC_ROLE_SINK_RD;
			ret = spmi_ext_register_write(tcpc, TCPC_ROLE_CTRL,
						      &role_ctrl, 1);
			if (!ret) {
				cmd = TCPC_CMD_LOOK4CONNECTION;
				ret = spmi_ext_register_write(tcpc,
							      TCPC_COMMAND,
							      &cmd, 1);
			}
			if (!ret)
				chg->tcpc_detached = false;
		}
	}

	spmi_device_put(tcpc);
	return ret;
#else
	return 0;
#endif
}

/*
 * Strictest-wins multi-voter hardware arbitration. Caller must hold chg->lock.
 * Effective cooling state is max(kernel_usbc_overheat_vote, kernel_jeita_vote,
 * kernel_thermal_cdev_vote, userspace_psy_vote). Userspace votes can only
 * tighten limits and can never clear an active kernel overheat or JEITA cutoff.
 */
static int max77779_charger_apply_locked(struct max77779_charger *chg)
{
	u8 eff_state;
	u32 eff_icl_ua, eff_cc_ua, eff_cv_mv;
	bool eff_inhibit, eff_isolate;
	unsigned int mode;
	int ret = 0, first_err = 0;

	eff_state = chg->kernel_usbc_overheat_vote;
	eff_state = max(eff_state, chg->kernel_jeita_vote);
	eff_state = max(eff_state, chg->kernel_thermal_cdev_vote);
	eff_state = max(eff_state, chg->userspace_psy_vote);
	if (eff_state > MAX77779_CDEV_MAX_STATE)
		eff_state = MAX77779_CDEV_MAX_STATE;

	eff_isolate = eff_state >= MAX77779_CDEV_STATE_USBC_DISCONNECT;
	eff_inhibit = eff_isolate ||
		      eff_state >= MAX77779_CDEV_STATE_INHIBIT ||
		      chg->soc_inhibit ||
		      chg->userspace_behaviour ==
		      POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE;

	if (eff_isolate) {
		eff_icl_ua = 0;
		eff_cc_ua = 0;
		eff_cv_mv = chg->jeita_cv_mv;
	} else {
		eff_icl_ua = min(max77779_cdev_icl_ua[eff_state],
				 chg->userspace_icl_ua);
		eff_icl_ua = min_t(u32, eff_icl_ua, MAX77779_SAFE_ICL_MAX_UA);
		if (chg->jeita_sensor_lost)
			eff_icl_ua = min_t(u32, eff_icl_ua,
					   MAX77779_SAFE_ICL_NO_GAUGE_UA);

		eff_cc_ua = min(chg->userspace_cc_ua, chg->jeita_cc_ua);
		eff_cc_ua = min_t(u32, eff_cc_ua, MAX77779_SAFE_CC_MAX_UA);
		if (eff_inhibit)
			eff_cc_ua = 0;

		eff_cv_mv = clamp_t(u32, chg->jeita_cv_mv,
				    MAX77779_CV_MIN_MV,
				    MAX77779_SAFE_CV_DEFAULT_MV);
	}

	mode = eff_inhibit ? MAX77779_MODE_BUCK : MAX77779_MODE_CHG_BUCK;

	if (eff_isolate) {
		/*
		 * Fail-closed sequence for state 7:
		 * 1) Drop battery charge FET (MODE = 0x4 BUCK_ONLY)
		 * 2) Zero CHGIN_ILIM and isolate CHGIN input FET (CHGINSEL = 0)
		 * 3) Open upstream Type-C TCPC CC pins to drop source VBUS to vSafe0V
		 */
		ret = regmap_update_bits(chg->map, MAX77779_CHG_CNFG_00,
					 MAX77779_MODE, mode);
		if (ret && !first_err)
			first_err = ret;

		ret = regmap_update_bits(chg->map, MAX77779_CHG_CNFG_09,
					 MAX77779_CHGIN_ILIM, 0);
		if (ret && !first_err)
			first_err = ret;

		ret = max77779_chg_prot_write(chg, MAX77779_CHG_CNFG_12,
					      MAX77779_CHGINSEL, 0);
		if (ret && !first_err)
			first_err = ret;

		ret = max77779_charger_set_tcpc_detach(chg, true);
		if (ret && !first_err)
			first_err = ret;
	} else {
		/*
		 * Apply voltage/current limits before re-enabling CHGINSEL or
		 * re-attaching Type-C CC so the hardware never briefly charges
		 * above the arbitrated JEITA or thermal ceiling.
		 */
		ret = max77779_chg_prot_write(chg, MAX77779_CHG_CNFG_04,
					      MAX77779_CHG_CV_PRM,
					      FIELD_PREP(MAX77779_CHG_CV_PRM,
							 max77779_mv_to_cv(eff_cv_mv)));
		if (ret && !first_err)
			first_err = ret;

		ret = regmap_update_bits(chg->map, MAX77779_CHG_CNFG_02,
					 MAX77779_CHGCC,
					 FIELD_PREP(MAX77779_CHGCC,
						    max77779_ua_to_chgcc(eff_cc_ua)));
		if (ret && !first_err)
			first_err = ret;

		ret = regmap_update_bits(chg->map, MAX77779_CHG_CNFG_09,
					 MAX77779_CHGIN_ILIM,
					 FIELD_PREP(MAX77779_CHGIN_ILIM,
						    max77779_ua_to_ilim(eff_icl_ua)));
		if (ret && !first_err)
			first_err = ret;

		ret = regmap_update_bits(chg->map, MAX77779_CHG_CNFG_00,
					 MAX77779_MODE, mode);
		if (ret && !first_err)
			first_err = ret;

		if (chg->effective_chgin_isolated) {
			int chgin_ret, tcpc_ret;

			chgin_ret = max77779_chg_prot_write(chg,
							    MAX77779_CHG_CNFG_12,
							    MAX77779_CHGINSEL,
							    MAX77779_CHGINSEL);
			if (chgin_ret && !first_err)
				first_err = chgin_ret;

			tcpc_ret = max77779_charger_set_tcpc_detach(chg, false);
			if (tcpc_ret && !first_err)
				first_err = tcpc_ret;

			if (!chgin_ret && !tcpc_ret)
				chg->effective_chgin_isolated = false;
		}
	}

	chg->effective_state = eff_state;
	chg->effective_inhibit = eff_inhibit;
	if (eff_isolate)
		chg->effective_chgin_isolated = true;
	chg->effective_icl_ua = eff_icl_ua;
	chg->effective_cc_ua = eff_cc_ua;
	chg->effective_cv_mv = eff_cv_mv;

	return first_err;
}

static int max77779_jeita_classify(int decic)
{
	int i;

	if (decic < max77779_jeita_bands[0].min_decic ||
	    decic >= max77779_jeita_bands[MAX77779_JEITA_NBANDS - 1].max_decic)
		return -1;

	for (i = 0; i < MAX77779_JEITA_NBANDS; i++)
		if (decic < max77779_jeita_bands[i].max_decic)
			return i;

	return -1;
}

static u8 max77779_jeita_rank(int band)
{
	if (band < 0)
		return 255;
	return max77779_jeita_bands[band].restrict_rank;
}

/*
 * Move immediately into a more restrictive band; require 2.0 C hysteresis
 * clear of the current (more restrictive) band on both sides before relaxing.
 */
static int max77779_jeita_next_band(int cur, int decic)
{
	int band = max77779_jeita_classify(decic);
	u8 cur_rank = max77779_jeita_rank(cur);
	u8 lo_rank, hi_rank;

	if (cur < -1 || band == cur || max77779_jeita_rank(band) > cur_rank)
		return band;

	lo_rank = max77779_jeita_rank(max77779_jeita_classify(decic - MAX77779_JEITA_HYST_DECIC));
	hi_rank = max77779_jeita_rank(max77779_jeita_classify(decic + MAX77779_JEITA_HYST_DECIC));
	if (lo_rank < cur_rank && hi_rank < cur_rank)
		return band;

	return cur;
}

static int max77779_read_battery_telemetry(int *temp_decic, int *vcell_uv,
					   int *soc_pct)
{
	union power_supply_propval val;
	struct power_supply *psy;
	int ret;

	psy = power_supply_get_by_name(guard_psy);
	if (!psy)
		return -ENODEV;

	ret = power_supply_get_property(psy, POWER_SUPPLY_PROP_TEMP, &val);
	if (ret)
		goto out;
	*temp_decic = val.intval;

	ret = power_supply_get_property(psy, POWER_SUPPLY_PROP_VOLTAGE_NOW,
					&val);
	if (ret)
		goto out;
	*vcell_uv = val.intval;

	if (soc_pct) {
		if (power_supply_get_property(psy, POWER_SUPPLY_PROP_CAPACITY,
					      &val))
			*soc_pct = -1;
		else
			*soc_pct = val.intval;
	}

out:
	power_supply_put(psy);
	return ret;
}

static void max77779_charger_guard_work(struct work_struct *work)
{
	struct max77779_charger *chg =
		container_of(to_delayed_work(work), struct max77779_charger,
			     guard_work);
	int temp_decic = 0, vcell_uv = 0, soc_pct = -1;
	unsigned int next_ms = MAX77779_GUARD_PERIOD_MS;
	bool read_ok, changed = false;
	int band;

	if (!temp_guard && !continuous_usb_limit) {
		scoped_guard(mutex, &chg->lock) {
			if (chg->kernel_jeita_vote || chg->jeita_sensor_lost ||
			    chg->soc_inhibit) {
				chg->kernel_jeita_vote = 0;
				chg->jeita_sensor_lost = false;
				chg->jeita_band = -2;
				chg->jeita_cv_mv = MAX77779_SAFE_CV_DEFAULT_MV;
				chg->jeita_cc_ua = MAX77779_SAFE_CC_MAX_UA;
				chg->soc_inhibit = false;
				max77779_charger_apply_locked(chg);
				changed = true;
			}
		}
		if (changed)
			power_supply_changed(chg->psy);
		goto reschedule;
	}

	read_ok = !max77779_read_battery_telemetry(&temp_decic, &vcell_uv,
						   &soc_pct);
	if (!read_ok)
		next_ms = MAX77779_GUARD_RETRY_MS;

	scoped_guard(mutex, &chg->lock) {
		u8 prev_vote = chg->kernel_jeita_vote;
		bool prev_soc_inh = chg->soc_inhibit;
		bool prev_lost = chg->jeita_sensor_lost;
		u32 prev_cv = chg->jeita_cv_mv;
		u32 prev_cc = chg->jeita_cc_ua;

		if (temp_guard) {
			if (!read_ok) {
				if (!chg->jeita_sensor_lost)
					dev_warn(chg->dev,
						 "battery telemetry unavailable from %s: fail-closed charge inhibit and 500 mA ICL ceiling\n",
						 guard_psy);
				chg->jeita_sensor_lost = true;
				chg->jeita_band = -1;
				chg->kernel_jeita_vote = MAX77779_CDEV_STATE_INHIBIT;
				chg->jeita_cv_mv = 4200;
				chg->jeita_cc_ua = 0;
			} else {
				chg->jeita_sensor_lost = false;
				band = max77779_jeita_next_band(chg->jeita_band,
								temp_decic);
				chg->jeita_band = band;
				if (band < 0) {
					chg->kernel_jeita_vote =
						MAX77779_CDEV_STATE_INHIBIT;
					chg->jeita_cv_mv = 4200;
					chg->jeita_cc_ua = 0;
				} else {
					const struct max77779_jeita_band *b =
						&max77779_jeita_bands[band];
					bool vcell_over_cv =
						(b->cv_mv < MAX77779_SAFE_CV_DEFAULT_MV) &&
						(vcell_uv >= (int)b->cv_mv * 1000);

					chg->jeita_cv_mv = b->cv_mv;
					chg->jeita_cc_ua = b->cc_ua;
					chg->kernel_jeita_vote = vcell_over_cv ?
						MAX77779_CDEV_STATE_INHIBIT : 0;
				}
			}
		} else {
			chg->jeita_sensor_lost = false;
			chg->kernel_jeita_vote = 0;
			chg->jeita_band = -2;
			chg->jeita_cv_mv = MAX77779_SAFE_CV_DEFAULT_MV;
			chg->jeita_cc_ua = MAX77779_SAFE_CC_MAX_UA;
		}

		if (continuous_usb_limit) {
			if (!read_ok || soc_pct < 0)
				chg->soc_inhibit = true;
			else if (soc_pct >= chg->charge_end_threshold)
				chg->soc_inhibit = true;
			else if (soc_pct <= chg->charge_start_threshold)
				chg->soc_inhibit = false;
		} else {
			chg->soc_inhibit = false;
		}

		if (prev_vote != chg->kernel_jeita_vote ||
		    prev_soc_inh != chg->soc_inhibit ||
		    prev_lost != chg->jeita_sensor_lost ||
		    prev_cv != chg->jeita_cv_mv ||
		    prev_cc != chg->jeita_cc_ua) {
			max77779_charger_apply_locked(chg);
			changed = true;
		}
	}

	if (changed)
		power_supply_changed(chg->psy);

reschedule:
	queue_delayed_work(system_freezable_wq, &chg->guard_work,
			   msecs_to_jiffies(next_ms));
}

static int max77779_read_tz_temp_by_names(const char *const *names,
					  size_t n_names, int *temp_mc)
{
	size_t i;

	for (i = 0; i < n_names; i++) {
		struct thermal_zone_device *tzd;
		int temp = 0, ret;

		tzd = thermal_zone_get_zone_by_name(names[i]);
		if (IS_ERR(tzd))
			continue;

		ret = thermal_zone_get_temp(tzd, &temp);
		if (ret)
			return ret;
		if (temp <= MAX77779_TEMP_VALID_MIN_MC ||
		    temp >= MAX77779_TEMP_VALID_MAX_MC)
			return -ENODATA;

		*temp_mc = temp;
		return 0;
	}

	return -ENODEV;
}

static void max77779_charger_usbc_work(struct work_struct *work)
{
	static const char *const usb_tz_names[] = {
		"usb-pwr-thermal", "usb_pwr_therm",
	};
	static const char *const chg_tz_names[] = {
		"chg-thermal", "charging_therm",
	};
	struct max77779_charger *chg =
		container_of(to_delayed_work(work), struct max77779_charger,
			     usbc_work);
	int usb_mc = 0, chg_mc = 0;
	bool usb_ok, chg_ok, changed = false;
	unsigned int next_ms = MAX77779_USBC_PERIOD_MS;

	if (!chg->usbc_guard_enabled)
		return;

	usb_ok = !max77779_read_tz_temp_by_names(usb_tz_names,
						 ARRAY_SIZE(usb_tz_names),
						 &usb_mc);
	chg_ok = !max77779_read_tz_temp_by_names(chg_tz_names,
						 ARRAY_SIZE(chg_tz_names),
						 &chg_mc);

	scoped_guard(mutex, &chg->lock) {
		u8 prev_vote = chg->kernel_usbc_overheat_vote;

		if (!usb_ok) {
			chg->usbc_cool_streak = 0;
			if (chg->usbc_read_fail_cnt < MAX77779_USBC_FAIL_LIMIT)
				chg->usbc_read_fail_cnt++;

			if (chg->usbc_boot_unverified ||
			    chg->usbc_read_fail_cnt >= MAX77779_USBC_FAIL_LIMIT) {
				if (chg->kernel_usbc_overheat_vote !=
				    MAX77779_CDEV_STATE_USBC_DISCONNECT)
					dev_crit(chg->dev,
						 "usb_pwr_therm read failures (%u): latching state 7 USB-C disconnect\n",
						 chg->usbc_read_fail_cnt);
				chg->usbc_latched_fault = true;
				chg->kernel_usbc_overheat_vote =
					MAX77779_CDEV_STATE_USBC_DISCONNECT;
			}
		} else {
			bool overheat;

			chg->usbc_read_fail_cnt = 0;
			overheat = usb_mc >= MAX77779_USBC_CUTOFF_MC ||
				   usb_mc >= MAX77779_USBC_ABS_CUTOFF_MC ||
				   (chg_ok &&
				    usb_mc >= MAX77779_USBC_CUTOFF_MC &&
				    (usb_mc - chg_mc) >= MAX77779_USBC_DELTA_MC);

			if (overheat) {
				chg->usbc_cool_streak = 0;
				chg->usbc_boot_unverified = false;
				chg->usbc_latched_fault = true;
				if (chg->kernel_usbc_overheat_vote !=
				    MAX77779_CDEV_STATE_USBC_DISCONNECT)
					dev_crit(chg->dev,
						 "USB-C connector overheat (%d mC): latching state 7 CC detach + CHGINSEL=0\n",
						 usb_mc);
				chg->kernel_usbc_overheat_vote =
					MAX77779_CDEV_STATE_USBC_DISCONNECT;
			} else if (chg->usbc_boot_unverified) {
				if (usb_mc < MAX77779_USBC_RELEASE_MC) {
					chg->usbc_boot_unverified = false;
					chg->usbc_latched_fault = false;
					chg->kernel_usbc_overheat_vote = 0;
					dev_info(chg->dev,
						 "usb_pwr_therm verified cool (%d mC): releasing boot state 7 lock\n",
						 usb_mc);
				}
			} else if (chg->kernel_usbc_overheat_vote ==
				   MAX77779_CDEV_STATE_USBC_DISCONNECT) {
				if (usb_mc <= MAX77779_USBC_RELEASE_MC) {
					chg->usbc_cool_streak++;
					if (chg->usbc_cool_streak >=
					    MAX77779_USBC_RELEASE_SAMPLES) {
						chg->usbc_latched_fault = false;
						chg->kernel_usbc_overheat_vote = 0;
						chg->usbc_cool_streak = 0;
						dev_info(chg->dev,
							 "usb_pwr_therm cooled (%d mC): releasing state 7 USB-C disconnect\n",
							 usb_mc);
					}
				} else {
					chg->usbc_cool_streak = 0;
				}
			}
		}

		if (prev_vote != chg->kernel_usbc_overheat_vote ||
		    (chg->kernel_usbc_overheat_vote ==
		     MAX77779_CDEV_STATE_USBC_DISCONNECT &&
		     !chg->tcpc_detached)) {
			max77779_charger_apply_locked(chg);
			changed = true;
		}

		if (chg->usbc_boot_unverified ||
		    chg->kernel_usbc_overheat_vote ==
		    MAX77779_CDEV_STATE_USBC_DISCONNECT)
			next_ms = MAX77779_USBC_FAST_MS;
	}

	if (changed)
		power_supply_changed(chg->psy);

	queue_delayed_work(system_freezable_wq, &chg->usbc_work,
			   msecs_to_jiffies(next_ms));
}

static int max77779_charger_status(struct max77779_charger *chg, int *status)
{
	unsigned int ok, dtls;
	bool inhibit, isolated;
	int ret;

	ret = regmap_read(chg->map, MAX77779_CHG_INT_OK, &ok);
	if (ret)
		return ret;
	ret = regmap_read(chg->map, MAX77779_CHG_DETAILS_01, &dtls);
	if (ret)
		return ret;

	scoped_guard(mutex, &chg->lock) {
		inhibit = chg->effective_inhibit;
		isolated = chg->effective_chgin_isolated;
	}

	if (isolated || !(ok & MAX77779_INPUT_OK))
		*status = POWER_SUPPLY_STATUS_DISCHARGING;
	else if (inhibit)
		*status = POWER_SUPPLY_STATUS_NOT_CHARGING;
	else
		switch (FIELD_GET(MAX77779_CHG_DTLS, dtls)) {
		case MAX77779_DTLS_DEAD_BATTERY:
		case MAX77779_DTLS_FAST_CC:
		case MAX77779_DTLS_FAST_CV:
		case MAX77779_DTLS_TOP_OFF:
			*status = POWER_SUPPLY_STATUS_CHARGING;
			break;
		case MAX77779_DTLS_DONE:
			*status = POWER_SUPPLY_STATUS_FULL;
			break;
		default:
			*status = POWER_SUPPLY_STATUS_NOT_CHARGING;
		}

	return 0;
}

static int max77779_charger_charge_type(struct max77779_charger *chg, int *type)
{
	unsigned int ok, dtls;
	bool inhibit, isolated;
	int ret;

	ret = regmap_read(chg->map, MAX77779_CHG_INT_OK, &ok);
	if (ret)
		return ret;
	ret = regmap_read(chg->map, MAX77779_CHG_DETAILS_01, &dtls);
	if (ret)
		return ret;

	scoped_guard(mutex, &chg->lock) {
		inhibit = chg->effective_inhibit;
		isolated = chg->effective_chgin_isolated;
	}

	if (isolated || !(ok & MAX77779_INPUT_OK) || inhibit) {
		*type = POWER_SUPPLY_CHARGE_TYPE_NONE;
		return 0;
	}

	switch (FIELD_GET(MAX77779_CHG_DTLS, dtls)) {
	case MAX77779_DTLS_DEAD_BATTERY:
		*type = POWER_SUPPLY_CHARGE_TYPE_TRICKLE;
		break;
	case MAX77779_DTLS_FAST_CC:
		*type = POWER_SUPPLY_CHARGE_TYPE_FAST;
		break;
	case MAX77779_DTLS_FAST_CV:
	case MAX77779_DTLS_TOP_OFF:
		*type = POWER_SUPPLY_CHARGE_TYPE_STANDARD;
		break;
	default:
		*type = POWER_SUPPLY_CHARGE_TYPE_NONE;
	}

	return 0;
}

static int max77779_charger_get_property(struct power_supply *psy,
					 enum power_supply_property psp,
					 union power_supply_propval *val)
{
	struct max77779_charger *chg = power_supply_get_drvdata(psy);
	unsigned int v;
	int ret;

	switch (psp) {
	case POWER_SUPPLY_PROP_ONLINE:
		scoped_guard(mutex, &chg->lock) {
			if (chg->effective_chgin_isolated) {
				val->intval = 0;
				return 0;
			}
		}
		ret = regmap_read(chg->map, MAX77779_CHG_INT_OK, &v);
		if (ret)
			return ret;
		val->intval = !!(v & MAX77779_INPUT_OK);
		return 0;
	case POWER_SUPPLY_PROP_STATUS:
		return max77779_charger_status(chg, &val->intval);
	case POWER_SUPPLY_PROP_CHARGE_TYPE:
		return max77779_charger_charge_type(chg, &val->intval);
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
		ret = regmap_read(chg->map, MAX77779_CHG_CNFG_09, &v);
		if (ret)
			return ret;
		val->intval = max77779_ilim_to_ua(FIELD_GET(MAX77779_CHGIN_ILIM,
							    v));
		return 0;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT:
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT_MAX:
		ret = regmap_read(chg->map, MAX77779_CHG_CNFG_02, &v);
		if (ret)
			return ret;
		val->intval = max77779_chgcc_to_ua(FIELD_GET(MAX77779_CHGCC,
							     v));
		return 0;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE_MAX:
		ret = regmap_read(chg->map, MAX77779_CHG_CNFG_04, &v);
		if (ret)
			return ret;
		val->intval = max77779_cv_to_mv(FIELD_GET(MAX77779_CHG_CV_PRM,
							  v)) * 1000;
		return 0;
	case POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR:
		scoped_guard(mutex, &chg->lock)
			val->intval = chg->effective_inhibit ?
				POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE :
				POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO;
		return 0;
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD:
		scoped_guard(mutex, &chg->lock)
			val->intval = chg->charge_start_threshold;
		return 0;
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD:
		scoped_guard(mutex, &chg->lock)
			val->intval = chg->charge_end_threshold;
		return 0;
	default:
		return -EINVAL;
	}
}

static u8 max77779_icl_to_vote_state(u32 icl_ua, bool inhibit)
{
	u8 state;

	if (inhibit)
		return MAX77779_CDEV_STATE_INHIBIT;
	for (state = 5; state > 0; state--)
		if (icl_ua <= max77779_cdev_icl_ua[state])
			return state;
	return MAX77779_CDEV_STATE_UNRESTRICTED;
}

static int max77779_charger_set_property(struct power_supply *psy,
					 enum power_supply_property psp,
					 const union power_supply_propval *val)
{
	struct max77779_charger *chg = power_supply_get_drvdata(psy);
	int ret;

	switch (psp) {
	case POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR:
		if (val->intval != POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO &&
		    val->intval != POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE)
			return -EINVAL;

		scoped_guard(mutex, &chg->lock) {
			bool inhibit = val->intval ==
				POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE;

			chg->userspace_behaviour = val->intval;
			chg->userspace_psy_vote =
				max77779_icl_to_vote_state(chg->userspace_icl_ua,
							   inhibit);
			ret = max77779_charger_apply_locked(chg);
		}
		if (ret)
			return ret;
		break;

	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
		if (val->intval < 0)
			return -EINVAL;

		scoped_guard(mutex, &chg->lock) {
			bool inhibit = chg->userspace_behaviour ==
				POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE;

			chg->userspace_icl_ua = min_t(u32, val->intval,
						      MAX77779_SAFE_ICL_MAX_UA);
			chg->userspace_psy_vote =
				max77779_icl_to_vote_state(chg->userspace_icl_ua,
							   inhibit);
			ret = max77779_charger_apply_locked(chg);
		}
		if (ret)
			return ret;
		break;

	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT_MAX:
		if (val->intval < 0)
			return -EINVAL;

		scoped_guard(mutex, &chg->lock) {
			chg->userspace_cc_ua = min_t(u32, val->intval,
						     MAX77779_SAFE_CC_MAX_UA);
			ret = max77779_charger_apply_locked(chg);
		}
		if (ret)
			return ret;
		break;

	case POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD:
		if (val->intval < 0 || val->intval > 99)
			return -EINVAL;

		scoped_guard(mutex, &chg->lock) {
			if (val->intval >= chg->charge_end_threshold)
				return -EINVAL;
			chg->charge_start_threshold = val->intval;
		}
		mod_delayed_work(system_wq, &chg->guard_work, 0);
		break;

	case POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD:
		if (val->intval < 1 || val->intval > 100)
			return -EINVAL;

		scoped_guard(mutex, &chg->lock) {
			if (val->intval <= chg->charge_start_threshold)
				return -EINVAL;
			chg->charge_end_threshold = val->intval;
		}
		mod_delayed_work(system_wq, &chg->guard_work, 0);
		break;

	default:
		return -EINVAL;
	}

	power_supply_changed(chg->psy);
	return 0;
}

static int max77779_charger_property_is_writeable(struct power_supply *psy,
						  enum power_supply_property psp)
{
	switch (psp) {
	case POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR:
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT_MAX:
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD:
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD:
		return 1;
	default:
		return 0;
	}
}

static const enum power_supply_property max77779_charger_props[] = {
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_CHARGE_TYPE,
	POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT_MAX,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE_MAX,
	POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR,
	POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD,
	POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD,
};

static const struct power_supply_desc max77779_charger_desc = {
	.name = "max77779-charger",
	.type = POWER_SUPPLY_TYPE_USB,
	.properties = max77779_charger_props,
	.num_properties = ARRAY_SIZE(max77779_charger_props),
	.get_property = max77779_charger_get_property,
	.set_property = max77779_charger_set_property,
	.property_is_writeable = max77779_charger_property_is_writeable,
	.charge_behaviours = BIT(POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO) |
			     BIT(POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE),
};

static int max77779_cdev_get_max_state(struct thermal_cooling_device *cdev,
				       unsigned long *state)
{
	*state = MAX77779_CDEV_MAX_STATE;
	return 0;
}

static int max77779_cdev_get_cur_state(struct thermal_cooling_device *cdev,
				       unsigned long *state)
{
	struct max77779_charger *chg = cdev->devdata;

	guard(mutex)(&chg->lock);
	*state = chg->effective_state;
	return 0;
}

static int max77779_cdev_set_cur_state(struct thermal_cooling_device *cdev,
				       unsigned long state)
{
	struct max77779_charger *chg = cdev->devdata;
	int ret;

	if (state > MAX77779_CDEV_MAX_STATE)
		return -EINVAL;

	scoped_guard(mutex, &chg->lock) {
		chg->kernel_thermal_cdev_vote = state;
		ret = max77779_charger_apply_locked(chg);
	}
	if (ret)
		return ret;

	power_supply_changed(chg->psy);
	return 0;
}

static const struct thermal_cooling_device_ops max77779_charger_cdev_ops = {
	.get_max_state = max77779_cdev_get_max_state,
	.get_cur_state = max77779_cdev_get_cur_state,
	.set_cur_state = max77779_cdev_set_cur_state,
};

/* Notify the gauge and userspace when input presence or charge details change. */
static void max77779_charger_poll(struct work_struct *work)
{
	struct max77779_charger *chg =
		container_of(to_delayed_work(work), struct max77779_charger, poll);
	unsigned int ok = 0, dtls = 0, now;

	if (!regmap_read(chg->map, MAX77779_CHG_INT_OK, &ok) &&
	    !regmap_read(chg->map, MAX77779_CHG_DETAILS_01, &dtls)) {
		now = (ok & MAX77779_INPUT_OK) << 8 |
		      FIELD_GET(MAX77779_CHG_DTLS, dtls);
		if (now != chg->last) {
			chg->last = now;
			power_supply_changed(chg->psy);
		}
	}

	queue_delayed_work(system_freezable_wq, &chg->poll,
			   msecs_to_jiffies(MAX77779_POLL_MS));
}

static void max77779_charger_cancel_works(void *data)
{
	struct max77779_charger *chg = data;

	cancel_delayed_work_sync(&chg->poll);
	cancel_delayed_work_sync(&chg->guard_work);
	cancel_delayed_work_sync(&chg->usbc_work);
}

static void max77779_charger_shutdown_common(struct max77779_charger *chg)
{
	if (!chg)
		return;

	cancel_delayed_work_sync(&chg->poll);
	cancel_delayed_work_sync(&chg->guard_work);
	cancel_delayed_work_sync(&chg->usbc_work);

	/*
	 * Once Linux halts, kernel JEITA, 80% SoC bypass, and USB-C overheat
	 * monitoring stop running. Unconditionally latch state 7 (Type-C TCPC
	 * CC open + CHGINSEL=0 + CHGIN_ILIM=0 + MODE=0x4 BUCK_ONLY) across
	 * shutdown/poweroff so unattended docked hardware cannot charge
	 * unguarded offline.
	 */
	scoped_guard(mutex, &chg->lock) {
		chg->kernel_usbc_overheat_vote =
			MAX77779_CDEV_STATE_USBC_DISCONNECT;
		max77779_charger_apply_locked(chg);
	}
}

static int max77779_charger_probe_common(struct device *dev, struct regmap *map,
					 bool is_spmi)
{
	struct power_supply_config cfg = {};
	struct max77779_charger *chg;
	unsigned int mode, cnfg12;
	int ret;

	chg = devm_kzalloc(dev, sizeof(*chg), GFP_KERNEL);
	if (!chg)
		return -ENOMEM;

	chg->dev = dev;
	chg->map = map;
	chg->is_spmi = is_spmi;
	chg->last = ~0U;
	chg->jeita_band = -2;
	chg->jeita_cv_mv = MAX77779_SAFE_CV_DEFAULT_MV;
	chg->jeita_cc_ua = MAX77779_SAFE_CC_MAX_UA;
	chg->charge_start_threshold = MAX77779_SOC_START_DEFAULT;
	chg->charge_end_threshold = MAX77779_SOC_END_DEFAULT;
	chg->userspace_behaviour = POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO;
	chg->userspace_icl_ua = MAX77779_SAFE_ICL_MAX_UA;
	chg->userspace_cc_ua = MAX77779_SAFE_CC_MAX_UA;
	dev_set_drvdata(dev, chg);

	INIT_DELAYED_WORK(&chg->poll, max77779_charger_poll);
	INIT_DELAYED_WORK(&chg->guard_work, max77779_charger_guard_work);
	INIT_DELAYED_WORK(&chg->usbc_work, max77779_charger_usbc_work);

	ret = devm_mutex_init(dev, &chg->lock);
	if (ret)
		return ret;

	ret = regmap_read(chg->map, MAX77779_CHG_CNFG_00, &mode);
	if (ret)
		return dev_err_probe(dev, ret, "failed to read the mode\n");

	mode = FIELD_GET(MAX77779_MODE, mode);
	if (mode != MAX77779_MODE_CHG_BUCK && mode != MAX77779_MODE_BUCK)
		dev_warn(dev, "found in mode %#x, not charging and buck\n", mode);

	/*
	 * Reconcile hardware input-switch state at probe so a warm reboot after
	 * shutdown() (which latches MODE=BUCK and CHGINSEL=0) does not leave
	 * CHGINSEL cleared or look like a persistent userspace inhibit once
	 * thermal and battery guards pass.
	 */
	ret = regmap_read(chg->map, MAX77779_CHG_CNFG_12, &cnfg12);
	if (ret)
		return dev_err_probe(dev, ret, "failed to read CHG_CNFG_12\n");
	if (!(cnfg12 & MAX77779_CHGINSEL))
		chg->effective_chgin_isolated = true;

	/*
	 * Fail-closed initialization on SPMI platforms with USB-C thermistor
	 * monitoring: hold state 7 (CC open + CHGINSEL=0) until the first valid
	 * usb_pwr_therm < 48 C sample is confirmed, and inhibit charging until
	 * the first valid battery telemetry sample passes JEITA and SoC checks.
	 */
	if (is_spmi) {
		chg->usbc_guard_enabled = true;
		chg->usbc_boot_unverified = true;
		chg->kernel_usbc_overheat_vote =
			MAX77779_CDEV_STATE_USBC_DISCONNECT;
	}
	if (temp_guard) {
		chg->jeita_sensor_lost = true;
		chg->kernel_jeita_vote = MAX77779_CDEV_STATE_INHIBIT;
	}
	if (continuous_usb_limit)
		chg->soc_inhibit = true;

	scoped_guard(mutex, &chg->lock)
		max77779_charger_apply_locked(chg);

	cfg.drv_data = chg;
	cfg.fwnode = dev_fwnode(dev);
	chg->psy = devm_power_supply_register(dev, &max77779_charger_desc, &cfg);
	if (IS_ERR(chg->psy))
		return dev_err_probe(dev, PTR_ERR(chg->psy),
				     "failed to register the power supply\n");

	if (IS_ENABLED(CONFIG_THERMAL_OF)) {
		chg->cdev = devm_thermal_of_cooling_device_register(dev, 0,
								    "max77779-charger",
								    chg,
								    &max77779_charger_cdev_ops);
		if (IS_ERR(chg->cdev)) {
			dev_warn(dev, "failed to register cooling device: %ld\n",
				 PTR_ERR(chg->cdev));
			chg->cdev = NULL;
		}
	}

	ret = devm_add_action_or_reset(dev, max77779_charger_cancel_works, chg);
	if (ret)
		return ret;

	queue_delayed_work(system_freezable_wq, &chg->poll, 0);
	queue_delayed_work(system_freezable_wq, &chg->guard_work, 0);
	if (chg->usbc_guard_enabled)
		queue_delayed_work(system_freezable_wq, &chg->usbc_work, 0);

	return 0;
}

#if IS_ENABLED(CONFIG_I2C)
static int max77779_charger_i2c_probe(struct i2c_client *client)
{
	struct regmap *map;

	map = devm_regmap_init_i2c(client, &max77779_charger_regmap);
	if (IS_ERR(map))
		return PTR_ERR(map);

	return max77779_charger_probe_common(&client->dev, map, false);
}

static void max77779_charger_i2c_shutdown(struct i2c_client *client)
{
	max77779_charger_shutdown_common(dev_get_drvdata(&client->dev));
}

static const struct of_device_id max77779_charger_i2c_of_match[] = {
	{ .compatible = "maxim,max77779-charger" },
	{ }
};
MODULE_DEVICE_TABLE(of, max77779_charger_i2c_of_match);

static const struct i2c_device_id max77779_charger_id[] = {
	{ "max77779-charger" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, max77779_charger_id);

static struct i2c_driver max77779_charger_i2c_driver = {
	.driver = {
		.name = "max77779-charger",
		.of_match_table = max77779_charger_i2c_of_match,
	},
	.probe = max77779_charger_i2c_probe,
	.shutdown = max77779_charger_i2c_shutdown,
	.id_table = max77779_charger_id,
};
#endif

#if IS_ENABLED(CONFIG_SPMI)
static int max77779_charger_spmi_reg_read(void *context, unsigned int reg,
					  unsigned int *val)
{
	struct spmi_device *sdev = context;
	u8 raw = 0;
	int ret;

	ret = spmi_ext_register_read(sdev, reg, &raw, sizeof(raw));
	if (ret)
		return ret;

	*val = raw;
	return 0;
}

static int max77779_charger_spmi_reg_write(void *context, unsigned int reg,
					   unsigned int val)
{
	struct spmi_device *sdev = context;
	u8 raw = val;

	return spmi_ext_register_write(sdev, reg, &raw, sizeof(raw));
}

static const struct regmap_bus max77779_charger_spmi_regmap_bus = {
	.reg_read = max77779_charger_spmi_reg_read,
	.reg_write = max77779_charger_spmi_reg_write,
};

static int max77779_charger_spmi_probe(struct spmi_device *sdev)
{
	struct regmap *map;

	map = devm_regmap_init(&sdev->dev, &max77779_charger_spmi_regmap_bus,
			       sdev, &max77779_charger_regmap);
	if (IS_ERR(map))
		return PTR_ERR(map);

	return max77779_charger_probe_common(&sdev->dev, map, true);
}

static void max77779_charger_spmi_shutdown(struct spmi_device *sdev)
{
	max77779_charger_shutdown_common(dev_get_drvdata(&sdev->dev));
}

static const struct of_device_id max77779_charger_spmi_of_match[] = {
	{ .compatible = "maxim,max77779-charger-spmi" },
	{ .compatible = "maxim,max77779chrg-spmi" },
	{ }
};
MODULE_DEVICE_TABLE(of, max77779_charger_spmi_of_match);

static struct spmi_driver max77779_charger_spmi_driver = {
	.driver = {
		.name = "max77779-charger-spmi",
		.of_match_table = max77779_charger_spmi_of_match,
	},
	.probe = max77779_charger_spmi_probe,
	.shutdown = max77779_charger_spmi_shutdown,
};
#endif

static int __init max77779_charger_init(void)
{
	int ret = 0;

#if IS_ENABLED(CONFIG_I2C)
	ret = i2c_add_driver(&max77779_charger_i2c_driver);
	if (ret)
		return ret;
#endif
#if IS_ENABLED(CONFIG_SPMI)
	ret = spmi_driver_register(&max77779_charger_spmi_driver);
	if (ret) {
#if IS_ENABLED(CONFIG_I2C)
		i2c_del_driver(&max77779_charger_i2c_driver);
#endif
		return ret;
	}
#endif
	return 0;
}
module_init(max77779_charger_init);

static void __exit max77779_charger_exit(void)
{
#if IS_ENABLED(CONFIG_SPMI)
	spmi_driver_unregister(&max77779_charger_spmi_driver);
#endif
#if IS_ENABLED(CONFIG_I2C)
	i2c_del_driver(&max77779_charger_i2c_driver);
#endif
}
module_exit(max77779_charger_exit);

MODULE_DESCRIPTION("Maxim MAX77779 battery charger with JEITA and thermal safety");
MODULE_LICENSE("GPL");
