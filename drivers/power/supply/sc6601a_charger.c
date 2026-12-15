// SPDX-License-Identifier: GPL-2.0-only
/*
 * Southchip SC6601A Buck Charger + SC8585 OVPGATE manager for Xiaomi Pad 7S Pro
 *
 * - Keeps SC8585 (I2C20 @ 0x6e) front-end OVPGATE closed whenever USB-C VAC is
 *   present so hot-plugging any cable/charger always routes power to SC6601A.
 * - Accepts negotiated USB-PD contracts (5V/9V/12V) from tcpci-sc660x / TCPM.
 * - Falls back to BC1.2 FORCE_INDET + QC2.0 9V negotiation for non-PD chargers.
 */

#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/power/sc6601a_charger.h>
#include <linux/power_supply.h>
#include <linux/workqueue.h>

/* SC6601A Bank 0 (I2C6 @ 0x61) */
#define SC6601A_REG_DEVICE_ID		0x00
#define SC6601A_REG_VAC_VBUS_OVP	0x04
#define SC6601A_REG_HK_CTRL		0x07
#define SC6601A_REG_HK_INT_STAT		0x09
#define SC6601A_REG_HK_ADC_CTRL		0x0F
#define SC6601A_REG_IBUS_ADC		0x11
#define SC6601A_REG_VBUS_ADC		0x13
#define SC6601A_REG_VAC_ADC		0x15
#define SC6601A_REG_VBAT_ADC		0x19
#define SC6601A_REG_IBAT_ADC		0x1B
#define SC6601A_REG_VSYS_ADC		0x1D
#define SC6601A_REG_TDIE_ADC		0x23

#define SC6601A_REG_VSYS_MIN		0x30
#define SC6601A_REG_VBAT		0x31
#define SC6601A_REG_ICHG_CC		0x32
#define SC6601A_REG_VINDPM		0x33
#define SC6601A_REG_IINDPM		0x34
#define SC6601A_REG_ICO_CTRL		0x35
#define SC6601A_REG_CHG_CTRL		0x3C
#define SC6601A_REG_CHG_STAT1		0x42

#define SC6601A_REG_DPDM_EN		0x90
#define SC6601A_REG_DPDM_QC_CTRL	0x92
#define SC6601A_REG_DPDM_INT_FLAG	0x94

/* SC8585 Charge Pump / Front-end OVPGATE (I2C20 @ 0x6e) */
#define SC8585_REG_USB_OVP		0x03
#define SC8585_REG_CTRL_0B		0x0B
#define SC8585_REG_STAT_0F		0x0F
#define SC8585_USB_OVP_14V		0x83
#define SC8585_MANUAL_GATE_MASK		0x38
#define SC8585_OVPGATE_ON_VAL		0x28 /* ACDRV_MANUAL_EN | OVPGATE_EN */

#define SC6601A_VBAT_OFFSET_MV		3840
#define SC6601A_VBAT_STEP_MV		8
#define SC6601A_VBAT_MIN_MV		3840
#define SC6601A_VBAT_MAX_MV		4528

#define SC6601A_ICHG_STEP_MA		50
#define SC6601A_ICHG_MAX_MA		3600

#define SC6601A_IINDPM_OFFSET_MA	100
#define SC6601A_IINDPM_STEP_MA		50
#define SC6601A_IINDPM_MIN_MA		100
#define SC6601A_IINDPM_MAX_MA		3250

#define SC6601A_POLL_MS			2000

enum sc6601a_vbus_type {
	SC6601A_VBUS_NONE = 0,
	SC6601A_VBUS_SDP = 1,
	SC6601A_VBUS_CDP = 2,
	SC6601A_VBUS_DCP = 3,
	SC6601A_VBUS_HVDCP = 4,
	SC6601A_VBUS_UNKNOWN = 5,
	SC6601A_VBUS_NONSTD = 6,
};

struct sc6601a_chg {
	struct i2c_client *client;
	struct device *dev;
	struct power_supply *psy;
	struct mutex lock;
	struct delayed_work poll_work;

	bool online;
	bool user_iindpm_override;
	bool pd_active;
	int pd_mv;
	int pd_ma;
	int non_pd_polls;
	bool bc12_triggered;
	bool qc2_9v_active;

	int iindpm_ma;
	int ichg_ma;
	int vbat_mv;
	int vbus_type;
};

static DEFINE_MUTEX(g_sc_lock);
static struct sc6601a_chg *g_sc;
static struct i2c_client *g_sc8585;

static int sc8585_ensure_ovpgate(bool enable)
{
	int cur, ret = 0;

	mutex_lock(&g_sc_lock);
	if (!g_sc8585) {
		mutex_unlock(&g_sc_lock);
		return -ENODEV;
	}

	if (enable) {
		/* Keep USB OVP at 14 V for 9V/12V PD/QC adapters */
		i2c_smbus_write_byte_data(g_sc8585, SC8585_REG_USB_OVP,
					  SC8585_USB_OVP_14V);
		cur = i2c_smbus_read_byte_data(g_sc8585, SC8585_REG_CTRL_0B);
		if (cur >= 0) {
			u8 next = (cur & ~SC8585_MANUAL_GATE_MASK) | SC8585_OVPGATE_ON_VAL;

			if (next != cur)
				ret = i2c_smbus_write_byte_data(g_sc8585,
								SC8585_REG_CTRL_0B, next);
		}
	}
	mutex_unlock(&g_sc_lock);
	return ret;
}

static int sc6601a_read_u8(struct sc6601a_chg *sc, u8 reg, u8 *val)
{
	int ret = i2c_smbus_read_byte_data(sc->client, reg);

	if (ret < 0)
		return ret;
	*val = ret & 0xff;
	return 0;
}

static int sc6601a_write_u8(struct sc6601a_chg *sc, u8 reg, u8 val)
{
	return i2c_smbus_write_byte_data(sc->client, reg, val);
}

static int sc6601a_update_bits(struct sc6601a_chg *sc, u8 reg, u8 mask, u8 val)
{
	u8 cur;
	int ret;

	ret = sc6601a_read_u8(sc, reg, &cur);
	if (ret)
		return ret;
	cur = (cur & ~mask) | (val & mask);
	return sc6601a_write_u8(sc, reg, cur);
}

static int sc6601a_read_adc_raw(struct sc6601a_chg *sc, u8 reg, u16 *out)
{
	u8 buf[2];
	int ret;

	sc6601a_update_bits(sc, SC6601A_REG_HK_ADC_CTRL, BIT(5), BIT(5));
	ret = i2c_smbus_read_i2c_block_data(sc->client, reg, 2, buf);
	sc6601a_update_bits(sc, SC6601A_REG_HK_ADC_CTRL, BIT(5), 0);
	if (ret < 0)
		return ret;

	*out = ((u16)buf[0] << 8) | buf[1];
	return 0;
}

static int sc6601a_set_iindpm(struct sc6601a_chg *sc, int ma)
{
	u8 code;
	int ret;

	ma = clamp(ma, SC6601A_IINDPM_MIN_MA, SC6601A_IINDPM_MAX_MA);
	code = (ma - SC6601A_IINDPM_OFFSET_MA) / SC6601A_IINDPM_STEP_MA;
	ret = sc6601a_update_bits(sc, SC6601A_REG_IINDPM, BIT(7) | GENMASK(5, 0), code);
	if (!ret)
		sc->iindpm_ma = SC6601A_IINDPM_OFFSET_MA + code * SC6601A_IINDPM_STEP_MA;
	return ret;
}

static int sc6601a_set_ichg(struct sc6601a_chg *sc, int ma)
{
	u8 code;
	int ret;

	ma = clamp(ma, 0, SC6601A_ICHG_MAX_MA);
	code = ma / SC6601A_ICHG_STEP_MA;
	ret = sc6601a_update_bits(sc, SC6601A_REG_ICHG_CC, GENMASK(6, 0), code);
	if (!ret)
		sc->ichg_ma = code * SC6601A_ICHG_STEP_MA;
	return ret;
}

static int sc6601a_set_vbat(struct sc6601a_chg *sc, int mv)
{
	u8 code;
	int ret;

	mv = clamp(mv, SC6601A_VBAT_MIN_MV, SC6601A_VBAT_MAX_MV);
	code = (mv - SC6601A_VBAT_OFFSET_MV) / SC6601A_VBAT_STEP_MV;
	ret = sc6601a_write_u8(sc, SC6601A_REG_VBAT, BIT(7) | (code & 0x7f));
	if (!ret)
		sc->vbat_mv = SC6601A_VBAT_OFFSET_MV + code * SC6601A_VBAT_STEP_MV;
	return ret;
}

static int sc6601a_set_vindpm_mv(struct sc6601a_chg *sc, int target_vbus_mv)
{
	u8 idx;

	if (target_vbus_mv >= 11000)
		idx = 14; /* 10500 mV */
	else if (target_vbus_mv >= 7500)
		idx = 10; /* 8200 mV */
	else
		idx = 5;  /* 4500 mV */

	return sc6601a_update_bits(sc, SC6601A_REG_VINDPM, BIT(4) | GENMASK(3, 0), idx);
}

static int sc6601a_hw_init_locked(struct sc6601a_chg *sc)
{
	int ret = 0;

	/* Disable WDT, keep ACDRV enabled */
	ret |= sc6601a_update_bits(sc, SC6601A_REG_HK_CTRL,
				   BIT(7) | BIT(5) | BIT(4) | BIT(3) | GENMASK(2, 0),
				   BIT(7) | BIT(5) | BIT(4) | BIT(3));
	/* 14 V VAC & VBUS OVP */
	ret |= sc6601a_update_bits(sc, SC6601A_REG_VAC_VBUS_OVP,
				   GENMASK(7, 4) | GENMASK(2, 0),
				   (4 << 4) | 3);
	/* Enable housekeeping ADC */
	ret |= sc6601a_update_bits(sc, SC6601A_REG_HK_ADC_CTRL, BIT(7), BIT(7));
	/* VSYS_MIN = 3500 mV */
	ret |= sc6601a_update_bits(sc, SC6601A_REG_VSYS_MIN, GENMASK(2, 0), 5);
	/* Disable ICO auto-throttling */
	ret |= sc6601a_update_bits(sc, SC6601A_REG_ICO_CTRL, BIT(6), 0);
	/* VINDPM = 4500 mV, VBAT = 4496 mV, ICHG = 3600 mA */
	ret |= sc6601a_set_vindpm_mv(sc, 5000);
	ret |= sc6601a_set_vbat(sc, 4496);
	ret |= sc6601a_set_ichg(sc, 3600);
	/* Ensure HIZ=0, DIS_BUCKCHG_PATH=0, CHG_EN=1 */
	ret |= sc6601a_update_bits(sc, SC6601A_REG_CHG_CTRL,
				   BIT(7) | BIT(5) | BIT(0), BIT(0));
	return ret;
}

void sc6601a_notify_pd_contract(int vbus_mv, int max_ma)
{
	struct sc6601a_chg *sc;

	mutex_lock(&g_sc_lock);
	sc = g_sc;
	mutex_unlock(&g_sc_lock);
	if (!sc)
		return;

	mutex_lock(&sc->lock);
	if (vbus_mv >= 4500 && max_ma >= 500) {
		int icl = clamp(max_ma, 500, 3000);

		sc->pd_active = true;
		sc->pd_mv = vbus_mv;
		sc->pd_ma = max_ma;
		sc->qc2_9v_active = false;
		/* Ensure front-end OVPGATE is closed before drawing PD power */
		sc8585_ensure_ovpgate(true);
		sc6601a_update_bits(sc, SC6601A_REG_DPDM_EN, BIT(0), 0);
		sc6601a_set_vindpm_mv(sc, vbus_mv);
		if (!sc->user_iindpm_override)
			sc6601a_set_iindpm(sc, icl);
		sc6601a_set_ichg(sc, 3600);
		sc6601a_update_bits(sc, SC6601A_REG_CHG_CTRL,
				    BIT(7) | BIT(5) | BIT(0), BIT(0));
		dev_info(sc->dev,
			 "USB-PD contract applied: %dmV / %dmA (icl=%dmA ichg=%dmA)\n",
			 vbus_mv, max_ma, sc->iindpm_ma, sc->ichg_ma);
	} else {
		sc->pd_active = false;
		sc->pd_mv = 0;
		sc->pd_ma = 0;
		sc6601a_set_vindpm_mv(sc, 5000);
	}
	if (sc->psy)
		power_supply_changed(sc->psy);
	mutex_unlock(&sc->lock);
}
EXPORT_SYMBOL_GPL(sc6601a_notify_pd_contract);

static void sc6601a_update_source_locked(struct sc6601a_chg *sc, bool force_log)
{
	u8 hk_stat = 0, dpdm_stat = 0;
	u16 vac_raw = 0, vbus_raw = 0, ibus_raw = 0, vbat_raw = 0, ibat_raw = 0;
	int vac_mv = 0, vbus_mv = 0, ibus_ma = 0, vbat_mv = 0, ibat_ma = 0;
	bool online, changed = false;
	int vbus_type, target_icl;

	if (sc6601a_read_u8(sc, SC6601A_REG_HK_INT_STAT, &hk_stat))
		return;
	if (!sc6601a_read_adc_raw(sc, SC6601A_REG_VAC_ADC, &vac_raw))
		vac_mv = vac_raw * 5;
	if (!sc6601a_read_adc_raw(sc, SC6601A_REG_VBUS_ADC, &vbus_raw))
		vbus_mv = (vbus_raw * 3750) / 1000;

	online = (vac_mv >= 4000) || (vbus_mv >= 4000);

	if (!online) {
		if (sc->online) {
			changed = true;
			sc->online = false;
			sc->vbus_type = SC6601A_VBUS_NONE;
			sc->pd_active = false;
			sc->pd_mv = 0;
			sc->pd_ma = 0;
			sc->non_pd_polls = 0;
			sc->bc12_triggered = false;
			sc->qc2_9v_active = false;
			sc->user_iindpm_override = false;
			sc6601a_update_bits(sc, SC6601A_REG_DPDM_EN, BIT(0), 0);
			sc6601a_set_vindpm_mv(sc, 5000);
			dev_info(sc->dev, "USB-C VAC/VBUS unplugged\n");
		}
		if (changed && sc->psy)
			power_supply_changed(sc->psy);
		return;
	}

	/*
	 * Critical on O81A: SC8585 OVPGATE opens on unplug and stays open on
	 * hot-plug until manually re-enabled via I2C20 0x6e REG_0B |= 0x28.
	 */
	if (vac_mv >= 4000 && vbus_mv < 4100) {
		if (sc8585_ensure_ovpgate(true) == 0) {
			msleep(150);
			if (!sc6601a_read_adc_raw(sc, SC6601A_REG_VBUS_ADC, &vbus_raw))
				vbus_mv = (vbus_raw * 3750) / 1000;
			changed = true;
		}
	}

	/* Keep WDT disabled and buck charger enabled */
	sc6601a_update_bits(sc, SC6601A_REG_HK_CTRL, GENMASK(2, 0), 0);
	sc6601a_update_bits(sc, SC6601A_REG_CHG_CTRL, BIT(7) | BIT(5) | BIT(0), BIT(0));

	if (!sc->online) {
		changed = true;
		sc->online = true;
		sc->non_pd_polls = 0;
		sc->bc12_triggered = false;
		sc->qc2_9v_active = false;
	}

	/* If USB-PD contract is active from TCPM, let PD manage VINDPM/ICL */
	if (sc->pd_active) {
		sc6601a_set_vindpm_mv(sc, max(sc->pd_mv, vbus_mv));
		if (changed || force_log) {
			if (!sc6601a_read_adc_raw(sc, SC6601A_REG_IBUS_ADC, &ibus_raw))
				ibus_ma = (ibus_raw * 2500) / 1000;
			if (!sc6601a_read_adc_raw(sc, SC6601A_REG_VBAT_ADC, &vbat_raw))
				vbat_mv = (vbat_raw * 1250) / 1000;
			if (!sc6601a_read_adc_raw(sc, SC6601A_REG_IBAT_ADC, &ibat_raw))
				ibat_ma = (ibat_raw * 1220) / 1000;
			dev_info(sc->dev,
				 "PD(%dmV/%dmA): VAC=%dmV VBUS=%dmV IBUS=%dmA VBAT=%dmV IBAT=%dmA icl=%dmA\n",
				 sc->pd_mv, sc->pd_ma, vac_mv, vbus_mv, ibus_ma,
				 vbat_mv, ibat_ma, sc->iindpm_ma);
			if (sc->psy)
				power_supply_changed(sc->psy);
		}
		return;
	}

	/* Non-PD path: read BC1.2 result; trigger FORCE_INDET once if idle after 2s */
	sc->non_pd_polls++;
	sc6601a_read_u8(sc, SC6601A_REG_DPDM_INT_FLAG, &dpdm_stat);
	vbus_type = (dpdm_stat >> 5) & 0x7;

	if (vbus_type == SC6601A_VBUS_NONE && !sc->bc12_triggered && sc->non_pd_polls >= 2) {
		sc->bc12_triggered = true;
		sc6601a_update_bits(sc, SC6601A_REG_DPDM_EN, BIT(7), BIT(7));
		msleep(600);
		sc6601a_read_u8(sc, SC6601A_REG_DPDM_INT_FLAG, &dpdm_stat);
		vbus_type = (dpdm_stat >> 5) & 0x7;
		changed = true;
	}

	if (vbus_type != sc->vbus_type) {
		sc->vbus_type = vbus_type;
		changed = true;
	}

	if (vbus_type == SC6601A_VBUS_DCP || vbus_type == SC6601A_VBUS_HVDCP ||
	    vbus_type == SC6601A_VBUS_CDP || vbus_type == SC6601A_VBUS_NONSTD)
		target_icl = 2000;
	else
		target_icl = 1500;

	if (!sc->user_iindpm_override && sc->iindpm_ma != target_icl) {
		sc6601a_set_iindpm(sc, target_icl);
		changed = true;
	}

	/* Dedicated wall charger (DCP/HVDCP only): attempt QC2.0 9V */
	if ((vbus_type == SC6601A_VBUS_DCP || vbus_type == SC6601A_VBUS_HVDCP) &&
	    !sc->qc2_9v_active && vbus_mv < 7500) {
		sc6601a_update_bits(sc, SC6601A_REG_DPDM_EN, BIT(0), BIT(0));
		sc6601a_update_bits(sc, SC6601A_REG_DPDM_QC_CTRL, GENMASK(1, 0), 0); /* 9V */
		sc->qc2_9v_active = true;
		msleep(250);
		if (!sc6601a_read_adc_raw(sc, SC6601A_REG_VBUS_ADC, &vbus_raw))
			vbus_mv = (vbus_raw * 3750) / 1000;
		changed = true;
	}

	sc6601a_set_vindpm_mv(sc, vbus_mv);

	if (changed || force_log) {
		if (!sc6601a_read_adc_raw(sc, SC6601A_REG_IBUS_ADC, &ibus_raw))
			ibus_ma = (ibus_raw * 2500) / 1000;
		if (!sc6601a_read_adc_raw(sc, SC6601A_REG_VBAT_ADC, &vbat_raw))
			vbat_mv = (vbat_raw * 1250) / 1000;
		if (!sc6601a_read_adc_raw(sc, SC6601A_REG_IBAT_ADC, &ibat_raw))
			ibat_ma = (ibat_raw * 1220) / 1000;
		dev_info(sc->dev,
			 "VAC=%dmV VBUS=%dmV IBUS=%dmA VBAT=%dmV IBAT=%dmA icl=%dmA ichg=%dmA bc12=%d\n",
			 vac_mv, vbus_mv, ibus_ma, vbat_mv, ibat_ma,
			 sc->iindpm_ma, sc->ichg_ma, vbus_type);
		if (sc->psy)
			power_supply_changed(sc->psy);
	}
}

static void sc6601a_poll_work(struct work_struct *work)
{
	struct sc6601a_chg *sc = container_of(work, struct sc6601a_chg, poll_work.work);

	mutex_lock(&sc->lock);
	sc6601a_update_source_locked(sc, false);
	mutex_unlock(&sc->lock);

	schedule_delayed_work(&sc->poll_work, msecs_to_jiffies(SC6601A_POLL_MS));
}

static enum power_supply_property sc6601a_props[] = {
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_CHARGE_TYPE,
	POWER_SUPPLY_PROP_USB_TYPE,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE,
	POWER_SUPPLY_PROP_TEMP,
};

static int sc6601a_get_property(struct power_supply *psy,
				enum power_supply_property psp,
				union power_supply_propval *val)
{
	struct sc6601a_chg *sc = power_supply_get_drvdata(psy);
	u16 raw = 0;
	u8 st = 0;
	int ret = 0;

	mutex_lock(&sc->lock);
	switch (psp) {
	case POWER_SUPPLY_PROP_ONLINE:
		val->intval = sc->online ? 1 : 0;
		break;
	case POWER_SUPPLY_PROP_STATUS:
		if (!sc->online) {
			val->intval = POWER_SUPPLY_STATUS_DISCHARGING;
			break;
		}
		ret = sc6601a_read_u8(sc, SC6601A_REG_CHG_STAT1, &st);
		if (ret)
			break;
		switch ((st >> 5) & 0x7) {
		case 1:
		case 2:
		case 3:
		case 4:
			val->intval = POWER_SUPPLY_STATUS_CHARGING;
			break;
		case 5:
			val->intval = POWER_SUPPLY_STATUS_FULL;
			break;
		default:
			val->intval = POWER_SUPPLY_STATUS_NOT_CHARGING;
			break;
		}
		break;
	case POWER_SUPPLY_PROP_CHARGE_TYPE:
		ret = sc6601a_read_u8(sc, SC6601A_REG_CHG_STAT1, &st);
		if (ret)
			break;
		switch ((st >> 5) & 0x7) {
		case 1:
		case 2:
			val->intval = POWER_SUPPLY_CHARGE_TYPE_TRICKLE;
			break;
		case 3:
			val->intval = POWER_SUPPLY_CHARGE_TYPE_FAST;
			break;
		case 4:
			val->intval = POWER_SUPPLY_CHARGE_TYPE_STANDARD;
			break;
		default:
			val->intval = POWER_SUPPLY_CHARGE_TYPE_NONE;
			break;
		}
		break;
	case POWER_SUPPLY_PROP_USB_TYPE:
		if (sc->pd_active) {
			val->intval = POWER_SUPPLY_USB_TYPE_PD;
			break;
		}
		switch (sc->vbus_type) {
		case SC6601A_VBUS_SDP:
			val->intval = POWER_SUPPLY_USB_TYPE_SDP;
			break;
		case SC6601A_VBUS_CDP:
			val->intval = POWER_SUPPLY_USB_TYPE_CDP;
			break;
		case SC6601A_VBUS_DCP:
		case SC6601A_VBUS_HVDCP:
			val->intval = POWER_SUPPLY_USB_TYPE_DCP;
			break;
		default:
			val->intval = sc->online ? POWER_SUPPLY_USB_TYPE_C :
						   POWER_SUPPLY_USB_TYPE_UNKNOWN;
			break;
		}
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		ret = sc6601a_read_adc_raw(sc, SC6601A_REG_VBUS_ADC, &raw);
		if (!ret)
			val->intval = (int)raw * 3750;
		break;
	case POWER_SUPPLY_PROP_CURRENT_NOW:
		ret = sc6601a_read_adc_raw(sc, SC6601A_REG_IBUS_ADC, &raw);
		if (!ret)
			val->intval = (int)raw * 2500;
		break;
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
		val->intval = sc->iindpm_ma * 1000;
		break;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT:
		val->intval = sc->ichg_ma * 1000;
		break;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE:
		val->intval = sc->vbat_mv * 1000;
		break;
	case POWER_SUPPLY_PROP_TEMP:
		ret = sc6601a_read_adc_raw(sc, SC6601A_REG_TDIE_ADC, &raw);
		if (!ret)
			val->intval = ((440 - (int)raw) * 10) / 2;
		break;
	default:
		ret = -EINVAL;
		break;
	}
	mutex_unlock(&sc->lock);
	return ret;
}

static int sc6601a_set_property(struct power_supply *psy,
				enum power_supply_property psp,
				const union power_supply_propval *val)
{
	struct sc6601a_chg *sc = power_supply_get_drvdata(psy);
	int ret = 0;

	mutex_lock(&sc->lock);
	switch (psp) {
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
		sc->user_iindpm_override = true;
		ret = sc6601a_set_iindpm(sc, val->intval / 1000);
		break;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT:
		ret = sc6601a_set_ichg(sc, val->intval / 1000);
		break;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE:
		ret = sc6601a_set_vbat(sc, val->intval / 1000);
		break;
	default:
		ret = -EINVAL;
		break;
	}
	mutex_unlock(&sc->lock);
	return ret;
}

static int sc6601a_prop_is_writeable(struct power_supply *psy,
				     enum power_supply_property psp)
{
	return psp == POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT ||
	       psp == POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT ||
	       psp == POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE;
}

static const struct power_supply_desc sc6601a_psy_desc = {
	.name = "sc6601a-usb",
	.type = POWER_SUPPLY_TYPE_USB,
	.usb_types = BIT(POWER_SUPPLY_USB_TYPE_UNKNOWN) |
		     BIT(POWER_SUPPLY_USB_TYPE_SDP) |
		     BIT(POWER_SUPPLY_USB_TYPE_DCP) |
		     BIT(POWER_SUPPLY_USB_TYPE_CDP) |
		     BIT(POWER_SUPPLY_USB_TYPE_C) |
		     BIT(POWER_SUPPLY_USB_TYPE_PD),
	.properties = sc6601a_props,
	.num_properties = ARRAY_SIZE(sc6601a_props),
	.get_property = sc6601a_get_property,
	.set_property = sc6601a_set_property,
	.property_is_writeable = sc6601a_prop_is_writeable,
};

static int sc6601a_probe(struct i2c_client *client)
{
	struct power_supply_config psy_cfg = {};
	struct sc6601a_chg *sc;
	u8 dev_id = 0;
	int ret;

	sc = devm_kzalloc(&client->dev, sizeof(*sc), GFP_KERNEL);
	if (!sc)
		return -ENOMEM;

	sc->client = client;
	sc->dev = &client->dev;
	mutex_init(&sc->lock);
	INIT_DELAYED_WORK(&sc->poll_work, sc6601a_poll_work);
	i2c_set_clientdata(client, sc);

	ret = sc6601a_read_u8(sc, SC6601A_REG_DEVICE_ID, &dev_id);
	if (ret)
		return dev_err_probe(&client->dev, ret, "failed to read SC6601A device ID\n");

	dev_info(&client->dev, "SC6601A buck charger detected (id=0x%02x)\n", dev_id);

	mutex_lock(&sc->lock);
	ret = sc6601a_hw_init_locked(sc);
	mutex_unlock(&sc->lock);
	if (ret)
		dev_warn(&client->dev, "SC6601A hw init had I2C warnings (%d)\n", ret);

	psy_cfg.drv_data = sc;
	psy_cfg.fwnode = dev_fwnode(&client->dev);
	sc->psy = devm_power_supply_register(&client->dev, &sc6601a_psy_desc, &psy_cfg);
	if (IS_ERR(sc->psy))
		return dev_err_probe(&client->dev, PTR_ERR(sc->psy),
				     "failed to register power_supply\n");

	mutex_lock(&g_sc_lock);
	g_sc = sc;
	mutex_unlock(&g_sc_lock);

	mutex_lock(&sc->lock);
	sc6601a_update_source_locked(sc, true);
	mutex_unlock(&sc->lock);

	schedule_delayed_work(&sc->poll_work, msecs_to_jiffies(SC6601A_POLL_MS));
	return 0;
}

static void sc6601a_remove(struct i2c_client *client)
{
	struct sc6601a_chg *sc = i2c_get_clientdata(client);

	cancel_delayed_work_sync(&sc->poll_work);
	mutex_lock(&g_sc_lock);
	if (g_sc == sc)
		g_sc = NULL;
	mutex_unlock(&g_sc_lock);
}

static const struct of_device_id sc6601a_of_match[] = {
	{ .compatible = "xm_subpmic_sc6601a,subpmic_core" },
	{ .compatible = "southchip,sc6601a" },
	{ }
};
MODULE_DEVICE_TABLE(of, sc6601a_of_match);

static const struct i2c_device_id sc6601a_id[] = {
	{ "sc6601a", 0 },
	{ }
};
MODULE_DEVICE_TABLE(i2c, sc6601a_id);

static struct i2c_driver sc6601a_driver = {
	.driver = {
		.name = "sc6601a-charger",
		.of_match_table = sc6601a_of_match,
	},
	.probe = sc6601a_probe,
	.remove = sc6601a_remove,
	.id_table = sc6601a_id,
};

/* Companion SC8585 OVPGATE front-end MOSFET controller (I2C20 @ 0x6e) */
static int sc8585_ovp_probe(struct i2c_client *client)
{
	int id = i2c_smbus_read_byte_data(client, 0x00);

	if (id < 0)
		return dev_err_probe(&client->dev, id, "failed to read SC8585\n");

	mutex_lock(&g_sc_lock);
	g_sc8585 = client;
	mutex_unlock(&g_sc_lock);

	sc8585_ensure_ovpgate(true);
	dev_info(&client->dev, "SC8585 front-end OVPGATE ready (reg00=0x%02x, 14V OVP)\n", id);
	return 0;
}

static void sc8585_ovp_remove(struct i2c_client *client)
{
	mutex_lock(&g_sc_lock);
	if (g_sc8585 == client)
		g_sc8585 = NULL;
	mutex_unlock(&g_sc_lock);
}

static const struct of_device_id sc8585_ovp_of_match[] = {
	{ .compatible = "sc8585_master" },
	{ }
};
MODULE_DEVICE_TABLE(of, sc8585_ovp_of_match);

static const struct i2c_device_id sc8585_ovp_id[] = {
	{ "sc8585_master", 0 },
	{ }
};
MODULE_DEVICE_TABLE(i2c, sc8585_ovp_id);

static struct i2c_driver sc8585_ovp_driver = {
	.driver = {
		.name = "sc8585-ovpgate",
		.of_match_table = sc8585_ovp_of_match,
	},
	.probe = sc8585_ovp_probe,
	.remove = sc8585_ovp_remove,
	.id_table = sc8585_ovp_id,
};

static int __init sc6601a_charger_init(void)
{
	int ret;

	ret = i2c_add_driver(&sc8585_ovp_driver);
	if (ret)
		return ret;
	ret = i2c_add_driver(&sc6601a_driver);
	if (ret)
		i2c_del_driver(&sc8585_ovp_driver);
	return ret;
}
module_init(sc6601a_charger_init);

static void __exit sc6601a_charger_exit(void)
{
	i2c_del_driver(&sc6601a_driver);
	i2c_del_driver(&sc8585_ovp_driver);
}
module_exit(sc6601a_charger_exit);

MODULE_DESCRIPTION("Southchip SC6601A Buck Charger + SC8585 OVPGATE driver");
MODULE_LICENSE("GPL");
