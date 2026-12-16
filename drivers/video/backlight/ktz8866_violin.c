// SPDX-License-Identifier: GPL-2.0-only
/*
 * Dual Kinetic KTZ8866A LCD backlight driver for Xiaomi Pad 7S Pro (violin/O81A)
 *
 * The 12.5" LCD backlight is driven by two synchronized KTZ8866A I2C chips:
 *   - i2c@EC103000 (I2C3)  addr 0x11
 *   - i2c@EC10B000 (I2C11) addr 0x11
 *
 * Exposes a single unified /sys/class/backlight/ktz8866-backlight device,
 * preserves UEFI initial brightness and LCD VSP/VSN bias rails on boot,
 * and mirrors every brightness / DPMS blank update to both controllers.
 */

#include <linux/backlight.h>
#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/list.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/regmap.h>

#define KTZ8866_REG_ID			0x01
#define KTZ8866_REG_BC1			0x02
#define KTZ8866_REG_BC2			0x03
#define KTZ8866_REG_BB_LSB		0x04
#define KTZ8866_REG_BB_MSB		0x05
#define KTZ8866_REG_BL_ENABLE		0x08
#define KTZ8866_REG_FULL_CURRENT	0x15

#define KTZ8866_BL_EN_ON		0x7f
#define KTZ8866_BL_EN_OFF		0x3f
#define KTZ8866_BL_EN_BIT		BIT(6)
#define KTZ8866_MAX_BRIGHTNESS		2047

struct ktz8866_chip {
	struct i2c_client *client;
	struct regmap *regmap;
	struct list_head node;
	bool bl_on;
};

static DEFINE_MUTEX(ktz_global_lock);
static LIST_HEAD(ktz_chip_list);
static struct backlight_device *ktz_bl_dev;
static int ktz_current_brightness = -1;

static const struct regmap_config ktz8866_regmap_cfg = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = 0x15,
};

static int ktz8866_apply_chip(struct ktz8866_chip *chip, int level)
{
	int ret;
	u8 lsb, msb;

	if (level <= 0) {
		ret = regmap_write(chip->regmap, KTZ8866_REG_BB_LSB, 0);
		if (ret)
			return ret;
		ret = regmap_write(chip->regmap, KTZ8866_REG_BB_MSB, 0);
		if (ret)
			return ret;
		ret = regmap_write(chip->regmap, KTZ8866_REG_BL_ENABLE,
				   KTZ8866_BL_EN_OFF);
		if (ret)
			return ret;
		chip->bl_on = false;
		return 0;
	}

	if (level > KTZ8866_MAX_BRIGHTNESS)
		level = KTZ8866_MAX_BRIGHTNESS;

	lsb = level & 0x7;
	msb = (level >> 3) & 0xff;

	if (!chip->bl_on) {
		ret = regmap_write(chip->regmap, KTZ8866_REG_BL_ENABLE,
				   KTZ8866_BL_EN_ON);
		if (ret)
			return ret;
		chip->bl_on = true;
	}

	/* KTZ8866 latches BB_LSB when BB_MSB is written */
	ret = regmap_write(chip->regmap, KTZ8866_REG_BB_LSB, lsb);
	if (ret)
		return ret;
	return regmap_write(chip->regmap, KTZ8866_REG_BB_MSB, msb);
}

static int ktz8866_bl_update_status(struct backlight_device *bd)
{
	struct ktz8866_chip *chip;
	int level = backlight_get_brightness(bd);
	int ret = 0, err;

	mutex_lock(&ktz_global_lock);
	ktz_current_brightness = level;
	list_for_each_entry(chip, &ktz_chip_list, node) {
		err = ktz8866_apply_chip(chip, level);
		if (err) {
			dev_err(&chip->client->dev,
				"ktz8866a update level=%d failed: %d\n",
				level, err);
			ret = err;
		}
	}
	mutex_unlock(&ktz_global_lock);

	return ret;
}

static int ktz8866_bl_get_brightness(struct backlight_device *bd)
{
	struct ktz8866_chip *chip;
	unsigned int lsb = 0, msb = 0, en = 0;
	int val = bd->props.brightness;

	mutex_lock(&ktz_global_lock);
	chip = list_first_entry_or_null(&ktz_chip_list, struct ktz8866_chip, node);
	if (chip &&
	    !regmap_read(chip->regmap, KTZ8866_REG_BL_ENABLE, &en) &&
	    !regmap_read(chip->regmap, KTZ8866_REG_BB_LSB, &lsb) &&
	    !regmap_read(chip->regmap, KTZ8866_REG_BB_MSB, &msb)) {
		val = (en & KTZ8866_BL_EN_BIT) ? (((msb & 0xff) << 3) | (lsb & 0x7)) : 0;
	}
	mutex_unlock(&ktz_global_lock);

	return val;
}

static const struct backlight_ops ktz8866_bl_ops = {
	.options = BL_CORE_SUSPENDRESUME,
	.update_status = ktz8866_bl_update_status,
	.get_brightness = ktz8866_bl_get_brightness,
};

static int ktz8866_violin_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct ktz8866_chip *chip;
	unsigned int id = 0, bc1 = 0, lsb = 0, msb = 0, en = 0, curr = 0;
	int init_bl, ret;

	chip = devm_kzalloc(dev, sizeof(*chip), GFP_KERNEL);
	if (!chip)
		return -ENOMEM;

	chip->client = client;
	chip->regmap = devm_regmap_init_i2c(client, &ktz8866_regmap_cfg);
	if (IS_ERR(chip->regmap))
		return PTR_ERR(chip->regmap);

	ret = regmap_read(chip->regmap, KTZ8866_REG_ID, &id);
	if (ret) {
		dev_err(dev, "ktz8866a I2C read ID failed: %d\n", ret);
		return ret;
	}

	regmap_read(chip->regmap, KTZ8866_REG_BC1, &bc1);
	regmap_read(chip->regmap, KTZ8866_REG_BB_LSB, &lsb);
	regmap_read(chip->regmap, KTZ8866_REG_BB_MSB, &msb);
	regmap_read(chip->regmap, KTZ8866_REG_BL_ENABLE, &en);
	regmap_read(chip->regmap, KTZ8866_REG_FULL_CURRENT, &curr);

	chip->bl_on = !!(en & KTZ8866_BL_EN_BIT);
	init_bl = chip->bl_on ? (((msb & 0xff) << 3) | (lsb & 0x7)) : 0;

	dev_info(dev,
		 "KTZ8866A backlight ready (id=0x%02x bc1=0x%02x en=0x%02x curr=0x%02x init_bl=%d)\n",
		 id, bc1, en, curr, init_bl);

	i2c_set_clientdata(client, chip);

	mutex_lock(&ktz_global_lock);
	list_add_tail(&chip->node, &ktz_chip_list);

	if (!ktz_bl_dev) {
		struct backlight_properties props = {
			.type = BACKLIGHT_RAW,
			.scale = BACKLIGHT_SCALE_LINEAR,
			.max_brightness = KTZ8866_MAX_BRIGHTNESS,
			.brightness = clamp(init_bl, 0, KTZ8866_MAX_BRIGHTNESS),
		};

		ktz_current_brightness = props.brightness;
		ktz_bl_dev = backlight_device_register("ktz8866-backlight", dev,
						       NULL, &ktz8866_bl_ops,
						       &props);
		if (IS_ERR(ktz_bl_dev)) {
			ret = PTR_ERR(ktz_bl_dev);
			ktz_bl_dev = NULL;
			list_del(&chip->node);
			mutex_unlock(&ktz_global_lock);
			dev_err(dev, "failed to register backlight device: %d\n", ret);
			return ret;
		}
	} else if (ktz_current_brightness >= 0 && ktz_current_brightness != init_bl) {
		ktz8866_apply_chip(chip, ktz_current_brightness);
	}
	mutex_unlock(&ktz_global_lock);

	return 0;
}

static void ktz8866_violin_remove(struct i2c_client *client)
{
	struct ktz8866_chip *chip = i2c_get_clientdata(client);
	struct backlight_device *bd = NULL;

	mutex_lock(&ktz_global_lock);
	list_del(&chip->node);
	if (list_empty(&ktz_chip_list) && ktz_bl_dev) {
		bd = ktz_bl_dev;
		ktz_bl_dev = NULL;
	}
	mutex_unlock(&ktz_global_lock);

	if (bd)
		backlight_device_unregister(bd);
}

static const struct of_device_id ktz8866_violin_of_match[] = {
	{ .compatible = "ktz,ktz8866a" },
	{ }
};
MODULE_DEVICE_TABLE(of, ktz8866_violin_of_match);

static const struct i2c_device_id ktz8866_violin_id[] = {
	{ "ktz8866a" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, ktz8866_violin_id);

static struct i2c_driver ktz8866_violin_driver = {
	.driver = {
		.name = "ktz8866a-violin",
		.of_match_table = ktz8866_violin_of_match,
	},
	.probe = ktz8866_violin_probe,
	.remove = ktz8866_violin_remove,
	.id_table = ktz8866_violin_id,
};
module_i2c_driver(ktz8866_violin_driver);

MODULE_DESCRIPTION("Xiaomi Pad 7S Pro (violin) Dual KTZ8866A Backlight Driver");
MODULE_LICENSE("GPL");
