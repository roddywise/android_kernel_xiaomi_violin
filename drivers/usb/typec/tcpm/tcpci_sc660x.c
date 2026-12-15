// SPDX-License-Identifier: GPL-2.0-only
/*
 * Southchip SC660x USB-C TCPCI v1.0 PD Controller driver for Xiaomi XRING O1
 *
 * Binds to DT node "southchip,sc660x" (I2C6 @ 0x62), enables USB-PD 3.0 Sink
 * negotiation (5V/3A, 9V/3A, 12V/2.5A) through mainline TCPM/TCPCI, and passes
 * negotiated contracts to sc6601a-charger.
 */

#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/gpio/driver.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/irqdomain.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/power/sc6601a_charger.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/usb/pd.h>
#include <linux/usb/tcpci.h>
#include <linux/usb/tcpm.h>

#define SC660X_REG_ANA_CTRL1		0x90
#define SC660X_REG_ANA_STATUS		0x97
#define SC660X_REG_ANA_INT		0x98
#define SC660X_REG_ANA_MASK		0x99
#define SC660X_REG_ANA_CTRL2		0x9B
#define SC660X_REG_RST_CTRL		0xA0
#define SC660X_REG_DRP_CTRL		0xA2
#define SC660X_REG_DRP_DUTY_CTRL	0xA3

#define SC660X_ANA_CTRL2_SHUTDOWN_OFF	BIT(5)
#define SC660X_ANA_CTRL1_LPM_EN		BIT(3)

struct sc660x_tcpci {
	struct device *dev;
	struct i2c_client *client;
	struct tcpci_data data;
	struct tcpci *tcpci;
	struct fwnode_handle *conn_fwnode;
	int irq;
};

static const u32 sc660x_snk_pdos[] = {
	PDO_FIXED(5000, 3000, PDO_FIXED_USB_COMM | PDO_FIXED_DATA_SWAP),
	PDO_FIXED(9000, 3000, 0),
	PDO_FIXED(12000, 2500, 0),
};

static const struct property_entry sc660x_conn_props[] = {
	PROPERTY_ENTRY_STRING("compatible", "usb-c-connector"),
	PROPERTY_ENTRY_STRING("power-role", "sink"),
	PROPERTY_ENTRY_STRING("data-role", "dual"),
	PROPERTY_ENTRY_U32_ARRAY("sink-pdos", sc660x_snk_pdos),
	PROPERTY_ENTRY_U32("op-sink-microwatt", 27000000),
	{ }
};

static const struct regmap_config sc660x_regmap_config = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = 0xFF,
};

static int sc660x_tcpci_init(struct tcpci *tcpci, struct tcpci_data *data)
{
	struct regmap *regmap = data->regmap;
	int ret;

	/*
	 * tcpci_init() writes 16-bit to 1-byte TCPC_FAULT_STATUS (0x1F), which
	 * sets I2C_INTERFACE_ERR (bit 0) on SC660x. Clear it with an 8-bit write
	 * and mask non-fatal fault IRQs so ALERT# never storms.
	 */
	regmap_write(regmap, TCPC_FAULT_STATUS_MASK, 0x00);
	regmap_write(regmap, TCPC_FAULT_STATUS, 0xff);

	/* Keep PHY awake (disable shutdown/LPM) */
	ret = regmap_write(regmap, SC660X_REG_ANA_CTRL2,
			   SC660X_ANA_CTRL2_SHUTDOWN_OFF);
	if (ret)
		return ret;
	regmap_update_bits(regmap, SC660X_REG_ANA_CTRL1,
			   SC660X_ANA_CTRL1_LPM_EN, 0);

	/* Mask & clear vendor analog interrupts so ALERT# never sticks low */
	regmap_write(regmap, SC660X_REG_ANA_MASK, 0x00);
	regmap_write(regmap, SC660X_REG_ANA_INT, 0xff);

	/* Standard DRP timing & Rd/Rd sink presentation */
	regmap_write(regmap, SC660X_REG_DRP_CTRL, 4);
	regmap_write(regmap, TCPC_ROLE_CTRL,
		     TCPC_ROLE_CTRL_CC_RD | (TCPC_ROLE_CTRL_CC_RD << 2));
	mdelay(1);

	return 0;
}

static int sc660x_tcpci_set_vbus(struct tcpci *tcpci, struct tcpci_data *data,
				 bool source, bool sink)
{
	if (source)
		return -EOPNOTSUPP;
	if (!sink)
		sc6601a_notify_pd_contract(0, 0);
	return 0;
}

static int sc660x_tcpci_set_current_limit(struct tcpci *tcpci,
					  struct tcpci_data *data,
					  u32 max_ma, u32 mv)
{
	sc6601a_notify_pd_contract(mv, max_ma);
	return 0;
}

static irqreturn_t sc660x_tcpci_irq(int irq, void *dev_id)
{
	struct sc660x_tcpci *chip = dev_id;
	struct regmap *regmap = chip->data.regmap;
	unsigned int val = 0;

	/* Clear any vendor analog or 1-byte fault status before tcpci_irq() */
	if (!regmap_read(regmap, SC660X_REG_ANA_INT, &val) && val)
		regmap_write(regmap, SC660X_REG_ANA_INT, val);
	if (!regmap_read(regmap, TCPC_FAULT_STATUS, &val) && val)
		regmap_write(regmap, TCPC_FAULT_STATUS, val);

	return tcpci_irq(chip->tcpci);
}

static int sc660x_resolve_irq(struct device *dev, struct i2c_client *client)
{
	struct of_phandle_args args;
	struct gpio_device *gdev;
	struct gpio_chip *gc;
	int irq;

	if (client->irq > 0)
		return client->irq;

	if (!dev->of_node)
		return -ENODEV;

	if (of_parse_phandle_with_args(dev->of_node, "sc660x,intr_gpio_num",
				       "#gpio-cells", 0, &args))
		return -ENODEV;

	gdev = gpio_device_find_by_fwnode(of_fwnode_handle(args.np));
	of_node_put(args.np);
	if (!gdev)
		return -EPROBE_DEFER;

	gc = gpio_device_get_chip(gdev);
	if (!gc || !gc->irq.domain) {
		gpio_device_put(gdev);
		return -EPROBE_DEFER;
	}

	irq = irq_create_mapping(gc->irq.domain, args.args[0]);
	gpio_device_put(gdev);
	return irq > 0 ? irq : -EINVAL;
}

static int sc660x_tcpci_probe(struct i2c_client *client)
{
	struct sc660x_tcpci *chip;
	u8 ids[4] = { 0 };
	u16 vid, pid, zero = 0, alert_mask, all_alerts = 0xffff;
	int ret;

	chip = devm_kzalloc(&client->dev, sizeof(*chip), GFP_KERNEL);
	if (!chip)
		return -ENOMEM;

	chip->dev = &client->dev;
	chip->client = client;
	chip->data.regmap = devm_regmap_init_i2c(client, &sc660x_regmap_config);
	if (IS_ERR(chip->data.regmap))
		return PTR_ERR(chip->data.regmap);

	ret = regmap_raw_read(chip->data.regmap, TCPC_VENDOR_ID, ids, sizeof(ids));
	if (ret)
		return dev_err_probe(&client->dev, ret, "failed to read SC660x VID/PID\n");

	vid = ids[0] | (ids[1] << 8);
	pid = ids[2] | (ids[3] << 8);

	chip->irq = sc660x_resolve_irq(&client->dev, client);
	if (chip->irq < 0)
		return dev_err_probe(&client->dev, chip->irq, "failed to resolve TCPC IRQ\n");

	/* Mask & clear all interrupts before registering TCPCI port */
	regmap_raw_write(chip->data.regmap, TCPC_ALERT_MASK, &zero, sizeof(zero));
	regmap_write(chip->data.regmap, TCPC_FAULT_STATUS_MASK, 0x00);
	regmap_write(chip->data.regmap, TCPC_FAULT_STATUS, 0xff);
	regmap_write(chip->data.regmap, SC660X_REG_ANA_MASK, 0);
	regmap_write(chip->data.regmap, SC660X_REG_ANA_INT, 0xff);
	regmap_raw_write(chip->data.regmap, TCPC_ALERT, &all_alerts, sizeof(all_alerts));

	chip->conn_fwnode = fwnode_create_software_node(sc660x_conn_props, NULL);
	if (IS_ERR(chip->conn_fwnode))
		return PTR_ERR(chip->conn_fwnode);

	chip->data.TX_BUF_BYTE_x_hidden = 1;
	chip->data.tx_byte_cnt_inc_crc = 1;
	chip->data.fwnode = chip->conn_fwnode;
	chip->data.init = sc660x_tcpci_init;
	chip->data.set_vbus = sc660x_tcpci_set_vbus;
	chip->data.set_current_limit = sc660x_tcpci_set_current_limit;

	i2c_set_clientdata(client, chip);

	chip->tcpci = tcpci_register_port(&client->dev, &chip->data);
	if (IS_ERR(chip->tcpci)) {
		fwnode_remove_software_node(chip->conn_fwnode);
		return dev_err_probe(&client->dev, PTR_ERR(chip->tcpci),
				     "failed to register TCPCI port\n");
	}

	ret = devm_request_threaded_irq(&client->dev, chip->irq, NULL,
					sc660x_tcpci_irq,
					IRQF_TRIGGER_LOW | IRQF_ONESHOT,
					dev_name(&client->dev), chip);
	if (ret) {
		tcpci_unregister_port(chip->tcpci);
		fwnode_remove_software_node(chip->conn_fwnode);
		return dev_err_probe(&client->dev, ret, "failed to request TCPC IRQ %d\n",
				     chip->irq);
	}

	/* Clear any stale alerts and unmask TCPCI interrupts (just like rt1711h) */
	regmap_write(chip->data.regmap, TCPC_FAULT_STATUS, 0xff);
	regmap_write(chip->data.regmap, SC660X_REG_ANA_INT, 0xff);
	regmap_raw_write(chip->data.regmap, TCPC_ALERT, &all_alerts, sizeof(all_alerts));

	alert_mask = TCPC_ALERT_TX_SUCCESS | TCPC_ALERT_TX_DISCARDED |
		     TCPC_ALERT_TX_FAILED | TCPC_ALERT_RX_HARD_RST |
		     TCPC_ALERT_RX_STATUS | TCPC_ALERT_POWER_STATUS |
		     TCPC_ALERT_CC_STATUS | TCPC_ALERT_RX_BUF_OVF;
	regmap_raw_write(chip->data.regmap, TCPC_ALERT_MASK,
			 &alert_mask, sizeof(alert_mask));

	/* Notify TCPM of already-attached CC/VBUS state at boot */
	tcpm_cc_change(tcpci_get_tcpm_port(chip->tcpci));
	tcpm_vbus_change(tcpci_get_tcpm_port(chip->tcpci));

	dev_info(&client->dev,
		 "SC660x USB-C PD TCPCI ready (vid=0x%04x pid=0x%04x irq=%d mask=0x%04x)\n",
		 vid, pid, chip->irq, alert_mask);
	return 0;
}

static void sc660x_tcpci_remove(struct i2c_client *client)
{
	struct sc660x_tcpci *chip = i2c_get_clientdata(client);
	u16 zero = 0;

	regmap_raw_write(chip->data.regmap, TCPC_ALERT_MASK, &zero, sizeof(zero));
	tcpci_unregister_port(chip->tcpci);
	fwnode_remove_software_node(chip->conn_fwnode);
}

static const struct of_device_id sc660x_tcpci_of_match[] = {
	{ .compatible = "southchip,sc660x" },
	{ }
};
MODULE_DEVICE_TABLE(of, sc660x_tcpci_of_match);

static const struct i2c_device_id sc660x_tcpci_id[] = {
	{ "sc660x", 0 },
	{ }
};
MODULE_DEVICE_TABLE(i2c, sc660x_tcpci_id);

static struct i2c_driver sc660x_tcpci_driver = {
	.driver = {
		.name = "tcpci-sc660x",
		.of_match_table = sc660x_tcpci_of_match,
	},
	.probe = sc660x_tcpci_probe,
	.remove = sc660x_tcpci_remove,
	.id_table = sc660x_tcpci_id,
};
module_i2c_driver(sc660x_tcpci_driver);

MODULE_DESCRIPTION("Southchip SC660x USB-C TCPCI PD Controller Driver");
MODULE_LICENSE("GPL");
