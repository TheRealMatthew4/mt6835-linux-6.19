// SPDX-License-Identifier: GPL-2.0-only
/*
 * Awinic AW99703 / Kinetic KTD3136 I2C LED backlight driver.
 */

#include <linux/backlight.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/of.h>

#define AW99703_REG_CHIPID	0x00
#define AW99703_REG_MODE	0x02
#define AW99703_REG_BL_LSB	0x06
#define AW99703_REG_BL_MSB	0x07

#define AW99703_MODE_BL_EN	BIT(0)
#define AW99703_MAX_BRIGHTNESS	2047

struct aw99703_bl {
	struct i2c_client *client;
	struct gpio_desc *hwen_gpio;
};

static int aw99703_bl_read_brightness(struct i2c_client *client)
{
	int lsb, msb;

	lsb = i2c_smbus_read_byte_data(client, AW99703_REG_BL_LSB);
	if (lsb < 0)
		return lsb;

	msb = i2c_smbus_read_byte_data(client, AW99703_REG_BL_MSB);
	if (msb < 0)
		return msb;

	return ((msb & 0xff) << 3) | (lsb & 0x07);
}

static int aw99703_bl_update_status(struct backlight_device *bd)
{
	struct aw99703_bl *bl = bl_get_data(bd);
	int brightness = backlight_get_brightness(bd);
	int mode, ret;

	mode = i2c_smbus_read_byte_data(bl->client, AW99703_REG_MODE);
	if (mode < 0)
		return mode;

	if (brightness == 0) {
		return i2c_smbus_write_byte_data(bl->client, AW99703_REG_MODE,
						 mode & ~AW99703_MODE_BL_EN);
	}

	ret = i2c_smbus_write_byte_data(bl->client, AW99703_REG_BL_LSB,
					brightness & 0x07);
	if (ret < 0)
		return ret;

	ret = i2c_smbus_write_byte_data(bl->client, AW99703_REG_BL_MSB,
					(brightness >> 3) & 0xff);
	if (ret < 0)
		return ret;

	if (!(mode & AW99703_MODE_BL_EN)) {
		ret = i2c_smbus_write_byte_data(bl->client, AW99703_REG_MODE,
						mode | AW99703_MODE_BL_EN);
		if (ret < 0)
			return ret;
	}

	return 0;
}

static const struct backlight_ops aw99703_bl_ops = {
	.update_status = aw99703_bl_update_status,
};

static int aw99703_bl_probe(struct i2c_client *client)
{
	struct backlight_properties props = {
		.type = BACKLIGHT_RAW,
		.max_brightness = AW99703_MAX_BRIGHTNESS,
	};
	struct aw99703_bl *bl;
	struct backlight_device *bd;
	int cur;

	bl = devm_kzalloc(&client->dev, sizeof(*bl), GFP_KERNEL);
	if (!bl)
		return -ENOMEM;

	bl->client = client;
	bl->hwen_gpio = devm_gpiod_get_optional(&client->dev, "hwen", GPIOD_ASIS);
	if (IS_ERR(bl->hwen_gpio))
		return PTR_ERR(bl->hwen_gpio);

	cur = aw99703_bl_read_brightness(client);
	props.brightness = (cur > 0) ? min(cur, AW99703_MAX_BRIGHTNESS) : 1024;

	bd = devm_backlight_device_register(&client->dev, "aw99703-bl",
					    &client->dev, bl, &aw99703_bl_ops,
					    &props);
	if (IS_ERR(bd))
		return PTR_ERR(bd);

	i2c_set_clientdata(client, bd);
	dev_info(&client->dev, "aw99703-bl registered (brightness=%d)\n",
		 props.brightness);
	return 0;
}

static int aw99703_bl_suspend(struct device *dev)
{
	struct i2c_client *client = to_i2c_client(dev);
	int mode;

	mode = i2c_smbus_read_byte_data(client, AW99703_REG_MODE);
	if (mode >= 0 && (mode & AW99703_MODE_BL_EN))
		i2c_smbus_write_byte_data(client, AW99703_REG_MODE,
					  mode & ~AW99703_MODE_BL_EN);
	return 0;
}

static int aw99703_bl_resume(struct device *dev)
{
	struct i2c_client *client = to_i2c_client(dev);
	struct backlight_device *bd = i2c_get_clientdata(client);

	if (bd && backlight_get_brightness(bd) > 0)
		aw99703_bl_update_status(bd);
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(aw99703_bl_pm_ops,
				aw99703_bl_suspend, aw99703_bl_resume);

static const struct of_device_id aw99703_bl_of_match[] = {
	{ .compatible = "awinic,aw99703-bl" },
	{ .compatible = "ktd,ktd3136" },
	{ }
};
MODULE_DEVICE_TABLE(of, aw99703_bl_of_match);

static struct i2c_driver aw99703_bl_driver = {
	.driver = {
		.name = "aw99703-bl",
		.of_match_table = aw99703_bl_of_match,
		.pm = pm_sleep_ptr(&aw99703_bl_pm_ops),
	},
	.probe = aw99703_bl_probe,
};
module_i2c_driver(aw99703_bl_driver);

MODULE_DESCRIPTION("Awinic AW99703 / KTD3136 Backlight Driver");
MODULE_LICENSE("GPL");
