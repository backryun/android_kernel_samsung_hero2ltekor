// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Maxim MAX77854: motor driver (linear resonant actuator)
 *
 * Structure from max77693-haptic.c, which drives the same kind of block in
 * the MAX77693/MAX77843; registers and sequence from Samsung's
 * drivers/motor/max77854_haptic.c (SM-G935 3.18 kernel).
 *
 * The SoC supplies a PWM that the chip divides by 128 to get the drive
 * frequency.  The duty cycle of that PWM sets the amplitude: 50 % is no
 * drive, and Samsung's device tree gives the duty cycle that is full
 * strength for the motor of the board ("hero2,max-duty-ns" here), which is
 * below 100 %.  The motor driver itself is switched with the MEN bit.
 *
 * The bias enable bit of MAINCTRL1 is set when the device is first opened
 * and stays set, as in Samsung's driver, which sets it at probe and never
 * clears it.
 */

#include <linux/bitfield.h>
#include <linux/delay.h>
#include <linux/err.h>
#include <linux/input.h>
#include <linux/mfd/max77854.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/property.h>
#include <linux/pwm.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/workqueue.h>

#define MAX_MAGNITUDE_SHIFT	16

#define MAX77854_MCONFIG_MASK	(MAX77854_MCONFIG_LRA | MAX77854_MCONFIG_MEN | \
				 MAX77854_MCONFIG_INT_PWM | \
				 MAX77854_MCONFIG_PDIV)

struct max77854_haptic {
	struct device *dev;
	struct regmap *regmap;
	struct input_dev *input_dev;
	struct pwm_device *pwm_dev;
	struct regulator *motor_reg;

	bool enabled;
	bool suspend_state;
	unsigned int magnitude;
	u64 max_duty;		/* full strength, ns */
	u64 pwm_duty;		/* ns */

	struct work_struct work;
};

/* LRA mode, PWM from the SoC divided by 128, motor driver on or off */
static int max77854_haptic_configure(struct max77854_haptic *haptic,
				     bool enable)
{
	unsigned int value;
	int error;

	value = MAX77854_MCONFIG_LRA |
		FIELD_PREP(MAX77854_MCONFIG_PDIV, MAX77854_MCONFIG_PDIV_128);
	if (enable)
		value |= MAX77854_MCONFIG_MEN;

	error = regmap_update_bits(haptic->regmap, MAX77854_PMIC_REG_MCONFIG,
				   MAX77854_MCONFIG_MASK, value);
	if (error)
		dev_err(haptic->dev, "failed to update haptic config: %d\n",
			error);

	return error;
}

static int max77854_haptic_set_pwm(struct max77854_haptic *haptic, bool enable)
{
	struct pwm_state state;
	int error;

	pwm_init_state(haptic->pwm_dev, &state);
	/* 50 % is "no drive" */
	state.duty_cycle = enable ? haptic->pwm_duty : state.period / 2;
	state.enabled = enable;

	error = pwm_apply_might_sleep(haptic->pwm_dev, &state);
	if (error)
		dev_err(haptic->dev, "failed to %s pwm: %d\n",
			enable ? "set" : "stop", error);

	return error;
}

static void max77854_haptic_enable(struct max77854_haptic *haptic)
{
	if (max77854_haptic_set_pwm(haptic, true))
		return;

	if (haptic->enabled)
		return;

	if (max77854_haptic_configure(haptic, true)) {
		max77854_haptic_set_pwm(haptic, false);
		return;
	}

	haptic->enabled = true;
}

static void max77854_haptic_disable(struct max77854_haptic *haptic)
{
	if (!haptic->enabled)
		return;

	if (max77854_haptic_configure(haptic, false))
		return;

	max77854_haptic_set_pwm(haptic, false);
	haptic->enabled = false;
}

static void max77854_haptic_play_work(struct work_struct *work)
{
	struct max77854_haptic *haptic =
			container_of(work, struct max77854_haptic, work);

	if (haptic->magnitude)
		max77854_haptic_enable(haptic);
	else
		max77854_haptic_disable(haptic);
}

static int max77854_haptic_play_effect(struct input_dev *dev, void *data,
				       struct ff_effect *effect)
{
	struct max77854_haptic *haptic = input_get_drvdata(dev);
	struct pwm_args pargs;
	u64 half;

	haptic->magnitude = effect->u.rumble.strong_magnitude;
	if (!haptic->magnitude)
		haptic->magnitude = effect->u.rumble.weak_magnitude;

	/*
	 * The magnitude scales the duty cycle between 50 % (no drive) and
	 * the full strength duty cycle of the motor.
	 */
	pwm_get_args(haptic->pwm_dev, &pargs);
	half = pargs.period / 2;
	haptic->pwm_duty = half + (((haptic->max_duty - half) *
				    haptic->magnitude) >> MAX_MAGNITUDE_SHIFT);

	schedule_work(&haptic->work);

	return 0;
}

static int max77854_haptic_open(struct input_dev *dev)
{
	struct max77854_haptic *haptic = input_get_drvdata(dev);
	int error;

	error = regulator_enable(haptic->motor_reg);
	if (error) {
		dev_err(haptic->dev, "failed to enable regulator: %d\n", error);
		return error;
	}

	/* Samsung's driver waits 6 ms between the supply and the registers */
	usleep_range(6000, 7000);

	error = regmap_set_bits(haptic->regmap, MAX77854_PMIC_REG_MAINCTRL1,
				MAX77854_MAINCTRL1_BIASEN);
	if (!error)
		error = max77854_haptic_configure(haptic, false);
	if (error) {
		dev_err(haptic->dev, "failed to set up the motor driver: %d\n",
			error);
		regulator_disable(haptic->motor_reg);
		return error;
	}

	return 0;
}

static void max77854_haptic_close(struct input_dev *dev)
{
	struct max77854_haptic *haptic = input_get_drvdata(dev);
	int error;

	cancel_work_sync(&haptic->work);
	max77854_haptic_disable(haptic);

	error = regulator_disable(haptic->motor_reg);
	if (error)
		dev_err(haptic->dev, "failed to disable regulator: %d\n",
			error);
}

static int max77854_haptic_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct max77854_haptic *haptic;
	struct pwm_args pargs;
	u32 max_duty;
	int error;

	haptic = devm_kzalloc(dev, sizeof(*haptic), GFP_KERNEL);
	if (!haptic)
		return -ENOMEM;

	haptic->dev = dev;
	haptic->regmap = dev_get_regmap(dev->parent, NULL);
	if (!haptic->regmap)
		return -ENODEV;

	INIT_WORK(&haptic->work, max77854_haptic_play_work);

	haptic->pwm_dev = devm_pwm_get(dev, NULL);
	if (IS_ERR(haptic->pwm_dev))
		return dev_err_probe(dev, PTR_ERR(haptic->pwm_dev),
				     "failed to get pwm device\n");

	pwm_get_args(haptic->pwm_dev, &pargs);
	if (!pargs.period)
		return dev_err_probe(dev, -EINVAL, "no pwm period\n");

	haptic->max_duty = pargs.period;
	if (!device_property_read_u32(dev, "hero2,max-duty-ns", &max_duty)) {
		if (max_duty <= pargs.period / 2 || max_duty > pargs.period)
			return dev_err_probe(dev, -EINVAL,
					     "full strength duty cycle %u ns does not fit the period of %llu ns\n",
					     max_duty, pargs.period);
		haptic->max_duty = max_duty;
	}

	haptic->motor_reg = devm_regulator_get(dev, "haptic");
	if (IS_ERR(haptic->motor_reg))
		return dev_err_probe(dev, PTR_ERR(haptic->motor_reg),
				     "failed to get regulator\n");

	haptic->input_dev = devm_input_allocate_device(dev);
	if (!haptic->input_dev)
		return -ENOMEM;

	haptic->input_dev->name = "max77854-haptic";
	haptic->input_dev->id.version = 1;
	haptic->input_dev->open = max77854_haptic_open;
	haptic->input_dev->close = max77854_haptic_close;
	input_set_drvdata(haptic->input_dev, haptic);
	input_set_capability(haptic->input_dev, EV_FF, FF_RUMBLE);

	error = input_ff_create_memless(haptic->input_dev, NULL,
					max77854_haptic_play_effect);
	if (error)
		return dev_err_probe(dev, error,
				     "failed to create force-feedback\n");

	error = input_register_device(haptic->input_dev);
	if (error)
		return dev_err_probe(dev, error,
				     "failed to register input device\n");

	platform_set_drvdata(pdev, haptic);

	return 0;
}

static int max77854_haptic_suspend(struct device *dev)
{
	struct max77854_haptic *haptic = dev_get_drvdata(dev);

	if (haptic->enabled) {
		max77854_haptic_disable(haptic);
		haptic->suspend_state = true;
	}

	return 0;
}

static int max77854_haptic_resume(struct device *dev)
{
	struct max77854_haptic *haptic = dev_get_drvdata(dev);

	if (haptic->suspend_state) {
		max77854_haptic_enable(haptic);
		haptic->suspend_state = false;
	}

	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(max77854_haptic_pm_ops,
				max77854_haptic_suspend,
				max77854_haptic_resume);

static const struct of_device_id max77854_haptic_of_match[] = {
	{ .compatible = "maxim,max77854-haptic" },
	{ }
};
MODULE_DEVICE_TABLE(of, max77854_haptic_of_match);

static struct platform_driver max77854_haptic_driver = {
	.driver = {
		.name = "max77854-haptic",
		.pm = pm_sleep_ptr(&max77854_haptic_pm_ops),
		.of_match_table = max77854_haptic_of_match,
	},
	.probe = max77854_haptic_probe,
};
module_platform_driver(max77854_haptic_driver);

MODULE_DESCRIPTION("Maxim MAX77854 haptic driver");
MODULE_LICENSE("GPL");
