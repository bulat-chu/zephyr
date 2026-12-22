/*
 * RP2350B upper GPIO bank (GPIO32..47). Zephyr pin N == GPIO(32+N).
 * Interrupts: the pins share IO_IRQ_BANK0 with GPIO0..31; the bank-0 driver (gpio_rpi_pico.c)
 * owns that IRQ and calls gpio_rpi_pico_hi_isr() at the end of its ISR. One instance only.
 */

#include <errno.h>
#include <zephyr/drivers/gpio.h>
#include <hardware/gpio.h>
#include <hardware/structs/iobank0.h>
#include <zephyr/drivers/gpio/gpio_utils.h>

#define DT_DRV_COMPAT raspberrypi_pico_gpio_hi
#define HI(x) ((uint64_t)(uint32_t)(x) << 32)
#define PIN(p) ((p) + 32)

BUILD_ASSERT(NUM_BANK0_GPIOS == 48, "Build for RP2350B: NUM_BANK0_GPIOS must be 48");

#define ALL_EVENTS (GPIO_IRQ_EDGE_FALL | GPIO_IRQ_EDGE_RISE | GPIO_IRQ_LEVEL_LOW | GPIO_IRQ_LEVEL_HIGH)

struct gpio_hi_data {
	struct gpio_driver_data common;
	sys_slist_t callbacks;
	uint32_t int_enabled_mask;
	uint32_t single_ended_mask;
	uint32_t open_drain_mask;
};

BUILD_ASSERT(DT_NUM_INST_STATUS_OKAY(DT_DRV_COMPAT) <= 1, "one raspberrypi,pico-gpio-hi node only");
#define HI_DEV DEVICE_DT_INST_GET(0)

static int gpio_hi_configure(const struct device *dev, gpio_pin_t pin, gpio_flags_t flags)
{
	struct gpio_hi_data *data = dev->data;
	uint32_t g = PIN(pin);

	if (flags == GPIO_DISCONNECTED) {
		gpio_disable_pulls(g);
		hw_write_masked(&pads_bank0_hw->io[g], PADS_BANK0_GPIO0_OD_BITS,
				PADS_BANK0_GPIO0_IE_BITS | PADS_BANK0_GPIO0_OD_BITS);
#ifdef PADS_BANK0_GPIO0_ISO_BITS
		hw_set_bits(&pads_bank0_hw->io[g], PADS_BANK0_GPIO0_ISO_BITS);
#endif
		return 0;
	}

	gpio_set_pulls(g, (flags & GPIO_PULL_UP) != 0U, (flags & GPIO_PULL_DOWN) != 0U);
	gpio_set_function(g, GPIO_FUNC_SIO);

	if (flags & GPIO_INPUT) {
		gpio_set_dir(g, GPIO_IN);
	} else {
		gpio_set_input_enabled(g, false);
	}

	if (flags & GPIO_OUTPUT) {
		if (flags & GPIO_SINGLE_ENDED) {
			data->single_ended_mask |= BIT(pin);
			if (flags & GPIO_LINE_OPEN_DRAIN) {
				data->open_drain_mask |= BIT(pin);
				gpio_put(g, 0);
				gpio_set_dir(g, flags & GPIO_OUTPUT_INIT_LOW);
			} else {
				data->open_drain_mask &= ~BIT(pin);
				gpio_put(g, 1);
				gpio_set_dir(g, flags & GPIO_OUTPUT_INIT_HIGH);
			}
		} else {
			data->single_ended_mask &= ~BIT(pin);
			if (flags & GPIO_OUTPUT_INIT_HIGH) {
				gpio_put(g, 1);
			} else if (flags & GPIO_OUTPUT_INIT_LOW) {
				gpio_put(g, 0);
			}
			gpio_set_dir(g, GPIO_OUT);
		}
	}
	return 0;
}

static int gpio_hi_port_get_raw(const struct device *dev, uint32_t *value)
{
	*value = (uint32_t)(gpio_get_all64() >> 32);
	return 0;
}

static int gpio_hi_set_masked(const struct device *port, uint32_t mask, uint32_t value)
{
	struct gpio_hi_data *d = port->data;

	gpio_put_masked64(HI(mask & ~d->single_ended_mask), HI(value));
	gpio_set_dir_masked64(HI(mask & d->single_ended_mask & d->open_drain_mask), HI(~value));
	gpio_set_dir_masked64(HI(mask & d->single_ended_mask & ~d->open_drain_mask), HI(value));
	return 0;
}

static int gpio_hi_set_bits(const struct device *port, uint32_t pins)
{
	struct gpio_hi_data *d = port->data;

	gpio_set_mask64(HI(pins & ~d->single_ended_mask));
	gpio_set_dir_in_masked64(HI(pins & d->single_ended_mask & d->open_drain_mask));
	gpio_set_dir_out_masked64(HI(pins & d->single_ended_mask & ~d->open_drain_mask));
	return 0;
}

static int gpio_hi_clear_bits(const struct device *port, uint32_t pins)
{
	struct gpio_hi_data *d = port->data;

	gpio_clr_mask64(HI(pins & ~d->single_ended_mask));
	gpio_set_dir_out_masked64(HI(pins & d->single_ended_mask & d->open_drain_mask));
	gpio_set_dir_in_masked64(HI(pins & d->single_ended_mask & ~d->open_drain_mask));
	return 0;
}

static int gpio_hi_toggle_bits(const struct device *port, uint32_t pins)
{
	struct gpio_hi_data *d = port->data;

	gpio_xor_mask64(HI(pins & ~d->single_ended_mask));
	sio_hw->gpio_hi_oe_togl = (pins & d->single_ended_mask);
	return 0;
}

static int gpio_hi_int_cfg(const struct device *dev, gpio_pin_t pin,
			   enum gpio_int_mode mode, enum gpio_int_trig trig)
{
	struct gpio_hi_data *data = dev->data;
	uint32_t events = 0;

	gpio_set_irq_enabled(PIN(pin), ALL_EVENTS, false);
	if (mode != GPIO_INT_DISABLE) {
		if (mode & GPIO_INT_EDGE) {
			if (trig & GPIO_INT_LOW_0) {
				events |= GPIO_IRQ_EDGE_FALL;
			}
			if (trig & GPIO_INT_HIGH_1) {
				events |= GPIO_IRQ_EDGE_RISE;
			}
		} else {
			if (trig & GPIO_INT_LOW_0) {
				events |= GPIO_IRQ_LEVEL_LOW;
			}
			if (trig & GPIO_INT_HIGH_1) {
				events |= GPIO_IRQ_LEVEL_HIGH;
			}
		}
		gpio_set_irq_enabled(PIN(pin), events, true);
	}
	WRITE_BIT(data->int_enabled_mask, pin, mode != GPIO_INT_DISABLE);
	return 0;
}

static int gpio_hi_manage_callback(const struct device *dev, struct gpio_callback *callback,
				   bool set)
{
	struct gpio_hi_data *data = dev->data;

	return gpio_manage_callback(&data->callbacks, callback, set);
}

/* called by the bank-0 ISR (IO_IRQ_BANK0, core 0) */
void gpio_rpi_pico_hi_isr(void)
{
	const struct device *dev = HI_DEV;
	struct gpio_hi_data *data = dev->data;
	uint32_t mask = data->int_enabled_mask;

	while (mask) {
		const uint32_t pin = __builtin_ctz(mask);
		const uint32_t g = PIN(pin);
		const uint32_t events =
			(iobank0_hw->proc0_irq_ctrl.ints[g / 8] >> (4 * (g % 8))) & ALL_EVENTS;

		mask &= mask - 1U;
		if (events) {
			gpio_acknowledge_irq(g, ALL_EVENTS);
			gpio_fire_callbacks(&data->callbacks, dev, BIT(pin));
		}
	}
}

static DEVICE_API(gpio, gpio_hi_api) = {
	.pin_configure = gpio_hi_configure,
	.port_get_raw = gpio_hi_port_get_raw,
	.port_set_masked_raw = gpio_hi_set_masked,
	.port_set_bits_raw = gpio_hi_set_bits,
	.port_clear_bits_raw = gpio_hi_clear_bits,
	.port_toggle_bits = gpio_hi_toggle_bits,
	.pin_interrupt_configure = gpio_hi_int_cfg,
	.manage_callback = gpio_hi_manage_callback,
};

#define GPIO_HI_INIT(idx)							\
	static const struct gpio_driver_config gpio_hi_##idx##_cfg = {		\
		.port_pin_mask = GPIO_PORT_PIN_MASK_FROM_DT_INST(idx),		\
	};									\
	static struct gpio_hi_data gpio_hi_##idx##_data;			\
	DEVICE_DT_INST_DEFINE(idx, NULL, NULL, &gpio_hi_##idx##_data,		\
			      &gpio_hi_##idx##_cfg, POST_KERNEL,		\
			      CONFIG_GPIO_INIT_PRIORITY, &gpio_hi_api);

DT_INST_FOREACH_STATUS_OKAY(GPIO_HI_INIT)
