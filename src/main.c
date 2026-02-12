#include <zephyr/kernel.h>
#include <zephyr/drivers/adc.h>
#include <zephyr/sys/printk.h>
#include <math.h>

#define ADC_NODE DT_NODELABEL(adc1)
#define ZEPHYR_USER_NODE DT_PATH(zephyr_user)

/* Get the ADC channel configuration from the devicetree */
#if !DT_NODE_EXISTS(ZEPHYR_USER_NODE) || \
    !DT_NODE_HAS_PROP(ZEPHYR_USER_NODE, io_channels)
#error "No suitable devicetree overlay specified"
#endif

#define ADC_RESOLUTION 12
#define ADC_CHANNEL DT_IO_CHANNELS_INPUT(ZEPHYR_USER_NODE)
#define ADC_PORT DT_IO_CHANNELS_CTLR(ZEPHYR_USER_NODE)
#define ADC_GAIN ADC_GAIN_1
#define ADC_REFERENCE ADC_REF_INTERNAL
#define ADC_ACQUISITION_TIME ADC_ACQ_TIME_DEFAULT

static int16_t sample_buffer;
static struct adc_sequence sequence = {
	.channels = BIT(ADC_CHANNEL),
	.buffer = &sample_buffer,
	.buffer_size = sizeof(sample_buffer), // in bytes
	.resolution = ADC_RESOLUTION,
};

static struct adc_channel_cfg channel_cfg = {
	.gain = ADC_GAIN,
	.reference = ADC_REFERENCE,
	.acquisition_time = ADC_ACQUISITION_TIME,
	/* channel ID will be set at runtime based on DT */
	.channel_id = ADC_CHANNEL,
    /* Some STM32 ADCs need differential mode configuration, but for single ended: */
    .differential = 0, 
};

/* 
 * MQ-3 Constants
 * A and B coefficients for alcohol detection (approximation from datasheet)
 */
#define m -0.45
#define p 1.3

/*
 * Calculates sensor resistance Rs
 * Vadc: ADC value (0-4095)
 * returns: Rs value
 */
static double calculate_rs(int Vadc) {
    if (Vadc == 0) return 1000000.0; // Avoid division by zero
    double Vout = (double)Vadc * 5.0 / 1023.0;
    // Vout = adc_value * (Vref / 2^resolution)
	// Rs = (5.0 - vout) / (vout * RL) RL = 2k
	if (Vout >= 5.0) Vout = 4.99;
    double Rs = (5.0 - Vout) / (Vout);
    return Rs;
}

int main(void)
{
	const struct device *adc_dev = DEVICE_DT_GET(ADC_PORT);
	int ret;

	if (!device_is_ready(adc_dev)) {
		printk("ADC device not ready\n");
		return 0;
	}

	ret = adc_channel_setup(adc_dev, &channel_cfg);
	if (ret != 0) {
		printk("Setting up ADC channel failed with code %d\n", ret);
		return 0;
	}

	printk("MQ3 Sensor Warming Up & Calibrating...\n");
    
    // Calibration Phase
    long adc_sum = 0;
    int calibration_samples = 100;
    for (int i = 0; i < calibration_samples; i++) {
        ret = adc_read(adc_dev, &sequence);
        if (ret == 0) {
            adc_sum += sample_buffer;
        }
        k_sleep(K_MSEC(20));
    }
    
    int adc_clean_air = adc_sum / calibration_samples;
    double R0 = calculate_rs(adc_clean_air) / 60.0;
    
    printk("Calibration Complete. R0 = %f Ohm (ADC: %d)\n", R0, adc_clean_air);
	printk("MQ3 Sensor Reading Started\n");

	while (1) {
		ret = adc_read(adc_dev, &sequence);
		if (ret == 0) {
            if (sample_buffer < 0) sample_buffer = 0;

            double Rs = calculate_rs(sample_buffer);
            double ratio = Rs / R0;
            double ppm = pow(10, (log10(ratio) - p) / m);

			/* 
			 * Raw value from 12-bit ADC (0-4095). 
			 * MQ3 is an analog sensor, value increases with alcohol concentration.
			 */
			printk("ADC: %d, Rs: %.2f, PPM: %.2f\n", sample_buffer, Rs, ppm);
		} else {
			printk("ADC read failed with code %d\n", ret);
		}
		
		k_sleep(K_MSEC(1000));
	}
    return 0;
}
