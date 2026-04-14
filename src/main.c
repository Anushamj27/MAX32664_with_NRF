#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/i2c.h>
#include <zephyr/logging/log.h>
#include <zephyr/drivers/gpio.h>


#include "max32664.h"
#include "calibration.h"

LOG_MODULE_REGISTER(MAIN, LOG_LEVEL_INF);


int main(void)
{
	max32664_init();

    calibration_initialise();

	return 0;
}