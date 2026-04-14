#ifndef CALIBRATION_H
#define CALIBRATION_H

#include <stdbool.h>

/* Error codes for sensor operations */
enum sensor_error {
	SENSOR_ERR_SUCCESS = 0,
	SENSOR_ERR_HUB_INIT = -1,
	SENSOR_ERR_CALIBRATION = -2,
	SENSOR_ERR_ALGO_MODE = -3,
	SENSOR_ERR_INVALID_DATA = -4,
	SENSOR_ERR_THREAD = -5,
};

/* Global sensor data variables */
extern uint16_t hr;
extern float spo2;
extern uint16_t sys;
extern uint16_t dia;
extern int pulse_pressure;
extern int arterial_pressure;
extern uint32_t rr_interval;
extern float hrv_sdnn;

/*
 * Initialize calibration module
 * Returns: SENSOR_ERR_SUCCESS (0) on success
 * Note: This is non-blocking - sensor initialization happens in background thread
 */
int calibration_initialise(void);

/*
 * Check if sensor is fully initialized
 * Returns: true if sensor hub is initialized and running, false otherwise
 */
bool is_sensor_initialized(void);

/*
 * Get current sensor error status
 * Returns: SENSOR_ERR_SUCCESS (0) if operational, error code otherwise
 */
int get_sensor_error_code(void);
/*
 * Stop calibration and sensor operations
 * Note: This signals the sensor thread to stop gracefully
 */
void calibration_stop(void);

/* External message queue for sensor data */
extern struct k_msgq sensor_data_q;

#endif /* CALIBRATION_H */
