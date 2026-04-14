#include <zephyr/kernel.h>
#include <stdlib.h>
#include <errno.h>
#include <zephyr/logging/log.h>
#include <math.h>
#include "max32664.h"
#include "calibration.h"

LOG_MODULE_REGISTER(CALIBRATION, LOG_LEVEL_INF);

#define MAX32664_MFIO_PIN 	11
#define MAX32664_RESET_PIN 	12

#define RR_BUFFER_SIZE 10
#define SENSOR_STACK_SIZE 2048
#define SENSOR_PRIORITY 5
#define INIT_RETRY_MAX 3
#define INIT_RETRY_DELAY_MS 1000
#define SENSOR_READ_INTERVAL_MS 10000


static int rr_index = 0;
static struct k_mutex sensor_data_mutex;
static bool sensor_initialized = false;
static bool sensor_thread_running = false;

uint16_t hr = 0;
float spo2 = 0;
uint16_t sys = 0;
uint16_t dia = 0;
int pulse_pressure = 0;
int arterial_pressure = 0;
uint32_t rr_interval = 0;
float hrv_sdnn = 0.0;

void loadAlgomodeParameters()
{
    algomodeInitialiser algoParameters;
    
    /*  Replace the predefined values with the calibration values taken with a reference spo2 device in a controlled environt.
        Please have a look here for more information, https://pdfserv.maximintegrated.com/en/an/an6921-measuring-blood-pressure-MAX32664D.pdf
        https://github.com/protocentral/protocentral-pulse-express/blob/master/docs/SpO2-Measurement-Maxim-MAX32664-Sensor-Hub.pdf
    */

    algoParameters.calibValSys[0] = 120;
    algoParameters.calibValSys[1] = 122;
    algoParameters.calibValSys[2] = 125;

    algoParameters.calibValDia[0] = 80;
    algoParameters.calibValDia[1] = 81;
    algoParameters.calibValDia[2] = 82;

    algoParameters.spo2CalibCoefA = 1.5958422;
    algoParameters.spo2CalibCoefB = -34.659664;
    algoParameters.spo2CalibCoefC = 112.68987;

    max32664_load_algorithm_parameters(&algoParameters);
    LOG_INF("Algorithm parameters loaded successfully");
}

float rr_intervals[RR_BUFFER_SIZE]; // Declare RR intervals array

float calculateSDNN()
{
    if (RR_BUFFER_SIZE == 0) {
        LOG_ERR("Invalid RR buffer size");
        return 0.0;
    }

    float mean_rr = 0.0;

    // Calculate mean RR interval
    for (int i = 0; i < RR_BUFFER_SIZE; i++)
    {
        mean_rr += rr_intervals[i];
    }
    mean_rr /= RR_BUFFER_SIZE;

    // Calculate SDNN
    float sdnn = 0.0;
    for (int i = 0; i < RR_BUFFER_SIZE; i++)
    {
        sdnn += powf(rr_intervals[i] - mean_rr, 2);
    }
    sdnn = sqrt(sdnn / RR_BUFFER_SIZE);

    return sdnn;
}

static int sensor_hub_initialize(void)
{
    sensorhubData sensor_output;
    uint8_t retry_count = 0;
    
    LOG_INF("Starting sensor hub initialization...");
    memset(&sensor_output, 0, sizeof(sensor_output));

    // Initialize hub with retries
    loadAlgomodeParameters();

    while (retry_count < INIT_RETRY_MAX) {
        int result = max32664_hub_begin(MAX32664_MFIO_PIN, MAX32664_RESET_PIN);
        
        if (result == CMD_SUCCESS) {
            LOG_INF("Sensor hub initialized successfully");
            break;
        } else {
            retry_count++;
            LOG_ERR("Hub begin failed (attempt %d/%d), retrying...", retry_count, INIT_RETRY_MAX);
            if (retry_count >= INIT_RETRY_MAX) {
                LOG_ERR("Failed to initialize sensor hub after %d attempts", INIT_RETRY_MAX);
                return SENSOR_ERR_HUB_INIT;
            }
            k_sleep(K_MSEC(INIT_RETRY_DELAY_MS));
        }
    }

    // Start calibration with retries
    retry_count = 0;
    while (retry_count < INIT_RETRY_MAX) {
        bool res = max32664_start_bpt_calibration(&sensor_output);
        if (res) {
            LOG_INF("Blood pressure calibration started");
            break;
        } else {
            retry_count++;
            LOG_ERR("Calibration failed (attempt %d/%d), retrying...", retry_count, INIT_RETRY_MAX);
            if (retry_count >= INIT_RETRY_MAX) {
                LOG_ERR("Failed to start calibration after %d attempts", INIT_RETRY_MAX);
                return SENSOR_ERR_CALIBRATION;
            }
            k_sleep(K_MSEC(INIT_RETRY_DELAY_MS));
        }
    }

    k_sleep(K_MSEC(1000));

    // Configure algorithm mode with retries
    retry_count = 0;
    while (retry_count < INIT_RETRY_MAX) {
        bool res = max32644_config_algo_in_estimation_mode();
        if (res) {
            LOG_INF("Algorithm mode configured successfully");
            break;
        } else {
            retry_count++;
            LOG_ERR("Algorithm mode config failed (attempt %d/%d), retrying...", retry_count, INIT_RETRY_MAX);
            if (retry_count >= INIT_RETRY_MAX) {
                LOG_ERR("Failed to configure algorithm mode after %d attempts", INIT_RETRY_MAX);
                return SENSOR_ERR_ALGO_MODE;
            }
            k_sleep(K_MSEC(INIT_RETRY_DELAY_MS));
        }
    }

    LOG_INF("Sensor hub initialization completed successfully");
    return SENSOR_ERR_SUCCESS;
}

static void sensor_thread_impl(void *arg0, void *arg1, void *arg2)
{
    ARG_UNUSED(arg0);
    ARG_UNUSED(arg1);
    ARG_UNUSED(arg2);

    sensor_thread_running = true;
    LOG_INF("Sensor thread started");

    // Perform non-blocking initialization
    int init_result = sensor_hub_initialize();
    if (init_result != SENSOR_ERR_SUCCESS) {
        LOG_ERR("Sensor initialization failed: %d", init_result);
        sensor_thread_running = false;
        return;
    }

    sensor_initialized = true;
    k_mutex_init(&sensor_data_mutex);

    LOG_INF("Sensor thread entering main loop");

    // Main sensor reading loop - non-blocking event-driven
    while (sensor_thread_running) {
        sensorhubData sensor_output;
        memset(&sensor_output, 0, sizeof(sensor_output));

        uint8_t num_samples = 0;
        
        num_samples = max32664_read_samples(&sensor_output);

        if (num_samples == 0)
        {
            LOG_ERR("Exception occurred while reading sensor samples");
            k_sleep(K_MSEC(1000));
            continue;
        }

        if (num_samples > 0) {
            // Lock for safe data update
            k_mutex_lock(&sensor_data_mutex, K_FOREVER);
            
            // Validate sensor data
            if (sensor_output.sys > 0 && sensor_output.dia > 0 && sensor_output.hr > 0) {
                // Update global variables
                sys = sensor_output.sys;
                dia = sensor_output.dia;
                hr = sensor_output.hr;
                spo2 = sensor_output.spo2;

                pulse_pressure = sys - dia;
                arterial_pressure = dia + pulse_pressure / 3;

                LOG_INF("sys = %u, dia = %u, hr = %u, spo2 = %.2f", sys, dia, hr, spo2);
                LOG_INF("Pulse pressure = %d, Arterial pressure = %d", pulse_pressure, arterial_pressure);

                if (hr > 0 && hr < 300) {  // Sanity check: HR should be between 0-300 bpm
                    rr_interval = 60000 / hr;  // RR interval in ms
                    LOG_INF("RR interval = %u ms", rr_interval);

                    // Store RR interval in buffer
                    rr_intervals[rr_index] = (float)rr_interval;
                    rr_index = (rr_index + 1) % RR_BUFFER_SIZE;

                    // Calculate HRV (SDNN) when buffer is full
                    if (rr_index == 0) {
                        hrv_sdnn = calculateSDNN();
                        LOG_INF("HRV (SDNN) = %.2f ms", hrv_sdnn);
                    }
                } else if (hr >= 300) {
                    LOG_WRN("Invalid HR value detected: %u bpm (expected < 300)", hr);
                }
            } else {
                LOG_WRN("Invalid sensor data: sys=%u, dia=%u, hr=%u", 
                        sensor_output.sys, sensor_output.dia, sensor_output.hr);
            }

            k_mutex_unlock(&sensor_data_mutex);
        }

        // Sleep with periodic wake-up
        k_sleep(K_MSEC(SENSOR_READ_INTERVAL_MS));
    }

    LOG_INF("Sensor thread exiting");
}

int calibration_initialise(void)
{
    LOG_INF("Initializing calibration module");
    
    // Initialize mutex
    k_mutex_init(&sensor_data_mutex);
    
    // Sensor thread will handle initialization in the background
    // This function returns immediately without blocking
    LOG_INF("Calibration module initialization started");
    
    return SENSOR_ERR_SUCCESS;
}

bool is_sensor_initialized(void)
{
    return sensor_initialized;
}

int get_sensor_error_code(void)
{
    if (!sensor_initialized) {
        return SENSOR_ERR_CALIBRATION;
    }
    return SENSOR_ERR_SUCCESS;
}

void calibration_stop(void)
{
    LOG_INF("Stopping calibration module");
    sensor_thread_running = false;
    k_sleep(K_MSEC(100));
}

K_MSGQ_DEFINE(sensor_data_q, sizeof(sensorhubData), 10, 4);

K_THREAD_DEFINE(sensor_tid, SENSOR_STACK_SIZE, sensor_thread_impl, NULL, NULL, NULL, SENSOR_PRIORITY, 0, 0);