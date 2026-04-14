#ifndef MAX32664_H
#define MAX32664_H

#include <string.h>

#define DELAY_CMD                    20 
#define CMD_SUCCESS                  0x00
#define READ_DEVICE_MODE             0x02
#define READ_OUTPUT_FIFO             0x12
#define STATUS_BIT                   0  

#define CALIBVECTOR_SIZE  827

typedef struct{

  uint8_t bp_status;
  uint8_t progress;
  uint8_t sys;
  uint8_t dia;
  uint16_t spo2;
  uint16_t ir_raw;
  uint16_t red_raw;
  uint16_t column_addr;
  uint16_t hr;

}sensorhubData;

typedef struct
{
    uint8_t i2c_addr;
} max32664_i2c_dev_t;

typedef struct{

  uint8_t ResetPin;
  uint8_t mfioPin;
  uint8_t calibValSys[3];
  uint8_t calibValDia[3];

  float spo2CalibCoefA; 
  float spo2CalibCoefB; 
  float spo2CalibCoefC;

}algomodeInitialiser;

void max32664_init(void);
bool max32644_config_algo_in_estimation_mode(void);
uint8_t max32664_read_samples(sensorhubData * max32644_output);
bool max32664_start_bpt_calibration(sensorhubData *max32664_output);
void max32664_load_algorithm_parameters(algomodeInitialiser * algoParameters);
uint8_t max32664_hub_begin(uint32_t mfio_pin, uint32_t reset_pin);
uint8_t max32664_read_byte(uint8_t data1, uint8_t data2);

#endif // MAX32664_H