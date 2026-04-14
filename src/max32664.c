#include <zephyr/drivers/i2c.h>
#include <zephyr/device.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/drivers/gpio.h>

#include "max32664.h"

LOG_MODULE_REGISTER(MAX32664, LOG_LEVEL_DBG);

#define MAX32664_I2C_ADDR 	0x55


#define I2C0_NODE  DT_NODELABEL(mysensor)

static const struct i2c_dt_spec dev_i2c = I2C_DT_SPEC_GET(I2C0_NODE);
const struct device *gpio_dev = DEVICE_DT_GET(DT_NODELABEL(gpio0));


static uint8_t calibValSys[3];
static uint8_t calibValDia[3];

static float spo2CalibCoefA; 
static float spo2CalibCoefB; 
static float spo2CalibCoefC;

static uint8_t calibVector[CALIBVECTOR_SIZE] = {0x50, 0x04, 0x03, 0, 0, 175, 63, 3, 33, 75, 0, 0, 0, 0, 15, 198, 2, 100, 3,       //calib vector sample
                                                32, 0, 0, 3, 207, 0, 4, 0, 3, 175, 170, 3, 33, 134, 0, 0, 0, 0, 15, 199, 2, 
                                                100, 3, 32, 0, 0, 3, 207, 0, 4, 0, 3, 176, 22, 3, 33, 165, 0, 0, 0, 0, 15,
                                                200, 2, 100, 3, 32, 0, 0, 3, 207, 0, 4, 0, 3, 176, 102, 3, 33, 203, 0, 0, 0,
                                                0, 15, 201, 2, 100, 3, 32, 0, 0, 3, 207, 0, 4, 0, 3, 176, 178, 3, 33, 236,
                                                0, 0, 0, 0, 15, 202, 2, 100, 3, 32, 0, 0, 3, 207, 0, 4, 0, 3, 176, 255, 3, 34,
                                                16, 0, 0, 0, 0, 15, 203, 2, 100, 3, 32, 0, 0, 3, 207, 0, 4, 0, 3, 177, 64, 3, 
                                                34, 41, 0, 0, 0, 0, 15, 204, 2, 100, 3, 32, 0, 0, 3, 207, 0, 4, 0, 3, 177, 130, 
                                                3, 34, 76, 0, 0, 0, 0, 15, 205, 2, 100, 3, 32, 0, 0, 3, 207, 0, 4, 0, 3, 177, 
                                                189, 3, 34, 90, 0, 0, 0, 0, 15, 206, 2, 100, 3, 32, 0, 0, 3, 207, 0, 4, 0, 3, 
                                                177, 248, 3, 34, 120, 0, 0, 0, 0, 15, 207, 2, 100, 3, 32, 0, 0, 3, 207, 0, 4, 
                                                0, 3, 178, 69, 3, 34, 137, 0, 0, 0, 0, 15, 208, 2, 100, 3, 32, 0, 0, 3, 0, 0, 
                                                175, 63, 3, 33, 75, 0, 0, 0, 0, 15, 198, 2, 100, 3, 32, 0, 0, 3, 207, 0, 4, 0, 
                                                3, 175, 170, 3, 33, 134, 0, 0, 0, 0, 15, 199, 2, 100, 3, 32, 0, 0, 3, 207, 0, 
                                                4, 0, 3, 176, 22, 3, 33, 165, 0, 0, 0, 0, 15, 200, 2, 100, 3, 32, 0, 0, 3, 207,
                                                0, 4, 0, 3, 176, 102, 3, 33, 203, 0, 0, 0, 0, 15, 201, 2, 100, 3, 32, 0, 0, 3, 
                                                207, 0, 4, 0, 3, 176, 178, 3, 33, 236, 0, 0, 0, 0, 15, 202, 2, 100, 3, 32, 0, 
                                                0, 3, 207, 0, 4, 0, 3, 176, 255, 3, 34, 16, 0, 0, 0, 0, 15, 203, 2, 100, 3, 32,
                                                0, 0, 3, 207, 0, 4, 0, 3, 177, 64, 3, 34, 41, 0, 0, 0, 0, 15, 204, 2, 100, 3,
                                                32, 0, 0, 3, 207, 0, 4, 0, 3, 177, 130, 3, 34, 76, 0, 0, 0, 0, 15, 205, 2, 100,
                                                3, 32, 0, 0, 3, 207, 0, 4, 0, 3, 177, 189, 3, 34, 90, 0, 0, 0, 0, 15, 206, 2,
                                                100, 3, 32, 0, 0, 3, 207, 0, 4, 0, 3, 177, 248, 3, 34, 120, 0, 0, 0, 0, 15, 207,
                                                2, 100, 3, 32, 0, 0, 3, 207, 0, 4, 0, 3, 178, 69, 3, 34, 137, 0, 0, 0, 0, 15,
                                                208, 2, 100, 3, 32, 0, 0, 3, 0, 0, 175, 63, 3, 33, 75, 0, 0, 0, 0, 15, 198, 2,
                                                100, 3, 32, 0, 0, 3, 207, 0, 4, 0, 3, 175, 170, 3, 33, 134, 0, 0, 0, 0, 15,
                                                199, 2, 100, 3, 32, 0, 0, 3, 207, 0, 4, 0, 3, 176, 22, 3, 33, 165, 0, 0, 0, 0,
                                                15, 200, 2, 100, 3, 32, 0, 0, 3, 207, 0, 4, 0, 3, 176, 102, 3, 33, 203, 0, 0,
                                                0, 0, 15, 201, 2, 100, 3, 32, 0, 0, 3, 207, 0, 4, 0, 3, 176, 178, 3, 33, 236,
                                                0, 0, 0, 0, 15, 202, 2, 100, 3, 32, 0, 0, 3, 207, 0, 4, 0, 3, 176, 255, 3, 34,
                                                16, 0, 0, 0, 0, 15, 203, 2, 100, 3, 32, 0, 0, 3, 207, 0, 4, 0, 3, 177, 64, 3,
                                                34, 41, 0, 0, 0, 0, 15, 204, 2, 100, 3, 32, 0, 0, 3, 207, 0, 4, 0, 3, 177,
                                                130, 3, 34, 76, 0, 0, 0, 0, 15, 205, 2, 100, 3, 32, 0, 0, 3, 207, 0, 4, 0, 3,
                                                177, 189, 3, 34, 90, 0, 0, 0, 0, 15, 206, 2, 100, 3, 32, 0, 0, 3, 207, 0, 4,
                                                0, 3, 177, 248, 3, 34, 120, 0, 0, 0, 0, 15, 207, 2, 100, 3, 32, 0, 0, 3, 207,
                                                0, 4, 0, 3, 178, 69, 3, 34, 137, 0, 0, 0, 0, 15, 208, 2, 100, 3, 32, 0, 0, 3,
                                                0, 0, 175, 63, 3, 33, 75, 0, 0, 0, 0, 15, 198, 2, 100, 3, 32, 0, 0, 3, 207, 0,
                                                4, 0, 3, 175, 170, 3, 33, 134, 0, 0, 0, 0, 15, 199, 2, 100, 3, 32, 0, 0, 3,
                                                207, 0, 4, 0, 3, 176, 22, 3, 33, 165, 0, 0, 0, 0, 15, 200, 2, 100, 3, 32, 0,
                                                0, 3, 207, 0, 4, 0, 3, 176, 102, 3};

bool max32664_read_sensor_hub_version(void)
{
    uint8_t cmd[2] = {0xFF, 0x03}; //writing ff to 0x33 register
    uint8_t readBuff[4] = {0};

    int err = i2c_write_dt(&dev_i2c, cmd, sizeof(cmd));
    if (err != 0) 
    {
        LOG_ERR("Failed to write to I2C device address %x at reg. %x \n\r", dev_i2c.addr,cmd[0]);
        return false;
    }

    err = i2c_read_dt(&dev_i2c, readBuff, sizeof(readBuff));
    if (err != 0) {
        LOG_ERR("Failed to read from I2C device address %x \n\r", dev_i2c.addr);
        return false;
    }

    if (readBuff[STATUS_BIT] != 0) {
        LOG_ERR("SENSOR: Read algorithm version failed (status: %d)\n", readBuff[0]);
        return false;
    }

    LOG_INF("SENSOR: Hub Version: %d.%d.%d", readBuff[1], readBuff[2], readBuff[3]);

    return true;

}

uint8_t max32664_hub_begin(uint32_t mfio_pin, uint32_t reset_pin)
{
    gpio_pin_configure(gpio_dev, mfio_pin, GPIO_OUTPUT);
    gpio_pin_configure(gpio_dev, reset_pin, GPIO_OUTPUT);

    gpio_pin_set(gpio_dev, mfio_pin, 1);
    gpio_pin_set(gpio_dev, reset_pin, 0);
    k_sleep(K_MSEC(100));
    gpio_pin_set(gpio_dev, reset_pin, 1);
    k_sleep(K_MSEC(1000));
    gpio_pin_configure(gpio_dev, mfio_pin, GPIO_INPUT);

    max32664_read_sensor_hub_version();
    uint8_t response_byte = max32664_read_byte(READ_DEVICE_MODE, 0x00);

    return response_byte;
}

uint8_t max32664_read_byte(uint8_t data1, uint8_t data2)
{
    uint8_t cmd[2] = {data1, data2};
    uint8_t readBuff[2] = {0};

    int err = i2c_write_dt(&dev_i2c, cmd, sizeof(cmd));
    if (err != 0) {
        LOG_ERR("MAX32664: I2C write failed: %d", err);
        return 0xFF;
    }

    k_sleep(K_MSEC(DELAY_CMD));

    err = i2c_read_dt(&dev_i2c, readBuff, sizeof(readBuff));
    if (err != 0) {
        LOG_ERR("MAX32664: I2C read failed: %d", err);
        return 0xFF;
    }

    if (readBuff[STATUS_BIT] != 0) {
        LOG_ERR(" Sensor returned error while reading (status: %d)", readBuff[STATUS_BIT]);
        return readBuff[STATUS_BIT];
    }

    return readBuff[1];
}

bool max32664_read_multiple_bytes(uint8_t data1, uint8_t data2,uint8_t *readBuff,uint8_t readLen)
{
    uint8_t cmd[2] = {data1, data2}; //0x12, 0x01 for reading from output fifo
    uint8_t tempBuff[1 + readLen];

    int err = i2c_write_read_dt(&dev_i2c, cmd, sizeof(cmd), tempBuff, sizeof(tempBuff));
    if (err != 0) 
    {
        LOG_ERR("MAX32664: I2C write_read failed: %d", err);
        return false;
    }

    // k_sleep(K_MSEC(DELAY_CMD));

    // err = i2c_read_dt(&dev_i2c, tempBuff, sizeof(tempBuff));
    // if (err != 0) {
    //     LOG_ERR("MAX32664: I2C read failed: %d", err);
    //     return false;
    // }
    // LOG_INF("MAX32664: Read multiple bytes cmd returned status: %d , %d", tempBuff[STATUS_BIT], tempBuff[1]);


    if (tempBuff[STATUS_BIT] != 0) {
        LOG_ERR("MAX32664: Sensor returned error  (status: %d)", tempBuff[STATUS_BIT]);
        return false;
    }

    memcpy(readBuff, &tempBuff[1], readLen);
    return true;
}

static uint8_t max32664_read_num_samples(void)
{
    uint8_t cmd[2] = {READ_OUTPUT_FIFO, 0x00};
    uint8_t readBuff[2] = {0};

    int err = i2c_write_read_dt(&dev_i2c, cmd, sizeof(cmd), readBuff, sizeof(readBuff));
    if (err != 0) 
    {
        LOG_ERR("MAX32664: I2C write_read failed: %d", err);
        return 0;
    }

    // k_sleep(K_MSEC(DELAY_CMD));

    // err = i2c_read_dt(&dev_i2c, readBuff, sizeof(readBuff));
    // if (err != 0) {
    //     LOG_ERR("MAX32664: I2C read failed: %d", err);
    //     return 0;
    // }

    if (readBuff[STATUS_BIT] != 0) {
        LOG_ERR("MAX32664: Read num of samples cmd failed, status code: %d", readBuff[STATUS_BIT]);
        return 0;
    }

    return readBuff[1];
}

void max32664_load_algorithm_parameters(algomodeInitialiser * algoParameters)
{
  memcpy(calibValSys, &algoParameters->calibValSys[0], 3);
  memcpy(calibValDia, &algoParameters->calibValDia[0], 3);

  spo2CalibCoefA = algoParameters->spo2CalibCoefA;
  spo2CalibCoefB = algoParameters->spo2CalibCoefB;
  spo2CalibCoefC = algoParameters->spo2CalibCoefC;
}

static bool max32664_enter_app_mode(void)
{
  uint8_t cmd[3] = {0x01, 0x00, 0x00};
  int ret = i2c_write_dt(&dev_i2c, cmd, sizeof(cmd));
  k_sleep(K_MSEC(DELAY_CMD));
  if (ret != 0)
  {
    // failed to enter app mode
    LOG_ERR("MAX32664: failed to enter app mode !!!");
    return false;
  }
  
  return true;
}

static int max32664_set_date_time(void)
{
  uint8_t wrBuffer[11]= {0x50, 0x04, 0x04, 0x5c, 0xc2, 0x02, 0x00, 0xe0, 0x7f, 0x02, 0x00};

  int ret = i2c_write_dt(&dev_i2c, wrBuffer, sizeof(wrBuffer));

  return ret;
}

static int max32664_load_sys_calibration_values(void)
{

  uint8_t wrBuffer[6]= {0x50, 0x04, 0x01};
  memcpy(&wrBuffer[3], calibValSys, 3);

  int ret = i2c_write_dt(&dev_i2c, wrBuffer, sizeof(wrBuffer));

  return ret;
}

static int max32664_load_diastolic_calibration_values(void)
{

  uint8_t wrBuffer[6]= {0x50, 0x04, 0x02};
  memcpy(&wrBuffer[3], calibValDia, 3);

  int ret = i2c_write_dt(&dev_i2c, wrBuffer, sizeof(wrBuffer));

  return ret;
}

static uint8_t max32664_read_calib_samples(void){

  uint8_t data[2] = {0x00, 0x00};

  int ret = i2c_write_dt(&dev_i2c, data, sizeof(data));
  if (ret != 0)
  {
    LOG_ERR("MAX32664: failed to read status, could not read samples !!!");
    return 0;
  }

  static const uint8_t readLen = 23;
  uint8_t readBuff[readLen];
  memset(readBuff,0,sizeof(readBuff));

  //Read number of samples available in the fifo. function returns 0 if command fails or no new samples available
  uint8_t numSamples = max32664_read_num_samples();
  if(numSamples == 0)
  {
    LOG_DBG("MAX32664: No samples available");
    return 0;
  }
  else
  {
    // ESP_LOGI(TAG, "num samples: %d",numSamples);
  }

  for (size_t i = 0; i < numSamples; i++) 
  {   
    max32664_read_multiple_bytes(READ_OUTPUT_FIFO, 0x01, readBuff, readLen);
    k_sleep(K_MSEC(10));
  }

  k_sleep(K_MSEC(10));
  LOG_INF("MAX32664: progress(%%) =  %d",readBuff[13]);
  
  return readBuff[12];
}

bool max32664_start_bpt_calibration(sensorhubData *max32664_output)
{
    max32664_enter_app_mode(); // sends commands and enters app mode

    int ret = max32664_set_date_time();
    if(ret != 0)
    {
        LOG_ERR("MAX32664: failed setdate cmd");
    }
    k_sleep(K_MSEC(30));


    ret = max32664_load_sys_calibration_values();
    if(ret != 0)
    {
        LOG_ERR("MAX32664: failed loadSysCalibrationValues");
        return false;
    }
    k_sleep(K_MSEC(30));


    ret = max32664_load_diastolic_calibration_values();
    if(ret != 0)
    {
        LOG_ERR("MAX32664: failed loadDiastolicCalibrationValues");
        return false;
    }
    k_sleep(K_MSEC(30));


    //enable algorithm in ppg and algo mode
    uint8_t data[3] = {0x10, 0x00, 0x03};
    ret = i2c_write_dt(&dev_i2c, data, sizeof(data));
    if (ret != 0)
    {
        LOG_ERR("MAX32664: failed to enable algorithm");
        return false;
    }
    k_sleep(K_MSEC(30));


    //set Interrupt Threshold
    data[0] = 0x10;
    data[1] = 0x01;
    data[2] = 0x0f;
    ret = i2c_write_dt(&dev_i2c, data, sizeof(data));
    if (ret != 0)
    {
        LOG_ERR("MAX32664: failed to set Interrupt Threshold");
        return false;
    }
    k_sleep(K_MSEC(30));


    //enable afe
    data[0] = 0x44;
    data[1] = 0x03;
    data[2] = 0x01;
    ret = i2c_write_dt(&dev_i2c, data, sizeof(data));
    if (ret != 0)
    {
        LOG_ERR("MAX32664: failed to enable afe");
        return false;
    }
    k_sleep(K_MSEC(30));


    //enable BPT algo in calibration mode
    data[0] = 0x52;
    data[1] = 0x04;
    data[2] = 0x01;
    ret = i2c_write_dt(&dev_i2c, data, sizeof(data));
    if (ret != 0)
    {
        LOG_ERR("MAX32664: failed to  enable BPT algo");
        return false;
    }


    LOG_INF("MAX32664: Please keep your finger on sensor untill progress reach 100%%");
    k_sleep(K_MSEC(120));

    uint8_t bpStatus = max32664_read_calib_samples();
    bool cmdStatus = true;
    while(bpStatus != 2 && (max32664_output->progress != 100) ){ //bpStatus, 0x02 == success

        bpStatus = max32664_read_calib_samples();
        k_sleep(K_MSEC(2000));

        if(bpStatus == 05)
        {
            LOG_ERR("MAX32664: calibration failed");
            cmdStatus = false;
            break;
        }
    }

    LOG_INF("MAX32664: completed calibration");
    if (cmdStatus)
    {
        //readCalibrationVector();
        k_sleep(K_MSEC(30));
    }
    //vTaskDelay(pdMS_TO_TICKS(1000));
    
    return cmdStatus;
}

static uint16_t max32664_form_hr_data(uint8_t * hrBuff){

  uint16_t tmp_hr = (uint16_t) hrBuff[0];
  tmp_hr = tmp_hr << 8;

  uint16_t hr = (uint16_t) hrBuff[1];
  hr = (tmp_hr | hr);

  return (hr/10);
}

static uint16_t max32664_form_spo2_data(uint8_t * spo2Buff){
    
  uint16_t tmp = (uint16_t) spo2Buff[0];
  tmp = tmp << 8;

  uint16_t spo2 = (uint16_t) spo2Buff[1];
  spo2 = (tmp | spo2);

  return (spo2/10);
}

uint8_t max32664_read_samples(sensorhubData * max32644_output)
{

  uint8_t data[2] = {0x00, 0x00};

  int ret = i2c_write_dt(&dev_i2c, data, sizeof(data));
  if (ret != 0)
  {
    LOG_ERR("MAX32664: failed to read status, could not read samples !!!");
    return 0;
  }

  static const uint8_t readLen = 23;
  uint8_t readBuff[readLen];
  memset(readBuff,0,sizeof(readBuff));

  //Read number of samples available in the fifo. function returns 0 if command fails or no new samples available
  uint8_t numSamples = max32664_read_num_samples();
  if(numSamples == 0)
  {
    // ESP_LOGE(TAG, "No samples available!!!");
    return 0;
  }
  else
  {
    // ESP_LOGI(TAG, "num samples: %d",numSamples);
  }

  for (size_t i = 0; i < numSamples; i++) 
  {   
    max32664_read_multiple_bytes(READ_OUTPUT_FIFO, 0x01, readBuff, readLen);
  }

  max32644_output->sys = readBuff[16];
  max32644_output->dia = readBuff[17];
  max32644_output->hr = max32664_form_hr_data(&readBuff[14]);
  max32644_output->spo2 = max32664_form_spo2_data(&readBuff[18]);
    
  return (numSamples);
}

static bool max32664_load_bpt_calibration_vector(void)
{
    calibVector[0] = 0x50;
    calibVector[1] = 0x04;
    calibVector[2] = 0x03;

    uint8_t maxWrSize = 30;
    uint8_t wrLoopCnt = (CALIBVECTOR_SIZE / maxWrSize);
    uint8_t wrOffset = (CALIBVECTOR_SIZE % maxWrSize);

    for (uint8_t i = 0; i < wrLoopCnt; i++) {
        int err = i2c_write_dt(&dev_i2c,&calibVector[i * maxWrSize], maxWrSize);
        if (err != 0) {
            LOG_ERR("MAX32664: I2C write failed at chunk %d: %d", i, err);
            return false;
        }
        k_sleep(K_MSEC(10));
    }

    if (wrOffset > 0) {
        int err = i2c_write_dt(&dev_i2c, &calibVector[wrLoopCnt * maxWrSize], wrOffset);
        if (err != 0) {
            LOG_ERR("MAX32664: I2C write failed for remaining %d bytes: %d", wrOffset, err);
            return false;
        }
        k_sleep(K_MSEC(10));}

    return true; // All writes succeeded
}


static int max32664_load_spo2_coefficients(void)
{

  uint32_t A = spo2CalibCoefA * 100000 ;
  uint32_t B = spo2CalibCoefB * 100000 ;
  uint32_t C = spo2CalibCoefC * 100000 ;

  //uint8_t wrBuffer[17]= {0x50, 0x04, 0x06, 0x00, 0x02, 0x6f, 0x60, 0xff, 0xcb, 0x1d, 0x12, 0x00, 0xab, 0xf3, 0x7b};
  uint8_t wrBuffer[15] = {0x50, 0x04, 0x06};
  wrBuffer[3] = (A & 0xff000000) >> 24;
  wrBuffer[4] = (A & 0x00ff0000) >> 16;
  wrBuffer[5] = (A & 0x0000ff00) >> 8;
  wrBuffer[6] = (A & 0x000000ff);

  wrBuffer[7] = (B & 0xff000000) >> 24;
  wrBuffer[8] = (B & 0x00ff0000) >> 16;
  wrBuffer[9] = (B & 0x0000ff00) >> 8;
  wrBuffer[10] = (B & 0x000000ff);

  wrBuffer[11] = (C & 0xff000000) >> 24;
  wrBuffer[12] = (C & 0x00ff0000) >> 16;
  wrBuffer[13] = (C & 0x0000ff00) >> 8;
  wrBuffer[14] = (C & 0x000000ff);

  int ret = i2c_write_dt(&dev_i2c, wrBuffer, sizeof(wrBuffer));

  return ret;
}

bool max32644_config_algo_in_estimation_mode(void)
{
    //load BPT calibration vector
    bool status = max32664_load_bpt_calibration_vector();
    if(!status)
    {
        LOG_ERR("MAX32664: BPT calibration vector failed");
        return false;
    }
    k_sleep(K_MSEC(30));

    //set date, time
    int ret = max32664_set_date_time();
    if(ret != 0)
    {
        LOG_ERR("MAX32664: failed setdate cmd");
        return false;
    }
    k_sleep(K_MSEC(30));


    ret = max32664_load_spo2_coefficients();
    if(ret != 0)
    {
        LOG_ERR("MAX32664: spo2 coefficients load failed");
        return false;
    }
    k_sleep(K_MSEC(30));

    // Enable algorithm in PPG and Algo mode
    uint8_t data[3] = {0x10, 0x00, 0x03};
    ret = i2c_write_dt(&dev_i2c, data, sizeof(data));
    if (ret != 0)
    {
        LOG_ERR("MAX32664: Failed to enable algorithm in PPG and Algo mode");
        return false;
    }
    k_sleep(K_MSEC(30));

    // Set Interrupt Threshold
    data[0] = 0x10;
    data[1] = 0x01;
    data[2] = 0x0f;
    ret = i2c_write_dt(&dev_i2c, data, sizeof(data));
    if (ret != 0)
    {
        LOG_ERR("MAX32664: Failed to set Interrupt Threshold");
        return false;
    }
    k_sleep(K_MSEC(30));

    // Enable AGC (Automatic Gain Control)
    data[0] = 0x52;
    data[1] = 0x00;
    data[2] = 0x01;
    ret = i2c_write_dt(&dev_i2c, data, sizeof(data));
    if (ret != 0)
    {
        LOG_ERR("MAX32664: Failed to enable AGC");
        return false;
    }
    k_sleep(K_MSEC(30));

    // Enable AFE (Analog Front-End)
    data[0] = 0x44;
    data[1] = 0x03;
    data[2] = 0x01;
    ret = i2c_write_dt(&dev_i2c, data, sizeof(data));
    if (ret != 0)
    {
        LOG_ERR("MAX32664: Failed to enable AFE");
        return false;
    }
    k_sleep(K_MSEC(30));

    // Enable BPT Algorithm in Estimation Mode
    data[0] = 0x52;
    data[1] = 0x04;
    data[2] = 0x02;
    ret = i2c_write_dt(&dev_i2c, data, sizeof(data));
    if (ret != 0)
    {
        LOG_ERR("MAX32664: Failed to enable BPT Algorithm in Estimation Mode");
        return false;
    }
    k_sleep(K_MSEC(120));

    LOG_INF("MAX32664: Device configured in algorithm mode");
    return true;
}

void max32664_init(void)
{
    if (!device_is_ready(dev_i2c.bus)) 
	{
		LOG_INF("I2C bus %s is not ready!\n\r",dev_i2c.bus->name);
	}
    LOG_INF("I2C Initialised successfully\n");
}