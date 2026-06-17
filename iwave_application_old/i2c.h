/*
 * i2c.h
 *
 *  Created on: July 03, 2024
 *      Author: srinivasa.santosh
 */
#include <fcntl.h>
#include <stdio.h>
#include <stdint.h>
#include <stdio.h>
#include <unistd.h>
#include <stdint.h>
#include <string.h>
#include <stdbool.h>
#include <stdlib.h>
#include <sys/ioctl.h>
#include <linux/i2c-dev.h>
  
/************************** Constant Definitions *****************************/

#define ZERO				0x00
#define I2C_SLAVE_FORCE		0x0706
#define I2C_SLAVE			0x0703    /* Change slave address            */
#define I2C_FUNCS			0x0705    /* Get the adapter functionality */
#define I2C_RDWR			0x0707    /* Combined R/W transfer (one stop only)*/
#define I2C_SLAVE			0x0703 				/* Use this slave address */
#define I2C_SLAVE_FORCE		0x0706 			/* Use this slave address, even if it is already in use by a driver! */
#define I2C_SIZE			0x01


// Confirm the values from HW team for INA VBAT
#define INA_VBAT_ADD				0x10
#define INA_VBAT_CONV_FACTOR		3.125
#define INA_VBAT_MAX_CURRENT		2.5
#define INA_VBAT_R_SHUNT			0.025

// Confirm the values from HW team for INA Sleep
#define INA_SLEEP_ADD				0x12
#define INA_SLEEP_CONV_FACTOR		3.125
#define INA_SLEEP_MAX_CURRENT       2.5
#define INA_SLEEP_R_SHUNT           0.025

//Common INA registers
#define INA_REG_CONFIG           0x00    //Configuration 
#define INA_REG_ADC_CONFIG       0x01    //ADC Configuration 
#define INA_REG_SHUNT_CAL        0x02    //Shunt Calibration 
#define INA_REG_VSHUNT           0x04    //Shunt Voltage Measurement 
#define INA_REG_VBUS             0x05    //Bus Voltage Measurement 
#define INA_REG_DIETEMP          0x06    //Temperature Measurement 
#define INA_REG_CURRENT          0x07    //Current Result 
#define INA_REG_POWER            0x08    //Power Result 
#define INA_REG_DIAG_ALRT        0x0B    //Diagnostic Flags and Alert 
#define INA_REG_SOVL             0x0C    //Shunt       Overvoltage Threshold 
#define INA_REG_SUVL             0x0D    //Shunt       Undervoltage Threshold 
#define INA_REG_BOVL             0x0E    //Bus Overvoltage Threshold 
#define INA_REG_BUVL             0x0F    //Bus Undervoltage Threshold 
#define INA_REG_TEMP_LIMIT       0x10    //Temperature Over-Limit Threshold 
#define INA_REG_PWR_LIMIT        0x11    //Power Over-Limit Threshold 
#define INA_REG_MANUFACTURER_ID  0x3E    //Manufacturer ID 
#define INA_REG_DEVICE_ID        0x3F    //Device ID 



typedef enum{
	I2C_OK    =  0,
	I2C_ERROR = -1,
	I2C_CLOSE = -2,
}I2C_Error_Codes_e;


typedef struct{
	int32_t i2c_port_fd;
}I2C_fd_st;

typedef struct {
	uint8_t *u8_data;
	size_t u8_size;
}I2C_Tx_st;

typedef struct {
	uint8_t *u8_data;
	size_t u8_size;
}I2C_Rx_st;

typedef struct {
	union{
		I2C_Tx_st tx_data;
		I2C_Rx_st rx_data;
	};
}I2C_data_st;


int32_t i2c_Init(I2C_fd_st *i2c_obj);
int32_t i2c_data_read(I2C_fd_st *i2c_obj, uint8_t u8_slave_address, uint8_t reg_address, uint8_t *u8_data, uint8_t u8_size);
int32_t i2c_data_write(I2C_fd_st *i2c_obj, uint8_t u8_slave_address, uint8_t reg_address, uint8_t *u8_data, uint8_t u8_size);
void i2c_close(I2C_fd_st *i2c_obj);
int32_t i2c_set_slave_add(I2C_fd_st* i2c_obj, uint8_t u8_slave_address);
