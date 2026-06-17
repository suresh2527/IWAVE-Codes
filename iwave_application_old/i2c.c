/*
 * i2c.c
 *
 *  Created on: July 03, 2024
 *      Author: srinivasa.santosh
 */

#include "i2c.h"

I2C_fd_st i2c_obj;

/*****************************************************************************
  FUNCTION NAME: i2c_Init
PURPOSE: This function will opens the i2c port.
RETURN VALUE:        - returns success or failure of initialization of uart port
INPUT PARAMETERS:    - i2c_obj
OUTPUT PARAMETERS:   -
ORIGINATOR:          - 
DATE OF CREATION:    - 
 *****************************************************************************/
int32_t i2c_Init(I2C_fd_st* i2c_obj)
{
  int32_t i32_ret = (int32_t)I2C_OK;

  //Need to fill the proper device name /dev/i2c-X
  i2c_obj->i2c_port_fd = open("/dev/i2c-",O_RDWR);

  if (i2c_obj->i2c_port_fd < ZERO)
  {
    printf("error opening port %d\n", (int32_t)I2C_ERROR);
    i32_ret = (int32_t)I2C_ERROR;
  }
  else
  {
    printf("success open port %d\n", (int32_t)I2C_OK);
  }

  return i32_ret;

}

/*****************************************************************************
  FUNCTION NAME: i2c_set_slave_add
PURPOSE: This function will opens the i2c port.
RETURN VALUE:        - returns success or failure of initialization of uart port
INPUT PARAMETERS:    - i2c_obj
OUTPUT PARAMETERS:   -
ORIGINATOR:          -
DATE OF CREATION:    -
 *****************************************************************************/
int32_t i2c_set_slave_add(I2C_fd_st* i2c_obj, uint8_t u8_slave_address)
{
  int32_t i32_ret = ZERO;

  //Write the slave address
  i32_ret = ioctl(i2c_obj->i2c_port_fd, I2C_SLAVE_FORCE, u8_slave_address);

  if (i32_ret < ZERO)
  {
    printf("error setting slave address %d\n", (int32_t)I2C_ERROR);
    i32_ret = (int32_t)I2C_ERROR;
  }
  else
  {
    printf("success open port %d\n", (int32_t)I2C_OK);
  }

  return i32_ret;

}

/*****************************************************************************
  FUNCTION NAME: i2c_data_read
PURPOSE: This function will opens the i2c port.
RETURN VALUE:        - returns success or failure of initialization of uart port
INPUT PARAMETERS:    - i2c_obj
OUTPUT PARAMETERS:   -
ORIGINATOR:          -
DATE OF CREATION:    -
 *****************************************************************************/
int32_t i2c_data_read(I2C_fd_st* i2c_obj, uint8_t u8_slave_address, uint8_t reg_address, uint8_t* u8_data, uint8_t u8_size)
{
  int32_t i32_ret = (int32_t)I2C_OK;

  int32_t i32_cnt_read = 0;
  int32_t i32_cnt_written = 0;

  //Write the slave address
  i32_ret = ioctl(i2c_obj->i2c_port_fd, I2C_SLAVE_FORCE, u8_slave_address);
  if (i32_ret < ZERO)
  {
    printf("error setting slave address %d\n", (int32_t)I2C_ERROR);
    i2c_close(i2c_obj);
    i32_ret = (int32_t)I2C_ERROR;
  }
  else
  {
    printf("success open port %d\n", (int32_t)I2C_OK);
  }

  //Write the register address
  i32_cnt_written = write(i2c_obj->i2c_port_fd, &reg_address, sizeof(uint8_t));
  if (i32_cnt_written != sizeof(uint8_t))
  {
    printf("error writing data %d\n", (int32_t)I2C_ERROR);
    i2c_close(i2c_obj);
    i32_ret = (int32_t)I2C_ERROR;
  }
  else
  {
    printf("write success %d\n", (int32_t)I2C_OK);
    i32_ret = i32_cnt_written;
  }

  //Read data
  i32_cnt_read = read(i2c_obj->i2c_port_fd, u8_data, u8_size);
  if (i32_cnt_read != u8_size)
  {
    printf("error reading data %d\n", (int32_t)I2C_ERROR);
    i2c_close(i2c_obj);
    i32_ret = (int32_t)I2C_ERROR;
  }
  else
  {
    printf("write success %d\n", (int32_t)I2C_OK);
    i32_ret = i32_cnt_written;
  }

  return i32_ret;

}

/*****************************************************************************
  FUNCTION NAME: i2c_data_write
PURPOSE: This function will opens the i2c port.
RETURN VALUE:        - returns success or failure of initialization of uart port
INPUT PARAMETERS:    - i2c_obj
OUTPUT PARAMETERS:   -
ORIGINATOR:          -
DATE OF CREATION:    -
 *****************************************************************************/
int32_t i2c_data_write(I2C_fd_st* i2c_obj, uint8_t u8_slave_address, uint8_t reg_address, uint8_t* u8_data, uint8_t u8_size)
{
  int32_t i32_ret = (int32_t)I2C_OK;

  /*
     uint8_t u8_write_buff[] = { 0x00 };
  //Register address to 0th location
  u8_write_buff[0] = reg_address;
  memcpy(&u8_write_buff[1], u8_data, u8_size);

   */

  int32_t i32_cnt_written = 0;

  //Write the slave address
  i32_ret = ioctl(i2c_obj->i2c_port_fd, I2C_SLAVE_FORCE, u8_slave_address);
  if (i32_ret < ZERO)
  {
    printf("error setting slave address %d\n", (int32_t)I2C_ERROR);
    i2c_close(i2c_obj);
    i32_ret = (int32_t)I2C_ERROR;
  }
  else
  {
    printf("success open port %d\n", (int32_t)I2C_OK);
  }

  //Write the register address
  i32_cnt_written = write(i2c_obj->i2c_port_fd, &reg_address, sizeof(uint8_t));
  if (i32_cnt_written != sizeof(uint8_t))
  {
    printf("error writing data %d\n", (int32_t)I2C_ERROR);
    i2c_close(i2c_obj);
    i32_ret = (int32_t)I2C_ERROR;
  }
  else
  {
    printf("write success %d\n", (int32_t)I2C_OK);
    i32_ret = i32_cnt_written;
  }

  //Write data
  i32_cnt_written = write(i2c_obj->i2c_port_fd, u8_data, u8_size);
  if (i32_cnt_written != u8_size)
  {
    printf("error writing data %d\n", (int32_t)I2C_ERROR);
    i2c_close(i2c_obj);
    i32_ret = (int32_t)I2C_ERROR;
  }
  else
  {
    printf("write success %d\n", (int32_t)I2C_OK);
    i32_ret = i32_cnt_written;
  }

  return i32_ret;
}

/*****************************************************************************
  FUNCTION NAME: i2c_close
PURPOSE: This function will opens the i2c port.
RETURN VALUE:        - returns success or failure of initialization of uart port
INPUT PARAMETERS:    - i2c_obj
OUTPUT PARAMETERS:   -
ORIGINATOR:          -
DATE OF CREATION:    -
 *****************************************************************************/
void i2c_close(I2C_fd_st* i2c_obj)
{
  int32_t i32_ret = (int32_t)I2C_OK;

  i32_ret = close(i2c_obj->i2c_port_fd);

  if (i32_ret == (int32_t)I2C_OK)
  {
    printf("success close port %d\n", (int32_t)I2C_OK);
  }
  else
  {
    printf("error opening port %d\n", (int32_t)I2C_ERROR);
  }
}

/*****************************************************************************
  FUNCTION NAME: i2c_get_fd
PURPOSE: This function will opens the i2c port.
RETURN VALUE:        - returns success or failure of initialization of uart port
INPUT PARAMETERS:    - i2c_obj
OUTPUT PARAMETERS:   -
ORIGINATOR:          -
DATE OF CREATION:    -
 *****************************************************************************/
int32_t i2c_get_fd(void)
{
  return (i2c_obj.i2c_port_fd);
}
