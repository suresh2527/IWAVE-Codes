/*
 * gpio_pincfg.h
 *
 *  Created on: Aug 22, 2024
 *      Author: srinivasa.santosh
 */


#include <stdio.h>
#include <stdlib.h>
#include <fcntl.h>
#include <stdint.h>

/************************************************************************/
typedef enum
{
	GPIO_OK = 0,                      	/* Successful. */
	GPIO_ERROR = -1,                  	/* Unspecified internal error. */
	GPIO_SHUT = -2,
} GPIO_Error_Codes;

//todo delete this file
/*   */
typedef struct GpioInitstruct {
	char direction_path[100];
	char value_path[100];
	int32_t i32_value_fd;
	int32_t i32_direction_fd;
	int32_t PIN_Num;
	/* This field is not used ; TODO let us decide later :AB */
	char Direction[4];
} GpioInitstruct;

/*****************************************************************/
