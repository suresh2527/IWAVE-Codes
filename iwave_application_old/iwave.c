/*
 *  Veoneer
 */
#include <stdio.h>
#include <unistd.h>
#include <stdint.h>
#include <string.h>
#include <stdbool.h>
#include <stdlib.h>
#include <semaphore.h>
#include "common.h"
#include "sd.h"
#include "adc.h"
#include "Eth_testerapp.h"
#include "sdcard.h"
#include "gpio.h"
#include "uart.h"
#include "tpscalibration.h"
#include "diag_app.h"

/* xylon stuff  */
int xylon_init(int argc, char *argv[]);
int xylon_deinit();

//char * argv1[] = { "/run/media/mmcblk0p1/user_config_vip_ppi_iwave.json",NULL};
char * argv4[] = { "/run/media/mmcblk0p1/user_config_framebuf_iwave.json",NULL};
/* xylon stuff  */


static sem_t sem0;
extern int flag ;

int main(int argc, char *argv[])
{
  int retval = 0;

  printf("Hello !! Magna Application for GM VIP NEW !!!! \n");
  gpioInit();
  retval = adc_system_init();
  if (retval != 0)
  {
     printf("adc_system_init failed rc=%d\n", retval);
     return 1;
  }

  printf("INAs initialzation status is %s !! \n", ( ( retval == 0 )?  "Success" : "Failed" ));
  Gpio_ReadIP();
  sem_init(&sem0, 0, 0);
  eth_health_set_sem(&sem0);

  tEth_Init();
  Sdhndlr_Init();
  read_diag_variables();
  retval = Uart_intersocinit();
  retval = xylon_init(2,argv4);
  
  /* software rework for pdb line as it was going low after IGN Switch Enable line made high  */
  Gpio_SetPinValue(OUT_CHIP, 1, e_Gpio_Posn_5); // PDB

  ads_tps_controller_run();
  Measure_sleep_offset();
  int nestid_val;
  nestid_val = gpio_read_nest_id();
  printf("nest id address : %d\n",nestid_val);

  while(1)
  {
     
      sem_wait(&sem0);

  }
  return 0;
}

