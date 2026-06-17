/**
 * \file        sock.h
 *
 * \brief       socket operation header file.
 *
 * \author	$Author: 
 *
 * Revision:    
 * Created on:  
 *
 * <br>=====================================================<br>
 * <b>Copyright 2020 by Veoneer India Pvt Ltd.</b>
 *
 *  All rights reserved. Property of Veoneer India Pvt Ltd.<br>
 *  Restricted rights to use, duplicate or disclose of this code<br>
 *  are granted through contract.
 * <br>=====================================================<br>
 */

#ifndef SOCK_H_
#define SOCK_H_


#ifdef	__cplusplus
extern "C" {
#endif

/*==================[inclusions]============================================*/
/*LDRA_INSPECTED 130 S*/
#include <stdio.h>
#include <string.h>
#include <unistd.h>
#include <stdlib.h>
#include <stdint.h>
#include <errno.h>
#include <sys/types.h>
#include <sys/socket.h>
#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/types.h>
//#include "common.h"

/*==================[external constants]====================================*/
/*==================[macros]================================================*/
/*==================[type definitions]======================================*/
/*
typedef float float32_t;
typedef double float64_t;
*/
/*Socket data structures*/
/*
typedef struct sockaddr SOCKADDR;
typedef struct sockaddr_in SOCKADDR_IN;
typedef uint32_t SOCKET;
*/
/*Socket Configuration Structure */
/* 
typedef struct
{
	SOCKET sock;
	SOCKADDR_IN Client;
	SOCKADDR_IN Server;
	socklen_t slen;
	int32_t portNum;
	int32_t ipAddr; // LDRA_INSPECTED 67 X
}SockCfg;
*/

/*==================[external function declarations]========================*/
/*LDRA_INSPECTED 67 X*/

/*==================[external data]=========================================*/

#ifdef	__cplusplus
}
#endif


#endif /* SOCK_H_ */
/*==================[end of file]===========================================*/



