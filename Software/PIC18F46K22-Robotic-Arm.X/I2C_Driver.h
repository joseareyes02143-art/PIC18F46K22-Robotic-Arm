/* Microchip Technology Inc. and its subsidiaries.  You may use this software 
 * and any derivatives exclusively with Microchip products. 
 * 
 * THIS SOFTWARE IS SUPPLIED BY MICROCHIP "AS IS".  NO WARRANTIES, WHETHER 
 * EXPRESS, IMPLIED OR STATUTORY, APPLY TO THIS SOFTWARE, INCLUDING ANY IMPLIED 
 * WARRANTIES OF NON-INFRINGEMENT, MERCHANTABILITY, AND FITNESS FOR A 
 * PARTICULAR PURPOSE, OR ITS INTERACTION WITH MICROCHIP PRODUCTS, COMBINATION 
 * WITH ANY OTHER PRODUCTS, OR USE IN ANY APPLICATION. 
 *
 * IN NO EVENT WILL MICROCHIP BE LIABLE FOR ANY INDIRECT, SPECIAL, PUNITIVE, 
 * INCIDENTAL OR CONSEQUENTIAL LOSS, DAMAGE, COST OR EXPENSE OF ANY KIND 
 * WHATSOEVER RELATED TO THE SOFTWARE, HOWEVER CAUSED, EVEN IF MICROCHIP HAS 
 * BEEN ADVISED OF THE POSSIBILITY OR THE DAMAGES ARE FORESEEABLE.  TO THE 
 * FULLEST EXTENT ALLOWED BY LAW, MICROCHIP'S TOTAL LIABILITY ON ALL CLAIMS 
 * IN ANY WAY RELATED TO THIS SOFTWARE WILL NOT EXCEED THE AMOUNT OF FEES, IF 
 * ANY, THAT YOU HAVE PAID DIRECTLY TO MICROCHIP FOR THIS SOFTWARE.
 *
 * MICROCHIP PROVIDES THIS SOFTWARE CONDITIONALLY UPON YOUR ACCEPTANCE OF THESE 
 * TERMS. 
 */

/* 
 * File:   I2C_Driver.h
 * Author: josea
 * Comments:
 * Revision history: 
 */

#ifndef I2C_DRIVER_H
#define I2C_DRIVER_H

#include <xc.h>
#include <stdint.h>
#include <stdbool.h>

/*
 * Controlador I2C propio para MSSP1 del PIC18F46K22.
 * FOSC = 8 MHz, SCL = 100 kHz.
 *
 * SYSTEM_Initialize() debe ejecutarse antes de I2C_Driver_Initialize().
 * El controlador utiliza los registros MSSP1 directamente y no utiliza
 * la maquina de estados I2C1_Master de MCC.
 */

typedef enum
{
    I2C_STATUS_OK = 0,
    I2C_STATUS_NACK,
    I2C_STATUS_TIMEOUT,
    I2C_STATUS_INVALID_PARAMETER,
    I2C_STATUS_BUS_ERROR
} I2C_Status_t;

I2C_Status_t I2C_Driver_Initialize(void);

I2C_Status_t I2C_WriteRegister(uint8_t deviceAddress,
                              uint8_t registerAddress,
                              uint8_t data);

I2C_Status_t I2C_ReadRegister(uint8_t deviceAddress,
                              uint8_t registerAddress,
                              uint8_t *data);

I2C_Status_t I2C_ReadRegisters(uint8_t deviceAddress,
                               uint8_t firstRegister,
                               uint8_t length,
                               uint8_t *data);

#endif
