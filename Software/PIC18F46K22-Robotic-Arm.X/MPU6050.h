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
 * File:   MPU6050.h
 * Author: josea
 * Comments:
 * Revision history: 
 */


#ifndef MPU6050_H
#define MPU6050_H

#include <stdint.h>
#include <stdbool.h>
#include "I2C_Driver.h"

/* Direcciones I2C segun AD0. */
#define MPU6050_ADDRESS_AD0_LOW       0x68
#define MPU6050_ADDRESS_AD0_HIGH      0x69

/* Identificadores WHO_AM_I. */
#define MPU6050_WHO_AM_I              0x68
#define MPU6500_WHO_AM_I              0x70

/* Registros compartidos por ambos sensores. */
#define MPU6050_REG_SMPLRT_DIV        0x19
#define MPU6050_REG_CONFIG            0x1A
#define MPU6050_REG_GYRO_CONFIG       0x1B
#define MPU6050_REG_ACCEL_CONFIG      0x1C
#define MPU6050_REG_ACCEL_XOUT_H      0x3B
#define MPU6050_REG_PWR_MGMT_1        0x6B
#define MPU6050_REG_WHO_AM_I          0x75

/* Registro adicional del MPU6500. */
#define MPU6500_REG_ACCEL_CONFIG2     0x1D

/* Modelo identificado. */
typedef enum
{
    MPU_MODEL_UNKNOWN = 0,
    MPU_MODEL_6050,
    MPU_MODEL_6500
} MPU_Model_t;

/* Datos sin procesar de los sensores. */
typedef struct
{
    int16_t accelX;
    int16_t accelY;
    int16_t accelZ;
    int16_t temperature;
    int16_t gyroX;
    int16_t gyroY;
    int16_t gyroZ;
} MPU6050_RawData_t;

/* Lee el identificador WHO_AM_I. */
bool MPU6050_ReadWhoAmI(uint8_t deviceAddress, uint8_t *whoAmI);

/* Identifica el modelo a partir de WHO_AM_I. */
MPU_Model_t MPU6050_GetModel(uint8_t whoAmI);

/* Busca un sensor en las direcciones 0x68 y 0x69. */
bool MPU6050_Detect(uint8_t *addressFound, uint8_t *whoAmI);

/* Inicializa automaticamente segun el modelo detectado. */
bool MPU6050_Initialize(uint8_t deviceAddress);

/* Lee los 14 bytes de acelerometro, temperatura y giroscopio. */
bool MPU6050_ReadRawData(uint8_t deviceAddress, MPU6050_RawData_t *data);

#endif
