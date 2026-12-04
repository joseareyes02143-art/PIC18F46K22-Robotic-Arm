/*
 * File:   MPU6050.c
 * Author: josea
 *
 * Created on November 15, 2026, 6:22 PM
 */


#include "MPU6050.h"
#include <xc.h>

#ifndef _XTAL_FREQ
#define _XTAL_FREQ 8000000UL
#endif

static int16_t MPU6050_JoinBytes(uint8_t highByte, uint8_t lowByte)
{
    uint16_t value = ((uint16_t)highByte << 8) | (uint16_t)lowByte;
    return (int16_t)value;
}

bool MPU6050_ReadWhoAmI(uint8_t deviceAddress, uint8_t *whoAmI)
{
    if (whoAmI == 0)
    {
        return false;
    }

    return (I2C_ReadRegister(deviceAddress,
                             MPU6050_REG_WHO_AM_I,
                             whoAmI) == I2C_STATUS_OK);
}

MPU_Model_t MPU6050_GetModel(uint8_t whoAmI)
{
    if (whoAmI == MPU6050_WHO_AM_I)
    {
        return MPU_MODEL_6050;
    }

    if (whoAmI == MPU6500_WHO_AM_I)
    {
        return MPU_MODEL_6500;
    }

    return MPU_MODEL_UNKNOWN;
}

bool MPU6050_Detect(uint8_t *addressFound, uint8_t *whoAmI)
{
    uint8_t value = 0;
    uint8_t address;

    for (address = MPU6050_ADDRESS_AD0_LOW;
         address <= MPU6050_ADDRESS_AD0_HIGH;
         address++)
    {
        if (MPU6050_ReadWhoAmI(address, &value))
        {
            if (MPU6050_GetModel(value) != MPU_MODEL_UNKNOWN)
            {
                if (addressFound != 0)
                {
                    *addressFound = address;
                }

                if (whoAmI != 0)
                {
                    *whoAmI = value;
                }

                return true;
            }
        }
    }

    return false;
}

bool MPU6050_Initialize(uint8_t deviceAddress)
{
    uint8_t whoAmI;
    MPU_Model_t model;

    if ((deviceAddress != MPU6050_ADDRESS_AD0_LOW) &&
        (deviceAddress != MPU6050_ADDRESS_AD0_HIGH))
    {
        return false;
    }

    /* Identificar el modelo antes de configurarlo. */
    if (!MPU6050_ReadWhoAmI(deviceAddress, &whoAmI))
    {
        return false;
    }

    model = MPU6050_GetModel(whoAmI);

    if (model == MPU_MODEL_UNKNOWN)
    {
        return false;
    }

    /* Despertar el sensor y seleccionar PLL con giroscopio X. */
    if (I2C_WriteRegister(deviceAddress,
                          MPU6050_REG_PWR_MGMT_1,
                          0x01) != I2C_STATUS_OK)
    {
        return false;
    }

    __delay_ms(100);

    /*
     * Filtro digital del giroscopio.
     * DLPF_CFG = 3.
     */
    if (I2C_WriteRegister(deviceAddress,
                          MPU6050_REG_CONFIG,
                          0x03) != I2C_STATUS_OK)
    {
        return false;
    }

    /*
     * Frecuencia de salida:
     * 1 kHz / (1 + 9) = 100 Hz.
     */
    if (I2C_WriteRegister(deviceAddress,
                          MPU6050_REG_SMPLRT_DIV,
                          0x09) != I2C_STATUS_OK)
    {
        return false;
    }

    /* Giroscopio: +/-250 grados/s. */
    if (I2C_WriteRegister(deviceAddress,
                          MPU6050_REG_GYRO_CONFIG,
                          0x00) != I2C_STATUS_OK)
    {
        return false;
    }

    /* Acelerometro: +/-2 g. */
    if (I2C_WriteRegister(deviceAddress,
                          MPU6050_REG_ACCEL_CONFIG,
                          0x00) != I2C_STATUS_OK)
    {
        return false;
    }

    /*
     * El MPU6500 tiene un registro independiente
     * para configurar el filtro del acelerometro.
     */
    if (model == MPU_MODEL_6500)
    {
        if (I2C_WriteRegister(deviceAddress,
                              MPU6500_REG_ACCEL_CONFIG2,
                              0x03) != I2C_STATUS_OK)
        {
            return false;
        }
    }

    return true;
}

bool MPU6050_ReadRawData(uint8_t deviceAddress, MPU6050_RawData_t *data)
{
    uint8_t buffer[14];

    if (data == 0)
    {
        return false;
    }

    if (I2C_ReadRegisters(deviceAddress,
                          MPU6050_REG_ACCEL_XOUT_H,
                          14,
                          buffer) != I2C_STATUS_OK)
    {
        return false;
    }

    data->accelX = MPU6050_JoinBytes(buffer[0], buffer[1]);
    data->accelY = MPU6050_JoinBytes(buffer[2], buffer[3]);
    data->accelZ = MPU6050_JoinBytes(buffer[4], buffer[5]);

    data->temperature = MPU6050_JoinBytes(buffer[6], buffer[7]);

    data->gyroX = MPU6050_JoinBytes(buffer[8], buffer[9]);
    data->gyroY = MPU6050_JoinBytes(buffer[10], buffer[11]);
    data->gyroZ = MPU6050_JoinBytes(buffer[12], buffer[13]);

    return true;
}
