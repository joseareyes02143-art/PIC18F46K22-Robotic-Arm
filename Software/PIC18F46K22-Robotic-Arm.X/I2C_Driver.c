/*
 * File:   I2C_Driver.c
 * Author: josea
 *
 * Created on November 15, 2026, 6:24 PM
 */

#include "I2C_Driver.h"

/*
 * Tiempo maximo de espera por evento MSSP.
 * Es un limite de seguridad por software, no una temporizacion exacta.
 */
#define I2C_TIMEOUT_COUNT    60000UL

#define I2C_SCL_TRIS         TRISCbits.TRISC3
#define I2C_SDA_TRIS         TRISCbits.TRISC4

static bool I2C_WaitEvent(void)
{
    uint32_t timeout = I2C_TIMEOUT_COUNT;

    while (PIR1bits.SSP1IF == 0)
    {
        if (timeout == 0UL)
        {
            return false;
        }
        timeout--;
    }

    PIR1bits.SSP1IF = 0;
    return true;
}

static I2C_Status_t I2C_Start(void)
{
    PIR1bits.SSP1IF = 0;
    SSP1CON2bits.SEN = 1;

    if (!I2C_WaitEvent())
    {
        return I2C_STATUS_TIMEOUT;
    }

    return I2C_STATUS_OK;
}

static I2C_Status_t I2C_Restart(void)
{
    PIR1bits.SSP1IF = 0;
    SSP1CON2bits.RSEN = 1;

    if (!I2C_WaitEvent())
    {
        return I2C_STATUS_TIMEOUT;
    }

    return I2C_STATUS_OK;
}

static I2C_Status_t I2C_Stop(void)
{
    PIR1bits.SSP1IF = 0;
    SSP1CON2bits.PEN = 1;

    if (!I2C_WaitEvent())
    {
        return I2C_STATUS_TIMEOUT;
    }

    return I2C_STATUS_OK;
}

static I2C_Status_t I2C_WriteByte(uint8_t value)
{
    PIR1bits.SSP1IF = 0;
    SSP1BUF = value;

    if (!I2C_WaitEvent())
    {
        return I2C_STATUS_TIMEOUT;
    }

    if (SSP1CON2bits.ACKSTAT != 0)
    {
        return I2C_STATUS_NACK;
    }

    if (PIR2bits.BCL1IF != 0)
    {
        PIR2bits.BCL1IF = 0;
        return I2C_STATUS_BUS_ERROR;
    }

    return I2C_STATUS_OK;
}

/*
 * acknowledgeNext = true: enviar ACK para solicitar otro byte.
 * acknowledgeNext = false: enviar NACK al terminar la lectura.
 */
static I2C_Status_t I2C_ReadByte(uint8_t *value, bool acknowledgeNext)
{
    if (value == 0)
    {
        return I2C_STATUS_INVALID_PARAMETER;
    }

    PIR1bits.SSP1IF = 0;
    SSP1CON2bits.RCEN = 1;

    if (!I2C_WaitEvent())
    {
        return I2C_STATUS_TIMEOUT;
    }

    *value = SSP1BUF;

    PIR1bits.SSP1IF = 0;
    SSP1CON2bits.ACKDT = (acknowledgeNext ? 0 : 1);
    SSP1CON2bits.ACKEN = 1;

    if (!I2C_WaitEvent())
    {
        return I2C_STATUS_TIMEOUT;
    }

    return I2C_STATUS_OK;
}

static void I2C_AbortTransaction(void)
{
    /*
     * Intento de liberar el bus si una transaccion falla.
     * No se reemplaza el codigo de error original.
     */
    if (SSP1CON2bits.PEN == 0)
    {
        (void)I2C_Stop();
    }
}

I2C_Status_t I2C_Driver_Initialize(void)
{
    /*
     * En I2C, SCL y SDA deben quedar como entradas en TRIS.
     * El MSSP controla electricamente las lineas en modo I2C.
     */
    I2C_SCL_TRIS = 1;
    I2C_SDA_TRIS = 1;

    /*
     * MSSP1: I2C Master, reloj FOSC/(4*(SSP1ADD+1)).
     * 8 MHz / (4*(0x13+1)) = 100 kHz.
     */
    SSP1CON1 = 0x08;       // SSPEN=0, SSPM=1000 (I2C Master)
    SSP1CON2 = 0x00;
    SSP1STAT = 0x80;       // SMP=1: Standard Speed (<=100 kHz)
    SSP1ADD  = 0x13;

    PIR1bits.SSP1IF = 0;
    PIR2bits.BCL1IF = 0;

    SSP1CON1bits.WCOL = 0;
    SSP1CON1bits.SSPOV = 0;

    SSP1CON1bits.SSPEN = 1;

    return I2C_STATUS_OK;
}

I2C_Status_t I2C_WriteRegister(uint8_t deviceAddress,
                              uint8_t registerAddress,
                              uint8_t data)
{
    I2C_Status_t status;

    if (deviceAddress > 0x7F)
    {
        return I2C_STATUS_INVALID_PARAMETER;
    }

    status = I2C_Start();
    if (status != I2C_STATUS_OK)
    {
        I2C_AbortTransaction();
        return status;
    }

    /* Direccion de 7 bits desplazada y bit R/W = 0. */
    status = I2C_WriteByte((uint8_t)(deviceAddress << 1));
    if (status != I2C_STATUS_OK)
    {
        I2C_AbortTransaction();
        return status;
    }

    status = I2C_WriteByte(registerAddress);
    if (status != I2C_STATUS_OK)
    {
        I2C_AbortTransaction();
        return status;
    }

    status = I2C_WriteByte(data);
    if (status != I2C_STATUS_OK)
    {
        I2C_AbortTransaction();
        return status;
    }

    return I2C_Stop();
}

I2C_Status_t I2C_ReadRegisters(uint8_t deviceAddress,
                               uint8_t firstRegister,
                               uint8_t length,
                               uint8_t *data)
{
    I2C_Status_t status;
    uint8_t i;

    if ((deviceAddress > 0x7F) || (length == 0) || (data == 0))
    {
        return I2C_STATUS_INVALID_PARAMETER;
    }

    status = I2C_Start();
    if (status != I2C_STATUS_OK)
    {
        I2C_AbortTransaction();
        return status;
    }

    /* Fase de escritura: direccion del esclavo + registro inicial. */
    status = I2C_WriteByte((uint8_t)(deviceAddress << 1));
    if (status != I2C_STATUS_OK)
    {
        I2C_AbortTransaction();
        return status;
    }

    status = I2C_WriteByte(firstRegister);
    if (status != I2C_STATUS_OK)
    {
        I2C_AbortTransaction();
        return status;
    }

    /* Repeated START para cambiar de escritura a lectura. */
    status = I2C_Restart();
    if (status != I2C_STATUS_OK)
    {
        I2C_AbortTransaction();
        return status;
    }

    status = I2C_WriteByte((uint8_t)((deviceAddress << 1) | 0x01));
    if (status != I2C_STATUS_OK)
    {
        I2C_AbortTransaction();
        return status;
    }

    for (i = 0; i < length; i++)
    {
        bool acknowledgeNext = (i < (uint8_t)(length - 1));

        status = I2C_ReadByte(&data[i], acknowledgeNext);
        if (status != I2C_STATUS_OK)
        {
            I2C_AbortTransaction();
            return status;
        }
    }

    return I2C_Stop();
}

I2C_Status_t I2C_ReadRegister(uint8_t deviceAddress,
                              uint8_t registerAddress,
                              uint8_t *data)
{
    return I2C_ReadRegisters(deviceAddress, registerAddress, 1, data);
}
