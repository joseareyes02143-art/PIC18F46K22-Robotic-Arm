/*
    (c) 2018 Microchip Technology Inc. and its subsidiaries. 
    
    Subject to your compliance with these terms, you may use Microchip software and any 
    derivatives exclusively with Microchip products. It is your responsibility to comply with third party 
    license terms applicable to your use of third party software (including open source software) that 
    may accompany Microchip software.
    
    THIS SOFTWARE IS SUPPLIED BY MICROCHIP "AS IS". NO WARRANTIES, WHETHER 
    EXPRESS, IMPLIED OR STATUTORY, APPLY TO THIS SOFTWARE, INCLUDING ANY 
    IMPLIED WARRANTIES OF NON-INFRINGEMENT, MERCHANTABILITY, AND FITNESS 
    FOR A PARTICULAR PURPOSE.
    
    IN NO EVENT WILL MICROCHIP BE LIABLE FOR ANY INDIRECT, SPECIAL, PUNITIVE, 
    INCIDENTAL OR CONSEQUENTIAL LOSS, DAMAGE, COST OR EXPENSE OF ANY KIND 
    WHATSOEVER RELATED TO THE SOFTWARE, HOWEVER CAUSED, EVEN IF MICROCHIP 
    HAS BEEN ADVISED OF THE POSSIBILITY OR THE DAMAGES ARE FORESEEABLE. TO 
    THE FULLEST EXTENT ALLOWED BY LAW, MICROCHIP'S TOTAL LIABILITY ON ALL 
    CLAIMS IN ANY WAY RELATED TO THIS SOFTWARE WILL NOT EXCEED THE AMOUNT 
    OF FEES, IF ANY, THAT YOU HAVE PAID DIRECTLY TO MICROCHIP FOR THIS 
    SOFTWARE.
*/

/**
  main.c - Brazo robotico 3 GDL que imita el brazo de un sujeto

  Device : PIC18F46K22 @ 8 MHz (HFINTOSC)   IDE: MPLAB X + MCC   XC8
  Sensores: 2 x MPU6050/6500 por I2C (SCL1 = RC3, SDA1 = RC4, 100 kHz)
            IMU1 (0x68) = antebrazo, IMU2 (0x69) = brazo
  Servos  : S1 = RC2/CCP1 (base)    S2 = RC1/CCP2 (hombro)
            S3 = RB5/CCP3 (codo)    S4 = RD1/CCP4 (pinza)
  Boton   : RB2 (pull-up interno, activo en bajo) -> pinza cerrada
  UART    : 57600 baudios. Telemetria: ANG1, ANG2 (roll,pitch) y
            TH,theta1,theta2,theta3,pinza (angulos reales del robot)
  Diag.   : RD0 = alterna en cada ciclo de 20 ms de Timer3

  Mapeo (igual que el .m):  q = OFF + theta,  OFF = [90 0 90]
    theta1 = yaw(MPU2)
    theta2 = -pitch(MPU2)
    theta3 = -(pitch(MPU1) - pitch(MPU2))
    Arranque: theta = (0 90 0) -> q = [90 90 90]
    MPU en (0 0) -> theta = (0 0 0) -> q = [90 0 90]
*/

#define _XTAL_FREQ 8000000

#include "mcc_generated_files/mcc.h"
#include "I2C_Driver.h"
#include "MPU6050.h"

#include <stdint.h>
#include <math.h>

/*====================================================
  CONFIGURACION
====================================================*/

/* ---- Ciclo y telemetria ---- */
#define UART_DIVIDER     3      /* telemetria cada 3 ciclos            */
#define RETRY_FRAMES     50     /* reintento de IMU cada ~1 s          */
#define CALIB_SAMPLES    300    /* muestras de calibracion del gyro    */

/* ---- Servos: Timer3 = 0.5 us/tick, recarga 25536 -> periodo 20 ms ----
   (TMR3_RELOAD debe coincidir con TMR3H/TMR3L de MCC: 0x63C0)        */
#define TMR3_RELOAD      25536
#define SERVO_US_MIN     600    /* pulso para q = 0 grados             */
#define SERVO_US_MAX     2400   /* pulso para q = 180 grados           */
#define SERVO_TICKS_0    (TMR3_RELOAD + 2*SERVO_US_MIN)
#define SERVO_TICKS_DEG  (2.0f*(SERVO_US_MAX - SERVO_US_MIN)/180.0f)  /* 20 */

#define GRIPPER_OPEN     27536  /* 1.0 ms */
#define GRIPPER_CLOSE    29536  /* 2.0 ms */

/* ---- Suavizado del movimiento ---- */
#define SERVO_SMOOTH     0.35f  /* filtro exponencial por ciclo        */
#define SERVO_MAX_STEP   5.0f   /* grados maximos por ciclo            */
#define SERVO_DEADBAND   0.4f   /* grados: evita zumbido por ruido     */

/* ---- Mapeo theta -> servo: q = OFF + theta ---- */
#define OFF_Q1           90.0f
#define OFF_Q2           0.0f
#define OFF_Q3           90.0f

#define START_TH1        0.0f   /* pose de arranque (0 90 0)           */
#define START_TH2        90.0f
#define START_TH3        0.0f

/* ---- Mapeo MPU -> theta (montaje: X hacia la mano, Z hacia arriba) ---- */
#define IMU1_PITCH_OFFSET 0.0f  /* pitch [deg] de MPU1 cuando theta = 0 */
#define IMU2_PITCH_OFFSET 0.0f  /* pitch [deg] de MPU2 cuando theta = 0 */

#define SIGN_TH1         (+1.0f)  /* theta1 =  yaw(MPU2)                  */
#define SIGN_TH2         (-1.0f)  /* theta2 = -pitch(MPU2)                */
#define SIGN_TH3         (+1.0f)  /* theta3 = -(pitch1 - pitch2)          */

/* ---- Filtro de los MPU ---- */
#define FILTER_ALPHA     0.96f  /* filtro complementario               */
#define YAW_DEADBAND     0.4f   /* deg/s                               */

/* Sentido de giro fisico de cada servo: +1 normal, -1 invertido.
   q = OFF + DIR*theta. Si DIR_Q2 = -1, usa OFF_Q2 = 180. */
#define DIR_Q1   (+1.0f)
#define DIR_Q2   (-1.0f)
#define DIR_Q3   (+1.0f)

/*====================================================
  TIPOS
====================================================*/

typedef struct
{
    float   roll;
    float   pitch;
    float   yaw;
    uint8_t initialized;

} Angles_t;

typedef struct
{
    uint8_t           address;
    const char       *name;
    uint8_t           ready;
    int16_t           offX, offY, offZ;     /* offset del giroscopio */
    MPU6050_RawData_t raw;
    Angles_t          angles;

} Imu_t;

/*====================================================
  VARIABLES GLOBALES
====================================================*/

/* Compartidas con la ISR (escribir solo con interrupciones apagadas) */
volatile uint16_t registro_ccp1 = 28536;
volatile uint16_t registro_ccp2 = 28536;
volatile uint16_t registro_ccp3 = 28536;
volatile uint16_t registro_ccp4 = GRIPPER_OPEN;
volatile uint8_t  imuSampleFlag = 0;

static Imu_t imu1 = { MPU6050_ADDRESS_AD0_LOW,  "IMU1" };
static Imu_t imu2 = { MPU6050_ADDRESS_AD0_HIGH, "IMU2" };

/* Angulo actual de cada servo [deg], arranca en la pose (0 90 0) */
static float   qServo[3] = { OFF_Q1 + START_TH1,
                             OFF_Q2 + START_TH2,
                             OFF_Q3 + START_TH3 };
static uint8_t gripClosed = 0;

/*====================================================
  PROTOTIPOS
====================================================*/

/* Sistema */
static void  System_Init(void);
static void  Frame_Step(void);
static float ImuDt(void);

/* Servos */
void         set_servos(void);              /* ISR de Timer3 */
static void  Servos_Start(void);
static void  Servos_Write(void);
static uint16_t Servo_Ticks(float q);
static float Servo_Step(float actual, float objetivo);
static void  Arm_Update(void);

/* IMU */
static void    Imu_Connect(Imu_t *imu);
static uint8_t Imu_CalibrateGyro(Imu_t *imu);
static uint8_t Imu_Read(Imu_t *imu, float dt);
static void    Imu_UpdateAngles(Imu_t *imu, float dt);
static void    Imu_Retry(void);

/* UART / telemetria */
void UART_SendChar(char data);
void UART_SendText(const char *text);
void UART_SendNumber(uint16_t number);
void UART_SendAngle10(float angle);
static void Telemetry_Send(void);
static void Telemetry_SendTheta(void);

/*====================================================
  MAIN
====================================================*/

void main(void)
{
    System_Init();

    UART_SendText("\r\nINICIANDO SISTEMA IMU\r\n");

    Servos_Start();          /* el brazo va a (0 90 0) ANTES de calibrar */

    Imu_Connect(&imu1);      /* deteccion + calibracion (mantener quieto) */
    Imu_Connect(&imu2);

    while (1)
    {
        if (imuSampleFlag == 1)
        {
            imuSampleFlag = 0;
            Frame_Step();
        }
    }
}

/*====================================================
  SISTEMA
====================================================*/

static void System_Init(void)
{
    SYSTEM_Initialize();

    /* Timer1 libre: 4 us/tick (Fosc/4, 1:8, 16 bits) para medir dt */
    PIE1bits.TMR1IE = 0;
    PIR1bits.TMR1IF = 0;
    T1CON = 0x33;

    /* ADC no se usa */
    ADCON0bits.ADON = 0;

    /* Timer3 en modo 16 bits: la recarga no puede saltar 256 ticks */
    T3CONbits.T3RD16 = 1;

    /* El hardware CCP termina los 4 pulsos: sin interrupciones CCP */
    PIE1bits.CCP1IE = 0;
    PIE2bits.CCP2IE = 0;
    PIE4bits.CCP3IE = 0;
    PIE4bits.CCP4IE = 0;

    /* Pines de los servos */
    ANSELBbits.ANSB5 = 0;

    TRISCbits.TRISC2 = 0;
    TRISCbits.TRISC1 = 0;
    TRISBbits.TRISB5 = 0;
    TRISDbits.TRISD1 = 0;

    LATCbits.LATC2 = 0;
    LATCbits.LATC1 = 0;
    LATBbits.LATB5 = 0;
    LATDbits.LATD1 = 0;

    /* Boton RB2 con pull-up interno */
    ANSELBbits.ANSB2 = 0;
    TRISBbits.TRISB2 = 1;
    WPUBbits.WPUB2 = 1;
    INTCON2bits.nRBPU = 0;

    /* Diagnostico RD0 */
    ANSELDbits.ANSD0 = 0;
    TRISDbits.TRISD0 = 0;
    LATDbits.LATD0 = 0;

    I2C_Driver_Initialize();
}

/* Un ciclo de control (cada 20 ms): leer IMUs, mover servos, telemetria */
static void Frame_Step(void)
{
    static uint8_t uartDivider = 0;

    float   dt = ImuDt();
    uint8_t ok1;
    uint8_t ok2;

    Imu_Retry();

    ok1 = Imu_Read(&imu1, dt);
    ok2 = Imu_Read(&imu2, dt);

    if (ok1 && ok2)
    {
        Arm_Update();
    }

    gripClosed = (PORTBbits.RB2 == 0);
    Servos_Write();

    uartDivider++;
    if (uartDivider >= UART_DIVIDER)
    {
        uartDivider = 0;
        Telemetry_Send();
    }
}

/* Tiempo real entre ciclos con Timer1 (4 us/tick) */
static float ImuDt(void)
{
    static uint16_t anterior = 0;

    uint8_t  lo = TMR1L;
    uint8_t  hi = TMR1H;
    uint16_t ahora = ((uint16_t)hi << 8) | lo;
    float    dt = (float)(uint16_t)(ahora - anterior) * 4.0e-6f;

    anterior = ahora;

    if (dt < 0.002f || dt > 0.1f)
    {
        dt = 0.020f;
    }

    return dt;
}

/*====================================================
  SERVOS
====================================================*/

/* Llamada desde TMR3_ISR justo despues de recargar Timer3 (cada 20 ms) */
void set_servos(void)
{
    /* 1) Inicio de los 4 pulsos (pin en alto) */
    LATCbits.LATC2 = 1;
    LATCbits.LATC1 = 1;
    LATBbits.LATB5 = 1;
    LATDbits.LATD1 = 1;

    CCP1CON = 0x00;     /* suelta el pin: queda en LAT = 1 */
    CCP2CON = 0x00;
    CCP3CON = 0x00;
    CCP4CON = 0x00;

    /* 2) Valores de comparacion */
    ECCP1_SetCompareCount(registro_ccp1);
    ECCP2_SetCompareCount(registro_ccp2);
    ECCP3_SetCompareCount(registro_ccp3);
    CCP4_SetCompareCount(registro_ccp4);

    /* 3) Armar: al coincidir con Timer3 el HARDWARE baja el pin */
    CCP1CON = 0x09;
    CCP2CON = 0x09;
    CCP3CON = 0x09;
    CCP4CON = 0x09;

    LATDbits.LATD0 = !LATDbits.LATD0;   /* diagnostico */

    imuSampleFlag = 1;
}

/* Pose inicial (0 90 0) y arranque de los pulsos */
static void Servos_Start(void)
{
    registro_ccp1 = Servo_Ticks(qServo[0]);
    registro_ccp2 = Servo_Ticks(qServo[2]);
    registro_ccp3 = Servo_Ticks(qServo[1]);
    registro_ccp4 = GRIPPER_OPEN;

    TMR3_SetInterruptHandler(set_servos);
    INTERRUPT_GlobalInterruptEnable();
    INTERRUPT_PeripheralInterruptEnable();
    TMR3_StartTimer();

    Telemetry_SendTheta();      /* TH,0.0,90.0,0.0,0 */
}

/* Copia qServo/pinza a los registros del ISR (escritura atomica) */
static void Servos_Write(void)
{
    uint16_t t1 = Servo_Ticks(qServo[0]);   /* CCP1: base                */
    uint16_t t2 = Servo_Ticks(qServo[2]);   /* CCP2: antebrazo (theta3)  */
    uint16_t t3 = Servo_Ticks(qServo[1]);   /* CCP3: brazo (theta2)      */
    uint16_t t4 = gripClosed ? GRIPPER_CLOSE : GRIPPER_OPEN;

    INTERRUPT_GlobalInterruptDisable();
    registro_ccp1 = t1;
    registro_ccp2 = t2;
    registro_ccp3 = t3;
    registro_ccp4 = t4;
    INTERRUPT_GlobalInterruptEnable();
}

/* q [grados servo, 0..180] -> valor de comparacion de Timer3 */
static uint16_t Servo_Ticks(float q)
{
    if (q < 0.0f)   q = 0.0f;
    if (q > 180.0f) q = 180.0f;

    return (uint16_t)(SERVO_TICKS_0 + q * SERVO_TICKS_DEG + 0.5f);
}

/* Acerca el servo al objetivo: satura, zona muerta, filtro y limite de paso */
static float Servo_Step(float actual, float objetivo)
{
    float err;
    float paso;

    if (objetivo < 0.0f)   objetivo = 0.0f;
    if (objetivo > 180.0f) objetivo = 180.0f;

    err = objetivo - actual;

    if (fabsf(err) < SERVO_DEADBAND)
    {
        return actual;
    }

    paso = SERVO_SMOOTH * err;

    if (paso >  SERVO_MAX_STEP) paso =  SERVO_MAX_STEP;
    if (paso < -SERVO_MAX_STEP) paso = -SERVO_MAX_STEP;

    return actual + paso;
}

/* Mapeo explicito MPU -> theta -> q (ver cabecera) */
static void Arm_Update(void)
{
    float p1  = imu1.angles.pitch - IMU1_PITCH_OFFSET;   /* antebrazo */
    float p2  = imu2.angles.pitch - IMU2_PITCH_OFFSET;   /* brazo     */

    float th1 = SIGN_TH1 * imu2.angles.yaw;
    float th2 = SIGN_TH2 * p2;
    float th3 = SIGN_TH3 * (p1 - p2);

    qServo[0] = Servo_Step(qServo[0], OFF_Q1 + DIR_Q1 * th1);
    qServo[2] = Servo_Step(qServo[2], OFF_Q2 + DIR_Q2 * th2);
    qServo[1] = Servo_Step(qServo[1], OFF_Q3 + DIR_Q3 * th3);
}

/*====================================================
  IMU (MPU6050 / MPU6500)
====================================================*/

/* Detecta, configura y calibra el giroscopio. Deja imu->ready = 1 si todo ok */
static void Imu_Connect(Imu_t *imu)
{
    uint8_t     whoAmI = 0;
    MPU_Model_t model;

    imu->ready = 0;

    UART_SendText("Buscando ");
    UART_SendText(imu->name);
    UART_SendText("...\r\n");

    if (!MPU6050_ReadWhoAmI(imu->address, &whoAmI))
    {
        UART_SendText(imu->name);
        UART_SendText(" NO RESPONDE\r\n");
        return;
    }

    model = MPU6050_GetModel(whoAmI);

    if (model == MPU_MODEL_UNKNOWN)
    {
        UART_SendText("ID NO COMPATIBLE: ");
        UART_SendNumber(whoAmI);
        UART_SendText("\r\n");
        return;
    }

    UART_SendText(imu->name);
    UART_SendText((model == MPU_MODEL_6500) ? " DETECTADO: MPU6500\r\n"
                                            : " DETECTADO: MPU6050\r\n");

    if (!MPU6050_Initialize(imu->address))
    {
        UART_SendText(imu->name);
        UART_SendText(" ERROR DE CONFIGURACION\r\n");
        return;
    }

    UART_SendText("INMOVILIZAR ");
    UART_SendText(imu->name);
    UART_SendText("\r\n");

    if (!Imu_CalibrateGyro(imu))
    {
        UART_SendText(imu->name);
        UART_SendText(" ERROR DE CALIBRACION\r\n");
        return;
    }

    /* Reiniciar filtro: el primer ciclo toma roll/pitch del acelerometro, yaw = 0 */
    imu->angles.roll = 0;
    imu->angles.pitch = 0;
    imu->angles.yaw = 0;
    imu->angles.initialized = 0;

    imu->ready = 1;

    UART_SendText(imu->name);
    UART_SendText(" CALIBRADO\r\n");
}

/* Promedia el giroscopio en reposo (~3 s) */
static uint8_t Imu_CalibrateGyro(Imu_t *imu)
{
    uint16_t          i;
    int32_t           sumX = 0;
    int32_t           sumY = 0;
    int32_t           sumZ = 0;
    MPU6050_RawData_t sample;

    for (i = 0; i < CALIB_SAMPLES; i++)
    {
        if (!MPU6050_ReadRawData(imu->address, &sample))
        {
            return 0;
        }

        sumX += sample.gyroX;
        sumY += sample.gyroY;
        sumZ += sample.gyroZ;

        __delay_ms(10);
    }

    imu->offX = (int16_t)(sumX / CALIB_SAMPLES);
    imu->offY = (int16_t)(sumY / CALIB_SAMPLES);
    imu->offZ = (int16_t)(sumZ / CALIB_SAMPLES);

    return 1;
}

/* Lee y actualiza angulos. Devuelve 1 si hubo lectura valida */
static uint8_t Imu_Read(Imu_t *imu, float dt)
{
    if (!imu->ready)
    {
        return 0;
    }

    if (!MPU6050_ReadRawData(imu->address, &imu->raw))
    {
        imu->ready = 0;
        imu->angles.initialized = 0;

        UART_SendText("ERROR COMUNICACION ");
        UART_SendText(imu->name);
        UART_SendText("\r\n");
        return 0;
    }

    Imu_UpdateAngles(imu, dt);
    return 1;
}

/* Filtro complementario (roll, pitch) + yaw por giroscopio */
static void Imu_UpdateAngles(Imu_t *imu, float dt)
{
    const float RAD_TO_DEG = 57.2957795f;

    float ax = (float)imu->raw.accelX;
    float ay = (float)imu->raw.accelY;
    float az = (float)imu->raw.accelZ;

    float gx = ((float)((int32_t)imu->raw.gyroX - imu->offX)) / 131.0f;
    float gy = ((float)((int32_t)imu->raw.gyroY - imu->offY)) / 131.0f;
    float gz = ((float)((int32_t)imu->raw.gyroZ - imu->offZ)) / 131.0f;

    float rollAccel  = atan2f(ay, az) * RAD_TO_DEG;
    float pitchAccel = atan2f(-ax, sqrtf(ay * ay + az * az)) * RAD_TO_DEG;
    float norm;
    float yawRate;

    if (imu->angles.initialized == 0)
    {
        imu->angles.roll  = rollAccel;
        imu->angles.pitch = pitchAccel;
        imu->angles.yaw   = 0.0f;
        imu->angles.initialized = 1;
        return;
    }

    imu->angles.roll  = FILTER_ALPHA * (imu->angles.roll  + gx * dt)
                      + (1.0f - FILTER_ALPHA) * rollAccel;

    imu->angles.pitch = FILTER_ALPHA * (imu->angles.pitch + gy * dt)
                      + (1.0f - FILTER_ALPHA) * pitchAccel;

    /* Yaw: velocidad angular alrededor de la vertical (gravedad), integrada.
       Positivo = antihorario visto desde arriba (igual que theta1 del .m).
       Deriva con el tiempo: no hay magnetometro. */
    norm = sqrtf(ax * ax + ay * ay + az * az);

    if (norm > 1.0f)
    {
        yawRate = (gx * ax + gy * ay + gz * az) / norm;

        if (fabsf(yawRate) > YAW_DEADBAND)
        {
            imu->angles.yaw += yawRate * dt;
        }
    }
}

/* Reintenta conectar IMUs caidas (~1 s). OJO: recalibra con el brazo quieto */
static void Imu_Retry(void)
{
    static uint8_t retryDivider = 0;

    retryDivider++;

    if (retryDivider < RETRY_FRAMES)
    {
        return;
    }

    retryDivider = 0;

    if (!imu1.ready)
    {
        UART_SendText("REINTENTANDO IMU1...\r\n");
        Imu_Connect(&imu1);
    }

    if (!imu2.ready)
    {
        UART_SendText("REINTENTANDO IMU2...\r\n");
        Imu_Connect(&imu2);
    }
}

/*====================================================
  TELEMETRIA
====================================================*/

/* ANG1/ANG2: roll,pitch de cada MPU */
static void Telemetry_SendAngles(const char *tag, const Imu_t *imu)
{
    UART_SendText(tag);
    UART_SendAngle10(imu->angles.roll);
    UART_SendChar(',');
    UART_SendAngle10(imu->angles.pitch);
    UART_SendText("\r\n");
}

/* TH: angulos theta reales del robot (para dibujarBrazo en MATLAB) */
static void Telemetry_SendTheta(void)
{
    UART_SendText("TH,");
    UART_SendAngle10(DIR_Q1 * (qServo[0] - OFF_Q1));
    UART_SendChar(',');
    UART_SendAngle10(DIR_Q2 * (qServo[1] - OFF_Q2));
    UART_SendChar(',');
    UART_SendAngle10(DIR_Q3 * (qServo[2] - OFF_Q3));
    UART_SendChar(gripClosed ? '1' : '0');
    UART_SendText("\r\n");
}

static void Telemetry_Send(void)
{
    if (imu1.ready && imu1.angles.initialized)
    {
        Telemetry_SendAngles("ANG1,", &imu1);
    }

    if (imu2.ready && imu2.angles.initialized)
    {
        Telemetry_SendAngles("ANG2,", &imu2);
    }

    Telemetry_SendTheta();
}