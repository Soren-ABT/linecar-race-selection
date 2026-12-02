#include "CarPlatform.h"
#include "CarConfig.h"
#include "Mpu6050.h"
#include "MpuBus.h"

#define REG_SMPLRT_DIV   0x19u
#define REG_CONFIG       0x1Au
#define REG_GYRO_CONFIG  0x1Bu
#define REG_INT_ENABLE   0x38u
#define REG_INT_STATUS   0x3Au
#define REG_GYRO_ZOUT_H  0x47u
#define REG_PWR_MGMT_1   0x6Bu
#define REG_WHO_AM_I     0x75u
#define GYRO_SCALE       65.5f       /* LSB per deg/s, +/-500 deg/s */
#define CAL_SAMPLES      100u
#define FRESH_TICKS      (CAR_CONTROL_HZ / 20u)

static volatile MpuState_t State = MPU_OFF;
static volatile uint32_t SampleTick;
static volatile float RightRate;
static uint8_t Address;
static uint32_t LastProbe, WakeTick, LastData;
static uint16_t CalCount;
static int16_t CalMin, CalMax;
static int32_t CalSum;
static float Bias;

void Mpu6050_Enable(uint8_t Enable, uint32_t Tick)
{
    State = MPU_OFF;
    CalCount = 0u;
    if (Enable)
    {
        MpuBus_Init();
        LastProbe = Tick - CAR_CONTROL_HZ;
        State = MPU_SEARCH;
    }
}

MpuState_t Mpu6050_State(void)
{
    return State;
}

uint8_t Mpu6050_Yaw(uint32_t Tick, float *RightDps)
{
    if (State != MPU_READY || Tick - SampleTick >= FRESH_TICKS)
    {
        *RightDps = 0.0f;
        return 0u;
    }
    *RightDps = RightRate;
    return 1u;
}

static void Disconnect(uint32_t Tick)
{
    State = MPU_SEARCH;
    LastProbe = Tick;
    CalCount = 0u;
}

static void Probe(uint32_t Tick)
{
    uint8_t Id, Candidate;
    LastProbe = Tick;
    for (Candidate = 0x68u; Candidate <= 0x69u; ++Candidate)
    {
        if (MpuBus_Read(Candidate, REG_WHO_AM_I, &Id, 1u) && Id == 0x68u &&
            MpuBus_Write(Candidate, REG_PWR_MGMT_1, 0x01u))
        {
            Address = Candidate;
            WakeTick = Tick;
            State = MPU_WARMUP;
            return;
        }
    }
}

static uint8_t Calibrate(int16_t Raw, uint8_t Stationary)
{
    if (!Stationary || Raw < -1640 || Raw > 1640) { CalCount = 0u; return 0u; }
    if (CalCount == 0u) { CalMin = CalMax = Raw; CalSum = 0; }
    if (Raw < CalMin) CalMin = Raw;
    if (Raw > CalMax) CalMax = Raw;
    if ((int32_t)CalMax - CalMin > 131) { CalCount = 0u; return 0u; } /* 2 deg/s spread */
    CalSum += Raw;
    if (++CalCount < CAL_SAMPLES) return 0u;
    Bias = (float)CalSum / CAL_SAMPLES;
    return 1u;
}

void Mpu6050_Service(uint32_t Tick, uint8_t Stationary)
{
    uint8_t Flags, Bytes[2];
    int16_t Raw;
    uint32_t IrqMask;
    if (State == MPU_OFF) return;
    if (State == MPU_SEARCH)
    {
        if (Stationary && Tick - LastProbe >= CAR_CONTROL_HZ) Probe(Tick);
        return;
    }
    if (State == MPU_WARMUP)
    {
        if (Tick - WakeTick < CAR_CONTROL_HZ / 10u) return;
        /* DLPF 42 Hz, device samples at 200 Hz; the foreground polls at up to 100 Hz. */
        if (!MpuBus_Write(Address, REG_CONFIG, 3u) || !MpuBus_Write(Address, REG_GYRO_CONFIG, 0x08u) ||
            !MpuBus_Write(Address, REG_SMPLRT_DIV, 4u) || !MpuBus_Write(Address, REG_INT_ENABLE, 1u))
        { Disconnect(Tick); return; }
        LastData = Tick;
        CalCount = 0u;
        State = MPU_CALIBRATING;
        return;
    }
    if (State == MPU_CALIBRATING && !Stationary) CalCount = 0u;
    if (!MpuBus_Read(Address, REG_INT_STATUS, &Flags, 1u)) { Disconnect(Tick); return; }
    if ((Flags & 1u) == 0u)
    {
        if (Tick - LastData >= FRESH_TICKS) Disconnect(Tick);
        return;
    }
    if (!MpuBus_Read(Address, REG_GYRO_ZOUT_H, Bytes, 2u)) { Disconnect(Tick); return; }
    Raw = (int16_t)(((uint16_t)Bytes[0] << 8) | Bytes[1]);
    LastData = Tick;
    if (State == MPU_CALIBRATING && !Calibrate(Raw, Stationary)) return;
    /* Publish a coherent rate and timestamp. I2C itself never masks interrupts. */
    IrqMask = __get_PRIMASK();
    __disable_irq();
    RightRate = CAR_GYRO_RIGHT_SIGN * ((float)Raw - Bias) / GYRO_SCALE;
    SampleTick = Tick;
    State = MPU_READY;
    __set_PRIMASK(IrqMask);
}
