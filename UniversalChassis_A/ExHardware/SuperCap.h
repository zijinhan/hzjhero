#ifndef _SUPER_CAP_H_
#define _SUPER_CAP_H_

/**
 * @attention   采用UTF-8字符集编码
 */

#include "stdint.h"
#include "cmsis_os.h"

#define SUPERCAP_CAPACITY (5.f) //5F

typedef struct
{
    union
    {
        struct
        {
            int Ready : 1;
            int Running : 1;
            int Warning : 1;
            int PowerSwitch : 1;
            int LoadSwitch : 1;
            int ConstCurrent : 1;
            int ConstVoltage : 1;
            int ConstPower : 1;
            int Reserve : 7;
            int Fault : 1;
        } Code;
        uint16_t Raw;
    } State;

    union
    {
        struct
        {
            int NoFault : 1;
            int InputUnderVoltage : 1;
            int InputOverVoltage : 1;
            int InputOverCurrent : 1;
            int InputOverPower : 1;
            int OverTemperature : 1;
            int UnderTemperature : 1;
            int OutputOverVoltage : 1;
            int OutputOverCurrent : 1;
            int OutputOverPower : 1;
            int OverZeroDrift : 1;
            int ConnectReverse : 1;
            int OutOfControl : 1;
            int Communication : 1;
            int EEPROM : 1;
            int Reserve : 1;
        } Code;
        uint16_t Raw;
    } Fault;

    struct
    {
        float Set;
        float Real;
    } InputPower;

    struct
    {
        float Real;
    } InputVoltage;

    struct
    {
        float Real;
    } InputCurrent;

    struct
    {
        float Real;
    } OutputPower;

    struct
    {
        float Set;
        float Real;
    } OutputVoltage;

    struct
    {
        float Set;
        float Real;
    } OutputCurrent;
} SuperCap_t;

void SuperCap_SendRemotePower(void);
void SuperCap_SendRemoteState(void);
void SuperCap_SendInputPower(void);
void SuperCap_SendOutputVoltage(void);
void SuperCap_RxCallback(CAN_RxHeaderTypeDef* canHeader, uint8_t data[8]);

extern SuperCap_t SuperCap;

#endif
