"""Host regression tests using the production pitch, PID, driver and target code.

Run: python UniversalGimbal/Tests/test_pitch_control.py
Requires a native gcc on PATH. HAL/CAN/RTOS are stubbed; no hardware is accessed.
"""
from pathlib import Path
import re
import subprocess
import tempfile

g = Path(__file__).resolve().parents[1]
repo = g.parent

def source(path):
    text = path.read_text(encoding='utf-8-sig')
    return re.sub(r'^#include[^\n]*\n', '', text, flags=re.M)

base = r'''
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <float.h>
#define PI 3.14159265358979f
#define FLOAT_MAX_VAL FLT_MAX
#define DEG2RAD(x) ((x) * PI / 180.0f)
#define SET 1
#define RESET 0
#define HAL_OK 0
#define taskENTER_CRITICAL() ((void)0)
#define taskEXIT_CRITICAL() ((void)0)
static uint32_t tick = 1000;
static uint32_t HAL_GetTick(void) {return tick;}
static uint32_t __get_PRIMASK(void) {return 0;}
static void __disable_irq(void) {}
static void __set_PRIMASK(uint32_t mask) {(void)mask;}
typedef struct {uint32_t StdId, DLC;} CAN_TxHeaderTypeDef;
typedef struct {float Output;} LPF_1stOrderIIR_t;
typedef int Key_t;
typedef int VisionMode_t;
static int hcan1;
static int txFail, txCount;
static uint8_t txData[32][8];
static uint32_t txId[32];
static int HAL_CAN_AddTxMessage(void *can, CAN_TxHeaderTypeDef *header,
                               uint8_t data[8], uint32_t *mailbox)
{
    (void)can; (void)mailbox;
    if (txFail) return 1;
    assert(txCount < 32);
    txId[txCount] = header->StdId;
    memcpy(txData[txCount++], data, 8);
    return HAL_OK;
}
static void ChassisBoard_SendYawOutput(float current) {(void)current;}
static float ConstrainF(float x, float max, float min)
{ return x > max ? max : (x < min ? min : x); }
static float AngleWrapF(float x, float max)
{ return x > max ? fmodf(x, max) : (x < 0 ? fmodf(x,max)+max : x); }
static float AngleDiffF(float a, float b, float max)
{
    float e = AngleWrapF(a,max)-AngleWrapF(b,max);
    if (e > max/2) e -= max;
    else if (e < -max/2) e += max;
    return e;
}
static uint16_t float_to_uint(float x,float min,float max,int bits)
{return (uint16_t)((ConstrainF(x,max,min)-min)*((1<<bits)-1)/(max-min));}
static float uint_to_float(int x,float min,float max,int bits)
{return x*(max-min)/((1<<bits)-1)+min;}
struct Rc {uint32_t LastOnlineTick; struct {int S2,SC,Switch,CH3,CH1,CH2;} Pad;};
static struct Rc RC_DBUS, RC_SBUS, RC_VTM;
#define CONTROLLER_TASK_UPDATE_TICK 10
#define ANGLE_CONTROL 0xB4
#define SPEED_CONTROL 0xF3
#define NUC_STATE_RUNNING 2
static struct {int NUC_State; uint32_t LastOnlineTick; int Pitch_ControlMode;
               float PitchDataRecieve;} NUC;
static struct {float Y;} Mouse;
'''

main = r'''
static void near(float a,float b) {assert(fabsf(a-b)<1e-4f);}
static void online(void)
{
    Gimbal.BigPitch.Motor.LastOnlineTick = tick;
    Gimbal.SmallPitch.Motor.LastOnlineTick = tick;
}
static void imuFrame(uint32_t id,float pitch)
{
    uint8_t data[8]={0};
    memcpy(data+4,&pitch,4);
    Gimbal_ReceivePitchImu(id,data);
}
int main(void)
{
    float bigHome, smallHome, before, hold;
    PitchImuFeedback_t imu;
    Gimbal_Pitch_Init();
    near(Gimbal.BigPitch.SpeedPID.kP, 2.0f);
    near(Gimbal.BigPitch.SpeedPID.kI_mdt, 4.0f*0.002f);
    near(Gimbal.SmallPitch.SpeedPID.kI_mdt, 2.0f*0.002f);
    near(Gimbal.BigPitch.PositionPID.MaxOut,15.0f);
    near(Gimbal.SmallPitch.PositionPID.MaxOut,3.1f);
    near(Gimbal.SmallPitch.SpeedPID.I_Max,0.4f);

    /* Failed enable must retry. First successful output sends only enable. */
    txFail=1;
    DM4310_MitOutput(&Gimbal.BigPitch.Motor);
    assert(txCount==0);
    txFail=0;
    Gimbal_Motor_Output();
    assert(txCount==2 && txData[0][7]==0xFC && txData[1][7]==0xFC);
    assert(txId[0]==0 && txId[1]==1);
    Gimbal_Motor_Output();
    assert(txCount==4 && txData[2][7]!=0xFC);
    Gimbal_Disable();
    assert(txData[4][7]==0xFD && txData[5][7]==0xFD);
    near(Gimbal.BigPitch.Motor.MIT_Data.TorqueFF,0);

    /* A waits for BOTH motors, homes before accepting any joystick motion. */
    Controller.isMaster=1;
    Controller.RobotState=ROBOT_STATE_A;
    Controller.PitchStick=1;
    Controller_UpdatePitchTargets();
    assert(!Controller.BigPitchReady && !Controller.SmallPitchReady);
    bigHome=uint_to_float(16224,DM_P_MIN,DM_P_MAX,16);
    smallHome=uint_to_float(22456,DM_P_MIN,DM_P_MAX,16);
    Gimbal.BigPitch.Motor.MIT_Data.RealPosRad=bigHome;
    Gimbal.SmallPitch.Motor.MIT_Data.RealPosRad=smallHome;
    online();
    for(int i=0;i<10;i++) {Controller_UpdatePitchTargets(); tick+=10; online();}
    assert(Controller.StateAPitchInitDone);
    near(Controller.View.BigPitch,bigHome);
    Controller_UpdatePitchTargets();
    near(Controller.View.BigPitch-bigHome,Controller.View.SmallPitch-smallHome);
    near(Controller.View.BigPitch-bigHome,BIG_PITCH_MANUAL_SPEED_RAD*0.01f);
    before=Controller.View.BigPitch;
    Controller.PitchStick=0;
    Controller_UpdatePitchTargets();
    near(Controller.View.BigPitch,before);
    Gimbal_Pitch_Update();
    assert(fabsf(Gimbal.BigPitch.Motor.MIT_Data.TorqueFF)<=4.0f);
    Gimbal.SmallPitch.Motor.LastOnlineTick=tick-PITCH_DM_TIMEOUT_MS-1;
    Gimbal_Pitch_Update();
    near(Gimbal.BigPitch.Motor.MIT_Data.TorqueFF,0);
    near(Gimbal.SmallPitch.Motor.MIT_Data.TorqueFF,0);
    Controller_UpdatePitchTargets();
    assert(!Controller.StateAPitchInitDone);

    /* B big axis retains DISABLE position, not the later entry position. */
    online();
    Gimbal.BigPitch.Motor.MIT_Data.RealPosRad=-0.7f;
    Controller.isMaster=0;
    Controller_UpdatePitchTargets();
    hold=Controller.BigPitchDisableHold;
    near(hold,-0.7f);
    Gimbal.BigPitch.Motor.MIT_Data.RealPosRad=-0.5f;
    Controller.isMaster=1;
    Controller.RobotState=ROBOT_STATE_B;
    Controller_UpdatePitchTargets();
    near(Controller.View.BigPitch,hold);
    assert(!Controller.SmallPitchReady);

    /* Attitude alone cannot substitute for valid angular velocity. */
    imuFrame(BOARD_COMM_SHOOTER_IMU_ATT_CANID,10.0f);
    assert(!Gimbal_ReadPitchImu(&imu));
    Controller_UpdatePitchTargets();
    assert(!Controller.SmallPitchReady);
    imuFrame(BOARD_COMM_SHOOTER_IMU_RATE_CANID,2.0f);
    assert(Gimbal_ReadPitchImu(&imu));
    near(imu.AngleRad,DEG2RAD(10));
    near(imu.RateRad,DEG2RAD(2));
    Controller_UpdatePitchTargets();
    assert(Controller.SmallPitchReady);
    near(Controller.View.SmallPitch,DEG2RAD(10));
#if DEBUG_STATE_B_MANUAL_CTRL
    Controller.PitchStick=1;
    Controller_UpdatePitchTargets();
    near(Controller.View.SmallPitch,DEG2RAD(10)+SMALL_PITCH_MANUAL_RANGE_RAD);
#else
    Controller.GimbalCtrlMode.isUseNUC=1;
    NUC.NUC_State=NUC_STATE_RUNNING;
    NUC.LastOnlineTick=tick;
    NUC.Pitch_ControlMode=ANGLE_CONTROL;
#if PITCH_NUC_INPUT_UNIT == 1
    NUC.PitchDataRecieve=20;
#else
    NUC.PitchDataRecieve=DEG2RAD(20);
#endif
    Controller_UpdatePitchTargets();
#if PITCH_NUC_INPUT_UNIT == 0
    near(Controller.View.SmallPitch,DEG2RAD(10));
#else
    near(Controller.View.SmallPitch,DEG2RAD(20));
    NUC.Pitch_ControlMode=SPEED_CONTROL;
#if PITCH_NUC_INPUT_UNIT == 1
    NUC.PitchDataRecieve=5;
#else
    NUC.PitchDataRecieve=DEG2RAD(5);
#endif
    Controller_UpdatePitchTargets();
    near(Controller.View.SmallPitch,DEG2RAD(20.05f));
#endif
#endif
    Gimbal_Pitch_Update();
    assert(fabsf(Gimbal.SmallPitch.Motor.MIT_Data.TorqueFF)<=1.0001f);
    tick+=101;
    online();
    /* Keep only ATTITUDE fresh; stale RATE must stop the small axis. */
    imuFrame(BOARD_COMM_SHOOTER_IMU_ATT_CANID,15);
    Gimbal_Pitch_Update();
    near(Gimbal.SmallPitch.Motor.MIT_Data.TorqueFF,0);
    Controller_UpdatePitchTargets();
    assert(!Controller.SmallPitchReady);
    imuFrame(BOARD_COMM_SHOOTER_IMU_RATE_CANID,0);
    Controller.PitchStick=0;
    Controller.GimbalCtrlMode.isUseNUC=0;
    Controller_UpdatePitchTargets();
    near(Controller.View.SmallPitch,DEG2RAD(15));
    /* A NaN frame must not refresh its timestamp. */
    before=(float)Gimbal.PitchImu.AngleTick;
    tick+=10;
    imuFrame(BOARD_COMM_SHOOTER_IMU_ATT_CANID,NAN);
    near((float)Gimbal.PitchImu.AngleTick,before);
    Gimbal_Pitch_Calc(&Gimbal.SmallPitch,NAN,0,0,0,1);
    near(Gimbal.SmallPitch.Motor.MIT_Data.TorqueFF,0);
    printf("PASS: enable/disable, A homing/increments, B hold, IMU timeout/recovery, torque limits (debug=%d unit=%d)\n",
           DEBUG_STATE_B_MANUAL_CTRL,PITCH_NUC_INPUT_UNIT);
    return 0;
}
'''

headers = ''.join(source(g/p) for p in [
    'UserLibrary/UniversalPID.h', 'ExHardware/UniversalMotor.h',
    'ExHardware/DM4310.h', 'ExHardware/DjiMotor.h',
    'Task/GimbalTask.h', 'Task/ControllerTask.h'])
pitch = source(g/'Task/GimbalTask.c').split('void GimbalTask(void const *argument)\n{')[0]
controller = source(g/'Task/ControllerTask.c')
helper = controller[controller.index('/* 保留原接收机优先级'):controller.index('void ControllerTask(void const *argument)\n{')]
pid = source(g/'UserLibrary/UniversalPID.c')
driver = source(g/'ExHardware/DM4310.c')

with tempfile.TemporaryDirectory(prefix='uni_hero_pitch_') as folder:
    folder = Path(folder)
    for debug, unit in [(1,0), (0,0), (0,1), (0,2)]:
        cfg = source(repo/'RobotConfig.h')
        cfg = re.sub(r'#define DEBUG_STATE_B_MANUAL_CTRL \d+', f'#define DEBUG_STATE_B_MANUAL_CTRL {debug}', cfg)
        cfg = re.sub(r'#define PITCH_NUC_INPUT_UNIT \d+', f'#define PITCH_NUC_INPUT_UNIT {unit}', cfg)
        c = folder/f'pitch_{debug}_{unit}.c'
        exe = c.with_suffix('.exe')
        c.write_text(base+cfg+headers+'\nController_t Controller;\n'+pid+driver+pitch+helper+main,encoding='utf-8')
        subprocess.run(['gcc','-std=c11','-O0','-g',str(c),'-o',str(exe),'-lm'],check=True)
        subprocess.run([str(exe)],check=True)
