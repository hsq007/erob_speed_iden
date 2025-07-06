#include "motor_control.h"
#include <iostream>
#include <unistd.h>
#include <fcntl.h>
#include <cstdio>
#include <termios.h>
#include "friction_identify.h"
#include "yzdn_math.h"
#include "lpf.h"
#include "log.h"

// #define MOTOR_EN_FRIC_IDEN // 启动摩檫力辨识

// 模组的参数
#define MOTOR_CURRENT_BASE (5.4f) // 电机的电流基值=额定电流A
#define MOTOR_ENCODER_SIM  (524288.0f) // 编码为线数
#define MOTOR_ENCODER_SIM_DIV (1.0f/MOTOR_ENCODER_SIM) // 编码器线数的倒数
#define MOTOR_K_RADPS2SIMPS   (MOTOR_ENCODER_SIM * 1.0F / YZDN_MATH_2PI) // 弧度每秒换算为脉冲每秒

// 电机控制结构体
typedef struct
{
    float dt;         // 控制周期 s
    float time;       // 时间 s
    uint16_t  tick;   // 计数
    // 速度控制参数
    float speed_ref;  // 速度目标值 rpm
    float speed_max;  // 最大速度限制 rpm
    // 电机控制参数
    float current_ref; // 电流目标值 mA
    float current_offset; // 电流前馈 mA
    float current_max; // 最大电流限制 mA
    // 反馈参数
    float current_fbk; // 电流反馈 mA
    float speed_fbk;   // 速度反馈 rad/s
    float speed_fbk_rpm; // 速度反馈 rpm
    float angle_fbk;   // 角度反馈 rad
    float angle_fbk_deg; // 角度反馈 deg
    // 摩擦和重力补偿
    uint8_t en_fric_comp; // 打开摩檫力补偿 0x01=开启
    uint8_t en_fric;     // 开启摩檫力补偿 0x01=开启
    float current_fric; // 摩擦力补偿电流 mA
    float current_gravity; // 重力补偿电流 mA
    // 电机参数
    float current_base;    // 电流基值 A
    ST_LPF lpf_current; // 电流低通滤波
    // 电机反馈参数
    txpdo_t fbk_raw;  // 电机反馈参数原始值
    rxpdo_t cmd_raw;  // 电机指令原始值
    // 延时
    float delay;
}MOTOR_CTRL_t, *MOTOR_CTRL_h;

void MOTOR_CTRL_key(void);


MOTOR_CTRL_t g_motor_ctrl;
FILE *p_file_log = NULL; // 日志文件
FILE *p_data =NULL; // 数据文件

// 电机控制参数初始化
void MOTOR_CTRL_init(void)
{
    MOTOR_CTRL_t *h =&g_motor_ctrl;
    h->current_ref = 0.0f;
    h->current_base = MOTOR_CURRENT_BASE;
    h->speed_ref = 0.0f;
    h->current_max = 5400.0f;
    lpf_init(&h->lpf_current, 0.2f);
    Friction_Identify_init();

    // 电机控制模式配置
    h->cmd_raw.controlword = 0x000F;
    h->cmd_raw.torque_slope = 0x00;
    h->cmd_raw.max_torque = h->current_max / h->current_base;
    #ifdef MOTOR_EN_FRIC_IDEN
    h->cmd_raw.mode_of_operation = 0x03; // 控制模式 0X03=PV, 0X04=PT
    h->en_fric = 0x01;
    h->en_fric_comp = 0x00;
    #else
    h->cmd_raw.mode_of_operation = 0x03; // 控制模式 0X03=PV, 0X04=PT
    h->en_fric = 0x00;
    h->en_fric_comp = 0x01;
    #endif
    h->cmd_raw.padding = 0x00;
    h->cmd_raw.speed_limit = MOTOR_ENCODER_SIM; // 最大转速
    h->cmd_raw.speed_limit_2 = MOTOR_ENCODER_SIM;
    h->cmd_raw.accelerate_up = 2000000; // 加速度限制
    h->cmd_raw.accelerate_down = 2000000;

    // 日志文件
    p_file_log = fopen("log.txt", "w");
    if (p_file_log == NULL) 
    {
        ECAT_LOG("can not open log.txt\n");
        return;
    }
    p_data = fopen("data.txt", "w");
    if (p_data == NULL) 
    {
        ECAT_LOG("can not open data.txt\n");
        return;
    }
}


// 电机控制函数 dt 控制周期s
void MOTOR_CTRL_step(float dt)
{
    MOTOR_CTRL_h h_m = &g_motor_ctrl;
    h_m->dt = dt;
    txpdo_t *h_tx = &h_m->fbk_raw;
    rxpdo_t *h_rx = &h_m->cmd_raw;
    h_m->tick ++;

    // 键盘控制
    MOTOR_CTRL_key();
    
    // 反馈数据
    h_m->time           += h_m->dt;
    h_m->angle_fbk      = h_tx->actual_position * MOTOR_ENCODER_SIM_DIV * YZDN_MATH_2PI;
    h_m->angle_fbk_deg  = h_m->angle_fbk * YZDN_MATH_K_RAD2DEG;
    h_m->speed_fbk      = h_tx->actual_velocity * MOTOR_ENCODER_SIM_DIV * YZDN_MATH_2PI;
    h_m->speed_fbk_rpm  = h_m->speed_fbk * YZDN_MATH_K_RADPS2RPM;
    h_m->current_fbk    = h_tx->actual_torque * h_m->current_base;
    lpf_step(&h_m->lpf_current, h_m->current_fbk, h_m->dt);

    // 设置电机控制参数
    h_rx->target_torque = h_m->current_ref / h_m->current_base; // 电机的电流指令 标幺值 千分比
    h_rx->torque_offset = h_m->current_offset / h_m->current_base;
    h_rx->speed_target  = h_m->speed_ref * YZDN_MATH_K_RPM2RADPS * MOTOR_K_RADPS2SIMPS; // 速度目标值puls/s

    // 摩檫力辨识
    if(h_m->en_fric)
    {
        Friction_Identify_step(h_m->dt, h_m->speed_fbk_rpm, h_m->lpf_current.output, 0.0f);
        h_m->speed_ref = Friction_Identify_get_spd_ref();
    }

    // 方波速度目标值 用于辨识
    h_m->delay += h_m->dt;
    float period = 6.0f;
    if(h_m->delay > period)
    {
        h_m->delay = 0.0f;
    }
    if(h_m->delay > 0.5f * period)
    {
        h_m->speed_ref = 2.0f;
    }
    else
    {
        h_m->speed_ref = -2.0f;
    }

    // 摩檫力补偿
    h_m->current_fric = Friction_Identify_compensate_step(h_m->speed_fbk_rpm);
    h_m->current_gravity = Gravity_compensate_step(h_m->angle_fbk_deg);
    if(h_m->en_fric_comp)
    {
        h_m->current_offset = h_m->current_fric + h_m->current_gravity;
    }

    float current_max = Friction_Identify_get_current_max();
    float current_min = Friction_Identify_get_current_min();

    // 打印电机控制和运行参数
    if (h_m->tick % 500 == 0) // 1 Hz
    {
        ECAT_LOG("spd_ref:%.1f, i_ref:%.1f, i_offset:%.1f, s:0x%04x, angle:%.1f, spd:%.1f, i:%.1f,%.1f, i_fric:%.1f, i_gravity:%.1f\n", 
            h_m->speed_ref,
            h_m->current_ref, h_m->current_offset, 
            h_tx->statusword, 
            h_m->angle_fbk_deg, h_m->speed_fbk_rpm, 
            h_m->current_fbk, h_m->lpf_current.output,
            h_m->current_fric, h_m->current_gravity);
    }
    // 记录日志 500Hz
    if(0x00 == Friction_Identify_get_finish())
    {
        // if(h_m->tick % 10 == 0)
        if(1)
        {
            fprintf(p_data, "%.3f, %.3f, %.3f, %.1f, %.1f\n", 
                h_m->time, h_m->speed_ref, h_m->speed_fbk_rpm, h_m->current_fbk, h_m->lpf_current.output);
        }
    }
}

// 用于非阻塞读取键盘输入的函数
int kbhit(void) 
{
    struct termios oldt, newt;
    int ch;
    int oldf;

    tcgetattr(STDIN_FILENO, &oldt);
    newt = oldt;
    newt.c_lflag &= ~(ICANON | ECHO);
    tcsetattr(STDIN_FILENO, TCSANOW, &newt);
    oldf = fcntl(STDIN_FILENO, F_GETFL, 0);
    fcntl(STDIN_FILENO, F_SETFL, oldf | O_NONBLOCK);

    ch = getchar();

    tcsetattr(STDIN_FILENO, TCSANOW, &oldt);
    fcntl(STDIN_FILENO, F_SETFL, oldf);

    if (ch != EOF) {
        ungetc(ch, stdin);
        return 1;
    }

    return 0;
}

// 键盘控制函数
void MOTOR_CTRL_key(void)
{
    if (kbhit()) 
    {
        char ch = getchar();
        MOTOR_CTRL_h h_m = &g_motor_ctrl;
        KEY_LOG("input cmd:%c\n",ch);
        switch(ch)
        {
            case 'w':
            {
                h_m->current_ref += 10.0f;
                h_m->speed_ref += 1.0f;
                break;
            }
            case 's':
            {
                h_m->current_ref -= 10.0f;
                h_m->speed_ref -= 1.0f;
                break;
            }
            case 'q':
            {
                h_m->current_offset += 10.0f;
                break;
            }
            case 'a':
            {
                h_m->current_offset -= 10.0f;
                break;
            }
            case 'b':
            {
                h_m->current_ref = 0.0f;
                h_m->current_offset = 0.0f;
                h_m->speed_ref = 0.0f;
                break;
            }
            // 打开摩檫力补偿
            case 'f':
            {
                h_m->en_fric_comp = (0x01 - h_m->en_fric_comp);
                KEY_LOG("en_fric_comp:%d\n", h_m->en_fric_comp);
                break;
            }
            case 'c':
            {
                h_m->en_fric = 0x01 - h_m->en_fric;
                KEY_LOG("en_fric:%d\n", h_m->en_fric);
                break;
            }
            case 'j':
            {
                float gain = Friction_Identify_get_gain() + 0.01f;
                Friction_Identify_set_gain(gain);
                KEY_LOG("fric gain:%.3f\n", gain);
                break;
            }
            case 'k':
            {
                float gain = Friction_Identify_get_gain() - 0.01f;
                Friction_Identify_set_gain(gain);
                KEY_LOG("fric gain:%.3f\n", gain);
                break;
            }

            case 'n':
            {
                float gain = Friction_Identify_get_gravity_gain() + 0.01f;
                Friction_Identify_set_gravity_gain(gain);
                KEY_LOG("gravity gain:%.3f\n", gain);
                break;
            }
            case 'm':
            {
                float gain = Friction_Identify_get_gravity_gain() - 0.01f;
                Friction_Identify_set_gravity_gain(gain);
                KEY_LOG("gravity gain:%.3f\n", gain);
                break;
            }
            default:
            {
                KEY_LOG("-------------------------------\n");
                KEY_LOG("press key to control motor:\n");
                KEY_LOG("w: ref     + 10, spd_ref   +1,\n");
                KEY_LOG("s: ref     - 10, spd_ref   -1,\n");
                KEY_LOG("a: offset  + 10\n");
                KEY_LOG("w: offset  - 10\n");
                KEY_LOG("j: fric_gain    + 0.01\n");
                KEY_LOG("k: fric_gain    - 0.01\n");
                KEY_LOG("n: gravity_gain + 0.01\n");
                KEY_LOG("m: gravity_gain - 0.01\n");
                KEY_LOG("b: stop\n");
                KEY_LOG("f: en_fric_comp\n");
                KEY_LOG("c: en_fric_c\n");
                KEY_LOG("-------------------------------\n");
                break;
            }
        }
    }
}

// 更新电机反馈参数 fbk
void MOTOR_CTRL_set_fbk_raw(txpdo_t fbk)
{
    MOTOR_CTRL_h h_m = &g_motor_ctrl;
    h_m->fbk_raw = fbk;
}

// 读取发送给电机的控制参数
rxpdo_t MOTOR_CTRL_get_cmd(void)
{
    MOTOR_CTRL_h h_m = &g_motor_ctrl;
    return h_m->cmd_raw;
}