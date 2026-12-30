/* ============================================================================
 *  青软杯智能小车  v2   主控 STC89C52RC  11.0592MHz
 *  ------------------------------------------------------------------------
 *  硬件占用（必须和接线图一致）：
 *    P0        : 4 位数码管的段码（板载，共阳，低电平点亮）
 *    P2.0~P2.3 : 数码管位选（板载，低电平选通）  -> J3 (DPY-EN) 必须插上
 *    P2.4~P2.7 : 4 路循迹模块 D0（TR1 最左 ... TR4 最右）
 *    P1.0      : 左转指示灯（板载 LED1，低电平亮）
 *    P1.7      : 右转指示灯（板载 LED8，低电平亮）
 *    P1.5      : 避障提示灯（板载 LED6）
 *    P1.1~P1.4 : L298N IN1 IN2 IN3 IN4（ENA/ENB 直接接 +5V，用 IN 口做 PWM）
 *    P3.6      : 超声波 TRIG  -> 必须拔掉 J1（蜂鸣器跳线）
 *    P3.7      : 超声波 ECHO  -> 18B20/DHT11 接口必须空着
 *    P3.3/P3.4/P3.5 : 按键 K2 / K3 / K4
 *  ------------------------------------------------------------------------
 *  按键： K2 = 启动 / 停止      K3 = 切换模式      K4 = 计时清零
 *  模式： 0 待机   1 循迹(基础赛道)   2 循迹+避障   3 泊车(慢速直行到线尾停)
 *  计时： 启动后数码管显示 SSS.T（秒 + 0.1 秒），停车自动冻结
 * ==========================================================================*/
#include <reg52.h>
#include <intrins.h>

/* ---------------- 引脚 ---------------- */
sbit LED_LEFT  = P1^0;
sbit M_L1      = P1^1;
sbit M_L2      = P1^2;
sbit M_R1      = P1^3;
sbit M_R2      = P1^4;
sbit LED_OBST  = P1^5;
sbit LED_RIGHT = P1^7;

sbit TRK1 = P2^4;          /* 最左 */
sbit TRK2 = P2^5;
sbit TRK3 = P2^6;
sbit TRK4 = P2^7;          /* 最右 */

sbit SON_TRIG = P3^6;
sbit SON_ECHO = P3^7;

sbit KEY_START = P3^3;    /* K2 */
sbit KEY_MODE  = P3^4;    /* K3 */
sbit KEY_RESET = P3^5;    /* K4 */

/* ---------------- 参数（现场主要调这里） ---------------- */
#define PWM_STEPS     20    /* PWM 20 级，500us*20 = 10ms = 100Hz */
#define TRK_ON        0     /* 压黑线时 D0 = 0 -> 填 0；D0 = 1 -> 填 1 */
#define KP_ERR        6     /* 比例项（0.1 级 PWM） */
#define KD_ERR        4     /* 微分项 */
#define SPD_FAST      12    /* 直道速度 0~20 */
#define SPD_SLOW      8     /* 弯道速度 */
#define TURN_MAX      16
#define SPD_SLOW_ERR  80    /* |误差| 超过这个值算弯道 */
#define ZEBRA_EDGES   6     /* 300ms 内跳变 >= 6 次 -> 认为是终点斑马线 */
#define ZEBRA_WIN     300
#define ZEBRA_GUARD   1200  /* 起步 1.2s 内不判斑马线，避免把起跑线当终点 */
#define LOST_STOP     300   /* 泊车模式：全白持续 300ms 停车 */
#define OBST_CM       25    /* 障碍物距离阈值 */

/* ---------------- 全局 ---------------- */
volatile unsigned int  g_ms;          /* 毫秒计时 */
volatile unsigned char g_disp[4];     /* 数码管 4 位显示值 */
volatile unsigned char g_lmode, g_rmode, g_lduty, g_rduty;   /* 电机状态(ISR 用) */
volatile unsigned char g_pwm, g_scan, g_dig, g_t10;
volatile unsigned char g_flag10;      /* 10ms 控制周期标志 */

unsigned char g_mode;                 /* 0 待机 1 循迹 2 避障 3 泊车 */
unsigned char g_running;
unsigned char g_finished;
unsigned int  g_t0_run;               /* 启动时刻 */
unsigned int  g_run_ms;               /* 本次用时 */
signed char   g_last_err;
unsigned char g_edge_cnt;
unsigned int  g_edge_win;
unsigned char g_last_seg;
unsigned int  g_lost_t;               /* 泊车：开始丢线的时刻 */
unsigned int  g_avoid_t;              /* 避障动作起始时刻 */
unsigned char g_avoid_state;          /* 0 无 1 右绕 2 直行 3 回线 */
unsigned char g_seen_line;            /* 本次启动后是否已经看到过黑线 */
unsigned char g_key_raw;               /* 按键：原始 / 已稳定 */
unsigned char g_key_stable;

/* ============================ 数码管 ============================ */
static unsigned char code SEG_TAB[12] = {
    0xC0,0xF9,0xA4,0xB0,0x99,0x92,0x82,0xF8,0x80,0x90,  /* 0-9 */
    0xBF,0xFF                                            /* - 灭 */
};

static void Disp_Next(void)
{
    P2 = 0xFF;                                   /* 先关全部位选，高 4 位保持 1 */
    P0 = SEG_TAB[g_disp[g_dig] & 0x0F];
    if (g_dig == 2) P0 &= 0x7F;                  /* 第 3 位带小数点 */
    P2 = (unsigned char)(0xF0 | (0x0F & ~(1 << g_dig)));
    g_dig++;
    if (g_dig >= 4) g_dig = 0;
}

/* ============================ 电机 ============================ */
static void Motor_Set(int l, int r)
{
    if (l > 100) l = 100;
    if (l < -100) l = -100;
    if (r > 100) r = 100;
    if (r < -100) r = -100;

    if (l > 0)      { g_lduty = (unsigned char)((l * PWM_STEPS) / 100); g_lmode = 1; }
    else if (l < 0) { g_lduty = (unsigned char)((-l * PWM_STEPS) / 100); g_lmode = 2; }
    else            { g_lduty = 0; g_lmode = 0; }

    if (r > 0)      { g_rduty = (unsigned char)((r * PWM_STEPS) / 100); g_rmode = 1; }
    else if (r < 0) { g_rduty = (unsigned char)((-r * PWM_STEPS) / 100); g_rmode = 2; }
    else            { g_rduty = 0; g_rmode = 0; }
}

static void Motor_Stop(void)
{
    g_lduty = 0; g_rduty = 0;
    g_lmode = 3; g_rmode = 3;        /* 3 = 刹车，两脚同时拉高 */
}

static void Motor_Coast(void)
{
    g_lduty = 0; g_rduty = 0;
    g_lmode = 0; g_rmode = 0;
}

/* ============================ 定时器 ============================ */
static void Timer0_ISR(void) interrupt 1 using 1      /* 500us: PWM + 数码管扫描 */
{
    TH0 = 0xFE; TL0 = 0x33;

    if (g_lmode == 3) { M_L1 = 1; M_L2 = 1; }
    else if (g_pwm < g_lduty) {
        if (g_lmode == 1) { M_L1 = 1; M_L2 = 0; }
        else if (g_lmode == 2) { M_L1 = 0; M_L2 = 1; }
        else { M_L1 = 0; M_L2 = 0; }
    } else { M_L1 = 0; M_L2 = 0; }

    if (g_rmode == 3) { M_R1 = 1; M_R2 = 1; }
    else if (g_pwm < g_rduty) {
        if (g_rmode == 1) { M_R1 = 1; M_R2 = 0; }
        else if (g_rmode == 2) { M_R1 = 0; M_R2 = 1; }
        else { M_R1 = 0; M_R2 = 0; }
    } else { M_R1 = 0; M_R2 = 0; }

    g_pwm++;
    if (g_pwm >= PWM_STEPS) g_pwm = 0;

    g_scan++;
    if (g_scan >= 4) { g_scan = 0; Disp_Next(); }

    g_t10++;
    if (g_t10 >= 20) { g_t10 = 0; g_flag10 = 1; }
}

static void Timer2_ISR(void) interrupt 5 using 2      /* 50ms 基准，自动重装，无漂移 */
{
    TF2 = 0;
    g_ms += 50;
}

/* ============================ 循迹 ============================ */
static unsigned char Track_Read(void)
{
    unsigned char v = 0;
#if TRK_ON
    if (TRK1) v |= 0x08;
    if (TRK2) v |= 0x04;
    if (TRK3) v |= 0x02;
    if (TRK4) v |= 0x01;
#else
    if (!TRK1) v |= 0x08;
    if (!TRK2) v |= 0x04;
    if (!TRK3) v |= 0x02;
    if (!TRK4) v |= 0x01;
#endif
    return v;
}

static signed char Track_Err(unsigned char v)         /* -300 ~ +300，127 = 丢线 */
{
    signed char sum = 0;
    unsigned char n = 0;
    if (v & 0x08) { sum -= 3; n++; }
    if (v & 0x04) { sum -= 1; n++; }
    if (v & 0x02) { sum += 1; n++; }
    if (v & 0x01) { sum += 3; n++; }
    if (n == 0) return 127;
    return (signed char)((sum * 100) / (signed char)n);
}

/* ============================ 超声波 ============================ */
static unsigned int Sonic_Read(void)                  /* 返回 cm，999 = 超时 */
{
    unsigned int t, guard;

    SON_TRIG = 0;
    TH1 = 0; TL1 = 0;
    SON_TRIG = 1;
    _nop_(); _nop_(); _nop_(); _nop_(); _nop_();
    _nop_(); _nop_(); _nop_(); _nop_(); _nop_();
    SON_TRIG = 0;

    TR1 = 1;
    guard = 0;
    while (!SON_ECHO) {                               /* 等回波拉高，约 5ms 超时 */
        if (++guard > 400) { TR1 = 0; return 999; }
    }
    TH1 = 0; TL1 = 0;
    guard = 0;
    while (SON_ECHO) {                                /* 等回波拉低，约 50ms 超时 */
        if (++guard > 4000) { TR1 = 0; return 999; }
    }
    TR1 = 0;

    t = ((unsigned int)TH1 << 8) | TL1;
    return (unsigned int)((unsigned long)t * 17UL / 1000UL);
}

/* ============================ 显示刷新 ============================ */
static void Disp_Update(unsigned int ms)
{
    unsigned int tenth = ms / 100;
    unsigned int sec;
    if (tenth > 9999) tenth = 9999;
    sec = tenth / 10;
    g_disp[0] = (unsigned char)(sec / 100);
    g_disp[1] = (unsigned char)((sec / 10) % 10);
    g_disp[2] = (unsigned char)(sec % 10);
    g_disp[3] = (unsigned char)(tenth % 10);
}

/* ============================ 初始化 ============================ */
static void Sys_Init(void)
{
    P0 = 0xFF;
    P1 = 0xFF;
    P2 = 0xFF;
    P3 = 0xFF;

    Motor_Coast();

    TMOD = 0x11;                 /* T0,T1 都是 16 位定时 */
    TH0 = 0xFE; TL0 = 0x33;
    TR0 = 1;
    ET0 = 1;

    T2CON = 0x00;                /* T2 16 位自动重装 */
    RCAP2H = 0x4C;               /* 46080 计数 = 50ms */
    RCAP2L = 0x00;
    TH2 = 0x4C; TL2 = 0x00;
    TR2 = 1;
    ET2 = 1;

    EA = 1;
}

/* ============================ 按键 ============================ */
static unsigned char Key_Read(void)                   /* bit0 start, bit1 mode, bit2 reset */
{
    unsigned char k = 0;
    if (!KEY_START) k |= 0x01;
    if (!KEY_MODE)  k |= 0x02;
    if (!KEY_RESET) k |= 0x04;
    return k;
}

static void Key_Task(void)                             /* 2 次读数一致才认，滤掉抖动 */
{
    unsigned char k = Key_Read();
    unsigned char press;

    if (k != g_key_raw) { g_key_raw = k; return; }
    press = (unsigned char)(k & (unsigned char)~g_key_stable);
    g_key_stable = k;

    if (!press) return;

    if (press & 0x01) {                               /* 启动 / 停止 */
        if (!g_running) {
            g_running = 1;
            g_finished = 0;
            g_t0_run = g_ms;
            g_run_ms = 0;
            g_last_err = 0;
            g_edge_cnt = 0;
            g_edge_win = g_ms;
            g_avoid_state = 0;
            g_seen_line = 0;
            g_lost_t = 0;
            if (g_mode == 0) g_mode = 1;
        } else {
            g_running = 0;
            g_run_ms = (unsigned int)(g_ms - g_t0_run);
            Motor_Stop();
        }
    }
    if (press & 0x02) {                               /* 切换模式 */
        if (!g_running) {
            g_mode++;
            if (g_mode > 3) g_mode = 0;
        }
    }
    if (press & 0x04) {                               /* 计时清零 */
        if (!g_running) {
            g_t0_run = g_ms;
            g_run_ms = 0;
            g_finished = 0;
        }
    }
}

/* ============================ 主循环 ============================ */
void main(void)
{
    unsigned int last_sonic = 0;
    unsigned int dist = 999;
    unsigned int now;

    Sys_Init();
    g_mode = 0;
    g_running = 0;

    while (1) {
        Key_Task();
        now = g_ms;

        if (g_running) {
            g_run_ms = (unsigned int)(now - g_t0_run);
            Disp_Update(g_run_ms);
        } else if (g_finished) {
            Disp_Update(g_run_ms);
        } else {
            Disp_Update(0);
        }

        if (!g_flag10) continue;
        g_flag10 = 0;

        if (!g_running) { Motor_Stop(); continue; }

        /* ---------------- 循迹 / 避障 ---------------- */
        {
            unsigned char v = Track_Read();
            signed char err;
            int deriv, turn, base, l, r;

            /* 终点斑马线：短时间大量黑白跳变 */
            if (v != g_last_seg) { g_last_seg = v; g_edge_cnt++; }
            if ((unsigned int)(now - g_edge_win) >= ZEBRA_WIN) {
                g_edge_win = now;
                if (g_edge_cnt >= ZEBRA_EDGES && (now - g_t0_run) > ZEBRA_GUARD) {
                    Motor_Stop();
                    g_running = 0;
                    g_finished = 1;
                    g_run_ms = (unsigned int)(now - g_t0_run);
                    g_edge_cnt = 0;
                    continue;
                }
                g_edge_cnt = 0;
            }

            if (v) g_seen_line = 1;

            /* 泊车模式：先看到线，再丢线 300ms 就停 */
            if (g_mode == 3) {
                if (g_seen_line && v == 0) {
                    if (g_lost_t == 0) g_lost_t = now;
                    if ((unsigned int)(now - g_lost_t) >= LOST_STOP) {
                        Motor_Stop();
                        g_running = 0;
                        g_finished = 1;
                        g_run_ms = (unsigned int)(now - g_t0_run);
                        g_lost_t = 0;
                        continue;
                    }
                } else {
                    g_lost_t = 0;
                }
                Motor_Set(30, 30);                    /* 泊车段慢速直行 */
                LED_LEFT = 1; LED_RIGHT = 1;
                continue;
            }

            /* 避障：超声 < 阈值时绕行 */
            if (g_mode == 2) {
                if ((unsigned int)(now - last_sonic) >= 100) {
                    last_sonic = now;
                    dist = Sonic_Read();
                }
                if (g_avoid_state == 0 && dist < OBST_CM) {
                    g_avoid_state = 1;
                    g_avoid_t = now;
                }
                if (g_avoid_state) {
                    if (g_avoid_state == 1) {          /* 右打方向绕开 */
                        Motor_Set(70, 20);
                        if ((unsigned int)(now - g_avoid_t) > 400) { g_avoid_state = 2; g_avoid_t = now; }
                    } else if (g_avoid_state == 2) {   /* 直行通过 */
                        Motor_Set(55, 55);
                        if ((unsigned int)(now - g_avoid_t) > 350) { g_avoid_state = 3; g_avoid_t = now; }
                    } else {                           /* 左打方向回线 */
                        Motor_Set(20, 70);
                        if ((unsigned int)(now - g_avoid_t) > 400) g_avoid_state = 0;
                    }
                    if ((now / 150) & 1) LED_OBST = 0; else LED_OBST = 1;
                    continue;
                }
                LED_OBST = 1;
            }

            err = Track_Err(v);
            if (err == 127) err = (g_last_err < 0) ? -300 : 300;   /* 丢线：沿上次方向满舵 */
            deriv = (int)err - (int)g_last_err;
            g_last_err = err;

            turn = (KP_ERR * (int)err) / 100 + (KD_ERR * deriv) / 100;
            if (turn > TURN_MAX) turn = TURN_MAX;
            if (turn < -TURN_MAX) turn = -TURN_MAX;

            base = (err > SPD_SLOW_ERR || err < -SPD_SLOW_ERR) ? SPD_SLOW : SPD_FAST;

            l = base - turn;
            r = base + turn;
            if (l < -4) l = -4;                        /* 内侧轮允许轻微反转，过急弯 */
            if (r < -4) r = -4;
            if (l > PWM_STEPS) l = PWM_STEPS;
            if (r > PWM_STEPS) r = PWM_STEPS;

            Motor_Set(l * 5, r * 5);                   /* 换算到 -100~100 */

            /* 转向灯：转弯时对应一侧亮 */
            if (turn > 4)       { LED_RIGHT = 0; LED_LEFT = 1; }
            else if (turn < -4) { LED_LEFT = 0; LED_RIGHT = 1; }
            else                { LED_LEFT = 1; LED_RIGHT = 1; }
        }
    }
}