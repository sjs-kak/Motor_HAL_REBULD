#ifndef APP_RC_CONTROL_H
#define APP_RC_CONTROL_H

#include "types.h"

typedef enum
{
    RC_WAIT_SIGNAL = 0,
    RC_DISARMED,
    RC_WAIT_NEUTRAL,
    RC_STOPPED,
    RC_DRIVING,
    RC_FAILSAFE
} RcState;

typedef struct
{
    RcState state;
    u16 throttle_us;    /* 油门原始值（µs），当前为左摇杆上下 CH3 */
    u16 steering_us;    /* 转向原始值（µs），当前为左摇杆左右 CH4 */
    u16 enable_us;      /* 使能开关原始值（µs），当前为 SWA / CH5 */
    s32 throttle;      /* -1000..1000；正数前进，负数后退 */
    s32 steering;      /* -1000..1000；正数车头右转，负数车头左转 */
    s32 target_left;   /* 左侧目标脉冲频率（Hz），带方向符号 */
    s32 target_right;  /* 右侧目标脉冲频率（Hz），带方向符号 */
    u32 frame_age_ms;  /* 最近有效帧距今的时间（ms） */
    u8 need_enable_low; /* 非 0 表示必须先把使能开关拨到低位 */
} RcControlStatus;

/* 仅在主循环上下文调用：Motion_Init() 后初始化，每轮主循环调用 Tick。
 * 本模块不延时、不打印日志、不包含 HAL 头文件，也不在中断中下发电机命令。 */
void RcControl_Init(u32 nowMs);
void RcControl_Tick(u32 nowMs);
void RcControl_GetStatus(RcControlStatus *out);
const char *RcControl_StateName(RcState state);

#endif /* APP_RC_CONTROL_H */
