#ifndef SERVICE_IBUS_H
#define SERVICE_IBUS_H

#include "types.h"

#define IBUS_CHANNEL_COUNT 14U
#define IBUS_FRAME_SIZE    32U

typedef struct
{
    u16 channel[IBUS_CHANNEL_COUNT]; /* 通道值；CH1 对应 channel[0]，依次类推 */
    u32 received_ms;
    u32 sequence;
} IbusFrame;

typedef struct
{
    u32 valid_frames;
    u32 bad_checksums;
    u32 discarded_bytes;
} IbusStats;

/* 启动串口接收前先初始化，FeedByte 在接收中断中执行。
 * GetLatest / GetStats 在短临界区内复制一致快照。
 * 错误帧不更新 received_ms；中断中禁止打印日志或调用电机接口。 */
void Ibus_Init(void);
void Ibus_FeedByte(u8 byte);
u8   Ibus_GetLatest(IbusFrame *out);
void Ibus_GetStats(IbusStats *out);

#endif /* SERVICE_IBUS_H */
