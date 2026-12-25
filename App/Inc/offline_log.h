#ifndef OFFLINE_LOG_H
#define OFFLINE_LOG_H

#include "app_message.h"
#include "W25Q64_SPI.h"

/* 前 64 KiB 含实例表 A/B 及预留空间。修改分区前需先导出旧数据。 */
#define OFFLINE_FLASH_BASE      W25Q64_BLOCK_SIZE
#define OFFLINE_FLASH_END       W25Q64_CAPACITY

typedef enum
{
    LOG_OK = 0,
    LOG_EMPTY,
    LOG_FULL,
    LOG_IO_ERROR,
    LOG_CORRUPT,
    LOG_FOREIGN,
    LOG_INVALID
} OfflineResult_t;

/* 仅 Task_FStorage 调用。Peek 不消费，收到 PUBACK 才能 Ack。 */
typedef struct
{
    DeviceData_Rx_Data_t sample;
    uint32_t sequence;
    uint8_t index;
} OfflineItem_t;

OfflineResult_t OfflineLog_Mount(void);
OfflineResult_t OfflineLog_Append(const DataBlock_t *block);
OfflineResult_t OfflineLog_Peek(OfflineItem_t *item);
OfflineResult_t OfflineLog_Ack(const OfflineItem_t *item);
uint32_t OfflineLog_Count(void);

#endif
