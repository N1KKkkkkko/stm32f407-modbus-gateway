/* 外部 Flash 由本任务独占。队列传递池块所有权，补传使用独立单条缓冲。 */
#include <string.h>
#include "main.h"
#include "app_tasks.h"
#include "offline_log.h"
#include "slave_config.h"

#define FLASH_SERVICE_MS        50U
#define FLASH_RETRY_MS         500U
#define FLASH_WRITE_ATTEMPTS     3U

typedef enum
{
    HISTORY_EMPTY,
    HISTORY_READY,
    HISTORY_CONFIRMED
} HistoryState_t;

static OfflineItem_t s_history;
static volatile HistoryState_t s_history_state;
static uint8_t s_mounted;

/* 入队成功后，Net 不得再读写或释放此块。去掉已收到 PUBACK 的前缀。 */
uint8_t Flash_Enqueue(DataBlock_t *block, uint8_t first)
{
    FlashData_t msg;
    uint8_t count;

    if (block == NULL || block->data_count > DATA_PER_BLOCK ||
        first >= block->data_count || Queue_FlashDataHandle == NULL)
    {
        return 0U;
    }
    count = block->data_count - first;
    if (first != 0U)
    {
        memmove(block->data, &block->data[first], count * sizeof(block->data[0]));
        block->data_count = count;
    }
    msg.data_ptr = block;
    if (osMessageQueuePut(Queue_FlashDataHandle, &msg, 0U, 0U) != osOK)
    {
        return 0U;
    }
    APP_DEBUG_ADD(net_to_flash, count);
    return 1U;
}

/* READY 期间 Flash 不会改动缓冲。发送失败保持 READY，下一周期重试。 */
const DeviceData_Rx_Data_t *Flash_HistoryPeek(void)
{
    if (s_history_state == HISTORY_READY)
    {
        __DMB();
        return &s_history.sample;
    }
    return NULL;
}

void Flash_HistoryConfirm(void)
{
    if (s_history_state == HISTORY_READY)
    {
        __DMB();
        s_history_state = HISTORY_CONFIRMED;
    }
}

static void Flash_ReportError(OfflineResult_t result)
{
    APP_DEBUG_SET(flash_last_error, result);
    APP_DEBUG_ADD(flash_errors, 1U);
    if (result == LOG_IO_ERROR)
    {
        /* 写入结果不确定时重新扫描，不能凭 RAM 游标决定下一次擦除。 */
        s_mounted = 0U;
        APP_DEBUG_SET(flash_ready, 0U);
    }
}

static uint8_t Flash_Mount(void)
{
    W25Q64_Status_t status = W25Q64_Init();
    APP_DEBUG_SET(flash_driver_status, status);
    /* 先唤醒 Pollin，避免配置加载依赖整片离线日志扫描。 */
    SlaveConfig_Start(status == W25Q64_STATUS_OK);
    if (status != W25Q64_STATUS_OK || OfflineLog_Mount() != LOG_OK)
    {
        Flash_ReportError(LOG_IO_ERROR);
        return 0U;
    }
    s_mounted = 1U;
    APP_DEBUG_SET(flash_ready, 1U);
    APP_DEBUG_SET(flash_pending, OfflineLog_Count());
    return 1U;
}

static void Flash_ServiceHistory(void)
{
    OfflineResult_t result;

    if (s_history_state == HISTORY_CONFIRMED)
    {
        result = OfflineLog_Ack(&s_history);
        if (result == LOG_OK)
        {
            APP_DEBUG_ADD(flash_replayed, 1U);
        }
        else if (result == LOG_IO_ERROR)
        {
            Flash_ReportError(result);
            return;
        }
        /* 若上次写入确认后回读失败，重新挂载时可能已经指向下一条。
         * Ack 校验序号和下标，旧确认绝不能消费下一条。 */
        s_history_state = HISTORY_EMPTY;
    }
    if (s_history_state == HISTORY_EMPTY && OfflineLog_Count() != 0U)
    {
        result = OfflineLog_Peek(&s_history);
        if (result == LOG_OK)
        {
            __DMB();
            s_history_state = HISTORY_READY;
        }
        else
        {
            if (result == LOG_CORRUPT)
            {
                APP_DEBUG_ADD(flash_bad_slots, 1U);
            }
            Flash_ReportError(result);
        }
    }
}

static void Flash_SaveBlock(DataBlock_t *block)
{
    OfflineResult_t result;
    uint32_t attempt;

    for (attempt = 0U; attempt < FLASH_WRITE_ATTEMPTS; attempt++)
    {
        if (attempt != 0U)
        {
            osDelay(pdMS_TO_TICKS(FLASH_RETRY_MS));
        }
        if (!s_mounted && !Flash_Mount())
        {
            continue;
        }
        result = OfflineLog_Append(block);
        if (result == LOG_OK)
        {
            APP_DEBUG_ADD(flash_saved, block->data_count);
            return;
        }
        Flash_ReportError(result);
        if (result != LOG_IO_ERROR)
        {
            break;
        }
    }
    /* 满盘保护旧数据。持续故障时有界重试，不能永久扣住全部采集块。 */
    APP_DEBUG_ADD(flash_dropped, block->data_count);
}

void Task_FStorage_Run(void *argument)
{
    FlashData_t msg;
    (void)argument;

    for (;;)
    {
        if (!s_mounted && !Flash_Mount())
        {
            osDelay(pdMS_TO_TICKS(FLASH_RETRY_MS));
        }
        /* 每轮至多处理一个实例表请求，仍给补传和离线写入服务机会。 */
        SlaveConfig_Service();
        if (s_mounted)
        {
            Flash_ServiceHistory();
            APP_DEBUG_SET(flash_pending, OfflineLog_Count());
        }
        if (osMessageQueueGet(Queue_FlashDataHandle, &msg, NULL,
                              pdMS_TO_TICKS(FLASH_SERVICE_MS)) == osOK &&
            msg.data_ptr != NULL)
        {
            Flash_SaveBlock(msg.data_ptr);
            DeviceData_QueueRelease(msg.data_ptr);
        }
    }
}
