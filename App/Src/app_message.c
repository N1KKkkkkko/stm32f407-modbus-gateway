/***********************************************************************
文件名称：app_message.c
功    能：任务间通信消息队列出队入队函数API
编写时间：2026-11-28
编 写 人：N1ghtoo
注    意：
***********************************************************************/
#include "FreeRTOS.h"
#include "task.h"
#include "cmsis_os.h"

#include <string.h>

#include "app_tasks.h"

volatile AppDebug_t g_app_debug;

#define DEVICE_DATA_RS485_CAPACITY DATA_PER_BLOCK

static DataBlock_t devicedata_pool[DEVICE_DATA_POOL_BLOCK_COUNT];
static uint8_t devicedata_pool_used[DEVICE_DATA_POOL_BLOCK_COUNT];
static DataBlock_t *DeviceData_Batch = NULL;
static uint32_t s_batch_start;
#define BATCH_TIMEOUT_MS  2000U

/* 在临界区内从静态池取得一个空闲数据块。 */
static DataBlock_t *DeviceData_BlockAllocLocked(void)
{
    uint32_t index;

    for (index = 0U; index < DEVICE_DATA_POOL_BLOCK_COUNT; index++)
    {
        if (devicedata_pool_used[index] == 0U)
        {
            devicedata_pool_used[index] = 1U;
            (void)memset(
                &devicedata_pool[index],
                0,
                sizeof(DataBlock_t));
            return &devicedata_pool[index];
        }
    }

    return NULL;
}

/* 在临界区内取得当前生产块，没有空闲块时返回NULL。 */
static DataBlock_t *DeviceData_BatchGetLocked(void)
{
    if (DeviceData_Batch == NULL)
    {
        DeviceData_Batch = DeviceData_BlockAllocLocked();
    }

    return DeviceData_Batch;
}

/* 批次填满后交出当前块指针，由Task_Net负责消费和归还。 */
static DataBlock_t *DeviceData_PrepareSubmit(void)
{
    DataBlock_t *ready = NULL;

    taskENTER_CRITICAL();
    if ((DeviceData_Batch != NULL) &&
        (DeviceData_Batch->data_count >= DEVICE_DATA_RS485_CAPACITY))
    {
        ready = DeviceData_Batch;
        DeviceData_Batch = NULL;
    }
    taskEXIT_CRITICAL();

    return ready;
}

/* 将单条RS485数据写入批次，满9条后统一提交。 */
void DeviceData_QueueDeviceSample(const DeviceData_Rx_Data_t *sample)
{
    DataBlock_t *block;
    DataBlock_t *ready;
    DeviceData_Rx_t queue_item;

    if ((sample == NULL) || (Queue_DeviceData_RxHandle == NULL))
    {
        return;
    }

    taskENTER_CRITICAL();
    block = DeviceData_BatchGetLocked();
    if ((block != NULL) &&
        (block->data_count < DEVICE_DATA_RS485_CAPACITY))
    {
        if (block->data_count == 0U)
        {
            s_batch_start = osKernelGetTickCount();
        }
        block->data[block->data_count] = *sample;
        block->data_count++;
        APP_DEBUG_SET(
            rs485_batch_count,
            block->data_count);
    }
    else
    {
        APP_DEBUG_ADD(pool_dropped, 1U);
    }
    taskEXIT_CRITICAL();

    ready = DeviceData_PrepareSubmit();
    if (ready != NULL)
    {
        queue_item.data_ptr = ready;
        while (osMessageQueuePut(
                   Queue_DeviceData_RxHandle,
                   &queue_item,
                   0U,
                   osWaitForever) != osOK)
        {
            osDelay(1U);
        }

        APP_DEBUG_SET(
            queue_items,
            osMessageQueueGetCount(Queue_DeviceData_RxHandle));
        APP_DEBUG_SET(rs485_batch_count, 0U);
    }
}

/* 从设备数据队列读取一个数据块指针。 */
uint8_t DeviceData_QueueGet(
    DeviceData_Rx_t *item,
    uint32_t timeout_tick)
{
    DeviceData_Rx_t received = {NULL};

    if ((item == NULL) || (Queue_DeviceData_RxHandle == NULL))
    {
        return 0U;
    }

    item->data_ptr = NULL;
    APP_DEBUG_SET(net_waiting_queue, 1U);
    if (osMessageQueueGet(
            Queue_DeviceData_RxHandle,
            &received,
            NULL,
            timeout_tick) == osOK)
    {
        item->data_ptr = received.data_ptr;
        APP_DEBUG_SET(net_waiting_queue, 0U);
        APP_DEBUG_SET(
            queue_items,
            osMessageQueueGetCount(Queue_DeviceData_RxHandle));
        return 1U;
    }

    /* 从站停机时也要送出未满的尾块。只在队列空时取走，避免抢走满块。 */
    taskENTER_CRITICAL();
    if (DeviceData_Batch != NULL && DeviceData_Batch->data_count > 0U &&
        DeviceData_Batch->data_count < DEVICE_DATA_RS485_CAPACITY &&
        osKernelGetTickCount() - s_batch_start >= pdMS_TO_TICKS(BATCH_TIMEOUT_MS) &&
        osMessageQueueGetCount(Queue_DeviceData_RxHandle) == 0U)
    {
        item->data_ptr = DeviceData_Batch;
        DeviceData_Batch = NULL;
        APP_DEBUG_SET(rs485_batch_count, 0U);
        APP_DEBUG_SET(net_waiting_queue, 0U);
    }
    taskEXIT_CRITICAL();
    return (item->data_ptr != NULL) ? 1U : 0U;
}

/* 将Task_Net处理完成的数据块归还静态池。 */
void DeviceData_QueueRelease(DataBlock_t *block)
{
    uintptr_t base;
    uintptr_t address;
    uintptr_t offset;
    uint32_t index;

    if (block == NULL)
    {
        return;
    }

    base = (uintptr_t)&devicedata_pool[0];
    address = (uintptr_t)block;
    if ((address < base) ||
        (address >= (base + sizeof(devicedata_pool))))
    {
        return;
    }

    offset = address - base;
    if ((offset % sizeof(DataBlock_t)) != 0U)
    {
        return;
    }

    index = (uint32_t)(offset / sizeof(DataBlock_t));
    taskENTER_CRITICAL();
    if (block != DeviceData_Batch)
    {
        devicedata_pool_used[index] = 0U;
    }
    taskEXIT_CRITICAL();
}

/* 将Modbus请求交给Task_RS485。 */
uint8_t Modbus_RequestQueuePut(const Modbus_Request_t *request)
{
    if ((request == NULL) || (Queue_Modbus_RequestHandle == NULL))
    {
        return 0U;
    }

    return (osMessageQueuePut(
                Queue_Modbus_RequestHandle,
                request,
                0U,
                osWaitForever
            ) == osOK) ? 1U : 0U;
}

/* Task_RS485阻塞等待一个Modbus请求。 */
uint8_t Modbus_RequestQueueGet(Modbus_Request_t *request)
{
    if ((request == NULL) || (Queue_Modbus_RequestHandle == NULL))
    {
        return 0U;
    }

    return (osMessageQueueGet(
                Queue_Modbus_RequestHandle,
                request,
                NULL,
                osWaitForever
            ) == osOK) ? 1U : 0U;
}

/* 将Modbus响应交回请求任务。 */
uint8_t Modbus_ResponseQueuePut(const Modbus_Response_t *response)
{
    if ((response == NULL) || (Queue_Modbus_RespondHandle == NULL))
    {
        return 0U;
    }

    return (osMessageQueuePut(
                Queue_Modbus_RespondHandle,
                response,
                0U,
                osWaitForever
            ) == osOK) ? 1U : 0U;
}

/* 请求任务阻塞等待本次Modbus响应。 */
uint8_t Modbus_ResponseQueueGet(Modbus_Response_t *response)
{
    if ((response == NULL) || (Queue_Modbus_RespondHandle == NULL))
    {
        return 0U;
    }

    return (osMessageQueueGet(
                Queue_Modbus_RespondHandle,
                response,
                NULL,
                osWaitForever
            ) == osOK) ? 1U : 0U;
}
