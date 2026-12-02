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

#include "app_tasks.h"

volatile AppDebug_t g_app_debug;

#define DEVICE_DATA_RS485_CAPACITY (ITEM_PER_BLOCK - 1U)
#define DEVICE_DATA_TEMP_INDEX     (ITEM_PER_BLOCK - 1U)

static DeviceData_Rx_t DeviceData_Batch;
static DeviceData_Rx_t DeviceData_SubmitBlock;

/* 将当前批次复制到提交快照，并清空下一批的计数。 */
static uint8_t DeviceData_PrepareSubmit(void)
{
    uint8_t ready = 0U;

    taskENTER_CRITICAL();
    if (DeviceData_Batch.data_count >= DEVICE_DATA_RS485_CAPACITY)
    {
        DeviceData_SubmitBlock = DeviceData_Batch;
        DeviceData_Batch.data_count = 0U;
        ready = 1U;
    }
    taskEXIT_CRITICAL();

    return ready;
}

/* 将单条RS485数据写入批次，满9条后统一提交。 */
void DeviceData_QueueDeviceSample(const DeviceData_Rx_Data_t *sample)
{
    if ((sample == NULL) || (Queue_DeviceData_RxHandle == NULL))
    {
        return;
    }

    taskENTER_CRITICAL();
    if (DeviceData_Batch.data_count < DEVICE_DATA_RS485_CAPACITY)
    {
        DeviceData_Batch.data[DeviceData_Batch.data_count] = *sample;
        DeviceData_Batch.data_count++;
        APP_DEBUG_SET(
            rs485_batch_count,
            DeviceData_Batch.data_count);
    }
    taskEXIT_CRITICAL();

    if (DeviceData_PrepareSubmit() != 0U)
    {
        while (osMessageQueuePut(
                   Queue_DeviceData_RxHandle,
                   &DeviceData_SubmitBlock,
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

/* Edge只更新温度专用槽，不直接操作队列。 */
void DeviceData_UpdateTemperatureSample(
    const DeviceData_Rx_Data_t *sample)
{
    if (sample == NULL)
    {
        return;
    }

    taskENTER_CRITICAL();
    DeviceData_Batch.data[DEVICE_DATA_TEMP_INDEX] = *sample;
    APP_DEBUG_ADD(temp_update_ok, 1U);
    taskEXIT_CRITICAL();
}

/* 从设备数据队列读取一个8条数据块。 */
uint8_t DeviceData_QueueGet(
    DeviceData_Rx_t *block,
    uint32_t timeout_tick)
{
    if ((block == NULL) || (Queue_DeviceData_RxHandle == NULL))
    {
        return 0U;
    }

    APP_DEBUG_SET(net_waiting_queue, 1U);
    if (osMessageQueueGet(
            Queue_DeviceData_RxHandle,
            block,
            NULL,
            timeout_tick) == osOK)
    {
        APP_DEBUG_SET(net_waiting_queue, 0U);
        APP_DEBUG_SET(
            queue_items,
            osMessageQueueGetCount(Queue_DeviceData_RxHandle));
        return 1U;
    }

    APP_DEBUG_SET(net_waiting_queue, 1U);
    return 0U;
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
