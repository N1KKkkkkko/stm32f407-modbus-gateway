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

static DeviceData_Rx_t DeviceData_TempBlock;

/* 将网关温度作为独立块提交，不占用RS485的8条数据槽位。 */
uint8_t DeviceData_QueueTemperatureSample(
    const DeviceData_Rx_Data_t *sample)
{
    if ((sample == NULL) || (Queue_DeviceData_RxHandle == NULL))
    {
        return 0U;
    }

    (void)memset(
        &DeviceData_TempBlock,
        0,
        sizeof(DeviceData_TempBlock));
    DeviceData_TempBlock.temp_data = *sample;
    DeviceData_TempBlock.temperature_valid = 1U;

    if (osMessageQueuePut(
            Queue_DeviceData_RxHandle,
            &DeviceData_TempBlock,
            0U,
            0U) == osOK)
    {
        g_app_debug.temp_enqueue_ok++;
        g_app_debug.queue_items =
            osMessageQueueGetCount(Queue_DeviceData_RxHandle);
        return 1U;
    }

    g_app_debug.temp_enqueue_drop++;
    return 0U;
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

    g_app_debug.net_waiting_queue = 1U;
    if (osMessageQueueGet(
            Queue_DeviceData_RxHandle,
            block,
            NULL,
            timeout_tick) == osOK)
    {
        g_app_debug.net_waiting_queue = 0U;
        g_app_debug.queue_items =
            osMessageQueueGetCount(Queue_DeviceData_RxHandle);
        return 1U;
    }

    g_app_debug.net_waiting_queue = 1U;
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
