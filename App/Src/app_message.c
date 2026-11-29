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

typedef enum
{
    DEVICE_DATA_IDLE = 0,
    DEVICE_DATA_READY,
    DEVICE_DATA_SUBMITTING
} DeviceData_SubmitState_t;

static DeviceData_Rx_t DeviceData_Batch;
static uint32_t DeviceData_BatchFirstTick = 0U;
static volatile DeviceData_SubmitState_t DeviceData_SubmitState =
    DEVICE_DATA_IDLE;

/* 非阻塞提交当前批次，队列满时保留整块等待下次重试。 */
static uint8_t DeviceData_TrySubmit(void)
{
    osStatus_t status;
    uint8_t claimed = 0U;

    if (Queue_DeviceData_RxHandle == NULL)
    {
        return 0U;
    }

    taskENTER_CRITICAL();
    if (DeviceData_SubmitState == DEVICE_DATA_READY)
    {
        DeviceData_SubmitState = DEVICE_DATA_SUBMITTING;
        claimed = 1U;
    }
    else
    {
        uint8_t idle =
            (DeviceData_SubmitState == DEVICE_DATA_IDLE) ? 1U : 0U;
        taskEXIT_CRITICAL();
        return idle;
    }
    taskEXIT_CRITICAL();

    if (claimed == 0U)
    {
        return 0U;
    }

    status = osMessageQueuePut(
        Queue_DeviceData_RxHandle,
        &DeviceData_Batch,
        0U,
        0U
    );

    taskENTER_CRITICAL();
    if (status == osOK)
    {
        DeviceData_Batch.data_count = 0U;
        DeviceData_BatchFirstTick = 0U;
        DeviceData_SubmitState = DEVICE_DATA_IDLE;
    }
    else
    {
        DeviceData_SubmitState = DEVICE_DATA_READY;
    }
    taskEXIT_CRITICAL();

    return (status == osOK) ? 1U : 0U;
}

/* 将单条设备数据加入共享批次，满8条后提交整块。 */
void DeviceData_QueueSample(const DeviceData_Rx_Data_t *sample)
{
    uint8_t appended;
    DeviceData_SubmitState_t state;

    if ((sample == NULL) || (Queue_DeviceData_RxHandle == NULL))
    {
        return;
    }

    for (;;)
    {
        appended = 0U;

        taskENTER_CRITICAL();
        state = DeviceData_SubmitState;
        if (state == DEVICE_DATA_IDLE)
        {
            if (DeviceData_Batch.data_count == 0U)
            {
                DeviceData_BatchFirstTick = osKernelGetTickCount();
            }

            DeviceData_Batch.data[DeviceData_Batch.data_count] = *sample;
            DeviceData_Batch.data_count++;
            appended = 1U;

            if (DeviceData_Batch.data_count >= ITEM_PER_BLOCK)
            {
                DeviceData_SubmitState = DEVICE_DATA_READY;
                state = DEVICE_DATA_READY;
            }
        }
        taskEXIT_CRITICAL();

        if (appended == 0U)
        {
            while (DeviceData_TrySubmit() == 0U)
            {
                osDelay(1U);
            }
            continue;
        }

        if (state == DEVICE_DATA_READY)
        {
            while (DeviceData_TrySubmit() == 0U)
            {
                osDelay(1U);
            }
        }
        return;
    }
}

/* 从批次首条数据开始计时，超时后尝试非阻塞提交。 */
uint8_t DeviceData_FlushBatchIfExpired(uint32_t timeout_ms)
{
    uint32_t timeout_tick;
    uint32_t elapsed_tick;
    DeviceData_SubmitState_t state;

    taskENTER_CRITICAL();
    state = DeviceData_SubmitState;
    if ((state == DEVICE_DATA_IDLE) &&
        (DeviceData_Batch.data_count > 0U))
    {
        timeout_tick =
            ((timeout_ms * osKernelGetTickFreq()) + 999U) / 1000U;
        elapsed_tick =
            osKernelGetTickCount() - DeviceData_BatchFirstTick;

        if (elapsed_tick >= timeout_tick)
        {
            DeviceData_SubmitState = DEVICE_DATA_READY;
            state = DEVICE_DATA_READY;
        }
    }
    taskEXIT_CRITICAL();

    if (state != DEVICE_DATA_IDLE)
    {
        return DeviceData_TrySubmit();
    }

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

    return (osMessageQueueGet(
                Queue_DeviceData_RxHandle,
                block,
                NULL,
                timeout_tick
            ) == osOK) ? 1U : 0U;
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
