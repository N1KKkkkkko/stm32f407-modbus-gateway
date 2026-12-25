/***********************************************************************
文件名称： Task_Pollin.c
功    能： 轮询任务
编写时间：2026-11-20
编 写 人：N1ghtoo
注    意:
        RS485_PackRawRegisters
        RS485_ValidateCurrentFunction           判断配置是否合法
        RS485_PollDeviceOnce                    使用当前功能执行请求
        RS485_HandlePollFailure                 处理失败后的状态和调度
        RS485_DeviceSchedulerInit               初始化设备等待堆和就绪队列
        RS485_DeviceSchedulerRun                按next_poll_tick调度设备轮询
        RS485_PublishDeviceData                 将轮询结果发布到Queue_DeviceData_Rx          
        Task_Pollin_Run                         freertos任务入口函数
***********************************************************************/
#include <string.h>
#include "cmsis_os.h"

#include "app_tasks.h"
#include "nanomodbus.h"
#include "SlaveMachine_form.h"
#include "slave_config.h"

#define RS485_POLL_MAX_RETRIES 3U       //最大重试次数
#define RS485_POLL_RETRY_DELAY_MS 100U
#define POLLIN_BOOT_WAIT_MS  3000U

/* 轮询状态结构体 */
typedef struct
{                        
    uint32_t next_poll_tick;            // 下次轮询最小时间戳,大于这个时间戳就可以轮询了
    uint8_t function_index;             // 当前设备模板中的功能表的功能索引,functable的数组下标
    uint8_t retry_count;                // 轮询失败重试次数,RS485_POLL_MAX_RETRIES 最大重试次数 超过就放弃本次轮询
    uint8_t online;                     // 设备在线状态,1:在线,0:离线       
    int32_t last_error;                 // 保存上次返回错误结果状态,1 ：通信失败 , -1 ：配置/参数不合法
    union RS485_DeviceRuntime_t device_runtime;       //运行态参数(解析函数计算时会用到)
} RS485_SlaveMachineState_t;            

/* Pollin 独占运行表及设备私有状态。Flash 中仅保存可移植的模板编号。 */
static SlaveConfigData_t s_poll_config;
static RS485_SlaveMachine_t RS485_SlaveMachines[SLAVE_CONFIG_CAPACITY];
static RS485_SlaveMachineState_t RS485_SlaveMachineStates[SLAVE_CONFIG_CAPACITY];

/* 就绪队列保存设备索引，保证同一时刻到期的设备按FIFO顺序轮询 */
typedef struct
{
    uint16_t device_index[SLAVE_CONFIG_CAPACITY];
    uint16_t head;
    uint16_t count;
} RS485_ReadyQueue_t;

/* 等待队列保存设备索引，按next_poll_tick维护最小堆 */
typedef struct
{
    uint16_t device_index[SLAVE_CONFIG_CAPACITY];
    uint16_t count;
} RS485_WaitHeap_t;

static RS485_ReadyQueue_t machine_ready;
static RS485_WaitHeap_t machine_wait;

/* 当前设备只使用专用payload和专用解析函数，通用原始负载路径不参与编译。 */
#if 0
/**
 * @brief Default register packer.
 * @note  Stores host-order uint16 registers as big-endian bytes in payload.
 *        Device-specific scaling/float order should use pack_data callback.
 */
static void RS485_PackRawRegisters(
    const uint16_t *registers,
    uint16_t register_count,
    DataBlock_t *device_data)
{
    uint16_t index;

    if ((registers == NULL) ||
        (device_data == NULL) ||
        ((uint32_t)register_count * 2U > MAX_PAYLOAD_LEN))
    {
        return;
    }

    for (index = 0U; index < register_count; index++)
    {
        device_data->payload.Byte_val[index * 2U] =
            (uint8_t)(registers[index] >> 8U);
        device_data->payload.Byte_val[index * 2U + 1U] =
            (uint8_t)(registers[index] & 0xFFU);
    }

    device_data->data_len = (uint8_t)(register_count * 2U);
}
#endif

/**
 * @brief Dispatch one polling request according to the configured Modbus
 *        function code.
 * @note  This function selects the operation only. Task_RS485 owns request
 *        framing, RS485 transmission, response timeout and CRC checking.
 * @return RS485_STATUS_OK on success. The detailed failure code is stored
 *         in response->error_code.
 */

static RS485_Status_t RS485_PollDeviceOnce(
    const RS485_SlaveMachine_t *device,
    const RS485_FuncTemplate_t *function,
    Modbus_Response_t *response)
{
    Modbus_Request_t request;

    if ((device == NULL) ||
        (device->profile == NULL) ||
        (function == NULL) ||
        (response == NULL))
    {
        return RS485_STATUS_ERROR;
    }

    if ((Queue_Modbus_RequestHandle == NULL) ||
        (Queue_Modbus_RespondHandle == NULL))
    {
        response->status = RS485_STATUS_ERROR;
        response->error_code = NMBS_ERROR_TRANSPORT;
        response->register_count = 0U;
        return RS485_STATUS_ERROR;
    }

    if ((function->function != MODBUS_FUNCTION_READ_HOLDING) &&
        (function->function != MODBUS_FUNCTION_READ_INPUT))
    {
        response->status = RS485_STATUS_ERROR;
        response->error_code = NMBS_ERROR_INVALID_ARGUMENT;
        response->register_count = 0U;
        return RS485_STATUS_ERROR;
    }

    request = (Modbus_Request_t){
        .slave_address = device->slave_address,
        .function = function->function,
        .register_address = function->start_addr,
        .register_count = function->quantity,
        .write_value = 0U
    };

    APP_DEBUG_SET(pollin_stage, 3U);
    if (Modbus_RequestQueuePut(&request) == 0U)
    {
        response->status = RS485_STATUS_ERROR;
        response->error_code = NMBS_ERROR_TRANSPORT;
        response->register_count = 0U;
        return RS485_STATUS_ERROR;
    }

    APP_DEBUG_SET(pollin_stage, 4U);
    if (Modbus_ResponseQueueGet(response) == 0U)
    {
        response->status = RS485_STATUS_ERROR;
        response->error_code = NMBS_ERROR_TRANSPORT;
        response->register_count = 0U;
        return RS485_STATUS_ERROR;
    }

    return response->status;
}

/* 比较两个设备的轮询到期时间，时间相同时按设备索引保证顺序稳定。 */
static uint8_t RS485_DeviceEarlier(
    uint16_t left_index,
    uint16_t right_index)
{
    int32_t tick_difference =
        (int32_t)(RS485_SlaveMachineStates[left_index].next_poll_tick -
                  RS485_SlaveMachineStates[right_index].next_poll_tick);

    if (tick_difference < 0)
    {
        return 1U;
    }
    if (tick_difference > 0)
    {
        return 0U;
    }
    return (left_index < right_index) ? 1U : 0U;
}

/* 将设备索引追加到就绪队列尾部。 */
static uint8_t RS485_ReadyQueuePush(uint16_t device_index)
{
    uint16_t tail_index;

    if (machine_ready.count >= SLAVE_CONFIG_CAPACITY)
    {
        return 0U;
    }

    tail_index =
        (uint16_t)((machine_ready.head + machine_ready.count) %
                   SLAVE_CONFIG_CAPACITY);
    machine_ready.device_index[tail_index] = device_index;
    machine_ready.count++;
    return 1U;
}

/* 从就绪队列头部取出一个设备索引。 */
static uint8_t RS485_ReadyQueuePop(uint16_t *device_index)
{
    if ((device_index == NULL) || (machine_ready.count == 0U))
    {
        return 0U;
    }

    *device_index = machine_ready.device_index[machine_ready.head];
    machine_ready.head =
        (uint16_t)((machine_ready.head + 1U) %
                   SLAVE_CONFIG_CAPACITY);
    machine_ready.count--;
    return 1U;
}

/* 按next_poll_tick将设备索引插入等待最小堆。 */
static void RS485_WaitHeapPush(uint16_t device_index)
{
    uint16_t child_index;
    uint16_t parent_index;

    if (machine_wait.count >= SLAVE_CONFIG_CAPACITY)
    {
        return;
    }

    child_index = machine_wait.count;
    machine_wait.count++;

    while (child_index > 0U)
    {
        parent_index = (uint16_t)((child_index - 1U) / 2U);
        if (RS485_DeviceEarlier(
                device_index,
                machine_wait.device_index[parent_index]) == 0U)
        {
            break;
        }

        machine_wait.device_index[child_index] =
            machine_wait.device_index[parent_index];
        child_index = parent_index;
    }

    machine_wait.device_index[child_index] = device_index;
}

/* 从等待最小堆取出最早到期的设备索引。 */
static uint8_t RS485_WaitHeapPop(uint16_t *device_index)
{
    uint16_t parent_index;
    uint16_t child_index;
    uint16_t last_index;
    uint16_t root_index;

    if ((device_index == NULL) || (machine_wait.count == 0U))
    {
        return 0U;
    }

    root_index = machine_wait.device_index[0];
    machine_wait.count--;
    last_index = machine_wait.device_index[machine_wait.count];

    parent_index = 0U;
    while ((child_index = (uint16_t)(parent_index * 2U + 1U)) <
           machine_wait.count)
    {
        if (((uint16_t)(child_index + 1U) < machine_wait.count) &&
            (RS485_DeviceEarlier(
                 machine_wait.device_index[child_index + 1U],
                 machine_wait.device_index[child_index]) != 0U))
        {
            child_index++;
        }

        if (RS485_DeviceEarlier(
                last_index,
                machine_wait.device_index[child_index]) != 0U)
        {
            break;
        }

        machine_wait.device_index[parent_index] =
            machine_wait.device_index[child_index];
        parent_index = child_index;
    }

    if (machine_wait.count > 0U)
    {
        machine_wait.device_index[parent_index] = last_index;
    }

    *device_index = root_index;
    return 1U;
}

/* 运行中的设备只引用 Pollin 本地快照，避免存储任务改表时替换在途请求的解析器。 */
const DeviceTypeProfile_t *SlaveConfig_ResolveProfile(uint8_t profile_id)
{
    const DeviceTypeProfile_t *profile;
    if (profile_id == 0U || profile_id > SLAVE_PROFILE_CAPACITY)
    {
        return NULL;
    }
    profile = &s_poll_config.profiles[profile_id - 1U];
    return profile->valid ? profile : NULL;
}

/* 将所有启用设备加入等待堆，首次轮询时间从当前时刻开始判定。 */
static void RS485_DeviceSchedulerInit(void)
{
    uint32_t sequence;
    uint32_t now_tick = osKernelGetTickCount();
    uint16_t device_index;

    SlaveConfig_ReadAll(&s_poll_config, &sequence);
    APP_DEBUG_SET(slave_profiles, 0U);
    for (device_index = 0U; device_index < SLAVE_PROFILE_CAPACITY; ++device_index)
    {
        if (s_poll_config.profiles[device_index].valid)
        {
            APP_DEBUG_ADD(slave_profiles, 1U);
        }
    }
    memset(RS485_SlaveMachines, 0, sizeof(RS485_SlaveMachines));
    memset(RS485_SlaveMachineStates, 0, sizeof(RS485_SlaveMachineStates));
    APP_DEBUG_SET(rs485_online, 0U);
    machine_ready.head = 0U;
    machine_ready.count = 0U;
    machine_wait.count = 0U;

    for (device_index = 0U;//从0开始遍历所有设备索引
         device_index < SLAVE_CONFIG_CAPACITY;
         device_index++)
    {
        const SlaveInstance_t *entry = &s_poll_config.instances.slots[device_index];
        RS485_SlaveMachine_t *device = &RS485_SlaveMachines[device_index];
        if (!entry->valid)
        {
            continue;
        }
        device->enabled = entry->enabled;
        device->slave_address = entry->slave_address;
        device->poll_interval_ms = entry->poll_interval_ms;
        device->profile = SlaveConfig_ResolveProfile(entry->profile_id);
        if (device->enabled && device->profile != NULL)
        {
            RS485_SlaveMachineStates[device_index].next_poll_tick = now_tick;
            RS485_WaitHeapPush(device_index);
        }
    }
    APP_DEBUG_SET(slave_enabled, machine_wait.count);
    APP_DEBUG_SET(slave_config_applied, sequence);
    APP_DEBUG_ADD(slave_config_loads, 1U);
}

/* 处理长周期时避免毫秒乘以 tick 频率发生 32 位溢出。 */
static uint32_t PollIntervalTicks(uint32_t ms)
{
    return (uint32_t)(((uint64_t)ms * osKernelGetTickFreq() + 999U) / 1000U);
}

/* 等待期间允许配置事件提前唤醒，超时错误码不能按位当作更新事件。 */
static uint8_t ConfigUpdated(uint32_t timeout)
{
    uint32_t flags = osThreadFlagsWait(POLLIN_FLAG_CONFIG_UPDATE, osFlagsWaitAny, timeout);
    return (flags & osFlagsError) == 0U && (flags & POLLIN_FLAG_CONFIG_UPDATE) != 0U;
}

/**
 * @brief Publish one successful poll result to Queue_DeviceData_Rx.
 */
static void RS485_PublishDeviceData(
    const RS485_SlaveMachine_t *device,
    const RS485_FuncTemplate_t *function,
    const Modbus_Response_t *response,
    union RS485_DeviceRuntime_t *device_runtime)
{
    DeviceData_Rx_Data_t device_data = {0};
    RS485_Read_SlaveUnpackData_t pack_data;

    if ((device == NULL) ||
        (function == NULL) ||
        (response == NULL) ||
        (device_runtime == NULL) ||
        (response->status != RS485_STATUS_OK) ||
        (response->register_count != function->quantity))
    {
        return;
    }

    pack_data = SlaveProfile_Parser(function->pack_id);
    if (pack_data == NULL)
    {
        return;
    }
    device_data.timestamp = TimeStamp;
    device_data.dev_type = device->profile->device_type;
    device_data.dev_id = device->slave_address;

    pack_data(
        response->registers,
        response->register_count,
        &device_data,
        device_runtime
    );

    if (device_data.data_len > 0U)
    {
        DeviceData_QueueDeviceSample(&device_data);
    }
}

/* 只校验设备模板和当前功能配置，错误统一返回无效参数。 */
static RS485_Status_t RS485_ValidateCurrentFunction(
    const RS485_SlaveMachine_t *device,
    const RS485_SlaveMachineState_t *device_state,
    Modbus_Response_t *response)
{
    const DeviceTypeProfile_t *profile;

    if ((device == NULL) ||
        (device_state == NULL) ||
        (response == NULL))
    {
        return RS485_STATUS_ERROR;
    }

    profile = device->profile;

    if ((profile == NULL) ||
        (profile->func_count > SLAVE_FUNCTION_CAPACITY) ||
        (profile->func_count == 0U) ||
        (profile->max_regs_per_func == 0U))
    {
        response->status = RS485_STATUS_ERROR;
        response->error_code = NMBS_ERROR_INVALID_ARGUMENT;
        response->register_count = 0U;
        return RS485_STATUS_ERROR;
    }

    if (device_state->function_index >= profile->func_count)
    {
        response->status = RS485_STATUS_ERROR;
        response->error_code = NMBS_ERROR_INVALID_ARGUMENT;
        response->register_count = 0U;
        return RS485_STATUS_ERROR;
    }

    if ((profile->func_table[device_state->function_index].quantity == 0U) ||
        (profile->func_table[device_state->function_index].quantity >
         profile->max_regs_per_func) ||
        (profile->func_table[device_state->function_index].quantity >
         RS485_MAX_REGISTERS))
    {
        response->status = RS485_STATUS_ERROR;
        response->error_code = NMBS_ERROR_INVALID_ARGUMENT;
        response->register_count = 0U;
        return RS485_STATUS_ERROR;
    }

    return RS485_STATUS_OK;
}

/* 轮询失败,返回0表示结束设备周期,否则返回重试当前功能前的等待Tick */
static uint32_t RS485_HandlePollFailure(
    const RS485_SlaveMachine_t *device,
    RS485_SlaveMachineState_t *device_state,
    int32_t error_code,
    uint32_t cycle_start_tick,
    uint32_t cycle_finish_tick)
{
    uint32_t retry_ticks;
    uint32_t interval_ticks;

    device_state->last_error = error_code;
    device_state->online = 0U;
    APP_DEBUG_SET(rs485_online, 0U);

    retry_ticks =
        (RS485_POLL_RETRY_DELAY_MS * osKernelGetTickFreq()) / 1000U;
    interval_ticks = PollIntervalTicks(device->poll_interval_ms);

    if ((error_code != NMBS_ERROR_INVALID_ARGUMENT) &&
        (device_state->retry_count < RS485_POLL_MAX_RETRIES))  //可重试
    {
        uint32_t now_tick = osKernelGetTickCount();
        uint32_t elapsed_tick = now_tick - cycle_finish_tick;

        device_state->retry_count++;
        if (elapsed_tick < retry_ticks)
        {
            return retry_ticks - elapsed_tick;
        }
        return 1U;
    }

    device_state->retry_count = 0U;
    device_state->function_index = 0U;
    device_state->next_poll_tick =
        cycle_start_tick + interval_ticks;
    return 0U;
}

/**
 * @brief 轮询运行函数.
 * @note  等待堆按next_poll_tick排序，到期设备进入FIFO就绪队列。
 */
void Task_Pollin_Run(void *argument)
{
    Modbus_Response_t response;
    uint32_t now_tick;
    uint32_t due_tick;
    uint32_t cycle_start_tick;
    uint32_t cycle_finish_tick;
    uint32_t interval_ticks;
    uint32_t wait_ticks;
    uint16_t device_index;
    uint16_t due_device_index;
    uint8_t reload;
    RS485_Status_t result;  /* 0: OK, 1: error; details in response.error_code */
    const RS485_SlaveMachine_t *device;
    const RS485_FuncTemplate_t *function;           //device 中 有 function，用一个临时指针保留本次调用选中的子配置，不在多个函数间重复解析。
    RS485_SlaveMachineState_t *device_state;

    (void)argument;

    /* FStorage 在首次读取后发事件。异常超时先用出厂表，迟到的事件仍可重载。 */
    (void)ConfigUpdated(pdMS_TO_TICKS(POLLIN_BOOT_WAIT_MS));
    reload = 1U;

    for (;;)
    {
        if (reload || ConfigUpdated(0U))
        {
            RS485_DeviceSchedulerInit();
            reload = 0U;
        }
        now_tick = osKernelGetTickCount();

        /* 将等待堆中所有已经到期的设备按到期顺序移入FIFO就绪队列。 */
        while (machine_wait.count > 0U)
        {
            due_device_index = machine_wait.device_index[0];
            due_tick =
                RS485_SlaveMachineStates[due_device_index].next_poll_tick;
            if ((int32_t)(now_tick - due_tick) < 0)
            {
                break;
            }

            (void)RS485_WaitHeapPop(&due_device_index);
            (void)RS485_ReadyQueuePush(due_device_index);
        }

        if (RS485_ReadyQueuePop(&device_index) == 0U)
        {
            APP_DEBUG_SET(pollin_stage, 2U);

            if (machine_wait.count == 0U)
            {
                /* 空表或全部暂停时，仅有新配置能重新启动轮询。 */
                reload = ConfigUpdated(osWaitForever);
                continue;
            }

            due_device_index = machine_wait.device_index[0];
            due_tick =
                RS485_SlaveMachineStates[due_device_index].next_poll_tick;
            wait_ticks = due_tick - now_tick;
            if ((int32_t)wait_ticks <= 0)
            {
                wait_ticks = 1U;
            }
            reload = ConfigUpdated(wait_ticks);
            continue;
        }

        APP_DEBUG_SET(pollin_stage, 1U);

        //初始化
        device = &RS485_SlaveMachines[device_index];
        function = NULL;                                        
        device_state = &RS485_SlaveMachineStates[device_index];
        cycle_start_tick = osKernelGetTickCount();
        interval_ticks = PollIntervalTicks(device->poll_interval_ms);

        /*
         * 设备到期后连续执行全部功能码。不同功能码之间不设置设备
         * 轮询间隔，Modbus帧之间的最小静默时间由Task_RS485统一处理。
         */
        for (;;)
        {
            /* 请求与响应之间绝不切换实例，帧结束后可放弃旧表的后续功能。 */
            if (ConfigUpdated(0U))
            {
                reload = 1U;
                break;
            }
            response = (Modbus_Response_t){
                .status = RS485_STATUS_ERROR
            };

            result = RS485_ValidateCurrentFunction(
                device,
                device_state,
                &response
            );

            if (result == RS485_STATUS_OK)
            {
                function =                                  //校验通过后function显式取得本次选中的功能模板
                    &device->profile->func_table[
                        device_state->function_index        //设备状态里保存了功能index
                    ];
                APP_DEBUG_ADD(rs485_poll_attempts, 1U);
                result = RS485_PollDeviceOnce(device, function, &response);
            }

            cycle_finish_tick = osKernelGetTickCount();

            if (result == RS485_STATUS_OK)
            {
                APP_DEBUG_ADD(rs485_poll_success, 1U);
                APP_DEBUG_SET(rs485_last_error, 0);
                device_state->online = 1U;
                APP_DEBUG_SET(rs485_online, 1U);
                device_state->retry_count = 0U;
                RS485_PublishDeviceData(
                    device,
                    function,
                    &response,
                    &device_state->device_runtime
                );
                APP_DEBUG_SET(pollin_stage, 5U);

                device_state->function_index++;
                if (device_state->function_index <
                    device->profile->func_count)
                {
                    continue;
                }

                device_state->function_index = 0U;
                device_state->next_poll_tick =
                    cycle_start_tick + interval_ticks;
                break;
            }

            APP_DEBUG_SET(
                rs485_last_error,
                response.error_code);
            wait_ticks = RS485_HandlePollFailure(
                device,
                device_state,
                response.error_code,
                cycle_start_tick,
                cycle_finish_tick);
            if (wait_ticks == 0U)
            {
                break;
            }

            if (ConfigUpdated(wait_ticks))
            {
                reload = 1U;
                break;
            }
        }

        /* 单个设备完整周期结束后重新进入等待堆，等待下一次设备到期。 */
        if (!reload)
        {
            RS485_WaitHeapPush(device_index);
        }
    }
}
