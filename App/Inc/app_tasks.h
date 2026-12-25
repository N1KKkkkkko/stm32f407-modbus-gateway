/***********************************************************************
文件名称：app_tasks.h
功    能：任务相关函数声明
编写时间：2026-11-17
编 写 人：N1ghtoo
注    意：
***********************************************************************/

#ifndef APP_TASKS_H
#define APP_TASKS_H

#include <stdint.h>

#include "cmsis_os.h"
#include "app_message.h"
#include "app_protocal.h"

/* 0：关闭Task_Edge；1：启用Task_Edge。 */
#define APP_EDGE_TASK_ENABLE 1U

/* 0：关闭全局调试计数；1：启用调试计数。 */
#define APP_DEBUG_ENABLE 1U

// CubeMX generated task handle in freertos.c
extern osThreadId_t Task_PollinHandle;
extern osMessageQueueId_t Queue_DeviceData_RxHandle;
extern osMessageQueueId_t Queue_FlashDataHandle;

/* Queue_Modbus_Request: Task_Pollin -> Task_RS485 (one Modbus_Request_t) */
extern osMessageQueueId_t Queue_Modbus_RequestHandle;

/* Queue_Modbus_Respond: Task_RS485 -> Task_Pollin (one Modbus_Response_t) */
extern osMessageQueueId_t Queue_Modbus_RespondHandle;

// CubeMX generated mutex handle in freertos.c
extern osMutexId_t Mutex_P_RHandle;

/* 全局调试状态，使用volatile保证Keil的Watch窗口可以直接查看。 */
typedef struct
{
    volatile uint32_t temp_update_ok;
    volatile uint32_t queue_items;
    volatile uint32_t rs485_batch_count;
    volatile uint32_t rs485_online;
    volatile uint32_t rs485_poll_attempts;
    volatile uint32_t rs485_poll_success;
    volatile int32_t rs485_last_error;
    volatile uint32_t rs485_uart_error_count;
    volatile uint32_t rs485_uart_error_code;
    volatile uint32_t rs485_rx_bytes;
    volatile uint32_t rs485_tx_frames;
    volatile uint32_t rs485_tx_bytes;
    volatile uint32_t rs485_ring_overflow;

    volatile uint32_t adc_sample_ready;
    volatile uint32_t adc_error_count;
    
    volatile uint32_t net_waiting_queue;
    volatile uint32_t net_link_ready;
    volatile uint32_t net_block_pending;
    volatile uint32_t net_json_len;
    volatile uint32_t net_connect_attempts;
    volatile uint32_t net_connect_failures;
    volatile uint32_t net_connect_stage;
    volatile int32_t net_connect_result;
    volatile int32_t net_connect_select_result;
    volatile int32_t net_connect_socket_error;
    volatile uint32_t net_send_failures;
    volatile uint32_t net_send_success;
    volatile uint32_t net_seq;
    volatile int32_t net_last_errno;

    volatile uint32_t net_online;
    volatile uint32_t net_to_flash;       // 已交接的样本数
    volatile uint32_t pool_dropped;       // RAM 池耗尽
    volatile uint32_t flash_ready;
    volatile uint32_t flash_pending;      // Flash 待补传样本数
    volatile uint32_t flash_saved;
    volatile uint32_t flash_replayed;     // PUBACK 后确认已落盘
    volatile uint32_t flash_errors;
    volatile uint32_t flash_dropped;      // 队列满、介质故障或容量不足
    volatile uint32_t flash_bad_slots;
    volatile uint32_t flash_last_error;   // OfflineResult_t
    volatile uint32_t flash_driver_status;// W25Q64_Init 返回值
    volatile uint32_t slave_config_result;  // 最近一次配置处理结果 SlaveConfigResult_t
    volatile uint32_t slave_config_saved;   // 已确认的 Flash 版本
    volatile uint32_t slave_config_applied; // Pollin 当前使用的版本
    volatile uint32_t slave_config_loads;   // 含启动在内的调度器重建次数
    volatile uint32_t slave_enabled;        // 当前参与轮询的设备数
    volatile uint32_t slave_profiles;       // 当前有效功能模板数量

    volatile uint32_t pollin_stage;
    volatile uint32_t rs485_stage;
    volatile uint32_t net_stage;
} AppDebug_t;

extern volatile AppDebug_t g_app_debug;
extern volatile TaskHandle_t g_stack_overflow_task;
extern volatile char g_stack_overflow_task_name[configMAX_TASK_NAME_LEN];
extern volatile uint32_t g_stack_overflow_count;

#if (APP_DEBUG_ENABLE != 0U)
#define APP_DEBUG_SET(field, value) (g_app_debug.field = (value))
#define APP_DEBUG_ADD(field, value) (g_app_debug.field += (value))
#else
#define APP_DEBUG_SET(field, value) ((void)0)
#define APP_DEBUG_ADD(field, value) ((void)0)
#endif

// Task_Edge.c
extern volatile uint32_t TimeStamp;
extern volatile float temp_self;
uint32_t Timestamp_Init(void);
uint8_t Time3_Start(void);
uint8_t Temp_Start(void);
uint8_t Get_Temp(float *temperature_c);
void Task_Edge_Run(void *argument);

// Task_FStorage.c，历史样本只允许 Task_Net 读取，成功发布后确认。
void Task_FStorage_Run(void *argument);
uint8_t Flash_Enqueue(DataBlock_t *block, uint8_t first);
const DeviceData_Rx_Data_t *Flash_HistoryPeek(void);
void Flash_HistoryConfirm(void);

// Task_Net.c
void Task_Net_Run(void *argument);

// Task_RS485.c
void Task_RS485_Run(void *argument);

// Task_Pollin.c
void Task_Pollin_Run(void *argument);

#endif /* APP_TASKS_H */
