/***********************************************************************
文件名称：app_message.h
功    能：任务间通信消息队列Item定义
编写时间：2026-11-15
编 写 人：N1ghtoo
注    意：
***********************************************************************/

#ifndef APP_MESSAGE_H
#define APP_MESSAGE_H

#include <stdint.h>
#include "dev_acrel_dtsd1352.h"
#include "app_protocal.h"

#define MAX_PAYLOAD_LEN 16
#define POOL_BLOCK_COUNT 30  // 内存池 30 块，能扛短时离线积压
#define ITEM_PER_BLOCK 10U
#define DEVICE_DATA_RX_QUEUE_ITEM_SIZE 444U
#define LOG_DATA_QUEUE_ITEM_SIZE 12U
#define RS485_REQUEST_QUEUE_ITEM_SIZE  16U
#define RS485_RESPONSE_QUEUE_ITEM_SIZE 76U

//设备类型值
typedef enum {
    DEV_TYPE_UNKNOWN = 0x00,        // 0: 网关本身 (默认值)
    DEV_TYPE_ACREL_METER = 0x01,    // 1: 安科瑞电表 (输出Float类型的电压电流)
    DEV_TYPE_TEMP_HUMID = 0x02,     // 2: 温湿度传感器 (输出整型类型的温湿度)
    DEV_TYPE_DELTA_INVERTER = 0x03, // 3: 台达变频器
    DEV_TYPE_CANOPEN_NODE = 0x04,   // 4: CANopen 伺服电机
    DEV_TYPE_GATEWAY_SELF = 0x05,   // 5: 网关自身健康状态 (ADC电压、板载温度)
    // ... 以后现场加新设备，直接在这里加类型即可
} DeviceTypeValue_t;

// 消息中的设备类型固定为32位，避免不同编译器改变结构体布局,里面存储的是DeviceTypeValue_t枚举常量
typedef uint32_t DeviceType_t;

/* 网关自身运行数据负载 */
typedef struct
{
    float temperature_c;       // 芯片温度，单位摄氏度
} Dev_Gateway_Temp_t;

// 单条设备数据
// 设备数据 （经过USART,Modbus RTU协议拆解后的设备数据 和 网关温度）
typedef struct DeviceData_Rx_Data_t {
    uint32_t timestamp;//时间戳
    DeviceType_t dev_type;// 设备类型
    uint8_t  dev_id; // 设备ID
    uint8_t  data_len; // 数据长度
    union {
        Dev_Acrel_DTSD1352_t Acrel;
        Dev_Gateway_Temp_t GatewaySelf;
    } payload; // 数据载荷(实际数据)，支持多种类型，按设备类型解析
} DeviceData_Rx_Data_t;

/*Queue_DeviceData_Rx Item*/ 
// 一个队列副本包含最多9条RS485数据和1条网关温度
typedef struct DataBlock_t
{
    DeviceData_Rx_Data_t data[ITEM_PER_BLOCK];
    uint8_t data_count;  // 本块实际数据条数
} DeviceData_Rx_t;


/* Queue_FlashData Item */
// 只传指针即可，因为长度在结构体里有了，采用解引队列指针，获取内存池数据的方式
typedef struct {
     DeviceData_Rx_Data_t *data_ptr;
} FlashData_t;


/* Queue_LogData Item */ 
// 日志结构体
typedef struct {
    uint32_t      timestamp;  // 4 字节：发生时间 (Unix时间戳)
    DeviceType_t dev_type;// 4字节：设备类型 
    uint8_t  dev_id; // 1字节：设备ID
    uint8_t       status;     // 1 字节：事件状态 (Active 1 /Inactive 0 /Wrong -1)
    uint16_t      reserved;   // 2 字节：预留对齐或存错误码 (如 Modbus 异常码)
} LogData_t;          // 对齐后 12 字节

/* Queue_Modbus_Request */
//Task_Pollin发送请求 RS485 的Modbus请求结构体
typedef struct
{
    uint8_t slave_address;
    ModbusFunction_t function;
    uint16_t register_address;
    uint16_t register_count;
    uint16_t write_value;
} Modbus_Request_t;

/* Queue_Modbus_Respond */
//Task_Pollin接收Task_RS485 的Modbus数据的结构体
typedef struct
{
    RS485_Status_t status;
    int32_t error_code;
    uint16_t register_count;
    uint16_t registers[RS485_MAX_REGISTERS];
} Modbus_Response_t;

typedef char DeviceData_RxQueueItemSizeCheck[
    (sizeof(DeviceData_Rx_t) == DEVICE_DATA_RX_QUEUE_ITEM_SIZE) ? 1 : -1
];

typedef char LogDataQueueItemSizeCheck[
    (sizeof(LogData_t) == LOG_DATA_QUEUE_ITEM_SIZE) ? 1 : -1
];

/*检查队列项大小是否符合标准 */
typedef char RS485RequestQueueItemSizeCheck[
    (sizeof(Modbus_Request_t) == RS485_REQUEST_QUEUE_ITEM_SIZE) ? 1 : -1
];

typedef char RS485ResponseQueueItemSizeCheck[
    (sizeof(Modbus_Response_t) == RS485_RESPONSE_QUEUE_ITEM_SIZE) ? 1 : -1
];

/* 将单条RS485数据加入批次，满9条后由Pollin统一提交整个数据块。 */
void DeviceData_QueueDeviceSample(const DeviceData_Rx_Data_t *sample);

/* Edge只更新data[9]温度槽，不参与队列提交。 */
void DeviceData_UpdateTemperatureSample(
    const DeviceData_Rx_Data_t *sample);

/* 设备数据队列读取，timeout_tick使用FreeRTOS tick。 */
uint8_t DeviceData_QueueGet(
    DeviceData_Rx_t *block,
    uint32_t timeout_tick);

/* Modbus请求和响应队列操作，阻塞策略由消息模块统一维护。 */
uint8_t Modbus_RequestQueuePut(const Modbus_Request_t *request);
uint8_t Modbus_RequestQueueGet(Modbus_Request_t *request);
uint8_t Modbus_ResponseQueuePut(const Modbus_Response_t *response);
uint8_t Modbus_ResponseQueueGet(Modbus_Response_t *response);

#endif // APP_MESSAGE_H
