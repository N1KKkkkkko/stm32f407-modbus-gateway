/***********************************************************************
文件名称：slave_machine_form.h
功    能：设备类型配置表、功能表、设备实例表
编写时间：2026-11-15
编 写 人：N1ghtoo
注    意：
***********************************************************************/

#ifndef SLAVE_MACHINE_FORM_H
#define SLAVE_MACHINE_FORM_H

#include <stdint.h>

#include "app_message.h"
#include "app_protocal.h"
#include "dev_acrel_dtsd1352.h"

/* 固定槽位，功能模板 ID 为 1～8，0 表示无引用。 */
#define SLAVE_PROFILE_CAPACITY       8U
#define SLAVE_FUNCTION_CAPACITY      8U
#define SLAVE_PROFILE_NAME_SIZE     16U
#define SLAVE_PROFILE_DTSD1352       1U

/* Flash 中使用固定编号，升级固件时不要重排或复用。 */
#define PACK_DTSD1352_PTCT           1U
#define PACK_DTSD1352_ENERGY         2U
#define PACK_DTSD1352_UI             3U

/* 设备类型运行态数据联合体，新设备在此增加自己的运行态参数结构体。 */
union RS485_DeviceRuntime_t
{
    Acrel_DTSD1352_Runtime_t Acrel;                 //DTSD1352运行期数据，按设备实例保存
};

/* 设备数据解析函数指针模板 */
typedef void (*RS485_Read_SlaveUnpackData_t)(
    const uint16_t *registers,
    uint16_t register_count,
    DeviceData_Rx_Data_t *device_data,
    union RS485_DeviceRuntime_t *device_runtime
);   

/* V2 存储格式与 Pollin 的只读模板一致。函数地址只在固件中解析。 */
typedef struct
{
    uint16_t function;      // 允许读保持寄存器 03、读输入寄存器 04
    uint16_t start_addr;    // Modbus 协议地址
    uint16_t quantity;      // 实际读取的寄存器数
    uint16_t pack_id;       // 固件解析器编号
} RS485_FuncTemplate_t;

/* 一个槽位即一种设备功能配置。多个实例可共享，数组顺序即轮询顺序。 */
typedef struct
{
    DeviceType_t device_type;
    uint16_t max_regs_per_func;
    uint8_t func_count;
    uint8_t valid;
    char name[SLAVE_PROFILE_NAME_SIZE];  // 可选型号名称，末尾保留零
    RS485_FuncTemplate_t func_table[SLAVE_FUNCTION_CAPACITY];
} DeviceTypeProfile_t;

/* 具体从站设备模板 */
typedef struct
{
    uint8_t enabled;                            //轮询使能开关
    uint8_t slave_address;                      //从站地址
    uint32_t poll_interval_ms;                  //轮询间隔时间  
    const DeviceTypeProfile_t *profile;         //设备类型模板
} RS485_SlaveMachine_t;

/* 内置解析器统一核对设备类型、寄存器数量及功能顺序。 */
uint8_t SlaveProfile_Validate(const DeviceTypeProfile_t *profile);
RS485_Read_SlaveUnpackData_t SlaveProfile_Parser(uint16_t pack_id);

/* 仅 Pollin 使用，返回其当前运行快照内的模板，下一次重载后需重新绑定。 */
const DeviceTypeProfile_t *SlaveConfig_ResolveProfile(uint8_t profile_id);

#endif /* SLAVE_MACHINE_FORM_H */
