/* 从站实例表对外接口。槽位固定，暂停轮询和删除实例分开处理。 */
#ifndef SLAVE_CONFIG_H
#define SLAVE_CONFIG_H

#include <stdint.h>

#define SLAVE_CONFIG_CAPACITY       32U
#define SLAVE_PROFILE_DTSD1352       1U
#define SLAVE_CONFIG_MAX_PERIOD_MS  86400000U
#define POLLIN_FLAG_CONFIG_UPDATE   (1UL << 0)

/* 业务配置 A/B 各占首个 4 KiB 扇区，后续功能表可独立扩展。 */
#define SLAVE_CONFIG_BASE_A         0x002000U
#define SLAVE_CONFIG_BASE_B         0x007000U

/* V1 磁盘格式，固定小端 8 字节，不存地址、回调或 PT/CT 运行值。 */
typedef struct
{
    uint8_t valid;
    uint8_t enabled;
    uint8_t slave_address;
    uint8_t profile_id;
    uint32_t poll_interval_ms;
} SlaveInstance_t;

typedef struct
{
    SlaveInstance_t slots[SLAVE_CONFIG_CAPACITY];
} SlaveTable_t;

typedef enum
{
    SLAVE_CFG_OK = 0,
    SLAVE_CFG_BUSY,
    SLAVE_CFG_INVALID,
    SLAVE_CFG_DUPLICATE,
    SLAVE_CFG_IO,
    SLAVE_CFG_CORRUPT,
    SLAVE_CFG_FOREIGN,
    SLAVE_CFG_NOT_READY
} SlaveConfigResult_t;

typedef enum
{
    SLAVE_CFG_SET = 1,     /* 新增或替换指定槽位，valid 必须为 1 */
    SLAVE_CFG_DELETE,      /* 清空指定槽位，不移动其他设备 */
    SLAVE_CFG_RELOAD,      /* 重读 Flash 并通知 Pollin 重建调度 */
    SLAVE_CFG_DEFAULTS     /* 主动恢复出厂实例表 */
} SlaveConfigOp_t;

typedef struct
{
    SlaveConfigOp_t op;
    uint16_t index;
    SlaveInstance_t entry;
} SlaveConfigRequest_t;

/* 仅任务上下文调用。提交成功表示已复制请求，最终结果见完成回调。
 * 回调在 FStorage 任务执行，只用于投递结果，禁止阻塞或直接访问 Flash。 */
typedef void (*SlaveConfigDone_t)(SlaveConfigResult_t result, uint32_t sequence);
SlaveConfigResult_t SlaveConfig_Submit(const SlaveConfigRequest_t *request,
                                       SlaveConfigDone_t done);
/* 复制最近一次通过校验的完整快照，sequence 为 Flash 版本，回退出厂表时为 0。 */
void SlaveConfig_Snapshot(SlaveTable_t *table, uint32_t *sequence);

/* 仅 Task_FStorage 调用，先加载配置再挂载离线日志。 */
void SlaveConfig_Start(uint8_t driver_ready);
void SlaveConfig_Service(void);

#endif
