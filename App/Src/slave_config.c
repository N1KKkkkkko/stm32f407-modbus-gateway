/* 从站实例表持久化。只有 Task_FStorage 操作 W25Q64，Pollin 仅复制已验证的快照。 */
#include <stddef.h>
#include <string.h>
#include "FreeRTOS.h"
#include "task.h"
#include "app_tasks.h"
#include "SlaveMachine_form.h"
#include "offline_log.h"
#include "flash_crc.h"

#define CONFIG_MAGIC        0x31494C53UL  /* 小端 "SLI1" */
#define CONFIG_VERSION      1U
#define CONFIG_COMMIT       0xA5U
#define CONFIG_RETRY_MS     2000U

/* CRC 覆盖完整表和版本信息。最后单独编程 committed 字节。 */
typedef struct
{
    uint32_t magic;
    uint16_t version;
    uint16_t size;
    uint32_t sequence;
    SlaveTable_t table;
    uint32_t crc;
    uint8_t committed;
    uint8_t reserved[3];
} ConfigImage_t;

typedef char ConfigLayoutCheck[
    sizeof(SlaveInstance_t) == 8U && sizeof(ConfigImage_t) == 276U &&
    offsetof(ConfigImage_t, committed) == 272U &&
    sizeof(ConfigImage_t) <= W25Q64_SECTOR_SIZE &&
    SLAVE_CONFIG_BASE_A % W25Q64_SECTOR_SIZE == 0U &&
    SLAVE_CONFIG_BASE_B % W25Q64_SECTOR_SIZE == 0U &&
    SLAVE_CONFIG_BASE_A + W25Q64_SECTOR_SIZE <= SLAVE_CONFIG_BASE_B &&
    SLAVE_CONFIG_BASE_B + W25Q64_SECTOR_SIZE <= OFFLINE_FLASH_BASE ? 1 : -1];

static const uint32_t s_address[2] = {SLAVE_CONFIG_BASE_A, SLAVE_CONFIG_BASE_B};
static const SlaveTable_t s_factory = {
    .slots = {{1U, 1U, 1U, SLAVE_PROFILE_DTSD1352, 500U}}
};

/* 工作区不占用任务栈，写入和回读期间读者仍能取得旧快照。 */
static ConfigImage_t s_images[2];
static SlaveTable_t s_snapshot;
static uint32_t s_sequence;
static uint8_t s_published;
static uint8_t s_driver_ready;
static uint8_t s_retry;
static uint32_t s_retry_tick;

/* 静态单请求邮箱，写配置期间新请求返回 BUSY，互不覆盖。 */
static SlaveConfigRequest_t s_request;
static SlaveConfigDone_t s_done;
static volatile uint8_t s_pending_request;

#if APP_DEBUG_ENABLE
/* Keil Watch 填好 request 后最后写 submit=1，走与正式请求相同的校验路径。 */
volatile struct
{
    SlaveConfigRequest_t request;
    uint32_t submit;
    SlaveConfigResult_t submit_result;
} g_slave_config_debug;
#endif

const DeviceTypeProfile_t *SlaveConfig_ResolveProfile(uint8_t profile_id)
{
    switch (profile_id)
    {
        case SLAVE_PROFILE_DTSD1352:
            return &Acrel_DTSD1352_Profile;
        default:
            return NULL;
    }
}

static uint8_t EntryValid(const SlaveInstance_t *entry)
{
    return entry->valid == 1U && entry->enabled <= 1U &&
           entry->slave_address >= 1U && entry->slave_address <= 247U &&
           entry->poll_interval_ms > 0U &&
           entry->poll_interval_ms <= SLAVE_CONFIG_MAX_PERIOD_MS &&
           SlaveConfig_ResolveProfile(entry->profile_id) != NULL;
}

static SlaveConfigResult_t ValidateTable(const SlaveTable_t *table)
{
    uint32_t i, j;
    for (i = 0U; i < SLAVE_CONFIG_CAPACITY; ++i)
    {
        const SlaveInstance_t *entry = &table->slots[i];
        if (!entry->valid)
        {
            continue;
        }
        if (!EntryValid(entry))
        {
            return SLAVE_CFG_INVALID;
        }
        /* 暂停的设备仍然保留地址，防止恢复时产生冲突。 */
        for (j = 0U; j < i; ++j)
        {
            if (table->slots[j].valid &&
                table->slots[j].slave_address == entry->slave_address)
            {
                return SLAVE_CFG_DUPLICATE;
            }
        }
    }
    return SLAVE_CFG_OK;
}

SlaveConfigResult_t SlaveConfig_Submit(const SlaveConfigRequest_t *request,
                                       SlaveConfigDone_t done)
{
    SlaveConfigResult_t result = SLAVE_CFG_OK;
    if (request == NULL || request->op < SLAVE_CFG_SET ||
        request->op > SLAVE_CFG_DEFAULTS ||
        ((request->op == SLAVE_CFG_SET || request->op == SLAVE_CFG_DELETE) &&
         request->index >= SLAVE_CONFIG_CAPACITY) ||
        (request->op == SLAVE_CFG_SET && !EntryValid(&request->entry)))
    {
        return SLAVE_CFG_INVALID;
    }

    taskENTER_CRITICAL();
    if (!s_driver_ready || !s_published)
    {
        result = SLAVE_CFG_NOT_READY;
    }
    else if (s_pending_request)
    {
        result = SLAVE_CFG_BUSY;
    }
    else
    {
        s_request = *request;
        s_done = done;
        s_pending_request = 1U;
    }
    taskEXIT_CRITICAL();
    return result;
}

void SlaveConfig_Snapshot(SlaveTable_t *table, uint32_t *sequence)
{
    taskENTER_CRITICAL();
    *table = s_published ? s_snapshot : s_factory;
    *sequence = s_sequence;
    taskEXIT_CRITICAL();
}

static void Publish(const SlaveTable_t *table, uint32_t sequence)
{
    taskENTER_CRITICAL();
    s_snapshot = *table;
    s_sequence = sequence;
    s_published = 1U;
    taskEXIT_CRITICAL();
    APP_DEBUG_SET(slave_config_saved, sequence);
    (void)osThreadFlagsSet(Task_PollinHandle, POLLIN_FLAG_CONFIG_UPDATE);
}

static uint8_t ImageValid(const ConfigImage_t *image)
{
    return image->committed == CONFIG_COMMIT && image->magic == CONFIG_MAGIC &&
           image->version == CONFIG_VERSION && image->size == sizeof(*image) &&
           image->crc == Flash_Crc32(image, offsetof(ConfigImage_t, crc)) &&
           ValidateTable(&image->table) == SLAVE_CFG_OK;
}

/* 仅自动初始化全空白区域。拒绝擦除异构数据或新版本的表。 */
static uint8_t IsBlank(const uint8_t *data, uint32_t length)
{
    while (length-- != 0U)
    {
        if (*data++ != 0xFFU)
        {
            return 0U;
        }
    }
    return 1U;
}

/* 页编程中断可能只写入了魔数前几个字节，允许下次复用这个未提交槽。 */
static uint8_t IsPartialMagic(const ConfigImage_t *image)
{
    const uint32_t magic = CONFIG_MAGIC;
    const uint8_t *bytes = (const uint8_t *)image;
    uint32_t i;
    for (i = 1U; i < sizeof(magic); ++i)
    {
        if (memcmp(bytes, &magic, i) == 0 && IsBlank(bytes + i, sizeof(*image) - i))
        {
            return 1U;
        }
    }
    return 0U;
}

static SlaveConfigResult_t WriteImage(uint32_t target, ConfigImage_t *image, uint8_t blank)
{
    const uint8_t commit = CONFIG_COMMIT;
    const uint32_t address = s_address[target];
    const uint32_t length = offsetof(ConfigImage_t, committed);
    uint32_t crc;
    uint32_t offset;
    ConfigImage_t *verify = &s_images[1U - target];

    /* V1 独占一个扇区，尾部异常时保留未知数据。复用回读缓冲，不占栈。 */
    for (offset = sizeof(*image); offset < W25Q64_SECTOR_SIZE; )
    {
        uint32_t chunk = W25Q64_SECTOR_SIZE - offset;
        if (chunk > sizeof(*verify))
        {
            chunk = sizeof(*verify);
        }
        if (W25Q64_Read(address + offset, (uint8_t *)verify, chunk) != W25Q64_STATUS_OK)
        {
            return SLAVE_CFG_IO;
        }
        if (!IsBlank((const uint8_t *)verify, chunk))
        {
            return SLAVE_CFG_FOREIGN;
        }
        offset += chunk;
    }
    image->magic = CONFIG_MAGIC;
    image->version = CONFIG_VERSION;
    image->size = sizeof(*image);
    image->crc = Flash_Crc32(image, offsetof(ConfigImage_t, crc));
    crc = image->crc;
    /* 仅擦除目标扇区。另一份有效记录始终留在芯片上。 */
    if ((!blank && W25Q64_EraseSector(address) != W25Q64_STATUS_OK) ||
        W25Q64_Program(address, (const uint8_t *)image, length) != W25Q64_STATUS_OK ||
        W25Q64_Read(address, (uint8_t *)verify, sizeof(*verify)) != W25Q64_STATUS_OK ||
        memcmp(image, verify, length) != 0 || verify->committed != 0xFFU ||
        W25Q64_Program(address + length, &commit, 1U) != W25Q64_STATUS_OK ||
        W25Q64_Read(address, (uint8_t *)image, sizeof(*image)) != W25Q64_STATUS_OK ||
        !ImageValid(image) || image->crc != crc)
    {
        return SLAVE_CFG_IO;
    }
    return SLAVE_CFG_OK;
}

/* 每次修改前重读两份记录，避免上次提交后回读失败导致误擦最新版本。 */
static SlaveConfigResult_t Process(const SlaveConfigRequest_t *request, uint8_t force_reload)
{
    uint32_t i, current = 0U, target;
    uint8_t found = 0U;
    uint8_t blank[2], foreign[2];
    ConfigImage_t *image;
    SlaveConfigResult_t result;

    if (!s_driver_ready || W25Q64_WaitReady(1000U) != W25Q64_STATUS_OK)
    {
        return SLAVE_CFG_IO;
    }
    for (i = 0U; i < 2U; ++i)
    {
        image = &s_images[i];
        if (W25Q64_Read(s_address[i], (uint8_t *)image, sizeof(*image)) != W25Q64_STATUS_OK)
        {
            return SLAVE_CFG_IO;
        }
        blank[i] = IsBlank((const uint8_t *)image, sizeof(*image));
        foreign[i] = !blank[i] && ((image->magic != CONFIG_MAGIC && !IsPartialMagic(image)) ||
                     (image->version != CONFIG_VERSION && image->committed == CONFIG_COMMIT));
        if (ImageValid(image) &&
            (!found || (int32_t)(image->sequence - s_images[current].sequence) > 0))
        {
            found = 1U;
            current = i;
        }
    }

    if (found && request->op == SLAVE_CFG_RELOAD)
    {
        /* 故障重读若仍是原表，保留运行中的 PT/CT 和轮询进度。 */
        if (force_reload || !s_published || s_sequence != s_images[current].sequence ||
            memcmp(&s_snapshot, &s_images[current].table, sizeof(s_snapshot)) != 0)
        {
            Publish(&s_images[current].table, s_images[current].sequence);
        }
        return SLAVE_CFG_OK;
    }
    target = found ? 1U - current : 0U;
    if (foreign[target] || (!found && foreign[1]))
    {
        return SLAVE_CFG_FOREIGN;
    }
    if (!found && !(blank[0] && blank[1]) && request->op != SLAVE_CFG_DEFAULTS &&
        !(blank[1] && s_images[0].committed == 0xFFU))
    {
        return SLAVE_CFG_CORRUPT;
    }

    image = &s_images[target];
    image->table = found ? s_images[current].table : s_factory;
    image->sequence = found ? s_images[current].sequence + 1U : 1U;
    switch (request->op)
    {
        case SLAVE_CFG_SET:
            image->table.slots[request->index] = request->entry;
            break;
        case SLAVE_CFG_DELETE:
            memset(&image->table.slots[request->index], 0, sizeof(SlaveInstance_t));
            break;
        case SLAVE_CFG_DEFAULTS:
            image->table = s_factory;
            break;
        case SLAVE_CFG_RELOAD:  /* 全空片首次写入出厂表 */
            break;
        default:
            return SLAVE_CFG_INVALID;
    }
    result = ValidateTable(&image->table);
    if (result != SLAVE_CFG_OK)
    {
        return result;
    }
    if (found && memcmp(&image->table, &s_images[current].table, sizeof(SlaveTable_t)) == 0)
    {
        /* 相同配置不增加擦写次数。 */
        if (s_sequence != s_images[current].sequence || !s_published)
        {
            Publish(&s_images[current].table, s_images[current].sequence);
        }
        return SLAVE_CFG_OK;
    }
    result = WriteImage(target, image, blank[target]);
    if (result == SLAVE_CFG_OK)
    {
        Publish(&image->table, image->sequence);
    }
    return result;
}

static void Complete(SlaveConfigResult_t result)
{
    APP_DEBUG_SET(slave_config_result, result);
    /* I/O 错误时只重读，不盲目重复执行写命令。 */
    s_retry = (result == SLAVE_CFG_IO);
    s_retry_tick = osKernelGetTickCount();
    if (!s_published)
    {
        Publish(&s_factory, 0U);
    }
}

static const SlaveConfigRequest_t s_reload = {.op = SLAVE_CFG_RELOAD};

void SlaveConfig_Start(uint8_t driver_ready)
{
    s_driver_ready = driver_ready;
    if (!s_published || (driver_ready && s_retry))
    {
        Complete(Process(&s_reload, 0U));
    }
}

void SlaveConfig_Service(void)
{
#if APP_DEBUG_ENABLE
    if (g_slave_config_debug.submit == 1U)
    {
        SlaveConfigRequest_t command = g_slave_config_debug.request;
        g_slave_config_debug.submit_result = SlaveConfig_Submit(&command, NULL);
        g_slave_config_debug.submit = 0U;
    }
#endif
    if (s_pending_request)
    {
        SlaveConfigDone_t done = s_done;
        SlaveConfigResult_t result = Process(&s_request, 1U);
        Complete(result);
        taskENTER_CRITICAL();
        s_pending_request = 0U;
        taskEXIT_CRITICAL();
        if (done != NULL)
        {
            done(result, s_sequence);
        }
    }
    else if (s_driver_ready && s_retry &&
             osKernelGetTickCount() - s_retry_tick >= pdMS_TO_TICKS(CONFIG_RETRY_MS))
    {
        Complete(Process(&s_reload, 0U));
    }
}
