/* 实例表和设备功能表一起持久化。FStorage 独占 Flash，Pollin 按版本加载。 */
#include <stddef.h>
#include <string.h>
#include "FreeRTOS.h"
#include "task.h"
#include "app_tasks.h"
#include "slave_config.h"
#include "offline_log.h"
#include "flash_crc.h"

#define CONFIG_MAGIC_V1     0x31494C53UL  /* 小端 "SLI1"，仅含实例表 */
#define CONFIG_MAGIC        0x32494C53UL  /* 小端 "SLI2"，实例和功能表 */
#define CONFIG_VERSION      2U
#define CONFIG_COMMIT       0xA5U
#define CONFIG_RETRY_MS     2000U
#define V1_SIZE             276U
#define V1_CRC_OFFSET       268U
#define V1_COMMIT_OFFSET    272U

/* 两版的前 268 字节布局相同。V2 CRC 覆盖头、实例表及所有功能模板。 */
typedef struct
{
    uint32_t magic;
    uint16_t version;
    uint16_t size;
    uint32_t sequence;
    SlaveConfigData_t data;
    uint32_t crc;
    uint8_t committed;
    uint8_t reserved[3];
} ConfigImage_t;

typedef char ConfigLayoutCheck[
    sizeof(SlaveInstance_t) == 8U && sizeof(RS485_FuncTemplate_t) == 8U &&
    sizeof(DeviceTypeProfile_t) == 88U && sizeof(ConfigImage_t) == 980U &&
    offsetof(ConfigImage_t, data) + sizeof(SlaveTable_t) == V1_CRC_OFFSET &&
    offsetof(ConfigImage_t, committed) == 976U &&
    sizeof(ConfigImage_t) <= W25Q64_SECTOR_SIZE &&
    SLAVE_CONFIG_BASE_A % W25Q64_SECTOR_SIZE == 0U &&
    SLAVE_CONFIG_BASE_B % W25Q64_SECTOR_SIZE == 0U &&
    SLAVE_CONFIG_BASE_A + W25Q64_SECTOR_SIZE <= SLAVE_CONFIG_BASE_B &&
    SLAVE_CONFIG_BASE_B + W25Q64_SECTOR_SIZE <= OFFLINE_FLASH_BASE ? 1 : -1];

static const uint32_t s_address[2] = {SLAVE_CONFIG_BASE_A, SLAVE_CONFIG_BASE_B};
static const SlaveConfigData_t s_factory = {
    .instances = {.slots = {{1U, 1U, 1U, SLAVE_PROFILE_DTSD1352, 500U}}},
    .profiles = {
        {
            .device_type = DEV_TYPE_ACREL_METER,
            .max_regs_per_func = 6U,
            .func_count = 3U,
            .valid = 1U,
            .name = "DTSD1352",
            .func_table = {
                {MODBUS_FUNCTION_READ_HOLDING, ACREL_DTSD1352_PT_CT_ADDRESS,
                 ACREL_DTSD1352_PT_CT_COUNT, PACK_DTSD1352_PTCT},
                {MODBUS_FUNCTION_READ_HOLDING, ACREL_DTSD1352_TOTAL_ENERGY_ADDRESS,
                 ACREL_DTSD1352_TOTAL_ENERGY_COUNT, PACK_DTSD1352_ENERGY},
                {MODBUS_FUNCTION_READ_HOLDING, ACREL_DTSD1352_ABC_VOLATGE_CURRENT_ADDRESS,
                 ACREL_DTSD1352_ABC_VOLATGE_CURRENT_COUNT, PACK_DTSD1352_UI}
            }
        }
    }
};

/* 工作区不占用任务栈，写入和回读期间读者仍能取得旧快照。 */
static ConfigImage_t s_images[2];
static SlaveConfigData_t s_snapshot;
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
    uint32_t read_profile;  // 写入 1～8，回读到 request.profile，不改变配置
    uint32_t submit;
    SlaveConfigResult_t submit_result;
} g_slave_config_debug;
#endif

static uint8_t ProfileIdValid(uint16_t id)
{
    return id >= 1U && id <= SLAVE_PROFILE_CAPACITY;
}

static uint8_t EntryValid(const SlaveInstance_t *entry)
{
    return entry->valid == 1U && entry->enabled <= 1U &&
           entry->slave_address >= 1U && entry->slave_address <= 247U &&
           entry->poll_interval_ms > 0U &&
           entry->poll_interval_ms <= SLAVE_CONFIG_MAX_PERIOD_MS &&
           ProfileIdValid(entry->profile_id);
}

static SlaveConfigResult_t ValidateTable(const SlaveConfigData_t *data)
{
    const SlaveTable_t *table = &data->instances;
    uint32_t i, j;
    for (i = 0U; i < SLAVE_PROFILE_CAPACITY; ++i)
    {
        if (data->profiles[i].valid && !SlaveProfile_Validate(&data->profiles[i]))
        {
            return SLAVE_CFG_INVALID;
        }
    }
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
        if (!data->profiles[entry->profile_id - 1U].valid)
        {
            return SLAVE_CFG_PROFILE_MISSING;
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
        request->op > SLAVE_CFG_RESET_ALL ||
        ((request->op == SLAVE_CFG_PROFILE_SET || request->op == SLAVE_CFG_PROFILE_DELETE) &&
         !ProfileIdValid(request->index)) ||
        (request->op == SLAVE_CFG_PROFILE_SET && !SlaveProfile_Validate(&request->profile)) ||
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
    *table = s_published ? s_snapshot.instances : s_factory.instances;
    *sequence = s_sequence;
    taskEXIT_CRITICAL();
}

void SlaveConfig_ReadAll(SlaveConfigData_t *data, uint32_t *sequence)
{
    taskENTER_CRITICAL();
    memcpy(data, s_published ? &s_snapshot : &s_factory, sizeof(*data));
    *sequence = s_sequence;
    taskEXIT_CRITICAL();
}

SlaveConfigResult_t SlaveConfig_GetProfile(uint16_t profile_id, DeviceTypeProfile_t *profile)
{
    if (!ProfileIdValid(profile_id) || profile == NULL)
    {
        return SLAVE_CFG_INVALID;
    }
    taskENTER_CRITICAL();
    *profile = (s_published ? &s_snapshot : &s_factory)->profiles[profile_id - 1U];
    taskEXIT_CRITICAL();
    return profile->valid ? SLAVE_CFG_OK : SLAVE_CFG_PROFILE_MISSING;
}

static void Publish(const SlaveConfigData_t *table, uint32_t sequence)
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
           ValidateTable(&image->data) == SLAVE_CFG_OK;
}

/* 空白区保持 NOR 擦除态。 */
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

/* 只认完整的已知头或写入中断的前缀。未知版本的提交标记位置可能已变化。 */
static uint8_t KnownHeader(const ConfigImage_t *image)
{
    static const uint8_t v1[] = {'S','L','I','1',1U,0U,V1_SIZE & 0xFFU,V1_SIZE >> 8};
    static const uint8_t v2[] = {'S','L','I','2',CONFIG_VERSION,0U,
                                 sizeof(ConfigImage_t) & 0xFFU, sizeof(ConfigImage_t) >> 8};
    const uint8_t *bytes = (const uint8_t *)image;
    const uint8_t *header = image->magic == CONFIG_MAGIC_V1 ? v1 : v2;
    uint32_t i;
    for (i = 0U; i < sizeof(v2); ++i)
    {
        if (bytes[i] != header[i])
        {
            return IsBlank(bytes + i, sizeof(*image) - i);
        }
    }
    return 1U;
}

/* 返回 1 表示可以使用。V1 在 RAM 中补全固件出厂模板，迁移成功前保留原扇区。 */
static uint8_t DecodeImage(ConfigImage_t *image, uint8_t *foreign)
{
    const uint8_t *raw = (const uint8_t *)image;
    uint32_t legacy_crc;

    *foreign = !KnownHeader(image);
    if (*foreign)
    {
        return 0U;
    }
    if (image->magic == CONFIG_MAGIC_V1)
    {
        if (!IsBlank(raw + V1_SIZE, sizeof(*image) - V1_SIZE))
        {
            *foreign = 1U;
            return 0U;
        }
        memcpy(&legacy_crc, raw + V1_CRC_OFFSET, sizeof(legacy_crc));
        if (image->version != 1U || image->size != V1_SIZE ||
            raw[V1_COMMIT_OFFSET] != CONFIG_COMMIT ||
            legacy_crc != Flash_Crc32(raw, V1_CRC_OFFSET))
        {
            return 0U;
        }
        memcpy(image->data.profiles, s_factory.profiles, sizeof(image->data.profiles));
        return ValidateTable(&image->data) == SLAVE_CFG_OK;
    }
    return ImageValid(image);
}

/* 校验尾部空白和提交前的整段回读，独立缓冲保证迁移失败时源表仍可用。 */
static SlaveConfigResult_t CheckFlash(uint32_t address, const uint8_t *expected, uint32_t size)
{
    static uint8_t verify[W25Q64_PAGE_SIZE];
    while (size != 0U)
    {
        uint32_t chunk = size > sizeof(verify) ? sizeof(verify) : size;
        if (W25Q64_Read(address, verify, chunk) != W25Q64_STATUS_OK)
        {
            return SLAVE_CFG_IO;
        }
        if (expected == NULL)
        {
            if (!IsBlank(verify, chunk))
            {
                return SLAVE_CFG_FOREIGN;
            }
        }
        else
        {
            if (memcmp(verify, expected, chunk) != 0)
            {
                return SLAVE_CFG_IO;
            }
            expected += chunk;
        }
        address += chunk;
        size -= chunk;
    }
    return SLAVE_CFG_OK;
}

static SlaveConfigResult_t WriteImage(uint32_t target, ConfigImage_t *image, uint8_t blank)
{
    const uint8_t commit = CONFIG_COMMIT;
    const uint32_t address = s_address[target];
    const uint32_t length = offsetof(ConfigImage_t, committed);
    uint32_t crc;
    SlaveConfigResult_t result = CheckFlash(address + sizeof(*image), NULL,
                                             W25Q64_SECTOR_SIZE - sizeof(*image));
    if (result != SLAVE_CFG_OK)
    {
        return result;
    }
    image->magic = CONFIG_MAGIC;
    image->version = CONFIG_VERSION;
    image->size = sizeof(*image);
    image->crc = Flash_Crc32(image, offsetof(ConfigImage_t, crc));
    image->committed = 0xFFU;
    crc = image->crc;
    /* 仅擦除目标扇区。整份回读匹配后最后写入提交字节。 */
    if ((!blank && W25Q64_EraseSector(address) != W25Q64_STATUS_OK) ||
        W25Q64_Program(address, (const uint8_t *)image, length) != W25Q64_STATUS_OK ||
        CheckFlash(address, (const uint8_t *)image, length + 1U) != SLAVE_CFG_OK ||
        W25Q64_Program(address + length, &commit, 1U) != W25Q64_STATUS_OK ||
        W25Q64_Read(address, (uint8_t *)image, sizeof(*image)) != W25Q64_STATUS_OK ||
        !ImageValid(image) || image->crc != crc)
    {
        return SLAVE_CFG_IO;
    }
    return SLAVE_CFG_OK;
}

static SlaveConfigResult_t EditData(SlaveConfigData_t *data, const SlaveConfigRequest_t *request)
{
    uint32_t i;
    uint16_t index = request->index;
    SlaveTable_t *table = &data->instances;
    DeviceTypeProfile_t *profile;
    switch (request->op)
    {
        case SLAVE_CFG_SET:
            table->slots[index] = request->entry;
            break;
        case SLAVE_CFG_DELETE:
            memset(&table->slots[index], 0, sizeof(SlaveInstance_t));
            break;
        case SLAVE_CFG_DEFAULTS:
            *table = s_factory.instances;
            break;
        case SLAVE_CFG_PROFILE_SET:
            profile = &data->profiles[index - 1U];
            *profile = request->profile;
            /* 清理缩短功能表后不再使用的项，避免无意义的擦写。 */
            for (i = profile->func_count; i < SLAVE_FUNCTION_CAPACITY; ++i)
            {
                memset(&profile->func_table[i], 0, sizeof(profile->func_table[i]));
            }
            break;
        case SLAVE_CFG_PROFILE_DELETE:
            for (i = 0U; i < SLAVE_CONFIG_CAPACITY; ++i)
            {
                if (table->slots[i].valid && table->slots[i].profile_id == index)
                {
                    return SLAVE_CFG_PROFILE_IN_USE;
                }
            }
            memset(&data->profiles[index - 1U], 0, sizeof(DeviceTypeProfile_t));
            break;
        case SLAVE_CFG_RESET_ALL:
            *data = s_factory;
            break;
        case SLAVE_CFG_RELOAD:
            break;
        default:
            return SLAVE_CFG_INVALID;
    }
    return ValidateTable(data);
}

static void PublishIfChanged(const ConfigImage_t *image, uint8_t force)
{
    if (force || !s_published || s_sequence != image->sequence ||
        memcmp(&s_snapshot, &image->data, sizeof(s_snapshot)) != 0)
    {
        Publish(&image->data, image->sequence);
    }
}

/* 每次修改前重读两份记录，避免上次提交后回读失败导致误擦最新版本。 */
static SlaveConfigResult_t Process(const SlaveConfigRequest_t *request, uint8_t force_reload)
{
    uint32_t i, current = 0U, target;
    uint8_t found = 0U;
    uint8_t blank[2], foreign[2] = {0U, 0U};
    ConfigImage_t *image;
    const ConfigImage_t *source;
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
        if (!blank[i] && DecodeImage(image, &foreign[i]) &&
            (!found || (int32_t)(image->sequence - s_images[current].sequence) > 0))
        {
            found = 1U;
            current = i;
        }
    }

    source = found ? &s_images[current] : NULL;
    if (found && request->op == SLAVE_CFG_RELOAD && source->magic == CONFIG_MAGIC)
    {
        PublishIfChanged(source, force_reload);
        return SLAVE_CFG_OK;
    }
    target = found ? 1U - current : 0U;
    if (foreign[target] || (!found && foreign[1]))
    {
        if (found && request->op == SLAVE_CFG_RELOAD)
        {
            PublishIfChanged(source, force_reload);
        }
        return SLAVE_CFG_FOREIGN;
    }
    if (!found && !(blank[0] && blank[1]) && request->op != SLAVE_CFG_DEFAULTS &&
        request->op != SLAVE_CFG_RESET_ALL &&
        !(blank[1] && s_images[0].committed == 0xFFU &&
          s_images[0].magic != CONFIG_MAGIC_V1))
    {
        return SLAVE_CFG_CORRUPT;
    }

    image = &s_images[target];
    memcpy(&image->data, found ? &source->data : &s_factory, sizeof(image->data));
    image->sequence = found ? source->sequence + 1U : 1U;
    result = EditData(&image->data, request);
    if (result != SLAVE_CFG_OK)
    {
        return result;
    }
    if (found && source->magic == CONFIG_MAGIC &&
        memcmp(&image->data, &source->data, sizeof(image->data)) == 0)
    {
        PublishIfChanged(source, 0U);
        return SLAVE_CFG_OK;
    }
    result = WriteImage(target, image, blank[target]);
    if (result == SLAVE_CFG_OK)
    {
        Publish(&image->data, image->sequence);
    }
    else if (found && request->op == SLAVE_CFG_RELOAD)
    {
        /* 迁移失败不能丢掉用户原有的从站地址、使能和轮询周期。 */
        PublishIfChanged(source, force_reload);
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
    if (g_slave_config_debug.read_profile != 0U)
    {
        uint32_t id = g_slave_config_debug.read_profile;
        DeviceTypeProfile_t profile;
        SlaveConfigResult_t result = SLAVE_CFG_INVALID;
        if (id <= SLAVE_PROFILE_CAPACITY)
        {
            result = SlaveConfig_GetProfile((uint16_t)id, &profile);
            g_slave_config_debug.request.profile = profile;
            g_slave_config_debug.request.index = (uint16_t)id;
        }
        g_slave_config_debug.submit_result = result;
        g_slave_config_debug.read_profile = 0U;
    }
    else if (g_slave_config_debug.submit == 1U)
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
