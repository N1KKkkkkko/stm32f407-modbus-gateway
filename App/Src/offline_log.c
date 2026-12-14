/* W25Q64 离线环形日志。固定两页一槽，先写数据，最后单独提交。
 * 确认字节只从 FF 写到 00，避免每个 PUBACK 都擦写同一元数据扇区。
 */
#include <stddef.h>
#include <string.h>
#include "offline_log.h"

#define LOG_MAGIC       0x314C5747UL   /* 小端 "GWL1" */
#define SLOT_BYTES      512U
#define SECTOR_SLOTS    (W25Q64_SECTOR_SIZE / SLOT_BYTES)
#define SLOT_COUNT      ((OFFLINE_FLASH_END - OFFLINE_FLASH_BASE) / SLOT_BYTES)
#define COMMITTED       0xA5U
#define ACKED           0x00U

/* V1 固定为 F407 小端、32 位 float，保存原采样时间和载荷，不保存指针。
 * 修改设备布局时必须升级格式版本，禁止用新结构解释旧数据。
 */
typedef struct
{
    uint32_t magic;
    uint32_t sequence;
    uint32_t count;
    uint32_t data_crc;
    uint32_t header_crc;
    uint8_t committed;
    uint8_t ack[DATA_PER_BLOCK];
    uint8_t reserved[2];
} LogHeader_t;

typedef struct
{
    LogHeader_t header;
    DeviceData_Rx_Data_t data[DATA_PER_BLOCK];
    uint8_t unused[SLOT_BYTES - sizeof(LogHeader_t) -
                   DATA_PER_BLOCK * sizeof(DeviceData_Rx_Data_t)];
} LogSlot_t;

typedef char LogLayoutCheck[
    (sizeof(LogHeader_t) == 32U && sizeof(LogSlot_t) == SLOT_BYTES &&
     sizeof(DeviceData_Rx_Data_t) == 44U && DATA_PER_BLOCK == 9U &&
     offsetof(DeviceData_Rx_Data_t, payload) == 12U &&
     OFFLINE_FLASH_BASE % W25Q64_SECTOR_SIZE == 0U &&
     OFFLINE_FLASH_END % W25Q64_SECTOR_SIZE == 0U &&
     OFFLINE_FLASH_END <= W25Q64_CAPACITY &&
     OFFLINE_FLASH_END > OFFLINE_FLASH_BASE && SLOT_COUNT >= 16U) ? 1 : -1];

/* 每个扇区用一个字节标记尚未消费的槽。所有状态均可从 Flash 重建。 */
static uint8_t s_pending[SLOT_COUNT / SECTOR_SLOTS];
static uint32_t s_head;
static uint32_t s_tail;
static uint32_t s_sequence;
static uint32_t s_count;
static LogSlot_t s_slot;

static uint32_t SlotAddress(uint32_t slot)
{
    return OFFLINE_FLASH_BASE + slot * SLOT_BYTES;
}

static uint32_t LogCrc(const void *data, uint32_t length)
{
    const uint8_t *p = (const uint8_t *)data;
    uint32_t crc = 0xFFFFFFFFU;
    uint32_t bit;

    while (length-- != 0U)
    {
        crc ^= *p++;
        for (bit = 0U; bit < 8U; bit++)
        {
            crc = (crc >> 1U) ^ ((crc & 1U) ? 0xEDB88320U : 0U);
        }
    }
    return ~crc;
}

static uint8_t HeaderValid(const LogHeader_t *h)
{
    return (h->magic == LOG_MAGIC && h->count > 0U &&
            h->count <= DATA_PER_BLOCK &&
            h->header_crc == LogCrc(h, offsetof(LogHeader_t, header_crc)));
}

static uint32_t FirstPending(const LogHeader_t *h)
{
    uint32_t i = 0U;
    while (i < h->count && h->ack[i] == ACKED)
    {
        i++;
    }
    return i;
}

static uint8_t PendingBit(uint32_t slot)
{
    return (uint8_t)(1U << (slot % SECTOR_SLOTS));
}

uint32_t OfflineLog_Count(void)
{
    return s_count;
}

/* 仅扫槽头，载荷在补传时校验。序号差按有符号数比较，允许 32 位回绕。 */
OfflineResult_t OfflineLog_Mount(void)
{
    LogHeader_t h;
    uint32_t slot;
    uint32_t oldest = 0U;
    uint8_t found = 0U;

    memset(s_pending, 0, sizeof(s_pending));
    s_count = 0U;
    s_head = 0U;
    s_tail = 0U;
    s_sequence = 0U;
    for (slot = 0U; slot < SLOT_COUNT; slot++)
    {
        uint32_t remaining;
        if (W25Q64_Read(SlotAddress(slot), (uint8_t *)&h, sizeof(h)) != W25Q64_STATUS_OK)
        {
            return LOG_IO_ERROR;
        }
        if (h.committed != COMMITTED || !HeaderValid(&h))
        {
            continue;
        }
        if (!found || (int32_t)(h.sequence - s_sequence) > 0)
        {
            found = 1U;
            s_sequence = h.sequence;
            s_tail = (slot + 1U) % SLOT_COUNT;
        }
        remaining = h.count - FirstPending(&h);
        if (remaining != 0U)
        {
            if (s_count == 0U || (int32_t)(h.sequence - oldest) < 0)
            {
                oldest = h.sequence;
                s_head = slot;
            }
            s_pending[slot / SECTOR_SLOTS] |= PendingBit(slot);
            s_count += remaining;
        }
    }
    return LOG_OK;
}

static uint8_t SlotBlank(void)
{
    const uint8_t *p = (const uint8_t *)&s_slot;
    uint32_t i;
    for (i = 0U; i < SLOT_BYTES; i++)
    {
        if (p[i] != 0xFFU)
        {
            return 0U;
        }
    }
    return 1U;
}

/* 回绕到扇区首槽时，逐槽检查归属，绝不擦除未确认数据和未知格式。
 * 扇区内部遇到掉电留下的半写槽则向后跳过，不在原地址重复编程。
 */
static OfflineResult_t PrepareSector(void)
{
    uint8_t erase = 0U;
    uint32_t i;

    if (s_pending[s_tail / SECTOR_SLOTS] != 0U)
    {
        return LOG_FULL;
    }
    for (i = 0U; i < SECTOR_SLOTS; i++)
    {
        const LogHeader_t *h = &s_slot.header;
        if (W25Q64_Read(SlotAddress(s_tail + i), (uint8_t *)&s_slot, SLOT_BYTES) != W25Q64_STATUS_OK)
        {
            return LOG_IO_ERROR;
        }
        if (!SlotBlank())
        {
            if (!HeaderValid(h))
            {
                return LOG_FOREIGN;
            }
            if (h->committed == COMMITTED && FirstPending(h) < h->count)
            {
                /* 正常未确认槽已由 s_pending 拦截，此处是被隔离的损坏槽。 */
                return LOG_FOREIGN;
            }
            erase = 1U;
        }
    }
    if (erase && W25Q64_EraseSector(SlotAddress(s_tail)) != W25Q64_STATUS_OK)
    {
        return LOG_IO_ERROR;
    }
    return LOG_OK;
}

static OfflineResult_t PrepareSlot(void)
{
    uint32_t scanned;
    while (s_tail % SECTOR_SLOTS != 0U)
    {
        if (W25Q64_Read(SlotAddress(s_tail), (uint8_t *)&s_slot, SLOT_BYTES) != W25Q64_STATUS_OK)
        {
            return LOG_IO_ERROR;
        }
        if (SlotBlank())
        {
            return LOG_OK;
        }
        s_tail = (s_tail + 1U) % SLOT_COUNT;
    }

    /* 掉电可能只写了半个槽头。跳过无法识别的扇区，不阻塞后续空白区。 */
    for (scanned = 0U; scanned < SLOT_COUNT; scanned += SECTOR_SLOTS)
    {
        OfflineResult_t result = PrepareSector();
        if (result != LOG_FOREIGN)
        {
            return result;
        }
        s_tail = (s_tail + SECTOR_SLOTS) % SLOT_COUNT;
    }
    return LOG_FOREIGN;
}

OfflineResult_t OfflineLog_Append(const DataBlock_t *block)
{
    LogHeader_t *h = &s_slot.header;
    uint32_t address;
    uint32_t bytes;
    uint8_t mark = COMMITTED;
    OfflineResult_t result;

    if (block == NULL || block->data_count == 0U || block->data_count > DATA_PER_BLOCK)
    {
        return LOG_INVALID;
    }
    result = PrepareSlot();
    if (result != LOG_OK)
    {
        return result;
    }

    address = SlotAddress(s_tail);
    bytes = block->data_count * sizeof(block->data[0]);
    memset(h, 0xFF, sizeof(*h));
    h->magic = LOG_MAGIC;
    h->sequence = s_sequence + 1U;
    h->count = block->data_count;
    memcpy(s_slot.data, block->data, bytes);
    h->data_crc = LogCrc(s_slot.data, bytes);
    h->header_crc = LogCrc(h, offsetof(LogHeader_t, header_crc));

    /* 回读校验后才写提交标记，半写记录不会成为有效历史。 */
    if (W25Q64_Program(address, (const uint8_t *)&s_slot, sizeof(*h) + bytes) != W25Q64_STATUS_OK ||
        W25Q64_Read(address, (uint8_t *)&s_slot, sizeof(*h) + bytes) != W25Q64_STATUS_OK ||
        !HeaderValid(h) || h->sequence != s_sequence + 1U || h->count != block->data_count ||
        h->committed != 0xFFU || FirstPending(h) != 0U ||
        h->data_crc != LogCrc(s_slot.data, bytes))
    {
        return LOG_IO_ERROR;
    }
    address += offsetof(LogHeader_t, committed);
    if (W25Q64_Program(address, &mark, 1U) != W25Q64_STATUS_OK &&
        W25Q64_WaitReady(50U) != W25Q64_STATUS_OK)
    {
        return LOG_IO_ERROR;
    }
    if (W25Q64_Read(address, &mark, 1U) != W25Q64_STATUS_OK || mark != COMMITTED)
    {
        return LOG_IO_ERROR;
    }
    if (s_count == 0U)
    {
        s_head = s_tail;
    }
    s_pending[s_tail / SECTOR_SLOTS] |= PendingBit(s_tail);
    s_count += block->data_count;
    s_sequence++;
    s_tail = (s_tail + 1U) % SLOT_COUNT;
    return LOG_OK;
}

static void AdvanceHead(void)
{
    s_pending[s_head / SECTOR_SLOTS] &= (uint8_t)~PendingBit(s_head);
    if (s_count != 0U)
    {
        uint32_t start = s_head;
        do
        {
            s_head = (s_head + 1U) % SLOT_COUNT;
            if ((s_pending[s_head / SECTOR_SLOTS] & PendingBit(s_head)) != 0U)
            {
                return;
            }
        } while (s_head != start);
        /* 状态位异常时也不得让存储任务陷入死循环。 */
        s_count = 0U;
    }
}

OfflineResult_t OfflineLog_Peek(OfflineItem_t *item)
{
    const LogHeader_t *h = &s_slot.header;
    uint32_t index;

    if (s_count == 0U)
    {
        return LOG_EMPTY;
    }
    if (W25Q64_Read(SlotAddress(s_head), (uint8_t *)&s_slot, sizeof(s_slot)) != W25Q64_STATUS_OK ||
        h->committed != COMMITTED || !HeaderValid(h))
    {
        return LOG_IO_ERROR;
    }
    index = FirstPending(h);
    if (index >= h->count)
    {
        return LOG_IO_ERROR;
    }
    if (LogCrc(s_slot.data, h->count * sizeof(s_slot.data[0])) != h->data_crc)
    {
        /* 损坏的槽跳过本次回放，保留介质现场，不能伪造 PUBACK。 */
        s_count -= h->count - index;
        AdvanceHead();
        return LOG_CORRUPT;
    }
    item->sequence = h->sequence;
    item->index = (uint8_t)index;
    item->sample = s_slot.data[index];
    return LOG_OK;
}

OfflineResult_t OfflineLog_Ack(const OfflineItem_t *item)
{
    LogHeader_t h;
    uint32_t address;
    uint8_t mark = ACKED;

    if (s_count == 0U)
    {
        return LOG_EMPTY;
    }
    address = SlotAddress(s_head);
    if (W25Q64_Read(address, (uint8_t *)&h, sizeof(h)) != W25Q64_STATUS_OK ||
        !HeaderValid(&h) || h.committed != COMMITTED)
    {
        return LOG_IO_ERROR;
    }
    if (item->sequence != h.sequence || item->index != FirstPending(&h) ||
        item->index >= h.count)
    {
        return LOG_INVALID;
    }
    address += offsetof(LogHeader_t, ack) + item->index;
    if (W25Q64_Program(address, &mark, 1U) != W25Q64_STATUS_OK ||
        W25Q64_Read(address, &mark, 1U) != W25Q64_STATUS_OK || mark != ACKED)
    {
        return LOG_IO_ERROR;
    }
    s_count--;
    if (item->index + 1U == h.count)
    {
        AdvanceHead();
    }
    return LOG_OK;
}
