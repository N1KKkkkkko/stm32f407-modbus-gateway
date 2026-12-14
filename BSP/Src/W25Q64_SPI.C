/***********************************************************************
 * 文件名称：W25Q64_SPI.C
 * 功能说明：基于HAL SPI2的W25Q64底层驱动
 * 注意事项：
 *   1. 本驱动在任务上下文使用，擦写等待时会主动让出CPU。
 *   2. W25Q64只能由Task_FStorage一个任务独占访问。
 *   3. W25Q64_Program要求目标区域已擦除；W25Q64_Write会自动处理擦除。
 ***********************************************************************/

#include "W25Q64_SPI.h"

#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"
#include "main.h"
#include "spi.h"

#include <string.h>

/* W25Q64命令码，命令定义参考芯片数据手册和开发板例程。 */
#define W25Q64_CMD_WRITE_ENABLE          0x06U /* 写使能 */
#define W25Q64_CMD_WRITE_DISABLE         0x04U /* 写禁止 */
#define W25Q64_CMD_READ_STATUS1          0x05U /* 读取状态寄存器1 */
#define W25Q64_CMD_WRITE_STATUS1         0x01U /* 写状态寄存器1 */
#define W25Q64_CMD_READ_DATA             0x03U /* 普通连续读 */
#define W25Q64_CMD_PAGE_PROGRAM          0x02U /* 页编程 */
#define W25Q64_CMD_SECTOR_ERASE          0x20U /* 擦除4KB扇区 */
#define W25Q64_CMD_BLOCK_ERASE_64K       0xD8U /* 擦除64KB块 */
#define W25Q64_CMD_CHIP_ERASE            0xC7U /* 整片擦除 */
#define W25Q64_CMD_DEVICE_ID             0x90U /* 读取厂商和设备ID */
#define W25Q64_CMD_JEDEC_ID              0x9FU /* 读取JEDEC ID */
#define W25Q64_CMD_POWER_DOWN            0xB9U /* 进入掉电模式 */
#define W25Q64_CMD_RELEASE_POWER_DOWN    0xABU /* 释放掉电模式 */

/* 状态寄存器1的BUSY位，1表示芯片正在编程或擦除。 */
#define W25Q64_STATUS_BUSY               0x01U

/* 各类操作的超时时间，避免原例程无限while等待。 */
#define W25Q64_CMD_TIMEOUT_MS            100U   /* SPI命令超时 */
#define W25Q64_PAGE_PROGRAM_TIMEOUT_MS    50U   /* 页编程超时 */
#define W25Q64_SECTOR_ERASE_TIMEOUT_MS  1000U   /* 扇区擦除超时 */
#define W25Q64_BLOCK_ERASE_TIMEOUT_MS   3000U   /* 块擦除超时 */
#define W25Q64_CHIP_ERASE_TIMEOUT_MS  120000U   /* 整片擦除超时 */

/* 单次读取覆盖一个日志槽，连续读分段期间保持 CS 为低。 */
#define W25Q64_TRANSFER_CHUNK_SIZE       512U
#define W25Q64_DMA_TIMEOUT_MS            100U

volatile W25Q64_DmaStats_t g_w25q64_dma;

/* 单独放置覆盖写缓存，ARMCC 在只使用追加日志时可随 W25Q64_Write 一起裁剪。 */
#if defined(__CC_ARM)
#pragma arm section zidata="W25Q64_SectorCache"
#endif
static uint8_t s_w25q64_sector_buffer[W25Q64_SECTOR_SIZE];
#if defined(__CC_ARM)
#pragma arm section zidata
#endif

/* SPI2 为双线主机。读时发送 FF 提供时钟，写时同步接收并丢弃回读。
 * 独立 SRAM 缓冲使 DMA 不依赖调用者的地址区域及错误退出后的缓冲寿命。
 */
static uint8_t s_dma_tx[W25Q64_TRANSFER_CHUNK_SIZE];
static uint8_t s_dma_rx[W25Q64_TRANSFER_CHUNK_SIZE];
static StaticSemaphore_t s_dma_sem_storage;
static SemaphoreHandle_t s_dma_sem;
static volatile uint8_t s_dma_active;
static volatile uint8_t s_dma_success;

/* IRQ 只记录结果并唤醒持有 CS 的任务，不在中断内调度下一条命令。 */
static void W25Q64_DmaComplete(SPI_HandleTypeDef *hspi, uint8_t success)
{
    BaseType_t wake = pdFALSE;
    if (hspi == &hspi2 && s_dma_active != 0U)
    {
        s_dma_active = 0U;
        s_dma_success = success;
        (void)xSemaphoreGiveFromISR(s_dma_sem, &wake);
        portYIELD_FROM_ISR(wake);
    }
}

void HAL_SPI_TxRxCpltCallback(SPI_HandleTypeDef *hspi)
{
    W25Q64_DmaComplete(hspi, 1U);
}

void HAL_SPI_ErrorCallback(SPI_HandleTypeDef *hspi)
{
    W25Q64_DmaComplete(hspi, 0U);
}

/* HAL 的错误回调可能已经清除了 SPI DMA 请求位，但另一条流仍未结束。
 * 单独清理两个 Stream，保留 USART2 等其他 DMA1 用户的中断。 */
static void W25Q64_ResetStream(DMA_HandleTypeDef *dma)
{
    if (dma->State == HAL_DMA_STATE_BUSY)
    {
        (void)HAL_DMA_Abort(dma);
    }
    if (HAL_DMA_DeInit(dma) == HAL_OK)
    {
        (void)HAL_DMA_Init(dma);
    }
}

static void W25Q64_AbortDma(void)
{
    s_dma_active = 0U;
    HAL_NVIC_DisableIRQ(SPI2_IRQn);
    HAL_NVIC_DisableIRQ(DMA1_Stream3_IRQn);
    HAL_NVIC_DisableIRQ(DMA1_Stream4_IRQn);
    g_w25q64_dma.last_spi_error = hspi2.ErrorCode;
    (void)HAL_SPI_Abort(&hspi2);
    W25Q64_ResetStream(hspi2.hdmarx);
    W25Q64_ResetStream(hspi2.hdmatx);
    HAL_NVIC_ClearPendingIRQ(DMA1_Stream3_IRQn);
    HAL_NVIC_ClearPendingIRQ(DMA1_Stream4_IRQn);
    HAL_NVIC_ClearPendingIRQ(SPI2_IRQn);
    HAL_NVIC_EnableIRQ(DMA1_Stream3_IRQn);
    HAL_NVIC_EnableIRQ(DMA1_Stream4_IRQn);
    HAL_NVIC_EnableIRQ(SPI2_IRQn);
}

static uint8_t W25Q64_UseDma(uint16_t length)
{
#if W25Q64_DMA_MIN_BYTES != 0U
    return (length >= W25Q64_DMA_MIN_BYTES &&
            length <= W25Q64_TRANSFER_CHUNK_SIZE &&
            xTaskGetSchedulerState() == taskSCHEDULER_RUNNING);
#else
    (void)length;
    return 0U;
#endif
}

/* 保持 BSP 同步返回语义，等待硬件期间释放 CPU。传输开始后若发生错误，
 * 当前 CS 事务直接失败，不在同一命令下再次发送可能已写入的字节。 */
static W25Q64_Status_t W25Q64_TransferDma(
    const uint8_t *tx, uint8_t *rx, uint16_t length)
{
    W25Q64_Status_t result = W25Q64_STATUS_SPI_ERROR;

    if (s_dma_sem == NULL)
    {
        s_dma_sem = xSemaphoreCreateBinaryStatic(&s_dma_sem_storage);
        if (s_dma_sem == NULL)
        {
            g_w25q64_dma.errors++;
            return W25Q64_STATUS_SPI_ERROR;
        }
    }
    if (tx != NULL)
    {
        memcpy(s_dma_tx, tx, length);
    }
    else
    {
        memset(s_dma_tx, 0xFF, length);
    }

    (void)xSemaphoreTake(s_dma_sem, 0U);
    s_dma_success = 0U;
    s_dma_active = 1U;
    if (HAL_SPI_TransmitReceive_DMA(&hspi2, s_dma_tx, s_dma_rx, length) == HAL_OK)
    {
        if (xSemaphoreTake(s_dma_sem, pdMS_TO_TICKS(W25Q64_DMA_TIMEOUT_MS)) != pdTRUE)
        {
            g_w25q64_dma.timeouts++;
            result = W25Q64_STATUS_TIMEOUT;
        }
        else if (s_dma_success && hspi2.ErrorCode == HAL_SPI_ERROR_NONE &&
                 hspi2.hdmatx->ErrorCode == HAL_DMA_ERROR_NONE &&
                 hspi2.hdmarx->ErrorCode == HAL_DMA_ERROR_NONE)
        {
            if (rx != NULL)
            {
                memcpy(rx, s_dma_rx, length);
                g_w25q64_dma.read_bytes += length;
            }
            else
            {
                g_w25q64_dma.write_bytes += length;
            }
            return W25Q64_STATUS_OK;
        }
    }
    g_w25q64_dma.errors++;
    W25Q64_AbortDma();
    return result;
}

/* 拉低片选，开始一次W25Q64命令事务。 */
static void W25Q64_Select(void)
{
    HAL_GPIO_WritePin(
        SPI2_CS_GPIO_Port,
        SPI2_CS_Pin,
        GPIO_PIN_RESET);
}

/* 拉高片选，结束当前W25Q64命令事务。 */
static void W25Q64_Deselect(void)
{
    HAL_GPIO_WritePin(
        SPI2_CS_GPIO_Port,
        SPI2_CS_Pin,
        GPIO_PIN_SET);
}

/**
 * @brief 通过HAL SPI发送指定长度数据。
 * @param data 待发送数据地址
 * @param length 待发送字节数
 * @return 驱动状态码
 */
static W25Q64_Status_t W25Q64_Transmit(
    const uint8_t *data,
    uint16_t length)
{
    if ((data == NULL) || (length == 0U))
    {
        return W25Q64_STATUS_PARAMETER;
    }

    if (W25Q64_UseDma(length))
    {
        return W25Q64_TransferDma(data, NULL, length);
    }
    if (HAL_SPI_Transmit(
            &hspi2,
            data,
            length,
            W25Q64_CMD_TIMEOUT_MS) != HAL_OK)
    {
        return W25Q64_STATUS_SPI_ERROR;
    }

    return W25Q64_STATUS_OK;
}

/**
 * @brief 通过HAL SPI接收指定长度数据。
 * @note 当前SPI配置为全双工主机模式，HAL_SPI_Receive会产生时钟。
 * @param data 接收缓冲区地址
 * @param length 待接收字节数
 * @return 驱动状态码
 */
static W25Q64_Status_t W25Q64_Receive(
    uint8_t *data,
    uint16_t length)
{
    if ((data == NULL) || (length == 0U))
    {
        return W25Q64_STATUS_PARAMETER;
    }

    if (W25Q64_UseDma(length))
    {
        return W25Q64_TransferDma(NULL, data, length);
    }
    if (HAL_SPI_Receive(
            &hspi2,
            data,
            length,
            W25Q64_CMD_TIMEOUT_MS) != HAL_OK)
    {
        return W25Q64_STATUS_SPI_ERROR;
    }

    return W25Q64_STATUS_OK;
}

/**
 * @brief 发送单字节命令，函数内部自动控制片选。
 * @param command W25Q64命令码
 * @return 驱动状态码
 */
static W25Q64_Status_t W25Q64_SendCommand(uint8_t command)
{
    W25Q64_Status_t status;

    W25Q64_Select();
    status = W25Q64_Transmit(&command, 1U);
    W25Q64_Deselect();
    return status;
}

/**
 * @brief 等待Flash忙状态时的延时。
 * @note FreeRTOS启动后使用vTaskDelay主动让出CPU，避免阻塞轮询任务。
 */
static void W25Q64_WaitDelay(void)
{
    if (xTaskGetSchedulerState() != taskSCHEDULER_NOT_STARTED)
    {
        (void)vTaskDelay(pdMS_TO_TICKS(1U));
    }
    else
    {
        HAL_Delay(1U);
    }
}

/**
 * @brief 等待W25Q64状态寄存器BUSY位清零。
 * @param timeout_ms 最大等待时间，单位毫秒
 * @return W25Q64_STATUS_OK表示空闲，W25Q64_STATUS_TIMEOUT表示超时
 */
W25Q64_Status_t W25Q64_WaitReady(uint32_t timeout_ms)
{
    uint32_t start_tick = HAL_GetTick();
    uint8_t status;

    for (;;)
    {
        W25Q64_Status_t read_status = W25Q64_ReadStatus(&status);
        if (read_status != W25Q64_STATUS_OK)
        {
            return read_status;
        }

        if ((status & W25Q64_STATUS_BUSY) == 0U)
        {
            return W25Q64_STATUS_OK;
        }

        if ((HAL_GetTick() - start_tick) >= timeout_ms)
        {
            return W25Q64_STATUS_TIMEOUT;
        }

        W25Q64_WaitDelay();
    }
}

/**
 * @brief 读取W25Q64状态寄存器1。
 * @param status 保存状态值的缓冲区
 * @return 驱动状态码
 */
W25Q64_Status_t W25Q64_ReadStatus(uint8_t *status)
{
    uint8_t command = W25Q64_CMD_READ_STATUS1;
    W25Q64_Status_t result;

    if (status == NULL)
    {
        return W25Q64_STATUS_PARAMETER;
    }

    W25Q64_Select();
    result = W25Q64_Transmit(&command, 1U);
    if (result == W25Q64_STATUS_OK)
    {
        result = W25Q64_Receive(status, 1U);
    }
    W25Q64_Deselect();
    return result;
}

/* 置位WEL写使能锁存位，页编程和擦除前必须调用。 */
W25Q64_Status_t W25Q64_WriteEnable(void)
{
    return W25Q64_SendCommand(W25Q64_CMD_WRITE_ENABLE);
}

/* 清除WEL写使能锁存位。 */
W25Q64_Status_t W25Q64_WriteDisable(void)
{
    return W25Q64_SendCommand(W25Q64_CMD_WRITE_DISABLE);
}

/**
 * @brief 写状态寄存器1。
 * @param status 待写入的状态值
 * @return 驱动状态码
 */
W25Q64_Status_t W25Q64_WriteStatus(uint8_t status)
{
    uint8_t buffer[2] = {
        W25Q64_CMD_WRITE_STATUS1,
        status
    };
    W25Q64_Status_t result;

    result = W25Q64_WriteEnable();
    if (result != W25Q64_STATUS_OK)
    {
        return result;
    }

    W25Q64_Select();
    result = W25Q64_Transmit(buffer, sizeof(buffer));
    W25Q64_Deselect();
    if (result != W25Q64_STATUS_OK)
    {
        return result;
    }

    return W25Q64_WaitReady(W25Q64_PAGE_PROGRAM_TIMEOUT_MS);
}

/**
 * @brief 通过0x90命令读取W25Q64设备ID。
 * @return 正常返回0xEF16，读取失败返回0
 */
uint16_t W25Q64_ReadDeviceId(void)
{
    uint8_t command[4] = {
        W25Q64_CMD_DEVICE_ID,
        0x00U,
        0x00U,
        0x00U
    };
    uint8_t id_bytes[2] = {0U, 0U};
    W25Q64_Status_t result;

    W25Q64_Select();
    result = W25Q64_Transmit(command, sizeof(command));
    if (result == W25Q64_STATUS_OK)
    {
        result = W25Q64_Receive(id_bytes, sizeof(id_bytes));
    }
    W25Q64_Deselect();

    if (result != W25Q64_STATUS_OK)
    {
        return 0U;
    }

    return (uint16_t)(((uint16_t)id_bytes[0] << 8U) | id_bytes[1]);
}

/**
 * @brief 读取JEDEC ID，用于识别芯片厂商、类型和容量。
 * @param manufacturer_id 厂商ID，W25Q64为0xEF
 * @param memory_type 存储类型，W25Q64为0x40
 * @param capacity_id 容量ID，W25Q64为0x17
 * @return 驱动状态码
 */
W25Q64_Status_t W25Q64_ReadJedecId(
    uint8_t *manufacturer_id,
    uint8_t *memory_type,
    uint8_t *capacity_id)
{
    uint8_t command = W25Q64_CMD_JEDEC_ID;
    uint8_t id_bytes[3];
    W25Q64_Status_t result;

    if ((manufacturer_id == NULL) ||
        (memory_type == NULL) ||
        (capacity_id == NULL))
    {
        return W25Q64_STATUS_PARAMETER;
    }

    W25Q64_Select();
    result = W25Q64_Transmit(&command, 1U);
    if (result == W25Q64_STATUS_OK)
    {
        result = W25Q64_Receive(id_bytes, sizeof(id_bytes));
    }
    W25Q64_Deselect();

    if (result != W25Q64_STATUS_OK)
    {
        return result;
    }

    *manufacturer_id = id_bytes[0];
    *memory_type = id_bytes[1];
    *capacity_id = id_bytes[2];
    return W25Q64_STATUS_OK;
}

/**
 * @brief 初始化并校验W25Q64。
 * @note 初始化前必须已经调用MX_SPI2_Init和MX_GPIO_Init。
 * @return 芯片正常返回W25Q64_STATUS_OK
 */
W25Q64_Status_t W25Q64_Init(void)
{
    uint8_t manufacturer_id;
    uint8_t memory_type;
    uint8_t capacity_id;
    W25Q64_Status_t result;

    W25Q64_Deselect();
    result = W25Q64_WaitReady(W25Q64_PAGE_PROGRAM_TIMEOUT_MS);
    if (result != W25Q64_STATUS_OK)
    {
        return result;
    }

    if (W25Q64_ReadDeviceId() != W25Q64_DEVICE_ID)
    {
        return W25Q64_STATUS_ID_ERROR;
    }

    result = W25Q64_ReadJedecId(
        &manufacturer_id,
        &memory_type,
        &capacity_id);
    if (result != W25Q64_STATUS_OK)
    {
        return result;
    }

    if ((manufacturer_id != W25Q64_MANUFACTURER_ID) ||
        (memory_type != W25Q64_MEMORY_TYPE_ID) ||
        (capacity_id != W25Q64_JEDEC_CAPACITY_ID))
    {
        return W25Q64_STATUS_ID_ERROR;
    }

    return W25Q64_STATUS_OK;
}

/**
 * @brief 从指定24位Flash地址连续读取数据。
 * @param address Flash起始地址，范围0到0x7FFFFF
 * @param buffer 数据接收缓冲区
 * @param length 读取字节数
 * @return 驱动状态码
 */
W25Q64_Status_t W25Q64_Read(
    uint32_t address,
    uint8_t *buffer,
    uint32_t length)
{
    uint8_t command[4];
    uint32_t remaining = length;
    uint8_t *write_ptr = buffer;
    W25Q64_Status_t result;

    if ((buffer == NULL) ||
        (length == 0U) ||
        (address >= W25Q64_CAPACITY) ||
        (length > (W25Q64_CAPACITY - address)))
    {
        return W25Q64_STATUS_PARAMETER;
    }

    /* 发送普通读命令和24位地址。 */
    command[0] = W25Q64_CMD_READ_DATA;
    command[1] = (uint8_t)(address >> 16U);
    command[2] = (uint8_t)(address >> 8U);
    command[3] = (uint8_t)address;

    W25Q64_Select();
    result = W25Q64_Transmit(command, sizeof(command));
    while ((result == W25Q64_STATUS_OK) && (remaining > 0U))
    {
        uint16_t chunk_length =
            (remaining > W25Q64_TRANSFER_CHUNK_SIZE)
                ? (uint16_t)W25Q64_TRANSFER_CHUNK_SIZE
                : (uint16_t)remaining;

        result = W25Q64_Receive(write_ptr, chunk_length);
        write_ptr += chunk_length;
        remaining -= chunk_length;
    }
    W25Q64_Deselect();
    return result;
}

/**
 * @brief 在单个256字节页内写入数据。
 * @note length不能跨越当前页边界，目标字节必须已经擦除为0xFF。
 * @param address 页内起始地址
 * @param buffer 待写入数据
 * @param length 写入字节数，范围1到256
 * @return 驱动状态码
 */
W25Q64_Status_t W25Q64_WritePage(
    uint32_t address,
    const uint8_t *buffer,
    uint32_t length)
{
    uint8_t command[4];
    uint32_t page_remaining;
    W25Q64_Status_t result;

    if ((buffer == NULL) ||
        (length == 0U) ||
        (address >= W25Q64_CAPACITY) ||
        (length > (W25Q64_CAPACITY - address)))
    {
        return W25Q64_STATUS_PARAMETER;
    }

    page_remaining = W25Q64_PAGE_SIZE - (address % W25Q64_PAGE_SIZE);
    if (length > page_remaining)
    {
        return W25Q64_STATUS_PARAMETER;
    }

    result = W25Q64_WriteEnable();
    if (result != W25Q64_STATUS_OK)
    {
        return result;
    }

    /* 发送页编程命令和24位地址。 */
    command[0] = W25Q64_CMD_PAGE_PROGRAM;
    command[1] = (uint8_t)(address >> 16U);
    command[2] = (uint8_t)(address >> 8U);
    command[3] = (uint8_t)address;

    W25Q64_Select();
    result = W25Q64_Transmit(command, sizeof(command));
    if (result == W25Q64_STATUS_OK)
    {
        result = W25Q64_Transmit(buffer, (uint16_t)length);
    }
    W25Q64_Deselect();
    if (result != W25Q64_STATUS_OK)
    {
        return result;
    }

    return W25Q64_WaitReady(W25Q64_PAGE_PROGRAM_TIMEOUT_MS);
}

/**
 * @brief 自动跨页编程写入数据。
 * @note 只执行页编程，不会自动擦除，目标区域必须已经为0xFF。
 * @param address Flash起始地址
 * @param buffer 待写入数据
 * @param length 写入字节数
 * @return 驱动状态码
 */
W25Q64_Status_t W25Q64_Program(
    uint32_t address,
    const uint8_t *buffer,
    uint32_t length)
{
    uint32_t remaining = length;
    const uint8_t *read_ptr = buffer;
    W25Q64_Status_t result = W25Q64_STATUS_OK;

    if ((buffer == NULL) ||
        (length == 0U) ||
        (address >= W25Q64_CAPACITY) ||
        (length > (W25Q64_CAPACITY - address)))
    {
        return W25Q64_STATUS_PARAMETER;
    }

    while (remaining > 0U)
    {
        uint32_t page_remaining =
            W25Q64_PAGE_SIZE - (address % W25Q64_PAGE_SIZE);
        uint16_t chunk_length =
            (remaining > page_remaining)
                ? (uint16_t)page_remaining
                : (uint16_t)remaining;

        result = W25Q64_WritePage(address, read_ptr, chunk_length);
        if (result != W25Q64_STATUS_OK)
        {
            break;
        }

        address += chunk_length;
        read_ptr += chunk_length;
        remaining -= chunk_length;
    }

    return result;
}

/**
 * @brief 带擦除处理的安全写入接口。
 * @note 先读取4KB扇区，目标区域不是0xFF时执行扇区读改写。
 *       该接口会增加Flash擦写次数，离线日志应优先使用Program。
 * @param address Flash起始地址
 * @param buffer 待写入数据
 * @param length 写入字节数
 * @return 驱动状态码
 */
W25Q64_Status_t W25Q64_Write(
    uint32_t address,
    const uint8_t *buffer,
    uint32_t length)
{
    uint32_t remaining = length;
    const uint8_t *read_ptr = buffer;
    W25Q64_Status_t result = W25Q64_STATUS_OK;

    if ((buffer == NULL) ||
        (length == 0U) ||
        (address >= W25Q64_CAPACITY) ||
        (length > (W25Q64_CAPACITY - address)))
    {
        return W25Q64_STATUS_PARAMETER;
    }

    while (remaining > 0U)
    {
        uint32_t sector_base =
            address - (address % W25Q64_SECTOR_SIZE);
        uint16_t sector_offset =
            (uint16_t)(address % W25Q64_SECTOR_SIZE);
        uint32_t sector_remaining =
            W25Q64_SECTOR_SIZE - sector_offset;
        uint16_t chunk_length =
            (remaining > sector_remaining)
                ? (uint16_t)sector_remaining
                : (uint16_t)remaining;
        uint16_t index;
        uint8_t need_erase = 0U;

        /* 先读出目标4KB扇区，保留不需要修改的原有数据。 */
        result = W25Q64_Read(
            sector_base,
            s_w25q64_sector_buffer,
            W25Q64_SECTOR_SIZE);
        if (result != W25Q64_STATUS_OK)
        {
            break;
        }

        /* 非0xFF区域不能直接编程，必须执行擦除。 */
        for (index = 0U; index < chunk_length; index++)
        {
            if (s_w25q64_sector_buffer[sector_offset + index] != 0xFFU)
            {
                need_erase = 1U;
                break;
            }
        }

        if (need_erase != 0U)
        {
            (void)memcpy(
                &s_w25q64_sector_buffer[sector_offset],
                read_ptr,
                chunk_length);

            /* 更新扇区缓存后，按整扇区写回。 */
            result = W25Q64_EraseSector(sector_base);
            if (result == W25Q64_STATUS_OK)
            {
                result = W25Q64_Program(
                    sector_base,
                    s_w25q64_sector_buffer,
                    W25Q64_SECTOR_SIZE);
            }
        }
        else
        {
            /* 目标区域已经擦除，可以直接编程。 */
            result = W25Q64_Program(address, read_ptr, chunk_length);
        }

        if (result != W25Q64_STATUS_OK)
        {
            break;
        }

        address += chunk_length;
        read_ptr += chunk_length;
        remaining -= chunk_length;
    }

    return result;
}

/**
 * @brief 擦除一个4KB扇区。
 * @param address 扇区起始地址，必须按4096字节对齐
 * @return 驱动状态码
 */
W25Q64_Status_t W25Q64_EraseSector(uint32_t address)
{
    uint8_t command[4];
    W25Q64_Status_t result;

    if ((address % W25Q64_SECTOR_SIZE) != 0U ||
        (address >= W25Q64_CAPACITY))
    {
        return W25Q64_STATUS_PARAMETER;
    }

    result = W25Q64_WriteEnable();
    if (result != W25Q64_STATUS_OK)
    {
        return result;
    }

    /* 发送4KB扇区擦除命令和24位地址。 */
    command[0] = W25Q64_CMD_SECTOR_ERASE;
    command[1] = (uint8_t)(address >> 16U);
    command[2] = (uint8_t)(address >> 8U);
    command[3] = (uint8_t)address;

    W25Q64_Select();
    result = W25Q64_Transmit(command, sizeof(command));
    W25Q64_Deselect();
    if (result != W25Q64_STATUS_OK)
    {
        return result;
    }

    return W25Q64_WaitReady(W25Q64_SECTOR_ERASE_TIMEOUT_MS);
}

/**
 * @brief 擦除一个64KB块。
 * @param address 块起始地址，必须按65536字节对齐
 * @return 驱动状态码
 */
W25Q64_Status_t W25Q64_EraseBlock64K(uint32_t address)
{
    uint8_t command[4];
    W25Q64_Status_t result;

    if ((address % W25Q64_BLOCK_SIZE) != 0U ||
        (address >= W25Q64_CAPACITY))
    {
        return W25Q64_STATUS_PARAMETER;
    }

    result = W25Q64_WriteEnable();
    if (result != W25Q64_STATUS_OK)
    {
        return result;
    }

    /* 发送64KB块擦除命令和24位地址。 */
    command[0] = W25Q64_CMD_BLOCK_ERASE_64K;
    command[1] = (uint8_t)(address >> 16U);
    command[2] = (uint8_t)(address >> 8U);
    command[3] = (uint8_t)address;

    W25Q64_Select();
    result = W25Q64_Transmit(command, sizeof(command));
    W25Q64_Deselect();
    if (result != W25Q64_STATUS_OK)
    {
        return result;
    }

    return W25Q64_WaitReady(W25Q64_BLOCK_ERASE_TIMEOUT_MS);
}

/**
 * @brief 擦除整个W25Q64芯片。
 * @note 会清除所有数据，耗时可能达到数十秒。
 * @return 驱动状态码
 */
W25Q64_Status_t W25Q64_EraseChip(void)
{
    W25Q64_Status_t result;

    result = W25Q64_WriteEnable();
    if (result != W25Q64_STATUS_OK)
    {
        return result;
    }

    result = W25Q64_SendCommand(W25Q64_CMD_CHIP_ERASE);
    if (result != W25Q64_STATUS_OK)
    {
        return result;
    }

    return W25Q64_WaitReady(W25Q64_CHIP_ERASE_TIMEOUT_MS);
}

/* 发送掉电命令，降低W25Q64空闲功耗。 */
W25Q64_Status_t W25Q64_PowerDown(void)
{
    return W25Q64_SendCommand(W25Q64_CMD_POWER_DOWN);
}

/* 唤醒W25Q64，并等待芯片退出掉电模式。 */
W25Q64_Status_t W25Q64_WakeUp(void)
{
    W25Q64_Status_t result;

    result = W25Q64_SendCommand(W25Q64_CMD_RELEASE_POWER_DOWN);
    if (result == W25Q64_STATUS_OK)
    {
        W25Q64_WaitDelay();
    }
    return result;
}
