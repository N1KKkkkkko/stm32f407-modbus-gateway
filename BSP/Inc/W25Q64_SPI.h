/***********************************************************************
 * 文件名称：W25Q64_SPI.h
 * 功能说明：W25Q64 SPI底层驱动接口
 ***********************************************************************/

#ifndef W25Q64_SPI_H
#define W25Q64_SPI_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define W25Q64_PAGE_SIZE             256U
#define W25Q64_SECTOR_SIZE          4096U
#define W25Q64_BLOCK_SIZE          65536U
#define W25Q64_CAPACITY           0x800000U

/* 单段达到此长度才启动 DMA。设置为 0 可对比纯阻塞传输。 */
#ifndef W25Q64_DMA_MIN_BYTES
#define W25Q64_DMA_MIN_BYTES          64U
#endif

/* Keil Watch 观察实际成功传输量，错误与等待超时单独计数。 */
typedef struct
{
    uint32_t read_bytes;
    uint32_t write_bytes;
    uint32_t errors;
    uint32_t timeouts;
    uint32_t last_spi_error;
} W25Q64_DmaStats_t;

extern volatile W25Q64_DmaStats_t g_w25q64_dma;

#define W25Q64_MANUFACTURER_ID      0xEFU
#define W25Q64_MEMORY_TYPE_ID       0x40U
#define W25Q64_JEDEC_CAPACITY_ID    0x17U
#define W25Q64_DEVICE_ID           0xEF16U

typedef enum
{
    W25Q64_STATUS_OK = 0,       /* 操作成功 */
    W25Q64_STATUS_ERROR,        /* 通用操作失败 */
    W25Q64_STATUS_TIMEOUT,      /* 等待Flash完成操作超时 */
    W25Q64_STATUS_PARAMETER,    /* 地址、长度或缓冲区参数非法 */
    W25Q64_STATUS_SPI_ERROR,    /* HAL SPI收发失败 */
    W25Q64_STATUS_ID_ERROR      /* 芯片ID与W25Q64不匹配 */
} W25Q64_Status_t;

/* 初始化W25Q64并校验Device ID和JEDEC ID。 */
W25Q64_Status_t W25Q64_Init(void);

/* 通过0x90命令读取Device ID，W25Q64正常返回0xEF16。 */
uint16_t W25Q64_ReadDeviceId(void);

/* 通过0x9F命令读取JEDEC ID，W25Q64正常返回EF 40 17。 */
W25Q64_Status_t W25Q64_ReadJedecId(
    uint8_t *manufacturer_id,
    uint8_t *memory_type,
    uint8_t *capacity_id);

/* 读取状态寄存器1，bit0为BUSY标志。 */
W25Q64_Status_t W25Q64_ReadStatus(uint8_t *status);

/* 写入状态寄存器1，修改前会自动发送写使能命令。 */
W25Q64_Status_t W25Q64_WriteStatus(uint8_t status);

/* 发送写使能命令，页编程和擦除前必须调用。 */
W25Q64_Status_t W25Q64_WriteEnable(void);

/* 发送写禁止命令，清除WEL写使能锁存位。 */
W25Q64_Status_t W25Q64_WriteDisable(void);

/* 等待BUSY标志清零，timeout_ms为最大等待毫秒数。 */
W25Q64_Status_t W25Q64_WaitReady(uint32_t timeout_ms);

/* 从指定24位地址连续读取length字节。 */
W25Q64_Status_t W25Q64_Read(
    uint32_t address,
    uint8_t *buffer,
    uint32_t length);

/* 在单个256字节页内编程，length不能跨页。 */
W25Q64_Status_t W25Q64_WritePage(
    uint32_t address,
    const uint8_t *buffer,
    uint32_t length);

/* 自动按页拆分编程，目标区域必须已擦除为0xFF。 */
W25Q64_Status_t W25Q64_Program(
    uint32_t address,
    const uint8_t *buffer,
    uint32_t length);

/* 带4KB扇区读改写的通用写接口，会自动擦除目标扇区。 */
W25Q64_Status_t W25Q64_Write(
    uint32_t address,
    const uint8_t *buffer,
    uint32_t length);

/* 擦除address所在的4KB扇区，address必须4KB对齐。 */
W25Q64_Status_t W25Q64_EraseSector(uint32_t address);

/* 擦除address所在的64KB块，address必须64KB对齐。 */
W25Q64_Status_t W25Q64_EraseBlock64K(uint32_t address);

/* 擦除整片Flash，耗时长且会清除全部离线数据。 */
W25Q64_Status_t W25Q64_EraseChip(void);

/* 进入掉电模式，降低空闲功耗。 */
W25Q64_Status_t W25Q64_PowerDown(void);

/* 从掉电模式唤醒并等待芯片恢复。 */
W25Q64_Status_t W25Q64_WakeUp(void);

#ifdef __cplusplus
}
#endif

#endif /* W25Q64_SPI_H */
