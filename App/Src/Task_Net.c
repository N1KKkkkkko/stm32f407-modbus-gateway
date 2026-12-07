/* Includes ------------------------------------------------------------------*/
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include "cmsis_os.h"

#include "app_tasks.h"
#include "app_message.h"
#include "lwip.h"
#include "lwip/apps/mqtt.h"
#include "lwip/tcpip.h"

#define JSON_PROTO_VER        1         //JSON协议版本
#define JSON_GW_ID            1         //网关ID
#define JSON_BUF_SIZE         2048      //JSON缓冲区大小(看情况可改)
#define MQTT_BROKER_IP0       192U
#define MQTT_BROKER_IP1       168U
#define MQTT_BROKER_IP2       100U
#define MQTT_BROKER_IP3       10U
#define MQTT_BROKER_PORT      1883U
#define MQTT_CLIENT_ID        "stm32f407-gateway-001"
#define MQTT_GATEWAY_ROOT     "gateway/001"
#define MQTT_STATUS_TOPIC     MQTT_GATEWAY_ROOT "/status"
#define MQTT_KEEPALIVE_SECONDS 30U
#define MQTT_CONNECT_TIMEOUT_MS 10000U
#define MQTT_PUBLISH_TIMEOUT_MS 5000U
#define MQTT_RETRY_DELAY_MS   1000U
#define MQTT_TOPIC_SIZE       96U
#define MQTT_PUBLISH_QOS      1U

extern struct netif gnetif;

/*---------------------------------------------------------JSON序列化化------------------------------------------------------------- */

static uint32_t s_seq = 0;
static mqtt_client_t *s_mqtt_client = NULL;
static osSemaphoreId_t s_mqtt_connect_sem = NULL;
static osSemaphoreId_t s_mqtt_publish_sem = NULL;
static volatile uint8_t s_mqtt_connected = 0U;
static volatile uint8_t s_mqtt_connecting = 0U;
static volatile err_t s_mqtt_publish_result = ERR_OK;

/*平时阻塞,等待队列,如果超时(6s,使用任务软件计时器)则主动读取队列.*/

/*JSON格式模板
{
  "p": 1,                                   //JSON协议版本
  "gw": 1,                                  //网关ID
  "seq": 1024,                              //包序号，Task_Net 维护，每包 +1，用于丢包检测
  "ts": 1732435200,                         //上云时间,读TimeStamp这个全局变量,Core\Src\main.c 111 TimeStamp为首次初始化,后续由定时器控制自增
  "cnt": 5,                                 //包内具体数据条数量
  "items": [                                //以下均为包内具体数据(该任务不能修改数据里的值,数据本身从队列Queue_DeviceData_Rx里来)
    {
      "ts": 1732435199,                     
      "t": 1,                               //type,type值(纯数字)对应App\Inc\app_message.h 25-33枚举值,不同type有不同的JSON填充模板
      "id": 3,
      "len": 32,
      "d": {
        "ep": 12345678,
        "ua": 2205, "ub": 2211, "uc": 2198,
        "ia": 1234, "ib": 1201, "ic": 1198,
        "pt": 1, "ct": 40
      }
    },
    {
      "ts": 1732435199,
      "t": 5,
      "id": 0,
      "len": 4,
      "d": { "temp": 365 }
    }
  ]
}*/

typedef struct
{
    char *buffer;           //JSON输出缓冲区
    size_t capacity;        //总容量
    size_t used;            //一些字节数
    uint8_t ok;             //写入状态
} JSON_Writer_t;

/* 带越界保护的 snprintf */
static uint8_t JSON_Write(JSON_Writer_t *writer, const char *format, ...)
{
    va_list args;
    int written;
    size_t remaining;

    if ((writer == NULL) || (format == NULL) || (writer->ok == 0U))
    {
        return 0U;
    }

    remaining = writer->capacity - writer->used;
    if (remaining == 0U)
    {
        writer->ok = 0U;
        return 0U;
    }

    va_start(args, format);
    written = vsnprintf(
        &writer->buffer[writer->used],
        remaining,
        format,
        args
    );
    va_end(args);

    if ((written < 0) || ((size_t)written >= remaining))
    {
        writer->ok = 0U;
        return 0U;
    }

    writer->used += (size_t)written;
    return 1U;
}

/* 浮点转换成整数（x 10*n）JSON不支持浮点数，纯计算函数 */
static long JSON_Scale(float value, float scale)
{
    float scaled = value * scale;
    return (long)(scaled + ((scaled >= 0.0f) ? 0.5f : -0.5f));
}

/* 具体的写函数，包含了JSON_Scale和JSON_Write*/
static uint8_t JSON_WriteItem(
    JSON_Writer_t *writer,
    const DeviceData_Rx_Data_t *item,
    uint8_t first)
{
    if (JSON_Write(
            writer,
            "%s{\"ts\":%lu,\"t\":%lu,\"id\":%u,\"len\":%u,\"d\":",
            (first != 0U) ? "" : ",",
            (unsigned long)item->timestamp,
            (unsigned long)item->dev_type,
            (unsigned int)item->dev_id,
            (unsigned int)item->data_len
        ) == 0U)
    {
        return 0U;
    }

    if (item->dev_type == DEV_TYPE_ACREL_METER)
    {
        return JSON_Write(
            writer,
            "{\"ep\":%ld,\"ua\":%ld,\"ub\":%ld,\"uc\":%ld,"
            "\"ia\":%ld,\"ib\":%ld,\"ic\":%ld,\"pt\":%u,\"ct\":%u}}",
            JSON_Scale(item->payload.Acrel.total_energy_kwh, 100.0f),
            JSON_Scale(item->payload.Acrel.Ua_v, 10.0f),
            JSON_Scale(item->payload.Acrel.Ub_v, 10.0f),
            JSON_Scale(item->payload.Acrel.Uc_v, 10.0f),
            JSON_Scale(item->payload.Acrel.Ia_a, 1000.0f),
            JSON_Scale(item->payload.Acrel.Ib_a, 1000.0f),
            JSON_Scale(item->payload.Acrel.Ic_a, 1000.0f),
            (unsigned int)item->payload.Acrel.pt,
            (unsigned int)item->payload.Acrel.ct
        );
    }

    if (item->dev_type == DEV_TYPE_GATEWAY_SELF)
    {
        return JSON_Write(
            writer,
            "{\"temp\":%ld}}",
            JSON_Scale(item->payload.GatewaySelf.temperature_c, 10.0f)
        );
    }

    return JSON_Write(writer, "{}");
}

int json_fill_block(char *buf, int size,
                    const DeviceData_Rx_t *blk,
                    uint32_t seq)
{
    JSON_Writer_t writer;
    uint32_t index;
    uint32_t count;
    uint32_t total_count;

    if ((buf == NULL) || (blk == NULL) || (size <= 0))
    {
        return 0;
    }

    count = blk->data_count;
    if (count > (ITEM_PER_BLOCK - 1U))
    {
        count = ITEM_PER_BLOCK - 1U;
    }
    total_count = count + 1U;

    writer.buffer = buf;
    writer.capacity = (size_t)size;
    writer.used = 0U;
    writer.ok = 1U;

    if (JSON_Write(
            &writer,
            "{\"p\":%u,\"gw\":%u,\"seq\":%lu,\"ts\":%lu,\"cnt\":%lu,\"items\":[",
            (unsigned int)JSON_PROTO_VER,
            (unsigned int)JSON_GW_ID,
            (unsigned long)seq,
            (unsigned long)TimeStamp,
            (unsigned long)total_count
        ) == 0U)
    {
        return 0;
    }

    for (index = 0U; index < count; index++)
    {
        if (JSON_WriteItem(&writer, &blk->data[index], (index == 0U)) == 0U)
        {
            return 0;
        }
    }

    if (JSON_WriteItem(
            &writer,
            &blk->data[ITEM_PER_BLOCK - 1U],
            (count == 0U)
        ) == 0U)
    {
        return 0;
    }

    if (JSON_Write(&writer, "]}") == 0U)
    {
        return 0;
    }

    return (int)writer.used;
}




/*---------------------------------------------------------MQTT Client------------------------------------------------------------- */
static const struct mqtt_connect_client_info_t s_mqtt_client_info =
{
    .client_id = MQTT_CLIENT_ID,
    .client_user = NULL,
    .client_pass = NULL,
    .keep_alive = MQTT_KEEPALIVE_SECONDS,
    .will_topic = MQTT_STATUS_TOPIC,
    .will_msg = "offline",
    .will_qos = MQTT_PUBLISH_QOS,
    .will_retain = 1U
};

/* MQTT连接回调运行在TCP/IP线程，只更新状态并释放信号量。 */
static void MQTT_ConnectionCallback(
    mqtt_client_t *client,
    void *arg,
    mqtt_connection_status_t status)
{
    (void)client;
    (void)arg;

    s_mqtt_connected =
        (status == MQTT_CONNECT_ACCEPTED) ? 1U : 0U;
    s_mqtt_connecting = 0U;
    if (s_mqtt_connect_sem != NULL)
    {
        (void)osSemaphoreRelease(s_mqtt_connect_sem);
    }
}

/* QoS1发布完成后记录结果，唤醒Task_Net。 */
static void MQTT_PublishCallback(void *arg, err_t err)
{
    (void)arg;
    s_mqtt_publish_result = err;
    if (s_mqtt_publish_sem != NULL)
    {
        (void)osSemaphoreRelease(s_mqtt_publish_sem);
    }
}

/* 网络层是否具备建立MQTT连接的条件。 */
uint8_t Net_is_Ready(void)
{
    uint8_t ready =
        ((netif_is_up(&gnetif) != 0U) &&
         (netif_is_link_up(&gnetif) != 0U)) ? 1U : 0U;

    APP_DEBUG_SET(net_link_ready, ready);
    return ready;
}

/* 创建MQTT客户端和内部同步信号量。 */
static uint8_t MQTT_ClientInit(void)
{
    if ((Queue_DeviceData_RxHandle == NULL) ||
        (gnetif.name[0] == 0U))
    {
        return 0U;
    }

    if (s_mqtt_connect_sem == NULL)
    {
        s_mqtt_connect_sem = osSemaphoreNew(1U, 0U, NULL);
    }
    if (s_mqtt_publish_sem == NULL)
    {
        s_mqtt_publish_sem = osSemaphoreNew(1U, 0U, NULL);
    }
    if ((s_mqtt_connect_sem == NULL) ||
        (s_mqtt_publish_sem == NULL))
    {
        return 0U;
    }

    if (s_mqtt_client == NULL)
    {
        LOCK_TCPIP_CORE();
        s_mqtt_client = mqtt_client_new();
        UNLOCK_TCPIP_CORE();
    }

    return (s_mqtt_client != NULL) ? 1U : 0U;
}

/* 主动断开MQTT连接并清理连接状态。 */
static void MQTT_ClientClose(void)
{
    if (s_mqtt_client != NULL)
    {
        LOCK_TCPIP_CORE();
        mqtt_disconnect(s_mqtt_client);
        UNLOCK_TCPIP_CORE();
    }
    s_mqtt_connected = 0U;
    s_mqtt_connecting = 0U;
}

/* 建立或恢复MQTT连接。 */
static uint8_t MQTT_ClientEnsureConnected(void)
{
    ip_addr_t broker_addr;
    err_t err;

    if (Net_is_Ready() == 0U)
    {
        if ((s_mqtt_connected != 0U) ||
            (s_mqtt_connecting != 0U))
        {
            MQTT_ClientClose();
        }
        return 0U;
    }

    if (s_mqtt_connected != 0U)
    {
        return 1U;
    }
    if (s_mqtt_connecting != 0U)
    {
        return 0U;
    }

    while (osSemaphoreAcquire(s_mqtt_connect_sem, 0U) == osOK)
    {
    }

    IP_ADDR4(
        &broker_addr,
        MQTT_BROKER_IP0,
        MQTT_BROKER_IP1,
        MQTT_BROKER_IP2,
        MQTT_BROKER_IP3);

    s_mqtt_connecting = 1U;
    APP_DEBUG_ADD(net_connect_attempts, 1U);
    APP_DEBUG_SET(net_connect_stage, 3U);

    LOCK_TCPIP_CORE();
    err = mqtt_client_connect(
        s_mqtt_client,
        &broker_addr,
        MQTT_BROKER_PORT,
        MQTT_ConnectionCallback,
        NULL,
        &s_mqtt_client_info);
    UNLOCK_TCPIP_CORE();

    APP_DEBUG_SET(net_connect_result, err);
    if (err != ERR_OK)
    {
        s_mqtt_connecting = 0U;
        APP_DEBUG_ADD(net_connect_failures, 1U);
        APP_DEBUG_SET(net_last_errno, err);
        return 0U;
    }

    if (osSemaphoreAcquire(
            s_mqtt_connect_sem,
            pdMS_TO_TICKS(MQTT_CONNECT_TIMEOUT_MS)) != osOK)
    {
        APP_DEBUG_ADD(net_connect_failures, 1U);
        MQTT_ClientClose();
        return 0U;
    }

    if (s_mqtt_connected == 0U)
    {
        APP_DEBUG_ADD(net_connect_failures, 1U);
        return 0U;
    }

    APP_DEBUG_SET(net_connect_stage, 9U);
    return 1U;
}

/* 构建与设备类型匹配的MQTT主题。 */
static uint8_t MQTT_BuildTopic(
    char *topic,
    size_t topic_size,
    const DeviceData_Rx_Data_t *item)
{
    int length;

    if ((topic == NULL) || (item == NULL))
    {
        return 0U;
    }

    if (item->dev_type == DEV_TYPE_ACREL_METER)
    {
        length = snprintf(
            topic,
            topic_size,
            "%s/acrel/%03u/measure",
            MQTT_GATEWAY_ROOT,
            (unsigned int)item->dev_id);
    }
    else if (item->dev_type == DEV_TYPE_GATEWAY_SELF)
    {
        length = snprintf(
            topic,
            topic_size,
            "%s/temp",
            MQTT_GATEWAY_ROOT);
    }
    else
    {
        length = snprintf(
            topic,
            topic_size,
            "%s/device/%03u/measure",
            MQTT_GATEWAY_ROOT,
            (unsigned int)item->dev_id);
    }

    return ((length > 0) &&
            ((size_t)length < topic_size)) ? 1U : 0U;
}

/* 为单条设备数据生成独立JSON消息。 */
static int JSON_FillSingleItem(
    char *buf,
    int size,
    const DeviceData_Rx_Data_t *item,
    uint32_t seq)
{
    JSON_Writer_t writer;

    if ((buf == NULL) || (item == NULL) || (size <= 0))
    {
        return 0;
    }

    writer.buffer = buf;
    writer.capacity = (size_t)size;
    writer.used = 0U;
    writer.ok = 1U;

    if (JSON_Write(
            &writer,
            "{\"p\":%u,\"gw\":%u,\"seq\":%lu,\"ts\":%lu,\"cnt\":1,\"items\":[",
            (unsigned int)JSON_PROTO_VER,
            (unsigned int)JSON_GW_ID,
            (unsigned long)seq,
            (unsigned long)TimeStamp) == 0U)
    {
        return 0;
    }
    if (JSON_WriteItem(&writer, item, 1U) == 0U)
    {
        return 0;
    }
    if (JSON_Write(&writer, "]}") == 0U)
    {
        return 0;
    }

    return (int)writer.used;
}

/* 使用QoS1发布一条消息，并等待PUBACK。 */
static uint8_t MQTT_PublishMessage(
    const char *topic,
    const char *payload,
    uint16_t payload_length)
{
    err_t err;

    if ((topic == NULL) || (payload == NULL) ||
        (payload_length == 0U) ||
        (MQTT_ClientEnsureConnected() == 0U))
    {
        return 0U;
    }

    while (osSemaphoreAcquire(s_mqtt_publish_sem, 0U) == osOK)
    {
    }
    s_mqtt_publish_result = ERR_INPROGRESS;

    LOCK_TCPIP_CORE();
    err = mqtt_publish(
        s_mqtt_client,
        topic,
        payload,
        payload_length,
        MQTT_PUBLISH_QOS,
        0U,
        MQTT_PublishCallback,
        NULL);
    UNLOCK_TCPIP_CORE();

    if (err != ERR_OK)
    {
        APP_DEBUG_ADD(net_send_failures, 1U);
        APP_DEBUG_SET(net_last_errno, err);
        if (err == ERR_CONN)
        {
            MQTT_ClientClose();
        }
        return 0U;
    }

    if (osSemaphoreAcquire(
            s_mqtt_publish_sem,
            pdMS_TO_TICKS(MQTT_PUBLISH_TIMEOUT_MS)) != osOK)
    {
        APP_DEBUG_ADD(net_send_failures, 1U);
        MQTT_ClientClose();
        return 0U;
    }

    if (s_mqtt_publish_result != ERR_OK)
    {
        APP_DEBUG_ADD(net_send_failures, 1U);
        APP_DEBUG_SET(net_last_errno, s_mqtt_publish_result);
        return 0U;
    }

    return 1U;
}

/*---------------------------------------------------------Task_Net_Run------------------------------------------------------------- */
void Task_Net_Run(void *argument)
{
    static DeviceData_Rx_t blk;
    static char topic[MQTT_TOPIC_SIZE];
    static char json_buf[JSON_BUF_SIZE];
    static uint8_t block_pending;
    static uint8_t publish_index;
    const DeviceData_Rx_Data_t *item;
    uint8_t item_count;
    int json_len;

    (void)argument;

    /* 等待DefaultTask完成MX_LWIP_Init和MQTT客户端创建。 */
    while (MQTT_ClientInit() == 0U)
    {
        osDelay(500U);
    }

    for (;;)
    {
        if (block_pending == 0U)
        {
            APP_DEBUG_SET(net_stage, 1U);
            if (DeviceData_QueueGet(
                &blk,
                osWaitForever
            ) == 0U)
            {
                continue;
            }

            block_pending = 1U;
            publish_index = 0U;
            APP_DEBUG_SET(net_stage, 2U);
            APP_DEBUG_SET(net_block_pending, 1U);
            APP_DEBUG_SET(net_json_len, 0U);
        }

        item_count = blk.data_count;
        if (item_count > (ITEM_PER_BLOCK - 1U))
        {
            item_count = ITEM_PER_BLOCK - 1U;
        }

        /* data[0..8]逐条发布，data[9]作为温度最后发布。 */
        if (publish_index < item_count)
        {
            item = &blk.data[publish_index];
        }
        else
        {
            item = &blk.data[ITEM_PER_BLOCK - 1U];
        }

        if (MQTT_BuildTopic(topic, sizeof(topic), item) == 0U)
        {
            osDelay(MQTT_RETRY_DELAY_MS);
            continue;
        }

        APP_DEBUG_SET(net_stage, 3U);
        json_len = JSON_FillSingleItem(
            json_buf,
            sizeof(json_buf),
            item,
            s_seq);
        if (json_len <= 0)
        {
            osDelay(MQTT_RETRY_DELAY_MS);
            continue;
        }
        APP_DEBUG_SET(net_json_len, (uint32_t)json_len);

        APP_DEBUG_SET(net_stage, 4U);
        if (MQTT_PublishMessage(
                topic,
                json_buf,
                (uint16_t)json_len) == 0U)
        {
            /* 保留当前发布位置，重连后继续发送，不重复已成功的数据。 */
            osDelay(MQTT_RETRY_DELAY_MS);
            continue;
        }

        s_seq++;
        APP_DEBUG_ADD(net_send_success, 1U);
        APP_DEBUG_SET(net_seq, s_seq);
        APP_DEBUG_SET(net_stage, 5U);

        publish_index++;
        if (publish_index >= (uint8_t)(item_count + 1U))
        {
            block_pending = 0U;
            APP_DEBUG_SET(net_block_pending, 0U);
            APP_DEBUG_SET(net_json_len, 0U);
        }
    }
}
