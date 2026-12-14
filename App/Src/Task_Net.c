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
static uint8_t s_close_required = 0U;
static osSemaphoreId_t s_mqtt_publish_sem = NULL;
static volatile uint8_t s_mqtt_connected = 0U;
static volatile uint8_t s_mqtt_connecting = 0U;
static volatile err_t s_mqtt_publish_result = ERR_OK;

/* 短暂掉线先保留在 RAM，超过此时间转存。历史限速按单条 PUBACK 计。 */
#define NET_OFFLINE_TIMEOUT_MS   3000U
#define NET_REPLAY_INTERVAL_MS   1000U
#define NET_SERVICE_MS             50U

/*JSON格式模板
{
  "p": 1,                                   //JSON协议版本
  "gw": 1,                                  //网关ID
  "seq": 1024,                              //包序号，Task_Net 维护，每包 +1，用于丢包检测
  "ts": 1732435200,                         //上云时间,读TimeStamp这个全局变量,Core\Src\main.c 111 TimeStamp为首次初始化,后续由定时器控制自增
  "temp": 365,                              //网关温度状态，读全局temp_self，单位为0.1摄氏度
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

    return JSON_Write(writer, "{}}");
}

int json_fill_block(char *buf, int size,
                    const DataBlock_t *blk,
                    uint32_t seq)
{
    JSON_Writer_t writer;
    uint32_t index;
    uint32_t count;

    if ((buf == NULL) || (blk == NULL) || (size <= 0))
    {
        return 0;
    }

    count = blk->data_count;
    if (count > DATA_PER_BLOCK)
    {
        count = DATA_PER_BLOCK;
    }

    writer.buffer = buf;
    writer.capacity = (size_t)size;
    writer.used = 0U;
    writer.ok = 1U;

    if (JSON_Write(
            &writer,
            "{\"p\":%u,\"gw\":%u,\"seq\":%lu,\"ts\":%lu,\"temp\":%ld,\"cnt\":%lu,\"items\":[",
            (unsigned int)JSON_PROTO_VER,
            (unsigned int)JSON_GW_ID,
            (unsigned long)seq,
            (unsigned long)TimeStamp,
            JSON_Scale(temp_self, 10.0f),
            (unsigned long)count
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
    if (s_mqtt_connected)
    {
        APP_DEBUG_SET(net_connect_stage, 9U);
    }
    else
    {
        APP_DEBUG_ADD(net_connect_failures, 1U);
        if (s_mqtt_publish_result == ERR_INPROGRESS)
        {
            s_mqtt_publish_result = ERR_CONN;
            (void)osSemaphoreRelease(s_mqtt_publish_sem);
        }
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

/* 本工程 sys_arch.c 用 osMutexNew 创建 lwIP 核心锁。限时获取，
 * 避免以太网发送完成中断丢失时，Net 永远无法把采样交给 Flash。 */
static uint8_t MQTT_TryLock(void)
{
    return (lock_tcpip_core != NULL &&
            osMutexAcquire(lock_tcpip_core, pdMS_TO_TICKS(50U)) == osOK);
}

/* 连接异步进行，等待 CONNACK 期间仍可消费队列和写入离线数据。 */
static uint8_t MQTT_Service(void)
{
    static uint32_t started;
    static uint32_t last_attempt;
    static uint8_t attempted;
    uint32_t now = osKernelGetTickCount();
    uint8_t link = Net_is_Ready();
    ip_addr_t broker_addr;
    err_t err;

    if (!s_close_required && s_mqtt_connecting &&
        now - started >= pdMS_TO_TICKS(MQTT_CONNECT_TIMEOUT_MS))
    {
        APP_DEBUG_ADD(net_connect_failures, 1U);
        s_close_required = 1U;
    }
    if (s_close_required || (!link && (s_mqtt_connected || s_mqtt_connecting)))
    {
        s_close_required = 1U;
        if (MQTT_TryLock())
        {
            /* 清空 lwIP 的在途请求，下一次发布不能接收上次的迟到确认。 */
            mqtt_disconnect(s_mqtt_client);
            s_mqtt_connected = 0U;
            s_mqtt_connecting = 0U;
            s_close_required = 0U;
            UNLOCK_TCPIP_CORE();
        }
        return 0U;
    }
    if (!link || gnetif.name[0] == 0U)
    {
        return 0U;
    }
    if (s_mqtt_connected)
    {
        return 1U;
    }
    if (s_mqtt_connecting ||
        (attempted && now - last_attempt < pdMS_TO_TICKS(MQTT_RETRY_DELAY_MS)))
    {
        return 0U;
    }
    attempted = 1U;
    last_attempt = now;
    if (s_mqtt_publish_sem == NULL)
    {
        s_mqtt_publish_sem = osSemaphoreNew(1U, 0U, NULL);
    }
    if (s_mqtt_publish_sem == NULL || !MQTT_TryLock())
    {
        return 0U;
    }
    if (s_mqtt_client == NULL)
    {
        s_mqtt_client = mqtt_client_new();
        if (s_mqtt_client == NULL)
        {
            UNLOCK_TCPIP_CORE();
            return 0U;
        }
    }
    IP_ADDR4(&broker_addr, MQTT_BROKER_IP0, MQTT_BROKER_IP1,
             MQTT_BROKER_IP2, MQTT_BROKER_IP3);
    started = now;
    s_mqtt_connecting = 1U;
    APP_DEBUG_ADD(net_connect_attempts, 1U);
    APP_DEBUG_SET(net_connect_stage, 3U);
    err = mqtt_client_connect(s_mqtt_client, &broker_addr, MQTT_BROKER_PORT,
                              MQTT_ConnectionCallback, NULL, &s_mqtt_client_info);
    APP_DEBUG_SET(net_connect_result, err);
    if (err != ERR_OK)
    {
        s_mqtt_connecting = 0U;
        APP_DEBUG_ADD(net_connect_failures, 1U);
        APP_DEBUG_SET(net_last_errno, err);
    }
    UNLOCK_TCPIP_CORE();
    return 0U;
}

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
            "{\"p\":%u,\"gw\":%u,\"seq\":%lu,\"ts\":%lu,\"temp\":%ld,\"cnt\":1,\"items\":[",
            (unsigned int)JSON_PROTO_VER,
            (unsigned int)JSON_GW_ID,
            (unsigned long)seq,
            (unsigned long)TimeStamp,
            JSON_Scale(temp_self, 10.0f)) == 0U)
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

/* 每次只允许一个在途发布。实时和历史走同一主题及 JSON 格式。 */
static uint8_t Net_PublishSample(const DeviceData_Rx_Data_t *item)
{
    static char topic[MQTT_TOPIC_SIZE];
    static char json_buf[JSON_BUF_SIZE];
    int length;
    err_t err;

    APP_DEBUG_SET(net_stage, 3U);
    length = JSON_FillSingleItem(json_buf, sizeof(json_buf), item, s_seq);
    if (length <= 0 || !MQTT_BuildTopic(topic, sizeof(topic), item))
    {
        return 0U;
    }
    APP_DEBUG_SET(net_json_len, (uint32_t)length);
    APP_DEBUG_SET(net_stage, 4U);
    if (!MQTT_TryLock())
    {
        err = ERR_TIMEOUT;
    }
    else
    {
        while (osSemaphoreAcquire(s_mqtt_publish_sem, 0U) == osOK)
        {
        }
        s_mqtt_publish_result = ERR_INPROGRESS;
        err = mqtt_publish(s_mqtt_client, topic, json_buf, (uint16_t)length,
                           MQTT_PUBLISH_QOS, 0U, MQTT_PublishCallback, NULL);
        UNLOCK_TCPIP_CORE();
        if (err == ERR_OK)
        {
            err = (osSemaphoreAcquire(s_mqtt_publish_sem,
                     pdMS_TO_TICKS(MQTT_PUBLISH_TIMEOUT_MS)) == osOK)
                ? s_mqtt_publish_result : ERR_TIMEOUT;
        }
    }
    if (err != ERR_OK)
    {
        APP_DEBUG_ADD(net_send_failures, 1U);
        APP_DEBUG_SET(net_last_errno, err);
        s_close_required = 1U;
        return 0U;
    }
    s_seq++;
    APP_DEBUG_SET(net_seq, s_seq);
    APP_DEBUG_ADD(net_send_success, 1U);
    APP_DEBUG_SET(net_stage, 5U);
    return 1U;
}

/* 保存从当前发布位置开始的后缀。Flash 消费者负责归还成功转交的块。 */
static void Net_SaveOffline(DataBlock_t *block, uint8_t first)
{
    uint32_t remaining = block->data_count - first;
    if (!Flash_Enqueue(block, first))
    {
        APP_DEBUG_ADD(flash_dropped, remaining);
        DeviceData_QueueRelease(block);
    }
}

void Task_Net_Run(void *argument)
{
    DataBlock_t *block = NULL;
    DeviceData_Rx_t msg;
    const DeviceData_Rx_Data_t *history;
    uint32_t offline_start = osKernelGetTickCount();
    uint32_t last_replay = offline_start;
    uint8_t online = 0U;
    uint8_t index = 0U;
    uint8_t offline = 0U;
    (void)argument;

    for (;;)
    {
        uint32_t now;
        uint8_t connected = MQTT_Service();
        now = osKernelGetTickCount();
        if (connected && !online)
        {
            /* 重连先发实时数据，不把离线期间错过的定时额度累加起来。 */
            last_replay = now;
            offline = 0U;
        }
        if (!connected && online)
        {
            offline_start = now;
        }
        online = connected;
        APP_DEBUG_SET(net_online, online);

        if (block == NULL)
        {
            APP_DEBUG_SET(net_stage, 1U);
            if (DeviceData_QueueGet(&msg, pdMS_TO_TICKS(NET_SERVICE_MS)))
            {
                block = msg.data_ptr;
                index = 0U;
                APP_DEBUG_SET(net_stage, 2U);
                APP_DEBUG_SET(net_block_pending, 1U);
            }
        }

        if (!online)
        {
            if (now - offline_start >= pdMS_TO_TICKS(NET_OFFLINE_TIMEOUT_MS))
            {
                offline = 1U;
            }
            if (block != NULL && !offline)
            {
                osDelay(pdMS_TO_TICKS(NET_SERVICE_MS));
                continue;
            }
            if (block != NULL)
            {
                Net_SaveOffline(block, index);
                block = NULL;
            }
        }
        else if (block != NULL)
        {
            if (!Net_PublishSample(&block->data[index]))
            {
                /* PUBACK 超时或明确发送失败，直接转存，避免每个块再等一次。 */
                Net_SaveOffline(block, index);
                block = NULL;
                offline = 1U;
            }
            else if (++index >= block->data_count)
            {
                DeviceData_QueueRelease(block);
                block = NULL;
            }
        }
        if (block == NULL)
        {
            APP_DEBUG_SET(net_block_pending, 0U);
        }

        /* 先处理实时块，再给历史一条额度。即使实时队列持续非空，
         * 也能在两块之间推进历史。没有采样时由有限队列等待唤醒。 */
        if (online && !s_close_required && block == NULL &&
            osKernelGetTickCount() - last_replay >= pdMS_TO_TICKS(NET_REPLAY_INTERVAL_MS))
        {
            history = Flash_HistoryPeek();
            if (history != NULL)
            {
                if (Net_PublishSample(history))
                {
                    Flash_HistoryConfirm();
                }
                last_replay = osKernelGetTickCount();
            }
        }
        osDelay(1U);
    }
}
