# stm32f407-modbus-gateway

## 第一阶段 · W25Q64 从站实例表

上电时 `Task_FStorage` 先读实例表并发布 RAM 快照，然后扫描离线记录。
`Task_Pollin` 等待 `POLLIN_FLAG_CONFIG_UPDATE`，复制快照，按 `profile_id`
绑定固件内置的功能表，清空每个实例的运行状态（含 PT/CT），重建等待堆和就绪队列。
工作中收到更新时，已发出的 Modbus 请求仍由原实例接收并解析响应，随后再切换。
空表、全部暂停、重试延时和长周期等待均可由更新事件唤醒。

| W25Q64 地址 | 用途 |
|---|---|
| `0x002000–0x002FFF` | 实例表 A |
| `0x007000–0x007FFF` | 实例表 B |
| `0x010000–0x7FFFFF` | 原有离线数据区，格式保持 V1 |

配置扇区只允许单独擦除。V1 镜像为 276 字节，含 32 个 8 字节固定槽位，
使用版本、序号、CRC32 和最后写入的提交标志。启动时选取最新有效副本。
空片首次写入出厂配置，槽位 0 对应地址 1 的 DTSD1352，周期 500 ms。
有效空表在重启后保持空表。启动读取失败或等待超过 3 秒时，先用出厂表。
后续收到有效快照会重新初始化。运行中更新失败保留已发布的快照。
遇到未知格式时保留原数据，先检查 Flash 内容，勿整片擦除。

### 任务调用示例

通过 [slave_config.h](App/Inc/slave_config.h) 提交异步请求。以下示例在槽位 1 新增或替换地址 2 的电表。

```c
SlaveConfigRequest_t req = {
    .op = SLAVE_CFG_SET,
    .index = 1U,
    .entry = {
        .valid = 1U,
        .enabled = 1U,
        .slave_address = 2U,
        .profile_id = SLAVE_PROFILE_DTSD1352,
        .poll_interval_ms = 1000U
    }
};
SlaveConfigResult_t accepted = SlaveConfig_Submit(&req, NULL);
```

- `SLAVE_CFG_OK` 表示已受理。请求按值复制，邮箱忙时返回 `SLAVE_CFG_BUSY`。第二个参数可传入完成回调，在 FStorage 任务中返回处理结果和快照版本。回调只做非阻塞操作。
- `SlaveConfig_Snapshot(&table, &sequence)` 读取已发布的整表。设备槽位 0～31，地址 1～247，暂停的设备也保留地址。周期 1～86400000 ms，实际轮询速度受总线和从站响应时间限制。
- 只有 `valid=1` 的槽位可启用。`SET` 需要给出完整条目，`enabled=0` 暂停轮询。`DELETE` 释放槽位，其他设备不移动。重复提交相同数据不会擦写 Flash。
- 功能表和解析函数保留在固件中。`SlaveConfig_ResolveProfile()` 目前只接受模板编号 1。`MathTransFunc` 仅预留接口，尚未接入公式解析。MQTT 与 RS232 指令入口待接入。

### Keil Watch 操作

开启 `APP_DEBUG_ENABLE` 后，添加 `g_slave_config_debug` 和 `g_app_debug`。
调试入口会真实写入 W25Q64。建议先核对原配置，测试后恢复。

1. 先用无写入的重载测试。将 `g_slave_config_debug.request.op` 设为 3，最后将 `submit` 设为 1，运行至 `submit` 自动清零。已有有效表时只重读，`slave_config_loads` 应增加。
2. 新增或修改时将 `request.op` 设为 1，按上方示例填写 `request.index` 和 `request.entry`，最后设 `submit=1`。删除用 2 和目标槽位，恢复整张出厂表用 4。
3. 查看 `g_slave_config_debug.submit_result`（提交结果）和 `g_app_debug.slave_config_result`（存储处理结果）。两者为 0 表示成功。确认 `slave_config_saved` 与 `slave_config_applied` 一致，再看 `slave_enabled` 及 `slave_config_loads`。重启后确认槽位和周期仍保留。
4. 重用从站地址前处理该地址的历史记录。现有上报仍使用从站地址作为设备 ID，改表不会重写旧记录。
