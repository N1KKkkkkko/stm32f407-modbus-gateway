# stm32f407-modbus-gateway

## 第二阶段 · W25Q64 从站实例表与设备功能表

上电时 `Task_FStorage` 先读取两张表并发布同一版本的 RAM 快照，然后扫描离线记录。
`Task_Pollin` 等待 `POLLIN_FLAG_CONFIG_UPDATE`，复制快照，按 `profile_id`
绑定快照内的功能模板，清空每个实例的运行状态（含 PT/CT），重建等待堆和就绪队列。
工作中收到更新时，已发出的 Modbus 请求仍由原实例接收并解析响应，随后再切换。
空表、全部暂停、重试延时和长周期等待均可由更新事件唤醒。

| W25Q64 地址 | 用途 |
|---|---|
| `0x002000–0x002FFF` | 实例与功能表 A |
| `0x007000–0x007FFF` | 实例与功能表 B |
| `0x010000–0x7FFFFF` | 原有离线数据区，格式保持 V1 |

配置扇区只允许单独擦除。V2 镜像为 980 字节，包含 32 个 8 字节实例和 8 个 88 字节功能模板，
使用版本、序号、CRC32 和最后写入的提交标志。启动时选取最新有效副本。
空片首次写入出厂配置，槽位 0 对应地址 1 的 DTSD1352，周期 500 ms。
有效空表在重启后保持空表。启动读取失败或等待超过 3 秒时，先用出厂表。
后续收到有效快照会重新初始化。运行中更新失败保留已发布的快照。
遇到未知格式时保留原数据，先检查 Flash 内容，勿整片擦除。

### 旧设备升级

首次检测到有效 V1 实例表时，保留槽位、地址、使能、周期和模板编号，补充默认 DTSD1352 模板，
向另一个扇区写入新版本。若写入失败，本次仍可按 V1 实例和默认模板轮询。
迁移成功后再修改配置，旧副本会参与 A/B 轮换。旧固件无法读取 V2，降级前请备份配置。
离线采集记录不参与迁移。

### 设备功能模板

模板编号为 1～8，数组下标为 `profile_id - 1`，与 0～31 的实例槽位分开编号。
每个模板内嵌 1～8 个有序功能项，同一模板允许多台从站引用。每个实例有独立的 PT/CT 缓存。
`name` 最多 15 个 UTF-8 字节，留一个字节存放结束符。名称用于标识，`device_type` 决定解析和上报类型。
当前固件仅支持 `DEV_TYPE_ACREL_METER`，可用解析器如下。

| pack_id | 解析器 | quantity | 默认协议地址 |
|---|---|---:|---|
| 1 | PT/CT | 2 | `0x008D` |
| 2 | 正向总有功电能 | 2 | `0x000A` |
| 3 | 三相电压和电流 | 6 | `0x0061` |

- 首项必须读取 PT/CT，后续功能使用当前实例的变比。每项允许功能码 03 或 04，地址按 Modbus 协议从 0 计。
- 寄存器数量要匹配解析器且不超过 `max_regs_per_func`（1～32），最后一个地址不得超过 `0xFFFF`。Flash 保存 `pack_id`，实际解析函数见 [slave_profile.c](App/Src/slave_profile.c)。
- 修改共享模板会影响所有引用它的实例。要让某一台表使用不同的采集组合，先创建新模板，成功后再修改该实例的 `profile_id`。
- 新建或修改模板时提交完整模板。提交成功只表示已受理，存储处理结束后再检查结果和 Pollin 实际应用版本。

### 功能表调用示例

复制模板 1 的前两项到模板 2，保留 PT/CT 与总电能。示例假定模板 1 仍为出厂配置，模板 2 尚未使用。

```c
SlaveConfigRequest_t req = {0};
SlaveConfigResult_t status = SlaveConfig_GetProfile(1U, &req.profile);
if (status == SLAVE_CFG_OK)
{
    req.op = SLAVE_CFG_PROFILE_SET;
    req.index = 2U;
    req.profile.func_count = 2U;
    req.profile.max_regs_per_func = 2U;
    status = SlaveConfig_Submit(&req, NULL);
}
```

`SlaveConfig_ReadAll()` 复制 960 字节的实例和模板快照，建议静态分配接收缓冲区。
`SlaveConfig_GetProfile()` 只复制一个模板。两者读取的是已发布的配置，无需直接访问 SPI。

### 实例表调用示例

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
- `MathTransFunc` 仅预留接口，尚未接入公式解析。MQTT 与 RS232 指令入口待接入。

### Keil Watch 操作

开启 `APP_DEBUG_ENABLE` 后，添加 `g_slave_config_debug` 和 `g_app_debug`。
调试入口会真实写入 W25Q64。建议先核对原配置，测试后恢复。

| request.op | 操作 | request.index |
|---:|---|---|
| 1 | 新增或修改实例，完整填写 `entry` | 实例槽位 0～31 |
| 2 | 删除实例 | 实例槽位 0～31 |
| 3 | 从 Flash 重读两张表，重建调度 | 忽略 |
| 4 | 只恢复实例表，需存在模板 1 | 忽略 |
| 5 | 新增或修改功能模板，完整填写 `profile` | 模板编号 1～8 |
| 6 | 删除未被引用的模板 | 模板编号 1～8 |
| 7 | 同时恢复实例和功能表出厂值 | 忽略 |

1. **只读查看**。将 `g_slave_config_debug.read_profile` 设为 1，等待自动清零。检查 `submit_result` 为 0，展开 `request.profile.func_table` 查看三个出厂功能。读取会同时填写 `request.index`，不写 Flash。
2. **创建模板**。确认模板 2 空闲后，先按上一步读取出厂模板 1，将 `request.index` 改为 2，`request.op` 设为 5，`request.profile.func_count` 改为 2，最后写 `submit=1`。已有模板 2 会被替换。
3. **绑定从站**。将 `request.op` 改为 1，`request.index` 设为目标实例槽位，完整填写实例参数并设 `request.entry.profile_id=2`。最后写 `submit=1`。检查该设备是否只轮询 PT/CT 和电能。重启后再次读取模板 2 验证持久化。
4. **检查处理结果**。先看 `g_slave_config_debug.submit_result`，再看 `g_app_debug.slave_config_result`。0 表示成功，2 表示参数非法，8 表示模板不存在，9 表示仍有实例引用模板（包括已暂停实例）。确认 `slave_config_saved` 与 `slave_config_applied` 一致，并观察 `slave_profiles`、`slave_enabled` 和 `slave_config_loads`。
5. **恢复测试前配置**。先把实例改回原模板或删除测试实例，再删除测试模板。重用从站地址前先处理该地址的待补传数据，改表不会重写旧记录。
