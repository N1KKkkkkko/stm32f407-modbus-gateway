/* 固件内置解析器与功能表约束。Flash 只能选择已注册的解析器。 */
#include <stddef.h>
#include <string.h>
#include "SlaveMachine_form.h"

typedef struct
{
    uint16_t id;
    uint16_t quantity;
    DeviceType_t device_type;
    RS485_Read_SlaveUnpackData_t parse;
} ParserInfo_t;

static const ParserInfo_t s_parsers[] =
{
    {PACK_DTSD1352_PTCT, ACREL_DTSD1352_PT_CT_COUNT,
     DEV_TYPE_ACREL_METER, Acrel_DTSD1352_Pack_PTCT},
    {PACK_DTSD1352_ENERGY, ACREL_DTSD1352_TOTAL_ENERGY_COUNT,
     DEV_TYPE_ACREL_METER, Acrel_DTSD1352_Pack_EnergyTotal},
    {PACK_DTSD1352_UI, ACREL_DTSD1352_ABC_VOLATGE_CURRENT_COUNT,
     DEV_TYPE_ACREL_METER, Acrel_DTSD1352_Pack_Current_Voltage_ABC}
};

static const ParserInfo_t *FindParser(uint16_t id)
{
    uint32_t i;
    for (i = 0U; i < sizeof(s_parsers) / sizeof(s_parsers[0]); ++i)
    {
        if (s_parsers[i].id == id)
        {
            return &s_parsers[i];
        }
    }
    return NULL;
}

RS485_Read_SlaveUnpackData_t SlaveProfile_Parser(uint16_t pack_id)
{
    const ParserInfo_t *parser = FindParser(pack_id);
    return parser != NULL ? parser->parse : NULL;
}

uint8_t SlaveProfile_Validate(const DeviceTypeProfile_t *profile)
{
    uint32_t i;
    if (profile == NULL || profile->valid != 1U ||
        profile->func_count == 0U || profile->func_count > SLAVE_FUNCTION_CAPACITY ||
        profile->max_regs_per_func == 0U || profile->max_regs_per_func > RS485_MAX_REGISTERS ||
        memchr(profile->name, 0, sizeof(profile->name)) == NULL)
    {
        return 0U;
    }
    for (i = 0U; i < profile->func_count; ++i)
    {
        const RS485_FuncTemplate_t *func = &profile->func_table[i];
        const ParserInfo_t *parser = FindParser(func->pack_id);
        if (parser == NULL || parser->device_type != profile->device_type ||
            (func->function != MODBUS_FUNCTION_READ_HOLDING &&
             func->function != MODBUS_FUNCTION_READ_INPUT) ||
            func->quantity != parser->quantity ||
            func->quantity > profile->max_regs_per_func ||
            (uint32_t)func->start_addr + func->quantity > 65536U)
        {
            return 0U;
        }
        /* 现有安科瑞解析函数依赖同一实例的变比，首项必须且仅首项可读取 PT/CT。 */
        if (profile->device_type == DEV_TYPE_ACREL_METER &&
            ((i == 0U) != (func->pack_id == PACK_DTSD1352_PTCT)))
        {
            return 0U;
        }
    }
    return 1U;
}
