/* 数学公式模块扩展接口。第一阶段保留固件内置功能表，不执行表达式。 */
#ifndef MATH_TRANS_FUNC_H
#define MATH_TRANS_FUNC_H

#include <stdint.h>

/* 后续模板加载时生成只读表达式，同模板实例共用，私有变量由调用者传入。 */
typedef struct MathTransExpr MathTransExpr_t;
typedef uint8_t (*MathTransEval_t)(const MathTransExpr_t *expr,
                                   const uint16_t *registers, uint16_t register_count,
                                   const float *variables, uint16_t variable_count,
                                   float *result);

#endif
