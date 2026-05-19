#pragma once

/*
 * Modbus device configuration shared by the master logic and descriptor table.
 */

#include "mbcontroller.h"
#include "modbus_params.h"

#define HOLD_OFFSET(field)  ((uint16_t)(offsetof(holding_reg_params_t, field) + 1))
#define INPUT_OFFSET(field) ((uint16_t)(offsetof(input_reg_params_t, field) + 1))
#define COIL_OFFSET(field)  ((uint16_t)(offsetof(coil_reg_params_t, field) + 1))
#define DISCR_OFFSET(field) ((uint16_t)(offsetof(discrete_reg_params_t, field) + 1))

#define HSTORE(index)       HOLD_OFFSET(test_regs[index])
#define ISTORE(index)       INPUT_OFFSET(data[index])
#define STR(s)              ((const char*)(s))
#define OPTS(mn, mx, st)    { .opt1 = (mn), .opt2 = (mx), .opt3 = (st) }

enum {
    MB_DEVICE_ADDR1 = 1,
    MB_DEVICE_ADDR2 = 2,
    MB_DEVICE_ADDR3 = 3,
    MB_DEVICE_ADDR4 = 4,
    MB_DEVICE_ADDR5 = 5,
};

typedef enum {
    CID_S1_TEMP = 0,
    CID_S1_HUMID,
    CID_S1_ALARM_TEMP_HI,
    CID_S1_ALARM_TEMP_LO,
    CID_S1_SLAVE_ADDR_CFG,

    CID_S2_VOLT_A,
    CID_S2_VOLT_B,
    CID_S2_VOLT_C,
    CID_S2_CURR_A,
    CID_S2_CURR_B,
    CID_S2_CURR_C,
    CID_S2_ACTIVE_PWR_TOTAL,
    CID_S2_REACT_PWR_TOTAL,
    CID_S2_APPAR_PWR_TOTAL,
    CID_S2_PF_TOTAL,
    CID_S2_FREQ,
    CID_S2_ENERGY_KWH,
    CID_S2_CT_RATIO,
    CID_S2_RESET_ENERGY,

    CID_S3_VFD_OUTPUT_FREQ,
    CID_S3_VFD_OUTPUT_CURR,
    CID_S3_VFD_DC_BUS_VOLT,
    CID_S3_VFD_OUTPUT_TORQUE,
    CID_S3_VFD_FREQ_SETPOINT,
    CID_S3_VFD_ACCEL_TIME,
    CID_S3_VFD_DECEL_TIME,
    CID_S3_VFD_MAX_FREQ,
    CID_S3_VFD_RUN_STOP,
    CID_S3_VFD_FWD_REV,
    CID_S3_VFD_FAULT_RESET,
    CID_S3_VFD_IS_RUNNING,
    CID_S3_VFD_AT_SPEED,
    CID_S3_VFD_FAULT_ACTIVE,

    CID_S4_ADAM_DO_CH0,
    CID_S4_ADAM_DO_CH1,
    CID_S4_ADAM_DO_CH2,
    CID_S4_ADAM_DI_CH0,
    CID_S4_ADAM_DI_CH1,
    CID_S4_ADAM_DI_CH2,
    CID_S4_ADAM_WATCHDOG_EN,
    CID_S4_ADAM_WATCHDOG_TIMEOUT,

    CID_S5_MOXA_AI_CH0,
    CID_S5_MOXA_AI_CH1,
    CID_S5_MOXA_AI_CH2,
    CID_S5_MOXA_AI_CH3,
    CID_S5_MOXA_DO_CH0,
    CID_S5_MOXA_DO_CH1,
    CID_S5_MOXA_DI_CH0,
    CID_S5_MOXA_DI_CH1,
    CID_S5_MOXA_DI_CH2,

    CID_COUNT
} mb_cid_t;

extern const mb_parameter_descriptor_t device_parameters[];
extern const uint16_t num_device_parameters;
