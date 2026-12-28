/*
 * at.c
 *
 *  Created on: 21 sep. 2025
 *      Author: Ludo
 */

#include "cli.h"

// Peripherals.
#include "i2c_address.h"
#include "iwdg.h"
#include "lptim.h"
#include "nvic_priority.h"
#include "nvm.h"
#include "nvm_address.h"
#include "pwr.h"
#include "rcc.h"
#include "rtc.h"
// Utils.
#include "at_slave.h"
#include "error.h"
#include "maths.h"
#include "parser.h"
#include "strings.h"
#include "terminal_instance.h"
#include "types.h"
// Components.
#include "ens21x.h"
#include "ens16x.h"
#include "ens16x_driver_flags.h"
#include "fxls89xxxx.h"
#include "fxls89xxxx_configuration.h"
#include "sensors_hw.h"
#include "sht3x.h"
#include "sx126x.h"
// Middleware.
#include "analog.h"
#include "power.h"
// Sigfox.
#include "manuf/rf_api.h"
#include "rfe.h"
#include "sigfox_ep_addon_rfp_api.h"
#include "sigfox_ep_api.h"
#include "sigfox_error.h"
#include "sigfox_rc.h"
#include "sigfox_types.h"
// Applicative.
#include "error_base.h"
#include "hmd_flags.h"
#include "version.h"

#ifdef HMD_MODE_CLI

/*** CLI local macros ***/

// Parsing.
#define CLI_CHAR_SEPARATOR              STRING_CHAR_COMMA
#define CLI_RSSI_REPORT_PERIOD_MS       500
#define CLI_TEMPERATURE_STRING_SIZE     5

/*** CLI local structures ***/

/*******************************************************************/
typedef struct {
    volatile uint8_t at_slave_process_flag;
    PARSER_context_t* at_parser_ptr;
#ifdef HMD_AIR_QUALITY_ENABLE
    uint8_t aqs_running_flag;
    uint32_t aqs_start_time;
    uint32_t aqs_operating_time;
#endif
} CLI_context_t;

/*** CLI local functions declaration ***/

/*******************************************************************/
static AT_SLAVE_status_t _CLI_z_callback(void);
static AT_SLAVE_status_t _CLI_rcc_callback(void);
static AT_SLAVE_status_t _CLI_get_ep_id_callback(void);
static AT_SLAVE_status_t _CLI_set_ep_id_callback(void);
static AT_SLAVE_status_t _CLI_get_ep_key_callback(void);
static AT_SLAVE_status_t _CLI_set_ep_key_callback(void);
static AT_SLAVE_status_t _CLI_adc_callback(void);
#if ((defined HMD_TEMPERATURE_HUMIDITY_SHT3X_ENABLE) || (defined HMD_TEMPERATURE_HUMIDITY_ENS21X_ENABLE))
static AT_SLAVE_status_t _CLI_ths_callback(void);
#endif
#ifdef HMD_AIR_QUALITY_ENABLE
static AT_SLAVE_status_t _CLI_aqs_read_callback(void);
static AT_SLAVE_status_t _CLI_aqs_control_callback(void);
static AT_SLAVE_status_t _CLI_aqs_status_callback(void);
#endif
#ifdef HMD_ACCELEROMETER_ENABLE
static AT_SLAVE_status_t _CLI_acc_read_callback(void);
static AT_SLAVE_status_t _CLI_acc_control_callback(void);
#endif
#ifdef SIGFOX_EP_CONTROL_KEEP_ALIVE_MESSAGE
static AT_SLAVE_status_t _CLI_so_callback(void);
#endif
static AT_SLAVE_status_t _CLI_sb_callback(void);
static AT_SLAVE_status_t _CLI_sf_callback(void);
static AT_SLAVE_status_t _CLI_tm_callback(void);
static AT_SLAVE_status_t _CLI_cw_callback(void);
#ifdef SIGFOX_EP_BIDIRECTIONAL
static AT_SLAVE_status_t _CLI_rssi_callback(void);
#endif

/*** CLI local global variables ***/

static const AT_SLAVE_command_t CLI_COMMANDS_LIST[] = {
    {
        .syntax = "Z",
        .parameters = NULL,
        .description = "Reset MCU",
        .callback = &_CLI_z_callback
    },
    {
        .syntax = "$RCC?",
        .parameters = NULL,
        .description = "Get clocks frequency",
        .callback = &_CLI_rcc_callback
    },
    {
        .syntax = "$ID?",
        .parameters = NULL,
        .description = "Get Sigfox EP ID",
        .callback = &_CLI_get_ep_id_callback
    },
    {
        .syntax = "$ID=",
        .parameters = "<id[hex]>",
        .description = "Set Sigfox EP ID",
        .callback = &_CLI_set_ep_id_callback
    },
    {
        .syntax = "$KEY?",
        .parameters = NULL,
        .description = "Get Sigfox EP key",
        .callback = &_CLI_get_ep_key_callback
    },
    {
        .syntax = "$KEY=",
        .parameters = "<key[hex]>",
        .description = "Set Sigfox EP key",
        .callback = &_CLI_set_ep_key_callback
    },
    {
        .syntax = "$ADC?",
        .parameters = NULL,
        .description = "Read analog measurements",
        .callback = &_CLI_adc_callback
    },
#if ((defined HMD_TEMPERATURE_HUMIDITY_SHT3X_ENABLE) || (defined HMD_TEMPERATURE_HUMIDITY_ENS21X_ENABLE))
    {
        .syntax = "$THS?",
        .parameters = NULL,
        .description = "Read temperature and humidity",
        .callback = &_CLI_ths_callback
    },
#endif
#ifdef HMD_AIR_QUALITY_ENABLE
    {
        .syntax = "$AQS=",
        .parameters = "<state[bit]",
        .description = "Start or stop air quality acquisition",
        .callback = &_CLI_aqs_control_callback
    },
    {
        .syntax = "$AQST?",
        .parameters = NULL,
        .description = "Read air quality status",
        .callback = &_CLI_aqs_status_callback
    },
    {
        .syntax = "$AQS?",
        .parameters = NULL,
        .description = "Read air quality measurements",
        .callback = &_CLI_aqs_read_callback
    },
#endif
#ifdef HMD_ACCELEROMETER_ENABLE
    {
        .syntax = "$ACC?",
        .parameters = NULL,
        .description = "Read accelerometer chip ID",
        .callback = &_CLI_acc_read_callback
    },
    {
        .syntax = "$ACC=",
        .parameters = "<state[bit]",
        .description = "Start or stop accelerometer",
        .callback = &_CLI_acc_control_callback
    },
#endif
#ifdef SIGFOX_EP_CONTROL_KEEP_ALIVE_MESSAGE
    {
        .syntax = "$SO",
        .parameters = NULL,
        .description = "Sigfox send control keep-alive",
        .callback = &_CLI_so_callback
    },
#endif
    {
        .syntax = "$SB=",
        .parameters = "<data[bit]>,(<bidir_flag[bit]>)",
        .description = "Sigfox send bit",
        .callback = &_CLI_sb_callback
    },
    {
        .syntax = "$SF=",
        .parameters = "<data[hex]>,(<bidir_flag[bit]>)",
        .description = "Sigfox send frame",
        .callback = &_CLI_sf_callback
    },
    {
        .syntax = "$TM=",
        .parameters = "<bit_rate_index[dec]>,<test_mode_reference[dec]>",
        .description = "Sigfox RFP test mode",
        .callback = _CLI_tm_callback
    },
    {
        .syntax = "$CW=",
        .parameters = "<frequency[hz]>,<enable[bit]>,(<output_power[dbm]>)",
        .description = "Continuous wave",
        .callback = &_CLI_cw_callback
    },
#ifdef SIGFOX_EP_BIDIRECTIONAL
    {
        .syntax = "$RSSI=",
        .parameters = "<frequency[hz]>,<duration[s]>",
        .description = "Continuous RSSI measurement",
        .callback = &_CLI_rssi_callback
    }
#endif
};

static CLI_context_t cli_ctx = {
    .at_slave_process_flag = 0,
    .at_parser_ptr = NULL,
#if ((defined CLI_COMMAND_SENSORS) && (defined HMD_AIR_QUALITY_ENABLE))
    .aqs_running_flag = 0,
    .aqs_start_time = 0,
    .aqs_operating_time = 0,
#endif
#if ((defined CLI_COMMAND_SENSORS) && (defined HMD_ACCELEROMETER_ENABLE))
    .acc_irq_flag = 0,
#endif
};

/*** CLI local functions ***/

/*******************************************************************/
#define _CLI_check_driver_status(driver_status, driver_success, driver_error_base) { \
    /* Check value */ \
    if (driver_status != driver_success) { \
        /* Stack error */ \
        ERROR_stack_add((ERROR_code_t) (driver_error_base + driver_status)); \
        /* Exit with execution error */ \
        status = AT_SLAVE_ERROR_COMMAND_EXECUTION; \
        goto errors; \
    } \
}

/*******************************************************************/
static void _CLI_at_slave_process_callback(void) {
    // Set local flag.
    cli_ctx.at_slave_process_flag = 1;
}

/*******************************************************************/
static AT_SLAVE_status_t _CLI_z_callback(void) {
    // Local variables.
    AT_SLAVE_status_t status = AT_SLAVE_SUCCESS;
    // Execute command.
    PWR_software_reset();
    return status;
}

/*******************************************************************/
static AT_SLAVE_status_t _CLI_rcc_callback(void) {
    // Local variables.
    AT_SLAVE_status_t status = AT_SLAVE_SUCCESS;
    RCC_status_t rcc_status = RCC_SUCCESS;
    char_t* rcc_clock_name[RCC_CLOCK_LAST - 1] = { "SYS", "HSI", "MSI", "HSE", "PLL", "LSI", "LSE" };
    uint8_t rcc_clock_index = 0;
    uint8_t clock_status = 0;
    uint32_t clock_frequency = 0;
    uint8_t idx = 0;
    // Calibrate clocks.
    rcc_status = RCC_calibrate_internal_clocks(NVIC_PRIORITY_CLOCK_CALIBRATION);
    _CLI_check_driver_status(rcc_status, RCC_SUCCESS, ERROR_BASE_RCC);
    // Clocks loop.
    for (idx = 0; idx < (RCC_CLOCK_LAST - 1); idx++) {
        // Convert to RCC clock index.
        rcc_clock_index = (RCC_CLOCK_NONE + 1 + idx);
        // Read status.
        rcc_status = RCC_get_status(rcc_clock_index, &clock_status);
        _CLI_check_driver_status(rcc_status, RCC_SUCCESS, ERROR_BASE_RCC);
        // Read frequency.
        rcc_status = RCC_get_frequency_hz(rcc_clock_index, &clock_frequency);
        _CLI_check_driver_status(rcc_status, RCC_SUCCESS, ERROR_BASE_RCC);
        // Print data.
        AT_SLAVE_REPLY_ADD_STRING(rcc_clock_name[idx]);
        AT_SLAVE_REPLY_ADD_STRING((clock_status == 0) ? ":OFF:" : ":ON:");
        AT_SLAVE_REPLY_ADD_INTEGER((int32_t) clock_frequency, STRING_FORMAT_DECIMAL, 0);
        AT_SLAVE_REPLY_ADD_STRING("Hz");
        AT_SLAVE_REPLY_SEND();
    }
errors:
    return status;
}

/*******************************************************************/
static AT_SLAVE_status_t _CLI_get_ep_id_callback(void) {
    // Local variables.
    AT_SLAVE_status_t status = AT_SLAVE_SUCCESS;
    NVM_status_t nvm_status = NVM_SUCCESS;
    uint8_t sigfox_ep_id[SIGFOX_EP_ID_SIZE_BYTES];
    // Retrieve device ID in NVM.
    nvm_status = NVM_read(NVM_ADDRESS_SIGFOX_EP_ID, sigfox_ep_id, SIGFOX_EP_ID_SIZE_BYTES, NVM_DATA_TYPE_BYTE);
    _CLI_check_driver_status(nvm_status, NVM_SUCCESS, ERROR_BASE_NVM);
    // Print device ID.
    AT_SLAVE_REPLY_BYTE_ARRAY(sigfox_ep_id, SIGFOX_EP_ID_SIZE_BYTES, 0);
    AT_SLAVE_REPLY_SEND();
errors:
    return status;
}

/*******************************************************************/
static AT_SLAVE_status_t _CLI_set_ep_id_callback(void) {
    // Local variables.
    AT_SLAVE_status_t status = AT_SLAVE_SUCCESS;
    PARSER_status_t parser_status = PARSER_SUCCESS;
    NVM_status_t nvm_status = NVM_SUCCESS;
    uint8_t sigfox_ep_id[SIGFOX_EP_ID_SIZE_BYTES];
    uint32_t unused = 0;
    // Read ID parameter.
    parser_status = PARSER_get_byte_array(cli_ctx.at_parser_ptr, STRING_CHAR_NULL, SIGFOX_EP_ID_SIZE_BYTES, 1, sigfox_ep_id, &unused);
    PARSER_exit_error(AT_SLAVE_ERROR_BASE_PARSER);
    // Write device ID in NVM.
    nvm_status = NVM_write(NVM_ADDRESS_SIGFOX_EP_ID, sigfox_ep_id, SIGFOX_EP_ID_SIZE_BYTES, NVM_DATA_TYPE_BYTE);
    _CLI_check_driver_status(nvm_status, NVM_SUCCESS, ERROR_BASE_NVM);
errors:
    return status;
}

/*******************************************************************/
static AT_SLAVE_status_t _CLI_get_ep_key_callback(void) {
    // Local variables.
    AT_SLAVE_status_t status = AT_SLAVE_SUCCESS;
    NVM_status_t nvm_status = NVM_SUCCESS;
    uint8_t sigfox_ep_key[SIGFOX_EP_KEY_SIZE_BYTES];
    // Retrieve device key in NVM.
    nvm_status = NVM_read(NVM_ADDRESS_SIGFOX_EP_KEY, sigfox_ep_key, SIGFOX_EP_KEY_SIZE_BYTES, NVM_DATA_TYPE_BYTE);
    _CLI_check_driver_status(nvm_status, NVM_SUCCESS, ERROR_BASE_NVM);
    // Print device key.
    AT_SLAVE_REPLY_BYTE_ARRAY(sigfox_ep_key, SIGFOX_EP_KEY_SIZE_BYTES, 0);
    AT_SLAVE_REPLY_SEND();
errors:
    return status;
}

/*******************************************************************/
static AT_SLAVE_status_t _CLI_set_ep_key_callback(void) {
    // Local variables.
    AT_SLAVE_status_t status = AT_SLAVE_SUCCESS;
    PARSER_status_t parser_status = PARSER_SUCCESS;
    NVM_status_t nvm_status = NVM_SUCCESS;
    uint8_t sigfox_ep_key[SIGFOX_EP_KEY_SIZE_BYTES];
    uint32_t unused = 0;
    // Read key parameter.
    parser_status = PARSER_get_byte_array(cli_ctx.at_parser_ptr, STRING_CHAR_NULL, SIGFOX_EP_KEY_SIZE_BYTES, 1, sigfox_ep_key, &unused);
    PARSER_exit_error(AT_SLAVE_ERROR_BASE_PARSER);
    // Write device key in NVM.
    nvm_status = NVM_write(NVM_ADDRESS_SIGFOX_EP_KEY, sigfox_ep_key, SIGFOX_EP_KEY_SIZE_BYTES, NVM_DATA_TYPE_BYTE);
    _CLI_check_driver_status(nvm_status, NVM_SUCCESS, ERROR_BASE_NVM);
errors:
    return status;
}

/*******************************************************************/
static AT_SLAVE_status_t _CLI_adc_callback(void) {
    // Local variables.
    AT_SLAVE_status_t status = AT_SLAVE_SUCCESS;
    ANALOG_status_t analog_status = ANALOG_SUCCESS;
    int32_t generic_s32 = 0;
    // Turn analog front-end on.
    POWER_enable(POWER_REQUESTER_ID_CLI, POWER_DOMAIN_ANALOG, LPTIM_DELAY_MODE_ACTIVE);
    // MCU voltage.
    analog_status = ANALOG_convert_channel(ANALOG_CHANNEL_MCU_VOLTAGE_MV, &generic_s32);
    _CLI_check_driver_status(analog_status, ANALOG_SUCCESS, ERROR_BASE_ANALOG);
    AT_SLAVE_REPLY_ADD_STRING("mcu_voltage=");
    AT_SLAVE_REPLY_ADD_INTEGER(generic_s32, STRING_FORMAT_DECIMAL, 0);
    AT_SLAVE_REPLY_ADD_STRING("mV");
    AT_SLAVE_REPLY_SEND();
    // MCU temperature.
    analog_status = ANALOG_convert_channel(ANALOG_CHANNEL_MCU_TEMPERATURE_DEGREES, &generic_s32);
    _CLI_check_driver_status(analog_status, ANALOG_SUCCESS, ERROR_BASE_ANALOG);
    AT_SLAVE_REPLY_ADD_STRING("mcu_temperature=");
    AT_SLAVE_REPLY_ADD_INTEGER(generic_s32, STRING_FORMAT_DECIMAL, 0);
    AT_SLAVE_REPLY_ADD_STRING("dC");
    AT_SLAVE_REPLY_SEND();
    // Source voltage.
    AT_SLAVE_REPLY_ADD_STRING("storage_voltage=");
    analog_status = ANALOG_convert_channel(ANALOG_CHANNEL_STORAGE_VOLTAGE_MV, &generic_s32);
    _CLI_check_driver_status(analog_status, ANALOG_SUCCESS, ERROR_BASE_ANALOG);
    AT_SLAVE_REPLY_ADD_INTEGER(generic_s32, STRING_FORMAT_DECIMAL, 0);
    AT_SLAVE_REPLY_ADD_STRING("mV");
    AT_SLAVE_REPLY_SEND();
errors:
    POWER_disable(POWER_REQUESTER_ID_CLI, POWER_DOMAIN_ANALOG);
    return status;
}

#if ((defined HMD_TEMPERATURE_HUMIDITY_SHT3X_ENABLE) || (defined HMD_TEMPERATURE_HUMIDITY_ENS21X_ENABLE))
/*******************************************************************/
static AT_SLAVE_status_t _CLI_ths_callback(void) {
    // Local variables.
    AT_SLAVE_status_t status = AT_SLAVE_SUCCESS;
#ifdef HMD_TEMPERATURE_HUMIDITY_ENS21X_ENABLE
    ENS21X_status_t ens21x_status = ENS21X_SUCCESS;
#endif
#ifdef HMD_TEMPERATURE_HUMIDITY_SHT3X_ENABLE
    SHT3X_status_t sht3x_status = SHT3X_SUCCESS;
#endif
    int32_t temperature_tenth_degrees = 0;
    char_t temperature_str[CLI_TEMPERATURE_STRING_SIZE] = { STRING_CHAR_NULL };
    int32_t humidity_percent = 0;
    // Turn digital sensors on.
    POWER_enable(POWER_REQUESTER_ID_CLI, POWER_DOMAIN_SENSORS, LPTIM_DELAY_MODE_SLEEP);
#ifdef HMD_TEMPERATURE_HUMIDITY_ENS21X_ENABLE
    // Perform measurements.
    ens21x_status = ENS21X_get_temperature_humidity(I2C_ADDRESS_ENS210, &temperature_tenth_degrees, &humidity_percent);
    _CLI_check_driver_status(ens21x_status, ENS21X_SUCCESS, ERROR_BASE_ENS210);
    // Read and print data.
    // Temperature.
    STRING_integer_to_floating_decimal_string(temperature_tenth_degrees, 1, (CLI_TEMPERATURE_STRING_SIZE - 1), (char_t*) temperature_str);
    AT_SLAVE_REPLY_ADD_STRING("ENS210: T=");
    AT_SLAVE_REPLY_ADD_STRING(temperature_str);
    AT_SLAVE_REPLY_ADD_STRING("dC H=");
    // Humidity.
    AT_SLAVE_REPLY_ADD_INTEGER(humidity_percent, STRING_FORMAT_DECIMAL, 0);
    AT_SLAVE_REPLY_ADD_STRING("%");
    AT_SLAVE_REPLY_SEND();
#endif
#ifdef HMD_TEMPERATURE_HUMIDITY_SHT3X_ENABLE
    // Perform measurements.
    sht3x_status = SHT3X_get_temperature_humidity(I2C_ADDRESS_SHT30, &temperature_tenth_degrees, &humidity_percent);
    _CLI_check_driver_status(sht3x_status, SHT3X_SUCCESS, ERROR_BASE_SHT30);
    // Temperature.
    STRING_integer_to_floating_decimal_string(temperature_tenth_degrees, 1, (CLI_TEMPERATURE_STRING_SIZE - 1), (char_t*) temperature_str);
    AT_SLAVE_REPLY_ADD_STRING("SHT30: T=");
    AT_SLAVE_REPLY_ADD_STRING(temperature_str);
    AT_SLAVE_REPLY_ADD_STRING("dC H=");
    // Humidity.
    AT_SLAVE_REPLY_ADD_INTEGER(humidity_percent, STRING_FORMAT_DECIMAL, 0);
    AT_SLAVE_REPLY_ADD_STRING("%");
    AT_SLAVE_REPLY_SEND();
#endif
errors:
    POWER_disable(POWER_REQUESTER_ID_CLI, POWER_DOMAIN_SENSORS);
    return status;
}
#endif

#ifdef HMD_AIR_QUALITY_ENABLE
/*******************************************************************/
static AT_SLAVE_status_t _CLI_aqs_control_callback(void) {
    // Local variables.
    AT_SLAVE_status_t status = AT_SLAVE_SUCCESS;
    PARSER_status_t parser_status = PARSER_SUCCESS;
    ENS16X_status_t ens16x_status = ENS16X_SUCCESS;
#ifdef HMD_TEMPERATURE_HUMIDITY_ENS21X_ENABLE
    ENS21X_status_t ens21x_status = ENS21X_SUCCESS;
#else
#ifdef HMD_TEMPERATURE_HUMIDITY_SHT3X_ENABLE
    SHT3X_status_t sht3x_status = SHT3X_SUCCESS;
#endif
#endif
    int32_t temperature_tenth_degrees = 250;
    int32_t humidity_percent = 50;
    int32_t state = 0;
    // Try parsing downlink request parameter.
    parser_status = PARSER_get_parameter(cli_ctx.at_parser_ptr, STRING_FORMAT_BOOLEAN, STRING_CHAR_NULL, &state);
    PARSER_exit_error(AT_SLAVE_ERROR_BASE_PARSER);
    // Check state.
    if (state == 0) {
        // Stop acquisition.
        ens16x_status = ENS16X_set_operating_mode(I2C_ADDRESS_ENS16X, ENS16X_OPERATING_MODE_IDLE);
        _CLI_check_driver_status(ens16x_status, ENS16X_SUCCESS, ERROR_BASE_ENS16X);
        // Turn digital sensors off.
        POWER_disable(POWER_REQUESTER_ID_CLI_AQS, POWER_DOMAIN_SENSORS);
        // Reset operating time.
        cli_ctx.aqs_operating_time = 0;
    }
    else {
        // Turn digital sensors on.
        POWER_enable(POWER_REQUESTER_ID_CLI_AQS, POWER_DOMAIN_SENSORS, LPTIM_DELAY_MODE_SLEEP);
        // Read ambient temperature and humidity.
#ifdef HMD_TEMPERATURE_HUMIDITY_ENS21X_ENABLE
        ens21x_status = ENS21X_get_temperature_humidity(I2C_ADDRESS_ENS210, &temperature_tenth_degrees, &humidity_percent);
        _CLI_check_driver_status(ens21x_status, ENS21X_SUCCESS, ERROR_BASE_ENS210);
#else
#ifdef HMD_TEMPERATURE_HUMIDITY_SHT3X_ENABLE
        sht3x_status = SHT3X_get_temperature_humidity(I2C_ADDRESS_SHT30, &temperature_tenth_degrees, &humidity_percent);
        _CLI_check_driver_status(sht3x_status, SHT3X_SUCCESS, ERROR_BASE_SHT30);
#endif
#endif
        // Set RHT compensation.
        ens16x_status = ENS16X_set_temperature_humidity(I2C_ADDRESS_ENS16X, temperature_tenth_degrees, humidity_percent);
        _CLI_check_driver_status(ens16x_status, ENS16X_SUCCESS, ERROR_BASE_ENS16X);
        // Start acquisition.
        ens16x_status = ENS16X_set_operating_mode(I2C_ADDRESS_ENS16X, ENS16X_OPERATING_MODE_IDLE);
        _CLI_check_driver_status(ens16x_status, ENS16X_SUCCESS, ERROR_BASE_ENS16X);
        ens16x_status = ENS16X_set_operating_mode(I2C_ADDRESS_ENS16X, ENS16X_OPERATING_MODE_STANDARD);
        _CLI_check_driver_status(ens16x_status, ENS16X_SUCCESS, ERROR_BASE_ENS16X);
        // Update start time if needed.
        if (cli_ctx.aqs_running_flag == 0) {
            cli_ctx.aqs_start_time = RTC_get_uptime_seconds();
            cli_ctx.aqs_operating_time = 0;
        }
    }
    // Update context.
    cli_ctx.aqs_running_flag = (uint8_t) state;
    return status;
errors:
    POWER_disable(POWER_REQUESTER_ID_CLI_AQS, POWER_DOMAIN_SENSORS);
    return status;
}
#endif

#ifdef HMD_AIR_QUALITY_ENABLE
/*******************************************************************/
static AT_SLAVE_status_t _CLI_aqs_status_callback(void) {
    // Local variables.
    AT_SLAVE_status_t status = AT_SLAVE_SUCCESS;
    ENS16X_status_t ens160_status = ENS16X_SUCCESS;
    ENS16X_device_status_t ens160_device_status;
    // Check if acquisition is running.
    if (cli_ctx.aqs_running_flag == 0) {
        status = AT_SLAVE_ERROR_COMMAND_EXECUTION;
        goto errors;
    }
    // Read air quality data.
    ens160_status = ENS16X_get_device_status(I2C_ADDRESS_ENS16X, &ens160_device_status);
    _CLI_check_driver_status(ens160_status, ENS16X_SUCCESS, ERROR_BASE_ENS16X);
    // Print status.
    AT_SLAVE_REPLY_ADD_STRING("status=");
    AT_SLAVE_REPLY_ADD_INTEGER((ens160_device_status.all), STRING_FORMAT_HEXADECIMAL, 1);
    AT_SLAVE_REPLY_ADD_STRING(" (validity_flag=");
    AT_SLAVE_REPLY_ADD_INTEGER((ens160_device_status.validity_flag), STRING_FORMAT_DECIMAL, 0);
    AT_SLAVE_REPLY_ADD_STRING(")");
    AT_SLAVE_REPLY_SEND();
    AT_SLAVE_REPLY_ADD_STRING("operating_time=");
    AT_SLAVE_REPLY_ADD_INTEGER(cli_ctx.aqs_operating_time, STRING_FORMAT_DECIMAL, 0);
    AT_SLAVE_REPLY_ADD_STRING("s.");
    AT_SLAVE_REPLY_SEND();
errors:
    return status;
}
#endif

#ifdef HMD_AIR_QUALITY_ENABLE
/*******************************************************************/
static AT_SLAVE_status_t _CLI_aqs_read_callback(void) {
    // Local variables.
    AT_SLAVE_status_t status = AT_SLAVE_SUCCESS;
    ENS16X_status_t ens160_status = ENS16X_SUCCESS;
    ENS16X_air_quality_data_t air_quality_data;
    // Check if acquisition is running.
    if (cli_ctx.aqs_running_flag == 0) {
        status = AT_SLAVE_ERROR_COMMAND_EXECUTION;
        goto errors;
    }
    // Read air quality data.
    ens160_status = ENS16X_read_air_quality(I2C_ADDRESS_ENS16X, &air_quality_data);
    _CLI_check_driver_status(ens160_status, ENS16X_SUCCESS, ERROR_BASE_ENS16X);
    // Print data.
    // Air quality index.
    AT_SLAVE_REPLY_ADD_STRING("AQI_UBA=");
    AT_SLAVE_REPLY_ADD_INTEGER((air_quality_data.aqi_uba), STRING_FORMAT_DECIMAL, 0);
    AT_SLAVE_REPLY_SEND();
#ifdef ENS16X_DRIVER_DEVICE_ENS161
    AT_SLAVE_REPLY_ADD_STRING("AQI_S=");
    AT_SLAVE_REPLY_ADD_INTEGER((air_quality_data.aqi_s), STRING_FORMAT_DECIMAL, 0);
    AT_SLAVE_REPLY_SEND();
#endif
    // TVOC.
    AT_SLAVE_REPLY_ADD_STRING("TVOC=");
    AT_SLAVE_REPLY_ADD_INTEGER((air_quality_data.tvoc_ppb), STRING_FORMAT_DECIMAL, 0);
    AT_SLAVE_REPLY_ADD_STRING("ppb");
    AT_SLAVE_REPLY_SEND();
    // ECO2.
    AT_SLAVE_REPLY_ADD_STRING("ECO2=");
    AT_SLAVE_REPLY_ADD_INTEGER((air_quality_data.eco2_ppm), STRING_FORMAT_DECIMAL, 0);
    AT_SLAVE_REPLY_ADD_STRING("ppm");
    AT_SLAVE_REPLY_SEND();
errors:
    return status;
}
#endif

#ifdef HMD_ACCELEROMETER_ENABLE
/*******************************************************************/
static AT_SLAVE_status_t _CLI_acc_read_callback(void) {
    // Local variables.
    AT_SLAVE_status_t status = AT_SLAVE_SUCCESS;
    FXLS89XXXX_status_t fxls89xxxx_status = FXLS89XXXX_SUCCESS;
    uint8_t chip_id = 0;
    // Turn accelerometer on.
    POWER_enable(POWER_REQUESTER_ID_CLI, POWER_DOMAIN_SENSORS, LPTIM_DELAY_MODE_SLEEP);
    // Read chip ID.
    fxls89xxxx_status = FXLS89XXXX_get_id(I2C_ADDRESS_FXLS8974CF, &chip_id);
    _CLI_check_driver_status(fxls89xxxx_status, FXLS89XXXX_SUCCESS, ERROR_BASE_FXLS8974CF);
    // Print
    AT_SLAVE_REPLY_ADD_STRING("FXLS8974CF chip_id=");
    AT_SLAVE_REPLY_ADD_INTEGER(chip_id, STRING_FORMAT_HEXADECIMAL, 1);
    AT_SLAVE_REPLY_SEND();
errors:
    POWER_disable(POWER_REQUESTER_ID_CLI, POWER_DOMAIN_SENSORS);
    return status;
}
#endif

#ifdef HMD_ACCELEROMETER_ENABLE
/*******************************************************************/
static AT_SLAVE_status_t _CLI_acc_control_callback(void) {
    // Local variables.
    AT_SLAVE_status_t status = AT_SLAVE_SUCCESS;
    PARSER_status_t parser_status = PARSER_SUCCESS;
    FXLS89XXXX_status_t fxls89xxxx_status = FXLS89XXXX_SUCCESS;
    int32_t state = 0;
    // Try parsing downlink request parameter.
    parser_status = PARSER_get_parameter(cli_ctx.at_parser_ptr, STRING_FORMAT_BOOLEAN, STRING_CHAR_NULL, &state);
    PARSER_exit_error(AT_SLAVE_ERROR_BASE_PARSER);
    // Check state.
    if (state == 0) {
        // Disable interrupt.
        SENSORS_HW_disable_sensor_interrupt();
        // Configure accelerometer in sleep mode.
        fxls89xxxx_status = FXLS89XXXX_write_configuration(I2C_ADDRESS_FXLS8974CF, FXLS89XXXX_SLEEP_CONFIGURATION, FXLS89XXXX_SLEEP_CONFIGURATION_SIZE);
        _CLI_check_driver_status(fxls89xxxx_status, FXLS89XXXX_SUCCESS, ERROR_BASE_FXLS8974CF);
        // Turn digital sensors off.
        POWER_disable(POWER_REQUESTER_ID_CLI_ACC, POWER_DOMAIN_SENSORS);
    }
    else {
        // Turn digital sensors on.
        POWER_enable(POWER_REQUESTER_ID_CLI_ACC, POWER_DOMAIN_SENSORS, LPTIM_DELAY_MODE_SLEEP);
        // Configure accelerometer in active mode.
        fxls89xxxx_status = FXLS89XXXX_write_configuration(I2C_ADDRESS_FXLS8974CF, FXLS89XXXX_ACTIVE_CONFIGURATION, FXLS89XXXX_ACTIVE_CONFIGURATION_SIZE);
        _CLI_check_driver_status(fxls89xxxx_status, FXLS89XXXX_SUCCESS, ERROR_BASE_FXLS8974CF);
        // Enable interrupt.
        SENSORS_HW_enable_sensor_interrupt();
    }
    return status;
errors:
    POWER_disable(POWER_REQUESTER_ID_CLI_ACC, POWER_DOMAIN_SENSORS);
    return status;
}
#endif

#ifdef SIGFOX_EP_BIDIRECTIONAL
/*******************************************************************/
static void _CLI_print_dl_payload(sfx_u8* dl_payload, sfx_u8 dl_payload_size, sfx_s16 rssi_dbm) {
    // Local variables.
    uint8_t idx = 0;
    // Print DL payload.
    AT_SLAVE_REPLY_ADD_STRING("+RX=");
    for (idx = 0; idx < dl_payload_size; idx++) {
        AT_SLAVE_REPLY_ADD_INTEGER(dl_payload[idx], STRING_FORMAT_HEXADECIMAL, 0);
    }
    AT_SLAVE_REPLY_ADD_STRING(":");
    AT_SLAVE_REPLY_ADD_INTEGER(rssi_dbm, STRING_FORMAT_DECIMAL, 0);
    AT_SLAVE_REPLY_ADD_STRING("dBm");
    AT_SLAVE_REPLY_SEND();
}
#endif

#ifdef SIGFOX_EP_BIDIRECTIONAL
/*******************************************************************/
static AT_SLAVE_status_t _CLI_read_print_dl_payload(void) {
    // Local variables.
    AT_SLAVE_status_t status = AT_SLAVE_SUCCESS;
    SIGFOX_EP_API_status_t sigfox_ep_api_status = SIGFOX_EP_API_SUCCESS;
    SIGFOX_EP_API_message_status_t message_status;
    sfx_u8 dl_payload[SIGFOX_DL_PAYLOAD_SIZE_BYTES];
    sfx_s16 dl_rssi_dbm = 0;
    // Get message status.
    message_status = SIGFOX_EP_API_get_message_status();
    // Check downlink status.
    if (message_status.field.dl_frame == 0) {
        AT_SLAVE_REPLY_ADD_STRING("+RX=timeout");
        AT_SLAVE_REPLY_SEND();
    }
    else {
        // Read downlink payload.
        sigfox_ep_api_status = SIGFOX_EP_API_get_dl_payload(dl_payload, SIGFOX_DL_PAYLOAD_SIZE_BYTES, &dl_rssi_dbm);
        _CLI_check_driver_status(sigfox_ep_api_status, SIGFOX_EP_API_SUCCESS, (ERROR_BASE_SIGFOX_EP_LIB + (SIGFOX_ERROR_SOURCE_SIGFOX_EP_API * ERROR_BASE_STEP)));
        // Print downlink payload.
        _CLI_print_dl_payload(dl_payload, SIGFOX_DL_PAYLOAD_SIZE_BYTES, dl_rssi_dbm);
    }
errors:
    return status;
}
#endif

#ifdef SIGFOX_EP_CONTROL_KEEP_ALIVE_MESSAGE
/*******************************************************************/
static AT_SLAVE_status_t _CLI_so_callback(void) {
    // Local variables.
    AT_SLAVE_status_t status = AT_SLAVE_SUCCESS;
    SIGFOX_EP_API_status_t sigfox_ep_api_status = SIGFOX_EP_API_SUCCESS;
    SIGFOX_EP_API_config_t lib_config;
    SIGFOX_EP_API_control_message_t control_message;
    // Library configuration.
    lib_config.rc = &SIGFOX_RC1;
    // Default control message parameters.
    control_message.type = SIGFOX_CONTROL_MESSAGE_TYPE_KEEP_ALIVE;
    control_message.common_parameters.number_of_frames = 3;
    control_message.common_parameters.ul_bit_rate = SIGFOX_UL_BIT_RATE_100BPS;
    // Open library.
    sigfox_ep_api_status = SIGFOX_EP_API_open(&lib_config);
    _CLI_check_driver_status(sigfox_ep_api_status, SIGFOX_EP_API_SUCCESS, (ERROR_BASE_SIGFOX_EP_LIB + (SIGFOX_ERROR_SOURCE_SIGFOX_EP_API * ERROR_BASE_STEP)));
    // Send application message.
    sigfox_ep_api_status = SIGFOX_EP_API_send_control_message(&control_message);
    _CLI_check_driver_status(sigfox_ep_api_status, SIGFOX_EP_API_SUCCESS, (ERROR_BASE_SIGFOX_EP_LIB + (SIGFOX_ERROR_SOURCE_SIGFOX_EP_API * ERROR_BASE_STEP)));
    // Close library.
    sigfox_ep_api_status = SIGFOX_EP_API_close();
    _CLI_check_driver_status(sigfox_ep_api_status, SIGFOX_EP_API_SUCCESS, (ERROR_BASE_SIGFOX_EP_LIB + (SIGFOX_ERROR_SOURCE_SIGFOX_EP_API * ERROR_BASE_STEP)));
    goto end;
errors:
    SIGFOX_EP_API_close();
end:
    return status;
}
#endif

/*******************************************************************/
static AT_SLAVE_status_t _CLI_sb_callback(void) {
    // Local variables.
    AT_SLAVE_status_t status = AT_SLAVE_SUCCESS;
    PARSER_status_t parser_status = PARSER_SUCCESS;
    SIGFOX_EP_API_status_t sigfox_ep_api_status = SIGFOX_EP_API_SUCCESS;
    SIGFOX_EP_API_config_t lib_config;
    SIGFOX_EP_API_application_message_t application_message;
    int32_t ul_bit = 0;
    int32_t bidir_flag = 0;
    // Library configuration.
    lib_config.rc = &SIGFOX_RC1;
    // Default application message parameters.
    application_message.common_parameters.number_of_frames = 3;
    application_message.common_parameters.ul_bit_rate = SIGFOX_UL_BIT_RATE_100BPS;
    application_message.ul_payload = SIGFOX_NULL;
    application_message.ul_payload_size_bytes = 0;
    // First try with 2 parameters.
    parser_status = PARSER_get_parameter(cli_ctx.at_parser_ptr, STRING_FORMAT_BOOLEAN, CLI_CHAR_SEPARATOR, &ul_bit);
    if (parser_status == PARSER_SUCCESS) {
        // Try parsing downlink request parameter.
        parser_status = PARSER_get_parameter(cli_ctx.at_parser_ptr, STRING_FORMAT_BOOLEAN, STRING_CHAR_NULL, &bidir_flag);
        PARSER_exit_error(AT_SLAVE_ERROR_BASE_PARSER);
        // Update parameters.
        application_message.type = (SIGFOX_APPLICATION_MESSAGE_TYPE_BIT0 + ul_bit);
#ifdef SIGFOX_EP_BIDIRECTIONAL
        application_message.bidirectional_flag = bidir_flag;
#endif
    }
    else {
        // Try with 1 parameter.
        parser_status = PARSER_get_parameter(cli_ctx.at_parser_ptr, STRING_FORMAT_BOOLEAN, STRING_CHAR_NULL, &ul_bit);
        PARSER_exit_error(AT_SLAVE_ERROR_BASE_PARSER);
        // Update parameters.
        application_message.type = (SIGFOX_APPLICATION_MESSAGE_TYPE_BIT0 + ul_bit);
#ifdef SIGFOX_EP_BIDIRECTIONAL
        application_message.bidirectional_flag = 0;
#endif
    }
    // Open library.
    sigfox_ep_api_status = SIGFOX_EP_API_open(&lib_config);
    _CLI_check_driver_status(sigfox_ep_api_status, SIGFOX_EP_API_SUCCESS, (ERROR_BASE_SIGFOX_EP_LIB + (SIGFOX_ERROR_SOURCE_SIGFOX_EP_API * ERROR_BASE_STEP)));
    // Send application message.
    sigfox_ep_api_status = SIGFOX_EP_API_send_application_message(&application_message);
    _CLI_check_driver_status(sigfox_ep_api_status, SIGFOX_EP_API_SUCCESS, (ERROR_BASE_SIGFOX_EP_LIB + (SIGFOX_ERROR_SOURCE_SIGFOX_EP_API * ERROR_BASE_STEP)));
#ifdef SIGFOX_EP_BIDIRECTIONAL
    // Read and print DL payload if needed.
    if ((application_message.bidirectional_flag) == SIGFOX_TRUE) {
        status = _CLI_read_print_dl_payload();
        if (status != AT_SLAVE_SUCCESS) goto errors;
    }
#endif
    // Close library.
    sigfox_ep_api_status = SIGFOX_EP_API_close();
    _CLI_check_driver_status(sigfox_ep_api_status, SIGFOX_EP_API_SUCCESS, (ERROR_BASE_SIGFOX_EP_LIB + (SIGFOX_ERROR_SOURCE_SIGFOX_EP_API * ERROR_BASE_STEP)));
    goto end;
errors:
    SIGFOX_EP_API_close();
end:
    return status;
}

/*******************************************************************/
static AT_SLAVE_status_t _CLI_sf_callback(void) {
    // Local variables.
    AT_SLAVE_status_t status = AT_SLAVE_SUCCESS;
    PARSER_status_t parser_status = PARSER_SUCCESS;
    SIGFOX_EP_API_status_t sigfox_ep_api_status = SIGFOX_EP_API_SUCCESS;
    SIGFOX_EP_API_config_t lib_config;
    SIGFOX_EP_API_application_message_t application_message;
    sfx_u8 data[SIGFOX_UL_PAYLOAD_MAX_SIZE_BYTES];
    uint32_t extracted_size = 0;
    int32_t bidir_flag = 0;
    // Library configuration.
    lib_config.rc = &SIGFOX_RC1;
    // Default application message parameters.
    application_message.common_parameters.number_of_frames = 3;
    application_message.common_parameters.ul_bit_rate = SIGFOX_UL_BIT_RATE_100BPS;
    application_message.type = SIGFOX_APPLICATION_MESSAGE_TYPE_BYTE_ARRAY;
#ifdef SIGFOX_EP_BIDIRECTIONAL
    application_message.bidirectional_flag = 0;
#endif
    application_message.ul_payload = SIGFOX_NULL;
    application_message.ul_payload_size_bytes = 0;
    // First try with 2 parameters.
    parser_status = PARSER_get_byte_array(cli_ctx.at_parser_ptr, CLI_CHAR_SEPARATOR, SIGFOX_UL_PAYLOAD_MAX_SIZE_BYTES, 0, data, &extracted_size);
    if (parser_status == PARSER_SUCCESS) {
        // Try parsing downlink request parameter.
        parser_status = PARSER_get_parameter(cli_ctx.at_parser_ptr, STRING_FORMAT_BOOLEAN, STRING_CHAR_NULL, &bidir_flag);
        PARSER_exit_error(AT_SLAVE_ERROR_BASE_PARSER);
        // Update parameters.
        application_message.ul_payload = (sfx_u8*) data;
        application_message.ul_payload_size_bytes = extracted_size;
#ifdef SIGFOX_EP_BIDIRECTIONAL
        application_message.bidirectional_flag = bidir_flag;
#endif
    }
    else {
        // Try with 1 parameter.
        parser_status = PARSER_get_byte_array(cli_ctx.at_parser_ptr, STRING_CHAR_NULL, SIGFOX_UL_PAYLOAD_MAX_SIZE_BYTES, 0, data, &extracted_size);
        PARSER_exit_error(AT_SLAVE_ERROR_BASE_PARSER);
        // Update parameters.
        application_message.ul_payload = (sfx_u8*) data;
        application_message.ul_payload_size_bytes = extracted_size;
    }
    // Open library.
    sigfox_ep_api_status = SIGFOX_EP_API_open(&lib_config);
    _CLI_check_driver_status(sigfox_ep_api_status, SIGFOX_EP_API_SUCCESS, (ERROR_BASE_SIGFOX_EP_LIB + (SIGFOX_ERROR_SOURCE_SIGFOX_EP_API * ERROR_BASE_STEP)));
    // Send application message.
    sigfox_ep_api_status = SIGFOX_EP_API_send_application_message(&application_message);
    _CLI_check_driver_status(sigfox_ep_api_status, SIGFOX_EP_API_SUCCESS, (ERROR_BASE_SIGFOX_EP_LIB + (SIGFOX_ERROR_SOURCE_SIGFOX_EP_API * ERROR_BASE_STEP)));
#ifdef SIGFOX_EP_BIDIRECTIONAL
    // Read and print DL payload if needed.
    if ((application_message.bidirectional_flag) == SIGFOX_TRUE) {
        status = _CLI_read_print_dl_payload();
        if (status != AT_SLAVE_SUCCESS) goto errors;
    }
#endif
    // Close library.
    sigfox_ep_api_status = SIGFOX_EP_API_close();
    _CLI_check_driver_status(sigfox_ep_api_status, SIGFOX_EP_API_SUCCESS, (ERROR_BASE_SIGFOX_EP_LIB + (SIGFOX_ERROR_SOURCE_SIGFOX_EP_API * ERROR_BASE_STEP)));
    goto end;
errors:
    SIGFOX_EP_API_close();
end:
    return status;
}

/*******************************************************************/
static AT_SLAVE_status_t _CLI_tm_callback(void) {
    // Local variables.
    AT_SLAVE_status_t status = AT_SLAVE_SUCCESS;
    PARSER_status_t parser_status = PARSER_SUCCESS;
    SIGFOX_EP_ADDON_RFP_API_status_t sigfox_ep_addon_rfp_status = SIGFOX_EP_ADDON_RFP_API_SUCCESS;
    SIGFOX_EP_ADDON_RFP_API_config_t addon_config;
    SIGFOX_EP_ADDON_RFP_API_test_mode_t test_mode;
    int32_t bit_rate_index = 0;
    int32_t test_mode_reference = 0;
    // Read bit rate.
    parser_status = PARSER_get_parameter(cli_ctx.at_parser_ptr, STRING_FORMAT_DECIMAL, CLI_CHAR_SEPARATOR, &bit_rate_index);
    PARSER_exit_error(AT_SLAVE_ERROR_BASE_PARSER);
    // Read test mode parameter.
    parser_status = PARSER_get_parameter(cli_ctx.at_parser_ptr, STRING_FORMAT_DECIMAL, STRING_CHAR_NULL, &test_mode_reference);
    PARSER_exit_error(AT_SLAVE_ERROR_BASE_PARSER);
    // Addon configuration.
    addon_config.rc = &SIGFOX_RC1;
    // Test mode parameters.
    test_mode.test_mode_reference = (SIGFOX_EP_ADDON_RFP_API_test_mode_reference_t) test_mode_reference;
    test_mode.ul_bit_rate = (SIGFOX_ul_bit_rate_t) bit_rate_index;
#ifdef SIGFOX_EP_BIDIRECTIONAL
    test_mode.downlink_cplt_cb = &_CLI_print_dl_payload;
#endif
    // Open addon.
    sigfox_ep_addon_rfp_status = SIGFOX_EP_ADDON_RFP_API_open(&addon_config);
    _CLI_check_driver_status(sigfox_ep_addon_rfp_status, SIGFOX_EP_ADDON_RFP_API_SUCCESS, ERROR_BASE_SIGFOX_EP_ADDON_RFP);
    // Call test mode function.
    sigfox_ep_addon_rfp_status = SIGFOX_EP_ADDON_RFP_API_test_mode(&test_mode);
    _CLI_check_driver_status(sigfox_ep_addon_rfp_status, SIGFOX_EP_ADDON_RFP_API_SUCCESS, ERROR_BASE_SIGFOX_EP_ADDON_RFP);
    // Close addon.
    sigfox_ep_addon_rfp_status = SIGFOX_EP_ADDON_RFP_API_close();
    _CLI_check_driver_status(sigfox_ep_addon_rfp_status, SIGFOX_EP_ADDON_RFP_API_SUCCESS, ERROR_BASE_SIGFOX_EP_ADDON_RFP);
    goto end;
errors:
    SIGFOX_EP_ADDON_RFP_API_close();
end:
    return status;
}

/*******************************************************************/
static AT_SLAVE_status_t _CLI_cw_callback(void) {
    // Local variables.
    AT_SLAVE_status_t status = AT_SLAVE_SUCCESS;
    PARSER_status_t parser_status = PARSER_SUCCESS;
    RF_API_status_t rf_api_status = RF_API_SUCCESS;
    RF_API_radio_parameters_t radio_params;
    int32_t enable = 0;
    int32_t frequency_hz = 0;
    int32_t power_dbm = 0;
    // Set common radio parameters.
    radio_params.rf_mode = RF_API_MODE_TX;
    radio_params.modulation = RF_API_MODULATION_NONE;
    radio_params.bit_rate_bps = 0;
#ifdef SIGFOX_EP_BIDIRECTIONAL
    radio_params.deviation_hz = 0;
#endif
    // Read frequency parameter.
    parser_status = PARSER_get_parameter(cli_ctx.at_parser_ptr, STRING_FORMAT_DECIMAL, CLI_CHAR_SEPARATOR, &frequency_hz);
    PARSER_exit_error(AT_SLAVE_ERROR_BASE_PARSER);
    // Update radio configuration.
    radio_params.frequency_hz = (sfx_u32) frequency_hz;
    // First try with 3 parameters.
    parser_status = PARSER_get_parameter(cli_ctx.at_parser_ptr, STRING_FORMAT_BOOLEAN, CLI_CHAR_SEPARATOR, &enable);
    if (parser_status == PARSER_SUCCESS) {
        // There is a third parameter, try to parse power.
        parser_status = PARSER_get_parameter(cli_ctx.at_parser_ptr, STRING_FORMAT_DECIMAL, STRING_CHAR_NULL, &power_dbm);
        PARSER_exit_error(AT_SLAVE_ERROR_BASE_PARSER);
        // Update radio configuration.
        radio_params.tx_power_dbm_eirp = (sfx_s8) power_dbm;
    }
    else {
        // Power is not given, try to parse enable as last parameter.
        parser_status = PARSER_get_parameter(cli_ctx.at_parser_ptr, STRING_FORMAT_BOOLEAN, STRING_CHAR_NULL, &enable);
        PARSER_exit_error(AT_SLAVE_ERROR_BASE_PARSER);
        // Update radio configuration.
        radio_params.tx_power_dbm_eirp = SIGFOX_EP_TX_POWER_DBM_EIRP;
    }
    // Stop CW.
    rf_api_status = RF_API_de_init();
    _CLI_check_driver_status(rf_api_status, RF_API_SUCCESS, (ERROR_BASE_SIGFOX_EP_LIB + (SIGFOX_ERROR_SOURCE_RF_API * ERROR_BASE_STEP)));
    rf_api_status = RF_API_sleep();
    _CLI_check_driver_status(rf_api_status, RF_API_SUCCESS, (ERROR_BASE_SIGFOX_EP_LIB + (SIGFOX_ERROR_SOURCE_RF_API * ERROR_BASE_STEP)));
    // Restart if required.
    if (enable != 0) {
        // Init radio.
        rf_api_status = RF_API_wake_up();
        _CLI_check_driver_status(rf_api_status, RF_API_SUCCESS, (ERROR_BASE_SIGFOX_EP_LIB + (SIGFOX_ERROR_SOURCE_RF_API * ERROR_BASE_STEP)));
        rf_api_status = RF_API_init(&radio_params);
        _CLI_check_driver_status(rf_api_status, RF_API_SUCCESS, (ERROR_BASE_SIGFOX_EP_LIB + (SIGFOX_ERROR_SOURCE_RF_API * ERROR_BASE_STEP)));
        // Start CW.
        rf_api_status = RF_API_start_continuous_wave();
        _CLI_check_driver_status(rf_api_status, RF_API_SUCCESS, (ERROR_BASE_SIGFOX_EP_LIB + (SIGFOX_ERROR_SOURCE_RF_API * ERROR_BASE_STEP)));
    }
    goto end;
errors:
    RF_API_de_init();
    RF_API_sleep();
end:
    return status;
}

#ifdef SIGFOX_EP_BIDIRECTIONAL
/*******************************************************************/
static AT_SLAVE_status_t _CLI_rssi_callback(void) {
    // Local variables.
    AT_SLAVE_status_t status = AT_SLAVE_SUCCESS;
    PARSER_status_t parser_status = PARSER_SUCCESS;
    RF_API_status_t rf_api_status = RF_API_SUCCESS;
    SX126X_status_t sx126x_status = SX126X_SUCCESS;
    RFE_status_t rfe_status = RFE_SUCCESS;
    LPTIM_status_t lptim_status = LPTIM_SUCCESS;
    RF_API_radio_parameters_t radio_params;
    int32_t frequency_hz = 0;
    int32_t duration_seconds = 0;
    int16_t rssi_dbm = 0;
    uint32_t report_loop = 0;
    // Read frequency parameter.
    parser_status = PARSER_get_parameter(cli_ctx.at_parser_ptr, STRING_FORMAT_DECIMAL, CLI_CHAR_SEPARATOR, &frequency_hz);
    PARSER_exit_error(AT_SLAVE_ERROR_BASE_PARSER);
    // Read duration parameters.
    parser_status = PARSER_get_parameter(cli_ctx.at_parser_ptr, STRING_FORMAT_DECIMAL, STRING_CHAR_NULL, &duration_seconds);
    PARSER_exit_error(AT_SLAVE_ERROR_BASE_PARSER);
    // Radio configuration.
    radio_params.rf_mode = RF_API_MODE_RX;
    radio_params.frequency_hz = (sfx_u32) frequency_hz;
    radio_params.modulation = RF_API_MODULATION_NONE;
    radio_params.bit_rate_bps = 0;
    radio_params.tx_power_dbm_eirp = SIGFOX_EP_TX_POWER_DBM_EIRP;
    radio_params.deviation_hz = 0;
    // Init radio.
    rf_api_status = RF_API_wake_up();
    _CLI_check_driver_status(rf_api_status, RF_API_SUCCESS, (ERROR_BASE_SIGFOX_EP_LIB + (SIGFOX_ERROR_SOURCE_RF_API * ERROR_BASE_STEP)));
    rf_api_status = RF_API_init(&radio_params);
    _CLI_check_driver_status(rf_api_status, RF_API_SUCCESS, (ERROR_BASE_SIGFOX_EP_LIB + (SIGFOX_ERROR_SOURCE_RF_API * ERROR_BASE_STEP)));
    // Start continuous listening.
    sx126x_status = SX126X_set_mode(SX126X_MODE_RX);
    _CLI_check_driver_status(sx126x_status, SX126X_SUCCESS, ERROR_BASE_SX1261);
    // Measurement loop.
    while (report_loop < ((uint32_t) ((duration_seconds * 1000) / CLI_RSSI_REPORT_PERIOD_MS))) {
        // Read RSSI.
        rfe_status = RFE_get_rssi(SX126X_RSSI_TYPE_INSTANTANEOUS, &rssi_dbm);
        _CLI_check_driver_status(rfe_status, RFE_SUCCESS, ERROR_BASE_RFE);
        // Print RSSI.
        AT_SLAVE_REPLY_ADD_INTEGER(rssi_dbm, STRING_FORMAT_DECIMAL, 0);
        AT_SLAVE_REPLY_ADD_STRING("dBm");
        AT_SLAVE_REPLY_SEND();
        // Report delay.
        lptim_status = LPTIM_delay_milliseconds(CLI_RSSI_REPORT_PERIOD_MS, LPTIM_DELAY_MODE_ACTIVE);
        _CLI_check_driver_status(lptim_status, LPTIM_SUCCESS, ERROR_BASE_LPTIM);
        report_loop++;
        // Reload watchdog.
        IWDG_reload();
    }
    // Turn radio off.
    rf_api_status = RF_API_de_init();
    _CLI_check_driver_status(rf_api_status, RF_API_SUCCESS, (ERROR_BASE_SIGFOX_EP_LIB + (SIGFOX_ERROR_SOURCE_RF_API * ERROR_BASE_STEP)));
    rf_api_status = RF_API_sleep();
    _CLI_check_driver_status(rf_api_status, RF_API_SUCCESS, (ERROR_BASE_SIGFOX_EP_LIB + (SIGFOX_ERROR_SOURCE_RF_API * ERROR_BASE_STEP)));
    goto end;
errors:
    RF_API_de_init();
    RF_API_sleep();
end:
    return status;
}
#endif

/*** CLI functions ***/

/*******************************************************************/
CLI_status_t CLI_init(void) {
    // Local variables.
    CLI_status_t status = CLI_SUCCESS;
    AT_SLAVE_status_t at_slave_status = AT_SLAVE_SUCCESS;
    AT_SLAVE_configuration_t at_slave_config;
    uint8_t idx = 0;
    // Init context.
    cli_ctx.at_slave_process_flag = 0;
    cli_ctx.at_parser_ptr = NULL;
    // Configuration.
    at_slave_config.terminal_instance = TERMINAL_INSTANCE_CLI;
#ifndef EMBEDDED_UTILS_AT_SLAVE_BAUD_RATE
    at_slave_config.terminal_baud_rate = 9600;
#endif
#ifdef AT_SLAVE_DYNAMIC_COMMAND_TRIGGER
    at_slave_config.command_trigger_cr_enable = 1;
    at_slave_config.command_trigger_lf_enable = 0;
#endif
#ifdef AT_SLAVE_DYNAMIC_REPLY_ENDING
    at_slave_config.reply_ending_cr_enable = 1;
    at_slave_config.reply_ending_lf_enable = 1;
#endif
    at_slave_config.process_callback = &_CLI_at_slave_process_callback;
    // Init AT driver.
    at_slave_status = AT_SLAVE_INIT(&at_slave_config, &(cli_ctx.at_parser_ptr));
    AT_SLAVE_exit_error(CLI_ERROR_BASE_AT_SLAVE);
    // Register commands.
    for (idx = 0; idx < (sizeof(CLI_COMMANDS_LIST) / sizeof(AT_SLAVE_command_t)); idx++) {
        at_slave_status = AT_SLAVE_REGISTER_COMMAND(&(CLI_COMMANDS_LIST[idx]));
        AT_SLAVE_exit_error(CLI_ERROR_BASE_AT_SLAVE);
    }
errors:
    return status;
}

/*******************************************************************/
CLI_status_t CLI_de_init(void) {
    // Local variables.
    CLI_status_t status = CLI_SUCCESS;
    AT_SLAVE_status_t at_slave_status = AT_SLAVE_SUCCESS;
    uint8_t idx = 0;
    // Unregister commands.
    for (idx = 0; idx < (sizeof(CLI_COMMANDS_LIST) / sizeof(AT_SLAVE_command_t)); idx++) {
        at_slave_status = AT_SLAVE_UNREGISTER_COMMAND(&(CLI_COMMANDS_LIST[idx]));
        AT_SLAVE_stack_error(ERROR_BASE_CLI + CLI_ERROR_BASE_AT_SLAVE);
    }
    // Release AT driver.
    at_slave_status = AT_SLAVE_DE_INIT();
    AT_SLAVE_stack_error(ERROR_BASE_CLI + CLI_ERROR_BASE_AT_SLAVE);
    return status;
}

/*******************************************************************/
CLI_status_t CLI_process(void) {
    // Local variables.
    CLI_status_t status = CLI_SUCCESS;
    AT_SLAVE_status_t at_slave_status = AT_SLAVE_SUCCESS;
    // Check process flag.
    if (cli_ctx.at_slave_process_flag != 0) {
        // Clear flag.
        cli_ctx.at_slave_process_flag = 0;
        // Process AT driver.
        at_slave_status = AT_SLAVE_PROCESS();
        AT_SLAVE_exit_error(CLI_ERROR_BASE_AT_SLAVE);
    }
#ifdef HMD_AIR_QUALITY_ENABLE
    if (cli_ctx.aqs_running_flag != 0) {
        cli_ctx.aqs_operating_time = (RTC_get_uptime_seconds() -  cli_ctx.aqs_start_time);
    }
#endif
errors:
    return status;
}

#endif /* HMD_MODE_CLI */
