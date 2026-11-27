/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : STM32F446 + Quectel EC25-E LTE registration test
  ******************************************************************************
  * Purpose:
  *   1. Power the EC25-E using the existing board PC0..PC5 control signals.
  *   2. Communicate through UART4 at 115200, 8-N-1.
  *   3. Verify basic AT communication and SIM CPIN readiness as prerequisites.
  *   4. Poll AT+CEREG? until LTE/EPS registration succeeds, is denied, or the
  *      configured registration timeout expires.
  *   5. After registration, query operator, access technology/band and packet
  *      service attachment as separate diagnostics.
  *
  * This is a SEPARATE LTE-REGISTRATION TEST APPLICATION. It does not configure
  * APN/PDP contexts, activate mobile data, open TCP sockets, run HTTP, or use
  * MQTT. It does not change radio bands or network scan preferences.
  *
  * Hardware mapping is based on Main_MCU_BLE_V3.1 schematic:
  *   PA0=UART4_TX, PA1=UART4_RX through the TXS0108 level translator.
  *   PC0=PWRKEY control, PC1=VBAT regulator enable, PC2=USB VBUS control,
  *   PC3=RESET control, PC4=WAKEUP control, PC5=W_DISABLE control,
  *   PC8=User LED.
  ******************************************************************************
  */
/* USER CODE END Header */

#include "main.h"
#include <stdint.h>
#include <stddef.h>
#include <string.h>

/* Peripheral handles retained for compatibility with other project objects
   such as stm32f4xx_it.c and eeprom.c. Only huart4 is initialized/used here. */
CAN_HandleTypeDef hcan1;
CAN_HandleTypeDef hcan2;
I2C_HandleTypeDef hi2c1;
IWDG_HandleTypeDef hiwdg;
SPI_HandleTypeDef hspi1;
DMA_HandleTypeDef hdma_spi1_rx;
DMA_HandleTypeDef hdma_spi1_tx;
DMA_HandleTypeDef hdma_uart4_rx;
DMA_HandleTypeDef hdma_uart4_tx;
DMA_HandleTypeDef hdma_uart5_tx;
UART_HandleTypeDef huart4;
UART_HandleTypeDef huart5;

/* Function prototypes -------------------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_UART4_Init(void);
void Error_Handler(void);

static void EC25_StartUartReceiver(void);
static void EC25_ServiceUartReceiver(void);
static void EC25_ServiceIdleRx(void);
static void EC25_ClearRxRing(void);
static uint8_t EC25_PopRxByte(uint8_t *value);
static uint8_t EC25_SendCommand(const char *command, uint32_t timeout_ms);
static void EC25_CopyLastResponse(char *destination, uint16_t destination_size);
static uint8_t EC25_ResponseIsOK(void);
static uint8_t EC25_ResponseIsError(void);
static uint8_t EC25_ParseCPINReady(const char *response);
static uint8_t EC25_ParseCEREGStatus(const char *response, uint8_t *status);
static uint8_t EC25_ParseSingleValue(const char *response, const char *tag,
                                     uint8_t *value);
static void EC25_PowerOn(void);
static void EC25_RunLTERegistrationTest(void);
static void EC25_RunPostRegistrationDiagnostics(void);
static void EC25_WaitAndService(uint32_t duration_ms);

/* Configuration -------------------------------------------------------------*/
#define EC25_UART_BAUDRATE                 115200U
#define EC25_UART_TX_TIMEOUT_MS            1000U
#define EC25_AT_TIMEOUT_MS                 3000U
#define EC25_SIM_CHECK_TIMEOUT_MS           5000U
#define EC25_REG_QUERY_TIMEOUT_MS           3000U
#define EC25_DIAGNOSTIC_TIMEOUT_MS          5000U

#define EC25_RX_RING_SIZE                  1024U
#define EC25_RX_RING_MASK                  (EC25_RX_RING_SIZE - 1U)

#define EC25_VBAT_STABILIZE_MS              3000U
#define EC25_PWRKEY_LOW_TIME_MS             800U
#define EC25_UART_STARTUP_WAIT_MS           15000U
#define EC25_INTER_COMMAND_DELAY_MS         250U

/* LTE registration polling: one CEREG query every 5 seconds, up to 10 minutes. */
#define EC25_REG_POLL_INTERVAL_MS           5000U
#define EC25_REG_MAX_WAIT_MS                600000U

#define EC25_CMD_NOT_RUN                    0U
#define EC25_CMD_OK                         1U
#define EC25_CMD_MODEM_ERROR                2U
#define EC25_CMD_TIMEOUT                    3U
#define EC25_CMD_TX_ERROR                   4U
#define EC25_REG_STATUS_UNPARSED            0xFFU

#define EC25_PWRKEY_MCU_PORT                GPIOC
#define EC25_PWRKEY_MCU_PIN                 GPIO_PIN_0
#define EC25_VBAT_EN_MCU_PORT               GPIOC
#define EC25_VBAT_EN_MCU_PIN                GPIO_PIN_1
#define EC25_VBUS_CTRL_MCU_PORT             GPIOC
#define EC25_VBUS_CTRL_MCU_PIN              GPIO_PIN_2
#define EC25_RESET_MCU_PORT                 GPIOC
#define EC25_RESET_MCU_PIN                  GPIO_PIN_3
#define EC25_WAKEUP_MCU_PORT                GPIOC
#define EC25_WAKEUP_MCU_PIN                 GPIO_PIN_4
#define EC25_W_DISABLE_MCU_PORT             GPIOC
#define EC25_W_DISABLE_MCU_PIN              GPIO_PIN_5
#define EC25_USER_LED_PORT                  GPIOC
#define EC25_USER_LED_PIN                   GPIO_PIN_8

/* Keil Watch diagnostics ----------------------------------------------------*/
volatile uint8_t ec25_power_on_complete = 0U;
volatile uint8_t ec25_power_stage = 0U;
volatile uint8_t ec25_test_stage = 0U; /* 10=prerequisites, 20=registration polling, 30=post-registration queries, 40=complete */
volatile uint32_t ec25_reset_cause_flags = 0U;

volatile uint8_t ec25_uart_rx_active = 0U;
volatile uint8_t ec25_uart_rx_restart_pending = 0U;
volatile uint32_t ec25_uart_rx_byte_count = 0U;
volatile uint32_t ec25_uart_rx_overflow_count = 0U;
volatile uint32_t ec25_uart_error_count = 0U;
volatile uint32_t ec25_uart_last_error_code = 0U;
volatile uint32_t ec25_uart_rx_rearm_error_count = 0U;

volatile uint8_t ec25_at_result = EC25_CMD_NOT_RUN;
volatile uint8_t ec25_ate0_result = EC25_CMD_NOT_RUN;
volatile uint8_t ec25_cpin_result = EC25_CMD_NOT_RUN;
volatile uint8_t ec25_sim_cpin_ready = 0U;
volatile uint8_t ec25_at_prerequisites_passed = 0U;

volatile uint8_t ec25_cereg_urc_enable_result = EC25_CMD_NOT_RUN;
volatile uint8_t ec25_cereg_query_result = EC25_CMD_NOT_RUN;
volatile uint8_t ec25_cereg_status = EC25_REG_STATUS_UNPARSED;
volatile uint8_t ec25_lte_registered = 0U;
volatile uint8_t ec25_lte_registration_denied = 0U;
volatile uint8_t ec25_lte_registration_timed_out = 0U;
volatile uint8_t ec25_lte_registration_test_started = 0U;
volatile uint8_t ec25_lte_registration_test_complete = 0U;
volatile uint8_t ec25_lte_registration_passed = 0U;
volatile uint32_t ec25_registration_attempt_count = 0U;
volatile uint32_t ec25_registration_elapsed_ms = 0U;

volatile uint8_t ec25_cops_result = EC25_CMD_NOT_RUN;
volatile uint8_t ec25_qnwinfo_result = EC25_CMD_NOT_RUN;
volatile uint8_t ec25_cgatt_result = EC25_CMD_NOT_RUN;
volatile uint8_t ec25_packet_attached = 0U;
volatile uint8_t ec25_all_registration_diagnostics_passed = 0U;

volatile uint8_t ec25_last_command_result = EC25_CMD_NOT_RUN;
volatile uint32_t ec25_command_count = 0U;
volatile uint32_t ec25_command_pass_count = 0U;
volatile uint32_t ec25_command_fail_count = 0U;
volatile uint8_t ec25_run_registration_request = 0U;

char ec25_last_command[48];
char ec25_last_response[768];
char ec25_cpin_response[128];
char ec25_cereg_response[256];
char ec25_cops_response[256];
char ec25_qnwinfo_response[192];
char ec25_cgatt_response[128];
char ec25_urc_capture[256];
volatile uint16_t ec25_urc_capture_length = 0U;
volatile uint32_t ec25_urc_capture_overflow_count = 0U;

/* UART interrupt receive storage. */
static uint8_t ec25_rx_byte;
static uint8_t ec25_rx_ring[EC25_RX_RING_SIZE];
static volatile uint16_t ec25_rx_head = 0U;
static volatile uint16_t ec25_rx_tail = 0U;

/* UART4 receive --------------------------------------------------------------*/
static void EC25_StartUartReceiver(void)
{
    if (HAL_UART_Receive_IT(&huart4, &ec25_rx_byte, 1U) == HAL_OK)
    {
        ec25_uart_rx_active = 1U;
        ec25_uart_rx_restart_pending = 0U;
    }
    else
    {
        ec25_uart_rx_active = 0U;
        ec25_uart_rx_restart_pending = 1U;
        ec25_uart_rx_rearm_error_count++;
    }
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    uint16_t next_head;

    if (huart->Instance == UART4)
    {
        next_head = (uint16_t)((ec25_rx_head + 1U) & EC25_RX_RING_MASK);
        if (next_head != ec25_rx_tail)
        {
            ec25_rx_ring[ec25_rx_head] = ec25_rx_byte;
            ec25_rx_head = next_head;
            ec25_uart_rx_byte_count++;
        }
        else
        {
            ec25_uart_rx_overflow_count++;
        }

        if (HAL_UART_Receive_IT(&huart4, &ec25_rx_byte, 1U) == HAL_OK)
        {
            ec25_uart_rx_active = 1U;
        }
        else
        {
            ec25_uart_rx_active = 0U;
            ec25_uart_rx_restart_pending = 1U;
            ec25_uart_rx_rearm_error_count++;
        }
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == UART4)
    {
        ec25_uart_last_error_code = huart->ErrorCode;
        ec25_uart_error_count++;
        ec25_uart_rx_active = 0U;
        ec25_uart_rx_restart_pending = 1U;
    }
}

static void EC25_ServiceUartReceiver(void)
{
    if (ec25_uart_rx_restart_pending != 0U)
    {
        __HAL_UART_CLEAR_PEFLAG(&huart4);
        __HAL_UART_CLEAR_FEFLAG(&huart4);
        __HAL_UART_CLEAR_NEFLAG(&huart4);
        __HAL_UART_CLEAR_OREFLAG(&huart4);
        EC25_StartUartReceiver();
    }
}

static uint8_t EC25_PopRxByte(uint8_t *value)
{
    uint16_t tail;

    if (value == NULL)
    {
        return 0U;
    }

    tail = ec25_rx_tail;
    if (tail == ec25_rx_head)
    {
        return 0U;
    }

    *value = ec25_rx_ring[tail];
    ec25_rx_tail = (uint16_t)((tail + 1U) & EC25_RX_RING_MASK);
    return 1U;
}

static void EC25_ServiceIdleRx(void)
{
    uint8_t value;
    uint16_t length;

    while (EC25_PopRxByte(&value) != 0U)
    {
        length = ec25_urc_capture_length;
        if (length < (sizeof(ec25_urc_capture) - 1U))
        {
            ec25_urc_capture[length++] = (char)value;
        }
        else
        {
            (void)memmove(ec25_urc_capture,
                          &ec25_urc_capture[1],
                          sizeof(ec25_urc_capture) - 2U);
            ec25_urc_capture[sizeof(ec25_urc_capture) - 2U] = (char)value;
            ec25_urc_capture_overflow_count++;
            length = (uint16_t)(sizeof(ec25_urc_capture) - 1U);
        }
        ec25_urc_capture[length] = '\0';
        ec25_urc_capture_length = length;
    }
}

static void EC25_WaitAndService(uint32_t duration_ms)
{
    uint32_t start_tick;

    start_tick = HAL_GetTick();
    while ((uint32_t)(HAL_GetTick() - start_tick) < duration_ms)
    {
        EC25_ServiceUartReceiver();
        EC25_ServiceIdleRx();
        HAL_Delay(10U);
    }
}

static void EC25_ClearRxRing(void)
{
    uint32_t primask;

    primask = __get_PRIMASK();
    __disable_irq();
    ec25_rx_head = 0U;
    ec25_rx_tail = 0U;
    __set_PRIMASK(primask);

    ec25_last_response[0] = '\0';
}

static uint8_t EC25_ResponseIsOK(void)
{
    return (strstr(ec25_last_response, "OK\r\n") != NULL) ? 1U : 0U;
}

static uint8_t EC25_ResponseIsError(void)
{
    if (strstr(ec25_last_response, "ERROR\r\n") != NULL)
    {
        return 1U;
    }
    if ((strstr(ec25_last_response, "+CME ERROR:") != NULL) ||
        (strstr(ec25_last_response, "+CMS ERROR:") != NULL))
    {
        return 1U;
    }
    return 0U;
}

static void EC25_CopyLastResponse(char *destination, uint16_t destination_size)
{
    if ((destination == NULL) || (destination_size == 0U))
    {
        return;
    }
    (void)strncpy(destination, ec25_last_response, destination_size - 1U);
    destination[destination_size - 1U] = '\0';
}

/* Send a single AT command, collecting bytes until final OK/ERROR or timeout. */
static uint8_t EC25_SendCommand(const char *command, uint32_t timeout_ms)
{
    uint32_t start_tick;
    uint16_t response_length;
    uint8_t received_byte;
    HAL_StatusTypeDef tx_status;

    if (command == NULL)
    {
        ec25_last_command_result = EC25_CMD_TX_ERROR;
        return EC25_CMD_TX_ERROR;
    }

    (void)strncpy(ec25_last_command, command, sizeof(ec25_last_command) - 1U);
    ec25_last_command[sizeof(ec25_last_command) - 1U] = '\0';

    EC25_ServiceIdleRx();
    EC25_ClearRxRing();
    ec25_command_count++;
    response_length = 0U;

    tx_status = HAL_UART_Transmit(&huart4,
                                  (uint8_t *)command,
                                  (uint16_t)strlen(command),
                                  EC25_UART_TX_TIMEOUT_MS);
    if (tx_status != HAL_OK)
    {
        ec25_last_command_result = EC25_CMD_TX_ERROR;
        ec25_command_fail_count++;
        return EC25_CMD_TX_ERROR;
    }

    start_tick = HAL_GetTick();
    while ((uint32_t)(HAL_GetTick() - start_tick) < timeout_ms)
    {
        EC25_ServiceUartReceiver();

        while (EC25_PopRxByte(&received_byte) != 0U)
        {
            if (response_length < (sizeof(ec25_last_response) - 1U))
            {
                ec25_last_response[response_length++] = (char)received_byte;
                ec25_last_response[response_length] = '\0';
            }

            if (EC25_ResponseIsOK() != 0U)
            {
                ec25_last_command_result = EC25_CMD_OK;
                ec25_command_pass_count++;
                return EC25_CMD_OK;
            }
            if (EC25_ResponseIsError() != 0U)
            {
                ec25_last_command_result = EC25_CMD_MODEM_ERROR;
                ec25_command_fail_count++;
                return EC25_CMD_MODEM_ERROR;
            }
        }
        HAL_Delay(1U);
    }

    ec25_last_command_result = EC25_CMD_TIMEOUT;
    ec25_command_fail_count++;
    return EC25_CMD_TIMEOUT;
}

/* Parse +CPIN: READY. This only checks status; it never enters a PIN. */
static uint8_t EC25_ParseCPINReady(const char *response)
{
    if (response == NULL)
    {
        return 0U;
    }
    return (strstr(response, "+CPIN: READY") != NULL) ? 1U : 0U;
}

/*
 * Parse AT+CEREG? response:
 *   +CEREG: <n>,<stat>[,<tac>,<ci>[,<Act>]]
 * Some firmware/URC forms may return only +CEREG: <stat>.
 * Status values: 0=not registered, 1=home, 2=searching, 3=denied,
 *                4=unknown, 5=roaming.
 */
static uint8_t EC25_ParseCEREGStatus(const char *response, uint8_t *status)
{
    const char *p;
    uint16_t first;
    uint16_t second;
    uint8_t first_digits;
    uint8_t second_digits;
    uint8_t parsed_any;
    uint8_t parsed_status;

    if ((response == NULL) || (status == NULL))
    {
        return 0U;
    }

    /* There can be an unsolicited +CEREG line before the solicited query
       response. Parse every occurrence and keep the last valid status. */
    p = response;
    parsed_any = 0U;
    parsed_status = EC25_REG_STATUS_UNPARSED;

    while ((p = strstr(p, "+CEREG:")) != NULL)
    {
        p += strlen("+CEREG:");
        while ((*p == ' ') || (*p == '\t'))
        {
            p++;
        }

        first = 0U;
        first_digits = 0U;
        while ((*p >= '0') && (*p <= '9'))
        {
            first_digits = 1U;
            first = (uint16_t)(first * 10U + (uint16_t)(*p - '0'));
            if (first > 255U)
            {
                break;
            }
            p++;
        }
        if ((first_digits == 0U) || (first > 255U))
        {
            continue;
        }

        if (*p == ',')
        {
            p++;
            while ((*p == ' ') || (*p == '\t'))
            {
                p++;
            }

            second = 0U;
            second_digits = 0U;
            while ((*p >= '0') && (*p <= '9'))
            {
                second_digits = 1U;
                second = (uint16_t)(second * 10U + (uint16_t)(*p - '0'));
                if (second > 255U)
                {
                    break;
                }
                p++;
            }
            if ((second_digits != 0U) && (second <= 5U))
            {
                parsed_status = (uint8_t)second;
                parsed_any = 1U;
            }
        }
        else if (first <= 5U)
        {
            parsed_status = (uint8_t)first;
            parsed_any = 1U;
        }
    }

    if (parsed_any != 0U)
    {
        *status = parsed_status;
        return 1U;
    }
    return 0U;
}

static uint8_t EC25_ParseSingleValue(const char *response,
                                     const char *tag,
                                     uint8_t *value)
{
    const char *p;
    uint16_t parsed;
    uint8_t found;

    if ((response == NULL) || (tag == NULL) || (value == NULL))
    {
        return 0U;
    }

    p = strstr(response, tag);
    if (p == NULL)
    {
        return 0U;
    }
    p += strlen(tag);
    while ((*p == ' ') || (*p == '\t'))
    {
        p++;
    }

    parsed = 0U;
    found = 0U;
    while ((*p >= '0') && (*p <= '9'))
    {
        found = 1U;
        parsed = (uint16_t)(parsed * 10U + (uint16_t)(*p - '0'));
        if (parsed > 255U)
        {
            return 0U;
        }
        p++;
    }

    if (found == 0U)
    {
        return 0U;
    }
    *value = (uint8_t)parsed;
    return 1U;
}

static void EC25_PowerOn(void)
{
    ec25_power_stage = 1U;
    ec25_power_on_complete = 0U;

    HAL_GPIO_WritePin(EC25_PWRKEY_MCU_PORT, EC25_PWRKEY_MCU_PIN, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(EC25_VBUS_CTRL_MCU_PORT, EC25_VBUS_CTRL_MCU_PIN, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(EC25_RESET_MCU_PORT, EC25_RESET_MCU_PIN, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(EC25_WAKEUP_MCU_PORT, EC25_WAKEUP_MCU_PIN, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(EC25_W_DISABLE_MCU_PORT, EC25_W_DISABLE_MCU_PIN, GPIO_PIN_RESET);

    /* On this PCB, PC1 LOW enables U13 and the EC25 VBAT_3.8V rail. */
    HAL_GPIO_WritePin(EC25_VBAT_EN_MCU_PORT, EC25_VBAT_EN_MCU_PIN, GPIO_PIN_RESET);
    ec25_power_stage = 2U;
    HAL_Delay(EC25_VBAT_STABILIZE_MS);
    ec25_power_stage = 3U;

    /* PC0 HIGH turns Q1 on, pulling the EC25 PWRKEY input low. */
    HAL_GPIO_WritePin(EC25_PWRKEY_MCU_PORT, EC25_PWRKEY_MCU_PIN, GPIO_PIN_SET);
    ec25_power_stage = 4U;
    HAL_Delay(EC25_PWRKEY_LOW_TIME_MS);
    HAL_GPIO_WritePin(EC25_PWRKEY_MCU_PORT, EC25_PWRKEY_MCU_PIN, GPIO_PIN_RESET);
    ec25_power_stage = 5U;

    HAL_Delay(EC25_UART_STARTUP_WAIT_MS);
    ec25_power_stage = 6U;
    ec25_power_on_complete = 1U;
}

static void EC25_RunPostRegistrationDiagnostics(void)
{
    uint8_t attached_value;

    /* Query selected operator; read-only. */
    ec25_cops_result = EC25_SendCommand("AT+COPS?\r\n", EC25_DIAGNOSTIC_TIMEOUT_MS);
    EC25_CopyLastResponse(ec25_cops_response, sizeof(ec25_cops_response));
    HAL_Delay(EC25_INTER_COMMAND_DELAY_MS);

    /* Query access technology, operator code, LTE band and channel. */
    ec25_qnwinfo_result = EC25_SendCommand("AT+QNWINFO\r\n", EC25_DIAGNOSTIC_TIMEOUT_MS);
    EC25_CopyLastResponse(ec25_qnwinfo_response, sizeof(ec25_qnwinfo_response));
    HAL_Delay(EC25_INTER_COMMAND_DELAY_MS);

    /* Read-only query. This does NOT issue AT+CGATT=1 and does not attach manually. */
    ec25_cgatt_result = EC25_SendCommand("AT+CGATT?\r\n", EC25_DIAGNOSTIC_TIMEOUT_MS);
    EC25_CopyLastResponse(ec25_cgatt_response, sizeof(ec25_cgatt_response));

    attached_value = 0U;
    if ((ec25_cgatt_result == EC25_CMD_OK) &&
        (EC25_ParseSingleValue(ec25_cgatt_response, "+CGATT:", &attached_value) != 0U))
    {
        ec25_packet_attached = (attached_value == 1U) ? 1U : 0U;
    }
    else
    {
        ec25_packet_attached = 0U;
    }

    /* LTE registration pass is based on CEREG=home/roaming. These are
       supplementary diagnostics and are reported separately. */
    ec25_all_registration_diagnostics_passed =
        ((ec25_cops_result == EC25_CMD_OK) &&
         (ec25_qnwinfo_result == EC25_CMD_OK) &&
         (ec25_cgatt_result == EC25_CMD_OK)) ? 1U : 0U;
}

static void EC25_RunLTERegistrationTest(void)
{
    uint32_t registration_start_tick;
    uint8_t parsed_status;
    uint8_t command_result;

    ec25_lte_registration_test_started = 1U;
    ec25_lte_registration_test_complete = 0U;
    ec25_lte_registration_passed = 0U;
    ec25_lte_registered = 0U;
    ec25_lte_registration_denied = 0U;
    ec25_lte_registration_timed_out = 0U;
    ec25_registration_attempt_count = 0U;
    ec25_registration_elapsed_ms = 0U;
    ec25_cereg_status = EC25_REG_STATUS_UNPARSED;
    ec25_cereg_query_result = EC25_CMD_NOT_RUN;
    ec25_cereg_urc_enable_result = EC25_CMD_NOT_RUN;
    ec25_cops_result = EC25_CMD_NOT_RUN;
    ec25_qnwinfo_result = EC25_CMD_NOT_RUN;
    ec25_cgatt_result = EC25_CMD_NOT_RUN;
    ec25_packet_attached = 0U;
    ec25_all_registration_diagnostics_passed = 0U;
    ec25_at_prerequisites_passed = 0U;
    ec25_sim_cpin_ready = 0U;

    ec25_cereg_response[0] = '\0';
    ec25_cops_response[0] = '\0';
    ec25_qnwinfo_response[0] = '\0';
    ec25_cgatt_response[0] = '\0';

    /* Minimal prerequisites: modem answers AT and the SIM reports READY. */
    ec25_at_result = EC25_SendCommand("AT\r\n", EC25_AT_TIMEOUT_MS);
    if (ec25_at_result != EC25_CMD_OK)
    {
        ec25_lte_registration_test_complete = 1U;
        return;
    }
    HAL_Delay(EC25_INTER_COMMAND_DELAY_MS);

    ec25_ate0_result = EC25_SendCommand("ATE0\r\n", EC25_AT_TIMEOUT_MS);
    HAL_Delay(EC25_INTER_COMMAND_DELAY_MS);

    ec25_cpin_result = EC25_SendCommand("AT+CPIN?\r\n", EC25_SIM_CHECK_TIMEOUT_MS);
    EC25_CopyLastResponse(ec25_cpin_response, sizeof(ec25_cpin_response));
    ec25_sim_cpin_ready =
        ((ec25_cpin_result == EC25_CMD_OK) &&
         (EC25_ParseCPINReady(ec25_cpin_response) != 0U)) ? 1U : 0U;
    ec25_at_prerequisites_passed =
        ((ec25_at_result == EC25_CMD_OK) &&
         (ec25_sim_cpin_ready != 0U)) ? 1U : 0U;

    if (ec25_sim_cpin_ready == 0U)
    {
        /* Stop before network search if SIM is not ready. */
        ec25_lte_registration_test_complete = 1U;
        return;
    }

    HAL_Delay(EC25_INTER_COMMAND_DELAY_MS);

    /* Enable extended LTE registration URCs (n=2). This only selects which
       status notifications are reported to UART; it does not select an
       operator, change bands, or activate a data context. Polling below is
       still used so the result is deterministic even if a URC is missed. */
    ec25_cereg_urc_enable_result =
        EC25_SendCommand("AT+CEREG=2\r\n", EC25_AT_TIMEOUT_MS);
    HAL_Delay(EC25_INTER_COMMAND_DELAY_MS);

    registration_start_tick = HAL_GetTick();
    ec25_test_stage = 20U;

    /* Query CEREG periodically until registered, denied, or 10-minute timeout. */
    for (;;)
    {
        parsed_status = EC25_REG_STATUS_UNPARSED;
        ec25_registration_attempt_count++;

        command_result = EC25_SendCommand("AT+CEREG?\r\n", EC25_REG_QUERY_TIMEOUT_MS);
        ec25_cereg_query_result = command_result;
        EC25_CopyLastResponse(ec25_cereg_response, sizeof(ec25_cereg_response));

        if ((command_result == EC25_CMD_OK) &&
            (EC25_ParseCEREGStatus(ec25_cereg_response, &parsed_status) != 0U))
        {
            ec25_cereg_status = parsed_status;

            if ((parsed_status == 1U) || (parsed_status == 5U))
            {
                ec25_lte_registered = 1U;
                ec25_lte_registration_passed = 1U;
                break;
            }

            if (parsed_status == 3U)
            {
                ec25_lte_registration_denied = 1U;
                break;
            }
        }

        ec25_registration_elapsed_ms =
            (uint32_t)(HAL_GetTick() - registration_start_tick);
        if (ec25_registration_elapsed_ms >= EC25_REG_MAX_WAIT_MS)
        {
            ec25_lte_registration_timed_out = 1U;
            break;
        }

        EC25_WaitAndService(EC25_REG_POLL_INTERVAL_MS);
    }

    ec25_registration_elapsed_ms =
        (uint32_t)(HAL_GetTick() - registration_start_tick);

    if (ec25_lte_registered != 0U)
    {
        ec25_test_stage = 30U;
        HAL_GPIO_WritePin(EC25_USER_LED_PORT, EC25_USER_LED_PIN, GPIO_PIN_SET);
        EC25_RunPostRegistrationDiagnostics();
    }
    else
    {
        HAL_GPIO_WritePin(EC25_USER_LED_PORT, EC25_USER_LED_PIN, GPIO_PIN_RESET);
    }

    ec25_test_stage = 40U;
    ec25_lte_registration_test_complete = 1U;
}

/* Main -----------------------------------------------------------------------*/
int main(void)
{
    ec25_reset_cause_flags = RCC->CSR;
    __HAL_RCC_CLEAR_RESET_FLAGS();

    HAL_Init();
    SystemClock_Config();

    MX_GPIO_Init();
    MX_UART4_Init();

    /* Start receiving before modem power-up so startup UART output is not lost. */
    EC25_StartUartReceiver();

    EC25_PowerOn();
    EC25_ClearRxRing();

    EC25_RunLTERegistrationTest();

    while (1)
    {
        EC25_ServiceUartReceiver();
        EC25_ServiceIdleRx();

        /* Set to 1 in Keil Watch to repeat the registration test without
           cycling modem power. LTE registration remains in modem state. */
        if (ec25_run_registration_request != 0U)
        {
            ec25_run_registration_request = 0U;
            EC25_RunLTERegistrationTest();
        }

        HAL_Delay(10U);
    }
}

/* Clock configuration --------------------------------------------------------*/
void SystemClock_Config(void)
{
    RCC_OscInitTypeDef RCC_OscInitStruct = {0};
    RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

    __HAL_RCC_PWR_CLK_ENABLE();
    __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

    RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_LSI | RCC_OSCILLATORTYPE_HSE;
    RCC_OscInitStruct.HSEState = RCC_HSE_ON;
    RCC_OscInitStruct.LSIState = RCC_LSI_ON;
    RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
    RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
    RCC_OscInitStruct.PLL.PLLM = 4;
    RCC_OscInitStruct.PLL.PLLN = 180;
    RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
    RCC_OscInitStruct.PLL.PLLQ = 2;
    RCC_OscInitStruct.PLL.PLLR = 2;

    if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
    {
        Error_Handler();
    }
    if (HAL_PWREx_EnableOverDrive() != HAL_OK)
    {
        Error_Handler();
    }

    RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK |
                                  RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
    RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
    RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
    RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

    if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
    {
        Error_Handler();
    }
}

/* UART4 initialization --------------------------------------------------------*/
static void MX_UART4_Init(void)
{
    huart4.Instance = UART4;
    huart4.Init.BaudRate = EC25_UART_BAUDRATE;
    huart4.Init.WordLength = UART_WORDLENGTH_8B;
    huart4.Init.StopBits = UART_STOPBITS_1;
    huart4.Init.Parity = UART_PARITY_NONE;
    huart4.Init.Mode = UART_MODE_TX_RX;
    huart4.Init.HwFlowCtl = UART_HWCONTROL_NONE;
    huart4.Init.OverSampling = UART_OVERSAMPLING_16;

    if (HAL_UART_Init(&huart4) != HAL_OK)
    {
        Error_Handler();
    }
}

/* GPIO initialization ---------------------------------------------------------*/
static void MX_GPIO_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    __HAL_RCC_GPIOC_CLK_ENABLE();

    /* Safe state: PC1 HIGH disables EC25 VBAT rail through Q2/U13; other
       control transistors are off; PC8 user LED is off. */
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_1, GPIO_PIN_SET);
    HAL_GPIO_WritePin(GPIOC,
                      GPIO_PIN_0 | GPIO_PIN_2 | GPIO_PIN_3 |
                      GPIO_PIN_4 | GPIO_PIN_5 | GPIO_PIN_8,
                      GPIO_PIN_RESET);

    GPIO_InitStruct.Pin = GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_2 |
                          GPIO_PIN_3 | GPIO_PIN_4 | GPIO_PIN_5 |
                          GPIO_PIN_8;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);
}

void Error_Handler(void)
{
    __disable_irq();
    while (1)
    {
    }
}

#ifdef USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line)
{
    (void)file;
    (void)line;
}
#endif
