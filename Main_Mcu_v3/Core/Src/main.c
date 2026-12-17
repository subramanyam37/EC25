/*
 * Integrated STM32F446 + Quectel EC25-E MQTT + ODrive Pro CANSimple test.
 * Derived from the user's supplied EC25 MQTT connection test and ODrive
 * motor-control reference sources.
 *
 * Bench-only initial behavior:
 * - MQTT client 0 connects and subscribes to EC25_MQTT_TEST_TOPIC.
 * - Command topic accepts an integer velocity payload from -25 to +25 RPS.
 * - Positive values are forward, negative values are reverse, zero is STOP.
 * - The last accepted speed is latched and re-sent over CAN every 1000 ms.
 * - ec25_mqtt_motor_local_enable defaults to 0 and must be deliberately
 *   enabled in Keil Watch for a supervised bench trial.
 * - Latest MQTT speed command wins: e.g. +12, 0, -8 RPS.
 * - A newly accepted speed is sent immediately over CAN2, then retransmitted
 *   every 1000 ms until a new command arrives.
 * - The EC25 targets ODrive telemetry and an incrementing MQTT heartbeat every 100 ms (10 Hz).
 *   on EC25_MQTT_TELEMETRY_TOPIC.
 * - There is no command-refresh/run-lease timeout. MQTT loss, stale ODrive
 *   heartbeat, axis fault/state loss, or local gate removal still causes STOP.
 *
 * PUBLIC BROKER WARNING: broker.emqx.io:1883 is an unauthenticated shared
 * plaintext test broker. This code is for supervised bench validation only.
 * Do not use it to control a mower in the field. Use private authenticated
 * TLS MQTT plus a hardwired physical E-stop and hardware local-enable chain.
 * Keep the blade/implement disabled and the motor mechanically safe during
 * testing. The Watch arming variable below is NOT a physical E-stop.
 *
 * CAN2: node 1, standard 11-bit CANSimple, 250 kbit/s based on PCLK1=45 MHz,
 * prescaler 12, BS1=11TQ, BS2=3TQ, Sync=1TQ.
 */
	/* USER CODE BEGIN Header */
	/**
		******************************************************************************
		* @file           : main.c
		* @brief          : Main program body
		******************************************************************************
		* @attention
		*
		* Copyright (c) 2026 STMicroelectronics.
		* All rights reserved.
		*
		* This software is licensed under terms that can be found in the LICENSE file
		* in the root directory of this software component.
		* If no LICENSE file comes with this software, it is provided AS-IS.
		*
		******************************************************************************
		*/
	/* USER CODE END Header */
	/* Includes ------------------------------------------------------------------*/
	#include "main.h"
#include <stdint.h>
#include <stddef.h>
#include <stdlib.h>
#include <string.h>
#include <stdio.h>

	/* Private includes ----------------------------------------------------------*/
	/* USER CODE BEGIN Includes */

	/* USER CODE END Includes */

	/* Private typedef -----------------------------------------------------------*/
	/* USER CODE BEGIN PTD */

	/* USER CODE END PTD */

	/* Private define ------------------------------------------------------------*/
	/* USER CODE BEGIN PD */

	/* USER CODE END PD */

	/* Private macro -------------------------------------------------------------*/
	/* USER CODE BEGIN PM */

	/* USER CODE END PM */

	/* Private variables ---------------------------------------------------------*/
	CAN_HandleTypeDef hcan1;
	CAN_HandleTypeDef hcan2;

	I2C_HandleTypeDef hi2c1;

	SPI_HandleTypeDef hspi1;

	TIM_HandleTypeDef htim14;

	UART_HandleTypeDef huart4;
	UART_HandleTypeDef huart5;
	DMA_HandleTypeDef hdma_uart4_rx;
	DMA_HandleTypeDef hdma_uart4_tx;
	DMA_HandleTypeDef hdma_uart5_tx;
IWDG_HandleTypeDef hiwdg;
DMA_HandleTypeDef hdma_spi1_rx;
DMA_HandleTypeDef hdma_spi1_tx;

	/* USER CODE BEGIN PV */
	/* Joystick variables - AA LEVER SHEAR SPEED MODE POT_ANGLE HEARTBEAT FF */
	volatile uint8_t direction = 0;
	volatile uint8_t shear = 0;
	volatile uint8_t speed = 0;
	volatile uint8_t mode = 0;
	volatile uint8_t heartbeat = 0;

/* Joystick steering potentiometer angle: 0..180 degrees, 90=center. */
volatile uint8_t joystick_pot_angle = 90U;

	/* TAB input variables - updated only by BB ... EE packets */
	volatile uint8_t tab_direction = 0;
	volatile uint8_t tab_steering_position = 90;
	volatile uint8_t tab_cutter_switch = 0;
	volatile uint8_t tab_speed = 0;
	volatile uint8_t tab_steering_mode = 1;
	volatile uint8_t tab_cruise_control = 1;
	volatile uint8_t tab_estop = 1;

	/* TAB cruise control / E-STOP state */
	volatile uint8_t tab_cruise_active = 0;
	volatile uint8_t tab_cruise_direction = 0;
	volatile uint8_t tab_estop_latched = 0;
	volatile uint8_t tab_estop_release_required = 0;

	#define TAB_TIMEOUT_MS        500U
	#define TAB_MAX_SPEED        80.0f

	/* Reception status */
	volatile uint8_t control_source = 0;       /* 0 = none, 1 = joystick, 2 = tab */
	volatile uint32_t last_joystick_packet_time = 0;
	volatile uint32_t last_tab_packet_time = 0;
	volatile uint32_t joystick_packet_count = 0;
	volatile uint32_t tab_packet_count = 0;

	uint8_t count = 0;

	uint8_t datacheck = 0;
	CAN_RxHeaderTypeDef RxHeader;
	uint8_t RxData[8];

	float BASE_SPEED = 0.0f;
	float TURN_SPEED_L = 0.0f;
	float TURN_SPEED_R = 0.0f;

	volatile uint32_t last_uart_time = 0;

	int8_t UART_STATE_stat;
	volatile int8_t SPEED_WATCH_L, SPEED_WATCH_R;

	uint16_t RAW_ID;
	uint8_t NODE_ID;
	uint8_t CMD_ID;
	uint8_t Node_Id[11];
	volatile uint8_t Axis_State[11] = {0};

	uint8_t rx_buffer[1];
	uint8_t find = 0;
	volatile uint8_t Stopped = 0;

	/* Drive axis supervision */
	volatile uint8_t Drive_Ready = 1;
	volatile uint8_t Bluetooth_Ready = 1;
	volatile uint8_t drive_axes_ready = 1;
	volatile uint8_t temperature_ready = 1;

	/* Temperature monitoring */
	#define TEMPERATURE_CMD        0x15U
	#define TEMPERATURE_LIMIT_C    90.0f
	volatile float FET_Temperature[6] = {0.0f};

	/* ODrive velocity estimate.
	 * Index matches ODrive node ID:
	 * Velocity_Estimate[1] -> Node 1 ... Velocity_Estimate[5] -> Node 5.
	 * Updated only from received ODrive encoder-estimate CAN frames (0x09).
	 */
	volatile float Velocity_Estimate[6] = {0.0f};
	/* Position component of ODrive CANSimple Get_Encoder_Estimates (turns). */
	volatile float Encoder_Position_Estimate[6] = {0.0f};
	volatile uint8_t Encoder_Estimate_Valid[6] = {0U};
	volatile uint8_t Velocity_Estimate_Valid[6] = {0U};
	volatile uint32_t Encoder_Estimate_LastUpdateTick[6] = {0U};

	/* ODrive measured q-axis current (Iq).
	 * Index matches ODrive node ID:
	 * Iq_Measured[1] -> Node 1 ... Iq_Measured[5] -> Node 5.
	 * Updated only from received ODrive Get_Iq CAN frames (0x14).
	 * Unit: A.
	 */
	volatile float Iq_Measured[6] = {0.0f};

	/* -------------------------------------------------------------------------
	 * Battery BMS indication
	 *
	 * BMS CAN response:
	 *   Standard CAN ID 0x100
	 *   BYTE0~1 = total voltage, high byte first, unit 10mV
	 *   BYTE2~3 = signed current, high byte first, unit 10mA
	 *
	 * The working BMS code uses:
	 *     voltage = (RxData[0] << 8) | RxData[1];
	 *     Battery_Voltage = voltage / 100.0f;
	 *
	 * BMS is connected to CAN2.
	 * ------------------------------------------------------------------------- */
	#define BATTERY_BMS_CAN_ID           0x100U
	#define BATTERY_BMS_REQUEST_BYTE     0x5AU
	#define BATTERY_UPDATE_INTERVAL_MS   100U
	#define BATTERY_FULL_VOLTAGE         54.6f
	#define BATTERY_EMPTY_VOLTAGE        42.0f

	volatile float Battery_Voltage = 0.0f;
	volatile float Battery_Current = 0.0f;
	volatile float Battery_Remaining_Capacity = 0.0f;   /* mAh */
	volatile float Battery_RSOC = 0.0f;                   /* % */
	volatile uint8_t Battery_Percentage = 0U;             /* same as BMS RSOC */

	/* BMS NTC temperatures in degrees Celsius. */
	volatile float Battery_NTC1_Temperature = 0.0f;
	volatile float Battery_NTC2_Temperature = 0.0f;
	volatile float Battery_NTC3_Temperature = 0.0f;
	volatile float Battery_NTC4_Temperature = 0.0f;
	volatile float Battery_NTC5_Temperature = 0.0f;
	volatile float Battery_NTC6_Temperature = 0.0f;

	volatile uint8_t Battery_Data_Valid = 0U;
	static uint32_t Battery_Last_Request_Tick = 0U;
	static uint8_t Battery_Request_Index = 0U;

	/* -------------------------------------------------------------------------
	 * TAB telemetry
	 *
	 * Outgoing telemetry is sent on UART5 only while TAB control is active
	 * (control_source == 2). It uses its own frame markers so it is not
	 * confused with the incoming TAB (BB ... EE) or joystick (AA ... FF)
	 * packets.
	 *
	 * Frame format (18 bytes total):
	 *   Byte 0      : 0xCC start
	 *   Byte 1      : 0x01 telemetry packet type
	 *   Byte 2..3   : Battery voltage, uint16, 0.01 V/bit, big-endian
	 *   Byte 4..5   : Battery current, int16, 0.01 A/bit, big-endian
	 *   Byte 6      : Battery SOC, uint8, percent
	 *   Byte 7..11  : FET temperatures Nodes 1..5, integer degrees C
	 *   Byte 12..16 : Absolute velocity magnitudes Nodes 1..5, uint8 integer part,
	 *                 1 byte per node; fractional part and sign discarded.
	 *                 Example: +100 and -100 both transmit as 100 (0x64).
	 *   Byte 17     : 0xDD end
	 *
	 * Velocity magnitude byte range is 0..255, encoded as unsigned 8-bit.
	 * EE / FF are NOT appended to this frame. The TAB parser must read the
	 * fixed 18-byte frame; binary payload bytes may themselves equal 0xDD.
	 * ------------------------------------------------------------------------- */
	#define TAB_TELEMETRY_START        0xCCU
	#define TAB_TELEMETRY_TYPE         0x01U
	#define TAB_TELEMETRY_END          0xDDU
	#define TAB_TELEMETRY_INTERVAL_MS  100U
	#define TAB_TELEMETRY_FRAME_SIZE   18U
	
	uint8_t TAB_txData[TAB_TELEMETRY_FRAME_SIZE];
	uint16_t voltage_raw;
	int16_t current_raw;
	int32_t scaled_current;
	uint8_t i;
	int32_t temperature_integer;
	int32_t velocity_integer;
	float velocity_magnitude;
	HAL_StatusTypeDef uart_status;

	static uint32_t TAB_Telemetry_Last_Tick = 0U;

	volatile uint8_t TEMPERATURE_ERROR = 0;
	static uint8_t Temperature_Request_Index = 1;

	static uint8_t Recovery_Active = 0;
	static uint32_t Recovery_Tick = 0;

	/* Joystick heartbeat supervision */
	volatile uint8_t last_heartbeat = 0;
	volatile uint8_t heartbeat_received = 0;
	volatile uint32_t last_heartbeat_change_time = 0;

	/* Command data */
	uint8_t data[5];
	uint8_t joystick_data[6] = {0};
	uint8_t tab_data[7] = {0};
	uint8_t last_shear = 0;

	/* Diagnostics */
	volatile uint32_t count_check_stop = 0;
	volatile uint32_t count_direction_stop = 0;
	volatile uint32_t count_uart_stop = 0;
	volatile uint32_t count_main_stop = 0;

	/*
	 * Stop/refresh state.
	 *
	 * drive_stop_sent:
	 *   1 = wheel stop command already sent
	 *
	 * blade_stop_sent:
	 *   1 = blade stop command already sent
	 *
	 * *_command_needs_refresh:
	 *   Set when a safety stop happened. On recovery, the current
	 *   command is transmitted again exactly 3 times.
	 */
	static uint8_t drive_stop_sent = 1;
	static uint8_t blade_stop_sent = 1;
	static uint8_t drive_command_needs_refresh = 0;
	static uint8_t blade_command_needs_refresh = 0;

	/* Configuration -------------------------------------------------------------*/
#define EC25_UART_BAUDRATE                 115200U
#define EC25_UART_TX_TIMEOUT_MS            1000U
#define EC25_AT_TIMEOUT_MS                 3000U
#define EC25_SIM_CHECK_TIMEOUT_MS           5000U
#define EC25_REG_QUERY_TIMEOUT_MS           3000U
#define EC25_DIAGNOSTIC_TIMEOUT_MS          5000U

/* PDP context settings for the Vi India SIM. Vi's official APN guidance
   lists "www" for Android/Windows data devices. Change only if the SIM
   operator/account supplies a different APN. */
#define EC25_PDP_CONTEXT_ID                 1U
#define EC25_PDP_CONTEXT_TYPE_IPV4          1U
#define EC25_PDP_APN                        "www"
#define EC25_PDP_USERNAME                   ""
#define EC25_PDP_PASSWORD                   ""
#define EC25_PDP_AUTH_NONE                  0U
#define EC25_PDP_ACTIVATE_TIMEOUT_MS        180000U /* Quectel: up to 150 s */
#define EC25_PDP_DEACTIVATE_TIMEOUT_MS      45000U  /* Quectel: up to 40 s */
#define EC25_PDP_CONFIG_COMMAND             "AT+QICSGP=1,1,\"" EC25_PDP_APN "\",\"\",\"\",0\r\n"

/* MQTT broker endpoint. Change this host and TCP port to your selected broker.
   This example remains the previous public broker for connectivity testing. */
#define EC25_MQTT_BROKER_HOST                "broker.emqx.io"
#define EC25_MQTT_BROKER_PORT                1883U
#define EC25_MQTT_USERNAME                   ""
#define EC25_MQTT_PASSWORD                   ""

/* DNS and TCP checks must target the same broker endpoint as MQTT itself. */
#define EC25_DNS_TEST_HOSTNAME               EC25_MQTT_BROKER_HOST
#define EC25_DNS_QUERY_TIMEOUT_MS            65000U /* Quectel specifies up to 60 s */
#define EC25_TCP_TEST_HOSTNAME               EC25_MQTT_BROKER_HOST
#define EC25_TCP_TEST_REMOTE_PORT            EC25_MQTT_BROKER_PORT
#define EC25_TCP_CONNECT_ID                  0U
#define EC25_TCP_OPEN_URC_TIMEOUT_MS         150000U /* Quectel maximum */
#define EC25_TCP_CLOSE_TIMEOUT_MS            15000U

/* MQTT client/session settings. Client ID must be unique for every client. */
#define EC25_MQTT_CLIENT_INDEX                0U
/* Change the suffix if another device/test is using the same public broker ID. */
#define EC25_MQTT_CLIENT_ID                   "EC25_STM32F446_TEST_7A3C91"
#define EC25_MQTT_TEST_TOPIC                  "ec25-test/stm32f446/7A3C91/duplex"
/* PC/MQTTX subscribes to this second topic for STM32 -> PC telemetry. */
#define EC25_MQTT_TELEMETRY_TOPIC             "ec25-test/stm32f446/7A3C91/telemetry"
#define EC25_MQTT_TELEMETRY_INTERVAL_MS        100U /* 10 Hz target; actual rate is limited by modem publish completion */
#define EC25_MQTT_TELEMETRY_TIMEOUT_MS        10000U
#define EC25_MQTT_TELEMETRY_PROMPT_TIMEOUT_MS 1000U
#define EC25_MQTT_TEST_PAYLOAD                "HELLO_FROM_STM32_EC25"
#define EC25_MQTT_TEST_PUBLISH_TIMEOUT_MS     25000U
#define EC25_MQTT_TEST_RX_TIMEOUT_MS          180000U
#define EC25_MQTT_OPEN_TIMEOUT_MS             125000U /* Quectel limit: 120 s */
#define EC25_MQTT_CONN_TIMEOUT_MS             25000U  /* default ACK window: 5 s x 3 */
#define EC25_MQTT_AT_TIMEOUT_MS               5000U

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
volatile uint8_t ec25_test_stage = 0U; /* 10=prerequisites, 20=registration, 30=diagnostics, 40=LTE complete */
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

/* APN / PDP / IP allocation diagnostics. */
volatile uint8_t ec25_pdp_test_started = 0U;
volatile uint8_t ec25_pdp_test_complete = 0U;
volatile uint8_t ec25_pdp_prerequisites_passed = 0U;
volatile uint8_t ec25_qiact_before_result = EC25_CMD_NOT_RUN;
volatile uint8_t ec25_qiact_before_context_active = 0U;
volatile uint8_t ec25_qideact_result = EC25_CMD_NOT_RUN;
volatile uint8_t ec25_qicsgp_result = EC25_CMD_NOT_RUN;
volatile uint8_t ec25_qicsgp_query_result = EC25_CMD_NOT_RUN;
volatile uint8_t ec25_apn_configured = 0U;
volatile uint8_t ec25_qiact_result = EC25_CMD_NOT_RUN;
volatile uint8_t ec25_qiact_query_result = EC25_CMD_NOT_RUN;
volatile uint8_t ec25_pdp_context_state = 0U;
volatile uint8_t ec25_pdp_context_type = 0U;
volatile uint8_t ec25_pdp_context_active = 0U;
volatile uint8_t ec25_ip_address_valid = 0U;
volatile uint8_t ec25_pdp_test_passed = 0U;
volatile uint8_t ec25_run_pdp_request = 0U;
volatile uint8_t ec25_run_dns_request = 0U;
volatile uint32_t ec25_pdp_elapsed_ms = 0U;

/* DNS resolution diagnostics. */
volatile uint8_t ec25_dns_test_started = 0U;
volatile uint8_t ec25_dns_test_complete = 0U;
volatile uint8_t ec25_dns_prerequisites_passed = 0U;
volatile uint8_t ec25_dns_config_query_result = EC25_CMD_NOT_RUN;
volatile uint8_t ec25_dns_query_command_result = EC25_CMD_NOT_RUN;
volatile uint8_t ec25_dns_urc_seen = 0U;
/* 1 = firmware emitted "dnsgip"; 2 = firmware emitted legacy "dnsqip". */
volatile uint8_t ec25_dns_urc_tag = 0U;
volatile uint8_t ec25_dns_ip_valid = 0U;
volatile uint8_t ec25_dns_test_passed = 0U;
volatile uint32_t ec25_dns_elapsed_ms = 0U;
char ec25_dns_config_response[192];
char ec25_dns_query_response[192];
char ec25_dns_urc_response[256];
char ec25_dns_resolved_ip[48];

/* TCP socket test diagnostics. Result codes use EC25_CMD_* values above. */
volatile uint8_t ec25_tcp_test_started = 0U;
volatile uint8_t ec25_tcp_test_complete = 0U;
volatile uint8_t ec25_tcp_prerequisites_passed = 0U;
volatile uint8_t ec25_tcp_qioopen_command_result = EC25_CMD_NOT_RUN;
volatile uint8_t ec25_tcp_open_urc_seen = 0U;
volatile uint16_t ec25_tcp_open_error_code = 0xFFFFU;
volatile uint8_t ec25_tcp_open_passed = 0U;
volatile uint8_t ec25_tcp_qistate_result = EC25_CMD_NOT_RUN;
volatile uint8_t ec25_tcp_socket_connected = 0U;
volatile uint8_t ec25_tcp_qiclose_result = EC25_CMD_NOT_RUN;
volatile uint8_t ec25_tcp_test_passed = 0U;
volatile uint32_t ec25_tcp_open_elapsed_ms = 0U;
volatile uint8_t ec25_run_tcp_request = 0U;
char ec25_tcp_open_response[192];
char ec25_tcp_urc_response[256];
char ec25_tcp_state_response[512];
char ec25_tcp_close_response[128];

/* MQTT command-support test diagnostics. These are test commands only; no
   MQTT client is opened and no broker session is created in this stage. */
volatile uint8_t ec25_mqtt_support_test_started = 0U;
volatile uint8_t ec25_mqtt_support_test_complete = 0U;
volatile uint8_t ec25_mqtt_support_prerequisites_passed = 0U;
volatile uint8_t ec25_mqtt_qgmr_result = EC25_CMD_NOT_RUN;
volatile uint8_t ec25_mqtt_qmtcfg_test_result = EC25_CMD_NOT_RUN;
volatile uint8_t ec25_mqtt_qmtopen_test_result = EC25_CMD_NOT_RUN;
volatile uint8_t ec25_mqtt_qmtconn_test_result = EC25_CMD_NOT_RUN;
volatile uint8_t ec25_mqtt_qmtsub_test_result = EC25_CMD_NOT_RUN;
volatile uint8_t ec25_mqtt_qmtpub_test_result = EC25_CMD_NOT_RUN;
volatile uint8_t ec25_mqtt_qmtpubex_test_result = EC25_CMD_NOT_RUN;
volatile uint8_t ec25_mqtt_qmtdisc_test_result = EC25_CMD_NOT_RUN;
volatile uint8_t ec25_mqtt_qmtclose_test_result = EC25_CMD_NOT_RUN;
volatile uint8_t ec25_mqtt_core_commands_supported = 0U;
volatile uint8_t ec25_mqtt_publish_command_supported = 0U;
volatile uint8_t ec25_run_mqtt_support_request = 0U;
char ec25_mqtt_firmware_revision[128];
char ec25_mqtt_qmtcfg_response[512];
char ec25_mqtt_qmtopen_response[256];
char ec25_mqtt_qmtconn_response[256];
char ec25_mqtt_qmtsub_response[256];
char ec25_mqtt_qmtpub_response[256];
char ec25_mqtt_qmtpubex_response[256];
char ec25_mqtt_qmtdisc_response[256];
char ec25_mqtt_qmtclose_response[256];

/* Actual MQTT broker/session connection diagnostics. */
volatile uint8_t ec25_mqtt_connection_test_started = 0U;
volatile uint8_t ec25_mqtt_connection_test_complete = 0U;
volatile uint8_t ec25_mqtt_connection_prerequisites_passed = 0U;
volatile uint8_t ec25_mqtt_cfg_pdpcid_result = EC25_CMD_NOT_RUN;
volatile uint8_t ec25_mqtt_cfg_ssl_result = EC25_CMD_NOT_RUN;
volatile uint8_t ec25_mqtt_cfg_version_result = EC25_CMD_NOT_RUN;
volatile uint8_t ec25_mqtt_cfg_session_result = EC25_CMD_NOT_RUN;
volatile uint8_t ec25_mqtt_cfg_recv_mode_result = EC25_CMD_NOT_RUN;
volatile uint8_t ec25_mqtt_cfg_keepalive_result = EC25_CMD_NOT_RUN;
volatile uint8_t ec25_mqtt_open_command_result = EC25_CMD_NOT_RUN;
volatile uint8_t ec25_mqtt_open_urc_seen = 0U;
volatile int16_t ec25_mqtt_open_result_code = -999;
volatile uint8_t ec25_mqtt_network_opened = 0U;
volatile uint8_t ec25_mqtt_connect_command_result = EC25_CMD_NOT_RUN;
volatile uint8_t ec25_mqtt_connect_urc_seen = 0U;
volatile int16_t ec25_mqtt_connect_result_code = -999;
volatile int16_t ec25_mqtt_connect_return_code = -999;
volatile uint8_t ec25_mqtt_connection_state_query_result = EC25_CMD_NOT_RUN;
volatile uint8_t ec25_mqtt_connection_state = 0xFFU;
volatile uint8_t ec25_mqtt_session_connected = 0U;
volatile uint8_t ec25_mqtt_link_lost_urc_seen = 0U;
volatile uint8_t ec25_mqtt_connection_test_passed = 0U;
volatile uint8_t ec25_run_mqtt_connection_request = 0U;
char ec25_mqtt_cfg_pdpcid_response[128];
char ec25_mqtt_cfg_ssl_response[128];
char ec25_mqtt_cfg_version_response[128];
char ec25_mqtt_cfg_session_response[128];
char ec25_mqtt_cfg_recv_mode_response[128];
char ec25_mqtt_cfg_keepalive_response[128];
char ec25_mqtt_open_command_response[256];
char ec25_mqtt_open_urc_response[512];
char ec25_mqtt_connect_command_response[256];
char ec25_mqtt_connect_urc_response[512];
char ec25_mqtt_state_response[256];
char ec25_mqtt_client_id[64] = EC25_MQTT_CLIENT_ID;
char ec25_mqtt_cleanup_response[128];

volatile uint8_t ec25_mqtt_subscribe_command_result = EC25_CMD_NOT_RUN;
volatile uint8_t ec25_mqtt_subscribe_urc_seen = 0U;
volatile int16_t ec25_mqtt_subscribe_result_code = -999;
volatile int16_t ec25_mqtt_subscribe_granted_qos = -999;
volatile uint8_t ec25_mqtt_subscription_passed = 0U;
volatile uint8_t ec25_run_mqtt_publish_request = 0U;
volatile uint8_t ec25_mqtt_publish_command_result = EC25_CMD_NOT_RUN;
volatile uint8_t ec25_mqtt_publish_urc_seen = 0U;
volatile int16_t ec25_mqtt_publish_result_code = -999;
volatile uint8_t ec25_mqtt_publish_test_passed = 0U;
volatile uint8_t ec25_run_mqtt_receive_wait_request = 0U;
volatile uint8_t ec25_mqtt_receive_wait_active = 0U;
volatile uint8_t ec25_mqtt_receive_wait_complete = 0U;
volatile uint8_t ec25_mqtt_receive_urc_seen = 0U;
volatile uint8_t ec25_mqtt_receive_test_passed = 0U;
volatile uint32_t ec25_mqtt_receive_wait_elapsed_ms = 0U;
char ec25_mqtt_subscribe_command_response[256];
char ec25_mqtt_subscribe_urc_response[512];
char ec25_mqtt_publish_command_response[256];
char ec25_mqtt_publish_urc_response[512];
char ec25_mqtt_received_urc_response[512];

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
char ec25_qiact_before_response[256];
char ec25_qideact_response[128];
char ec25_qicsgp_response[256];
char ec25_qicsgp_query_response[256];
char ec25_qiact_response[256];
char ec25_qiact_query_response[256];
char ec25_pdp_ip_address[64];
char ec25_urc_capture[256];
volatile uint16_t ec25_urc_capture_length = 0U;
volatile uint32_t ec25_urc_capture_overflow_count = 0U;

/* UART interrupt receive storage. */
static uint8_t ec25_rx_byte;
static uint8_t ec25_rx_ring[EC25_RX_RING_SIZE];
static volatile uint16_t ec25_rx_head = 0U;
static volatile uint16_t ec25_rx_tail = 0U;

/* Continuous MQTT command parser and remote motor control diagnostics. */
#define EC25_MQTT_RX_LINE_SIZE              512U
#define EC25_MOTOR_NODE_ID                  1U
#define EC25_MOTOR_MAX_RPS                  25.0f /* Web slider range: -25..+25 RPS */
#define EC25_MOTOR_SETPOINT_REFRESH_MS      1000U /* Repeat the latched CAN setpoint every 1 second */

/* Internal command states. Pending speed is carried separately as a float. */
#define EC25_MOTOR_CMD_NONE                 0U
#define EC25_MOTOR_CMD_FORWARD              1U
#define EC25_MOTOR_CMD_REVERSE              2U
#define EC25_MOTOR_CMD_STOP                 3U
#define EC25_MOTOR_CMD_PENDING_SPEED        4U

/*
 * Safety gate: leave disabled while using broker.emqx.io (shared, plaintext).
 * Enable only after changing to a private authenticated TLS broker and
 * verifying a hardwired emergency stop and local hardware enable interlock.
 */
#define EC25_MOTOR_REMOTE_START_ENABLE       1U /* Keep disabled on shared public/plaintext broker. */

static char ec25_mqtt_rx_line[EC25_MQTT_RX_LINE_SIZE];
static uint16_t ec25_mqtt_rx_line_length = 0U;
volatile uint32_t ec25_mqtt_rx_line_count = 0U;
volatile uint32_t ec25_mqtt_rx_line_overflow_count = 0U;
volatile uint32_t ec25_mqtt_motor_command_rx_count = 0U;
volatile uint32_t ec25_mqtt_motor_invalid_command_count = 0U;
volatile uint8_t ec25_mqtt_motor_command_pending = EC25_MOTOR_CMD_NONE;
volatile float ec25_mqtt_motor_pending_target_rps = 0.0f;
volatile uint8_t ec25_mqtt_motor_command_state = EC25_MOTOR_CMD_STOP; /* Persistent accepted direction */
volatile uint8_t ec25_mqtt_motor_command_last = 0U; /* 0=stop, 1=positive, 2=negative */
volatile int16_t ec25_mqtt_motor_command_last_rps = 0;
volatile uint8_t ec25_mqtt_motor_command_reject_reason = 0U;
volatile uint32_t ec25_mqtt_motor_command_reject_count = 0U;
volatile uint32_t ec25_mqtt_motor_start_count = 0U;
volatile uint32_t ec25_mqtt_motor_stop_count = 0U;
volatile uint8_t ec25_mqtt_motor_run_active = 0U;
volatile uint8_t ec25_mqtt_motor_local_enable = 0U; /* Keil Watch bench arming gate; NOT a physical E-stop. */
volatile uint8_t ec25_mqtt_motor_stop_reason = 0U;
volatile uint32_t ec25_mqtt_motor_last_command_tick = 0U;
volatile uint32_t ec25_mqtt_motor_last_setpoint_tick = 0U;
volatile uint32_t ec25_mqtt_motor_setpoint_repeat_count = 0U;
volatile float ec25_mqtt_motor_target_rps = 0.0f; /* Requested speed in RPS, range -25..+25 */
volatile float ec25_mqtt_motor_last_velocity_command = 0.0f;

/* Periodic STM32 -> MQTT telemetry. State machine values: 0 idle, 1 wait prompt,
   2 wait for modem OK, 3 wait for +QMTPUB result URC. */
#define EC25_MQTT_TELEMETRY_PUB_IDLE          0U
#define EC25_MQTT_TELEMETRY_PUB_WAIT_PROMPT   1U
#define EC25_MQTT_TELEMETRY_PUB_WAIT_OK       2U
#define EC25_MQTT_TELEMETRY_PUB_WAIT_URC      3U
volatile uint8_t ec25_mqtt_telemetry_publish_state = EC25_MQTT_TELEMETRY_PUB_IDLE;
volatile uint8_t ec25_mqtt_telemetry_publish_command_result = EC25_CMD_NOT_RUN;
volatile uint8_t ec25_mqtt_telemetry_publish_urc_seen = 0U;
volatile int16_t ec25_mqtt_telemetry_publish_result = -999;
volatile uint32_t ec25_mqtt_telemetry_heartbeat = 0U;
volatile uint32_t ec25_mqtt_telemetry_publish_attempt_count = 0U;
volatile uint32_t ec25_mqtt_telemetry_publish_success_count = 0U;
volatile uint32_t ec25_mqtt_telemetry_publish_fail_count = 0U;
volatile uint32_t ec25_mqtt_telemetry_last_publish_tick = 0U;
volatile uint32_t ec25_mqtt_telemetry_last_success_tick = 0U;
volatile uint32_t ec25_mqtt_telemetry_last_success_interval_ms = 0U;
volatile uint32_t ec25_mqtt_telemetry_min_success_interval_ms = 0U;
volatile uint32_t ec25_mqtt_telemetry_max_success_interval_ms = 0U;
volatile uint32_t ec25_mqtt_telemetry_state_tick = 0U;
volatile uint32_t ec25_mqtt_telemetry_last_heartbeat_age_ms = 0U;
char ec25_mqtt_telemetry_payload[320];
static char ec25_mqtt_telemetry_at_command[192];

/* ODrive node-1 heartbeat supervision. */
volatile uint32_t ODrive_Error_ID[11] = {0U};
volatile uint32_t ODrive_LastHeartbeatTick[11] = {0U};
volatile uint32_t ODrive_HeartbeatCount[11] = {0U};
volatile uint32_t odrive_can2_tx_ok_count = 0U;
volatile uint32_t odrive_can2_tx_error_count = 0U;
volatile uint32_t odrive_can2_tx_mailbox_timeout_count = 0U;
volatile uint32_t odrive_can2_last_tx_can_id = 0U;
volatile uint8_t odrive_can2_last_tx_status = 0U;
volatile float odrive_node1_target_velocity_rps = 0.0f;
volatile uint8_t odrive_node1_remote_ready = 0U;
volatile uint8_t odrive_can2_configured_for_250k = 1U;


/* USER CODE END PV */

	/* Private function prototypes -----------------------------------------------*/
	void SystemClock_Config(void);
	static void MX_GPIO_Init(void);
	static void MX_DMA_Init(void);
	static void MX_CAN1_Init(void);
	static void MX_CAN2_Init(void);
	static void MX_SPI1_Init(void);
	static void MX_UART4_Init(void);
	static void MX_UART5_Init(void);
	static void MX_TIM14_Init(void);
	static void MX_I2C1_Init(void);
	/* USER CODE BEGIN PFP */
	void odrive_set_state(uint8_t axis, uint32_t state);
	void odrive_set_velocity(uint8_t axis, float vel);
	void odrive_clear_errors(uint8_t axis);
	static void odrive_set_velocity_repeat(uint8_t axis, float vel, uint8_t repeat);

	void Check_Drive_State(void);
	void Check_Bluetooth_Heartbeat(void);
	void ODrive_Request_Temperature(uint8_t axis);
	static float Tab_Speed_To_Velocity(uint8_t tab_speed_value);
	void Tab_Mower_Control(void);
static void Joystick_Pot_Steering_Control(void);
	static void Tab_Differential_Steering(float base_velocity,
																				uint8_t direction_value,
																				uint8_t steering_position,
																				float *left_velocity,
																				float *right_velocity);

	static void Battery_BMS_Request(uint16_t request_id);
	void Battery_Update(void);
	static void Send_TAB_Telemetry(void);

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
static void EC25_RunPDPContextTest(void);
static void EC25_RunDnsTest(void);
static void EC25_RunTcpTest(void);
static void EC25_RunMqttSupportTest(void);
static void EC25_RunMqttConnectionTest(void);
static void EC25_ClearMqttUrcCapture(void);
static void EC25_CopyMqttResponseSnapshot(char *destination, uint16_t destination_size);
static uint8_t EC25_ParseMqttUrcFields(const char *response, const char *tag,
                                      int16_t *values, uint8_t max_fields,
                                      uint8_t *fields_parsed);
static uint8_t EC25_WaitForMqttUrc(const char *tag, uint32_t timeout_ms,
                                  uint8_t expected_fields, int16_t *values,
                                  char *response, uint16_t response_size);
static uint8_t EC25_ParseMqttConnectionState(const char *response, uint8_t *state);
static void EC25_RunMqttPublishTest(void);
static void EC25_RunMqttReceiveWaitTest(void);
static void EC25_ClearUrcTextOnly(void);
static uint8_t EC25_WaitForTcpOpenResult(uint32_t timeout_ms);
static uint8_t EC25_ParseTcpOpenResult(const char *response, uint16_t *error_code);
static uint8_t EC25_ParseTcpStateConnected(const char *response);
static uint8_t EC25_ParseUnsignedField(const char **cursor, uint32_t *value);
static void EC25_ClearUrcCapture(void);
static uint8_t EC25_ParseDnsIPv4(const char *response, char *ip, uint16_t ip_size);
static uint8_t EC25_WaitForDnsResult(uint32_t timeout_ms);
static uint8_t EC25_ParseQIACTContext(const char *response,
                                      uint8_t wanted_context,
                                      uint8_t *context_state,
                                      uint8_t *context_type,
                                      char *ip_address,
                                      uint16_t ip_size);
static uint8_t EC25_IsValidIPAddress(const char *ip_address);
static void EC25_WaitAndService(uint32_t duration_ms);
static void EC25_ProcessMqttRxByte(uint8_t value);
static void EC25_ProcessMqttReceiveLine(const char *line);
static void EC25_ProcessRemoteMotorCommand(void);
static void EC25_RemoteMotorService(void);
static void EC25_StopRemoteMotor(uint8_t reason);
static uint8_t EC25_FormatFloat3(float value, char *destination, uint16_t destination_size);
static void EC25_MqttTelemetryHandlePrompt(void);
static void EC25_MqttTelemetryService(void);


	uint8_t Parse_UART_Byte(uint8_t byte,
												 uint8_t *joystick_data,
												 uint8_t *tab_data,
												 uint8_t *packet_type)
	{
			/*
			 * Packet formats:
			 *
			 * Joystick:
			 *   AA + 6 data bytes + FF
			 *   AA LEVER SHEAR SPEED MODE POT_ANGLE HEARTBEAT FF
			 *
			 * TAB:
			 *   BB + 7 data bytes + EE
			 *   BB DIRECTION STEERING CUTTER SPEED STEERING_MODE CRUISE ESTOP EE
			 */
			static uint8_t state = 0;
			static uint8_t index = 0;
			static uint8_t packet_type_local = 0;
			static uint8_t packet[7];

			/* state 0 = waiting for AA or BB */
			if (state == 0)
			{
					if (byte == 0xAA)
					{
							packet_type_local = 1;
							index = 0;
							state = 1;
					}
					else if (byte == 0xBB)
					{
							packet_type_local = 2;
							index = 0;
							state = 1;
					}

					return 0;
			}

			/* state 1 = collecting payload */
			if (state == 1)
			{
					packet[index++] = byte;

					if ((packet_type_local == 1 && index >= 6) ||
							(packet_type_local == 2 && index >= 7))
					{
							state = 2;
					}

					return 0;
			}

			/* state 2 = waiting for packet-specific end byte */
			if (state == 2)
			{
					if ((packet_type_local == 1 && byte == 0xFF))
					{
							uint8_t i;

							for (i = 0; i < 6; i++)
							{
									joystick_data[i] = packet[i];
							}

							*packet_type = 1;

							state = 0;
							index = 0;
							packet_type_local = 0;
							return 1;
					}

					if ((packet_type_local == 2 && byte == 0xEE))
					{
							uint8_t i;

							for (i = 0; i < 7; i++)
							{
									tab_data[i] = packet[i];
							}

							*packet_type = 2;

							state = 0;
							index = 0;
							packet_type_local = 0;
							return 1;
					}

					/* Invalid end byte: reset and wait for a new packet. */
					state = 0;
					index = 0;
					packet_type_local = 0;
					return 0;
			}

			/* Safety reset for unexpected state */
			state = 0;
			index = 0;
			packet_type_local = 0;
			return 0;
	}

	void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
	{
			if (huart->Instance == UART4)
			{
				uint16_t next_head;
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
					ec25_uart_rx_restart_pending = 0U;
				}
				else
				{
					ec25_uart_rx_active = 0U;
					ec25_uart_rx_restart_pending = 1U;
					ec25_uart_rx_rearm_error_count++;
				}
				return;
			}

			if (huart->Instance == UART5)
			{
					uint8_t received_byte = rx_buffer[0];
					uint8_t packet_type = 0;

					if (Parse_UART_Byte(received_byte,
															joystick_data,
															tab_data,
															&packet_type))
					{
							if (packet_type == 1)
							{
									/* =====================================================
									 * JOYSTICK PACKET: AA ... FF
									 *
									 * packet[0] = 0xAA
									 * packet[1] = lever
									 * packet[2] = shear
									 * packet[3] = speed
									 * packet[4] = potentiometer steering angle
									 * packet[5] = heartbeat
									 * packet[6] = 0xFF
									 * ===================================================== */
									direction = joystick_data[0];
									shear     = joystick_data[1];
									speed     = joystick_data[2];
									mode      = joystick_data[3];
									joystick_pot_angle = joystick_data[4];
									/* Center deadband: 80..100 degrees is treated as 90. */
									if ((joystick_pot_angle >= 80U) && (joystick_pot_angle <= 100U))
									{
										joystick_pot_angle = 90U;
									}
									else if (joystick_pot_angle > 180U)
									{
										/* Invalid angle defaults to straight ahead. */
										joystick_pot_angle = 90U;
									}
									heartbeat = joystick_data[5];

									last_uart_time = HAL_GetTick();
									last_joystick_packet_time = last_uart_time;
									joystick_packet_count++;

									if (control_source != 1U)
									{
											drive_command_needs_refresh = 1U;
											blade_command_needs_refresh = 1U;
									}

									control_source = 1;

									/* Existing joystick heartbeat supervision */
									if (!heartbeat_received)
									{
											heartbeat_received = 1;
											last_heartbeat = heartbeat;
											last_heartbeat_change_time = HAL_GetTick();
											Bluetooth_Ready = 1;
									}
									else if (heartbeat != last_heartbeat)
									{
											last_heartbeat = heartbeat;
											last_heartbeat_change_time = HAL_GetTick();
											Bluetooth_Ready = 1;
									}

									/* Valid range protection for the existing joystick data */
									if (direction > 4)
											direction = 0;

									if (shear > 3)
											shear = 2;

									if (speed > 3)
											speed = 0;

									if (mode > 3)
											mode = 0;
							}
							else if (packet_type == 2)
							{
									/* =====================================================
									 * TAB PACKET: BB ... EE
									 *
									 * BB
									 *   [0] Direction       : 0=STOP, 1=UP, 2=DOWN,
									 *                           3=LEFT, 4=RIGHT
									 *   [1] Steering pos    : 0-180, 90=center
									 *   [2] Cutter switch   : 0=OFF, 1=ON
									 *   [3] Speed           : 0-9
									 *   [4] Steering mode   : 1=SKID, 2=DIFFERENTIAL
									 *   [5] Cruise control  : 1=OFF, 2=ON
									 *   [6] ESTOP request   : 1=NORMAL, 2=ESTOP
									 * EE
									 *
									 * Reception only for now. These values are NOT fed into
									 * the existing motor-control logic yet.
									 * ===================================================== */
									tab_direction        = tab_data[0];
									tab_steering_position = tab_data[1];
									tab_cutter_switch    = tab_data[2];
									tab_speed            = tab_data[3];
									tab_steering_mode    = tab_data[4];
									tab_cruise_control   = tab_data[5];
									tab_estop            = tab_data[6];

									last_tab_packet_time = HAL_GetTick();
									tab_packet_count++;

									if (control_source != 2U)
									{
											drive_command_needs_refresh = 1U;
											blade_command_needs_refresh = 1U;
									}

									control_source = 2;
							}
					}

					/* Continue receiving one byte at a time. */
					HAL_UART_Receive_IT(&huart5, rx_buffer, 1);
			}
	}

	/* -------------------------------------------------------------------------
	 * Battery BMS indication
	 * ------------------------------------------------------------------------- */
	void Battery_Update(void)
	{
			uint32_t now;

			now = HAL_GetTick();

			/*
			 * Read one BMS data group at a time.
			 * Four request IDs are cycled so the existing mower main loop is
			 * not blocked by the BMS communication.
			 *
			 * 0x100 -> Voltage + Current + Remaining Capacity
			 * 0x101 -> Full Capacity + Cycle Count + RSOC
			 * 0x105 -> NTC1 + NTC2 + NTC3
			 * 0x106 -> NTC4 + NTC5 + NTC6
			 */
			if ((now - Battery_Last_Request_Tick) >= 25U)
			{
					Battery_Last_Request_Tick = now;

					switch (Battery_Request_Index)
					{
							case 0U:
									Battery_BMS_Request(0x100U);
									break;

							case 1U:
									Battery_BMS_Request(0x101U);
									break;

							case 2U:
									Battery_BMS_Request(0x105U);
									break;

							case 3U:
									Battery_BMS_Request(0x106U);
									break;

							default:
									Battery_Request_Index = 0U;
									Battery_BMS_Request(0x100U);
									break;
					}

					Battery_Request_Index++;

					if (Battery_Request_Index >= 4U)
					{
							Battery_Request_Index = 0U;
					}
			}

			/*
			 * Battery percentage is now the BMS-reported RSOC, rather than a
			 * voltage-based estimate.
			 */
			if (Battery_RSOC <= 0.0f)
			{
					Battery_Percentage = 0U;
			}
			else if (Battery_RSOC >= 100.0f)
			{
					Battery_Percentage = 100U;
			}
			else
			{
					Battery_Percentage = (uint8_t)(Battery_RSOC + 0.5f);
			}
	}

	/* -------------------------------------------------------------------------
	 * Request one BMS data group.
	 *
	 * The BMS document specifies that the host sends the corresponding CAN ID
	 * and that 0x5A is the recommended request byte.
	 * ------------------------------------------------------------------------- */
	static void Battery_BMS_Request(uint16_t request_id)
	{
			CAN_TxHeaderTypeDef txHeader;
			uint8_t txData[8] = {0};
			uint32_t txMailbox;

			txHeader.StdId = request_id;
			txHeader.ExtId = 0U;
			txHeader.IDE = CAN_ID_STD;
			txHeader.RTR = CAN_RTR_DATA;
			txHeader.DLC = 8U;
			txHeader.TransmitGlobalTime = DISABLE;

			txData[0] = BATTERY_BMS_REQUEST_BYTE;

			if (HAL_CAN_GetTxMailboxesFreeLevel(&hcan2) == 0U)
			{
					return;
			}

			HAL_CAN_AddTxMessage(&hcan2,
													 &txHeader,
													 txData,
													 &txMailbox);
	}

	/* -------------------------------------------------------------------------
	 * Send battery voltage/current/SOC, all five ODrive FET temperatures,
	 * and the integer part of all five ODrive velocity estimates over UART5.
	 *
	 * Telemetry frame (18 bytes):
	 *   Byte 0       : 0xCC start
	 *   Byte 1       : 0x01 telemetry type
	 *   Byte 2..3    : Battery voltage, uint16, 0.01 V/bit, big-endian
	 *   Byte 4..5    : Battery current, int16, 0.01 A/bit, big-endian
	 *   Byte 6       : Battery SOC, uint8, percent
	 *   Byte 7..11   : ODrive Nodes 1..5 FET temperature, integer degC
	 *   Byte 12..16  : ODrive Nodes 1..5 absolute velocity magnitude, uint8 integer,
	 *                  1 byte per node; sign/direction is ignored
	 *   Byte 17      : 0xDD end
	 *
	 * Velocity fractional parts and signs are discarded. Values are clamped
	 * to 0..255. Example: +100 and -100 both transmit as the single byte 0x64.
	 *
	 * This function is called from the main loop, not from an interrupt.
	 * ------------------------------------------------------------------------- */
	static void Send_TAB_Telemetry(void)
	{
		/* Battery voltage: 0.01 V/bit. */
		if (Battery_Voltage <= 0.0f)
		{
			voltage_raw = 0U;
		}
		else if (Battery_Voltage >= 655.35f)
		{
			voltage_raw = 65535U;
		}
		else
		{
			voltage_raw = (uint16_t)(Battery_Voltage * 100.0f + 0.5f);
		}

		/* Battery current: 0.01 A/bit, signed int16. */
		scaled_current = (int32_t)(Battery_Current * 100.0f);
		if (scaled_current > 32767)
		{
			scaled_current = 32767;
		}
		if (scaled_current < -32768)
		{
			scaled_current = -32768;
		}
		current_raw = (int16_t)scaled_current;

		TAB_txData[0] = TAB_TELEMETRY_START;
		TAB_txData[1] = TAB_TELEMETRY_TYPE;

		/* Big-endian battery voltage. */
		TAB_txData[2] = (uint8_t)(voltage_raw >> 8);
		TAB_txData[3] = (uint8_t)(voltage_raw & 0xFFU);

		/* Big-endian signed battery current. */
		TAB_txData[4] = (uint8_t)(((uint16_t)current_raw) >> 8);
		TAB_txData[5] = (uint8_t)(((uint16_t)current_raw) & 0xFFU);

		/* BMS-reported SOC. */
		TAB_txData[6] = Battery_Percentage;

		/* FET temperatures are sent as integer degrees Celsius. */
		for (i = 0U; i < 5U; i++)
		{
			temperature_integer = (int32_t)FET_Temperature[i + 1U];

			if (temperature_integer < 0)
			{
				temperature_integer = 0;
			}
			else if (temperature_integer > 255)
			{
				temperature_integer = 255;
			}

			TAB_txData[7U + i] = (uint8_t)temperature_integer;
		}

		/*
		 * Send only the integer magnitude of each velocity estimate in one byte.
		 * Direction/sign is intentionally ignored: +10 and -10 both become 10.
		 * The TAB should decode these bytes as unsigned values (0..255).
		 * Node 1 starts at byte 12; one byte is used per node.
		 */
		for (i = 0U; i < 5U; i++)
		{
			velocity_magnitude = Velocity_Estimate[i + 1U];

			/* Absolute value: discard direction information. */
			if (velocity_magnitude < 0.0f)
			{
				velocity_magnitude = -velocity_magnitude;
			}

			/* Clamp to a single unsigned byte, then discard fractional part. */
			if (velocity_magnitude >= 255.0f)
			{
				velocity_integer = 255;
			}
			else
			{
				/* C conversion truncates toward zero, dropping decimals. */
				velocity_integer = (int32_t)velocity_magnitude;
			}

			TAB_txData[12U + i] = (uint8_t)velocity_integer;
		}

		TAB_txData[17] = TAB_TELEMETRY_END;

		/* UART5 is the same 115200-baud link used for TAB packets. */
		uart_status = HAL_UART_Transmit(&huart5, TAB_txData, TAB_TELEMETRY_FRAME_SIZE, 10U);
		(void)uart_status;
	}

	void odrive_set_state(uint8_t axis, uint32_t state)
	{
			CAN_TxHeaderTypeDef txHeader;
			uint8_t txData[8] = {0};
			uint32_t txMailbox;
			uint32_t start_tick;

			txHeader.StdId = (axis << 5) | 0x07;
			txHeader.IDE = CAN_ID_STD;
			txHeader.RTR = CAN_RTR_DATA;
			txHeader.DLC = 8;

			memcpy(txData, &state, 4);

			/* Wait briefly for a free bxCAN TX mailbox. */
			start_tick = HAL_GetTick();
			while (HAL_CAN_GetTxMailboxesFreeLevel(&hcan2) == 0U)
			{
					if ((HAL_GetTick() - start_tick) > 10U)
					{
							return;
					}
			}

			HAL_CAN_AddTxMessage(&hcan2, &txHeader, txData, &txMailbox);
	}

	void odrive_clear_errors(uint8_t axis)
	{
			CAN_TxHeaderTypeDef txHeader;
			uint8_t txData[8] = {0};
			uint32_t txMailbox;
			uint32_t start_tick;

			txHeader.StdId = (axis << 5) | 0x18;
			txHeader.IDE = CAN_ID_STD;
			txHeader.RTR = CAN_RTR_DATA;
			txHeader.DLC = 8;

			/* Wait briefly for a free bxCAN TX mailbox. */
			start_tick = HAL_GetTick();
			while (HAL_CAN_GetTxMailboxesFreeLevel(&hcan2) == 0U)
			{
					if ((HAL_GetTick() - start_tick) > 10U)
					{
							return;
					}
			}

			HAL_CAN_AddTxMessage(&hcan2, &txHeader, txData, &txMailbox);
	}

	void odrive_set_velocity(uint8_t axis, float vel)
	{
			CAN_TxHeaderTypeDef txHeader;
			uint8_t txData[8] = {0};
			uint32_t txMailbox;
			uint32_t start_tick;

			txHeader.StdId = (axis << 5) | 0x0D;
			txHeader.IDE = CAN_ID_STD;
			txHeader.RTR = CAN_RTR_DATA;
			txHeader.DLC = 8;
			txHeader.TransmitGlobalTime = DISABLE;

			memcpy(&txData[0], &vel, sizeof(float));

			{
					float torque_ff = 0.0f;
					memcpy(&txData[4], &torque_ff, sizeof(float));
			}

			/*
			 * Wait for a free CAN TX mailbox instead of
			 * silently dropping the command.
			 */
			start_tick = HAL_GetTick();

			while (HAL_CAN_GetTxMailboxesFreeLevel(&hcan2) == 0)
			{
					if ((HAL_GetTick() - start_tick) > 10U)
					{
							odrive_can2_tx_mailbox_timeout_count++;
							odrive_can2_last_tx_status = 0xFFU;
							return;
					}
			}

			odrive_can2_last_tx_can_id = txHeader.StdId;
			if (axis == EC25_MOTOR_NODE_ID)
			{
				odrive_node1_target_velocity_rps = vel;
			}
			odrive_can2_last_tx_status = (uint8_t)HAL_CAN_AddTxMessage(&hcan2, &txHeader, txData, &txMailbox);
			if (odrive_can2_last_tx_status == (uint8_t)HAL_OK)
			{
				odrive_can2_tx_ok_count++;
			}
			else
			{
				odrive_can2_tx_error_count++;
			}
	}

	static void odrive_set_velocity_repeat(uint8_t axis, float vel, uint8_t repeat)
	{
			uint8_t i;

			for (i = 0; i < repeat; i++)
			{
					odrive_set_velocity(axis, vel);
			}
	}

	/* ---------- Rover drive commands: axes 1 and 2 only ---------- */

	static void Forward_3x(void)
	{
			odrive_set_velocity_repeat(1, BASE_SPEED, 3);
			odrive_set_velocity_repeat(2, BASE_SPEED, 3);

			SPEED_WATCH_L = (int8_t)BASE_SPEED;
			SPEED_WATCH_R = (int8_t)BASE_SPEED;

			drive_stop_sent = 0;
			drive_command_needs_refresh = 0;
	}

	static void Backward_3x(void)
	{
			odrive_set_velocity_repeat(1, -BASE_SPEED, 3);
			odrive_set_velocity_repeat(2, -BASE_SPEED, 3);

			SPEED_WATCH_L = (int8_t)(-BASE_SPEED);
			SPEED_WATCH_R = (int8_t)(-BASE_SPEED);

			drive_stop_sent = 0;
			drive_command_needs_refresh = 0;
	}

	static void Left_3x(int8_t Left_W, int8_t Right_W)
	{
			odrive_set_velocity_repeat(1, Left_W, 3);
			odrive_set_velocity_repeat(2, Right_W, 3);

			SPEED_WATCH_L = Left_W;
			SPEED_WATCH_R = Right_W;

			drive_stop_sent = 0;
			drive_command_needs_refresh = 0;
	}

	static void Right_3x(int8_t Left_W, int8_t Right_W)
	{
			odrive_set_velocity_repeat(1, Left_W, 3);
			odrive_set_velocity_repeat(2, Right_W, 3);

			SPEED_WATCH_L = Left_W;
			SPEED_WATCH_R = Right_W;

			drive_stop_sent = 0;
			drive_command_needs_refresh = 0;
	}

	static void Stop_Drive_3x(void)
	{
			if (drive_stop_sent)
					return;

			odrive_set_velocity_repeat(1, 0.0f, 3);
			odrive_set_velocity_repeat(2, 0.0f, 3);

			SPEED_WATCH_L = 0;
			SPEED_WATCH_R = 0;

			drive_stop_sent = 1;
	}

	static void Stop_Blade_3x(void)
	{
			if (blade_stop_sent)
					return;

			odrive_set_velocity_repeat(3, 0.0f, 3);
			odrive_set_velocity_repeat(4, 0.0f, 3);
			odrive_set_velocity_repeat(5, 0.0f, 3);

			blade_stop_sent = 1;
	}

	static void Stop_All_3x(void)
	{
			/*
			 * Bluetooth emergency stop.
			 * Send the stop sequence only once for the current Bluetooth-loss
			 * event.  The command-refresh flags make the active commands get
			 * transmitted again after Bluetooth returns.
			 */
			if (drive_stop_sent && blade_stop_sent)
					return;

			if (!drive_stop_sent)
			{
					odrive_set_velocity_repeat(1, 0.0f, 3);
					odrive_set_velocity_repeat(2, 0.0f, 3);
					drive_stop_sent = 1;
			}

			if (!blade_stop_sent)
			{
					odrive_set_velocity_repeat(3, 0.0f, 3);
					odrive_set_velocity_repeat(4, 0.0f, 3);
					odrive_set_velocity_repeat(5, 0.0f, 3);
					blade_stop_sent = 1;
			}

			SPEED_WATCH_L = 0;
			SPEED_WATCH_R = 0;

			drive_command_needs_refresh = 1;
			blade_command_needs_refresh = 1;
	}

	/* Compatibility wrappers */
	void Forward(void)
	{
			Forward_3x();
	}

	void Backward(void)
	{
			Backward_3x();
	}

	void Left(int8_t Left_W, int8_t Right_W)
	{
			Left_3x(Left_W, Right_W);
	}

	void Right(int8_t Left_W, int8_t Right_W)
	{
			Right_3x(Left_W, Right_W);
	}

	void Stop(void)
	{
			Stop_All_3x();
			direction = 0;
	}

	/* ---------- Temperature monitoring ---------- */

	void ODrive_Request_Temperature(uint8_t axis)
	{
			CAN_TxHeaderTypeDef txHeader;
			uint32_t txMailbox;

			txHeader.StdId = ((uint32_t)axis << 5) | TEMPERATURE_CMD;
			txHeader.ExtId = 0;
			txHeader.RTR = CAN_RTR_REMOTE;
			txHeader.IDE = CAN_ID_STD;
			txHeader.DLC = 0;
			txHeader.TransmitGlobalTime = DISABLE;

			if (HAL_CAN_GetTxMailboxesFreeLevel(&hcan2) > 0)
			{
					HAL_CAN_AddTxMessage(&hcan2, &txHeader, NULL, &txMailbox);
			}
	}

	void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
	{
			/* TIM1 is the project's HAL 1 ms timebase. Keep HAL_Delay/HAL_GetTick alive. */
			if (htim->Instance == TIM1)
			{
				HAL_IncTick();
			}
			else if (htim->Instance == TIM14)
			{
					/* Request one temperature per timer tick.
						 Nodes 1..5 are sampled cyclically. */
					ODrive_Request_Temperature(Temperature_Request_Index);

					Temperature_Request_Index++;
					if (Temperature_Request_Index > 5U)
					{
							Temperature_Request_Index = 1U;
					}
			}
	}

	/* ---------- CAN receive ---------- */

	void HAL_CAN_RxFifo1MsgPendingCallback(CAN_HandleTypeDef *hcan2)
	{
			HAL_CAN_GetRxMessage(hcan2, CAN_RX_FIFO1, &RxHeader, RxData);

			RAW_ID = RxHeader.StdId;

			/* ---------------------------------------------------------------
			 * BMS response: CAN ID 0x100
			 *
			 * BYTE0~1 = total voltage, unsigned, high byte first, 10mV/unit
			 * BYTE2~3 = current, signed, high byte first, 10mA/unit
			 *
			 * Keep the BMS frame separate from ODrive node decoding because
			 * 0x100 >> 5 = 8.  It is a BMS ID, not ODrive node 8.
			 * --------------------------------------------------------------- */
			/* ---------------------------------------------------------------
			 * BMS response: CAN ID 0x100
			 *
			 * BYTE0~1 = total voltage, unsigned, high byte first, unit 10mV
			 * BYTE2~3 = current, signed, high byte first, unit 10mA
			 * BYTE4~5 = remaining capacity, unsigned, unit 10mAh
			 * --------------------------------------------------------------- */
			if ((RxHeader.IDE == CAN_ID_STD) &&
					(RxHeader.StdId == 0x100U) &&
					(RxHeader.RTR == CAN_RTR_DATA) &&
					(RxHeader.DLC >= 6U))
			{
					uint16_t voltage_raw;
					int16_t current_raw;
					uint16_t remaining_capacity_raw;

					voltage_raw = ((uint16_t)RxData[0] << 8) |
												 (uint16_t)RxData[1];

					current_raw = (int16_t)(((uint16_t)RxData[2] << 8) |
																	(uint16_t)RxData[3]);

					remaining_capacity_raw = ((uint16_t)RxData[4] << 8) |
																		(uint16_t)RxData[5];

					/* Working voltage conversion: 10mV units -> volts. */
					Battery_Voltage = (float)voltage_raw / 100.0f;

					/* Signed 10mA units -> amps. */
					Battery_Current = (float)current_raw / 100.0f;

					/* 10mAh units -> mAh. */
					Battery_Remaining_Capacity = (float)remaining_capacity_raw * 10.0f;

					Battery_Data_Valid = 1U;
			}

			/* ---------------------------------------------------------------
			 * BMS response: CAN ID 0x101
			 *
			 * BYTE0~1 = full capacity, unsigned, unit 10mAh
			 * BYTE2~3 = discharge cycle count
			 * BYTE4~5 = RSOC, unsigned, unit %
			 *
			 * Full capacity and cycle count are intentionally not stored because
			 * they were not requested. RSOC is stored and used for the battery
			 * percentage indication.
			 * --------------------------------------------------------------- */
			if ((RxHeader.IDE == CAN_ID_STD) &&
					(RxHeader.StdId == 0x101U) &&
					(RxHeader.RTR == CAN_RTR_DATA) &&
					(RxHeader.DLC >= 6U))
			{
					uint16_t rsoc_raw;

					rsoc_raw = ((uint16_t)RxData[4] << 8) |
										 (uint16_t)RxData[5];

					Battery_RSOC = (float)rsoc_raw;

					if (Battery_RSOC > 100.0f)
					{
							Battery_RSOC = 100.0f;
					}
			}

			/* ---------------------------------------------------------------
			 * BMS response: CAN ID 0x105
			 *
			 * BYTE0~1 = NTC1, unsigned, unit 0.1K
			 * BYTE2~3 = NTC2, unsigned, unit 0.1K
			 * BYTE4~5 = NTC3, unsigned, unit 0.1K
			 *
			 * Document conversion:
			 *     transmitted = 2731 + (actual_temperature * 10)
			 * therefore:
			 *     temperature_C = (raw - 2731) / 10
			 * --------------------------------------------------------------- */
			if ((RxHeader.IDE == CAN_ID_STD) &&
					(RxHeader.StdId == 0x105U) &&
					(RxHeader.RTR == CAN_RTR_DATA) &&
					(RxHeader.DLC >= 6U))
			{
					uint16_t ntc1_raw;
					uint16_t ntc2_raw;
					uint16_t ntc3_raw;

					ntc1_raw = ((uint16_t)RxData[0] << 8) |
										 (uint16_t)RxData[1];

					ntc2_raw = ((uint16_t)RxData[2] << 8) |
										 (uint16_t)RxData[3];

					ntc3_raw = ((uint16_t)RxData[4] << 8) |
										 (uint16_t)RxData[5];

					Battery_NTC1_Temperature =
							((float)((int32_t)ntc1_raw - 2731)) / 10.0f;

					Battery_NTC2_Temperature =
							((float)((int32_t)ntc2_raw - 2731)) / 10.0f;

					Battery_NTC3_Temperature =
							((float)((int32_t)ntc3_raw - 2731)) / 10.0f;
			}

			/* ---------------------------------------------------------------
			 * BMS response: CAN ID 0x106
			 *
			 * BYTE0~1 = NTC4, unsigned, unit 0.1K
			 * BYTE2~3 = NTC5, unsigned, unit 0.1K
			 * BYTE4~5 = NTC6, unsigned, unit 0.1K
			 * --------------------------------------------------------------- */
			if ((RxHeader.IDE == CAN_ID_STD) &&
					(RxHeader.StdId == 0x106U) &&
					(RxHeader.RTR == CAN_RTR_DATA) &&
					(RxHeader.DLC >= 6U))
			{
					uint16_t ntc4_raw;
					uint16_t ntc5_raw;
					uint16_t ntc6_raw;

					ntc4_raw = ((uint16_t)RxData[0] << 8) |
										 (uint16_t)RxData[1];

					ntc5_raw = ((uint16_t)RxData[2] << 8) |
										 (uint16_t)RxData[3];

					ntc6_raw = ((uint16_t)RxData[4] << 8) |
										 (uint16_t)RxData[5];

					Battery_NTC4_Temperature =
							((float)((int32_t)ntc4_raw - 2731)) / 10.0f;

					Battery_NTC5_Temperature =
							((float)((int32_t)ntc5_raw - 2731)) / 10.0f;

					Battery_NTC6_Temperature =
							((float)((int32_t)ntc6_raw - 2731)) / 10.0f;
			}

			NODE_ID = RxHeader.StdId >> 5;
			CMD_ID  = RxHeader.StdId & 0x1F;

			/* ODrive temperature response: command 0x15, first 4 bytes are FET temperature. */
			if ((CMD_ID == TEMPERATURE_CMD) && (NODE_ID >= 1U) && (NODE_ID <= 5U))
			{
					memcpy((void *)&FET_Temperature[NODE_ID], &RxData[0], sizeof(float));

					if (FET_Temperature[NODE_ID] > TEMPERATURE_LIMIT_C)
					{
							TEMPERATURE_ERROR = 1U;
					}
			}

			/* ODrive velocity estimate:
			 * command 0x09 = Get_Encoder_Estimates.
			 * RxData[0..3]  = position estimate
			 * RxData[4..7]  = velocity estimate
			 *
			 * Store only Nodes 1..5. No CAN request is generated here.
			 */
			if ((CMD_ID == 0x09U) &&
					(NODE_ID >= 1U) &&
					(NODE_ID <= 5U) &&
					(RxHeader.DLC >= 8U))
			{
					memcpy((void *)&Encoder_Position_Estimate[NODE_ID],
								 &RxData[0],
								 sizeof(float));
					memcpy((void *)&Velocity_Estimate[NODE_ID],
								 &RxData[4],
								 sizeof(float));
					Encoder_Estimate_Valid[NODE_ID] = 1U;
					Velocity_Estimate_Valid[NODE_ID] = 1U;
					Encoder_Estimate_LastUpdateTick[NODE_ID] = HAL_GetTick();
			}

			/* ODrive measured Iq:
			 * command 0x14 = Get_Iq.
			 * RxData[0..3] = Iq setpoint (A)
			 * RxData[4..7] = Iq measured (A)
			 * Store only Nodes 1..5.
			 * No CAN request is generated here. The ODrive must have its
			 * cyclic Iq message enabled (iq_rate_ms > 0), or the message can
			 * otherwise be requested through CAN RTR.
			 */
			if ((CMD_ID == 0x14U) &&
					(NODE_ID >= 1U) &&
					(NODE_ID <= 5U) &&
					(RxHeader.DLC >= 8U))
			{
					memcpy((void *)&Iq_Measured[NODE_ID],
								 &RxData[4],
								 sizeof(float));
			}

			/* ODrive heartbeat: command 0x01, axis state is byte 4.
			 *
			 * IMPORTANT:
			 * Node_Id[] is incremented ONLY for heartbeat messages from the
			 * actual ODrive nodes 1..5.  BMS frame 0x100 is therefore NOT
			 * counted as Node_Id[8], and encoder/Iq/temperature frames do not
			 * increment Node_Id[].
			 */
			if ((CMD_ID == 0x01U) &&
					(NODE_ID >= 1U) &&
					(NODE_ID <= 5U) &&
					(RxHeader.DLC >= 8U))
			{
					memcpy((void *)&ODrive_Error_ID[NODE_ID], &RxData[0], sizeof(uint32_t));
					Axis_State[NODE_ID] = RxData[4];
					Node_Id[NODE_ID]++;
					ODrive_HeartbeatCount[NODE_ID]++;
					ODrive_LastHeartbeatTick[NODE_ID] = HAL_GetTick();
			}
	}

	/* ---------- Bluetooth heartbeat ---------- */

	void Check_Bluetooth_Heartbeat(void)
	{
			/* TAB has no joystick heartbeat byte; use packet-arrival timeout. */
			if (control_source == 2U)
			{
					if ((HAL_GetTick() - last_tab_packet_time) <= TAB_TIMEOUT_MS)
							Bluetooth_Ready = 1;
					else
							Bluetooth_Ready = 0;

					return;
			}

			/* Existing joystick heartbeat supervision remains unchanged. */
			if (!heartbeat_received)
			{
					Bluetooth_Ready = 0;
					return;
			}

			if ((HAL_GetTick() - last_heartbeat_change_time) <= 500U)
					Bluetooth_Ready = 1;
			else
					Bluetooth_Ready = 0;
	}

	/* ---------- Drive state ---------- */

	void Check_Drive_State(void)
	{
			Check_Bluetooth_Heartbeat();

			/* All five ODrive axes must be in Closed Loop Control (state 8). */
			drive_axes_ready =
					(Axis_State[1] == 8) &&
					(Axis_State[2] == 8) &&
					(Axis_State[3] == 8) &&
					(Axis_State[4] == 8) &&
					(Axis_State[5] == 8);

			temperature_ready = (TEMPERATURE_ERROR == 0U);

			/* TAB E-STOP has highest priority. */
			if ((control_source == 2U) && (tab_estop == 2U))
			{
					tab_estop_latched = 1U;
					tab_estop_release_required = 1U;
					tab_cruise_active = 0U;
					tab_cruise_direction = 0U;

					Drive_Ready = 0;
					Stop_All_3x();
					Recovery_Active = 0;
					return;
			}

			/*
			 * After E-STOP is released, require one TAB packet with direction = 0
			 * before allowing Drive_Ready to become 1 again.
			 */
			if ((control_source == 2U) && tab_estop_latched && tab_estop_release_required)
			{
					Drive_Ready = 0;
					Stop_All_3x();
					Recovery_Active = 0;

					if ((tab_estop == 1U) && (tab_direction == 0U))
					{
							tab_estop_latched = 0U;
							tab_estop_release_required = 0U;
							drive_command_needs_refresh = 1U;
							blade_command_needs_refresh = 1U;
					}

					return;
			}

			/* Bluetooth loss is an emergency stop. */
			if (!Bluetooth_Ready)
			{
					Drive_Ready = 0;
					Stop_All_3x();
					Recovery_Active = 0;
					return;
			}

			/* All five axes healthy and temperature safe. */
			if (drive_axes_ready && temperature_ready)
			{
					Drive_Ready = 1;
					Recovery_Active = 0;
					return;
			}

			/* Any axis fault or over-temperature condition makes Drive_Ready = 0. */
			Drive_Ready = 0;
			count_check_stop++;

			/* Over-temperature is latched; do not automatically recover. */
			if (!temperature_ready)
			{
					Stop_All_3x();
					Recovery_Active = 0;
					return;
			}

			/* Recover all five ODrive axes. */
			Stop_All_3x();

			if (!Recovery_Active)
			{
					Recovery_Active = 1;
					Recovery_Tick = HAL_GetTick();

					odrive_clear_errors(1);
					odrive_clear_errors(2);
					odrive_clear_errors(3);
					odrive_clear_errors(4);
					odrive_clear_errors(5);
			}
			else if (HAL_GetTick() - Recovery_Tick >= 50U)
			{
					odrive_set_state(1, 8);
					odrive_set_state(2, 8);
					odrive_set_state(3, 8);
					odrive_set_state(4, 8);
					odrive_set_state(5, 8);

					Recovery_Tick = HAL_GetTick();
			}
	}

	/* ---------- Direction ---------- */

	void direction_set(void)
	{
			static uint8_t prev_dir = 5;
			static uint8_t prev_speed = 255;

			if (!Drive_Ready)
			{
					count_direction_stop++;

					Stop_Drive_3x();

					prev_dir = 5;
					prev_speed = 255;
					return;
			}

			/*
			 * Send wheel velocity only on command change or after a safety stop.
			 * Exactly 3 CAN frames are sent.
			 */
			if (drive_command_needs_refresh ||
					(direction != prev_dir) ||
					(speed != prev_speed))
			{
					prev_dir = direction;
					prev_speed = speed;

					if (direction == 1)
					{
							Forward_3x();
					}
					else if (direction == 2)
					{
							Backward_3x();
					}
					else if (direction == 0)
					{
							Stop_Drive_3x();
					}
					else if (direction == 3)
					{
							/* Left steering is handled by shear_set(). */
					}
					else if (direction == 4)
					{
							/* Right steering is handled by shear_set(). */
					}
			}
	}

	/* ---------- Joystick potentiometer steering for forward/reverse ---------- */
	static void Joystick_Pot_Steering_Control(void)
	{
			static uint8_t previous_direction = 0xFFU;
			static uint8_t previous_speed = 0xFFU;
			static uint8_t previous_mode = 0xFFU;
			static uint8_t previous_angle = 0xFFU;

			float left_velocity = 0.0f;
			float right_velocity = 0.0f;
			uint8_t command_changed;

			command_changed =
					(drive_command_needs_refresh != 0U) ||
					(direction != previous_direction) ||
					(speed != previous_speed) ||
					(mode != previous_mode);

			/* Pot movement matters to the drive command only in forward/reverse.
			 * Avoid flooding CAN with zero commands if the mower is stopped. */
			if (((direction == 1U) || (direction == 2U)) &&
					(joystick_pot_angle != previous_angle))
			{
					command_changed = 1U;
			}

			/* Directions 3/4 use the existing lever-left/right behavior.
			 * Track them here so returning to forward/reverse resends velocity. */
			if ((direction == 3U) || (direction == 4U))
			{
					previous_direction = direction;
					previous_speed = speed;
					previous_mode = mode;
					previous_angle = joystick_pot_angle;
					return;
			}

			if (!command_changed)
			{
					return;
			}

			if (direction == 0U)
			{
					/* STOP: explicitly send zero velocity to both drive axes. */
					odrive_set_velocity_repeat(1U, 0.0f, 3U);
					odrive_set_velocity_repeat(2U, 0.0f, 3U);
					SPEED_WATCH_L = 0;
					SPEED_WATCH_R = 0;
					drive_stop_sent = 1U;
			}
			else if ((direction == 1U) || (direction == 2U))
			{
					/* Reuse existing differential steering. 80..100 degrees
					 * has already been normalized to 90 degrees. */
					Tab_Differential_Steering(BASE_SPEED,
												 direction,
												 joystick_pot_angle,
												 &left_velocity,
												 &right_velocity);

					odrive_set_velocity_repeat(1U, left_velocity, 3U);
					odrive_set_velocity_repeat(2U, right_velocity, 3U);

					SPEED_WATCH_L = (int8_t)left_velocity;
					SPEED_WATCH_R = (int8_t)right_velocity;
					drive_stop_sent = (BASE_SPEED == 0.0f) ? 1U : 0U;
			}

			drive_command_needs_refresh = 0U;
			previous_direction = direction;
			previous_speed = speed;
			previous_mode = mode;
			previous_angle = joystick_pot_angle;
	}

	/* ---------- Blade / steering ---------- */

	void shear_set(void)
	{
			static uint8_t prev_shear = 0;
			static uint8_t prev_direction = 255;
			static uint8_t prev_speed = 255;

			uint8_t command_changed =
					(shear != prev_shear) ||
					(direction != prev_direction) ||
					(speed != prev_speed);

			/*
			 * Blade running mode.
			 */
			if (shear == 1)
			{
					/*
					 * Start blade when entering the mode, or restart it after
					 * a Bluetooth emergency stop.
					 */
					if ((shear != prev_shear) || blade_command_needs_refresh)
					{
							odrive_set_velocity_repeat(3, 150.0f, 3);
							odrive_set_velocity_repeat(4, -150.0f, 3);
							odrive_set_velocity_repeat(5, -150.0f, 3);

							blade_stop_sent = 0;
							blade_command_needs_refresh = 0;
					}

					/*
					 * Rover steering still only commands axes 1 and 2.
					 */
					if ((command_changed || drive_command_needs_refresh) && direction == 3)
					{
							Left_3x((int8_t)-TURN_SPEED_L, (int8_t)TURN_SPEED_R);
					}
					else if ((command_changed || drive_command_needs_refresh) && direction == 4)
					{
							Right_3x((int8_t)TURN_SPEED_L, (int8_t)-TURN_SPEED_R);
					}
			}

			/*
			 * Blade stopped mode.
			 * shear 2 and 3 both mean blade stopped in the supplied logic.
			 */
			else if (shear == 2 || shear == 3)
			{
					if (shear != prev_shear)
					{
							Stop_Blade_3x();
							blade_command_needs_refresh = 0;
					}

					if (command_changed && direction == 3)
					{
							if (shear == 3)
							{
									Left_3x((int8_t)-TURN_SPEED_L, (int8_t)TURN_SPEED_R);
							}
							else
							{
									if (speed == 1)
											Left_3x(10, 30);
									else if (speed == 2)
											Left_3x(20, 40);
									else if (speed == 3)
											Left_3x(30, 50);
							}
					}
					else if (command_changed && direction == 4)
					{
							if (shear == 3)
							{
									Right_3x((int8_t)TURN_SPEED_L, (int8_t)-TURN_SPEED_R);
							}
							else
							{
									if (speed == 1)
											Right_3x(30, 10);
									else if (speed == 2)
											Right_3x(40, 20);
									else if (speed == 3)
											Right_3x(50, 30);
							}
					}
			}

			/*
			 * Invalid / neutral shear value.
			 */
			else
			{
					if (prev_shear != 0)
					{
							Stop_Blade_3x();
							blade_command_needs_refresh = 0;
					}
			}

			prev_shear = shear;
			prev_direction = direction;
			prev_speed = speed;
	}

	/* ---------- TAB mower control ---------- */

	static float Tab_Speed_To_Velocity(uint8_t tab_speed_value)
	{
			if (tab_speed_value > 9U)
					tab_speed_value = 9U;

			return ((float)tab_speed_value * (TAB_MAX_SPEED / 9.0f));
	}


	/*
	 * TAB differential steering.
	 *
	 * Reference:
	 *     steering_position = 90 degrees -> no speed correction.
	 *
	 * Left of 90 degrees:
	 *     left wheel is reduced by (90 - steering_position) percent.
	 *     Example: 70 degrees -> 20% reduction -> 0.8 * base velocity.
	 *
	 * Right of 90 degrees:
	 *     right wheel is reduced by (steering_position - 90) percent.
	 *
	 * The reduction is limited to 100%, so a wheel cannot command past zero.
	 *
	 * This function is used ONLY in TAB DIFFERENTIAL mode.
	 */
	static void Tab_Differential_Steering(float base_velocity,
																				uint8_t direction_value,
																				uint8_t steering_position,
																				float *left_velocity,
																				float *right_velocity)
	{
			float reduction_percent;
			float reduction_factor;

			if (steering_position > 180U)
					steering_position = 180U;

			*left_velocity = base_velocity;
			*right_velocity = base_velocity;

			/*
			 * Forward/backward use the same steering magnitude.
			 * The sign is applied after the differential correction.
			 */
			if (steering_position < 90U)
			{
					/* Steering to the LEFT: reduce LEFT wheel speed. */
					reduction_percent = (float)(90U - steering_position);

					if (reduction_percent > 100.0f)
							reduction_percent = 100.0f;

					reduction_factor = 1.0f - (reduction_percent / 100.0f);

					*left_velocity = base_velocity * reduction_factor;
					*right_velocity = base_velocity;
			}
			else if (steering_position > 90U)
			{
					/* Steering to the RIGHT: reduce RIGHT wheel speed. */
					reduction_percent = (float)(steering_position - 90U);

					if (reduction_percent > 100.0f)
							reduction_percent = 100.0f;

					reduction_factor = 1.0f - (reduction_percent / 100.0f);

					*left_velocity = base_velocity;
					*right_velocity = base_velocity * reduction_factor;
			}

			/*
			 * Reverse direction: keep the same left/right differential,
			 * but reverse both wheel signs.
			 */
			if (direction_value == 2U)
			{
					*left_velocity = -*left_velocity;
					*right_velocity = -*right_velocity;
			}
	}

	void Tab_Mower_Control(void)
	{
			static uint8_t prev_direction = 0xFF;
			static uint8_t prev_speed = 0xFF;
			static uint8_t prev_cutter = 0xFF;
			static uint8_t prev_cruise = 0xFF;
			static uint8_t prev_steering_position = 0xFF;
			static uint8_t prev_steering_mode = 0xFF;
			static uint8_t was_tab_active = 0U;

			float tab_velocity;
			float left_velocity;
			float right_velocity;
			uint8_t effective_direction;
			uint8_t drive_changed;
			uint8_t cutter_changed;

			if (!was_tab_active)
			{
					prev_direction = 0xFF;
					prev_speed = 0xFF;
					prev_cutter = 0xFF;
					prev_cruise = 0xFF;
					prev_steering_position = 0xFF;
					prev_steering_mode = 0xFF;
					was_tab_active = 1U;
			}

			/*
			 * Cruise control:
			 *   1 = OFF
			 *   2 = ON
			 *
			 * Cruise can latch ONLY:
			 *   1 = FORWARD
			 *   2 = BACKWARD
			 *
			 * LEFT (3) and RIGHT (4) are never latched by cruise control.
			 *
			 * Once FORWARD/BACKWARD is latched, later LEFT/RIGHT commands
			 * from the TAB are ignored until cruise is switched OFF.
			 * Speed remains live while cruising.
			 */
			if (tab_cruise_control == 2U)
			{
					/*
					 * Cruise ON:
					 * - FORWARD updates cruise direction to FORWARD.
					 * - BACKWARD updates cruise direction to BACKWARD.
					 * - LEFT/RIGHT do not change the cruise direction.
					 *
					 * Therefore, if the mower was cruising forward and the TAB
					 * sends BACKWARD, cruise immediately changes to BACKWARD.
					 */
					if (tab_direction == 1U || tab_direction == 2U)
					{
							tab_cruise_active = 1U;
							tab_cruise_direction = tab_direction;
					}
			}
			else
			{
					/*
					 * Cruise OFF:
					 * return immediately to the live TAB direction.
					 */
					tab_cruise_active = 0U;
					tab_cruise_direction = 0U;
			}

			prev_cruise = tab_cruise_control;

			/* Check_Drive_State() handles the actual E-STOP. */
			if (tab_estop == 2U)
					return;

			/*
			 * When cruise is active, only the latched FORWARD/BACKWARD
			 * direction is used. LEFT/RIGHT cannot replace the latch.
			 * When cruise is inactive, the live TAB direction is used.
			 */
			effective_direction = tab_cruise_active ?
														tab_cruise_direction : tab_direction;

			tab_velocity = Tab_Speed_To_Velocity(tab_speed);

			drive_changed =
					(effective_direction != prev_direction) ||
					(tab_speed != prev_speed) ||
					(tab_steering_position != prev_steering_position) ||
					(tab_steering_mode != prev_steering_mode) ||
					drive_command_needs_refresh;

			cutter_changed =
					(tab_cutter_switch != prev_cutter) ||
					blade_command_needs_refresh;

			/* ---------- Rover wheels: axes 1 and 2 ---------- */
			if (drive_changed)
			{
					switch (effective_direction)
					{
							case 1: /* UP / FORWARD */
									if (tab_steering_mode == 2U)
									{
											/*
											 * DIFFERENTIAL MODE:
											 * 90 = no correction.
											 * 70 = left wheel gets 80% of requested speed.
											 */
											Tab_Differential_Steering(tab_velocity,
																								1U,
																								tab_steering_position,
																								&left_velocity,
																								&right_velocity);

											odrive_set_velocity_repeat(1, left_velocity, 3);
											odrive_set_velocity_repeat(2, right_velocity, 3);

											SPEED_WATCH_L = (int8_t)left_velocity;
											SPEED_WATCH_R = (int8_t)right_velocity;
									}
									else
									{
											/*
											 * NON-DIFFERENTIAL MODE:
											 * Keep the existing TAB forward behavior.
											 */
											odrive_set_velocity_repeat(1, tab_velocity, 3);
											odrive_set_velocity_repeat(2, tab_velocity, 3);

											SPEED_WATCH_L = (int8_t)tab_velocity;
											SPEED_WATCH_R = (int8_t)tab_velocity;
									}

									drive_stop_sent = (tab_velocity == 0.0f) ? 1U : 0U;
									break;

							case 2: /* DOWN / BACKWARD */
									if (tab_steering_mode == 2U)
									{
											/*
											 * DIFFERENTIAL MODE in reverse:
											 * same steering correction, both wheels reversed.
											 */
											Tab_Differential_Steering(tab_velocity,
																								2U,
																								tab_steering_position,
																								&left_velocity,
																								&right_velocity);

											odrive_set_velocity_repeat(1, left_velocity, 3);
											odrive_set_velocity_repeat(2, right_velocity, 3);

											SPEED_WATCH_L = (int8_t)left_velocity;
											SPEED_WATCH_R = (int8_t)right_velocity;
									}
									else
									{
											/*
											 * NON-DIFFERENTIAL MODE:
											 * Keep the existing TAB backward behavior.
											 */
											odrive_set_velocity_repeat(1, -tab_velocity, 3);
											odrive_set_velocity_repeat(2, -tab_velocity, 3);

											SPEED_WATCH_L = (int8_t)(-tab_velocity);
											SPEED_WATCH_R = (int8_t)(-tab_velocity);
									}

									drive_stop_sent = (tab_velocity == 0.0f) ? 1U : 0U;
									break;

							case 3: /* LEFT */
									odrive_set_velocity_repeat(1, -tab_velocity/2, 3);
									odrive_set_velocity_repeat(2, tab_velocity/2, 3);
									SPEED_WATCH_L = (int8_t)(-tab_velocity/2);
									SPEED_WATCH_R = (int8_t)tab_velocity/2;
									drive_stop_sent = (tab_velocity == 0.0f) ? 1U : 0U;
									break;

							case 4: /* RIGHT */
									odrive_set_velocity_repeat(1, tab_velocity/2, 3);
									odrive_set_velocity_repeat(2, -tab_velocity/2, 3);
									SPEED_WATCH_L = (int8_t)tab_velocity/2;
									SPEED_WATCH_R = (int8_t)(-tab_velocity)/2;
									drive_stop_sent = (tab_velocity == 0.0f) ? 1U : 0U;
									break;

							case 0:
							default:
									odrive_set_velocity_repeat(1, 0.0f, 3);
									odrive_set_velocity_repeat(2, 0.0f, 3);
									SPEED_WATCH_L = 0;
									SPEED_WATCH_R = 0;
									drive_stop_sent = 1U;
									break;
					}

					drive_command_needs_refresh = 0U;
					prev_direction = effective_direction;
					prev_speed = tab_speed;
					prev_steering_position = tab_steering_position;
					prev_steering_mode = tab_steering_mode;
			}

			/* ---------- Cutter: axes 3, 4 and 5 ---------- */
			if (cutter_changed)
			{
					if (tab_cutter_switch == 1U)
					{
							odrive_set_velocity_repeat(3, 150.0f, 3);
							odrive_set_velocity_repeat(4, -150.0f, 3);
							odrive_set_velocity_repeat(5, -150.0f, 3);
							blade_stop_sent = 0U;
					}
					else
					{
							odrive_set_velocity_repeat(3, 0.0f, 3);
							odrive_set_velocity_repeat(4, 0.0f, 3);
							odrive_set_velocity_repeat(5, 0.0f, 3);
							blade_stop_sent = 1U;
					}

					blade_command_needs_refresh = 0U;
					prev_cutter = tab_cutter_switch;
			}
	}

	/* ---------- Speed mapping ---------- */

	void speed_set(void)
	{
			/* LEFT MODE */
			if (speed == 1 && mode == 2)
			{
					TURN_SPEED_L = 9;
					TURN_SPEED_R = 9;
					BASE_SPEED = 9;
			}

			if (speed == 2 && mode == 2)
			{
					TURN_SPEED_L = 9;
					TURN_SPEED_R = 9;
					BASE_SPEED = 18;
			}

			if (speed == 3 && mode == 2)
			{
					TURN_SPEED_L = 9;
					TURN_SPEED_R = 9;
					BASE_SPEED = 27;
			}

			/* MID AND RIGHT MODE */
			if (speed == 1 && (mode == 3 || mode == 1))
			{
					TURN_SPEED_L = 15;
					TURN_SPEED_R = 15;
					BASE_SPEED = 36;
			}

			if (speed == 2 && (mode == 3 || mode == 1))
			{
					TURN_SPEED_L = 15;
					TURN_SPEED_R = 15;
					BASE_SPEED = 72;
			}

			if (speed == 3 && (mode == 3 || mode == 1))
			{
					TURN_SPEED_L = 15;
					TURN_SPEED_R = 15;
					BASE_SPEED = 108;
			}
	}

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
        /* Keep the original rolling URC capture for diagnostics. */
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

        /* Also parse the incoming stream continuously; do not use the old
           blocking 180-second receive-wait test for remote motor commands. */
        EC25_ProcessMqttRxByte(value);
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
            EC25_ProcessMqttRxByte(received_byte);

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

/* Parse one +QIACT context record. Expected form:\n * +QIACT: <contextID>,<context_state>,<context_type>,"<IP address>"\n * context_state 1 means active. A missing context line means inactive.\n */
static uint8_t EC25_ParseQIACTContext(const char *response,
                                      uint8_t wanted_context,
                                      uint8_t *context_state,
                                      uint8_t *context_type,
                                      char *ip_address,
                                      uint16_t ip_size)
{
    const char *p;
    const char *end;
    uint16_t value;
    uint8_t field;
    uint8_t parsed[3];
    uint16_t ip_length;

    if ((response == NULL) || (context_state == NULL) ||
        (context_type == NULL) || (ip_address == NULL) || (ip_size == 0U))
    {
        return 0U;
    }

    ip_address[0] = '\0';
    p = response;

    while ((p = strstr(p, "+QIACT:")) != NULL)
    {
        p += strlen("+QIACT:");
        while ((*p == ' ') || (*p == '\t')) p++;

        for (field = 0U; field < 3U; field++)
        {
            value = 0U;
            if ((*p < '0') || (*p > '9')) break;
            while ((*p >= '0') && (*p <= '9'))
            {
                value = (uint16_t)(value * 10U + (uint16_t)(*p - '0'));
                if (value > 255U) break;
                p++;
            }
            if (value > 255U) break;
            parsed[field] = (uint8_t)value;
            while ((*p == ' ') || (*p == '\t')) p++;
            if (field < 2U)
            {
                if (*p != ',') break;
                p++;
                while ((*p == ' ') || (*p == '\t')) p++;
            }
        }

        if (field != 3U)
        {
            continue;
        }

        if (parsed[0] == wanted_context)
        {
            *context_state = parsed[1];
            *context_type = parsed[2];

            /* IP address is an optional quoted fourth field. */
            if (*p == ',')
            {
                p++;
                while ((*p == ' ') || (*p == '\t')) p++;
                if (*p == '"')
                {
                    p++;
                    end = strchr(p, '"');
                    if (end != NULL)
                    {
                        ip_length = (uint16_t)(end - p);
                        if (ip_length >= ip_size) ip_length = (uint16_t)(ip_size - 1U);
                        (void)memcpy(ip_address, p, ip_length);
                        ip_address[ip_length] = '\0';
                    }
                }
            }
            return 1U;
        }

        /* Continue searching after this record. */
    }

    return 0U;
}

static uint8_t EC25_IsValidIPAddress(const char *ip_address)
{
    uint8_t octet_count = 0U;
    uint16_t octet_value = 0U;
    uint8_t digit_count = 0U;
    uint8_t all_zero = 1U;
    const char *p;

    if ((ip_address == NULL) || (ip_address[0] == '\0')) return 0U;

    /* This test explicitly requests IPv4 (context_type=1). */
    p = ip_address;
    while (*p != '\0')
    {
        if ((*p >= '0') && (*p <= '9'))
        {
            digit_count++;
            octet_value = (uint16_t)(octet_value * 10U + (uint16_t)(*p - '0'));
            if ((octet_value > 255U) || (digit_count > 3U)) return 0U;
            if (*p != '0') all_zero = 0U;
        }
        else if (*p == '.')
        {
            if ((digit_count == 0U) || (octet_count >= 3U)) return 0U;
            octet_count++;
            octet_value = 0U;
            digit_count = 0U;
        }
        else
        {
            return 0U;
        }
        p++;
    }

    if ((octet_count != 3U) || (digit_count == 0U) || (all_zero != 0U))
        return 0U;

    return 1U;
}

/* APN/PDP test. This runs only after LTE registration has been confirmed.
 * It checks the context first, deactivates an already-active context 1 so the
 * requested APN is applied cleanly, configures QICSGP, activates QIACT, and
 * verifies the assigned address using QIACT?. It does not open sockets. */
static void EC25_RunPDPContextTest(void)
{
    uint8_t context_state;
    uint8_t context_type;
    uint32_t start_tick;

    ec25_pdp_test_started = 1U;
    ec25_pdp_test_complete = 0U;
    HAL_GPIO_WritePin(EC25_USER_LED_PORT, EC25_USER_LED_PIN, GPIO_PIN_RESET);
    ec25_pdp_prerequisites_passed = 0U;
    ec25_qiact_before_result = EC25_CMD_NOT_RUN;
    ec25_qiact_before_context_active = 0U;
    ec25_qideact_result = EC25_CMD_NOT_RUN;
    ec25_qicsgp_result = EC25_CMD_NOT_RUN;
    ec25_qicsgp_query_result = EC25_CMD_NOT_RUN;
    ec25_qiact_result = EC25_CMD_NOT_RUN;
    ec25_qiact_query_result = EC25_CMD_NOT_RUN;
    ec25_apn_configured = 0U;
    ec25_pdp_context_state = 0U;
    ec25_pdp_context_type = 0U;
    ec25_pdp_context_active = 0U;
    ec25_ip_address_valid = 0U;
    ec25_pdp_test_passed = 0U;
    ec25_pdp_elapsed_ms = 0U;
    ec25_pdp_ip_address[0] = '\0';
    ec25_qiact_before_response[0] = '\0';
    ec25_qideact_response[0] = '\0';
    ec25_qicsgp_response[0] = '\0';
    ec25_qicsgp_query_response[0] = '\0';
    ec25_qiact_response[0] = '\0';
    ec25_qiact_query_response[0] = '\0';

    /* Registration is a prerequisite; do not attempt PDP activation without it. */
    if ((ec25_lte_registered == 0U) || (ec25_sim_cpin_ready == 0U))
    {
        ec25_pdp_test_complete = 1U;
        return;
    }
    ec25_pdp_prerequisites_passed = 1U;

    /* Check whether context 1 is already active from a previous test run. */
    ec25_qiact_before_result =
        EC25_SendCommand("AT+QIACT?\r\n", EC25_DIAGNOSTIC_TIMEOUT_MS);
    EC25_CopyLastResponse(ec25_qiact_before_response,
                          sizeof(ec25_qiact_before_response));
    if (ec25_qiact_before_result != EC25_CMD_OK)
    {
        ec25_pdp_test_complete = 1U;
        return;
    }

    context_state = 0U;
    context_type = 0U;
    if (EC25_ParseQIACTContext(ec25_qiact_before_response,
                               EC25_PDP_CONTEXT_ID,
                               &context_state,
                               &context_type,
                               ec25_pdp_ip_address,
                               sizeof(ec25_pdp_ip_address)) != 0U)
    {
        ec25_pdp_context_state = context_state;
        ec25_pdp_context_type = context_type;
        if (context_state == 1U)
        {
            ec25_qiact_before_context_active = 1U;
            /* Deactivate only context 1; do not disturb other context IDs. */
            ec25_qideact_result =
                EC25_SendCommand("AT+QIDEACT=1\r\n",
                                 EC25_PDP_DEACTIVATE_TIMEOUT_MS);
            EC25_CopyLastResponse(ec25_qideact_response,
                                  sizeof(ec25_qideact_response));
            if (ec25_qideact_result != EC25_CMD_OK)
            {
                ec25_pdp_test_complete = 1U;
                return;
            }
            EC25_WaitAndService(1000U);
        }
    }

    /* Configure context 1 for IPv4, Vi APN www, blank credentials, no auth. */
    ec25_qicsgp_result =
        EC25_SendCommand(EC25_PDP_CONFIG_COMMAND, EC25_AT_TIMEOUT_MS);
    EC25_CopyLastResponse(ec25_qicsgp_response, sizeof(ec25_qicsgp_response));
    if (ec25_qicsgp_result != EC25_CMD_OK)
    {
        ec25_pdp_test_complete = 1U;
        return;
    }
    HAL_Delay(EC25_INTER_COMMAND_DELAY_MS);

    /* Read back the APN configuration and verify that the expected APN appears. */
    ec25_qicsgp_query_result =
        EC25_SendCommand("AT+QICSGP=1\r\n", EC25_DIAGNOSTIC_TIMEOUT_MS);
    EC25_CopyLastResponse(ec25_qicsgp_query_response,
                          sizeof(ec25_qicsgp_query_response));
    if ((ec25_qicsgp_query_result == EC25_CMD_OK) &&
        (strstr(ec25_qicsgp_query_response, "\"" EC25_PDP_APN "\"") != NULL))
    {
        ec25_apn_configured = 1U;
    }
    else
    {
        ec25_pdp_test_complete = 1U;
        return;
    }

    HAL_Delay(EC25_INTER_COMMAND_DELAY_MS);

    /* PDP activation can take up to 150 seconds according to Quectel. */
    start_tick = HAL_GetTick();
    ec25_qiact_result =
        EC25_SendCommand("AT+QIACT=1\r\n", EC25_PDP_ACTIVATE_TIMEOUT_MS);
    ec25_pdp_elapsed_ms = (uint32_t)(HAL_GetTick() - start_tick);
    EC25_CopyLastResponse(ec25_qiact_response, sizeof(ec25_qiact_response));
    if (ec25_qiact_result != EC25_CMD_OK)
    {
        ec25_pdp_test_complete = 1U;
        return;
    }

    HAL_Delay(EC25_INTER_COMMAND_DELAY_MS);

    /* Verify active state and allocated IP address. */
    ec25_qiact_query_result =
        EC25_SendCommand("AT+QIACT?\r\n", EC25_DIAGNOSTIC_TIMEOUT_MS);
    EC25_CopyLastResponse(ec25_qiact_query_response,
                          sizeof(ec25_qiact_query_response));
    if (ec25_qiact_query_result == EC25_CMD_OK)
    {
        context_state = 0U;
        context_type = 0U;
        if (EC25_ParseQIACTContext(ec25_qiact_query_response,
                                   EC25_PDP_CONTEXT_ID,
                                   &context_state,
                                   &context_type,
                                   ec25_pdp_ip_address,
                                   sizeof(ec25_pdp_ip_address)) != 0U)
        {
            ec25_pdp_context_state = context_state;
            ec25_pdp_context_type = context_type;
            ec25_pdp_context_active = (context_state == 1U) ? 1U : 0U;
            ec25_ip_address_valid =
                (ec25_pdp_context_active != 0U) ?
                EC25_IsValidIPAddress(ec25_pdp_ip_address) : 0U;
        }
    }

    ec25_pdp_test_passed =
        ((ec25_apn_configured != 0U) &&
         (ec25_qiact_result == EC25_CMD_OK) &&
         (ec25_qiact_query_result == EC25_CMD_OK) &&
         (ec25_pdp_context_active != 0U) &&
         (ec25_ip_address_valid != 0U)) ? 1U : 0U;

    if (ec25_pdp_test_passed != 0U)
    {
        HAL_GPIO_WritePin(EC25_USER_LED_PORT, EC25_USER_LED_PIN, GPIO_PIN_SET);
    }

    ec25_pdp_test_complete = 1U;
}

/* Clear the rolling URC capture before an asynchronous DNS lookup. */
static void EC25_ClearUrcCapture(void)
{
    uint32_t primask;

    /* Drain bytes already received before starting a new asynchronous test. */
    EC25_ServiceIdleRx();

    primask = __get_PRIMASK();
    __disable_irq();
    ec25_urc_capture_length = 0U;
    ec25_urc_capture[0] = '\0';
    __set_PRIMASK(primask);

    ec25_dns_urc_response[0] = '\0';
    ec25_dns_resolved_ip[0] = '\0';
    ec25_dns_urc_seen = 0U;
    ec25_dns_urc_tag = 0U;
    ec25_dns_ip_valid = 0U;
}

/* Parse IP-address URCs from the EC25 DNS result stream.
   EC25 firmware builds may use either spelling in the URC type:
   +QIURC: "dnsgip",<err>,<IP_count>,<DNS_ttl>
   +QIURC: "dnsgip",<hostIPaddr>
   Some related firmware/document revisions use "dnsqip" instead.
   Accept both so the parser follows the actual modem response. */
static uint8_t EC25_ParseDnsIPv4(const char *response, char *ip, uint16_t ip_size)
{
    const char *p;
    const char *dnsgip;
    const char *dnsqip;
    const char *start;
    uint16_t length;

    if ((response == NULL) || (ip == NULL) || (ip_size == 0U))
    {
        return 0U;
    }

    ip[0] = '\0';
    p = response;

    while (1)
    {
        dnsgip = strstr(p, "+QIURC: \"dnsgip\",");
        dnsqip = strstr(p, "+QIURC: \"dnsqip\",");

        if ((dnsgip == NULL) && (dnsqip == NULL))
        {
            break;
        }

        if ((dnsgip != NULL) &&
            ((dnsqip == NULL) || (dnsgip < dnsqip)))
        {
            p = dnsgip + strlen("+QIURC: \"dnsgip\",");
            ec25_dns_urc_tag = 1U;
        }
        else
        {
            p = dnsqip + strlen("+QIURC: \"dnsqip\",");
            ec25_dns_urc_tag = 2U;
        }

        while ((*p == ' ') || (*p == '\t') || (*p == '\"'))
        {
            p++;
        }

        start = p;
        while (((*p >= '0') && (*p <= '9')) || (*p == '.'))
        {
            p++;
        }
        length = (uint16_t)(p - start);

        /* The summary URC starts with an error number (e.g. 0), which is not
           an IPv4 address. Continue until an actual address is found. */
        if ((length > 6U) && (length < ip_size))
        {
            (void)memcpy(ip, start, length);
            ip[length] = '\0';
            if (EC25_IsValidIPAddress(ip) != 0U)
            {
                return 1U;
            }
            ip[0] = '\0';
        }
    }

    return 0U;
}

/* Wait for the asynchronous DNS URC. AT+QIDNSGIP first returns OK; the
   resolved addresses arrive later as +QIURC records. */
static uint8_t EC25_WaitForDnsResult(uint32_t timeout_ms)
{
    uint32_t start_tick;
    uint16_t copy_length;
    uint8_t has_dnsgip;
    uint8_t has_dnsqip;

    start_tick = HAL_GetTick();
    while ((uint32_t)(HAL_GetTick() - start_tick) < timeout_ms)
    {
        EC25_ServiceUartReceiver();
        EC25_ServiceIdleRx();

        copy_length = (uint16_t)strlen(ec25_urc_capture);
        if (copy_length >= sizeof(ec25_dns_urc_response))
        {
            copy_length = (uint16_t)(sizeof(ec25_dns_urc_response) - 1U);
        }
        (void)memcpy(ec25_dns_urc_response, ec25_urc_capture, copy_length);
        ec25_dns_urc_response[copy_length] = '\0';

        has_dnsgip = (strstr(ec25_dns_urc_response,
                             "+QIURC: \"dnsgip\",") != NULL) ? 1U : 0U;
        has_dnsqip = (strstr(ec25_dns_urc_response,
                             "+QIURC: \"dnsqip\",") != NULL) ? 1U : 0U;

        if ((has_dnsgip != 0U) || (has_dnsqip != 0U))
        {
            ec25_dns_urc_seen = 1U;
            ec25_dns_urc_tag = (has_dnsgip != 0U) ? 1U : 2U;

            if (EC25_ParseDnsIPv4(ec25_dns_urc_response,
                                  ec25_dns_resolved_ip,
                                  sizeof(ec25_dns_resolved_ip)) != 0U)
            {
                ec25_dns_ip_valid = 1U;
                ec25_dns_elapsed_ms = (uint32_t)(HAL_GetTick() - start_tick);
                return 1U;
            }
        }

        HAL_Delay(10U);
    }

    ec25_dns_elapsed_ms = (uint32_t)(HAL_GetTick() - start_tick);
    return 0U;
}

/* Standalone DNS test. Requires the already-working LTE registration and
   active PDP context. It does not deactivate PDP, open TCP, or start MQTT. */
static void EC25_RunDnsTest(void)
{
    ec25_dns_test_started = 1U;
    ec25_dns_test_complete = 0U;
    ec25_dns_prerequisites_passed = 0U;
    ec25_dns_config_query_result = EC25_CMD_NOT_RUN;
    ec25_dns_query_command_result = EC25_CMD_NOT_RUN;
    ec25_dns_test_passed = 0U;
    ec25_dns_elapsed_ms = 0U;
    ec25_dns_config_response[0] = '\0';
    ec25_dns_query_response[0] = '\0';
    EC25_ClearUrcCapture();
    HAL_GPIO_WritePin(EC25_USER_LED_PORT, EC25_USER_LED_PIN, GPIO_PIN_RESET);

    if ((ec25_lte_registered == 0U) ||
        (ec25_sim_cpin_ready == 0U) ||
        (ec25_pdp_context_active == 0U) ||
        (ec25_ip_address_valid == 0U))
    {
        ec25_dns_test_complete = 1U;
        return;
    }
    ec25_dns_prerequisites_passed = 1U;

    /* Read the DNS servers currently associated with PDP context 1.
       We intentionally do not overwrite operator-provided DNS values. */
    ec25_dns_config_query_result =
        EC25_SendCommand("AT+QIDNSCFG=1\r\n", EC25_DIAGNOSTIC_TIMEOUT_MS);
    EC25_CopyLastResponse(ec25_dns_config_response,
                          sizeof(ec25_dns_config_response));
    if (ec25_dns_config_query_result != EC25_CMD_OK)
    {
        ec25_dns_test_complete = 1U;
        return;
    }

    HAL_Delay(EC25_INTER_COMMAND_DELAY_MS);
    EC25_ClearUrcCapture();

    /* DNS lookup uses the active PDP context. The command returns OK first;
       the actual resolved address is delivered later through a URC. */
    ec25_dns_query_command_result =
        EC25_SendCommand("AT+QIDNSGIP=1,\"" EC25_DNS_TEST_HOSTNAME "\"\r\n",
                         EC25_AT_TIMEOUT_MS);
    EC25_CopyLastResponse(ec25_dns_query_response,
                          sizeof(ec25_dns_query_response));
    if (ec25_dns_query_command_result != EC25_CMD_OK)
    {
        ec25_dns_test_complete = 1U;
        return;
    }

    if (EC25_WaitForDnsResult(EC25_DNS_QUERY_TIMEOUT_MS) != 0U)
    {
        ec25_dns_test_passed = 1U;
        HAL_GPIO_WritePin(EC25_USER_LED_PORT, EC25_USER_LED_PIN, GPIO_PIN_SET);
    }

    ec25_dns_test_complete = 1U;
}

/* Clear only the rolling URC text. Keep the successful DNS flags and address
   intact so they remain visible in Keil Watch after the TCP test. */
static void EC25_ClearUrcTextOnly(void)
{
    uint32_t primask;

    EC25_ServiceIdleRx();

    primask = __get_PRIMASK();
    __disable_irq();
    ec25_urc_capture_length = 0U;
    ec25_urc_capture[0] = '\0';
    __set_PRIMASK(primask);

    ec25_tcp_urc_response[0] = '\0';
}

/* Parse an unsigned decimal field and advance the supplied cursor. */
static uint8_t EC25_ParseUnsignedField(const char **cursor, uint32_t *value)
{
    const char *p;
    uint32_t parsed;
    uint8_t digits;

    if ((cursor == NULL) || (*cursor == NULL) || (value == NULL))
    {
        return 0U;
    }

    p = *cursor;
    while ((*p == ' ') || (*p == '\t'))
    {
        p++;
    }

    parsed = 0U;
    digits = 0U;
    while ((*p >= '0') && (*p <= '9'))
    {
        parsed = (parsed * 10U) + (uint32_t)(*p - '0');
        if (parsed > 65535U)
        {
            return 0U;
        }
        p++;
        digits = 1U;
    }

    if (digits == 0U)
    {
        return 0U;
    }

    *cursor = p;
    *value = parsed;
    return 1U;
}

/* Extract the asynchronous +QIOPEN: <connectID>,<err> result. */
static uint8_t EC25_ParseTcpOpenResult(const char *response, uint16_t *error_code)
{
    const char *p;
    uint32_t connect_id;
    uint32_t parsed_error;

    if ((response == NULL) || (error_code == NULL))
    {
        return 0U;
    }

    p = strstr(response, "+QIOPEN: ");
    if (p == NULL)
    {
        return 0U;
    }
    p += strlen("+QIOPEN: ");

    if (EC25_ParseUnsignedField(&p, &connect_id) == 0U)
    {
        return 0U;
    }
    if (*p != ',')
    {
        return 0U;
    }
    p++;

    if (EC25_ParseUnsignedField(&p, &parsed_error) == 0U)
    {
        return 0U;
    }
    if (connect_id != EC25_TCP_CONNECT_ID)
    {
        return 0U;
    }

    *error_code = (uint16_t)parsed_error;
    return 1U;
}

/* Wait up to Quectel's documented 150 s for +QIOPEN:<connectID>,<err>. */
static uint8_t EC25_WaitForTcpOpenResult(uint32_t timeout_ms)
{
    uint32_t start_tick;
    uint16_t copy_length;
    uint16_t parsed_error;

    start_tick = HAL_GetTick();
    while ((uint32_t)(HAL_GetTick() - start_tick) < timeout_ms)
    {
        EC25_ServiceUartReceiver();
        EC25_ServiceIdleRx();

        copy_length = ec25_urc_capture_length;
        if (copy_length >= sizeof(ec25_tcp_urc_response))
        {
            copy_length = (uint16_t)(sizeof(ec25_tcp_urc_response) - 1U);
        }
        (void)memcpy(ec25_tcp_urc_response, ec25_urc_capture, copy_length);
        ec25_tcp_urc_response[copy_length] = '\0';

        if (EC25_ParseTcpOpenResult(ec25_tcp_urc_response,
                                    &parsed_error) != 0U)
        {
            ec25_tcp_open_urc_seen = 1U;
            ec25_tcp_open_error_code = parsed_error;
            ec25_tcp_open_elapsed_ms =
                (uint32_t)(HAL_GetTick() - start_tick);
            return (parsed_error == 0U) ? 1U : 0U;
        }

        HAL_Delay(10U);
    }

    ec25_tcp_open_elapsed_ms = (uint32_t)(HAL_GetTick() - start_tick);
    return 0U;
}

/* Parse QISTATE fields and require connectID 0, TCP, remote port 1883,
   socket_state 2 (Connected), and PDP context 1. */
static uint8_t EC25_ParseTcpStateConnected(const char *response)
{
    const char *p;
    const char *quote_end;
    uint32_t remote_port;
    uint32_t local_port;
    uint32_t socket_state;
    uint32_t context_id;

    if (response == NULL)
    {
        return 0U;
    }

    p = strstr(response, "+QISTATE: 0,\"TCP\",\"");
    if (p == NULL)
    {
        return 0U;
    }
    p += strlen("+QISTATE: 0,\"TCP\",");

    /* Skip the quoted remote IP address. */
    if (*p != '"')
    {
        return 0U;
    }
    p++;
    quote_end = strchr(p, '"');
    if (quote_end == NULL)
    {
        return 0U;
    }
    p = quote_end + 1;
    if (*p != ',')
    {
        return 0U;
    }
    p++;

    if ((EC25_ParseUnsignedField(&p, &remote_port) == 0U) || (*p != ','))
    {
        return 0U;
    }
    p++;
    if ((EC25_ParseUnsignedField(&p, &local_port) == 0U) || (*p != ','))
    {
        return 0U;
    }
    p++;
    if ((EC25_ParseUnsignedField(&p, &socket_state) == 0U) || (*p != ','))
    {
        return 0U;
    }
    p++;
    if (EC25_ParseUnsignedField(&p, &context_id) == 0U)
    {
        return 0U;
    }

    (void)local_port; /* Local port is assigned by the modem in this test. */
    return ((remote_port == EC25_TCP_TEST_REMOTE_PORT) &&
            (socket_state == 2U) &&
            (context_id == EC25_PDP_CONTEXT_ID)) ? 1U : 0U;
}

/* Open one TCP client socket to the public EMQX MQTT TCP listener. This test
   deliberately does not send raw payload bytes to the MQTT protocol port. */
static void EC25_RunTcpTest(void)
{
    uint8_t tcp_urc_result;
    char tcp_open_command[192];
    int tcp_open_command_length;

    ec25_tcp_test_started = 1U;
    ec25_tcp_test_complete = 0U;
    ec25_tcp_prerequisites_passed = 0U;
    ec25_tcp_qioopen_command_result = EC25_CMD_NOT_RUN;
    ec25_tcp_open_urc_seen = 0U;
    ec25_tcp_open_error_code = 0xFFFFU;
    ec25_tcp_open_passed = 0U;
    ec25_tcp_qistate_result = EC25_CMD_NOT_RUN;
    ec25_tcp_socket_connected = 0U;
    ec25_tcp_qiclose_result = EC25_CMD_NOT_RUN;
    ec25_tcp_test_passed = 0U;
    ec25_tcp_open_elapsed_ms = 0U;
    ec25_tcp_open_response[0] = '\0';
    ec25_tcp_state_response[0] = '\0';
    ec25_tcp_close_response[0] = '\0';
    ec25_tcp_urc_response[0] = '\0';

    if ((ec25_lte_registered == 0U) ||
        (ec25_sim_cpin_ready == 0U) ||
        (ec25_pdp_context_active == 0U) ||
        (ec25_ip_address_valid == 0U) ||
        (ec25_dns_test_passed == 0U) ||
        (ec25_dns_ip_valid == 0U))
    {
        ec25_tcp_test_complete = 1U;
        return;
    }
    ec25_tcp_prerequisites_passed = 1U;

    HAL_GPIO_WritePin(EC25_USER_LED_PORT, EC25_USER_LED_PIN, GPIO_PIN_RESET);
    EC25_ClearUrcTextOnly();

    /* Buffer mode (access_mode=0) keeps the AT command channel available. */
    tcp_open_command_length = snprintf(tcp_open_command, sizeof(tcp_open_command),
        "AT+QIOPEN=1,0,\"TCP\",\"%s\",%u,0,0\r\n",
        EC25_TCP_TEST_HOSTNAME, (unsigned int)EC25_TCP_TEST_REMOTE_PORT);
    if ((tcp_open_command_length <= 0) ||
        ((uint16_t)tcp_open_command_length >= sizeof(tcp_open_command)))
    {
        ec25_tcp_qioopen_command_result = EC25_CMD_TX_ERROR;
        ec25_tcp_test_complete = 1U;
        return;
    }
    ec25_tcp_qioopen_command_result =
        EC25_SendCommand(tcp_open_command, EC25_AT_TIMEOUT_MS);
    EC25_CopyLastResponse(ec25_tcp_open_response,
                           sizeof(ec25_tcp_open_response));

    if (ec25_tcp_qioopen_command_result == EC25_CMD_OK)
    {
        tcp_urc_result = EC25_WaitForTcpOpenResult(
                             EC25_TCP_OPEN_URC_TIMEOUT_MS);
        ec25_tcp_open_passed = tcp_urc_result;
    }

    /* Query state only after a successful asynchronous open result. */
    if (ec25_tcp_open_passed != 0U)
    {
        ec25_tcp_qistate_result =
            EC25_SendCommand("AT+QISTATE=1,0\r\n",
                             EC25_DIAGNOSTIC_TIMEOUT_MS);
        EC25_CopyLastResponse(ec25_tcp_state_response,
                              sizeof(ec25_tcp_state_response));

        if ((ec25_tcp_qistate_result == EC25_CMD_OK) &&
            (EC25_ParseTcpStateConnected(ec25_tcp_state_response) != 0U))
        {
            ec25_tcp_socket_connected = 1U;
        }
    }

    /* Always attempt cleanup. If QIOPEN did not create a socket, QICLOSE may
       return ERROR; the open/state result remains available for diagnosis. */
    ec25_tcp_qiclose_result =
        EC25_SendCommand("AT+QICLOSE=0\r\n",
                         EC25_TCP_CLOSE_TIMEOUT_MS);
    EC25_CopyLastResponse(ec25_tcp_close_response,
                          sizeof(ec25_tcp_close_response));

    ec25_tcp_test_passed =
        ((ec25_tcp_open_passed != 0U) &&
         (ec25_tcp_socket_connected != 0U) &&
         (ec25_tcp_qiclose_result == EC25_CMD_OK)) ? 1U : 0U;

    if (ec25_tcp_test_passed != 0U)
    {
        HAL_GPIO_WritePin(EC25_USER_LED_PORT, EC25_USER_LED_PIN, GPIO_PIN_SET);
    }

    ec25_tcp_test_complete = 1U;
}

/* Query the modem's MQTT AT-command set without changing its configuration.
   Quectel recommends testing commands such as AT+QMTOPEN=? on EC25 firmware
   because command availability can differ between firmware revisions. */
static void EC25_RunMqttSupportTest(void)
{
    ec25_mqtt_support_test_started = 1U;
    ec25_mqtt_support_test_complete = 0U;
    ec25_mqtt_support_prerequisites_passed = 0U;
    ec25_mqtt_qgmr_result = EC25_CMD_NOT_RUN;
    ec25_mqtt_qmtcfg_test_result = EC25_CMD_NOT_RUN;
    ec25_mqtt_qmtopen_test_result = EC25_CMD_NOT_RUN;
    ec25_mqtt_qmtconn_test_result = EC25_CMD_NOT_RUN;
    ec25_mqtt_qmtsub_test_result = EC25_CMD_NOT_RUN;
    ec25_mqtt_qmtpub_test_result = EC25_CMD_NOT_RUN;
    ec25_mqtt_qmtpubex_test_result = EC25_CMD_NOT_RUN;
    ec25_mqtt_qmtdisc_test_result = EC25_CMD_NOT_RUN;
    ec25_mqtt_qmtclose_test_result = EC25_CMD_NOT_RUN;
    ec25_mqtt_core_commands_supported = 0U;
    ec25_mqtt_publish_command_supported = 0U;

    ec25_mqtt_firmware_revision[0] = '\0';
    ec25_mqtt_qmtcfg_response[0] = '\0';
    ec25_mqtt_qmtopen_response[0] = '\0';
    ec25_mqtt_qmtconn_response[0] = '\0';
    ec25_mqtt_qmtsub_response[0] = '\0';
    ec25_mqtt_qmtpub_response[0] = '\0';
    ec25_mqtt_qmtpubex_response[0] = '\0';
    ec25_mqtt_qmtdisc_response[0] = '\0';
    ec25_mqtt_qmtclose_response[0] = '\0';

    if ((ec25_lte_registered == 0U) ||
        (ec25_sim_cpin_ready == 0U) ||
        (ec25_pdp_context_active == 0U) ||
        (ec25_ip_address_valid == 0U) ||
        (ec25_tcp_test_passed == 0U))
    {
        ec25_mqtt_support_test_complete = 1U;
        return;
    }
    ec25_mqtt_support_prerequisites_passed = 1U;

    HAL_GPIO_WritePin(EC25_USER_LED_PORT, EC25_USER_LED_PIN, GPIO_PIN_RESET);

    /* Read the exact modem firmware revision before checking MQTT support. */
    ec25_mqtt_qgmr_result =
        EC25_SendCommand("AT+QGMR\r\n", EC25_DIAGNOSTIC_TIMEOUT_MS);
    EC25_CopyLastResponse(ec25_mqtt_firmware_revision,
                          sizeof(ec25_mqtt_firmware_revision));
    HAL_Delay(EC25_INTER_COMMAND_DELAY_MS);

    /* Test commands are read-only capability queries. A successful final OK
       means the command exists; the response buffer records supported ranges. */
    ec25_mqtt_qmtcfg_test_result =
        EC25_SendCommand("AT+QMTCFG=?\r\n", EC25_DIAGNOSTIC_TIMEOUT_MS);
    EC25_CopyLastResponse(ec25_mqtt_qmtcfg_response,
                          sizeof(ec25_mqtt_qmtcfg_response));
    HAL_Delay(EC25_INTER_COMMAND_DELAY_MS);

    ec25_mqtt_qmtopen_test_result =
        EC25_SendCommand("AT+QMTOPEN=?\r\n", EC25_DIAGNOSTIC_TIMEOUT_MS);
    EC25_CopyLastResponse(ec25_mqtt_qmtopen_response,
                          sizeof(ec25_mqtt_qmtopen_response));
    HAL_Delay(EC25_INTER_COMMAND_DELAY_MS);

    ec25_mqtt_qmtconn_test_result =
        EC25_SendCommand("AT+QMTCONN=?\r\n", EC25_DIAGNOSTIC_TIMEOUT_MS);
    EC25_CopyLastResponse(ec25_mqtt_qmtconn_response,
                          sizeof(ec25_mqtt_qmtconn_response));
    HAL_Delay(EC25_INTER_COMMAND_DELAY_MS);

    ec25_mqtt_qmtsub_test_result =
        EC25_SendCommand("AT+QMTSUB=?\r\n", EC25_DIAGNOSTIC_TIMEOUT_MS);
    EC25_CopyLastResponse(ec25_mqtt_qmtsub_response,
                          sizeof(ec25_mqtt_qmtsub_response));
    HAL_Delay(EC25_INTER_COMMAND_DELAY_MS);

    /* Some firmware supports command-mode publish, data-mode publish, or both. */
    ec25_mqtt_qmtpub_test_result =
        EC25_SendCommand("AT+QMTPUB=?\r\n", EC25_DIAGNOSTIC_TIMEOUT_MS);
    EC25_CopyLastResponse(ec25_mqtt_qmtpub_response,
                          sizeof(ec25_mqtt_qmtpub_response));
    HAL_Delay(EC25_INTER_COMMAND_DELAY_MS);

    ec25_mqtt_qmtpubex_test_result =
        EC25_SendCommand("AT+QMTPUBEX=?\r\n", EC25_DIAGNOSTIC_TIMEOUT_MS);
    EC25_CopyLastResponse(ec25_mqtt_qmtpubex_response,
                          sizeof(ec25_mqtt_qmtpubex_response));
    HAL_Delay(EC25_INTER_COMMAND_DELAY_MS);

    ec25_mqtt_qmtdisc_test_result =
        EC25_SendCommand("AT+QMTDISC=?\r\n", EC25_DIAGNOSTIC_TIMEOUT_MS);
    EC25_CopyLastResponse(ec25_mqtt_qmtdisc_response,
                          sizeof(ec25_mqtt_qmtdisc_response));
    HAL_Delay(EC25_INTER_COMMAND_DELAY_MS);

    ec25_mqtt_qmtclose_test_result =
        EC25_SendCommand("AT+QMTCLOSE=?\r\n", EC25_DIAGNOSTIC_TIMEOUT_MS);
    EC25_CopyLastResponse(ec25_mqtt_qmtclose_response,
                          sizeof(ec25_mqtt_qmtclose_response));

    ec25_mqtt_core_commands_supported =
        ((ec25_mqtt_qmtcfg_test_result == EC25_CMD_OK) &&
         (ec25_mqtt_qmtopen_test_result == EC25_CMD_OK) &&
         (ec25_mqtt_qmtconn_test_result == EC25_CMD_OK) &&
         (ec25_mqtt_qmtsub_test_result == EC25_CMD_OK) &&
         (ec25_mqtt_qmtdisc_test_result == EC25_CMD_OK) &&
         (ec25_mqtt_qmtclose_test_result == EC25_CMD_OK)) ? 1U : 0U;

    ec25_mqtt_publish_command_supported =
        ((ec25_mqtt_qmtpub_test_result == EC25_CMD_OK) ||
         (ec25_mqtt_qmtpubex_test_result == EC25_CMD_OK)) ? 1U : 0U;

    if ((ec25_mqtt_core_commands_supported != 0U) &&
        (ec25_mqtt_publish_command_supported != 0U))
    {
        HAL_GPIO_WritePin(EC25_USER_LED_PORT, EC25_USER_LED_PIN, GPIO_PIN_SET);
    }

    ec25_mqtt_support_test_complete = 1U;
}

/* Clear only the shared rolling URC text. Do not reset DNS/TCP test results. */
static void EC25_ClearMqttUrcCapture(void)
{
    uint32_t primask;

    EC25_ServiceIdleRx();
    primask = __get_PRIMASK();
    __disable_irq();
    ec25_urc_capture_length = 0U;
    ec25_urc_capture[0] = '\0';
    __set_PRIMASK(primask);
}

/* Merge the current command response and asynchronous URC capture for Watch. */
static void EC25_CopyMqttResponseSnapshot(char *destination,
                                          uint16_t destination_size)
{
    uint16_t used;
    uint16_t i;

    if ((destination == NULL) || (destination_size == 0U))
    {
        return;
    }

    destination[0] = '\0';
    used = 0U;

    while ((ec25_last_response[used] != '\0') &&
           (used < (uint16_t)(destination_size - 1U)))
    {
        destination[used] = ec25_last_response[used];
        used++;
    }
    destination[used] = '\0';

    if ((used < (uint16_t)(destination_size - 1U)) &&
        (ec25_urc_capture[0] != '\0'))
    {
        destination[used++] = '\n';
        destination[used] = '\0';
    }

    for (i = 0U;
         (ec25_urc_capture[i] != '\0') &&
         (used < (uint16_t)(destination_size - 1U));
         i++)
    {
        destination[used++] = ec25_urc_capture[i];
    }
    destination[used] = '\0';
}

/* Parse signed comma-separated integers after a +QMT... URC prefix. */
static uint8_t EC25_ParseMqttUrcFields(const char *response,
                                      const char *tag,
                                      int16_t *values,
                                      uint8_t max_fields,
                                      uint8_t *fields_parsed)
{
    const char *p;
    int32_t number;
    uint8_t negative;
    uint8_t digits;
    uint8_t count;

    if ((response == NULL) || (tag == NULL) || (values == NULL) ||
        (fields_parsed == NULL) || (max_fields == 0U))
    {
        return 0U;
    }

    *fields_parsed = 0U;
    p = strstr(response, tag);
    if (p == NULL)
    {
        return 0U;
    }
    p += strlen(tag);
    count = 0U;

    while (count < max_fields)
    {
        while ((*p == ' ') || (*p == '\t')) p++;
        negative = 0U;
        if (*p == '-')
        {
            negative = 1U;
            p++;
        }

        number = 0;
        digits = 0U;
        while ((*p >= '0') && (*p <= '9'))
        {
            digits = 1U;
            number = (number * 10) + (int32_t)(*p - '0');
            if (number > 32768L) return 0U;
            p++;
        }
        if (digits == 0U)
        {
            break;
        }
        if (negative != 0U) number = -number;
        if ((number < -32768L) || (number > 32767L)) return 0U;
        values[count++] = (int16_t)number;

        while ((*p == ' ') || (*p == '\t')) p++;
        if (*p != ',') break;
        p++;
    }

    *fields_parsed = count;
    return (count >= 2U) ? 1U : 0U;
}

/* Wait for a particular asynchronous MQTT URC, such as +QMTOPEN or +QMTCONN. */
static uint8_t EC25_WaitForMqttUrc(const char *tag,
                                  uint32_t timeout_ms,
                                  uint8_t expected_fields,
                                  int16_t *values,
                                  char *response,
                                  uint16_t response_size)
{
    uint32_t start_tick;
    uint8_t parsed_fields;

    if ((tag == NULL) || (values == NULL) || (response == NULL) ||
        (response_size == 0U))
    {
        return 0U;
    }

    start_tick = HAL_GetTick();
    while ((uint32_t)(HAL_GetTick() - start_tick) < timeout_ms)
    {
        EC25_ServiceUartReceiver();
        EC25_ServiceIdleRx();
        EC25_CopyMqttResponseSnapshot(response, response_size);

        if ((EC25_ParseMqttUrcFields(response, tag, values,
                                     expected_fields, &parsed_fields) != 0U) &&
            (parsed_fields >= expected_fields) &&
            (values[0] == (int16_t)EC25_MQTT_CLIENT_INDEX))
        {
            return 1U;
        }
        HAL_Delay(10U);
    }

    EC25_ServiceUartReceiver();
    EC25_ServiceIdleRx();
    EC25_CopyMqttResponseSnapshot(response, response_size);
    return 0U;
}

/* Parse AT+QMTCONN? response. State 3 means MQTT connected. */
static uint8_t EC25_ParseMqttConnectionState(const char *response, uint8_t *state)
{
    int16_t values[2];
    uint8_t fields;

    if ((response == NULL) || (state == NULL)) return 0U;
    if (EC25_ParseMqttUrcFields(response, "+QMTCONN:", values, 2U, &fields) == 0U)
    {
        return 0U;
    }
    if ((fields < 2U) || (values[0] != (int16_t)EC25_MQTT_CLIENT_INDEX) ||
        (values[1] < 0) || (values[1] > 255))
    {
        return 0U;
    }
    *state = (uint8_t)values[1];
    return 1U;
}

/* Open network and establish a real MQTT session. Leaves the session open. */
static void EC25_RunMqttConnectionTest(void)
{
    int16_t mqtt_fields[4];
    uint8_t parsed_state;
    char mqtt_open_command[192];
    char mqtt_connect_command[256];
    int mqtt_command_length;

    ec25_mqtt_connection_test_started = 1U;
    ec25_mqtt_connection_test_complete = 0U;
    ec25_mqtt_connection_prerequisites_passed = 0U;
    ec25_mqtt_cfg_pdpcid_result = EC25_CMD_NOT_RUN;
    ec25_mqtt_cfg_ssl_result = EC25_CMD_NOT_RUN;
    ec25_mqtt_cfg_version_result = EC25_CMD_NOT_RUN;
    ec25_mqtt_cfg_session_result = EC25_CMD_NOT_RUN;
    ec25_mqtt_cfg_recv_mode_result = EC25_CMD_NOT_RUN;
    ec25_mqtt_cfg_keepalive_result = EC25_CMD_NOT_RUN;
    ec25_mqtt_open_command_result = EC25_CMD_NOT_RUN;
    ec25_mqtt_open_urc_seen = 0U;
    ec25_mqtt_open_result_code = -999;
    ec25_mqtt_network_opened = 0U;
    ec25_mqtt_connect_command_result = EC25_CMD_NOT_RUN;
    ec25_mqtt_connect_urc_seen = 0U;
    ec25_mqtt_connect_result_code = -999;
    ec25_mqtt_connect_return_code = -999;
    ec25_mqtt_connection_state_query_result = EC25_CMD_NOT_RUN;
    ec25_mqtt_connection_state = 0xFFU;
    ec25_mqtt_session_connected = 0U;
    ec25_mqtt_link_lost_urc_seen = 0U;
    ec25_mqtt_connection_test_passed = 0U;
    ec25_mqtt_cfg_pdpcid_response[0] = '\0';
    ec25_mqtt_cfg_ssl_response[0] = '\0';
    ec25_mqtt_cfg_version_response[0] = '\0';
    ec25_mqtt_cfg_session_response[0] = '\0';
    ec25_mqtt_cfg_recv_mode_response[0] = '\0';
    ec25_mqtt_cfg_keepalive_response[0] = '\0';
    ec25_mqtt_open_command_response[0] = '\0';
    ec25_mqtt_open_urc_response[0] = '\0';
    ec25_mqtt_connect_command_response[0] = '\0';
    ec25_mqtt_connect_urc_response[0] = '\0';
    ec25_mqtt_state_response[0] = '\0';
    ec25_mqtt_cleanup_response[0] = '\0';
    ec25_mqtt_subscribe_command_result = EC25_CMD_NOT_RUN;
    ec25_mqtt_subscribe_urc_seen = 0U;
    ec25_mqtt_subscribe_result_code = -999;
    ec25_mqtt_subscribe_granted_qos = -999;
    ec25_mqtt_subscription_passed = 0U;
    ec25_mqtt_subscribe_command_response[0] = '\0';
    ec25_mqtt_subscribe_urc_response[0] = '\0';

    if ((ec25_lte_registered == 0U) ||
        (ec25_sim_cpin_ready == 0U) ||
        (ec25_pdp_context_active == 0U) ||
        (ec25_ip_address_valid == 0U) ||
        (ec25_tcp_test_passed == 0U) ||
        (ec25_mqtt_core_commands_supported == 0U))
    {
        ec25_mqtt_connection_test_complete = 1U;
        return;
    }
    ec25_mqtt_connection_prerequisites_passed = 1U;
    HAL_GPIO_WritePin(EC25_USER_LED_PORT, EC25_USER_LED_PIN, GPIO_PIN_RESET);

    /* Set MQTT client options before opening the network. This is a public,
       non-TLS test only; do not reuse this plaintext setup for production. */
    ec25_mqtt_cfg_pdpcid_result = EC25_SendCommand(
        "AT+QMTCFG=\"pdpcid\",0,1\r\n", EC25_MQTT_AT_TIMEOUT_MS);
    EC25_CopyLastResponse(ec25_mqtt_cfg_pdpcid_response,
                          sizeof(ec25_mqtt_cfg_pdpcid_response));
    if (ec25_mqtt_cfg_pdpcid_result != EC25_CMD_OK) goto mqtt_done;
    HAL_Delay(EC25_INTER_COMMAND_DELAY_MS);

    /* Explicitly disable SSL for this port-1883 public test only. */
    ec25_mqtt_cfg_ssl_result = EC25_SendCommand(
        "AT+QMTCFG=\"ssl\",0,0\r\n", EC25_MQTT_AT_TIMEOUT_MS);
    EC25_CopyLastResponse(ec25_mqtt_cfg_ssl_response,
                          sizeof(ec25_mqtt_cfg_ssl_response));
    if (ec25_mqtt_cfg_ssl_result != EC25_CMD_OK) goto mqtt_done;
    HAL_Delay(EC25_INTER_COMMAND_DELAY_MS);

    ec25_mqtt_cfg_version_result = EC25_SendCommand(
        "AT+QMTCFG=\"version\",0,4\r\n", EC25_MQTT_AT_TIMEOUT_MS);
    EC25_CopyLastResponse(ec25_mqtt_cfg_version_response,
                          sizeof(ec25_mqtt_cfg_version_response));
    if (ec25_mqtt_cfg_version_result != EC25_CMD_OK) goto mqtt_done;
    HAL_Delay(EC25_INTER_COMMAND_DELAY_MS);

    ec25_mqtt_cfg_session_result = EC25_SendCommand(
        "AT+QMTCFG=\"session\",0,1\r\n", EC25_MQTT_AT_TIMEOUT_MS);
    EC25_CopyLastResponse(ec25_mqtt_cfg_session_response,
                          sizeof(ec25_mqtt_cfg_session_response));
    if (ec25_mqtt_cfg_session_result != EC25_CMD_OK) goto mqtt_done;
    HAL_Delay(EC25_INTER_COMMAND_DELAY_MS);

    /* Receive messages as URCs and include payload length in the URC. */
    ec25_mqtt_cfg_recv_mode_result = EC25_SendCommand(
        "AT+QMTCFG=\"recv/mode\",0,0,1\r\n", EC25_MQTT_AT_TIMEOUT_MS);
    EC25_CopyLastResponse(ec25_mqtt_cfg_recv_mode_response,
                          sizeof(ec25_mqtt_cfg_recv_mode_response));
    if (ec25_mqtt_cfg_recv_mode_result != EC25_CMD_OK) goto mqtt_done;
    HAL_Delay(EC25_INTER_COMMAND_DELAY_MS);

    ec25_mqtt_cfg_keepalive_result = EC25_SendCommand(
        "AT+QMTCFG=\"keepalive\",0,60\r\n", EC25_MQTT_AT_TIMEOUT_MS);
    EC25_CopyLastResponse(ec25_mqtt_cfg_keepalive_response,
                          sizeof(ec25_mqtt_cfg_keepalive_response));
    if (ec25_mqtt_cfg_keepalive_result != EC25_CMD_OK) goto mqtt_done;
    HAL_Delay(EC25_INTER_COMMAND_DELAY_MS);

    /* Open MQTT transport using the configured broker host and TCP listener. */
    mqtt_command_length = snprintf(mqtt_open_command, sizeof(mqtt_open_command),
        "AT+QMTOPEN=0,\"%s\",%u\r\n",
        EC25_MQTT_BROKER_HOST, (unsigned int)EC25_MQTT_BROKER_PORT);
    if ((mqtt_command_length <= 0) ||
        ((uint16_t)mqtt_command_length >= sizeof(mqtt_open_command))) goto mqtt_done;
    EC25_ClearMqttUrcCapture();
    ec25_mqtt_open_command_result = EC25_SendCommand(
        mqtt_open_command, EC25_MQTT_AT_TIMEOUT_MS);
    EC25_CopyLastResponse(ec25_mqtt_open_command_response,
                          sizeof(ec25_mqtt_open_command_response));
    if (ec25_mqtt_open_command_result != EC25_CMD_OK) goto mqtt_done;

    (void)memset(mqtt_fields, 0, sizeof(mqtt_fields));
    ec25_mqtt_open_urc_seen = EC25_WaitForMqttUrc(
        "+QMTOPEN:", EC25_MQTT_OPEN_TIMEOUT_MS, 2U, mqtt_fields,
        ec25_mqtt_open_urc_response, sizeof(ec25_mqtt_open_urc_response));
    if (ec25_mqtt_open_urc_seen == 0U) goto mqtt_done;
    ec25_mqtt_open_result_code = mqtt_fields[1];
    if (ec25_mqtt_open_result_code != 0) goto mqtt_done;
    ec25_mqtt_network_opened = 1U;

    HAL_Delay(EC25_INTER_COMMAND_DELAY_MS);

    /* Establish the MQTT session. If the broker uses authentication, set the
       username/password macros above; the browser and EC25 need separate IDs. */
    if ((strlen(EC25_MQTT_USERNAME) != 0U) ||
        (strlen(EC25_MQTT_PASSWORD) != 0U))
    {
        mqtt_command_length = snprintf(mqtt_connect_command, sizeof(mqtt_connect_command),
            "AT+QMTCONN=0,\"%s\",\"%s\",\"%s\"\r\n",
            EC25_MQTT_CLIENT_ID, EC25_MQTT_USERNAME, EC25_MQTT_PASSWORD);
    }
    else
    {
        mqtt_command_length = snprintf(mqtt_connect_command, sizeof(mqtt_connect_command),
            "AT+QMTCONN=0,\"%s\"\r\n", EC25_MQTT_CLIENT_ID);
    }
    if ((mqtt_command_length <= 0) ||
        ((uint16_t)mqtt_command_length >= sizeof(mqtt_connect_command))) goto mqtt_done;
    EC25_ClearMqttUrcCapture();
    ec25_mqtt_connect_command_result = EC25_SendCommand(
        mqtt_connect_command, EC25_MQTT_AT_TIMEOUT_MS);
    EC25_CopyLastResponse(ec25_mqtt_connect_command_response,
                          sizeof(ec25_mqtt_connect_command_response));
    if (ec25_mqtt_connect_command_result != EC25_CMD_OK) goto mqtt_done;

    (void)memset(mqtt_fields, 0, sizeof(mqtt_fields));
    ec25_mqtt_connect_urc_seen = EC25_WaitForMqttUrc(
        "+QMTCONN:", EC25_MQTT_CONN_TIMEOUT_MS, 3U, mqtt_fields,
        ec25_mqtt_connect_urc_response, sizeof(ec25_mqtt_connect_urc_response));
    if (ec25_mqtt_connect_urc_seen == 0U) goto mqtt_done;
    ec25_mqtt_connect_result_code = mqtt_fields[1];
    ec25_mqtt_connect_return_code = mqtt_fields[2];
    if ((ec25_mqtt_connect_result_code != 0) ||
        (ec25_mqtt_connect_return_code != 0)) goto mqtt_done;

    /* Independently query state. Quectel state 3 means MQTT is connected. */
    ec25_mqtt_connection_state_query_result = EC25_SendCommand(
        "AT+QMTCONN?\r\n", EC25_DIAGNOSTIC_TIMEOUT_MS);
    EC25_CopyLastResponse(ec25_mqtt_state_response,
                          sizeof(ec25_mqtt_state_response));
    parsed_state = 0xFFU;
    if ((ec25_mqtt_connection_state_query_result == EC25_CMD_OK) &&
        (EC25_ParseMqttConnectionState(ec25_mqtt_state_response,
                                       &parsed_state) != 0U))
    {
        ec25_mqtt_connection_state = parsed_state;
        if (ec25_mqtt_connection_state == 3U)
        {
            ec25_mqtt_session_connected = 1U;
        }
    }

    /* Subscribe before allowing the PC to publish to the test topic. */
    if (ec25_mqtt_session_connected != 0U)
    {
        EC25_ClearMqttUrcCapture();
        ec25_mqtt_subscribe_command_result = EC25_SendCommand(
            "AT+QMTSUB=0,1,\"" EC25_MQTT_TEST_TOPIC "\",1\r\n",
            EC25_MQTT_AT_TIMEOUT_MS);
        EC25_CopyLastResponse(ec25_mqtt_subscribe_command_response,
                              sizeof(ec25_mqtt_subscribe_command_response));

        if (ec25_mqtt_subscribe_command_result == EC25_CMD_OK)
        {
            (void)memset(mqtt_fields, 0, sizeof(mqtt_fields));
            ec25_mqtt_subscribe_urc_seen = EC25_WaitForMqttUrc(
                "+QMTSUB:", EC25_MQTT_CONN_TIMEOUT_MS, 4U, mqtt_fields,
                ec25_mqtt_subscribe_urc_response,
                sizeof(ec25_mqtt_subscribe_urc_response));
            if ((ec25_mqtt_subscribe_urc_seen != 0U) &&
                (mqtt_fields[1] == 1) && (mqtt_fields[2] == 0))
            {
                ec25_mqtt_subscribe_result_code = mqtt_fields[2];
                ec25_mqtt_subscribe_granted_qos = mqtt_fields[3];
                if (ec25_mqtt_subscribe_granted_qos >= 1)
                {
                    ec25_mqtt_subscription_passed = 1U;
                }
            }
        }
    }

mqtt_done:
    ec25_mqtt_connection_test_passed =
        ((ec25_mqtt_cfg_pdpcid_result == EC25_CMD_OK) &&
         (ec25_mqtt_cfg_ssl_result == EC25_CMD_OK) &&
         (ec25_mqtt_cfg_version_result == EC25_CMD_OK) &&
         (ec25_mqtt_cfg_session_result == EC25_CMD_OK) &&
         (ec25_mqtt_cfg_recv_mode_result == EC25_CMD_OK) &&
         (ec25_mqtt_cfg_keepalive_result == EC25_CMD_OK) &&
         (ec25_mqtt_open_command_result == EC25_CMD_OK) &&
         (ec25_mqtt_open_urc_seen != 0U) &&
         (ec25_mqtt_open_result_code == 0) &&
         (ec25_mqtt_connect_command_result == EC25_CMD_OK) &&
         (ec25_mqtt_connect_urc_seen != 0U) &&
         (ec25_mqtt_connect_result_code == 0) &&
         (ec25_mqtt_connect_return_code == 0) &&
         (ec25_mqtt_session_connected != 0U) &&
         (ec25_mqtt_subscription_passed != 0U)) ? 1U : 0U;

    if (ec25_mqtt_connection_test_passed != 0U)
    {
        /* Keep MQTT connection open for the separate publish/subscribe test. */
        HAL_GPIO_WritePin(EC25_USER_LED_PORT, EC25_USER_LED_PIN, GPIO_PIN_SET);
    }
    else if (ec25_mqtt_network_opened != 0U)
    {
        /* Best-effort cleanup when MQTT CONNECT did not complete. */
        (void)EC25_SendCommand("AT+QMTCLOSE=0\r\n", 30000U);
        EC25_CopyLastResponse(ec25_mqtt_cleanup_response,
                              sizeof(ec25_mqtt_cleanup_response));
        ec25_mqtt_network_opened = 0U;
        ec25_mqtt_session_connected = 0U;
    }

    ec25_mqtt_connection_test_complete = 1U;
}

/* Publish a short harmless test payload using command-mode QMTPUB. */
static void EC25_RunMqttPublishTest(void)
{
    int16_t values[3];

    ec25_mqtt_publish_command_result = EC25_CMD_NOT_RUN;
    ec25_mqtt_publish_urc_seen = 0U;
    ec25_mqtt_publish_result_code = -999;
    ec25_mqtt_publish_test_passed = 0U;
    ec25_mqtt_publish_command_response[0] = '\0';
    ec25_mqtt_publish_urc_response[0] = '\0';

    if ((ec25_mqtt_session_connected == 0U) ||
        (ec25_mqtt_subscription_passed == 0U) ||
        (ec25_mqtt_publish_command_supported == 0U))
    {
        return;
    }

    EC25_ClearMqttUrcCapture();
    ec25_mqtt_publish_command_result = EC25_SendCommand(
        "AT+QMTPUB=0,0,0,0,\"" EC25_MQTT_TEST_TOPIC
        "\",\"" EC25_MQTT_TEST_PAYLOAD "\"\r\n",
        EC25_MQTT_AT_TIMEOUT_MS);
    EC25_CopyLastResponse(ec25_mqtt_publish_command_response,
                          sizeof(ec25_mqtt_publish_command_response));

    if (ec25_mqtt_publish_command_result != EC25_CMD_OK)
    {
        return;
    }

    (void)memset(values, 0, sizeof(values));
    ec25_mqtt_publish_urc_seen = EC25_WaitForMqttUrc(
        "+QMTPUB:", EC25_MQTT_TEST_PUBLISH_TIMEOUT_MS, 3U, values,
        ec25_mqtt_publish_urc_response,
        sizeof(ec25_mqtt_publish_urc_response));
    if ((ec25_mqtt_publish_urc_seen != 0U) &&
        (values[0] == 0) && (values[1] == 0) && (values[2] == 0))
    {
        ec25_mqtt_publish_result_code = values[2];
        ec25_mqtt_publish_test_passed = 1U;
    }
}

/* Wait for a new message published by MQTTX to the subscribed test topic. */
static void EC25_RunMqttReceiveWaitTest(void)
{
    uint32_t start_tick;

    ec25_mqtt_receive_wait_active = 0U;
    ec25_mqtt_receive_wait_complete = 0U;
    ec25_mqtt_receive_urc_seen = 0U;
    ec25_mqtt_receive_test_passed = 0U;
    ec25_mqtt_receive_wait_elapsed_ms = 0U;
    ec25_mqtt_received_urc_response[0] = '\0';

    if ((ec25_mqtt_session_connected == 0U) ||
        (ec25_mqtt_subscription_passed == 0U))
    {
        ec25_mqtt_receive_wait_complete = 1U;
        return;
    }

    /* Discard earlier test URCs so this wait proves a fresh PC-to-modem message. */
    EC25_ClearMqttUrcCapture();
    ec25_last_response[0] = '\0';
    ec25_mqtt_receive_wait_active = 1U;
    start_tick = HAL_GetTick();

    while ((uint32_t)(HAL_GetTick() - start_tick) < EC25_MQTT_TEST_RX_TIMEOUT_MS)
    {
        EC25_ServiceUartReceiver();
        EC25_ServiceIdleRx();
        EC25_CopyMqttResponseSnapshot(ec25_mqtt_received_urc_response,
                                      sizeof(ec25_mqtt_received_urc_response));

        if (strstr(ec25_mqtt_received_urc_response, "+QMTRECV: 0,") != NULL)
        {
            ec25_mqtt_receive_urc_seen = 1U;
            ec25_mqtt_receive_test_passed = 1U;
            break;
        }

        if (strstr(ec25_mqtt_received_urc_response, "+QMTSTAT: 0,") != NULL)
        {
            ec25_mqtt_link_lost_urc_seen = 1U;
            ec25_mqtt_session_connected = 0U;
            break;
        }
        HAL_Delay(10U);
    }

    ec25_mqtt_receive_wait_elapsed_ms = (uint32_t)(HAL_GetTick() - start_tick);
    EC25_ServiceUartReceiver();
    EC25_ServiceIdleRx();
    EC25_CopyMqttResponseSnapshot(ec25_mqtt_received_urc_response,
                                  sizeof(ec25_mqtt_received_urc_response));
    if (strstr(ec25_mqtt_received_urc_response, "+QMTRECV: 0,") != NULL)
    {
        ec25_mqtt_receive_urc_seen = 1U;
        ec25_mqtt_receive_test_passed = 1U;
    }
    ec25_mqtt_receive_wait_active = 0U;
    ec25_mqtt_receive_wait_complete = 1U;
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



/* --------------------------------------------------------------------------
 * MQTT telemetry publisher.
 * Uses QMTPUB data mode so JSON quotes are transmitted as payload bytes,
 * not interpreted as AT-command parameter delimiters.
 * -------------------------------------------------------------------------- */
static uint8_t EC25_FormatFloat3(float value, char *destination, uint16_t destination_size)
{
    int32_t scaled;
    uint32_t magnitude;
    uint32_t whole;
    uint32_t fraction;
    uint8_t negative;
    int written;

    if ((destination == NULL) || (destination_size == 0U)) return 0U;

    /* NaN and out-of-range values become JSON null instead of invalid JSON. */
    if ((value != value) || (value > 2000000.0f) || (value < -2000000.0f))
    {
        (void)strncpy(destination, "null", destination_size - 1U);
        destination[destination_size - 1U] = '\0';
        return 0U;
    }

    if (value >= 0.0f)
        scaled = (int32_t)(value * 1000.0f + 0.5f);
    else
        scaled = (int32_t)(value * 1000.0f - 0.5f);

    negative = (scaled < 0) ? 1U : 0U;
    if (negative != 0U)
        magnitude = (uint32_t)(-(scaled + 1)) + 1U;
    else
        magnitude = (uint32_t)scaled;

    whole = magnitude / 1000U;
    fraction = magnitude % 1000U;
    written = snprintf(destination, destination_size, "%s%lu.%03lu",
                       (negative != 0U) ? "-" : "",
                       (unsigned long)whole, (unsigned long)fraction);
    if ((written < 0) || ((uint16_t)written >= destination_size))
    {
        destination[0] = '\0';
        return 0U;
    }
    return 1U;
}

/* Called when the EC25 emits the '>' prompt for AT+QMTPUB data mode. */
static void EC25_MqttTelemetryHandlePrompt(void)
{
    uint16_t payload_length;
    uint8_t ctrl_z;

    if (ec25_mqtt_telemetry_publish_state != EC25_MQTT_TELEMETRY_PUB_WAIT_PROMPT)
        return;

    payload_length = (uint16_t)strlen(ec25_mqtt_telemetry_payload);
    ctrl_z = 0x1AU;

    if ((payload_length == 0U) ||
        (HAL_UART_Transmit(&huart4,
                           (uint8_t *)ec25_mqtt_telemetry_payload,
                           payload_length, 500U) != HAL_OK) ||
        (HAL_UART_Transmit(&huart4, &ctrl_z, 1U, 100U) != HAL_OK))
    {
        ec25_mqtt_telemetry_publish_command_result = EC25_CMD_TX_ERROR;
        ec25_mqtt_telemetry_publish_fail_count++;
        ec25_mqtt_telemetry_publish_state = EC25_MQTT_TELEMETRY_PUB_IDLE;
        return;
    }

    ec25_mqtt_telemetry_publish_state = EC25_MQTT_TELEMETRY_PUB_WAIT_OK;
    ec25_mqtt_telemetry_state_tick = HAL_GetTick();
}

/* Periodically publish ODrive state and an incrementing MQTT heartbeat. */
static void EC25_MqttTelemetryService(void)
{
    uint32_t now;
    uint32_t heartbeat_age;
    uint32_t encoder_age;
    int payload_length;
    int command_length;
    char encoder_text[32];
    char velocity_text[32];
    char target_text[32];

    now = HAL_GetTick();

    if (ec25_mqtt_session_connected == 0U)
    {
        if (ec25_mqtt_telemetry_publish_state != EC25_MQTT_TELEMETRY_PUB_IDLE)
        {
            ec25_mqtt_telemetry_publish_fail_count++;
            ec25_mqtt_telemetry_publish_state = EC25_MQTT_TELEMETRY_PUB_IDLE;
        }
        ec25_mqtt_telemetry_last_publish_tick = now;
        return;
    }

    /* Non-blocking timeout handling keeps the motor/CAN service running. */
    if (ec25_mqtt_telemetry_publish_state == EC25_MQTT_TELEMETRY_PUB_WAIT_PROMPT)
    {
        if ((uint32_t)(now - ec25_mqtt_telemetry_state_tick) >
            EC25_MQTT_TELEMETRY_PROMPT_TIMEOUT_MS)
        {
            uint8_t esc = 0x1BU;
            (void)HAL_UART_Transmit(&huart4, &esc, 1U, 100U);
            ec25_mqtt_telemetry_publish_command_result = EC25_CMD_TIMEOUT;
            ec25_mqtt_telemetry_publish_fail_count++;
            ec25_mqtt_telemetry_publish_state = EC25_MQTT_TELEMETRY_PUB_IDLE;
        }
        return;
    }
    if ((ec25_mqtt_telemetry_publish_state == EC25_MQTT_TELEMETRY_PUB_WAIT_OK) ||
        (ec25_mqtt_telemetry_publish_state == EC25_MQTT_TELEMETRY_PUB_WAIT_URC))
    {
        if ((uint32_t)(now - ec25_mqtt_telemetry_state_tick) >
            EC25_MQTT_TELEMETRY_TIMEOUT_MS)
        {
            ec25_mqtt_telemetry_publish_command_result = EC25_CMD_TIMEOUT;
            ec25_mqtt_telemetry_publish_fail_count++;
            ec25_mqtt_telemetry_publish_state = EC25_MQTT_TELEMETRY_PUB_IDLE;
        }
        return;
    }

    if ((uint32_t)(now - ec25_mqtt_telemetry_last_publish_tick) <
        EC25_MQTT_TELEMETRY_INTERVAL_MS)
        return;

    ec25_mqtt_telemetry_last_publish_tick = now;
    ec25_mqtt_telemetry_heartbeat++;
    heartbeat_age = (ODrive_HeartbeatCount[EC25_MOTOR_NODE_ID] != 0U) ?
                    (uint32_t)(now - ODrive_LastHeartbeatTick[EC25_MOTOR_NODE_ID]) : 0xFFFFFFFFU;
    ec25_mqtt_telemetry_last_heartbeat_age_ms = heartbeat_age;
    encoder_age = (Encoder_Estimate_Valid[EC25_MOTOR_NODE_ID] != 0U) ?
                  (uint32_t)(now - Encoder_Estimate_LastUpdateTick[EC25_MOTOR_NODE_ID]) : 0xFFFFFFFFU;

    if (Encoder_Estimate_Valid[EC25_MOTOR_NODE_ID] != 0U)
        (void)EC25_FormatFloat3(Encoder_Position_Estimate[EC25_MOTOR_NODE_ID],
                                encoder_text, sizeof(encoder_text));
    else
        (void)strncpy(encoder_text, "null", sizeof(encoder_text) - 1U);

    if (Velocity_Estimate_Valid[EC25_MOTOR_NODE_ID] != 0U)
        (void)EC25_FormatFloat3(Velocity_Estimate[EC25_MOTOR_NODE_ID],
                                velocity_text, sizeof(velocity_text));
    else
        (void)strncpy(velocity_text, "null", sizeof(velocity_text) - 1U);

    (void)EC25_FormatFloat3(ec25_mqtt_motor_target_rps,
                            target_text, sizeof(target_text));
    encoder_text[sizeof(encoder_text) - 1U] = '\0';
    velocity_text[sizeof(velocity_text) - 1U] = '\0';
    target_text[sizeof(target_text) - 1U] = '\0';

    payload_length = snprintf(ec25_mqtt_telemetry_payload,
                              sizeof(ec25_mqtt_telemetry_payload),
        "{\"node_id\":%u,\"axis_state\":%u,\"encoder_estimate_turns\":%s,"
        "\"velocity_rps\":%s,\"commanded_target_rps\":%s,"
        "\"encoder_valid\":%u,\"velocity_valid\":%u,"
        "\"odrive_error_id\":%lu,\"odrive_heartbeat_count\":%lu,"
        "\"encoder_age_ms\":%lu,\"odrive_heartbeat_age_ms\":%lu,"
        "\"odrive_heartbeat_valid\":%u,\"mcu_heartbeat\":%lu}",
        (unsigned int)EC25_MOTOR_NODE_ID,
        (unsigned int)Axis_State[EC25_MOTOR_NODE_ID],
        encoder_text, velocity_text, target_text,
        (unsigned int)Encoder_Estimate_Valid[EC25_MOTOR_NODE_ID],
        (unsigned int)Velocity_Estimate_Valid[EC25_MOTOR_NODE_ID],
        (unsigned long)ODrive_Error_ID[EC25_MOTOR_NODE_ID],
        (unsigned long)ODrive_HeartbeatCount[EC25_MOTOR_NODE_ID],
        (unsigned long)encoder_age,
        (unsigned long)heartbeat_age,
        (unsigned int)(((ODrive_HeartbeatCount[EC25_MOTOR_NODE_ID] != 0U) &&
                        (heartbeat_age <= 750U)) ? 1U : 0U),
        (unsigned long)ec25_mqtt_telemetry_heartbeat);

    if ((payload_length <= 0) ||
        ((uint16_t)payload_length >= sizeof(ec25_mqtt_telemetry_payload)))
    {
        ec25_mqtt_telemetry_publish_command_result = EC25_CMD_TX_ERROR;
        ec25_mqtt_telemetry_publish_fail_count++;
        return;
    }

    /* QMTPUB data mode: issue topic command, wait for '>', then send raw JSON
       bytes followed by Ctrl-Z. This permits JSON double quotes safely. */
    command_length = snprintf(ec25_mqtt_telemetry_at_command,
                              sizeof(ec25_mqtt_telemetry_at_command),
                              "AT+QMTPUB=0,0,0,0,\"%s\"\r\n",
                              EC25_MQTT_TELEMETRY_TOPIC);
    if ((command_length <= 0) ||
        ((uint16_t)command_length >= sizeof(ec25_mqtt_telemetry_at_command)))
    {
        ec25_mqtt_telemetry_publish_command_result = EC25_CMD_TX_ERROR;
        ec25_mqtt_telemetry_publish_fail_count++;
        return;
    }

    /* Do not start telemetry while another diagnostic AT transaction is active.
       The main loop serializes these calls; this function is invoked only there. */
    (void)strncpy(ec25_last_command, ec25_mqtt_telemetry_at_command,
                  sizeof(ec25_last_command) - 1U);
    ec25_last_command[sizeof(ec25_last_command) - 1U] = '\0';

    if (HAL_UART_Transmit(&huart4,
                          (uint8_t *)ec25_mqtt_telemetry_at_command,
                          (uint16_t)command_length, 500U) != HAL_OK)
    {
        ec25_mqtt_telemetry_publish_command_result = EC25_CMD_TX_ERROR;
        ec25_mqtt_telemetry_publish_fail_count++;
        return;
    }

    ec25_mqtt_telemetry_publish_attempt_count++;
    ec25_mqtt_telemetry_publish_command_result = EC25_CMD_NOT_RUN;
    ec25_mqtt_telemetry_publish_urc_seen = 0U;
    ec25_mqtt_telemetry_publish_result = -999;
    ec25_mqtt_telemetry_publish_state = EC25_MQTT_TELEMETRY_PUB_WAIT_PROMPT;
    ec25_mqtt_telemetry_state_tick = now;
}

/* --------------------------------------------------------------------------
 * Continuous MQTT RX parser.
 * Expected EC25 length-enabled URC:
 * +QMTRECV: 0,<msgid>,"<topic>",<payload_len>,"<payload>"
 * Also accepts the length-disabled form without <payload_len>.
 * Accepted numeric payload: signed integer velocity in RPS, -25..+25.
 *   positive = forward, zero = stop, negative = reverse.
 * -------------------------------------------------------------------------- */
static void EC25_ProcessMqttRxByte(uint8_t value)
{
    if ((value == '>') &&
        (ec25_mqtt_telemetry_publish_state == EC25_MQTT_TELEMETRY_PUB_WAIT_PROMPT))
    {
        EC25_MqttTelemetryHandlePrompt();
        return;
    }

    if (value == '\n')
    {
        if (ec25_mqtt_rx_line_length < sizeof(ec25_mqtt_rx_line))
        {
            ec25_mqtt_rx_line[ec25_mqtt_rx_line_length] = '\0';
            if (ec25_mqtt_rx_line_length != 0U)
            {
                ec25_mqtt_rx_line_count++;
                EC25_ProcessMqttReceiveLine(ec25_mqtt_rx_line);
            }
        }
        ec25_mqtt_rx_line_length = 0U;
        ec25_mqtt_rx_line[0] = '\0';
        return;
    }

    if (value == '\0') return;

    if (ec25_mqtt_rx_line_length < (EC25_MQTT_RX_LINE_SIZE - 1U))
    {
        ec25_mqtt_rx_line[ec25_mqtt_rx_line_length++] = (char)value;
    }
    else
    {
        ec25_mqtt_rx_line_overflow_count++;
        ec25_mqtt_rx_line_length = 0U;
        ec25_mqtt_rx_line[0] = '\0';
    }
}

static void EC25_ProcessMqttReceiveLine(const char *line)
{
    const char *p;
    const char *payload_field_start;
    char *endp;
    unsigned long client_index;
    unsigned long message_id;
    unsigned long declared_payload_length = 0UL;
    uint8_t have_length = 0U;
    char topic[128];
    char payload[32];
    uint16_t topic_length = 0U;
    uint16_t payload_length = 0U;

    if (line == NULL) return;

    /* Publish completion URC for our periodic telemetry messages. */
    if ((strstr(line, "+QMTPUB:") != NULL) &&
        (ec25_mqtt_telemetry_publish_state != EC25_MQTT_TELEMETRY_PUB_IDLE))
    {
        int16_t publish_fields[4];
        uint8_t publish_field_count;
        if ((EC25_ParseMqttUrcFields(line, "+QMTPUB:", publish_fields,
                                     4U, &publish_field_count) != 0U) &&
            (publish_field_count >= 3U) &&
            (publish_fields[0] == (int16_t)EC25_MQTT_CLIENT_INDEX))
        {
            ec25_mqtt_telemetry_publish_urc_seen = 1U;
            ec25_mqtt_telemetry_publish_result = publish_fields[2];
            if (publish_fields[2] == 0)
            {
                uint32_t success_now = HAL_GetTick();
                ec25_mqtt_telemetry_publish_success_count++;
                if (ec25_mqtt_telemetry_last_success_tick != 0U)
                {
                    uint32_t success_interval =
                        (uint32_t)(success_now - ec25_mqtt_telemetry_last_success_tick);
                    ec25_mqtt_telemetry_last_success_interval_ms = success_interval;
                    if ((ec25_mqtt_telemetry_min_success_interval_ms == 0U) ||
                        (success_interval < ec25_mqtt_telemetry_min_success_interval_ms))
                    {
                        ec25_mqtt_telemetry_min_success_interval_ms = success_interval;
                    }
                    if (success_interval > ec25_mqtt_telemetry_max_success_interval_ms)
                    {
                        ec25_mqtt_telemetry_max_success_interval_ms = success_interval;
                    }
                }
                ec25_mqtt_telemetry_last_success_tick = success_now;
            }
            else
            {
                ec25_mqtt_telemetry_publish_fail_count++;
            }
            ec25_mqtt_telemetry_publish_state = EC25_MQTT_TELEMETRY_PUB_IDLE;
        }
        return;
    }

    if ((ec25_mqtt_telemetry_publish_state == EC25_MQTT_TELEMETRY_PUB_WAIT_OK) &&
        (strstr(line, "OK") != NULL))
    {
        ec25_mqtt_telemetry_publish_command_result = EC25_CMD_OK;
        ec25_mqtt_telemetry_publish_state = EC25_MQTT_TELEMETRY_PUB_WAIT_URC;
        ec25_mqtt_telemetry_state_tick = HAL_GetTick();
        return;
    }

    if (((ec25_mqtt_telemetry_publish_state == EC25_MQTT_TELEMETRY_PUB_WAIT_OK) ||
         (ec25_mqtt_telemetry_publish_state == EC25_MQTT_TELEMETRY_PUB_WAIT_URC)) &&
        ((strstr(line, "ERROR") != NULL) || (strstr(line, "+CME ERROR:") != NULL)))
    {
        ec25_mqtt_telemetry_publish_command_result = EC25_CMD_MODEM_ERROR;
        ec25_mqtt_telemetry_publish_fail_count++;
        ec25_mqtt_telemetry_publish_state = EC25_MQTT_TELEMETRY_PUB_IDLE;
        return;
    }

    if (strstr(line, "+QMTSTAT: 0,") != NULL)
    {
        ec25_mqtt_link_lost_urc_seen = 1U;
        ec25_mqtt_session_connected = 0U;
        if (ec25_mqtt_telemetry_publish_state != EC25_MQTT_TELEMETRY_PUB_IDLE)
        {
            ec25_mqtt_telemetry_publish_fail_count++;
            ec25_mqtt_telemetry_publish_state = EC25_MQTT_TELEMETRY_PUB_IDLE;
        }
        return;
    }

    p = strstr(line, "+QMTRECV:");
    if (p == NULL) return;
    p += strlen("+QMTRECV:");
    while ((*p == ' ') || (*p == '\t')) p++;

    client_index = strtoul(p, &endp, 10);
    if ((endp == p) || (client_index != EC25_MQTT_CLIENT_INDEX)) return;
    p = endp;
    while ((*p == ' ') || (*p == '\t')) p++;
    if (*p++ != ',') return;
    while ((*p == ' ') || (*p == '\t')) p++;

    message_id = strtoul(p, &endp, 10);
    if (endp == p) return;
    (void)message_id;
    p = endp;
    while ((*p == ' ') || (*p == '\t')) p++;
    if (*p++ != ',') return;
    while ((*p == ' ') || (*p == '\t')) p++;
    if (*p++ != '"') return;

    while ((*p != '\0') && (*p != '"') &&
           (topic_length < (sizeof(topic) - 1U)))
    {
        topic[topic_length++] = *p++;
    }
    topic[topic_length] = '\0';
    if (*p != '"') return;
    p++;
    while ((*p == ' ') || (*p == '\t')) p++;
    if (*p++ != ',') return;
    while ((*p == ' ') || (*p == '\t')) p++;

    /* Newer receive/mode URCs include a decimal payload length before payload.
       Preserve the pointer so unlengthened numeric payloads (e.g. "12") are
       not accidentally consumed as the length field. */
    payload_field_start = p;
    if ((*p >= '0') && (*p <= '9'))
    {
        declared_payload_length = strtoul(p, &endp, 10);
        if (endp != p)
        {
            p = endp;
            while ((*p == ' ') || (*p == '\t')) p++;
            if (*p == ',')
            {
                have_length = 1U;
                p++;
                while ((*p == ' ') || (*p == '\t')) p++;
            }
            else
            {
                p = payload_field_start;
            }
        }
    }

    if (*p == '"')
    {
        p++;
        while ((*p != '\0') && (*p != '"') &&
               (payload_length < (sizeof(payload) - 1U)))
        {
            payload[payload_length++] = *p++;
        }
    }
    else
    {
        while ((*p != '\0') && (*p != '\r') && (*p != '\n') &&
               (payload_length < (sizeof(payload) - 1U)))
        {
            payload[payload_length++] = *p++;
        }
    }
    payload[payload_length] = '\0';

    if (strcmp(topic, EC25_MQTT_TEST_TOPIC) != 0) return;
    if ((have_length != 0U) &&
        (declared_payload_length != (unsigned long)payload_length))
    {
        ec25_mqtt_motor_invalid_command_count++;
        return;
    }

    (void)strncpy(ec25_mqtt_received_urc_response, line,
                  sizeof(ec25_mqtt_received_urc_response) - 1U);
    ec25_mqtt_received_urc_response[sizeof(ec25_mqtt_received_urc_response) - 1U] = '\0';
    ec25_mqtt_receive_urc_seen = 1U;
    ec25_mqtt_receive_test_passed = 1U;
    ec25_mqtt_receive_wait_complete = 1U;
    ec25_mqtt_receive_wait_active = 0U;

    /* Accept one signed integer speed command from -25 to +25 RPS.
       Examples: 12 = forward 12 RPS, -8 = reverse 8 RPS, 0 = STOP.
       The newest valid value replaces any older pending value. */
    {
        char *payload_end;
        long requested_rps;
        requested_rps = strtol(payload, &payload_end, 10);
        while ((*payload_end == ' ') || (*payload_end == '\t') ||
               (*payload_end == '\r'))
        {
            payload_end++;
        }

        if ((payload_end != payload) && (*payload_end == '\0') &&
            (requested_rps >= -25L) && (requested_rps <= 25L))
        {
            ec25_mqtt_motor_pending_target_rps = (float)requested_rps;
            ec25_mqtt_motor_command_pending = EC25_MOTOR_CMD_PENDING_SPEED;
            ec25_mqtt_motor_command_last_rps = (int16_t)requested_rps;
            ec25_mqtt_motor_command_last =
                (requested_rps == 0L) ? 0U :
                ((requested_rps > 0L) ? 1U : 2U);
            ec25_mqtt_motor_command_rx_count++;
        }
        else
        {
            ec25_mqtt_motor_invalid_command_count++;
        }
    }
}

static void EC25_StopRemoteMotor(uint8_t reason)
{
    /* STOP is persistent: command zero immediately and repeat it every second. */
    ec25_mqtt_motor_command_state = EC25_MOTOR_CMD_STOP;
    ec25_mqtt_motor_target_rps = 0.0f;
    ec25_mqtt_motor_pending_target_rps = 0.0f;
    ec25_mqtt_motor_command_pending = EC25_MOTOR_CMD_NONE;
    odrive_set_velocity_repeat(EC25_MOTOR_NODE_ID, 0.0f, 3U);
    ec25_mqtt_motor_run_active = 0U;
    ec25_mqtt_motor_last_velocity_command = 0.0f;
    ec25_mqtt_motor_stop_reason = reason;
    ec25_mqtt_motor_last_setpoint_tick = HAL_GetTick();
    ec25_mqtt_motor_stop_count++;
}

static void EC25_ProcessRemoteMotorCommand(void)
{
    uint8_t pending_command;
    uint32_t heartbeat_age;
    float requested_velocity_rps;

    pending_command = ec25_mqtt_motor_command_pending;
    if (pending_command == EC25_MOTOR_CMD_NONE) return;
    ec25_mqtt_motor_command_pending = EC25_MOTOR_CMD_NONE;

    if (pending_command != EC25_MOTOR_CMD_PENDING_SPEED) return;

    requested_velocity_rps = ec25_mqtt_motor_pending_target_rps;
    if ((requested_velocity_rps < -EC25_MOTOR_MAX_RPS) ||
        (requested_velocity_rps > EC25_MOTOR_MAX_RPS))
    {
        ec25_mqtt_motor_invalid_command_count++;
        return;
    }

    /* Zero is a stop request and is always accepted. */
    if (requested_velocity_rps == 0.0f)
    {
        ec25_mqtt_motor_command_last_rps = 0;
        EC25_StopRemoteMotor(1U);
        return;
    }

#if (EC25_MOTOR_REMOTE_START_ENABLE == 0U)
    /* Nonzero speed is intentionally blocked until a private authenticated
       TLS broker and physical local-enable/E-stop chain are commissioned. */
    ec25_mqtt_motor_command_reject_reason = 5U;
    ec25_mqtt_motor_command_reject_count++;
#else
    if (ec25_mqtt_motor_local_enable == 0U)
    {
        ec25_mqtt_motor_command_reject_reason = 1U; /* local test gate is OFF */
        ec25_mqtt_motor_command_reject_count++;
        return;
    }
    if ((ec25_mqtt_session_connected == 0U) ||
        (ec25_mqtt_link_lost_urc_seen != 0U))
    {
        ec25_mqtt_motor_command_reject_reason = 2U; /* MQTT session unavailable */
        ec25_mqtt_motor_command_reject_count++;
        return;
    }
    if ((Axis_State[EC25_MOTOR_NODE_ID] != 8U) ||
        (ODrive_Error_ID[EC25_MOTOR_NODE_ID] != 0U))
    {
        ec25_mqtt_motor_command_reject_reason = 3U; /* ODrive not healthy/closed-loop */
        ec25_mqtt_motor_command_reject_count++;
        return;
    }

    heartbeat_age = (uint32_t)(HAL_GetTick() -
                               ODrive_LastHeartbeatTick[EC25_MOTOR_NODE_ID]);
    if ((ODrive_HeartbeatCount[EC25_MOTOR_NODE_ID] == 0U) ||
        (heartbeat_age > 1250U))
    {
        ec25_mqtt_motor_command_reject_reason = 4U; /* stale ODrive heartbeat */
        ec25_mqtt_motor_command_reject_count++;
        return;
    }

    ec25_mqtt_motor_command_reject_reason = 0U;
    ec25_mqtt_motor_command_state =
        (requested_velocity_rps > 0.0f) ? EC25_MOTOR_CMD_FORWARD : EC25_MOTOR_CMD_REVERSE;
    ec25_mqtt_motor_target_rps = requested_velocity_rps;
    ec25_mqtt_motor_run_active = 1U;
    ec25_mqtt_motor_last_command_tick = HAL_GetTick();
    odrive_set_velocity(EC25_MOTOR_NODE_ID, ec25_mqtt_motor_target_rps);
    ec25_mqtt_motor_last_velocity_command = ec25_mqtt_motor_target_rps;
    ec25_mqtt_motor_last_setpoint_tick = HAL_GetTick();
    ec25_mqtt_motor_start_count++;
#endif
}

static void EC25_RemoteMotorService(void)
{
    uint32_t now;
    uint32_t heartbeat_age;

    now = HAL_GetTick();
    heartbeat_age = (uint32_t)(now - ODrive_LastHeartbeatTick[EC25_MOTOR_NODE_ID]);
    odrive_node1_remote_ready =
        ((ODrive_HeartbeatCount[EC25_MOTOR_NODE_ID] != 0U) &&
         (Axis_State[EC25_MOTOR_NODE_ID] == 8U) &&
         (ODrive_Error_ID[EC25_MOTOR_NODE_ID] == 0U)) ? 1U : 0U;

    /* Nonzero speed remains active until a new MQTT value arrives. Independent
       connection, local-enable, axis-state and heartbeat protections remain. */
    if (ec25_mqtt_motor_command_state != EC25_MOTOR_CMD_STOP)
    {
        if (ec25_mqtt_motor_local_enable == 0U)
        {
            EC25_StopRemoteMotor(5U);
            return;
        }
        if ((ec25_mqtt_session_connected == 0U) ||
            (ec25_mqtt_link_lost_urc_seen != 0U))
        {
            EC25_StopRemoteMotor(6U);
            return;
        }
        if ((Axis_State[EC25_MOTOR_NODE_ID] != 8U) ||
            (ODrive_Error_ID[EC25_MOTOR_NODE_ID] != 0U))
        {
            EC25_StopRemoteMotor(8U);
            return;
        }

        heartbeat_age = (uint32_t)(now - ODrive_LastHeartbeatTick[EC25_MOTOR_NODE_ID]);
        if ((ODrive_HeartbeatCount[EC25_MOTOR_NODE_ID] == 0U) ||
            (heartbeat_age > 1250U))
        {
            EC25_StopRemoteMotor(9U);
            return;
        }
    }

    /* Repeat the current signed velocity (including zero) every 1000 ms. */
    if ((uint32_t)(now - ec25_mqtt_motor_last_setpoint_tick) >=
        EC25_MOTOR_SETPOINT_REFRESH_MS)
    {
        if ((ec25_mqtt_motor_command_state != EC25_MOTOR_CMD_STOP) &&
            (ec25_mqtt_motor_command_state != EC25_MOTOR_CMD_FORWARD) &&
            (ec25_mqtt_motor_command_state != EC25_MOTOR_CMD_REVERSE))
        {
            EC25_StopRemoteMotor(10U);
            return;
        }

        odrive_set_velocity(EC25_MOTOR_NODE_ID, ec25_mqtt_motor_target_rps);
        ec25_mqtt_motor_last_velocity_command = ec25_mqtt_motor_target_rps;
        ec25_mqtt_motor_last_setpoint_tick = now;
        ec25_mqtt_motor_setpoint_repeat_count++;
    }
}


/* USER CODE END 0 */

	/**
		* @brief  The application entry point.
		* @retval int
		*/
	int main(void)
	{
		HAL_Init();
		SystemClock_Config();

		/* Preserve all original ODrive/mower peripheral initialization. */
		MX_GPIO_Init();
		MX_DMA_Init();
		MX_CAN1_Init();
		MX_CAN2_Init();
		MX_SPI1_Init();
		MX_UART4_Init();
		MX_UART5_Init();
		MX_TIM14_Init();
		MX_I2C1_Init();

		/* Start existing ODrive temperature polling and CAN2 reception. */
		HAL_TIM_Base_Start_IT(&htim14);
		if (HAL_CAN_Start(&hcan2) != HAL_OK) Error_Handler();
		if (HAL_CAN_ActivateNotification(&hcan2, CAN_IT_RX_FIFO1_MSG_PENDING) != HAL_OK)
		{
			Error_Handler();
		}

		/* Preserve the existing UART5 joystick/TAB input. */
		HAL_UART_Receive_IT(&huart5, rx_buffer, 1U);
		last_uart_time = HAL_GetTick();

		/* Start EC25 UART4 interrupt reception before powering the modem. */
		EC25_StartUartReceiver();

		/* Initialize ODrive node 1 as in the supplied motor-control reference.
		   IMPORTANT: never apply a nonzero velocity during boot. */
		HAL_Delay(4000U);
		odrive_clear_errors(EC25_MOTOR_NODE_ID);
		HAL_Delay(1000U);
		odrive_set_state(EC25_MOTOR_NODE_ID, 8U);
		HAL_Delay(250U);
		odrive_set_velocity_repeat(EC25_MOTOR_NODE_ID, 0.0f, 3U);
		ec25_mqtt_motor_run_active = 0U;
		ec25_mqtt_motor_command_state = EC25_MOTOR_CMD_STOP;
		ec25_mqtt_motor_target_rps = 0.0f;
		ec25_mqtt_motor_local_enable = 0U; /* Software arming gate; not a physical E-stop. */

		/* Bring up the modem and reproduce the verified network/MQTT sequence. */
		EC25_PowerOn();
		EC25_ClearRxRing();
		EC25_RunLTERegistrationTest();
		EC25_RunPDPContextTest();
		EC25_RunDnsTest();
		EC25_RunTcpTest();
		EC25_RunMqttSupportTest();
		EC25_RunMqttConnectionTest();
		ec25_mqtt_telemetry_last_publish_tick = HAL_GetTick();

		/* MQTT command state is latched. The selected +5/0/-5 RPS CAN setpoint
		   is sent immediately on a new command and repeated every 1000 ms. */
		EC25_StopRemoteMotor(0U);

		while (1)
		{
			EC25_ServiceUartReceiver();
			EC25_ServiceIdleRx();

			/* Handle parsed MQTT commands in main context, never in an ISR. */
			EC25_ProcessRemoteMotorCommand();
			EC25_RemoteMotorService();

			/* If a QMTSTAT URC or other session loss is detected, stop is immediate. */
			if ((ec25_mqtt_motor_run_active != 0U) &&
			    ((ec25_mqtt_session_connected == 0U) ||
			     (ec25_mqtt_link_lost_urc_seen != 0U)))
			{
				EC25_StopRemoteMotor(6U);
			}

			/* Keep other AT diagnostic transactions serialized with telemetry publishing. */
			if (ec25_mqtt_telemetry_publish_state == EC25_MQTT_TELEMETRY_PUB_IDLE)
			{
			/* Existing diagnostics can be repeated without rebooting the modem. */
			if (ec25_run_pdp_request != 0U)
			{
				ec25_run_pdp_request = 0U;
				EC25_RunPDPContextTest();
			}
			if (ec25_run_dns_request != 0U)
			{
				ec25_run_dns_request = 0U;
				EC25_RunDnsTest();
			}
			if (ec25_run_tcp_request != 0U)
			{
				ec25_run_tcp_request = 0U;
				EC25_RunTcpTest();
			}
			if (ec25_run_mqtt_publish_request != 0U)
			{
				ec25_run_mqtt_publish_request = 0U;
				EC25_RunMqttPublishTest();
			}
			if ((ec25_run_mqtt_connection_request != 0U) &&
			    (ec25_mqtt_session_connected == 0U) &&
			    (ec25_mqtt_motor_run_active == 0U))
			{
				ec25_run_mqtt_connection_request = 0U;
				EC25_RunMqttConnectionTest();
				ec25_mqtt_telemetry_last_publish_tick = HAL_GetTick();
			}
			}

			/* Target axis/encoder/velocity and MQTT heartbeat publication every 100 ms.
			   The non-blocking state machine allows only one QMTPUB transaction at a time;
			   actual throughput depends on EC25/broker response latency. */
			EC25_MqttTelemetryService();

			/* Keep the existing BMS polling active; it is independent of MQTT motor control. */
			Battery_Update();
			HAL_Delay(5U);
		}
	}

	/**
		* @brief System Clock Configuration
		* @retval None
		*/
	void SystemClock_Config(void)
	{
		RCC_OscInitTypeDef RCC_OscInitStruct = {0};
		RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

		/** Configure the main internal regulator output voltage
		*/
		__HAL_RCC_PWR_CLK_ENABLE();
		__HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

		/** Initializes the RCC Oscillators according to the specified parameters
		* in the RCC_OscInitTypeDef structure.
		*/
		RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
		RCC_OscInitStruct.HSEState = RCC_HSE_ON;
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

		/** Activate the Over-Drive mode
		*/
		if (HAL_PWREx_EnableOverDrive() != HAL_OK)
		{
			Error_Handler();
		}

		/** Initializes the CPU, AHB and APB buses clocks
		*/
		RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
																|RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
		RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
		RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
		RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
		RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

		if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
		{
			Error_Handler();
		}
	}

	/**
		* @brief CAN1 Initialization Function
		* @param None
		* @retval None
		*/
	static void MX_CAN1_Init(void)
	{

		/* USER CODE BEGIN CAN1_Init 0 */

		/* USER CODE END CAN1_Init 0 */

		/* USER CODE BEGIN CAN1_Init 1 */

		/* USER CODE END CAN1_Init 1 */
		hcan1.Instance = CAN1;
		hcan1.Init.Prescaler = 6;   /* BMS default: 500 kbps */
		hcan1.Init.Mode = CAN_MODE_NORMAL;
		hcan1.Init.SyncJumpWidth = CAN_SJW_1TQ;
		hcan1.Init.TimeSeg1 = CAN_BS1_11TQ;
		hcan1.Init.TimeSeg2 = CAN_BS2_3TQ;
		hcan1.Init.TimeTriggeredMode = ENABLE;
		hcan1.Init.AutoBusOff = DISABLE;
		hcan1.Init.AutoWakeUp = DISABLE;
		hcan1.Init.AutoRetransmission = ENABLE;
		hcan1.Init.ReceiveFifoLocked = DISABLE;
		hcan1.Init.TransmitFifoPriority = DISABLE;
		if (HAL_CAN_Init(&hcan1) != HAL_OK)
		{
			Error_Handler();
		}
		/* USER CODE BEGIN CAN1_Init 2 */
				CAN_FilterTypeDef canfilterconfig;

		canfilterconfig.FilterActivation = CAN_FILTER_ENABLE;
		canfilterconfig.FilterBank = 0;	// which filter bank to use from the assigned ones
		canfilterconfig.FilterFIFOAssignment = CAN_FILTER_FIFO0;
		canfilterconfig.FilterIdHigh = 0x000<<5;
		canfilterconfig.FilterIdLow = 0;
		canfilterconfig.FilterMaskIdHigh = 0x000<<5;
		canfilterconfig.FilterMaskIdLow = 0x0000;
		canfilterconfig.FilterMode = CAN_FILTERMODE_IDMASK;
		canfilterconfig.FilterScale = CAN_FILTERSCALE_32BIT;
		canfilterconfig.SlaveStartFilterBank = 14; //14 // how many filters to assign to the CAN1 (master can)

		HAL_CAN_ConfigFilter(&hcan1, &canfilterconfig);

		/* USER CODE END CAN1_Init 2 */

	}

	/**
		* @brief CAN2 Initialization Function
		* @param None
		* @retval None
		*/
	static void MX_CAN2_Init(void)
	{

		/* USER CODE BEGIN CAN2_Init 0 */

		/* USER CODE END CAN2_Init 0 */

		/* USER CODE BEGIN CAN2_Init 1 */

		/* USER CODE END CAN2_Init 1 */
		hcan2.Instance = CAN2;
		hcan2.Init.Prescaler = 12; /* 45 MHz / (12 x 15 TQ) = 250 kbps */
		hcan2.Init.Mode = CAN_MODE_NORMAL;
		hcan2.Init.SyncJumpWidth = CAN_SJW_1TQ;
		hcan2.Init.TimeSeg1 = CAN_BS1_11TQ;
		hcan2.Init.TimeSeg2 = CAN_BS2_3TQ;
		hcan2.Init.TimeTriggeredMode = ENABLE;
		hcan2.Init.AutoBusOff = DISABLE;
		hcan2.Init.AutoWakeUp = DISABLE;
		hcan2.Init.AutoRetransmission = ENABLE;
		hcan2.Init.ReceiveFifoLocked = DISABLE;
		hcan2.Init.TransmitFifoPriority = DISABLE;
		if (HAL_CAN_Init(&hcan2) != HAL_OK)
		{
			Error_Handler();
		}
		/* USER CODE BEGIN CAN2_Init 2 */
		
		CAN_FilterTypeDef canfilterconfig2;

		canfilterconfig2.FilterActivation = CAN_FILTER_ENABLE;
		canfilterconfig2.FilterBank = 14; //14 // which filter bank to use from the assigned ones
		canfilterconfig2.FilterFIFOAssignment = CAN_FILTER_FIFO1;
		canfilterconfig2.FilterIdHigh = 0x000<<5;
		canfilterconfig2.FilterIdLow = 0;
		canfilterconfig2.FilterMaskIdHigh = 0x000<<5;
		canfilterconfig2.FilterMaskIdLow = 0x0000;
		canfilterconfig2.FilterMode = CAN_FILTERMODE_IDMASK;
		canfilterconfig2.FilterScale = CAN_FILTERSCALE_32BIT;
		canfilterconfig2.SlaveStartFilterBank = 14;//14	// how many filters to assign to the CAN1 (master can)

		HAL_CAN_ConfigFilter(&hcan2, &canfilterconfig2);

		/* USER CODE END CAN2_Init 2 */

	}

	/**
		* @brief I2C1 Initialization Function
		* @param None
		* @retval None
		*/
	static void MX_I2C1_Init(void)
	{

		/* USER CODE BEGIN I2C1_Init 0 */

		/* USER CODE END I2C1_Init 0 */

		/* USER CODE BEGIN I2C1_Init 1 */

		/* USER CODE END I2C1_Init 1 */
		hi2c1.Instance = I2C1;
		hi2c1.Init.ClockSpeed = 100000;
		hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
		hi2c1.Init.OwnAddress1 = 0;
		hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
		hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
		hi2c1.Init.OwnAddress2 = 0;
		hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
		hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
		if (HAL_I2C_Init(&hi2c1) != HAL_OK)
		{
			Error_Handler();
		}
		/* USER CODE BEGIN I2C1_Init 2 */

		/* USER CODE END I2C1_Init 2 */

	}

	/**
		* @brief SPI1 Initialization Function
		* @param None
		* @retval None
		*/
	static void MX_SPI1_Init(void)
	{

		/* USER CODE BEGIN SPI1_Init 0 */

		/* USER CODE END SPI1_Init 0 */

		/* USER CODE BEGIN SPI1_Init 1 */

		/* USER CODE END SPI1_Init 1 */
		/* SPI1 parameter configuration*/
		hspi1.Instance = SPI1;
		hspi1.Init.Mode = SPI_MODE_MASTER;
		hspi1.Init.Direction = SPI_DIRECTION_2LINES;
		hspi1.Init.DataSize = SPI_DATASIZE_8BIT;
		hspi1.Init.CLKPolarity = SPI_POLARITY_LOW;
		hspi1.Init.CLKPhase = SPI_PHASE_1EDGE;
		hspi1.Init.NSS = SPI_NSS_SOFT;
		hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_2;
		hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
		hspi1.Init.TIMode = SPI_TIMODE_DISABLE;
		hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
		hspi1.Init.CRCPolynomial = 10;
		if (HAL_SPI_Init(&hspi1) != HAL_OK)
		{
			Error_Handler();
		}
		/* USER CODE BEGIN SPI1_Init 2 */

		/* USER CODE END SPI1_Init 2 */

	}

	/**
		* @brief TIM14 Initialization Function
		* @param None
		* @retval None
		*/
	static void MX_TIM14_Init(void)
	{

		/* USER CODE BEGIN TIM14_Init 0 */

		/* USER CODE END TIM14_Init 0 */

		/* USER CODE BEGIN TIM14_Init 1 */

		/* USER CODE END TIM14_Init 1 */
		htim14.Instance = TIM14;
		htim14.Init.Prescaler = 9000-1;
		htim14.Init.CounterMode = TIM_COUNTERMODE_UP;
		htim14.Init.Period = 1000-1;
		htim14.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
		htim14.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
		if (HAL_TIM_Base_Init(&htim14) != HAL_OK)
		{
			Error_Handler();
		}
		/* USER CODE BEGIN TIM14_Init 2 */

		/* USER CODE END TIM14_Init 2 */

	}

	/**
		* @brief UART4 Initialization Function
		* @param None
		* @retval None
		*/
	static void MX_UART4_Init(void)
	{

		/* USER CODE BEGIN UART4_Init 0 */

		/* USER CODE END UART4_Init 0 */

		/* USER CODE BEGIN UART4_Init 1 */

		/* USER CODE END UART4_Init 1 */
		huart4.Instance = UART4;
		huart4.Init.BaudRate = 115200;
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
		/* USER CODE BEGIN UART4_Init 2 */

		/* USER CODE END UART4_Init 2 */

	}

	/**
		* @brief UART5 Initialization Function
		* @param None
		* @retval None
		*/
	static void MX_UART5_Init(void)
	{

		/* USER CODE BEGIN UART5_Init 0 */

		/* USER CODE END UART5_Init 0 */

		/* USER CODE BEGIN UART5_Init 1 */

		/* USER CODE END UART5_Init 1 */
		huart5.Instance = UART5;
		huart5.Init.BaudRate = 115200;
		huart5.Init.WordLength = UART_WORDLENGTH_8B;
		huart5.Init.StopBits = UART_STOPBITS_1;
		huart5.Init.Parity = UART_PARITY_NONE;
		huart5.Init.Mode = UART_MODE_TX_RX;
		huart5.Init.HwFlowCtl = UART_HWCONTROL_NONE;
		huart5.Init.OverSampling = UART_OVERSAMPLING_16;
		if (HAL_UART_Init(&huart5) != HAL_OK)
		{
			Error_Handler();
		}
		/* USER CODE BEGIN UART5_Init 2 */

		/* USER CODE END UART5_Init 2 */

	}

	/**
		* Enable DMA controller clock
		*/
	static void MX_DMA_Init(void)
	{

		/* DMA controller clock enable */
		__HAL_RCC_DMA1_CLK_ENABLE();

		/* DMA interrupt init */
		/* DMA1_Stream2_IRQn interrupt configuration */
		HAL_NVIC_SetPriority(DMA1_Stream2_IRQn, 0, 0);
		HAL_NVIC_EnableIRQ(DMA1_Stream2_IRQn);
		/* DMA1_Stream4_IRQn interrupt configuration */
		HAL_NVIC_SetPriority(DMA1_Stream4_IRQn, 0, 0);
		HAL_NVIC_EnableIRQ(DMA1_Stream4_IRQn);
		/* DMA1_Stream7_IRQn interrupt configuration */
		HAL_NVIC_SetPriority(DMA1_Stream7_IRQn, 0, 0);
		HAL_NVIC_EnableIRQ(DMA1_Stream7_IRQn);

	}

	/**
		* @brief GPIO Initialization Function
		* @param None
		* @retval None
		*/
	static void MX_GPIO_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    /* Enable the ports used by the EC25 controls and the existing peripherals. */
    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_GPIOH_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOD_CLK_ENABLE();

    /* EC25 safe power-up state:
       PC1 HIGH disables the EC25 VBAT regulator;
       PC0/PC2/PC3/PC4/PC5 LOW leave control transistors inactive. */
    HAL_GPIO_WritePin(GPIOC,
                      GPIO_PIN_0 | GPIO_PIN_2 | GPIO_PIN_3 |
                      GPIO_PIN_4 | GPIO_PIN_5 | GPIO_PIN_8,
                      GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_1, GPIO_PIN_SET);

    /* PC0..PC5 are EC25 control outputs. PC8 is the existing user LED used
       by the modem/MQTT diagnostics. These use direct STM32 pin constants so
       this source does not depend on GPIO label names from another CubeMX
       project's main.h. */
    GPIO_InitStruct.Pin = GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_2 |
                          GPIO_PIN_3 | GPIO_PIN_4 | GPIO_PIN_5 |
                          GPIO_PIN_8;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

    /* The former generated ODrive-reference GPIO block used project-specific
       labels (Blue_LED_Pin, SPI1_CS_Pin, Custom_Pin_x, UART_State_Pin and
       UART5_State_Pin) that are not defined by this Main_Mcu_v3 main.h.
       Those signals are not referenced elsewhere in this integrated source.
       Their initialization is intentionally omitted rather than guessing
       physical pin mappings. Add them back only after mapping them to the
       actual Main_Mcu_v3 schematic and main.h definitions. */
}

	/* USER CODE BEGIN 4 */

	/* USER CODE END 4 */

	/**
		* @brief  This function is executed in case of error occurrence.
		* @retval None
		*/
	void Error_Handler(void)
	{
		/* USER CODE BEGIN Error_Handler_Debug */
		/* User can add his own implementation to report the HAL error return state */
		__disable_irq();
		while (1)
		{
		}
		/* USER CODE END Error_Handler_Debug */
	}

	#ifdef  USE_FULL_ASSERT
	/**
		* @brief  Reports the name of the source file and the source line number
		*         where the assert_param error has occurred.
		* @param  file: pointer to the source file name
		* @param  line: assert_param error line source number
		* @retval None
		*/
	void assert_failed(uint8_t *file, uint32_t line)
	{
		/* USER CODE BEGIN 6 */
		/* User can add his own implementation to report the file name and line number,
			 ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
		/* USER CODE END 6 */
	}
	#endif /* USE_FULL_ASSERT */
