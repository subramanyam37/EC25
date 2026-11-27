/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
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

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "string.h"
#include "stdlib.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define RESPONSE_SIZE 100
#define PHONE_NUMBER "+916369476514"
#define MESSAGE "Sample message"
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
SPI_HandleTypeDef hspi1;

UART_HandleTypeDef huart1;

/* USER CODE BEGIN PV */
//char response[100],data[2]="AT";
uint8_t ctrlZ= 0x1A,test=0;;int signalQuality,Send_Msg=0;
char at_cmd[] = "AT\r\n",cmgf[]="AT+CMGF=1\r\n",cmgs[]="AT+CMGS=\"+916369476514\"\r\n",message[100]="Check100",cfun[]="AT+CFUN=1,1\r\n";char csq_cmd[] = "AT+CSQ\r\n",qicsgp[]="AT+QICSGP\r\n";
  uint8_t response[RESPONSE_SIZE] = {0};volatile uint8_t uart_ready = 0;
volatile uint8_t command_ready = 0;
	char qicsgp_cmd[] = "AT+QICSGP=1,1,\"www\",\"\",\"\",1,\"\",1\r\n"; // Replace "www" with the correct APN
char qiact_cmd[] = "AT+QIACT=1\r\n";
char qhttpcfg_contextid_cmd[] = "AT+QHTTPCFG=\"contextid\",1\r\n";
char qhttpcfg_contenttype_cmd[] = "AT+QHTTPCFG=\"contenttype\",4\r\n"; // 4 for application/json
char qhttpcfg_requestheader_cmd[] = "AT+QHTTPCFG=\"requestheader\",1\r\n";
char qhttpcfg_user_agent_cmd[] = "AT+QHTTPCFG=\"header\",\"User  -Agent: QUECTEL_MODULE\"\r\n";
char qhttpcfg_content_type_cmd[] = "AT+QHTTPCFG=\"header\",\"Content-Type: application/json\"\r\n";
char qhttpurl_cmd[] = "AT+QHTTPURL=62,60\r\n";
char http_url[] = "http://hnsaiservices.io/signalr/api/SignalR/1.0/SendSignalRData\r\n";
char qhttppost_cmd[] = "AT+QHTTPPOST=1020,60,60\r\n"; // Ensure 1020 matches the actual length of your JSON data
//const char *post_data[] = "{\"telemetry\":{\"engine_coolant_temperature\":{\"value\":57,\"unit\":\"degC\"},\"engine_speed\":{\"value\":1580,\"unit\":\"rpm\"},\"vehicle_speed\":{\"value\":39,\"unit\":\"kmph\"},\"intake_air_temperature\":{\"value\":110,\"unit\":\"degC\"},\"throttle_position\":{\"value\":40,\"unit\":\"%\"},\"run_time_since_engine_start\":{\"value\":6535,\"unit\":\"seconds\"},\"fuel_tank_level_input\":{\"value\":65,\"unit\":\"%\"},\"accelerator_pedal_position_d\":{\"value\":23,\"unit\":\"%\"},\"accelerator_pedal_position_E\":{\"value\":21,\"unit\":\"%\"},\"fuel_type\":{\"value\":1,\"unit\":\"Encoded\"},\"engine_oil_temperature\":{\"value\":21,\"unit\":\"%\"},\"odometer\":{\"value\":24356,\"unit\":\"km\"},\"timestamp\":1650339823},\"location\":{\"latitude\":18.4482,\"longitude\":73.83092,\"heading\":0,\"elevation\":616,\"timestamp\":1650339824},\"timestamp\":1650525662}";
 const char post_data[] = "{"
    "\"telemetry\":{"
    "\"engine_coolant_temperature\":{\"value\":57,\"unit\":\"degC\"},"
    "\"engine_speed\":{\"value\":1580,\"unit\":\"rpm\"},"
    "\"vehicle_speed\":{\"value\":39,\"unit\":\"kmph\"},"
    "\"intake_air_temperature\":{\"value\":110,\"unit\":\"degC\"},"
    "\"throttle_position\":{\"value\":40,\"unit\":\"%\"},"
    "\"run_time_since_engine_start\":{\"value\":6535,\"unit\":\"seconds\"},"
    "\"fuel_tank_level_input\":{\"value\":65,\"unit\":\"%\"},"
    "\"accelerator_pedal_position_d\":{\"value\":23,\"unit\":\"%\"},"
    "\"accelerator_pedal_position_E\":{\"value\":21,\"unit\":\"%\"},"
    "\"fuel_type\":{\"value\":1,\"unit\":\"Encoded\"},"
    "\"engine_oil_temperature\":{\"value\":21,\"unit\":\"%\"},"
    "\"odometer\":{\"value\":24356,\"unit\":\"km\"},"
    "\"timestamp\":1650339823},"
    "\"location\":{"
    "\"latitude\":18.4482,"
    "\"longitude\":73.83092,"
    "\"heading\":0,"
    "\"elevation\":616,"
    "\"timestamp\":1650339824},"
    "\"timestamp\":1650525662"
"}\x1A";
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_SPI1_Init(void);
static void MX_USART1_UART_Init(void);
/* USER CODE BEGIN PFP */
void sendATCommand(char* command, char* response, uint16_t responseSize);
	void Send_AT_Command(char *cmd, uint32_t timeout);
		void Receive_Response(uint8_t *buffer, uint16_t size, uint32_t timeout);
	void Process_Response(void);
//	void Receive_Response(uint8_t *buffer, uint16_t size);
//	void Send_AT_Command(char *cmd);
void Check_Signal_Quality(void);
	void Check_Signal_Quality(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
//void SPI_SendData(uint8_t* data, uint16_t size) {
//    HAL_SPI_Transmit(&hspi1, data, size, HAL_MAX_DELAY); 
//}

//void SPI_ReceiveData(uint8_t* buffer, uint16_t size) {
//    HAL_SPI_Receive(&hspi1, buffer, size, HAL_MAX_DELAY); 
//}

//void sendATCommand(char* command, char* response, uint16_t responseSize) {
//    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_RESET);

//    // Send the command
//    SPI_SendData((uint8_t*)command, strlen(command)); 
//    uint8_t newline[] = "\r\n"; 
//    SPI_SendData(newline, 2); 
//SPI_ReceiveData((uint8_t*)response, responseSize);

//    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_SET);
//}
void Send_AT_Command(char *cmd, uint32_t timeout) {
  HAL_UART_Transmit(&huart1, (uint8_t*)cmd, strlen(cmd), timeout);
}

void Receive_Response(uint8_t *buffer, uint16_t size, uint32_t timeout) {
  HAL_UART_Receive(&huart1, buffer, size, timeout);
}
//void Send_AT_Command(char *cmd) {
//    HAL_UART_Transmit_IT(&huart1, (uint8_t*)cmd, strlen(cmd));
//    HAL_UART_Receive_IT(&huart1, response, sizeof(response));
//}

//void Receive_Response(uint8_t *buffer, uint16_t size) {
//    HAL_UART_Receive_IT(&huart1, buffer, size); 
//}

//void Process_Response(void) {
//    if (strstr(response, "OK") != NULL) {
//        if (strstr(response, "AT+CMGF=1") != NULL) {
//            Send_AT_Command(cmgs);
//        } else if (strstr(response, "AT+CSQ") != NULL) {
//            int signalQuality = atoi(response); 
//            if (signalQuality < 12) {
//            }
//        }
//    } else if (strstr(response, "ERROR") != NULL) {
//       
//    }
//    memset(response, 0, sizeof(response));
//}
//void Check_Signal_Quality(void) {
//    Send_AT_Command(csq_cmd);
//}
//void Check_Signal_Quality(void) {
//    Send_AT_Command(csq_cmd);
//    HAL_Delay(1000); 
//    int signalQuality = atoi((char*)response); 
//    if (signalQuality < 12) {
//        Send_AT_Command(cfun);
//        HAL_Delay(3000);
// Send_AT_Command(cmgf);		
//   HAL_Delay(1000);			
//    }
//}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_SPI1_Init();
  MX_USART1_UART_Init();
  /* USER CODE BEGIN 2 */

 Send_AT_Command(at_cmd, 1000); 
  Receive_Response(response, sizeof(response), 1000); 
	 HAL_Delay(6000);
	 test=1;
//   			Send_AT_Command(cfun,100);
//		Receive_Response(response, sizeof(response), 500); 
//    HAL_Delay(120000);
//		test=2;
//		 Send_AT_Command(qicsgp_cmd, 1000); // Replace "www" with the correct APN
//    	Receive_Response(response, sizeof(response), 500); 
//    HAL_Delay(6000); // Wait for 6 seconds
//test++;
////    // 4. Activate PDP context
//    Send_AT_Command(qiact_cmd, 1000);
//   	Receive_Response(response, sizeof(response), 500); 
//    HAL_Delay(6000);
//test++;
////    // 5. Configure HTTP parameters
//    Send_AT_Command(qhttpcfg_contextid_cmd, 1000);
//    Receive_Response(response, sizeof(response), 500); 
//    HAL_Delay(6000);
//test++;
//    // 6. Set Content-Type
//    Send_AT_Command(qhttpcfg_contenttype_cmd, 1000); // 4 for application/json
//   Receive_Response(response, sizeof(response), 500); 
//    HAL_Delay(6000);
//    // 7. Enable custom headers
//    Send_AT_Command(qhttpcfg_requestheader_cmd, 1000);
//    Receive_Response(response, sizeof(response), 500); 
//    HAL_Delay(6000);

//    // 8. Set User-Agent header
//    Send_AT_Command(qhttpcfg_user_agent_cmd, 1000);
//    Receive_Response(response, sizeof(response), 500); 
//    HAL_Delay(6000);

//    // 9. Set Content-Type header
//    Send_AT_Command(qhttpcfg_content_type_cmd, 1000);
//   Receive_Response(response, sizeof(response), 500); 
//    HAL_Delay(6000);

//    // 10. Set HTTP URL
//    Send_AT_Command(qhttpurl_cmd, 1000);
//    Receive_Response(response, sizeof(response), 500); 
//    HAL_Delay(6000);

//    // 11. Send the URL
//    Send_AT_Command(http_url, 1000);
//    Receive_Response(response, sizeof(response), 500); 
//    HAL_Delay(12000);

//    // 12. Send HTTP POST request
//    Send_AT_Command(qhttppost_cmd, 1000); // Ensure 1020 matches the actual length of your JSON data
//    Receive_Response(response, sizeof(response), 500); 
//    HAL_Delay(6000);
//		test=11;
////		Send_AT_Command(post_data, 100);
//HAL_UART_Transmit(&huart1, (uint8_t*)post_data, strlen(post_data), 100);	
////		HAL_UART_Transmit(&huart1,&ctrlZ,1,100);
//		test=12;
//		HAL_Delay(1000);
//    Receive_Response(response, sizeof(response), 500); 
//   test=13;
		
		
		
		
//		Send_AT_Command("AT+QHTTPREAD\r\n", 1000);
//		Receive_Response(response, sizeof(response), 500); 
//    HAL_Delay(6000);
//		Send_AT_Command(cmgs,100);
//		Receive_Response(response, sizeof(response), 1000); 
//		Send_AT_Command(message,100);
//		HAL_UART_Transmit(&huart1,&ctrlZ,sizeof(ctrlZ),100);
//		Receive_Response(response, sizeof(response), 1000); 
//    HAL_Delay(100);
		
//		Send_AT_Command(at_cmd);
////		Send_AT_Command(cfun);
//    Send_AT_Command(cmgf);
//		 Check_Signal_Quality();
		
		
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */
 Receive_Response(response, sizeof(response), 500);
		HAL_Delay(1000);
		test++;
    /* USER CODE BEGIN 3 */
//		if(Send_Msg==1)
//			{
//		Send_AT_Command(cmgs,100);
//		Receive_Response(response, sizeof(response), 1000); 
//			HAL_Delay(200);
//		Send_AT_Command(message,100);
//		HAL_UART_Transmit(&huart1,&ctrlZ,sizeof(ctrlZ),100);
//		Receive_Response(response, sizeof(response), 1000); 
//				HAL_Delay(100);
//		}
//					Send_AT_Command(cmgs);
//					Send_AT_Command(message);HAL_Delay(10);
//					HAL_UART_Transmit_IT(&huart1,&ctrlZ,sizeof(ctrlZ));
// if (command_ready) {
//            Process_Response();
//            command_ready = 0; // Reset command ready flag
//        }
    }

  
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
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
  hspi1.Init.DataSize = SPI_DATASIZE_16BIT;
  hspi1.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi1.Init.CLKPhase = SPI_PHASE_2EDGE;
  hspi1.Init.NSS = SPI_NSS_SOFT;
  hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_32;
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
  * @brief USART1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART1_UART_Init(void)
{

  /* USER CODE BEGIN USART1_Init 0 */

  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */

  /* USER CODE END USART1_Init 1 */
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 115200;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
/* USER CODE BEGIN MX_GPIO_Init_1 */
/* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(Chip_Select_GPIO_Port, Chip_Select_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin : Chip_Select_Pin */
  GPIO_InitStruct.Pin = Chip_Select_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(Chip_Select_GPIO_Port, &GPIO_InitStruct);

/* USER CODE BEGIN MX_GPIO_Init_2 */
/* USER CODE END MX_GPIO_Init_2 */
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
