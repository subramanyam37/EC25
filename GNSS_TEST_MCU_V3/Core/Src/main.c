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
#include <stdbool.h>
#include <stdio.h>
#include <string.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define MAX_MBN 25
#define AT_CMD_MAX    128
#define AT_RESP_MAX   512

#define LOG_MAX     4000
#define RESP_MAX    512
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
UART_HandleTypeDef huart4;

/* USER CODE BEGIN PV */
char response[2000];uint8_t test=0;
char gps_response[256] = {0};
char utc[32] = {0};
char date[16] = {0};
uint8_t gps = 0,set=0,time=0;  
typedef struct {
    int index;
    int selected;
    int activated;
    char name[64];   // MBN name
    unsigned int version;
    char release_date[16];
} MBN_Entry;
MBN_Entry mbn_list[MAX_MBN];

typedef struct {
    int index1;
    int selected1;
    int activated1;
    char name1[64];   // MBN name
    unsigned int version1;
    char release_date1[16];
} MBN_Entry1;
MBN_Entry1 mbn_list1[MAX_MBN];
int mbn_count = 0;


char AT_Input[20];                       // Full command with CRLF
char AT_Response[256];              // Response buffer // Set this to 1 in Watch to trigger send

// --- Buffers ---
char AT_Command[128];
volatile int AT_Select = 0;       // Select command index in Watch window
volatile uint8_t AT_NewCmd = 0;   // Toggle in Watch to send
// RX buffer
uint8_t rxByte;
volatile int rxIndex = 0;
int newLen=0;
	

char RecentResponse[256];   // Only latest response
volatile int logIndex = 0;
volatile int recentIndex = 0;
int lastProcessedIndex = 0;    // Tracks old position
volatile int responseIndex = 0;   
const char *AT_Table[] = {
    "AT",//1
	"ATI", //2
	"ATE0", //3
	"ATE1",//4
    "AT+CFUN=1",//5
	"AT+CFUN=0",//6
	"AT+CFUN=1,1", //7
	"AT+QPOWD=1",//set 8

    "AT+CPIN?",//9
	"AT+QCCID",//10
	"AT+CIMI", //11
	"AT+CSQ", //12
	"AT+CREG?", //13
	"AT+CEREG?",//14
    "AT+COPS=0",//15
	"AT+QMBNCFG=\"List\"",//16
	"AT+QMBNCFG=\"AutoSel\",1",//17
    "AT+QCFG=\"band\"",//18
	"AT+QCFG=\"nwscanmode\",0",//sim 19

    "ATD+916369476514;",//20 
		"ATA", //21
		"ATH", //22
		"AT+CLIP=1",//23
		"AT+CMER=3,0,0,1",//call 24

    "AT+CMGF=1",//25
		"AT+CMGF=0",//26
		"AT+CSCS=\"GSM\"",//27
		"AT+CSMP=17,167,0,0",//28
    "AT+CMGS=\"+916369476514\"",//message 29

    "AT+CGDCONT=1,\"IP\",\"internet\"",//30
    "AT+QICSGP=1,1,\"internet\",\"\",\"\",1",//31
    "AT+QIACT=1",//32
		"AT+QIACT?",//33
		"AT+QIDEACT=1",//dns 34

    "AT+QHTTPCFG=\"contextid\",1", //35
		"AT+QHTTPCFG=\"responseheader\",1",//36
    "AT+QHTTPURL=30,80",//37
		"AT+QHTTPGET=80", //38
		"AT+QHTTPREAD=80",//http 39


    "AT+QGPS=1",//40
		"AT+QGPS=0", //41
		"AT+QGPSLOC=2",//gps 42
    "AT+QGPSCFG=\"outport\",\"none\"",//43
    "AT+CCLK?",//44
		"AT+CCLK=\"25/09/25,12:00:00+00\"",//rtc 45
		
		"AT+QIDNSGIP=1,\"httpbin.org\"\r\n",
		"AT+QHTTPURL=19,200\r\n",
		"http://httpbin.org/get\r\n"
		
};


/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_UART4_Init(void);
/* USER CODE BEGIN PFP */
void Quectel_SendAT(const char *cmd);
void Quectel_ReceiveAT(char *response, uint16_t len);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == UART4)
    {
        // Append to log buffer

        // Restart reception
        HAL_UART_Receive_IT(&huart4, &rxByte, 1);
    }
}


void parse_mbn_list(char *rx_buffer)
{
    char *line = strtok(rx_buffer, "\n");
    while(line && mbn_count < MAX_MBN)
    {
        if(strncmp(line, "+QMBNCFG: \"List\",", 17) == 0)
        {
            int idx, sel, act;
            char name[64];
            unsigned int ver;
            char date[16];

            // Parse CSV format (simple sscanf)
            sscanf(line, "+QMBNCFG: \"List\",%d,%d,%d,\"%63[^\"]\",0x%x,%15s",
                   &idx, &sel, &act, name, &ver, date);

            // Save to struct
            mbn_list[mbn_count].index = idx;
            mbn_list[mbn_count].selected = sel;
            mbn_list[mbn_count].activated = act;
            strcpy(mbn_list[mbn_count].name, name);
            mbn_list[mbn_count].version = ver;
            strcpy(mbn_list[mbn_count].release_date, date);

            mbn_count++;
        }
        line = strtok(NULL, "\n");
    }
}

void Quectel_SendAT(const char *cmd)
{
	 recentIndex = 0;
    memset(RecentResponse, 0, sizeof(RecentResponse));
    HAL_UART_Transmit(&huart4, (uint8_t*)cmd, strlen(cmd),HAL_MAX_DELAY);
}
void Quectel_SendCmd(char *cmd)
{
	  recentIndex = 0;
    memset(RecentResponse, 0, sizeof(RecentResponse));
    
    HAL_UART_Transmit(&huart4, (uint8_t*)cmd, strlen(cmd), HAL_MAX_DELAY);
}
void Quectel_SendRaw(char *data)
{
    HAL_UART_Transmit(&huart4, (uint8_t *)data, strlen(data), HAL_MAX_DELAY);
}
void Quectel_SendByte(uint8_t byte)
{
    HAL_UART_Transmit(&huart4, &byte, 1, HAL_MAX_DELAY);
}

void Quectel_ReceiveAT(char *response, uint16_t len)
{
    HAL_UART_Receive_IT(&huart4, (uint8_t*)response, len);
}
bool Parse_GPS_UTC_Date(const char *response, char *utc_out, char *date_out) {
    const char *start = strstr(response, "+QGPSLOC:");
    if (!start) return false;

    start += strlen("+QGPSLOC: "); 

    // Tokenize fields
    int field = 0;
    char buffer[128] = {0};
    const char *ptr = start;
    const char *next = NULL;

    while (field < 11) {
        next = strchr(ptr, ',');
        int len = next ? (next - ptr) : strlen(ptr);
        if (len >= sizeof(buffer)) len = sizeof(buffer) - 1;
        strncpy(buffer, ptr, len);
        buffer[len] = '\0';

        field++;

        if (field == 1) {
            strcpy(utc_out, buffer); // UTC
        } else if (field == 10) {
            strcpy(date_out, buffer); // Date
            return true; 
        }

        if (!next) break; 
        ptr = next + 1;
    }

    return false; 
}
void Set_CCLK_From_GPS(const char *utc, const char *date) {
    int year, month, day, hour, minute, second;

    sscanf(date, "%2d%2d%2d", &day, &month, &year);
    year += 2000; 

    sscanf(utc, "%4d%2d%2d%2d%2d%2d", &year, &month, &day, &hour, &minute, &second);

    minute += 1;
    if (minute >= 60) {
        minute = 0;
        hour += 1;
        if (hour >= 24) {
            hour = 0;
            day += 1;
        }
    }

    char cclk_command[64];
    snprintf(cclk_command, sizeof(cclk_command),
             "AT+CCLK=\"%02d/%02d/%02d,%02d:%02d:%02d+00\"\r\n",
             year % 100, month, day, hour, minute, second);

 
    Quectel_SendAT(cclk_command);

    HAL_Delay(2000);
}
void EC25_SendSMS(void)
{
   Quectel_SendAT("AT+CMGF=1\r\n");        // Text mode
HAL_Delay(1000);

Quectel_SendAT("AT+CSCS=\"GSM\"\r\n"); // Character set = GSM 7-bit
HAL_Delay(1000);

Quectel_SendAT("AT+CSMP=17,167,0,0\r\n"); // Default TPDU params for GSM 7-bit
HAL_Delay(1000);

// Send SMS
Quectel_SendAT("AT+CMGS=\"+916369476514\"\r\n"); // Replace number
HAL_Delay(2000);

Quectel_SendRaw("Aathi Sandhanakattai");    // Message body
Quectel_SendByte(0x1A);                // CTRL+Z to send
HAL_Delay(10000);
}


void ProcessAT(void)
{
    if (AT_NewCmd)
    {
        if (AT_Select >= 0 && AT_Select < (sizeof(AT_Table)/sizeof(AT_Table[0])))
        {
            snprintf(AT_Command, sizeof(AT_Command), "%s\r\n", AT_Table[AT_Select]);
            Quectel_SendCmd(AT_Command);
        }
        AT_NewCmd = 0; // reset
    }
}
void AppendResponseChar(uint8_t ch)
{
    // Append to full log
    if (logIndex < LOG_MAX - 1) {
        response[logIndex++] = ch;
        response[logIndex] = '\0';
    }

    // Append to recent
    if (recentIndex < RESP_MAX - 1) {
        RecentResponse[recentIndex++] = ch;
        RecentResponse[recentIndex] = '\0';
    }
}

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
  MX_UART4_Init();
  /* USER CODE BEGIN 2 */
	
HAL_GPIO_WritePin(GPIOC, GPIO_PIN_1, GPIO_PIN_RESET);
HAL_Delay(500);
HAL_GPIO_WritePin(GPIOC, GPIO_PIN_3, GPIO_PIN_SET);//reset
HAL_Delay(1500);
HAL_GPIO_WritePin(GPIOC, GPIO_PIN_3, GPIO_PIN_RESET);
HAL_Delay(1500);   
HAL_GPIO_WritePin(GPIOC, GPIO_PIN_0, GPIO_PIN_SET);  // PWRKEY LOW
HAL_Delay(1000);                                      
HAL_GPIO_WritePin(GPIOC, GPIO_PIN_0, GPIO_PIN_RESET);    // PWRKEY HIGH 
HAL_Delay(1000);

//power on
 HAL_UART_Receive_IT(&huart4, (uint8_t*)response, sizeof(response));
 HAL_Delay(5000); 
Quectel_SendAT("AT+CFUN=1,1\r\n");HAL_Delay(20000); 
//Quectel_SendAT("AT+CCLK=25/08/25,18:38:02+32\r\n"); HAL_Delay(3000);
//Quectel_SendAT("AT+QGPSCFG=\"outport\",\"none\"\r\n");HAL_Delay(1500); 
//Quectel_SendAT("AT+QGPS=1\r\n");
//HAL_Delay(60000);
//Quectel_SendAT("AT+CCLK=\"25/08/25,18:40:02+32\"\r\n");
//HAL_Delay(3000);
//Quectel_SendAT("AT+CCLK?");
//HAL_Delay(3000);                    // Expect: +CPIN: READY
//Quectel_SendAT("AT+QCFG=\"ims\",1\r\n");
//HAL_Delay(3000);
//Quectel_SendAT("AT+QMBNCFG=\"List\"\r\n");
//HAL_Delay(3000);
//parse_mbn_list(response);
//for(int i=0; i<mbn_count; i++)
//{
//    if(strstr(mbn_list[i].name, "404-10")){
//			mbn_list1[0].index1=mbn_list[i].index;
//        printf("Vi MBN found: %s, idx=%d\n", mbn_list[i].name, mbn_list[i].index);
//		}
//}
//   Quectel_SendAT("AT+QMBNCFG=\"AutoSel\",1\r\n");
//    HAL_Delay(3000);
//Quectel_SendAT("AT+QICSGP=1,1,\"ims\",\"\",\"\",1\r\n");  // IMS APN
//HAL_Delay(3000);

//Quectel_SendAT("AT+CIMI\r\n");            // Get IMSI
//HAL_Delay(3000);



//Quectel_SendAT("AT+CFUN=1\r\n");     // Radio ON
//HAL_Delay(5000);




//Quectel_SendAT("AT+CSCS?\r\n");      
//HAL_Delay(3000);
//Quectel_SendAT("AT+CSMP?\r\n");     
//HAL_Delay(3000);
//// Put modem in PDU mode
//Quectel_SendAT("AT+CMGF=0\r\n"); 
//HAL_Delay(1000);

//// Optional: turn echo off so your RX buffer stays clean
//Quectel_SendAT("ATE0\r\n");
//HAL_Delay(500);

//// ---- Hello (UCS2) ----
//// TPDU length = 23 (decimal). We’ll let the modem use its default SMSC (SMSC len = 00).
//Quectel_SendAT("AT+CMGS=23\r\n");
//HAL_Delay(1500);

//// PDU (SMSC=default, dest +916369476514, DCS=0x08 UCS2, text="Hello")
//Quectel_SendRaw("0001000C9119369674564100080A00480065006C006C006F");
//Quectel_SendByte(0x1A);
//HAL_Delay(10000);





////////////////MESSAGE////////////////////

//Quectel_SendAT("AT+CMGF=1\r\n");        // Text mode
//HAL_Delay(1000);

//Quectel_SendAT("AT+CSCS=\"GSM\"\r\n"); // Character set = GSM 7-bit
//HAL_Delay(1000);

//Quectel_SendAT("AT+CSMP=17,167,0,0\r\n"); // Default TPDU params for GSM 7-bit
//HAL_Delay(1000);

//// Send SMS
//Quectel_SendAT("AT+CMGS=\"+919486341708\"\r\n"); // Replace number
//HAL_Delay(2000);

//Quectel_SendRaw("Aathi Sandhanakattai");    // Message body
//Quectel_SendByte(0x1A);                // CTRL+Z to send
//HAL_Delay(10000);

////////////////////////////////////////////
//// 4. Check registration
//Quectel_SendAT("AT+CREG?\r\n");      // Expect: 0,1 (home) or 0,5 (roaming)
//HAL_Delay(3000);
//Quectel_SendAT("AT+CSQ\r\n");        // Check signal
//HAL_Delay(3000);


//Quectel_SendAT("AT+CIMI\r\n");            // Get IMSI
//HAL_Delay(3000);

//// 5. Make a voice call
//Quectel_SendAT("ATD+919486341708;\r\n");   // Dial with ; for voice
//HAL_Delay(20000);



//////////////CALL//////

//Quectel_SendAT("AT+CPIN?\r\n");      // Expect: +CPIN: READY
//HAL_Delay(3000);

//// 2. Full functionality
//Quectel_SendAT("AT+CFUN=1\r\n");     // Radio ON
//HAL_Delay(5000);

//// 4. Check registration
//Quectel_SendAT("AT+CREG?\r\n");      
//HAL_Delay(3000);
//Quectel_SendAT("AT+CLIP=1\r\n");
//    HAL_Delay(500);
//    // Enable call event notifications
//    Quectel_SendAT("AT+CMER=3,0,0,1\r\n");
//    HAL_Delay(500);
//		 Quectel_SendAT("AT+QCFG=\"nwscanmode\",3,1\r\n");
//    HAL_Delay(500);
//    // Automatic operator selection
//    Quectel_SendAT("AT+COPS=0\r\n");
//    HAL_Delay(5000);

//Quectel_SendAT("AT+CFUN=1,1\r\n");HAL_Delay(20000); 
//// 5. Make a voice call
//Quectel_SendAT("AT+CSQ\r\n");        // Check signal
//HAL_Delay(3000);
//Quectel_SendAT("ATD+916369476514;\r\n");   // Dial with ; for voice
//HAL_Delay(20000);

///////////////////
/////////////////////////////////////////////////////////////////////////////////////////////

//// 2. Full functionality
//Quectel_SendAT("AT+CFUN=1,1\r\n");     // Radio ON
//HAL_Delay(10000);

Quectel_SendAT("AT+CPIN?\r\n");      // Expect: +CPIN: READY
HAL_Delay(3000);

//// 2. Full functionality
//Quectel_SendAT("AT+CFUN=1\r\n");     // Radio ON
//HAL_Delay(5000);

// 4. Check registration
Quectel_SendAT("AT+CREG?\r\n");      // Expect: 0,1 (home) or 0,5 (roaming)
//HAL_Delay(3000);
//Quectel_SendAT("AT+CSQ\r\n");        // Check signal
//HAL_Delay(3000);
//Quectel_SendAT("AT+CGDCONT=1,\"IP\",\"internet\"\r\n");
//HAL_Delay(2000);
//Quectel_SendAT("AT+QICSGP=1,1,\"internet\",\"\",\"\",1\r\n");
//HAL_Delay(2000);

//Quectel_SendAT("AT+QIACT=1\r\n");    // Expect OK (wait 10s)
//HAL_Delay(10000);

//Quectel_SendAT("AT+QIACT?\r\n");     // Expect: +QIACT: 1,1,1,"xxx.xxx.xxx.xxx"
//HAL_Delay(2000);

//// Configure HTTP
//Quectel_SendAT("AT+QHTTPCFG=\"contextid\",1\r\n");
//HAL_Delay(2000);
//Quectel_SendAT("AT+QHTTPCFG=\"responseheader\",1\r\n");
//HAL_Delay(2000);

//Quectel_SendAT("AT+QIDNSGIP=1,\"postman-echo.com\"\r\n");
//HAL_Delay(5000);
//Quectel_SendAT("AT+QHTTPURL=29,80\r\n");
//HAL_Delay(1000);
//Quectel_SendAT("weatherapp-d0io.onrender.com/get\r\n");  // Using the public IP
//HAL_Delay(3000);

//// HTTP GET
//Quectel_SendAT("AT+QHTTPGET=80\r\n");
//HAL_Delay(8000);

//// Read response
//Quectel_SendAT("AT+QHTTPREAD=80\r\n");
//HAL_Delay(5000);

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
//		Quectel_SendAT("ATD+916369476514\r\n");  // Check module functionality
//HAL_Delay(60000);
//	 if (gps == 1) {
//		 		 Quectel_SendAT("AT+QGPSLOC=2\r\n");HAL_Delay(5000);
////        memset(response, 0, sizeof(response));
//        memset(utc, 0, sizeof(utc));
//        memset(date, 0, sizeof(date));

//        if (Parse_GPS_UTC_Date(response, utc, date)) {
//            set=1;
//        } else {
//           set=2;
//        }

//        gps = 0; 
//    }
//	 if (set == 1 && time == 1) {
//    Set_CCLK_From_GPS(utc, date);
//    set = 0;    
//    time = 0;    
//}
		
    if (AT_NewCmd)
    {
			  
        if (AT_Select >= 0 && AT_Select < (sizeof(AT_Table)/sizeof(AT_Table[0])))
        {
            snprintf(AT_Command, sizeof(AT_Command), "%s\r\n", AT_Table[AT_Select]);
            Quectel_SendCmd(AT_Command);HAL_Delay(3000);
					responseIndex = strlen(response); 
					   newLen = responseIndex - lastProcessedIndex;
        if (newLen >= RESP_MAX) newLen = RESP_MAX - 1;

        // Copy new part into RecentResponse starting from 0
        memset(RecentResponse, 0, sizeof(RecentResponse));
        strncpy(RecentResponse, &response[lastProcessedIndex], newLen);
        RecentResponse[newLen] = '\0';

        // Update pointer
        lastProcessedIndex = responseIndex;
					
        }
        AT_NewCmd = 0; // reset
    }
    test++;  
    HAL_Delay(1000);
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
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_0|GPIO_PIN_1|GPIO_PIN_3|GPIO_PIN_4
                          |GPIO_PIN_5, GPIO_PIN_RESET);

  /*Configure GPIO pins : PC0 PC1 PC3 PC4
                           PC5 */
  GPIO_InitStruct.Pin = GPIO_PIN_0|GPIO_PIN_1|GPIO_PIN_3|GPIO_PIN_4
                          |GPIO_PIN_5;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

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
