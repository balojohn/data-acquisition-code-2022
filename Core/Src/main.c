/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * <h2><center>&copy; Copyright (c) 2021 STMicroelectronics.
  * All rights reserved.</center></h2>
  *
  * This software component is licensed by ST under BSD 3-Clause license,
  * the "License"; You may not use this file except in compliance with the
  * License. You may obtain a copy of the License at:
  *                        opensource.org/licenses/BSD-3-Clause
  *
  ******************************************************************************
  */
/** TIMER FREQUENCIES AND FUNCTIONALITY
	* 	TIM2  (APB1 -> 90MHz) : 900  : 1000	 -> 100Hz (10ms) -> ADC conversion start
	* 	TIM3  (APB1 -> 90MHz) : 9000 : 10000 -> 100Hz (10ms) -> Input Capture for radiator fans sense signal
	*		TIM4  (APB1 -> 90MHz) : 900  : 5000	 -> 20Hz  (50ms) -> Start thermal IR cameras calculations
	*		TIM5  (APB1 -> 90MHz) : 900  : 1000	 -> 100Hz (10ms) -> AUX states and brake light receive and send
	* 	TIM7  (APB1 -> 90MHz) : 900  : 100	 -> 1kHz  (1ms)  -> Custom delay function
	* 	TIM12 (APB1 -> 90MHz) : 9000 : 10000 -> 0.5Hz	(2s) 	 -> Radiator fans start flag

		ANALOG PINS FUNCTIONALITY
	*		PA0  -> Susp_Pot_RL			(Suspension Potentiometers Rear Left)
	*		PA1  -> Susp_Pot_RR			(Suspension Potentiometers Rear Right)
	*		PA2  -> Susp_SG_RL			(Suspension Strain Gauges Rear Left)
	*		PA3  -> Susp_SG_RR			(Suspension Strain Gauges Rear Right)
	*		PA4  -> HV_Cable_1_MC		(HV cable thermistor 1)
	*		PA5  -> HV_Cable_2_MC		(HV cable thermistor 2)
	*		PA6  -> DC_Link_Voltage	(Voltage on DC-Link Capacitors - probably won't be used)
	*		PA7  -> SA_1_MC					(Spare Analog 1)
	*		PB1  -> SA_2_MC					(Spare Analog 2)
	*		PC2  -> SA_3						(Spare Analog 3)
	*		PC3  -> SA_4						(Spare Analog 4)
	*		PC10 -> Radiator_fans_left
	*		PC11 -> Radiator_fans_right
	*		PC8  -> SD_3						(Spare Digital 3)
	*		PC9  -> SD_4						(APU fans)
	
	THERMAL IR CAMERAS PIXEL SELECTION EXPLANATION
	take the zone1 of the image(max sensivity and accuracy in there)
	this is the array in the centre of the picture 8x8
	zone1 is indicated with XX
	row1..0 \1 \2 \3 \4 \ 5\ 6\ 7\ 8\ 9\10\11\12\13\14\15
	row2..16\17\18\19\20\21\22\23\24\25\26\27\28\29\30\31
	row3..32\33\34\35\XX\XX\XX\XX\XX\XX\XX\XX\44\45\46\47
	row4..48\49\50\51\XX\XX\XX\XX\XX\XX\XX\XX\60\61\62\63
	row5.............\XX\XX\XX\XX\XX\XX\XX\XX\..........
	row6.............\XX\XX\XX\XX\XX\XX\XX\XX\..........
	row7.............\XX\XX\XX\XX\XX\XX\XX\XX\..........
	row8.............\XX\XX\XX\XX\XX\XX\XX\XX\..........
	row9.............\XX\XX\XX\XX\XX\XX\XX\XX\..........
	row10............\XX\XX\XX\XX\XX\XX\XX\XX\..........
	row11...............................................
	row12...............................................

*/
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include "can_mcu.h"
#include "MLX90641_I2C_Driver.h"
#include "MLX90641_API.h"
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
ADC_HandleTypeDef hadc1;
DMA_HandleTypeDef hdma_adc1;

CAN_HandleTypeDef hcan1;

I2C_HandleTypeDef hi2c1;

TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;
TIM_HandleTypeDef htim4;
TIM_HandleTypeDef htim5;
TIM_HandleTypeDef htim7;
TIM_HandleTypeDef htim12;

/* USER CODE BEGIN PV */
// System variables
uint16_t delay_counter;
uint8_t IC_period_right;
uint8_t IC_period_left;
uint8_t IC_timeout_counter;
uint8_t period_ms;
uint8_t left_fan_RPM;
uint8_t right_fan_RPM;
bool states_start;
bool ADC_Ready;
bool cams_start;
bool radiator_fans_start;

// Digital signals
bool brake_light;
bool radiators_flag_left;
bool radiators_flag_right;
bool radiator_fans_left;
bool radiator_fans_right;
bool fans_running = true;		// Static variable that contain last state written on each digital-input/pwm pin. Used instead of continuously setting pin state to the same value as the previous one
bool Green_TSAL, Safe_State, TS_Off, MHSB_Left, MHSB_Right;
uint16_t delay_counter;

// Suspension variables
uint16_t Susp_Pot_RR;
uint16_t Susp_Pot_RL;
uint16_t Susp_SG_RR;
uint16_t Susp_SG_RL;

// Thermistors variables
uint16_t HV_Cable_Thermistor_1;
uint16_t HV_Cable_Thermistor_2;
float    T2;
float Vout = 0;
float Rth = 0;

// ADC variables
uint16_t ADC_values[7];
uint16_t DC_Link_Voltage;

// CAN variables
CAN_TxHeaderTypeDef AUXStatesHeaderTx;												// Headers of the transmited CAN messages
CAN_TxHeaderTypeDef AUXSuspensionHeaderTx;
CAN_TxHeaderTypeDef AUXCablesHeaderTx;
CAN_TxHeaderTypeDef AUXIRCamsR1HeaderTx;
CAN_TxHeaderTypeDef AUXIRCamsR2HeaderTx;
CAN_TxHeaderTypeDef AUXIRCamsL1HeaderTx;
CAN_TxHeaderTypeDef AUXIRCamsL2HeaderTx;
CAN_RxHeaderTypeDef msgHeaderRx;															// Header of the received CAN message

uint8_t 	freeMailbox;
uint32_t	txMailbox;																					// Keeps the last mailbox used to send CAN msg
uint8_t 	rxData[8];																					// Buffer for received data
uint8_t 	statesTxData[8];																		// Buffers for transmitted data
uint8_t 	suspTxData[8];
uint8_t 	cablesTxData[8];
uint8_t 	camR1TxData[8];
uint8_t 	camR2TxData[8];
uint8_t 	camL1TxData[8];
uint8_t 	camL2TxData[8];
struct can_mcu_aux_states_t 		canAUXStatesStruct;						// Structs that contain the last values received from the CAN for each msg (from files generated using cantools and dbc files)
struct can_mcu_aux_susp_r_t 		canAUXSuspensionStruct;
struct can_mcu_aux_cables_t 		canAUXCablesStruct;
struct can_mcu_aux_ir_cams_r1_t canAUXIRCamsR1Struct;
struct can_mcu_aux_ir_cams_r2_t canAUXIRCamsR2Struct;
struct can_mcu_aux_ir_cams_l1_t canAUXIRCamsL1Struct;
struct can_mcu_aux_ir_cams_l2_t canAUXIRCamsL2Struct;
struct can_mcu_ecu_bools_t 			canECUBools;
struct can_mcu_asb_t 						canASB;

/*--------------------start of IR SENSOR VARIABLES --------------------*/
/* Every variable is created 2 times, one for each wheel - sensor pair.
 * These variables are used to store information that might not be the same across
 * all sensors, thus creating the need to store them all independently.
 */
//Rear right camera
uint16_t eeMLX90641RR[832] = {0};  // MLX90641 EEPROM

//Rear left camera
uint16_t eeMLX90641RL[832] = {0};  // As above

//Arrays used as middle stops for the temperature measurements, used by all sensors.
uint16_t mlx90641Frame[242] = {0};
float 	 mlxImage[192];

/*--------------------end of IR SENSOR VARIABLES --------------------*/

//MLX90641 I2C Address initialization
//BLACK CASING
uint16_t i2cAddrRR = 0x0033;   
//BLUE CASING
uint16_t i2cAddrRL = 0x0077;

//Rear right camera information
paramsMLX90641 	mlx90641RR;								// Operating Parameters
int 		    		tempRR 				= 0;				// Ambient Temperature
float   	    	emissivityRR 	= 0;				// Emissivity
uint16_t   	  	averagesRR[8] = {0};			// Zone Averages
uint16_t      	average_RR 		= 0;				// Average from all the pixels of each zone

//Rear left camera information - same functionality as above
paramsMLX90641 	mlx90641RL;
int 						tempRL 				= 0;
float						emissivityRL 	= 0;
uint16_t        averagesRL[8] = {0};
uint16_t        average_RL 		= 0;

//Arrays used as middle stops for the temperature measurements, used by all sensors.
float zoneArray[8][8];
/*--------------------end of IR SENSOR VARIABLES --------------------*/
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_CAN1_Init(void);
static void MX_DMA_Init(void);
static void MX_ADC1_Init(void);
static void MX_TIM3_Init(void);
static void MX_I2C1_Init(void);
static void MX_TIM4_Init(void);
static void MX_TIM7_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM5_Init(void);
static void MX_TIM12_Init(void);
/* USER CODE BEGIN PFP */
void 	AUXinit(void);
void 	CAN_initialize(void);
void 	delay_ms(uint32_t millis);

// Transfer functions
float    Susp_Mapping(uint16_t data);
uint16_t HV_Cable_Thermistor_Transfer_Function(uint16_t adcValue);

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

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
  MX_CAN1_Init();
  MX_DMA_Init();
  MX_ADC1_Init();
  MX_TIM3_Init();
  MX_I2C1_Init();
  MX_TIM4_Init();
  MX_TIM7_Init();
  MX_TIM2_Init();
  MX_TIM5_Init();
  MX_TIM12_Init();
  /* USER CODE BEGIN 2 */
  AUXinit();
  HAL_ADC_Start_DMA(&hadc1, (uint32_t *)ADC_values, 7);
/*
  MLX90641_I2CRead(oldAddr, 0x240f, 2, &data, &hi2c);
  data = data && 0xFF00;
  data = data || (newAddr && 0xFF);
  delay_ms(500);
  MLX90641_I2CWrite(oldAddr, 0x240f, data, &hi2c);
  delay_ms(500);
  MLX90641_I2CRead(oldAddr, 0x240f, 2, &data, &hi2c);
  */
	
	
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    if (ADC_Ready == true)
    {
			// Suspension
			Susp_Pot_RL = ADC_values[0];
			Susp_Pot_RR = ADC_values[1];
			Susp_SG_RL  = ADC_values[2];
			Susp_SG_RR  = ADC_values[3];

			// Thermistors
			HV_Cable_Thermistor_1 = HV_Cable_Thermistor_Transfer_Function(ADC_values[4]);
			HV_Cable_Thermistor_2 = HV_Cable_Thermistor_Transfer_Function(ADC_values[5]);

			// DC-Link Voltage
			DC_Link_Voltage = ADC_values[6];
			
			// Pack and send suspension
			canAUXSuspensionStruct.susp_pot_rl	= Susp_Pot_RL;
			canAUXSuspensionStruct.susp_pot_rr	= Susp_Pot_RR;
			canAUXSuspensionStruct.susp_sg_rl		= Susp_SG_RL;
			canAUXSuspensionStruct.susp_sg_rr		= Susp_SG_RR;
			can_mcu_aux_susp_r_pack(suspTxData, &canAUXSuspensionStruct, sizeof(suspTxData));
			delay_ms(10);
			freeMailbox = HAL_CAN_GetTxMailboxesFreeLevel(&hcan1);
			while(freeMailbox == 0);																												// Wait until a mailbox is available
			HAL_CAN_AddTxMessage(&hcan1, &AUXSuspensionHeaderTx, suspTxData, &txMailbox);		// Write data to the first free mailbox and activate the corresponding transmission request
			
			// Pack and send HV cables
			canAUXCablesStruct.hv_cable1 = HV_Cable_Thermistor_1;
			canAUXCablesStruct.hv_cable2 = HV_Cable_Thermistor_2;
			can_mcu_aux_cables_pack(cablesTxData, &canAUXCablesStruct, sizeof(cablesTxData));
			delay_ms(10);
			freeMailbox = HAL_CAN_GetTxMailboxesFreeLevel(&hcan1);
			while(freeMailbox == 0);																												// Wait until a mailbox is available
			HAL_CAN_AddTxMessage(&hcan1, &AUXCablesHeaderTx, cablesTxData, &txMailbox);			// Write data to the first free mailbox and activate the corresponding transmission request
			
			ADC_Ready = false;
		}
    
		if (states_start == true)
		{
			// Read TSAL states
			Green_TSAL = HAL_GPIO_ReadPin(Green_TSAL_GPIO_Port, Green_TSAL_Pin);
			Safe_State = HAL_GPIO_ReadPin(Safe_State_GPIO_Port, Safe_State_Pin);
			TS_Off     = HAL_GPIO_ReadPin(TS_Off_GPIO_Port, TS_Off_Pin);
			
			// Pack and send AUX states
			canAUXStatesStruct.green_tsal 			= Green_TSAL;
			canAUXStatesStruct.safe_state 			= Safe_State;
			canAUXStatesStruct.ts_off 					= TS_Off;
			canAUXStatesStruct.dc_link_voltage	= DC_Link_Voltage;
			can_mcu_aux_states_pack(statesTxData, &canAUXStatesStruct, sizeof(statesTxData));
			delay_ms(10);
			freeMailbox = HAL_CAN_GetTxMailboxesFreeLevel(&hcan1);
 			while(freeMailbox == 0);																												// Wait until a mailbox is available
			HAL_CAN_AddTxMessage(&hcan1, &AUXStatesHeaderTx, statesTxData, &txMailbox);			// Write data to the first free mailbox and activate the corresponding transmission request

			// Brake Light: Unpack and enable
			brake_light = canECUBools.brakelight;
			if (brake_light == true)
				HAL_GPIO_WritePin(Brake_Light_GPIO_Port, Brake_Light_Pin, GPIO_PIN_SET);
			else
				HAL_GPIO_WritePin(Brake_Light_GPIO_Port, Brake_Light_Pin, GPIO_PIN_RESET);
			
			states_start = false;
		}
		
//		// Radiator fans: Power cycle them if they are not spinning while ECU is sending them Enable
//		if (radiator_fans_start == true)
//		{
//			radiators_flag_left = canECUBools.radiator_fans_left;
////			left_fan_RPM = 2 * (1 / IC_period_left) * 60;								// Extract the RPM of the fan through its half period
//			if ((radiators_flag_left == true) && (IC_period_left < 10))														// If ECU is sending PWM pulse to the fan but it doesn't rotate, then re-enable it
//			{
//				HAL_GPIO_WritePin(Radiator_fans_left_MC_GPIO_Port, Radiator_fans_left_MC_Pin, GPIO_PIN_RESET);
//				delay_ms(500); 
//				HAL_GPIO_WritePin(Radiator_fans_left_MC_GPIO_Port, Radiator_fans_left_MC_Pin, GPIO_PIN_SET);
//			}
//			
//			radiators_flag_right = canECUBools.radiator_fans_right;
////			right_fan_RPM = 2 * (1 / IC_period_right) * 60;							// Extract the RPM of the fan through its half period
//			if ((radiators_flag_right == true) && (IC_period_right < 10))		// If ECU is sending PWM pulse to the fan but it doesn't rotate, then re-enable it
//			{
//				HAL_GPIO_WritePin(Radiator_fans_right_MC_GPIO_Port, Radiator_fans_right_MC_Pin, GPIO_PIN_RESET);
//				delay_ms(500);
//				HAL_GPIO_WritePin(Radiator_fans_right_MC_GPIO_Port, Radiator_fans_right_MC_Pin, GPIO_PIN_SET);
//			}
//			radiator_fans_start = false;
//		}

		//----------------------------- Thermal IR cameras - THEY DON'T WORK WITH ENABLE ---------------------------------------------------------
//		if(cams_start == true)
//		{
//			/* ------------- start of SENSOR IMAGE CAPTURE ------------- */
//			// We capture all the images first and then send them all together via CAN bus
//			// RR Camera Segment
//			// Image Capture
//				
//			MLX90641_GetFrameData(i2cAddrRR, mlx90641Frame, &hi2c1);	 
//			MLX90641_GetImage(mlx90641Frame, &mlx90641RR, mlxImage);
//			tempRR = MLX90641_GetTa(mlx90641Frame, &mlx90641RR);
//			MLX90641_CalculateTo(mlx90641Frame, &mlx90641RR, emissivityRR, tempRR, mlxImage);

//			// Pixel Selection and Average Value Calculation
//			for(int i = 0 ; i < 8 ; i++)
//			{
//				for (int j = 0; j < 8; j++)
//				{
//					zoneArray[i][j] =  mlxImage[16*(i + 2) + 4 + j];
//					if (i != 0)
//						zoneArray[0][j] += zoneArray[i][j];
//				}
//			}
//			//calculate average temperature
//			for(int i = 0 ; i < 8 ; i++)
//				averagesRR[i] = (uint16_t)(zoneArray[0][i] / 8.0f * 100);
//		
//			// RL Camera Segment
//			// Image Capture
//			MLX90641_GetFrameData(i2cAddrRL, mlx90641Frame, &hi2c1);
//			MLX90641_GetImage(mlx90641Frame, &mlx90641RL, mlxImage);
//			tempRL = MLX90641_GetTa(mlx90641Frame, &mlx90641RL);
//			MLX90641_CalculateTo(mlx90641Frame, &mlx90641RL, emissivityRL, tempRL, mlxImage);

//			// Pixel Selection and Average Value Calculation
//			for (int i = 0; i < 8; i++)
//			{
//				for (int j = 0; j < 8; j++)
//				{
//					zoneArray[i][j] =  mlxImage[16*(i + 2) + 4 + j];
//					if (i != 0)
//						zoneArray[0][j] += zoneArray[i][j];
//				}
//			}
//			//calculate average temperature
//			for (int i = 0; i < 8; i++)
//				averagesRL[i] = (uint16_t)(zoneArray[0][i] / 8.0f * 100);
//			
//			// Send Rear Right data
//			canAUXIRCamsR1Struct.zone_rr1 = averagesRR[0];
//			canAUXIRCamsR1Struct.zone_rr2 = averagesRR[1];
//			canAUXIRCamsR1Struct.zone_rr3 = averagesRR[2];
//			canAUXIRCamsR1Struct.zone_rr4 = averagesRR[3];
//			can_mcu_aux_ir_cams_r1_pack(camR1TxData, &canAUXIRCamsR1Struct, sizeof(camR1TxData));
//			delay_ms(10);
//			freeMailbox = HAL_CAN_GetTxMailboxesFreeLevel(&hcan1);
//			while(freeMailbox == 0);																												// Wait until a mailbox is available
//			HAL_CAN_AddTxMessage(&hcan1, &AUXIRCamsR1HeaderTx, camR1TxData, &txMailbox);
//			
//			canAUXIRCamsR2Struct.zone_rr5 = averagesRR[4];
//			canAUXIRCamsR2Struct.zone_rr6 = averagesRR[5];
//			canAUXIRCamsR2Struct.zone_rr7 = averagesRR[6];
//			canAUXIRCamsR2Struct.zone_rr8 = averagesRR[7];
//			can_mcu_aux_ir_cams_r2_pack(camR2TxData, &canAUXIRCamsR2Struct, sizeof(camR2TxData));
//			delay_ms(10);
//			freeMailbox = HAL_CAN_GetTxMailboxesFreeLevel(&hcan1);
//			while(freeMailbox == 0);																												// Wait until a mailbox is available
//			HAL_CAN_AddTxMessage(&hcan1, &AUXIRCamsR2HeaderTx, camR2TxData, &txMailbox);
//			
//			// Send Rear Left data
//			canAUXIRCamsL1Struct.zone_rl1 = averagesRL[0];
//			canAUXIRCamsL1Struct.zone_rl2 = averagesRL[1];
//			canAUXIRCamsL1Struct.zone_rl3 = averagesRL[2];
//			canAUXIRCamsL1Struct.zone_rl4 = averagesRL[3];
//			can_mcu_aux_ir_cams_l1_pack(camL1TxData, &canAUXIRCamsL1Struct, sizeof(camL1TxData));
//			delay_ms(10);
//			freeMailbox = HAL_CAN_GetTxMailboxesFreeLevel(&hcan1);
//			while(freeMailbox == 0);																												// Wait until a mailbox is available
//			HAL_CAN_AddTxMessage(&hcan1, &AUXIRCamsL1HeaderTx, camL1TxData, &txMailbox);
//			
//			canAUXIRCamsL2Struct.zone_rl5 = averagesRL[4];
//			canAUXIRCamsL2Struct.zone_rl6 = averagesRL[5];
//			canAUXIRCamsL2Struct.zone_rl7 = averagesRL[6];
//			canAUXIRCamsL2Struct.zone_rl8 = averagesRL[7];
//			can_mcu_aux_ir_cams_l2_pack(camL2TxData, &canAUXIRCamsL2Struct, sizeof(camL2TxData));
//			delay_ms(10);
//			freeMailbox = HAL_CAN_GetTxMailboxesFreeLevel(&hcan1);
//			while(freeMailbox == 0);																												// Wait until a mailbox is available
//			HAL_CAN_AddTxMessage(&hcan1, &AUXIRCamsL2HeaderTx, camL2TxData, &txMailbox);
//			
//			cams_start = false;
//			/* ------------- end of SENSOR IMAGE CAPTURE ------------- */
//		}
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
  * @brief ADC1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC1_Init(void)
{

  /* USER CODE BEGIN ADC1_Init 0 */

  /* USER CODE END ADC1_Init 0 */

  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC1_Init 1 */

  /* USER CODE END ADC1_Init 1 */
  /** Configure the global features of the ADC (Clock, Resolution, Data Alignment and number of conversion)
  */
  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4;
  hadc1.Init.Resolution = ADC_RESOLUTION_12B;
  hadc1.Init.ScanConvMode = ENABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_RISING;
  hadc1.Init.ExternalTrigConv = ADC_EXTERNALTRIGCONV_T2_TRGO;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.NbrOfConversion = 7;
  hadc1.Init.DMAContinuousRequests = ENABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }
  /** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
  */
  sConfig.Channel = ADC_CHANNEL_0;
  sConfig.Rank = 1;
  sConfig.SamplingTime = ADC_SAMPLETIME_84CYCLES;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
  */
  sConfig.Channel = ADC_CHANNEL_1;
  sConfig.Rank = 2;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
  */
  sConfig.Channel = ADC_CHANNEL_2;
  sConfig.Rank = 3;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
  */
  sConfig.Channel = ADC_CHANNEL_3;
  sConfig.Rank = 4;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
  */
  sConfig.Channel = ADC_CHANNEL_4;
  sConfig.Rank = 5;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
  */
  sConfig.Channel = ADC_CHANNEL_5;
  sConfig.Rank = 6;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
  */
  sConfig.Channel = ADC_CHANNEL_6;
  sConfig.Rank = 7;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */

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
  hcan1.Init.Prescaler = 9;
  hcan1.Init.Mode = CAN_MODE_NORMAL;
  hcan1.Init.SyncJumpWidth = CAN_SJW_1TQ;
  hcan1.Init.TimeSeg1 = CAN_BS1_3TQ;
  hcan1.Init.TimeSeg2 = CAN_BS2_1TQ;
  hcan1.Init.TimeTriggeredMode = DISABLE;
  hcan1.Init.AutoBusOff = ENABLE;
  hcan1.Init.AutoWakeUp = DISABLE;
  hcan1.Init.AutoRetransmission = ENABLE;
  hcan1.Init.ReceiveFifoLocked = DISABLE;
  hcan1.Init.TransmitFifoPriority = DISABLE;
  if (HAL_CAN_Init(&hcan1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN CAN1_Init 2 */

  /* USER CODE END CAN1_Init 2 */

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
  hi2c1.Init.ClockSpeed = 400000;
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
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 899;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 999;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim2, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_UPDATE;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */

}

/**
  * @brief TIM3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM3_Init(void)
{

  /* USER CODE BEGIN TIM3_Init 0 */

  /* USER CODE END TIM3_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_IC_InitTypeDef sConfigIC = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 899;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 999;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim3, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_IC_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigIC.ICPolarity = TIM_INPUTCHANNELPOLARITY_BOTHEDGE;
  sConfigIC.ICSelection = TIM_ICSELECTION_DIRECTTI;
  sConfigIC.ICPrescaler = TIM_ICPSC_DIV1;
  sConfigIC.ICFilter = 0;
  if (HAL_TIM_IC_ConfigChannel(&htim3, &sConfigIC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_IC_ConfigChannel(&htim3, &sConfigIC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */

}

/**
  * @brief TIM4 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM4_Init(void)
{

  /* USER CODE BEGIN TIM4_Init 0 */

  /* USER CODE END TIM4_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM4_Init 1 */

  /* USER CODE END TIM4_Init 1 */
  htim4.Instance = TIM4;
  htim4.Init.Prescaler = 899;
  htim4.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim4.Init.Period = 4999;
  htim4.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim4) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim4, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim4, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM4_Init 2 */

  /* USER CODE END TIM4_Init 2 */

}

/**
  * @brief TIM5 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM5_Init(void)
{

  /* USER CODE BEGIN TIM5_Init 0 */

  /* USER CODE END TIM5_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM5_Init 1 */

  /* USER CODE END TIM5_Init 1 */
  htim5.Instance = TIM5;
  htim5.Init.Prescaler = 899;
  htim5.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim5.Init.Period = 999;
  htim5.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim5.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim5) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim5, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim5, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM5_Init 2 */

  /* USER CODE END TIM5_Init 2 */

}

/**
  * @brief TIM7 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM7_Init(void)
{

  /* USER CODE BEGIN TIM7_Init 0 */

  /* USER CODE END TIM7_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM7_Init 1 */

  /* USER CODE END TIM7_Init 1 */
  htim7.Instance = TIM7;
  htim7.Init.Prescaler = 899;
  htim7.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim7.Init.Period = 99;
  htim7.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim7) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim7, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM7_Init 2 */

  /* USER CODE END TIM7_Init 2 */

}

/**
  * @brief TIM12 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM12_Init(void)
{

  /* USER CODE BEGIN TIM12_Init 0 */

  /* USER CODE END TIM12_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};

  /* USER CODE BEGIN TIM12_Init 1 */

  /* USER CODE END TIM12_Init 1 */
  htim12.Instance = TIM12;
  htim12.Init.Prescaler = 8999;
  htim12.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim12.Init.Period = 1999;
  htim12.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim12.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim12) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim12, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM12_Init 2 */

  /* USER CODE END TIM12_Init 2 */

}

/**
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMA2_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA2_Stream0_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA2_Stream0_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA2_Stream0_IRQn);

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOC, Brake_Light_Pin|Radiator_fans_left_MC_Pin|Radiator_fans_right_MC_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(User_LED_GPIO_Port, User_LED_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pins : Brake_Light_Pin Radiator_fans_right_MC_Pin */
  GPIO_InitStruct.Pin = Brake_Light_Pin|Radiator_fans_right_MC_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pin : Safe_State_Pin */
  GPIO_InitStruct.Pin = Safe_State_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(Safe_State_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : Green_TSAL_Pin TS_Off_Pin */
  GPIO_InitStruct.Pin = Green_TSAL_Pin|TS_Off_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pin : User_LED_Pin */
  GPIO_InitStruct.Pin = User_LED_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(User_LED_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : Radiator_fans_left_MC_Pin */
  GPIO_InitStruct.Pin = Radiator_fans_left_MC_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(Radiator_fans_left_MC_GPIO_Port, &GPIO_InitStruct);

}

/* USER CODE BEGIN 4 */
//float Susp_Mapping(uint16_t data)
//{
//  float Vadc = (3.3 / 4095) * data;
//  float returned_data = Vadc * (-22.82) + 75.24; // for linear potentiometers
//  return returned_data;
//}

uint16_t HV_Cable_Thermistor_Transfer_Function(uint16_t adcValue)
{
	float T1 = 273.15 + 25;
	float b = 3435;
	float R1 = 20000;
	float Vref = 3.3;
	
	Vout = (float)adcValue / 4095 * 3.3;
	Rth = R1 * (Vref / Vout - 1); // calculate Rthermistor
	T2 = (((T1 * b) / (b - T1 * log(10000/Rth)))-273.15)*100; // transfer function of thermistor
	uint16_t returned_data = (uint16_t)T2;
	return returned_data;
}

void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
	if (hcan->Instance == CAN1)		// CAN1 Interrupt
	{
		// get message(s) from CAN
		if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &msgHeaderRx, rxData))
			Error_Handler();
		if(msgHeaderRx.StdId == CAN_MCU_ECU_BOOLS_FRAME_ID && msgHeaderRx.DLC == CAN_MCU_ECU_BOOLS_LENGTH)	
		{
			can_mcu_ecu_bools_unpack((struct can_mcu_ecu_bools_t*)&canECUBools, rxData, msgHeaderRx.DLC);
			if (canECUBools.radiator_fans_left == true)		// && IC_period_left < 10 
			{
				fans_running = true;
//				HAL_GPIO_WritePin(Radiator_fans_left_MC_GPIO_Port, Radiator_fans_left_MC_Pin, GPIO_PIN_RESET);		// Stop fans
//				delay_ms(1000);
				HAL_GPIO_WritePin(Radiator_fans_left_MC_GPIO_Port, Radiator_fans_left_MC_Pin, GPIO_PIN_SET);			// Start fans
			}
		}
		if(msgHeaderRx.StdId == CAN_MCU_ASB_FRAME_ID && msgHeaderRx.DLC == CAN_MCU_ASB_LENGTH)	
			can_mcu_asb_unpack((struct can_mcu_asb_t*)&canASB, rxData, msgHeaderRx.DLC);
	}
}

void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc)
{
	if (hadc->Instance == ADC1)
		ADC_Ready = true;
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
	if (htim->Instance == TIM4)
		cams_start = true;
	else if (htim->Instance == TIM7)
		delay_counter++;
	else if (htim->Instance == TIM5)
		states_start = true;
//	else if (htim->Instance == TIM12)							// Timer callback used for continuous monitoring
//	{
//		radiator_fans_start = true;
//	}
}
void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef *htim)
{
	if (htim->Channel == HAL_TIM_ACTIVE_CHANNEL_2)
	{
		IC_period_left = HAL_TIM_ReadCapturedValue(htim, TIM_CHANNEL_1);		// Get the period from TIM_CHANNEL_1 for left fan
		IC_period_right = HAL_TIM_ReadCapturedValue(htim, TIM_CHANNEL_2);		// Get the period from TIM_CHANNEL_2 for right fan
		__HAL_TIM_SetCounter(htim, 0);																			// Reset counter so that we can get the correct timestamps
	}
}

void AUXinit(void)
{
	/*-------------- VARIABLES INIT --------------*/
	cams_start = false;
	ADC_Ready = false;
	states_start = false;
	radiator_fans_start = false;
	delay_counter = 0;
	
	// Digital signals
	brake_light	= false;
	left_fan_RPM = 0;
	right_fan_RPM = 0;
	IC_period_left = 0;
	IC_period_right = 0;
	IC_timeout_counter = 0;
	
	HAL_GPIO_WritePin(Radiator_fans_left_MC_GPIO_Port, Radiator_fans_left_MC_Pin, GPIO_PIN_SET);
	HAL_GPIO_WritePin(Radiator_fans_right_MC_GPIO_Port, Radiator_fans_right_MC_Pin, GPIO_PIN_SET);

	Green_TSAL 	= false;
	Safe_State	= false;
	TS_Off			= false;

	// Suspension variables
	Susp_Pot_RL	= 0;
	Susp_Pot_RR	= 0;
	Susp_SG_RL	= 0;
	Susp_SG_RR	= 0;

	// HV Cables variables
	HV_Cable_Thermistor_1 = 0;
	HV_Cable_Thermistor_2 = 0;
	T2 = 0;

	// ADC variables
	for (int i = 0; i < 7; i++)
		ADC_values[i] = 0;
	DC_Link_Voltage = 0;
	
	for(int i = 0; i < 8; i++)
	{
		rxData[i] = 0;
		statesTxData[i] = 0;
		suspTxData[i] = 0;
		cablesTxData[i] = 0;
		camR1TxData[i] = 0;
		camR2TxData[i] = 0;
		camL1TxData[i] = 0;
		camL2TxData[i] = 0;
	}
	/*---------------------------------------------*/
	
	// CAN Init section
	CAN_initialize();												// Initialize parameters
	if (HAL_CAN_Start(&hcan1) != HAL_OK)		// Start CAN
		Error_Handler();
	if(HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING) != HAL_OK)	// Activate message receive irq
		Error_Handler();
	if(HAL_CAN_ActivateNotification(&hcan1, CAN_IT_TX_MAILBOX_EMPTY) != HAL_OK)			// Activate message receive irq
		Error_Handler();

	// Begin Timer Interrupts
	HAL_TIM_IC_Start_IT(&htim3, TIM_CHANNEL_1);					// Input Capture for LEFT radiator fans
	HAL_TIM_IC_Start_IT(&htim3, TIM_CHANNEL_2);					// Input Capture for RIGHT radiator fans
	HAL_TIM_Base_Start(&htim2);													// Start ADC conversions
	HAL_TIM_Base_Start_IT(&htim5);											// AUX states flag
//	HAL_TIM_Base_Start_IT(&htim12);											// Radiator fans flag
//	HAL_TIM_Base_Start_IT(&htim4);											// Start thermal IR cameras' calculations	
	
	// Thermal IR Cameras initialization
	//Wait for the sensor to be initialized EEPROM -> RAM
//	delay_ms(5000);   
//	/* ------------ Sensor Parameter Extraction ----------- */
//	MLX90641_DumpEE(i2cAddrRR, eeMLX90641RR, &hi2c1);      // One-time EEPROM dump
//	MLX90641_DumpEE(i2cAddrRL, eeMLX90641RL, &hi2c1);
//	MLX90641_ExtractParameters(eeMLX90641RR, &mlx90641RR); // One-time parameters extraction
//	MLX90641_ExtractParameters(eeMLX90641RL, &mlx90641RL);
//	emissivityRR = MLX90641_GetEmissivity(&mlx90641RR);    // One-time emissivity extraction
//	emissivityRL = MLX90641_GetEmissivity(&mlx90641RL);
}

void CAN_initialize(void)
{
	// Initialize sent messages header
  // AUX_STATES
  AUXStatesHeaderTx.StdId 		= CAN_MCU_AUX_STATES_FRAME_ID;
  AUXStatesHeaderTx.IDE 			= CAN_MCU_AUX_STATES_IS_EXTENDED;
  AUXStatesHeaderTx.RTR 			= CAN_RTR_DATA;
	AUXStatesHeaderTx.DLC 			= CAN_MCU_AUX_STATES_LENGTH;
  
  // AUX_SUSP_R
  AUXSuspensionHeaderTx.StdId = CAN_MCU_AUX_SUSP_R_FRAME_ID;
  AUXSuspensionHeaderTx.IDE 	= CAN_MCU_AUX_SUSP_R_IS_EXTENDED;
  AUXSuspensionHeaderTx.RTR 	= CAN_RTR_DATA;
	AUXSuspensionHeaderTx.DLC 	= CAN_MCU_AUX_SUSP_R_LENGTH;
	
	// AUX_CABLES
	AUXCablesHeaderTx.StdId 		= CAN_MCU_AUX_CABLES_FRAME_ID;
  AUXCablesHeaderTx.IDE   		= CAN_MCU_AUX_CABLES_IS_EXTENDED;
  AUXCablesHeaderTx.RTR   		= CAN_RTR_DATA;
	AUXCablesHeaderTx.DLC   		= CAN_MCU_AUX_CABLES_LENGTH;
	
  // AUX_IR_CAMS_R1
  AUXIRCamsR1HeaderTx.StdId 	= CAN_MCU_AUX_IR_CAMS_R1_FRAME_ID;
  AUXIRCamsR1HeaderTx.IDE   	= CAN_MCU_AUX_IR_CAMS_R1_IS_EXTENDED;
  AUXIRCamsR1HeaderTx.RTR   	= CAN_RTR_DATA;
	AUXIRCamsR1HeaderTx.DLC   	= CAN_MCU_AUX_IR_CAMS_R1_LENGTH;

  // AUX_IR_CAMS_R2
  AUXIRCamsR2HeaderTx.StdId 	= CAN_MCU_AUX_IR_CAMS_R2_FRAME_ID;
  AUXIRCamsR2HeaderTx.IDE   	= CAN_MCU_AUX_IR_CAMS_R2_IS_EXTENDED;
  AUXIRCamsR2HeaderTx.RTR   	= CAN_RTR_DATA;
	AUXIRCamsR2HeaderTx.DLC   	= CAN_MCU_AUX_IR_CAMS_R2_LENGTH;
    
  // AUX_IR_CAMS_L1
  AUXIRCamsL1HeaderTx.StdId 	= CAN_MCU_AUX_IR_CAMS_L1_FRAME_ID;
  AUXIRCamsL1HeaderTx.IDE   	= CAN_MCU_AUX_IR_CAMS_L1_IS_EXTENDED;
  AUXIRCamsL1HeaderTx.RTR   	= CAN_RTR_DATA;
	AUXIRCamsL1HeaderTx.DLC   	= CAN_MCU_AUX_IR_CAMS_L1_LENGTH;

  // AUX_IR_CAMS_L2
  AUXIRCamsL2HeaderTx.StdId 	= CAN_MCU_AUX_IR_CAMS_L2_FRAME_ID;
  AUXIRCamsL2HeaderTx.IDE   	= CAN_MCU_AUX_IR_CAMS_L2_IS_EXTENDED;
  AUXIRCamsL2HeaderTx.RTR   	= CAN_RTR_DATA;
	AUXIRCamsL2HeaderTx.DLC   	= CAN_MCU_AUX_IR_CAMS_L2_LENGTH;
	
	// CAN filter settings
	CAN_FilterTypeDef filterConfig;
	filterConfig.FilterIdHigh 				= 0x0;
	filterConfig.FilterIdLow 					= 0x0;
	filterConfig.FilterMaskIdHigh			= 0x0;
	filterConfig.FilterMaskIdLow			= 0x0;
	filterConfig.FilterFIFOAssignment	= CAN_RX_FIFO0;
	filterConfig.FilterBank						= 0;
	filterConfig.FilterMode						= CAN_FILTERMODE_IDMASK;
	filterConfig.FilterScale					= CAN_FILTERSCALE_16BIT;
	filterConfig.FilterActivation			= ENABLE;
	filterConfig.SlaveStartFilterBank	= 0;
	
	if (HAL_CAN_ConfigFilter(&hcan1, &filterConfig) != HAL_OK)
		Error_Handler();
}

void delay_ms(uint32_t millis)
{
	delay_counter = 0;														// Start counting timer ticks from zero
	__HAL_TIM_CLEAR_IT(&htim7, TIM_IT_UPDATE);		// Clear timer interrupt
	HAL_TIM_Base_Start_IT(&htim7);								// activate TIM7 timer
	while(delay_counter < millis)									// wait till number of 100ms passed
		__WFI();
	HAL_TIM_Base_Stop_IT(&htim7);									// deactivate TIM4 timer
}
/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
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

/************************ (C) COPYRIGHT STMicroelectronics *****END OF FILE****/
