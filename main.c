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

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "i2c_slave.h"
#include "Flash.h"
#include "defines.h"
#include "stdio.h"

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
I2C_HandleTypeDef hi2c2;

/* USER CODE BEGIN PV */

/////////	Serial 
char             				USART_TX_Buffer[100];

///////// I2C
extern 		uint8_t 			I2C_REGISTERS[NUM_OF_REGISTERS];

///////	Timer
volatile	uint16_t			Pr=0,Task1Ms=0,LedBlinkTimer=0,FirstSensorTimer=0;

/////////	Setting & Flash
_Bool										NewStngValue=0;
volatile	uint64_t			FlashData[100];

/////////	Program
volatile	uint8_t				Mode=MODE_STOP,CalibrationState=0;

/////////	Analog
int16_t									adcv[10];
int											MUXRunning=0;
volatile	int16_t 			Line_ADC[100];

/////////	Line	
volatile	int16_t 			Line_Min[100];
volatile	int16_t 			Line_Max[100];
volatile	int16_t 			Line_Avg[100];
volatile	int16_t 			Line_Threshold[100];
volatile	int16_t 			Line_Time[100];
volatile	uint8_t				Line_Logic[100];
volatile	uint8_t				Line_LogicFiltered[100];
volatile	uint8_t				FirstSensorNumber=255,NumOfFilteredOnLine=0;



/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_I2C2_Init(void);
/* USER CODE BEGIN PFP */

void TIM17_Init (void)
{
	RCC->APBENR2 |= RCC_APBENR2_TIM17EN;          /* enable clock for TIM17   */
	TIM17->PSC  = 0;
	TIM17->CR1  = 0;

	TIM17->PSC = 0;
	TIM17->ARR = 3199; //50us AutoReload
	TIM17->DIER = TIM_DIER_UIE;                   /* Update Interrupt enable */
	NVIC_EnableIRQ(TIM17_IRQn);       	  				/* TIM17   Interrupt enable */

	TIM17->CR1  |= TIM_CR1_CEN;                   /* timer enable            */
}

void TIM14_Init(void)
{
  RCC->APBENR2 |= RCC_APBENR2_TIM14EN;          /* enable clock for TIM14   */
  TIM14->PSC  = 0;
  TIM14->CR1  = 0;
  TIM14->PSC   = ( 63 );                        /* set prescaler   = 1MHz   */
  TIM14->ARR   = ( 999 );                       /* set auto-reload = 1ms    */

	TIM14->DIER = TIM_DIER_UIE;                   /* Update Interrupt enable  */
  NVIC_EnableIRQ(TIM14_IRQn);                   /* TIM14   Interrupt enable */

  TIM14->CR1  |= TIM_CR1_CEN;                   /* timer enable             */
}

void USART1_Init (void)
{
	int i;

	RCC->IOPENR |= RCC_IOPENR_GPIOBEN;
	GPIOA->MODER &= (uint32_t)~( ((uint32_t)0x03 << 18) | ((uint32_t)0x03 << 20) );  //PA9,10 Clear
	GPIOA->MODER |= (uint32_t) ( ((uint32_t)0x02 << 18) | ((uint32_t)0x02 << 20) );  //PA9,10 Alternate function mode
	
	GPIOA->AFR[1] &= (0x00000FF0); //PA9,10 AF Clear
	GPIOA->AFR[1] |= (0x00000110); //PA9,10 AF1 For USART1
	
	RCC->APBENR2 |= RCC_APBENR2_USART1EN;    	// enable USART1 clock

	USART1->BRR   = 64000000 / 115200;     		// baud @ PCLK2 64MHz
	USART1->CR1   = 0;                       	// Clear Control Register 1
	USART1->CR1   = USART_CR1_TE;//  | USART_CR1_RE;     // enable TX & RX

	
	USART1->CR3  |= USART_CR3_DMAT | USART_CR3_OVRDIS;        // Enable TX DMA Bit & RX DMA Bit
	for (i = 0; i < 0x1000; i++) __NOP();    // avoid unwanted output

	USART1->CR1  |= USART_CR1_UE;// | USART_CR1_RXNEIE_RXFNEIE;   // Enable USART3 & RX Interrupts
	//NVIC_EnableIRQ(USART3_4_IRQn);                   /* USART2  RX Interrupt enable */
}


void DMA1_CH4_Init_ForUSART1(void)
{
	DMA1_Channel4->CCR  = 0; 	/* DMA Channel 1 Disable  */

	RCC->AHBENR |= RCC_AHBENR_DMA1EN; 	/* enable peripheral clock for DMA1 */

	DMAMUX1_Channel3->CCR = 0x00000033; //Request MUX Input: USART1_TX
	DMAMUX1_RequestGenStatus->RGCFR = 0;
	//DMAMUX1_ChannelStatus->CSR = 0;
	//DMAMUX1_ChannelStatus->CFR = 0;
	//DMAMUX1_RequestGenStatus->RGSR = 0;

	DMA1_Channel4->CMAR  = (uint32_t) &USART1->TDR;    	/* set chn1 memory address    */
	DMA1_Channel4->CPAR  = (uint32_t) USART_TX_Buffer;    		/* set chn1 peripheral address*/
	DMA1_Channel4->CNDTR = 0;     		/* transmit size word         */
	
	/* configure DMA channel      */
	DMA1_Channel4->CCR	= 	(0<<14) |       //Memory to memory mode Enable
													(0<<12) |       //Channel priority level 0:Low 1:Medium 2:High 3:Very high
													(0<<10) |       //Memory size 0:8bit 1:16bit 2:32bit
													(0<< 8) |       //Peripheral size 0:8bit 1:16bit 2:32bit
													(0<< 7) |       //Memory increment mode Disable
													(1<< 6) |       //Peripheral increment mode Enable
													(0<< 5) |       //Circular mode Disable
													(0<< 4) |       //Data transfer direction  0: Read from peripheral  1: Read from memory
													(0<< 3) |       //Transfer error interrupt Disable
													(0<< 2) |       //Half transfer interrupt Disable
													(0<< 1) |       //Transfer complete interrupt Enable
													(0<< 0) ;       //Channel Disable


	/* Enable DMA1 Channel1 Transfer Complete interrupt */
	//NVIC_EnableIRQ(DMA1_Channel4_IRQn);     /* enable DMA1 Channel1 Interrupt   */
	DMA1_Channel4->CCR  |= DMA_CCR_EN;     /* DMA Channel 1 enable  */
}

void USART_SendData(int length)
{
	DMA1_Channel4->CCR  = 0;
	DMAMUX1_Channel3->CCR = 0x00000033; //Request MUX Input: USART1_TX
	DMA1_Channel4->CNDTR = length;              /* transmit size word          */
	DMA1_Channel4->CCR   = DMA_CCR_PINC | DMA_CCR_EN;       //Peripheral increment mode Enable
}


void ADC_Init(void)
{
	/*Pin Configuration*/
  RCC->IOPENR |= RCC_IOPENR_GPIOAEN;
	RCC->IOPENR |= RCC_IOPENR_GPIOBEN;
	GPIOA->MODER |= (( (0x3UL) | (0x3UL << 2) | (0x3UL << 4) | (0x3UL << 6) | (0x3UL << 8) ));  //PA0,1,2,3,4 Analog mode
	GPIOB->MODER |= (( (0x3UL) | (0x3UL << 2) | (0x3UL << 4) )); //PB0,1,2 Analog mode
	
	
	RCC->APBENR2 |= RCC_APBENR2_ADCEN;  //Enable ADC Clock
	
	ADC1->CFGR2 &= ~ADC_CFGR2_CKMODE;  	//Asynchronous clock mode
	
	ADC1->CR &= ~ADC_CR_ADEN;        // Make sure ADEN=0
	HAL_Delay(1);
	ADC1->CR |= ADC_CR_ADVREGEN;     // Enable ADC voltage regulator
	HAL_Delay(1);
	ADC1->CR |= ADC_CR_ADCAL;        // Start calibration
	while (ADC1->CR & ADC_CR_ADCAL)HAL_Delay(1); // Wait until finished
	
	RCC->CCIPR &=~RCC_CCIPR_ADCSEL;  		//ADCs clock source selection: System clock = 64MHz
	
	// Enable VREFINT channel
	ADC->CCR |= ADC_CCR_VREFEN;
	HAL_Delay(1);
	
//	ADC1->CFGR2 |= ADC_CFGR2_OVSE;            		// Enable Oversampling
//	ADC1->CFGR2 |= (2 << ADC_CFGR2_OVSR_Pos);    	// Oversampling Ratio = 8x (2)^(n+1)
//	ADC1->CFGR2 |= (3 << ADC_CFGR2_OVSS_Pos);    	// Shift 3-bits
	
	
	ADC1->CFGR1 |=  (0x00     ) |     									/* Select 12 bit resoulation */
	                ADC_CFGR1_CONT |   									/* Select Continuous conversion mode */
                  ADC_CFGR1_DMAEN | ADC_CFGR1_DMACFG;	/*Enable DMA transfer on ADC and circular mode*/

	ADC1->CHSELR = 	ADC_CHSELR_CHSEL0 | ADC_CHSELR_CHSEL1 | ADC_CHSELR_CHSEL2 | ADC_CHSELR_CHSEL3 | 
									ADC_CHSELR_CHSEL4 | ADC_CHSELR_CHSEL8 | ADC_CHSELR_CHSEL9 | ADC_CHSELR_CHSEL10; /* Channels Selection */
  ADC1->SMPR = 0x00000005;              /* Sample Rate  111: 160.5 ADC clock cycles  */
	
	/* Enable DMA */	
	/* (1) Enable the peripheral clock on DMA */
	/* (3) Configure the peripheral data register address */
	/* (4) Configure the memory address */
	/* (5) Configure the number of DMA tranfer to be performs on DMA channel 1 */
	/* (6) Configure increment, size, interrupts and circular mode */
	/* (7) Enable DMA Channel 1 */
	RCC->AHBENR |= RCC_AHBENR_DMA1EN;                  /* (1) */
	
	DMAMUX1_Channel2->CCR = 0x00000005; //Request MUX Input: ADC
	DMAMUX1_RequestGenStatus->RGCFR = 0;
	
	DMA1_Channel3->CPAR = (uint32_t) (&(ADC1->DR));    /* (3) */
	DMA1_Channel3->CMAR = (uint32_t)(adcv);            /* (4) */
	DMA1_Channel3->CNDTR = 8;                          /* (5) */
	DMA1_Channel3->CCR |= DMA_CCR_MINC  | DMA_CCR_TEIE | DMA_CCR_MSIZE_0 | DMA_CCR_PSIZE_0 | DMA_CCR_CIRC; /* (6) */
  DMA1_Channel3->CCR |= DMA_CCR_EN; /* (7) */

  /* Enable ADC */
	ADC1->CR |= ADC_CR_ADEN; 
	while ((ADC1->ISR & ADC_ISR_ADRDY) == 0);
	
	ADC1->CR |= ADC_CR_ADSTART; 
}

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */


/////////////////////////////////////////////////////////////////////////////////////////
///////////////////////////////////    TIM17 50uS      //////////////////////////////////
/////////////////////////////////////////////////////////////////////////////////////////
void TIM17_IRQHandler (void) //Every 50 uS
{
  TIM17->SR =0;
	
	Task1Ms++;
	
	
	Pr++;
	
	////////////////////////////////////// Get ADC value from MUX
	if(MUXRunning == 0) 
	{
		Line_ADC[27] = adcv[INDEX_MUX1];
		Line_ADC[25] = adcv[INDEX_MUX2];
		Line_ADC[ 5] = adcv[INDEX_MUX3];
		Line_ADC[43] = adcv[INDEX_MUX4];
		Line_ADC[12] = adcv[INDEX_MUX5];
		Line_ADC[38] = adcv[INDEX_MUX6];
		Line_ADC[19] = adcv[INDEX_MUX7];
		Line_ADC[52] = adcv[INDEX_MUX8];
	}
	else if(MUXRunning == 1) 
	{
		Line_ADC[28] = adcv[INDEX_MUX1];
		Line_ADC[ 4] = adcv[INDEX_MUX3];
		Line_ADC[11] = adcv[INDEX_MUX5];
		Line_ADC[18] = adcv[INDEX_MUX7];
	}
	else if(MUXRunning == 2) 
	{
		Line_ADC[ 0] = adcv[INDEX_MUX1];
		Line_ADC[41] = adcv[INDEX_MUX3];
		Line_ADC[40] = adcv[INDEX_MUX5];
		Line_ADC[54] = adcv[INDEX_MUX7];
	}
	else if(MUXRunning == 3) 
	{
		Line_ADC[26] = adcv[INDEX_MUX1];
		Line_ADC[29] = adcv[INDEX_MUX2];
		Line_ADC[ 6] = adcv[INDEX_MUX3];
		Line_ADC[42] = adcv[INDEX_MUX4];
		Line_ADC[13] = adcv[INDEX_MUX5];
		Line_ADC[39] = adcv[INDEX_MUX6];
		Line_ADC[20] = adcv[INDEX_MUX7];
		Line_ADC[53] = adcv[INDEX_MUX8];
	}
	else if(MUXRunning == 4) 
	{
		Line_ADC[ 1] = adcv[INDEX_MUX1];
		Line_ADC[33] = adcv[INDEX_MUX2];
		Line_ADC[ 7] = adcv[INDEX_MUX3];
		Line_ADC[47] = adcv[INDEX_MUX4];
		Line_ADC[14] = adcv[INDEX_MUX5];
		Line_ADC[34] = adcv[INDEX_MUX6];
		Line_ADC[21] = adcv[INDEX_MUX7];
		Line_ADC[48] = adcv[INDEX_MUX8];
	}
	else if(MUXRunning == 5) 
	{
		Line_ADC[ 3] = adcv[INDEX_MUX1];
		Line_ADC[30] = adcv[INDEX_MUX2];
		Line_ADC[10] = adcv[INDEX_MUX3];
		Line_ADC[44] = adcv[INDEX_MUX4];
		Line_ADC[17] = adcv[INDEX_MUX5];
		Line_ADC[37] = adcv[INDEX_MUX6];
		Line_ADC[24] = adcv[INDEX_MUX7];
		Line_ADC[51] = adcv[INDEX_MUX8];
	}
	else if(MUXRunning == 6) 
	{
		Line_ADC[ 2] = adcv[INDEX_MUX1];
		Line_ADC[32] = adcv[INDEX_MUX2];
		Line_ADC[ 8] = adcv[INDEX_MUX3];
		Line_ADC[46] = adcv[INDEX_MUX4];
		Line_ADC[15] = adcv[INDEX_MUX5];
		Line_ADC[35] = adcv[INDEX_MUX6];
		Line_ADC[22] = adcv[INDEX_MUX7];
		Line_ADC[49] = adcv[INDEX_MUX8];
	}
	else if(MUXRunning == 7) 
	{
		Line_ADC[55] = adcv[INDEX_MUX1]; //Ball Sensor
		Line_ADC[31] = adcv[INDEX_MUX2];
		Line_ADC[ 9] = adcv[INDEX_MUX3];
		Line_ADC[45] = adcv[INDEX_MUX4];
		Line_ADC[16] = adcv[INDEX_MUX5];
		Line_ADC[36] = adcv[INDEX_MUX6];
		Line_ADC[23] = adcv[INDEX_MUX7];
		Line_ADC[50] = adcv[INDEX_MUX8];
	}
	
	MUXRunning++;
	if(MUXRunning > 7) 
	{
		MUXRunning = 0;
	}
	
	TSSP_ADD_A((MUXRunning & 0x01));
	TSSP_ADD_B((MUXRunning & 0x02));
	TSSP_ADD_C((MUXRunning & 0x04));
	
	
	////////////////////////////////////// IR Filter Timer
	for(uint16_t	i=0;i<55;i++)
	{
		if(Line_Logic[i]) 
		{
			Line_Time[i]++;
			if(Line_Time[i] > IR_FILTER_TIME) Line_LogicFiltered[i] = 1;
		}
		else 							
		{
			Line_Time[i] = 0;
			Line_LogicFiltered[i] = 0;
		}
	}
	
}


/////////////////////////////////////////////////////////////////////////////////////////
////////////////////////////////////    TIM14 1mS    ////////////////////////////////////
/////////////////////////////////////////////////////////////////////////////////////////

void 	TIM14_IRQHandler (void) //Every 1 mS
{
	TIM14->SR =0;

	
	LedBlinkTimer++;
	if(NumOfFilteredOnLine == 0) 
	{
		FirstSensorTimer++;
		if(FirstSensorTimer > 10) 
		{
			FirstSensorTimer = 0;
			FirstSensorNumber = 255;
		}
	}
	else FirstSensorTimer = 0;
	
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
  MX_I2C2_Init();
  /* USER CODE BEGIN 2 */
	
	TIM17_Init();
	TIM14_Init();
	
	USART1_Init();
	DMA1_CH4_Init_ForUSART1();
	
	if (HAL_I2C_EnableListen_IT(&hi2c2) != HAL_OK)
  {
		LED(1);
	  Error_Handler();
  }
	
	ADC_Init();
	
	
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
	
	
	for(int i = 0; i < LINE_SENSOR_COUNT; i++)
	{
		Line_Threshold[i] = Read_Flash(i) & 0x000000000000FFFF;
	}
	Task1Ms = 0;
	CalibrationState = 0;
	
	_Bool	LedBlink = 0;
  while (1)
  {
		//LED(1);
		
		////////////////////////////////////////////////////////////////////////////////////////////
		/////////////////////////////////////  POWER CONTROL  //////////////////////////////////////
		////////////////////////////////////////////////////////////////////////////////////////////
		if(Mode == MODE_RUN || Mode == MODE_START_CAL) 
		{
			SENSOR_POWER(1);
		}
		else
		{
			SENSOR_POWER(0);
		}	
		
		////////////////////////////////////////////////////////////////////////////////////////////
		///////////////////////////////////////  Calibration  //////////////////////////////////////
		////////////////////////////////////////////////////////////////////////////////////////////
		if(Mode == MODE_START_CAL && CalibrationState == 0) 
		{
			CalibrationState = 1;
		}
		else if(Mode == MODE_END_CAL && CalibrationState == 2)
		{
			CalibrationState = 3;
		}
	
		if(CalibrationState)
		{
			if(CalibrationState == 1)
			{
				// Initialize min and max
				for(int i = 0; i < LINE_SENSOR_COUNT; i++)
				{
					Line_Min[i] = 4095;
					Line_Max[i] = 0;
				}
				CalibrationState = 2;
			}
			
			else if(CalibrationState == 2)
			{
				for(int i = 0; i < LINE_SENSOR_COUNT; i++)
				{
					if(Line_ADC[i] < Line_Min[i])
							Line_Min[i] = Line_ADC[i];

					if(Line_ADC[i] > Line_Max[i])
							Line_Max[i] = Line_ADC[i];
				}
			}
			
			else if(CalibrationState == 3)
			{
				// Calculate average and threshold after key pressed
				for(int i = 0; i < LINE_SENSOR_COUNT; i++)
				{
					Line_Avg[i] = (Line_Min[i] + Line_Max[i]) / 2;

					uint16_t range = Line_Max[i] - Line_Min[i];

					// threshold = min + 20% of range
					Line_Threshold[i] = Line_Min[i] + (range * (LINE_THRESHOLD_PERCENT / 100.0));
					
					FlashData[i] = Line_Threshold[i] & 0x000000000000FFFF;
				}
				
				SaveDataToFlash();
				
				CalibrationState = 0;
			}
		}
		
		
		////////////////////////////////////////////////////////////////////////////////////////////
		/////////////////////////////////////  LOGIC OUTPUT  ///////////////////////////////////////
		////////////////////////////////////////////////////////////////////////////////////////////
		
		
		for(int i = 0; i < LINE_SENSOR_COUNT; i++)
		{
			if(Line_ADC[i] > (Line_Threshold[i] + LINE_ADC_HYSTERSIS) )
			{
				Line_Logic[i] = 0x01;
			}
			else if(Line_ADC[i] < (Line_Threshold[i]- LINE_ADC_HYSTERSIS) )
				Line_Logic[i] = 0x00;
		}
		
		if(Task1Ms > 19) 
		{
			Task1Ms = 0;
			
			NumOfFilteredOnLine = 0;
			uint8_t	OutByte = 0x00;
			uint8_t	Reg = 4;
			
			for(int i=0;i<LINE_SENSOR_COUNT;i+=8)
			{
				OutByte = 0x00;
				for(int j=0;j<8;j++)
				{
					if(Line_LogicFiltered[i + j]) 	
					{
						OutByte |= 0x80;	
						NumOfFilteredOnLine++; 
						if(FirstSensorNumber == 255) 
						{
							FirstSensorNumber = i + j;
						}
					}
					if(j<7) OutByte >>= 1;
				}
				I2C_REGISTERS[Reg++] = OutByte; //Reg 4...11
			}
			I2C_REGISTERS[Reg++] = Line_ADC[55] / 16; //Reg 12 //Ball Sensor
			I2C_REGISTERS[Reg++] = NumOfFilteredOnLine;
			I2C_REGISTERS[Reg] = FirstSensorNumber;
		}
		
		
		
		////////////////////////////////////////////////////////////////////////////////////////////
		/////////////////////////////////////  LED CONTROL  ////////////////////////////////////////
		////////////////////////////////////////////////////////////////////////////////////////////
		if(Mode == MODE_RUN)				LED(NumOfFilteredOnLine > 0);
		else if(Mode == MODE_START_CAL)
		{
			LED(LedBlinkTimer < 100);
			if(LedBlinkTimer > 200) LedBlinkTimer = 0;
		}
		else 		LED(0);
		
		
		if(Pr > 19)
		{
			Pr = 0;
			
			//if(Mode == MODE_RUN) 	I2C_REGISTERS[4]++;
			//if(Mode == MODE_STOP) I2C_REGISTERS[4] = 50;
			//if(Mode == MODE_CAL) 	I2C_REGISTERS[4] = 200;
			//int indx = 48;
			//USART_SendData(sprintf(USART_TX_Buffer,"%4u,%4u,%4u,%4u,%4u,%4u,%4u,%4u\r\n",Line_ADC[indx + 0],Line_ADC[indx + 1],Line_ADC[indx + 2],Line_ADC[indx + 3],Line_ADC[indx + 4],Line_ADC[indx + 5],Line_ADC[indx + 6],Line_ADC[indx + 7]));
			USART_SendData(sprintf(USART_TX_Buffer,"%u,%u,%u\r\n",Line_ADC[0],Line_Logic[0],Line_LogicFiltered[0]));
		}
		
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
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
  HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSIDiv = RCC_HSI_DIV1;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = RCC_PLLM_DIV1;
  RCC_OscInitStruct.PLL.PLLN = 8;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief I2C2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C2_Init(void)
{

  /* USER CODE BEGIN I2C2_Init 0 */

  /* USER CODE END I2C2_Init 0 */

  /* USER CODE BEGIN I2C2_Init 1 */

  /* USER CODE END I2C2_Init 1 */
  hi2c2.Instance = I2C2;
  hi2c2.Init.Timing = 0x00C12166;
  hi2c2.Init.OwnAddress1 =0x40;
  hi2c2.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c2.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c2.Init.OwnAddress2 = 0;
  hi2c2.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
  hi2c2.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c2.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c2) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Analogue filter
  */
  if (HAL_I2CEx_ConfigAnalogFilter(&hi2c2, I2C_ANALOGFILTER_ENABLE) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Digital filter
  */
  if (HAL_I2CEx_ConfigDigitalFilter(&hi2c2, 0) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C2_Init 2 */

	hi2c2.Init.OwnAddress1 = 0x40;
  if (HAL_I2C_Init(&hi2c2) != HAL_OK)
  {
    Error_Handler();
  }
	
  /* USER CODE END I2C2_Init 2 */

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
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOF_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13|GPIO_PIN_14|GPIO_PIN_15|GPIO_PIN_6
                          |GPIO_PIN_7, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOF, GPIO_PIN_0|GPIO_PIN_1, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5|GPIO_PIN_6|GPIO_PIN_7|GPIO_PIN_8
                          |GPIO_PIN_11|GPIO_PIN_12|GPIO_PIN_15, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_10|GPIO_PIN_11|GPIO_PIN_12|GPIO_PIN_15
                          |GPIO_PIN_3|GPIO_PIN_4|GPIO_PIN_5|GPIO_PIN_6
                          |GPIO_PIN_7|GPIO_PIN_8|GPIO_PIN_9, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOD, GPIO_PIN_0|GPIO_PIN_1|GPIO_PIN_2|GPIO_PIN_3, GPIO_PIN_RESET);

  /*Configure GPIO pins : PC13 PC14 PC15 PC6
                           PC7 */
  GPIO_InitStruct.Pin = GPIO_PIN_13|GPIO_PIN_14|GPIO_PIN_15|GPIO_PIN_6
                          |GPIO_PIN_7;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pins : PF0 PF1 */
  GPIO_InitStruct.Pin = GPIO_PIN_0|GPIO_PIN_1;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOF, &GPIO_InitStruct);

  /*Configure GPIO pins : PA5 PA6 PA7 PA8
                           PA11 PA12 PA15 */
  GPIO_InitStruct.Pin = GPIO_PIN_5|GPIO_PIN_6|GPIO_PIN_7|GPIO_PIN_8
                          |GPIO_PIN_11|GPIO_PIN_12|GPIO_PIN_15;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pins : PB10 PB11 PB12 PB15
                           PB3 PB4 PB5 PB6
                           PB7 PB8 PB9 */
  GPIO_InitStruct.Pin = GPIO_PIN_10|GPIO_PIN_11|GPIO_PIN_12|GPIO_PIN_15
                          |GPIO_PIN_3|GPIO_PIN_4|GPIO_PIN_5|GPIO_PIN_6
                          |GPIO_PIN_7|GPIO_PIN_8|GPIO_PIN_9;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pins : PA9 PA10 */
  GPIO_InitStruct.Pin = GPIO_PIN_9|GPIO_PIN_10;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  GPIO_InitStruct.Alternate = GPIO_AF1_USART1;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pins : PD0 PD1 PD2 PD3 */
  GPIO_InitStruct.Pin = GPIO_PIN_0|GPIO_PIN_1|GPIO_PIN_2|GPIO_PIN_3;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);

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
#ifdef USE_FULL_ASSERT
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
