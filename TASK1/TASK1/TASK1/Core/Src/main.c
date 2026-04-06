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
#include "CRCs.h"
#include "math.h"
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
UART_HandleTypeDef huart1;

/* USER CODE BEGIN PV */
#define M_PI        3.1415926535f//Π
uint8_t START[13]={0xFA,0xAF,0x0B,0x00,0x05,0x02,0x05,0x01,0x00,0x05,0x02,0x05,0x00,};//学号启动
uint8_t rx_data[20]={0};//观察每一次接收的数据
uint8_t tx_data1[16]={0xFA,0xAF,0x1B,};//第一次传输数据
uint8_t tx_data2[12]={0xFA,0xAF,0x2B,};//第二次传输数据
uint8_t flag=0;//接收到数据标志
uint8_t stage=0,i=0;//表示第几次发送数据
uint8_t grade=0;
float rad_pitch,rad_yaw;//弧度制解算中间变量
float x1,y1,z1;//第一次解算所需参数
float x0,y0,z0,R;
float rad_angle1,rad_angle2;//第二次解算所需中间变量
float rad_yun;//云台偏角
double v1=0,v2=0,v3=0,v4=0,cx=0,cy=0;
float vx_t,vy_t;//云台坐标系下vx，xy
int16_t rd1,rd2,rd3,rd4;//转速
//第二次解算需要的参数

typedef struct{
	uint8_t robot_id;
	float distance;
	float yaw;
	float pitch;
}task1;//任务一解包数据的结构体

typedef struct{
	float x2;
	float y2;
	float yaw;
	int16_t expt_vx;
	int16_t expt_vy;
}task2;//任务二解包数据的结构体

task1 Data_Base1;
task2 Data_Base2;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART1_UART_Init(void);
/* USER CODE BEGIN PFP */
float bytes_to_float(uint8_t *buf)//将4bit数据转换为1flaot
{
	union{
		uint8_t b[4];
		float f;
	}u;
	u.b[0]=buf[0];
	u.b[1]=buf[1];
	u.b[2]=buf[2];
	u.b[3]=buf[3];
	return u.f;
}//联合
int16_t bytes_to_int16_t(uint8_t *buf)//将2bit数据转化为1int16_t
{
	return (int16_t)(buf[0]|buf[1]<<8);
}
void int16_t_to_bytes(int16_t f,uint8_t *buf)//将1int6_t数据转化为2bit
{
	buf[0]=f&0xFF;
	buf[1]=(f>>8)&0xFF;
}
void float_to_bytes(float f,uint8_t *buf)//将1float转化为4bit
{
	union
	{
		float f;
		uint8_t b[4];
	}u;
	u.f=f;
	buf[0]=u.b[0];
	buf[1]=u.b[1];
	buf[2]=u.b[2];
	buf[3]=u.b[3];
}//联合
void parse_packet1(void)//对命令一数据包解包
{
	
	if(rx_data[0]==0xFA&&rx_data[1]==0xAF&&CRC08_Verify(&rx_data[2],15))//检验帧头和CRC08校验
	{
		Data_Base1.robot_id=rx_data[3];
		Data_Base1.distance=bytes_to_float(&rx_data[4]);
		Data_Base1.yaw=bytes_to_float(&rx_data[8]);
		Data_Base1.pitch=bytes_to_float(&rx_data[12]);
	}
}
void parse_packet2(void)//对命令二数据进行解包
{
	if(rx_data[0]==0xFA&&rx_data[1]==0xAF&&CRC08_Verify(&rx_data[2],18))//检验帧头和CRC08校验
	{
		Data_Base2.x2=bytes_to_float(&rx_data[3]);
		Data_Base2.y2=bytes_to_float(&rx_data[7]);
		Data_Base2.yaw=bytes_to_float(&rx_data[11]);
		Data_Base2.expt_vx=bytes_to_int16_t(&rx_data[15]);
		Data_Base2.expt_vy=bytes_to_int16_t(&rx_data[17]);
	}
}
float rad_yun_calculate(uint8_t id,float x0,float y0)//计算云台yaw角度正方向为逆时针
{
	float rad_yun,dx,dy;
	if(id==1)//英雄
	{
		dx=x0;
		dy=10.0-y0;
		rad_yun=atan2(dy,dx);
	}
	if(id==3)//步兵
	{
		dx=x0-2.5;
		dy=12.5-y0;
		rad_yun=atan2(dy,dx);
	}
	return rad_yun;
}
double round_calculate(float v,float R)//转速计算
{
	double rd;
	rd=(60*v*1000)/(M_PI*R);
	return rd;
}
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
  MX_USART1_UART_Init();
  /* USER CODE BEGIN 2 */
	HAL_UART_Receive_IT(&huart1,&rx_data[0],17);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {	 

	  CRC08_Append(&START[2],11);
	  if(stage==0)//开始的时候进行一次学号发送
	  {
		  HAL_UART_Transmit(&huart1,START,13,10);
		  stage++;	
	  }
	if(flag==1&&rx_data[2]==0x1A)//执行命令一
	{
		parse_packet1();//解包
		rad_pitch=Data_Base1.pitch*(M_PI/180.0f);
		rad_yaw=Data_Base1.yaw*(M_PI/180.0f);
		z1=Data_Base1.distance*sinf(rad_pitch)*(-1);
		y1=Data_Base1.distance*sinf(rad_yaw)*cosf(rad_pitch);
		x1=Data_Base1.distance*cosf(rad_pitch)*cosf(rad_yaw);//对命令一数据计算
		float_to_bytes(x1,&tx_data1[3]);
		float_to_bytes(y1,&tx_data1[7]);
		float_to_bytes(z1,&tx_data1[11]);//将处理后的数据打包到tx
		CRC08_Append(&tx_data1[2],14);//校验
		HAL_UART_Transmit(&huart1,tx_data1,16,12);//发送
		flag=0;
	}
	if(flag==1&&rx_data[2]==0x2A)
	{
		parse_packet2();//解包
		x0=Data_Base2.x2-x1;
		y0=Data_Base2.y2-y1;//算出真实坐标
		vx_t=(double)Data_Base2.expt_vx/660.0f;
		vy_t=(double)Data_Base2.expt_vy/660.0f;//算出真实云台坐标系x，y轴速度
		if(Data_Base1.robot_id==1)
		{rad_angle1=(M_PI/4.0f);R=200;}
		if(Data_Base1.robot_id==3)
		{rad_angle1=(M_PI/6.0f);R=150;}
		rad_yun=rad_yun_calculate(Data_Base1.robot_id,x0,y0);//计算云台yaw角度
		rad_angle2=Data_Base2.yaw*(M_PI/180.0f)+rad_yun;
		cx=-cosf(rad_angle2)*vx_t-sinf(rad_angle2)*vy_t;
		cy=sinf(rad_angle2)*vx_t-cosf(rad_angle2)*vy_t;//计算地盘坐标系的xy轴速度
		v1=cosf(rad_angle1)*cx-sinf(rad_angle1)*cy;
		v4=-cosf(rad_angle1)*cx-sinf(rad_angle1)*cy;
		v2=cosf(rad_angle1)*cx+sinf(rad_angle1)*cy;
		v3=-cosf(rad_angle1)*cx+sinf(rad_angle1)*cy;//计算每个轮子速度
		rd1=(int16_t)round_calculate(v1,R);
		rd2=(int16_t)round_calculate(v2,R);
		rd3=(int16_t)round_calculate(v3,R);
		rd4=(int16_t)round_calculate(v4,R);//计算每个轴转速
		int16_t_to_bytes(rd1,&tx_data2[3]);
		int16_t_to_bytes(rd2,&tx_data2[5]);
		int16_t_to_bytes(rd3,&tx_data2[7]);
		int16_t_to_bytes(rd4,&tx_data2[9]);//打包
		CRC08_Append(&tx_data2[2],10);//校验
		HAL_UART_Transmit(&huart1,tx_data2,12,10);//发送
		flag=0;
	}
	if(flag==1&&rx_data[2]==0x3A)
	{
		HAL_Delay(50);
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
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)//中断函数，接受数据
{
	if(huart->Instance==USART1)
	{
		flag=1;
		HAL_UART_Receive_IT(huart,&rx_data[0],20);
	}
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
