#include "pwm_Speed.h"
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"
#include "mpu6050.h"
#include "tim.h"
#include "gpio.h"
#include "pid.h"
#include "struct.h"
#include "queue.h"


#define CH_COUNT    6
//struct Frame
//{
//	float fdata[CH_COUNT];
//	unsigned char tail[4];
//};

//struct Frame sine_frame={
//	.fdata={0},
//	.tail={0x00,0x00,0x00,0x7F}
//};

//extern osMessageQId myQueue01Handle;//队列句柄
extern osThreadId pwm_speedHandle;//线程句柄
int pwm1,pwm2;//pwm
//float kp_s=6.0f,ki_s=0.0f,kd_s=1.0f;//电机一pid速度环
//float kp_p=6.0f,ki_p=0.00001f,kd_p=1.0f;//角度环

//float kp_s2=4.0f,ki_s2=0.0f,kd_s2=0.0f;//电机二pid
//float kp_p2=4.0f,ki_p2=0.0f,kd_p2=0.0f;//角度环

//pid_type_def motor_s1,motor_p1;
//pid_type_def motor_s2,motor_p2;

float set_speed1,set_angle1;//电机一设定角度
float set_speed2,set_angle2;//电机二设定角度

//float recbox[2]={0};//接收到的数据
int cnt1,cnt2;//计数
float	angle1;
float temp1,speed1;
float	angle2;
float temp2,speed2;
void PWM_Speed(void const * argument)
{
//	float PID1[3]={kp_s,ki_s,kd_s};
//	float PID2[3]={kp_p,ki_p,kd_p};
//	
//	float PID3[3]={kp_s2,ki_s2,kd_s2};
//	float PID4[3]={kp_p2,ki_p2,kd_p2};
//	
//	PID_init(&motor_s1,PID_POSITION,PID1,50,300);
//	PID_init(&motor_p1,PID_POSITION,PID2,50,50);//电机一双环初始化
//	
//	PID_init(&motor_s2,PID_POSITION,PID3,50,300);
//	PID_init(&motor_p2,PID_POSITION,PID4,50,50);//电机二双环初始化
	
  while(1)
  {
//	  xQueueReceive(myQueue01Handle,&recbox[0],2);//速度roll
//	  xQueueReceive(myQueue01Handle,&recbox[1],2);//角度yaw
////	 HAL_GPIO_WritePin(GPIOA,AIN2_Pin,GPIO_PIN_RESET);
////	 HAL_GPIO_WritePin(GPIOB,AIN1_Pin,GPIO_PIN_SET);
////	  __HAL_TIM_SET_COMPARE(&htim3,TIM_CHANNEL_1,pwm);
//	  
//	  //设定角度换算roll
//		if(recbox[0]<0)	
//	 { set_angle1=recbox[0]+360;}
//	 else
//	 {set_angle1=recbox[0];}

//	 //设定角度换算yaw
//	 if(recbox[1]<0)	
//	 { set_angle2=recbox[1]+360;}
//	 else
//	 {set_angle2=recbox[1];}
//	 
//	 
//	 //电机一双环pid
//	 PID_calc(&motor_p1,angle1,set_angle1);
//	  set_speed1=motor_p1.out;
//	 
//	  if((set_angle1-angle1)<2.0f&&(set_angle1-angle1)>-2.0f)
//	  {
//		  set_speed1=0;
//	  }
//	 
//	 	PID_calc(&motor_s1,speed1,set_speed1);
//	  pwm1=motor_s1.out;
//	  
//	  
//	  //电机二双环pid
//	 PID_calc(&motor_p2,angle2,set_angle2);
//	  set_speed2=motor_p2.out;
//	  
//	    if((set_angle2-angle2)<2.0f&&(set_angle2-angle2)>-2.0f)
//	  {
//		  set_speed2=0;
//	  }
//	  
//	  
//	  PID_calc(&motor_s2,speed2,set_speed2);
//	  pwm2=motor_s2.out;

		   __HAL_TIM_SET_COMPARE(&htim3,TIM_CHANNEL_1,500);
		  HAL_GPIO_WritePin(GPIOB,AIN2_Pin,GPIO_PIN_SET);
		HAL_GPIO_WritePin(GPIOB,AIN1_Pin,GPIO_PIN_RESET);
	  
//	  //电机一驱动
//		if(pwm1>0)
//	  {
//		   __HAL_TIM_SET_COMPARE(&htim3,TIM_CHANNEL_1,pwm1);
//		  HAL_GPIO_WritePin(GPIOB,AIN2_Pin,GPIO_PIN_SET);
//		HAL_GPIO_WritePin(GPIOB,AIN1_Pin,GPIO_PIN_RESET);
//	  }		  
//	  else if(pwm1<0)
//	  {
//		  pwm1=-pwm1;
//		  __HAL_TIM_SET_COMPARE(&htim3,TIM_CHANNEL_1,pwm1);
//		  HAL_GPIO_WritePin(GPIOB,AIN2_Pin,GPIO_PIN_RESET);
//		HAL_GPIO_WritePin(GPIOB,AIN1_Pin,GPIO_PIN_SET);
//	  }
//	  else
//	  {
//		   HAL_GPIO_WritePin(GPIOB,AIN2_Pin,GPIO_PIN_SET);
//		HAL_GPIO_WritePin(GPIOB,AIN1_Pin,GPIO_PIN_SET);
//	  }
//	  

//	  
//	  
//	  
//	  //电机二驱动
//	  if(pwm2>0)
//	  {
//		   __HAL_TIM_SET_COMPARE(&htim3,TIM_CHANNEL_2,pwm2);
//		  HAL_GPIO_WritePin(GPIOB,BIN2_Pin,GPIO_PIN_RESET);
//		HAL_GPIO_WritePin(GPIOB,BIN1_Pin,GPIO_PIN_SET);
//	  }		  
//	  else if(pwm2<0)
//	  {
//		  pwm2=-pwm2;
//		  __HAL_TIM_SET_COMPARE(&htim3,TIM_CHANNEL_2,pwm2);
//		  HAL_GPIO_WritePin(GPIOB,BIN2_Pin,GPIO_PIN_SET);
//		HAL_GPIO_WritePin(GPIOB,BIN1_Pin,GPIO_PIN_RESET);
//	  }
//	  else
//	  {
//		   HAL_GPIO_WritePin(GPIOB,BIN2_Pin,GPIO_PIN_SET);
//		HAL_GPIO_WritePin(GPIOB,BIN1_Pin,GPIO_PIN_SET);
//		  }

//  
//	  


	  
//	  sine_frame.fdata[0]=speed1;
//	  sine_frame.fdata[1]=set_speed1;
//	  
//	 HAL_UART_Transmit(&huart1,(uint8_t*)&sine_frame,sizeof(struct Frame),100);
	  
    vTaskDelay(1);
  }
}


void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)//1ms中断回调函数
{
  /* USER CODE BEGIN Callback 0 */

  /* USER CODE END Callback 0 */

  /* USER CODE BEGIN Callback 1 */
	if(htim->Instance==TIM2)
	{
		//编码器一解算数据（A电机的转速，角度）
		 cnt1=__HAL_TIM_GET_COUNTER(&htim1);
		if(cnt1>=30000)
		{
			cnt1=cnt1-65536;
		}
		temp1=(float)cnt1/(4.0f * 13.0f * 34.0f);//转一圈计数
		speed1=temp1*1000*60;//rpm
		angle1=angle1+temp1*1*360;
		
		if(angle1>360){angle1=angle1-360.0f;}
		if(angle1<0){angle1=(angle1*(-1)-360.0f)*(-1)+360.0f;}
		

		
		
		//编码器四结算数据（B电机的转速，角度）
		__HAL_TIM_SetCounter(&htim1,0);
		
		cnt2=__HAL_TIM_GET_COUNTER(&htim4);
		if(cnt2>=30000)
		{
			cnt2=cnt2-65536;
		}
		temp2=(float)cnt2/(4.0f * 13.0f * 34.0f);//转一圈计数
		speed2=temp2*1000*60;//rpm
		angle2=angle2+temp2*1*360;
		
		if(angle2>360){angle2=angle2-360.0f;}
		if(angle2<0){angle2=(angle2*(-1)-360.0f)*(-1)+360.0f;}
		

		__HAL_TIM_SetCounter(&htim4,0);

	} 
  /* USER CODE END Callback 1 */
}
	
