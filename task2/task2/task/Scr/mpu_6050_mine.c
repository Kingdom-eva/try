#include "mpu_6050_mine.h"
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"
#include "mpu6050.h"
#include "queue.h"
#include "tim.h"

//extern osThreadId mpu_6050_mineHandle;//线程句柄
//float pitch,yaw,roll=0;

//float databox[2]={0};	//发送数组
//extern osMessageQId myQueue01Handle;

//void MPU_6050_Mine(void const * argument)
//{
//  while(1)
//  {
//	  MPU6050_DMP_Get_Date(&pitch, &roll, &yaw);//解算pitch yaw roll

//		databox[0]=roll;	
//	  xQueueSend(myQueue01Handle,&databox[0],2);//传输roll
//		databox[1]=yaw;

//	  xQueueSend(myQueue01Handle,&databox[1],2);//传输yaw
//	  vTaskDelay(1);
//	  //生产者
//  }
//}


