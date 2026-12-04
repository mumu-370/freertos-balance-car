#include "stm32f10x.h"
#include "FreeRTOS.h"
#include "task.h"
#include "LED.h"
#include "Serial.h"
#include "MPU6050.h"   /* MPU6050 驱动：MPU6050_Init、MPU6050_GetData 的声明 */
#include <math.h>      /* atan2() 反正切函数 */
#include "PID.h"   /* PID_t、PID_Init、PID_Update 的声明 */
#include "Motor.h"    /* Motor_SetPWM 的声明 */
#include "Key.h"      /* Key_Init、Key_Tick、Key_GetNum 的声明 */
#include "Encoder.h"  /* Encoder_Init、Encoder_Get 的声明 */
#include "semphr.h"   /* 互斥量：SemaphoreHandle_t、xSemaphoreCreateMutex */
#include "OLED.h"     /* OLED_Init、OLED_ShowString 等 */
#include "BlueSerial.h"   /* BlueSerial_Init、BlueSerial_RxFlag、BlueSerial_RxPacket */
#include <string.h>       /* strtok、strcmp */
#include <stdlib.h>       /* atof、atoi */

int16_t AX, AY, AZ;        /* 加速度计 X/Y/Z 三轴原始值 */
int16_t GX, GY, GZ;        /* 陀螺仪 X/Y/Z 三轴角速度原始值 */
float AngleAcc;            /* 加速度算出的绝对倾角（度） */
float AngleGyro;           /* 陀螺仪积分出的角度（度） */
float Angle;               /* 互补滤波后的最终角度，控制用这个 */
PID_t AnglePID;   /* 角度环实例：Target 目标角度、Actual 实际角度、Out 输出 */
uint8_t RunFlag = 0;   /* 运行标志：0=待机不输出，1=平衡运行；K1 切换 */
float LeftSpeed, RightSpeed;   /* 左右轮速度，单位：转/秒 */
float AveSpeed;                /* 平均速度 = (左+右)/2，速度环的实际值 */
PID_t SpeedPID;                /* 速度环实例：输出给 AnglePID.Target，构成串级 */
float DifSpeed;                /* 差速 = 左轮速度 - 右轮速度，转向环的实际值 */
float DifPWM;                  /* 转向环输出，左右轮的反向差速 */
PID_t TurnPID;                 /* 转向环实例 */
float LeftPWM, RightPWM;       /* 左右轮最终 PWM */
SemaphoreHandle_t IICMutex;    /* 保护 PB10/PB11 软件 IIC 的互斥量 */
volatile float JitAvgMs;       /* 最近 100 个控制周期的平均间隔（ms） */
volatile float JitMinMs;       /* 最小间隔（ms） */
volatile float JitMaxMs;       /* 最大间隔（ms） */

/* core_cm3.h 老版本没有 DWT 定义，直接按寄存器地址访问（与参考实现一致） */
#define DWT_CTRL_REG    (*(volatile uint32_t *)0xE0001000)   /* DWT 控制寄存器 */
#define DWT_CYCCNT_REG  (*(volatile uint32_t *)0xE0001004)   /* DWT 周期计数器 */
#define DEMCR_REG       (*(volatile uint32_t *)0xE000EDFC)   /* 调试异常与监控控制寄存器 */

/* DWT 周期计数器初始化：用来量任务的真实执行间隔 */
void DWT_Init(void)
{
	DEMCR_REG |= (1UL << 24);   /* TRCENA = bit24，允许访问 DWT */
	DWT_CYCCNT_REG = 0;         /* 计数清零 */
	DWT_CTRL_REG |= 1UL;        /* CYCCNTENA = bit0，启动周期计数（72MHz） */
}

/* 读一次 MPU6050 并更新全局 Angle（互补滤波），每 10ms 调用一次 */
void Angle_Update(void)
{
	xSemaphoreTake(IICMutex, portMAX_DELAY);          /* 拿 IIC 使用权，拿不到就死等 */
	MPU6050_GetData(&AX, &AY, &AZ, &GX, &GY, &GZ);    /* 读六轴原始值 */
	xSemaphoreGive(IICMutex);                         /* 读完立刻归还 */
	
	GY += 22;                                        /* 以下都是纯计算，不碰 IIC，不用锁 */
	
	AngleAcc = -atan2(AX, AZ) / 3.14159 * 180 + 2.1; /* 加速度算倾角：弧度转角度，+2.1 补零位 */
	
	AngleGyro = Angle + GY / 32768.0 * 2000 * 0.01;  /* 陀螺仪积分：起点是上一轮的 Angle */
	
	Angle = 0.01 * AngleAcc + 0.99 * AngleGyro;      /* 互补滤波：99% 陀螺仪，1% 加速度纠漂 */
}

/* TODO 1: LEDTask，每 500ms 翻转一次 LED */
void led_onTask(void*a){
(void)a;
while(1){

LED_Turn();
vTaskDelay(pdMS_TO_TICKS(500));
	
}
}
/* ControlTask，每 10ms 更新角度、执行 PID、输出电机 */
void control_Task(void *a)                        /* 任务入口，参数是创建时传的 NULL */
{
	(void)a;                                      /* 显式忽略参数，避免未使用警告 */
	TickType_t LastWake = xTaskGetTickCount();    /* 周期锚点：记录任务启动时刻的 tick */
	uint32_t Now, Delta;                          /* 本轮时刻、与上轮的间隔（CPU 周期数） */
	uint32_t LastCycle = 0;                       /* 上轮进入时刻，0 表示还没记录过 */
	uint32_t JitSum = 0, JitMax = 0, JitMin = 0xFFFFFFFF;   /* 局部累计器 */
	uint16_t JitCnt = 0;                          /* 样本数 */
	
	while (1)                                     /* 任务必须死循环 */
	{
		Now = DWT_CYCCNT_REG;                    /* 记录本轮进入时刻 */
		if (LastCycle != 0)                      /* 跳过第一轮（没有上一轮可比） */
		{
			Delta = Now - LastCycle;             /* 间隔，单位：CPU 周期 */
			JitSum += Delta;
			if (Delta > JitMax) {JitMax = Delta;}
			if (Delta < JitMin) {JitMin = Delta;}
			JitCnt++;
		}
		LastCycle = Now;
		
		Angle_Update();                    /* 读 MPU + 互补滤波，结果在全局 Angle */
		
		/* 倒地保护：倾角超过 ±50° 认为车倒了，强制停机（不会自动恢复） */
		if (Angle > 50 || Angle < -50)
		{
			RunFlag = 0;
		}
		
		if (RunFlag)                       /* 运行态：算 PID，输出电机 */
		{
			AnglePID.Actual = Angle;                  /* 实际值 = 滤波角度 */
			PID_Update(&AnglePID);                    /* 算一次角度环 */
			
			LeftPWM  = AnglePID.Out + DifPWM / 2;     /* 平均 PWM + 差速的一半 */
			RightPWM = AnglePID.Out - DifPWM / 2;     /* 平均 PWM - 差速的一半 */
			
			if (LeftPWM > 100) {LeftPWM = 100;}       /* 差速叠加后可能超程，限幅 */
			if (LeftPWM < -100) {LeftPWM = -100;}
			if (RightPWM > 100) {RightPWM = 100;}
			if (RightPWM < -100) {RightPWM = -100;}
			
			Motor_SetPWM(1, (int8_t)LeftPWM);         /* 左轮 */
			Motor_SetPWM(2, (int8_t)RightPWM);        /* 右轮 */
		}
		else                               /* 停止态：两轮 PWM 置 0，电机不带电 */
		{
			Motor_SetPWM(1, 0);
			Motor_SetPWM(2, 0);
		}
		
		if (JitCnt >= 100)   /* 满 100 个样本（1 秒）发布一次，单位换算成 ms */
		{
			JitAvgMs = JitSum / 100.0 / 72000.0;   /* 72MHz = 72000 周期/ms */
			JitMinMs = JitMin / 72000.0;
			JitMaxMs = JitMax / 72000.0;
			JitSum = 0;
			JitMax = 0;
			JitMin = 0xFFFFFFFF;
			JitCnt = 0;
		}
		
		vTaskDelayUntil(&LastWake, pdMS_TO_TICKS(10));   /* 绝对时间延时，严格 10ms */
	}
}

/* SpeedTask，每 50ms 读编码器算速度，速度环输出喂给角度环目标 */
void speed_Task(void *a)
{
	(void)a;
	TickType_t LastWake = xTaskGetTickCount();   /* 50ms 周期锚点 */
	
	while (1)
	{
		/* 读编码器增量并换算：44线/圈 × 减速比9.27666，间隔0.05s */
		LeftSpeed  = Encoder_Get(1) / 44.0 / 0.05 / 9.27666;
		RightSpeed = Encoder_Get(2) / 44.0 / 0.05 / 9.27666;
		
		AveSpeed = (LeftSpeed + RightSpeed) / 2.0;   /* 平均速度 */
		DifSpeed = LeftSpeed - RightSpeed;           /* 差速：左 - 右 */
		
		if (RunFlag)                    /* 只在运行态更新串级目标 */
		{
			SpeedPID.Actual = AveSpeed;              /* 实际值 = 平均速度 */
			PID_Update(&SpeedPID);                   /* 算速度环 */
			AnglePID.Target = SpeedPID.Out;          /* 串级：速度环输出 → 角度环目标 */
			
			TurnPID.Actual = DifSpeed;               /* 实际差速 */
			PID_Update(&TurnPID);                    /* 算转向环 */
			DifPWM = -TurnPID.Out;                   /* 取负：电机 1/2 的安装方向相反 */
		}
		
		vTaskDelayUntil(&LastWake, pdMS_TO_TICKS(50));   /* 严格 50ms，和换算里的 0.05 对应 */
	}
}

/* DispTask，每 50ms 只刷一页 OLED，8 页轮转；顺便向串口输出数据 */
void disp_Task(void *a)
{
	(void)a;
	TickType_t LastWake = xTaskGetTickCount();   /* 50ms 周期锚点 */
	uint8_t Sec = 0;                             /* 50ms 计数，满 8 = 400ms */
	uint8_t Page = 0;                            /* 当前刷新的页 0~7 */
	
	while (1)
	{
		/* 以下只写 RAM 显存（6x8 字体，每字符 6x8 像素，128 宽可放 21 字符） */
		OLED_Printf(0, 0, OLED_6X8, "  Angle");              /* 第 1 列：角度环 */
		OLED_Printf(0, 8, OLED_6X8, "P:%05.2f", AnglePID.Kp);
		OLED_Printf(0, 16, OLED_6X8, "I:%05.2f", AnglePID.Ki);
		OLED_Printf(0, 24, OLED_6X8, "D:%05.2f", AnglePID.Kd);
		OLED_Printf(0, 32, OLED_6X8, "T:%+05.1f", AnglePID.Target);
		OLED_Printf(0, 40, OLED_6X8, "A:%+05.1f", Angle);
		OLED_Printf(0, 48, OLED_6X8, "O:%+05.0f", AnglePID.Out);
		OLED_Printf(0, 56, OLED_6X8, "GY:%+05d", GY);
		
		OLED_Printf(50, 0, OLED_6X8, "Speed");               /* 第 2 列：速度环 */
		OLED_Printf(50, 8, OLED_6X8, "%05.2f", SpeedPID.Kp);
		OLED_Printf(50, 16, OLED_6X8, "%05.2f", SpeedPID.Ki);
		OLED_Printf(50, 24, OLED_6X8, "%05.2f", SpeedPID.Kd);
		OLED_Printf(50, 32, OLED_6X8, "%+05.1f", SpeedPID.Target);
		OLED_Printf(50, 40, OLED_6X8, "%+05.1f", AveSpeed);
		OLED_Printf(50, 48, OLED_6X8, "%+05.0f", SpeedPID.Out);
		OLED_Printf(50, 56, OLED_6X8, "D:%+05.0f", DifPWM);
		
		OLED_Printf(88, 0, OLED_6X8, "Turn");                /* 第 3 列：转向环 */
		OLED_Printf(88, 8, OLED_6X8, "%05.2f", TurnPID.Kp);
		OLED_Printf(88, 16, OLED_6X8, "%05.2f", TurnPID.Ki);
		OLED_Printf(88, 24, OLED_6X8, "%05.2f", TurnPID.Kd);
		OLED_Printf(88, 32, OLED_6X8, "%+05.1f", TurnPID.Target);
		OLED_Printf(88, 40, OLED_6X8, "%+05.1f", DifSpeed);
		OLED_Printf(88, 48, OLED_6X8, "%+05.0f", TurnPID.Out);
		
		xSemaphoreTake(IICMutex, portMAX_DELAY);   /* 只锁真正走 IIC 的这一页 */
		OLED_UpdatePage(Page);                     /* 刷 1 页，约 1.2ms */
		xSemaphoreGive(IICMutex);
		
		Page++;                                    /* 页号轮转 0→7→0 */
		if (Page >= 8) {Page = 0;}
		
		Serial_Printf("A:%+.1f T:%+.1f S:%+.2f D:%+.0f\r\n", Angle, AnglePID.Target, AveSpeed, DifPWM);   /* 400ms 数据行 */
		Sec++;
		if (Sec >= 8)   /* 每 400ms 打印一次抖动统计 */
		{
			Sec = 0;
			Serial_Printf("Jit avg:%.2f min:%.2f max:%.2f\r\n", JitAvgMs, JitMinMs, JitMaxMs);
		}
		
		vTaskDelayUntil(&LastWake, pdMS_TO_TICKS(50));   /* 严格 50ms */
	}
}

/* CommTask，每 20ms 检查一次蓝牙数据，解析调参/遥控指令 */
void comm_Task(void *a)
{
	(void)a;
	TickType_t LastWake = xTaskGetTickCount();   /* 20ms 周期锚点 */
	char *Tag, *Name, *Value;                    /* strtok 的三段：类别、参数名、值 */
	
	while (1)
	{
		if (BlueSerial_RxFlag == 1)              /* 收到一帧完整命令 */
		{
			Tag = strtok(BlueSerial_RxPacket, ",");   /* 第一段：slider 或 joystick */
			
			if (strcmp(Tag, "slider") == 0)           /* 滑块调参 */
			{
				Name = strtok(NULL, ",");              /* 第二段：参数名 */
				Value = strtok(NULL, ",");             /* 第三段：数值 */
				
				if (strcmp(Name, "AngleKp") == 0) {AnglePID.Kp = atof(Value);}
				else if (strcmp(Name, "AngleKi") == 0) {AnglePID.Ki = atof(Value);}
				else if (strcmp(Name, "AngleKd") == 0) {AnglePID.Kd = atof(Value);}
				else if (strcmp(Name, "SpeedKp") == 0) {SpeedPID.Kp = atof(Value);}
				else if (strcmp(Name, "SpeedKi") == 0) {SpeedPID.Ki = atof(Value);}
				else if (strcmp(Name, "SpeedKd") == 0) {SpeedPID.Kd = atof(Value);}
				else if (strcmp(Name, "TurnKp") == 0) {TurnPID.Kp = atof(Value);}
				else if (strcmp(Name, "TurnKi") == 0) {TurnPID.Ki = atof(Value);}
				else if (strcmp(Name, "TurnKd") == 0) {TurnPID.Kd = atof(Value);}
			}
			else if (strcmp(Tag, "joystick") == 0)    /* 摇杆遥控 */
			{
				int8_t LH = atoi(strtok(NULL, ","));   /* 左摇杆水平，暂不用 */
				int8_t LV = atoi(strtok(NULL, ","));   /* 左摇杆垂直：前后 */
				int8_t RH = atoi(strtok(NULL, ","));   /* 右摇杆水平：转向 */
				int8_t RV = atoi(strtok(NULL, ","));   /* 右摇杆垂直，暂不用 */
				(void)LH;
				(void)RV;
				
				SpeedPID.Target = LV / 25.0;           /* ±100 映射到 ±4 转/秒 */
				TurnPID.Target  = RH / 25.0;           /* ±100 映射到 ±4 差速目标 */
			}
			
			BlueSerial_RxFlag = 0;                     /* 处理完清标志，准备下一帧 */
		}
		
		vTaskDelayUntil(&LastWake, pdMS_TO_TICKS(20));   /* 严格 20ms */
	}
}

/* KeyTask，每 1ms 扫一次按键，K1 启停平衡 */
void key_Task(void *a)
{
	(void)a;
	TickType_t LastWake = xTaskGetTickCount();   /* 1ms 周期锚点 */
	
	while (1)
	{
		Key_Tick();                     /* 每 1ms 驱动一次按键状态机（内部 20 分频消抖） */
		
		if (Key_GetNum() == 1)          /* 取到 K1 的键值 */
		{
			if (RunFlag == 0)           /* 停止态 → 启动 */
			{
				PID_Init(&AnglePID);    /* 启动前清 PID：积分、误差归零 */
				PID_Init(&SpeedPID);    /* 速度环也要清，否则上次残留的积分会把车拽走 */
				PID_Init(&TurnPID);     /* 转向环也清 */
				RunFlag = 1;
			}
			else                        /* 运行态 → 停止 */
			{
				RunFlag = 0;
			}
		}
		
		vTaskDelayUntil(&LastWake, pdMS_TO_TICKS(1));   /* 严格 1ms 一次 */
	}
}


/* TODO 3: main 里初始化硬件、创建四个任务并启动调度器 */
int main(void)
{
	NVIC_PriorityGroupConfig(NVIC_PriorityGroup_4);
	LED_Init();
	Serial_Init();
	MPU6050_Init();   /* 必须在调度器之前：内部 Delay_ms 会改 SysTick，调度器起来后 SysTick 归 FreeRTOS */
	Motor_Init();     /* 初始化 PB12~PB15 方向脚 + TIM2 两路 PWM；漏了这句轮子不会动 */
	Key_Init();       /* PB1=K1、PB0=K2、PA5=K3、PA4=K4 */
	Encoder_Init();   /* TIM3=左轮、TIM4=右轮编码器接口 */
	OLED_Init();      /* IIC 上电稳定有延时，必须在调度器之前 */
	BlueSerial_Init();   /* USART2 PA2/PA3，9600，中断接收 */
	IICMutex = xSemaphoreCreateMutex();   /* 创建互斥量，必须在任何任务用它之前 */
	DWT_Init();       /* 调度器之前启动周期计数器 */
	AnglePID.Kp = 3;          /* 比例：3 */
	AnglePID.Ki = 0.1;        /* 积分：0.1，启动时 PID_Init 已清积分，不会再打爆 */
	AnglePID.Kd = 3;          /* 微分：3 */
	AnglePID.OutMax = 100;    /* 输出限幅 +100，对应 PWM 满量程 */
	AnglePID.OutMin = -100;   /* 输出限幅 -100 */
	PID_Init(&AnglePID);      /* 清 Target/Actual/Out/三个误差，系数不动 */
	
	SpeedPID.Kp = 1;          /* 比例：1 */
	SpeedPID.Ki = 0.03;       /* 积分：0.03 */
	SpeedPID.Kd = 0;          /* 微分：0，速度环一般不用 */
	SpeedPID.OutMax = 20;     /* 输出限幅 ±20：这个数最终变成角度环的目标角度 */
	SpeedPID.OutMin = -20;
	PID_Init(&SpeedPID);      /* Target 清 0，即目标速度 = 0：原地站住不跑 */
	
	TurnPID.Kp = 3.7;         /* 比例：3.7 */
	TurnPID.Ki = 2.5;         /* 积分：2.5 */
	TurnPID.Kd = 0.4;         /* 微分：0.4 */
	TurnPID.OutMax = 50;      /* 差速限幅 ±50：最多让左右轮相差 100 的 PWM */
	TurnPID.OutMin = -50;
	PID_Init(&TurnPID);       /* Target 清 0 = 目标差速为 0，两轮同速直行 */

	xTaskCreate(led_onTask,"LEDTASK",128,NULL,1, NULL);
	xTaskCreate(control_Task, "CTRLTASK", 320, NULL, 3, NULL);   /* 栈 320 word=1.28KB，优先级 3 */
	xTaskCreate(key_Task, "KEYTASK", 128, NULL, 4, NULL);        /* 优先级 4 > 控制，保证 1ms 扫描不被抢占 */
	xTaskCreate(speed_Task, "SPEEDTASK", 160, NULL, 2, NULL);    /* 优先级 2：低于控制3，高于显示1 */
	xTaskCreate(disp_Task, "DISPTASK", 256, NULL, 1, NULL);      /* 栈 256：OLED_Printf 内部有 vsprintf 缓冲 */
	xTaskCreate(comm_Task, "COMMTASK", 256, NULL, 1, NULL);      /* 栈 256：strtok/atof 吃栈 */
	vTaskStartScheduler();
	while (1)
	{
	}
}

void vApplicationStackOverflowHook(TaskHandle_t xTask, char *pcTaskName)
{
	(void)xTask;
	(void)pcTaskName;
	LED_ON();
	while (1)
	{
	}
}

void vApplicationMallocFailedHook(void)
{
	LED_ON();
	while (1)
	{
	}
}
