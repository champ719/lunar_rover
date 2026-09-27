#include "threads.hpp"
#include "roboarm.hpp"
#include "Remote.h"

#ifdef __cplusplus
extern "C" {
#endif


extern osThreadId_t roboARMHandle;


#ifdef __cplusplus
}
#endif


extern Joint j1_left;
extern Joint j2_left;
extern Joint j3_left;
extern Joint j4_left;
extern Joint j5_left;
extern Joint j6_left;
extern Joint j7_left;

/* 挂起：先挂住执行任务（不再发命令），再失能全部电机。
   遥控接收由 UART 中断完成，Error_tasks 自身不能挂起，否则无法检测恢复。 */
static void ArmHold()
{
	using namespace Motor_DM_N;
	osThreadSuspend(roboARMHandle);
	Joint_CaptureHoldAll(); // 失能前保存，不能等到恢复时再读取被外力移动后的位置
	j1_left.Ctrl(order_byte_e::disable);
	j2_left.Ctrl(order_byte_e::disable);
	j3_left.Ctrl(order_byte_e::disable);
	j4_left.Ctrl(order_byte_e::disable);
	osDelay(1);
	j5_left.Ctrl(order_byte_e::disable);
	j6_left.Ctrl(order_byte_e::disable);
	j7_left.Ctrl(order_byte_e::disable);
	osDelay(1);
}

/* 解挂起：清错 -> 全部关节缓启动 -> 使能 -> 恢复执行任务。
   顺序很重要：缓启动必须在使能之前、且在执行任务挂起期间做，
   这样恢复后的第一帧控制命令就是从当前实测位置起算的，不会因挂起期间的位置漂移而猛冲。 */
static void ArmResume()
{
	using namespace Motor_DM_N;
	j1_left.Ctrl(order_byte_e::clear_error);
	j2_left.Ctrl(order_byte_e::clear_error);
	j3_left.Ctrl(order_byte_e::clear_error);
	j4_left.Ctrl(order_byte_e::clear_error);
	osDelay(1);
	j5_left.Ctrl(order_byte_e::clear_error);
	j6_left.Ctrl(order_byte_e::clear_error);
	j7_left.Ctrl(order_byte_e::clear_error);
	osDelay(1);
	Joint_SoftStartAll();  // 起点取最新反馈，终点保留急停前保存的位置
	osDelay(1);
	j1_left.Ctrl(order_byte_e::enable);
	j2_left.Ctrl(order_byte_e::enable);
	j3_left.Ctrl(order_byte_e::enable);
	j4_left.Ctrl(order_byte_e::enable);
	osDelay(1);
	j5_left.Ctrl(order_byte_e::enable);
	j6_left.Ctrl(order_byte_e::enable);
	j7_left.Ctrl(order_byte_e::enable);
	osDelay(1);
	osThreadResume(roboARMHandle);
}

/* implements the CubeMX "Error" thread (weak stub in freertos.c)
 *
 * 系统生命周期状态机（挂起/解挂起统一在这里做；遥控接收只在中断里更新快照，不参与状态机）：
 *   挂起条件 = 遥控丢失（连续 3s 无有效帧，上电未接遥控也算）或 急停（s1/s2 都打下）
 *   挂起     = 挂起执行任务 + 保存恢复位置 + 失能全部电机
 *   解挂起   = 清错 + 从反馈规划回保存位置 + 使能 + 恢复执行任务
 *
 * 上电后 holding 初值为 false，而遥控未上线时 Remote_IsHoldRequested() 就为 1，
 * 所以第一轮循环就会挂起；收到遥控器信息且没有急停后才第一次解挂起。 */
void Error_tasks(void *argument)
{
	UNUSED(argument);
	bool holding = false;

	for (;;)
	{
		if (Remote_IsHoldRequested() != 0U)
		{
			if (!holding)
			{
				holding = true;
				ArmHold();
			}
		}
		else if (holding)
		{
			holding = false;
			ArmResume();
		}

		osDelay(10);  // 10ms 轮询：与遥控/控制周期同量级，状态切换延迟可忽略
	}
}
