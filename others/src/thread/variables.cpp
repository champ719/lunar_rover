#include "bsp_tim.hpp"
#include "mathetics.hpp"
#include "pid.hpp"
#include "roboarm.hpp"
#include "roboarm_kinematics.hpp"
#include "Host.h"
#include "ring_buffer.hpp"

/* 
          上电机械零位      上电关节角
j1 8009p  -0.21044         
j2 8009p -2.38221
j3 4340p 0.99863
j4 4310P -2.80770
J5 4310P 0.58819
J6 4310 -1.448012
J7 3507 -1.28081
*/
/* place all variables in one file to avoid initialization order issues */

Timebase_Timer micro_base;

/* Match MX_FDCAN3_Init(): standard-ID classic CAN frames for DAMIAO motors. */
Bsp_CAN abc_can3(&hfdcan3, false, true, true);

constexpr Motor_DM_N::param_factor_s dm3507 = Motor_DM_N::MakeFactors(6.28318f, 50.f, 5.f);
constexpr Motor_DM_N::param_factor_s dm4340p = Motor_DM_N::MakeFactors(6.28318f, 10.f, 28.f);
constexpr Motor_DM_N::param_factor_s dm4310 = Motor_DM_N::MakeFactors(6.28318f, 30.f, 10.f);
constexpr Motor_DM_N::param_factor_s dm4310p = Motor_DM_N::MakeFactors(6.28318f, 30.f, 10.f);
constexpr Motor_DM_N::param_factor_s dm8009p = Motor_DM_N::MakeFactors(6.28318f, 45.f, 54.f);

/* 满量程遥控速度 (rad/s)，由旧步长 / 0.01s 换算，保留原有效速度。
   j6/j7 原注释与数值不一致，这里按实际原值 0.012rad/10ms 保留为 1.2rad/s。 */
constexpr float remote_vel_max_j1 = 1.2f;
constexpr float remote_vel_max_j2 = 0.8f;
constexpr float remote_vel_max_j3 = 0.8f;
constexpr float remote_vel_max_j4 = 1.0f;
constexpr float remote_vel_max_j5 = 1.0f;
constexpr float remote_vel_max_j6 = 1.2f;
constexpr float remote_vel_max_j7 = 1.2f; // 当前遥控映射仍未分配 j7

/* 构造参数尾部：pid_cfg, kp_pos(MIT kp), kp_vel(MIT kd), kq_vel(速度误差→力矩补偿, Nm·s/rad), remote_vel_max。
   kq_vel 只给"顶满 MIT kd 也追不上 v_cmd"的关节开（当前只有 j2）：它等效提高速度环增益，
   但比电机内部 kd 多一拍 CAN + 一个任务周期的延迟，起点取 2.0 Nm·s/rad（≈ MIT kd 的 40%，
   按 4000 ↔ 4.884 的映射估算），取大同样会振。 */
__attribute__((used)) Joint j1_left(0x11, 0x01, dm8009p, abc_can3,
	0.f, {Math_N::two_pi - 2.8f, -1.7f}, 
	-0.14122, RoboArm_N::mdh_left[0],  
	RoboArm_Pid::j1_left, 600, 4000, 0.f, remote_vel_max_j1);

__attribute__((used)) Joint j2_left(0x12, 0x02, dm8009p, abc_can3,
	-2.8f, {Math_N::two_pi - 2.4f, 1.75f}, 
	-2.38192f, RoboArm_N::mdh_left[1],  
	RoboArm_Pid::j2_left, 500, 4000, 2.f, remote_vel_max_j2);

__attribute__((used)) Joint j3_left(0x13, 0x03, dm4340p, abc_can3,
	-0.0510056764f, {0.99f, -Math_N::pi}, 
	1.00439f, RoboArm_N::mdh_left[2], 
	RoboArm_Pid::j3_left, 0, 4000, 0.f, remote_vel_max_j3);

__attribute__((used)) Joint j4_left(0x14, 0x04, dm4310p, abc_can3,
	-2.80770f, {Math_N::two_pi - 0.15f, 0.8f},
	-2.80760, RoboArm_N::mdh_left[3], 
	RoboArm_Pid::j4_left, 0, 900, 0.f, remote_vel_max_j4);

__attribute__((used)) Joint j5_left(0x15, 0x05, dm4310, abc_can3,
	0.0774672702f, {1.f, -2.6f}, 
	0.62223f, RoboArm_N::mdh_left[4],  
	RoboArm_Pid::j5_left, 200, 1500, 0.f, remote_vel_max_j5);

__attribute__((used)) Joint j6_left(0x16, 0x06, dm4310, abc_can3,
	-0.8f, {1.8f, 2.85f - Math_N::two_pi}, 
	-0.77208, RoboArm_N::mdh_left[5],  
	RoboArm_Pid::j6_left, 0, 500, 0.f, remote_vel_max_j6);

__attribute__((used)) Joint j7_left(0x17, 0x07, dm3507, abc_can3,
	-0.00671127299f, {3.f, -3.f}, 
	3.11051f, RoboArm_N::mdh_left[6],  
	RoboArm_Pid::j7_left, 0, 0, 0.f, remote_vel_max_j7);

/* 7 DAMIAO joint motors on FDCAN3 (motor_id 0x01..0x06, host_id 0x11..0x16).
   Add more Joint instances here (e.g. j7: 0x17/0x07) if the arm grows. */

/* 机械臂运动学：解算连杆单位向量（Joint::angle.base）与重力前馈（Joint::tg） */
RoboArmKine robo_arm_kine({j1_left, j2_left, j3_left, j4_left, j5_left, j6_left, j7_left});

/* 挂起执行任务后、失能前保存一次，挂起期间的反馈变化不能更新恢复目标。 */
void Joint_CaptureHoldAll()
{
	j1_left.CaptureHoldPosition();
	j2_left.CaptureHoldPosition();
	j3_left.CaptureHoldPosition();
	j4_left.CaptureHoldPosition();
	j5_left.CaptureHoldPosition();
	j6_left.CaptureHoldPosition();
	j7_left.CaptureHoldPosition();
}

/* 全部关节缓启动：解挂起/使能之前调用，从当前实测位置规划回保存的位置。
   必须在执行任务挂起期间调用（Error_tasks 负责保证这个顺序）。 */
void Joint_SoftStartAll()
{
	j1_left.SoftStart();
	j2_left.SoftStart();
	j3_left.SoftStart();
	j4_left.SoftStart();
	j5_left.SoftStart();
	j6_left.SoftStart();
	j7_left.SoftStart();
}

/* 供 C 侧（Remote.c）在控制周期内按索引提交归一化速度比例：0..6 -> j1..j7，范围 [-1, 1]。
   Joint 内部按 remote_vel_max 换算 rad/s，UpdateReference 约束速度后积分。 */
extern "C" void Joint_SetRemoteVelocity(const uint8_t idx, const float ratio, const uint8_t sticks_neutral)
{
	switch (idx)
	{
	case 0U: j1_left.SetRemoteVelocity(ratio, sticks_neutral != 0U); break;
	case 1U: j2_left.SetRemoteVelocity(ratio, sticks_neutral != 0U); break;
	case 2U: j3_left.SetRemoteVelocity(ratio, sticks_neutral != 0U); break;
	case 3U: j4_left.SetRemoteVelocity(ratio, sticks_neutral != 0U); break;
	case 4U: j5_left.SetRemoteVelocity(ratio, sticks_neutral != 0U); break;
	case 5U: j6_left.SetRemoteVelocity(ratio, sticks_neutral != 0U); break;
	case 6U: j7_left.SetRemoteVelocity(ratio, sticks_neutral != 0U); break;
	default: break;
	}
}

/* ===== 上位机 USB-CDC 链路（中断 usb_callback.cpp / 任务 task_host.cpp / 协议 app/Host.cpp）=====
   host_usb_queue：USB 中断写、Host_Task 读的无锁 SPSC 环形队列；
   host_link_tick：最近一次收到 USB 数据包的 HAL tick（中断写、Host_IsOnline 读）；
   host_rx_frames：完整合法帧计数（任务写）；host_rx_drop：队列满丢弃的数据包数（中断写）；
   host_tx_drop：上行帧“就绪但还没发出去就被新帧顶掉”的次数（任务写，双缓冲状态机）。
   全部放在本文件，与其它全局对象一样避开初始化顺序问题。 */
Ring_Queue<uint8_t, HOST_RX_QUEUE_SIZE> host_usb_queue;
volatile uint32_t host_link_tick = 0U;
volatile uint32_t host_rx_frames = 0U;
volatile uint32_t host_rx_drop = 0U;
volatile uint32_t host_tx_drop = 0U;

