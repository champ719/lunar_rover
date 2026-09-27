#pragma once

#include <stdint.h>

/* 上位机 USB-CDC 链路。三个文件各管一段，互不越界：
     · others/src/callcallback/usb_callback.cpp —— USB 中断钩子，只搬字节 + 置 HOST_RX_FLAG
     · others/src/thread/task_host.cpp          —— Host_Task 任务体，等标志 + 调 Host_Poll()
     · others/src/app/Host.cpp（本头文件）       —— 协议：帧同步/校验/拆包/执行/组包/发送
   ---------------------------------------------------------------------------
   帧格式（收发包格式与参考工程 task_host.cpp 一致，详见 Host.cpp 顶部）：
     下行 46B：A5 | 3x float32 底盘速度(vx,vy,wz，占位，解析后丢弃) | 4A B5 | 使能字节
               | 4B 预留 | 6x float32 目标关节角(j1..j6) | 夹爪命令 | 4B
     上行 35B：5A 01 4A B5 | inited | count(4B) | 6x float32 实际关节角(j1..j6) | 夹爪命令 | 4B
   目标角只经 Joint::SetTarget()（保留的绝对位置入口）下发，与遥控速度模式互不干扰。 */
#define HOST_RX_FRAME_LEN    46U
#define HOST_TX_RESPONSE_LEN 35U

/* 第 7 轴（j7）按夹爪处理时的两个预设目标角 (rad)：下行夹爪命令字节 0 = 张开、非 0 = 闭合。
   默认按 j7 关节限位 ±3.0 取值；换上真实夹爪后按实际开合行程改写这两处即可。 */
#define HOST_J7_OUTWARD_ANGLE   3.0f
#define HOST_J7_INWARD_ANGLE  (-3.0f)

/* USB 中断 -> Host 任务的环形缓冲容量（实际可用 HOST_RX_QUEUE_SIZE - 1 字节） */
#define HOST_RX_QUEUE_SIZE   512U

/* 链路在线判据窗口；仅用于状态观测，不参与 hold/失能策略 */
#define HOST_LINK_TIMEOUT_MS 500U

/* USB 中断收到数据后置起的任务标志：中断侧（usb_callback.cpp）与任务侧（task_host.cpp）共用一处定义 */
#define HOST_RX_FLAG 0x00000001U

#ifdef __cplusplus
extern "C" {
#endif

/* ---- 中断侧：只在 USB 中断（CDC_Receive_HS）里调用，且必须在重新挂接接收之前调用 ---- */
void Host_UsbReceive(const uint8_t* data, uint32_t length);

/* ---- 中断侧：只在 USB 传输完成中断（CDC_TransmitCplt_HS）里调用 ----
   双缓冲状态机的一环：把已经发完的缓冲区从 reading 收回 empty。 */
void Host_TxComplete(void);

/* ---- 任务侧：由 Host_Task 在收到 HOST_RX_FLAG 后调用 ----
   把环形队列里积压的字节按协议解析：同步、校验、拆包、执行目标、回状态包。
   非阻塞，一次调用处理完当前队列里的完整帧后立即返回。 */
void Host_Poll(void);

/* 以下四个只读接口供遥测/调试使用，可被任意任务调用 */
uint8_t Host_IsOnline(void);
uint32_t Host_GetRxFrameCount(void);
uint32_t Host_GetRxDropCount(void);
uint32_t Host_GetTxDropCount(void);   /* 发送侧因缓冲区被占而丢弃的上行帧数 */

#ifdef __cplusplus
}
#endif
