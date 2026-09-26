#include "threads.hpp"

/* 保留 CubeMX 生成的入口；遥控映射已合并到 roboARM 控制周期。
   UART 接收仍由 DMA/中断完成，Error_tasks 独立负责挂起与恢复。 */
void RC_task(void *argument)
{
    (void)argument;
    osThreadExit();
}
