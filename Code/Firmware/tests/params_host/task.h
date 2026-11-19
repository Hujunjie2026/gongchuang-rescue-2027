/** @file task.h @brief 可控任务切换边界，在恢复抢占时投递延后的 KEY0 事件。 */
#ifndef PARAMS_HOST_TASK_H
#define PARAMS_HOST_TASK_H
void host_defer_switch(void);
int host_resume_switch(void);
#define taskENTER_CRITICAL() host_defer_switch()
#define taskEXIT_CRITICAL() ((void)host_resume_switch())
#define vTaskSuspendAll() host_defer_switch()
#define xTaskResumeAll() host_resume_switch()
#endif
