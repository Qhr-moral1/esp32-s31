#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

void voiceTask(void*)
{
    // TODO: 初始化语音模块。
    // TODO: 在任务循环中接收并解析语音指令。
    vTaskDelete(nullptr);
}
