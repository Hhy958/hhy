# 温湿度屏幕显示与 Windows 界面开发

## 工程结构
- `D:\gongchengmoban\Demo_Code\User\main_freertos.c`：FreeRTOS 任务（按键、LED、蜂鸣器、串口、DHT11、LCD GUI）
- `D:\gongchengmoban\Demo_Code\User\lcd\`：野火指南者 ILI9341/ST7789V LCD 驱动（FSMC 16bit）
- `D:\gongchengmoban\Demo_Code\STemWin\`：STemWin 5.44 运行库及适配（FreeRTOS 版）
- `D:\gongchengmoban\Demo_Code\WindowsApp\温湿度监控上位机.exe`：Windows 上位机

## 功能
- LCD P1（蓝底）：实时温度、湿度、运行秒数、DHT11 状态。
- LCD P2（蓝底）：中文姓名“贺宏宇”、拼音、学号 249051191034、专业应用物理学。
- K1：切换 P1 / P2 页面；K2：蜂鸣器开关。
- 串口 115200 8N1：保留 1/2/3/4/5/0/help 指令，新增 `p`（翻页），每秒上报
  `STAT:RUN=xxxs,PAGE=P1,LED=OFF,BEEP=OFF`。
- Windows 上位机：打开 COM3 后显示温湿度、运行时间、页面/LED/蜂鸣器状态；
  “参数设置”可修改姓名、学号、专业和报警上限，保存到 `config.ini`。

## 使用
1. 用 FlyMcu 烧录 `D:\gongchengmoban\Demo_Code\Output\Hex_ZH.hex`。
2. 关闭串口助手（避免占用 COM3），双击 `WindowsApp\温湿度监控上位机.exe`。
3. 选择 COM3、115200，点击“打开串口”。
4. 修改 LCD P2 的学号/专业：改 `User\main_freertos.c` 中
   `STUDENT_ID`、`STUDENT_MAJOR` 后重新编译烧录。