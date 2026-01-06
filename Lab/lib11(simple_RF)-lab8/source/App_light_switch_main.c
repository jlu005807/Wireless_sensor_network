/**********************************************************************************************************************************************************
* 文 件 名：App_sensor_display_main.c
* 功    能：温湿度采集与显示系统
*            
*          本实验通过按键选择两种工作模式：
*                SW2 → Sensor模式（采集温湿度并发送）
*                SW3 → Display模式（接收并LCD显示）
*          
*          Sensor模式：自动每2秒采集SHT10数据并通过RF发送
*          Display模式：实时接收数据并在LCD显示
*          
* 注    意：本实验所需硬件资源：
*           OURS-CC2530RF板 2块
*           带LCD的智能主板（Display模式）
*           温湿度传感器板（Sensor模式）
*
* 版    本：V2.3 (修复重复烧录后无法显示问题)
* 作    者：Modified based on wuxianhai
* 日    期：2024.12.24
**********************************************************************************************************************************************************/
#include "hal_board.h"
#include "hal_int.h"
#include "hal_mcu.h"
#include "hal_rf.h"
#include "basic_rf.h"
#include "LCD.h"
#include "stdio.h"
#include <string.h>  // 新增：使用memset

#define RF_CHANNEL                11      // 2.4 GHz RF信道
#define PAN_ID                0x2010      // PANID
#define SENSOR_ADDR           0x2530      // 采集端地址
#define DISPLAY_ADDR          0xBEEF      // 显示端地址
#define APP_PAYLOAD_LENGTH        4       // 数据长度：温度(2字节)+湿度(2字节)

// SHT10命令定义
#define MEASURE_TEMP 0x03
#define MEASURE_HUMI 0x05
#define SCL          P1_0     // SHT10时钟
#define SDA          P1_1     // SHT10数据线

// 应用角色
#define NONE                      0      
#define SENSOR                    1
#define DISPLAY                   2

// 按键定义
#define HAL_BUTTON_1              1
#define HAL_BUTTON_2              2
#define HAL_BUTTON_3              3

// 全局变量
static uint8 pTxData[APP_PAYLOAD_LENGTH];  // 发送数据数组
static uint8 pRxData[APP_PAYLOAD_LENGTH];  // 接收数据数组
static basicRfCfg_t basicRfConfig;         // RF配置结构体
static uint8 g_d1, g_d2;                   // SHT10数据临时存储

extern void halboardinit(void);            // 硬件初始化函数
extern uint8 halkeycmd(void);              // 获取按键值函数
extern void Wait(unsigned int ms);
extern void ctrPCA9554LED(uint8 led, uint8 operation);

// SHT10驱动函数声明
void initSHT10(void);
char s_write_byte(unsigned char value);
char s_read_byte(unsigned char ack);
void s_transstart(void);
void s_connectionreset(void);
char s_measure(unsigned char mode);
char th_read(int16 *t, int16 *h);
void hardwareFullReset(void);      // 新增：硬件完全复位

#ifdef SECURITY_CCM
static uint8 key[] = {
    0xc0, 0xc1, 0xc2, 0xc3, 0xc4, 0xc5, 0xc6, 0xc7,
    0xc8, 0xc9, 0xca, 0xcb, 0xcc, 0xcd, 0xce, 0xcf,
};
#endif

// 将QWait改为宏定义，避免与iic.c中的函数冲突
#define QWait() \
    do { \
        asm("NOP"); asm("NOP"); asm("NOP"); asm("NOP"); asm("NOP"); \
        asm("NOP"); asm("NOP"); asm("NOP"); asm("NOP"); asm("NOP"); \
        asm("NOP"); \
    } while(0)

/**************************************************************************************************
 * 函数名称：hardwareFullReset
 * 功能描述：硬件完全复位，清除所有外设状态和残留数据
 **************************************************************************************************/
void hardwareFullReset(void) {
    // 1. 关闭所有中断
    DISABLE_ALL_INTERRUPTS();
    
    // 2. 强制关闭RF模块
    ISRFOFF;
    RFST = 0xC5;  // 强制关闭RF
    
    // 3. 复位看门狗
    WDCTL &= ~0x08;
    
    // 4. 清除所有GPIO状态
    P0 = 0x00;
    P1 = 0x00;
    P2 = 0x00;
    
    // 5. 清除所有外设寄存器
    ADCCON1 = 0x00;
    ADCCON2 = 0x00;
    ADCCON3 = 0x00;
    ADCL = 0x00;
    ADCH = 0x00;
    
    // 6. 复位I/O方向
    P0DIR = 0x00;
    P1DIR = 0x00;
    P2DIR = 0x00;
    
    // 8. 清除RF标志
    RFD = 0x00;
    S1CON = 0x00;
    
    // 9. 等待稳定
    Wait(100);
    
    // 10. 重新使能中断
    EA = 1;
}

/**************************************************************************************************
 * 函数名称：initSHT10
 * 功能描述：初始化SHT10通信IO
 **************************************************************************************************/
void initSHT10(void) {
    IO_DIR_PORT_PIN(1, 0, IO_OUT);
    IO_DIR_PORT_PIN(1, 1, IO_OUT);
    P1INP |= 0x03;
    SDA = 1; 
    SCL = 0;
    
    // 强制复位传感器
    s_connectionreset();
    Wait(500);  // 等待500ms确保传感器稳定
}

/**************************************************************************************************
 * 函数名称：s_write_byte
 * 功能描述：向SHT10写入一个字节
 **************************************************************************************************/
char s_write_byte(unsigned char value) {
    unsigned char i, error = 0;
    IO_DIR_PORT_PIN(1, 0, IO_OUT);
    IO_DIR_PORT_PIN(1, 1, IO_OUT);
    
    for(i = 0x80; i > 0; i /= 2) {
        if(i & value) SDA = 1;
        else SDA = 0;
        SCL = 1;
        QWait(); QWait(); QWait(); QWait(); QWait();
        SCL = 0;
        asm("NOP"); asm("NOP");
    }
    
    SDA = 1;
    IO_DIR_PORT_PIN(1, 1, IO_IN);
    SCL = 1; asm("NOP");
    error = SDA;
    QWait(); QWait(); QWait();
    IO_DIR_PORT_PIN(1, 1, IO_OUT);
    SDA = 1;
    SCL = 0;
    
    return error;
}

/**************************************************************************************************
 * 函数名称：s_read_byte
 * 功能描述：从SHT10读取一个字节
 **************************************************************************************************/
char s_read_byte(unsigned char ack) {
    unsigned char i, val = 0;
    IO_DIR_PORT_PIN(1, 0, IO_OUT);
    IO_DIR_PORT_PIN(1, 1, IO_OUT);
    SDA = 1;
    IO_DIR_PORT_PIN(1, 1, IO_IN);
    
    for(i = 0x80; i > 0; i /= 2) {
        SCL = 1;
        if(SDA) val = (val | i);
        SCL = 0;
        QWait(); QWait(); QWait(); QWait(); QWait();
    }
    
    IO_DIR_PORT_PIN(1, 1, IO_OUT);
    SDA = !ack;
    SCL = 1;
    QWait(); QWait(); QWait(); QWait(); QWait();
    SCL = 0;
    SDA = 1;
    
    return val;
}

/**************************************************************************************************
 * 函数名称：s_transstart
 * 功能描述：启动传输时序
 **************************************************************************************************/
void s_transstart(void) {
    IO_DIR_PORT_PIN(1, 0, IO_OUT);
    IO_DIR_PORT_PIN(1, 1, IO_OUT);
    SDA = 1; SCL = 0;
    QWait(); QWait();
    SCL = 1; QWait(); QWait();
    SDA = 0; QWait(); QWait();
    SCL = 0; QWait(); QWait(); QWait(); QWait(); QWait();
    SCL = 1; QWait(); QWait();
    SDA = 1; QWait(); QWait();
    SCL = 0; QWait(); QWait();
}

/**************************************************************************************************
 * 函数名称：s_connectionreset
 * 功能描述：通信复位
 **************************************************************************************************/
void s_connectionreset(void) {
    unsigned char i;
    IO_DIR_PORT_PIN(1, 0, IO_OUT);
    IO_DIR_PORT_PIN(1, 1, IO_OUT);
    SDA = 1; SCL = 0;
    
    // 产生9个时钟脉冲
    for(i = 0; i < 9; i++) {
        SCL = 1; QWait(); QWait();
        SCL = 0; QWait(); QWait();
    }
    s_transstart();
}

/**************************************************************************************************
 * 函数名称：s_measure
 * 功能描述：发送测量命令并读取数据
 **************************************************************************************************/
char s_measure(unsigned char mode) {
    unsigned char error = 0;
    unsigned int i, j;
    
    s_transstart();
    error = s_write_byte(mode);
    
    if(error) {
        return error;  // 如果写命令失败，立即返回
    }
    
    // 等待测量完成（SDA被拉低）
    IO_DIR_PORT_PIN(1, 1, IO_IN);
    for(i = 0; i < 65535; i++) {
        for(j = 0; j < 65535; j++) {
            if(SDA == 0) break;
        }
        if(SDA == 0) break;
    }
    
    if(SDA) {
        error = 1;  // 超时错误
        return error;
    }
    
    g_d1 = s_read_byte(1);
    g_d2 = s_read_byte(1);
    s_read_byte(0);  // CRC，不使用
    
    return 0;
}

/**************************************************************************************************
 * 函数名称：th_read
 * 功能描述：读取温湿度并计算
 * 
 * 返回值：
 *   0: 成功
 *   非0: 失败
 **************************************************************************************************/
char th_read(int16 *t, int16 *h) {
    unsigned char error = 0;
    float humi, temp;
    
    // 读取湿度
    error = s_measure(MEASURE_HUMI);
    if(error) {
        *t = 0;
        *h = 0;
        return error;
    }
    humi = g_d1 * 256 + g_d2;
    
    // 读取温度
    error = s_measure(MEASURE_TEMP);
    if(error) {
        *t = 0;
        *h = 0;
        return error;
    }
    temp = g_d1 * 256 + g_d2;
    
    // 计算实际值（修正：温度补偿公式）
    temp = temp * 0.01 - 40.0;
    humi = (temp - 25) * (0.01 + 0.00008 * humi) - 0.0000028 * humi * humi + 0.0405 * humi - 4;
    
    if(humi > 100) humi = 100;
    if(humi < 0.1) humi = 0.1;
    
    // 扩大10倍并四舍五入
    *t = (int16)(temp * 10 + 0.5);
    *h = (int16)(humi * 10 + 0.5);
    
    return 0;
}

/**************************************************************************************************
 * 函数名称：appSensor
 * 功能描述：Sensor模式 - 自动采集并发送温湿度
 **************************************************************************************************/
static void appSensor(void) {
    int16 tempera = 0, humidity = 0;
    uint8 readError = 0;
    uint8 retryCount = 0;
    
    // 完全清零RF配置结构体
    memset(&basicRfConfig, 0, sizeof(basicRfCfg_t));
    basicRfConfig.panId = PAN_ID;
    basicRfConfig.channel = RF_CHANNEL;
    basicRfConfig.myAddr = SENSOR_ADDR;
    basicRfConfig.ackRequest = TRUE;
    
    if(basicRfInit(&basicRfConfig) == FAILED) {
        ctrPCA9554LED(5, 1);  // LED5常亮：RF初始化失败
        while(1);
    }
    basicRfReceiveOff();
    
    // 指示灯
    ctrPCA9554LED(2, 1);  // LED2亮表示工作
    
    // 初始化传感器
    initSHT10();
    
    // 清除所有可能残留的数据
    memset(pTxData, 0, APP_PAYLOAD_LENGTH);
    
    // 测试发送一次固定数据，确保RF链路正常
    pTxData[0] = 0x12;
    pTxData[1] = 0x34;
    pTxData[2] = 0x56;
    pTxData[3] = 0x78;
    basicRfSendPacket(DISPLAY_ADDR, pTxData, APP_PAYLOAD_LENGTH);
    
    while(1) {
        // 读取温湿度，带重试机制
        readError = 1;  // 初始化为失败
        retryCount = 0;
        
        while(readError && retryCount < 5) {  // 增加到5次重试
            readError = th_read(&tempera, &humidity);
            if(readError) {
                retryCount++;
                // LED5闪烁表示读取失败
                ctrPCA9554LED(5, 1);
                Wait(100);
                ctrPCA9554LED(5, 0);
                Wait(100);
                
                // 完全复位传感器
                s_connectionreset();
                Wait(500);  // 等待500ms再重试
            }
        }
        
        if(readError) {
            // 5次重试都失败，发送错误标记值
            tempera = 0xFFFF;
            humidity = 0xFFFF;
        } else {
            // 读取成功，确保LED5熄灭
            ctrPCA9554LED(5, 0);
        }
        
        // 打包数据
        pTxData[0] = (tempera >> 8) & 0xFF;
        pTxData[1] = tempera & 0xFF;
        pTxData[2] = (humidity >> 8) & 0xFF;
        pTxData[3] = humidity & 0xFF;
        
        // 发送数据
        basicRfSendPacket(DISPLAY_ADDR, pTxData, APP_PAYLOAD_LENGTH);
        
        // LED4闪烁表示发送完成
        ctrPCA9554LED(4, 1);
        Wait(50);
        ctrPCA9554LED(4, 0);
        
        // 延时1秒
        Wait(1000);
    }
}

/**************************************************************************************************
 * 函数名称：appDisplay
 * 功能描述：Display模式 - 接收并显示温湿度
 **************************************************************************************************/
static void appDisplay(void) {
    int16 tempera = 0, humidity = 0;
    char s[32];
    uint16 rxCount = 0;
    
    // 完全清零RF配置结构体
    memset(&basicRfConfig, 0, sizeof(basicRfCfg_t));
    basicRfConfig.panId = PAN_ID;
    basicRfConfig.channel = RF_CHANNEL;
    basicRfConfig.myAddr = DISPLAY_ADDR;
    basicRfConfig.ackRequest = TRUE;
    
    if(basicRfInit(&basicRfConfig) == FAILED) {
        ctrPCA9554LED(5, 1);
        while(1);
    }
    basicRfReceiveOn();
    
    // 完全清除LCD状态
    GUI_Init();
    GUI_ClearScreen();
    GUI_SetColor(1, 0);
    GUI_PutString5_7(25, 6, "OURS-CC2530");
    GUI_PutString5_7(10, 22, "Temp: --.- C");
    GUI_PutString5_7(10, 35, "Humi: --.- %");
    GUI_PutString5_7(10, 48, "RX: 0");
    LCM_Refresh();
    
    // 指示灯
    ctrPCA9554LED(3, 1);  // LED3亮表示工作
    
    // 清除接收缓冲区
    memset(pRxData, 0, APP_PAYLOAD_LENGTH);
    
    while(1) {
        if(basicRfPacketIsReady()) {
            if(basicRfReceive(pRxData, APP_PAYLOAD_LENGTH, NULL) > 0) {
                rxCount++;
                
                // 解析数据
                tempera = (pRxData[0] << 8) | pRxData[1];
                humidity = (pRxData[2] << 8) | pRxData[3];
                
                // 检查是否为错误标记值
                if(tempera == 0xFFFF || humidity == 0xFFFF) {
                    // 显示错误信息
                    GUI_PutString5_7(10, 22, "Temp: SENSOR ERR");
                    GUI_PutString5_7(10, 35, "Humi: SENSOR ERR");
                } else {
                    // 显示温湿度
                    int8 temp_int = tempera / 10;
                    uint8 temp_frac = tempera % 10;
                    uint8 humi_int = humidity / 10;
                    uint8 humi_frac = humidity % 10;
                    
                    sprintf(s, "Temp:%d.%d C  ", temp_int, temp_frac);
                    GUI_PutString5_7(10, 22, s);
                    
                    sprintf(s, "Humi:%d.%d %%  ", humi_int, humi_frac);
                    GUI_PutString5_7(10, 35, s);
                }
                
                // 显示接收计数
                sprintf(s, "RX: %u", rxCount);
                GUI_PutString5_7(10, 48, s);
                LCM_Refresh();
                
                // LED4闪烁表示成功接收
                ctrPCA9554LED(4, 1);
                Wait(50);
                ctrPCA9554LED(4, 0);
            }
        }
        Wait(10);
    }
}

/**************************************************************************************************
 * 函数名称：appSelectMode
 * 功能描述：通过按键选择工作模式
 **************************************************************************************************/
static uint8 appSelectMode(void) {
    uint8 key;
    GUI_ClearScreen();
    GUI_PutString5_7(25, 6, "OURS-CC2530");
    GUI_PutString5_7(10, 22, "Device Mode:");
    GUI_PutString5_7(10, 35, "SW2 -> Sensor");
    GUI_PutString5_7(10, 48, "SW3 -> Display");
    LCM_Refresh();
    
    do {
        key = halkeycmd();
    } while(key == HAL_BUTTON_1);
    
    if(key == HAL_BUTTON_2) {  // Sensor模式
        GUI_ClearScreen();
        GUI_PutString5_7(10, 35, "Sensor Mode");
        GUI_PutString5_7(10, 48, "Starting...");
        LCM_Refresh();
        Wait(100);
        return SENSOR;
    }
    
    if(key == HAL_BUTTON_3) {  // Display模式
        GUI_ClearScreen();
        GUI_PutString5_7(10, 35, "Display Mode");
        GUI_PutString5_7(10, 48, "Starting...");
        LCM_Refresh();
        Wait(100);
        return DISPLAY;
    }
    
    return NONE;
}

/**************************************************************************************************
 * 函数名称：main
 **************************************************************************************************/
void main(void) {
    uint8 appMode = NONE;
    
    // 关键：程序启动时执行完全硬件复位
    hardwareFullReset();
    
    // 完全清零RF配置结构体（防止Flash残留数据污染）
    memset(&basicRfConfig, 0, sizeof(basicRfCfg_t));
    basicRfConfig.panId = PAN_ID;
    basicRfConfig.channel = RF_CHANNEL;
    basicRfConfig.ackRequest = TRUE;
    
#ifdef SECURITY_CCM
    basicRfConfig.securityKey = key;
#endif
    
    halboardinit();
    
    // 确保RF初始化前关闭所有RF中断
    INT_ENABLE(INUM_RF, INT_OFF);
    
    // 初始化RF
    if(halRfInit() == FAILED) {
        ctrPCA9554LED(5, 1);  // RF初始化失败，LED5常亮
        while(1);
    }
    
    // LCD初始提示
    GUI_Init();
    GUI_ClearScreen();  // 确保LCD完全清屏
    GUI_SetColor(1, 0);
    GUI_PutString5_7(10, 22, "Sensor/Display");
    GUI_PutString5_7(10, 35, "SW1 -> Start");
    LCM_Refresh();
    
    while(halkeycmd() != HAL_BUTTON_1);
    halMcuWaitMs(350);
    
    appMode = appSelectMode();
    
    if(appMode == SENSOR) {
        appSensor();
    } else if(appMode == DISPLAY) {
        appDisplay();
    } else {
        while(1);  // 错误
    }
}