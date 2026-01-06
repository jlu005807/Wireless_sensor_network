/**********************************************************************************************************************************************************
* 文 件 名：App_light_switch_main.c
×
* 功    能：实验十一 简单RF实验
*
*            本实验主要是学习怎么配置CC2530RF功能。本实验主要分为3大部分，第一部分为初始化与RF相关的信息；
*            
*          第二部分为发送数据和接收数据；最后为选择模块功能函数。其中模块功能的选择是通过开发板上的按键来
*          
*          选择的，其中按键功能分配如下：
*                SW1 --- 开始测试（进入功能选择菜单）
*                SW2 --- 设置模块为接收功能（Light）
*                SW3 --- 设置模块为发送功能（Switch）
*                SW4 --- 发送模块发送命令按键
*
*               当发送模块按下SW4时，将发射一个控制命令，接收模块在接收到该命令后，将控制LDE1的亮或者灭。
*
*               其中LED6为工作指示灯，当工作不正常时，LED5将为亮状态。
*
*
*           在\include\文件和\source\文件中包含了和RF相关的一些宏和函数，用户使用这些宏
*           和函数可以简化对CC2530的RF操作，提高代码的可读性，本实验中就使用了其中的一些宏和函数。
*
* 注    意：本实验所需硬件资源：
*           OURS-CC2530RF板 2块
*           带LCD的智能主板 2块
*           
*           
*
* 版    本：V1.0
* 作    者：wuxianhai
* 日    期：2011.2.15
* 奥尔斯科技主页：www.ourselec.com
**********************************************************************************************************************************************************/
#include "hal_board.h"
#include "hal_int.h"
#include "hal_mcu.h"
#include "hal_rf.h"
#include "basic_rf.h"
#include "LCD.h"

#define RF_CHANNEL                25      // 2.4 GHz RF 使用信道25

#define PAN_ID                0x1001     //通信PANID
#define SWITCH_ADDR           0x2530      //开关模块地址
#define LIGHT_ADDR            0xBEEF      //灯模块地址
#define APP_PAYLOAD_LENGTH        1       //命令长度
#define LIGHT_TOGGLE_CMD          0       //命令数据

// 应用状态
#define IDLE                      0
#define SEND_CMD                  1

//应用角色
#define NONE                      0      
#define SWITCH                    1
#define LIGHT                     2
#define APP_MODES                 2

//按键
#define HAL_BUTTON_1              1
#define HAL_BUTTON_2              2
#define HAL_BUTTON_3              3
#define HAL_BUTTON_4              4
#define HAL_BUTTON_5              5
#define HAL_BUTTON_6              6

/* 6.1 链型单向 + 6.2 双向扩展 */
#define NODE_A_ADDR  0xA001
#define NODE_B_ADDR  0xB002
#define NODE_C_ADDR  0xC003

/* 本节点身份 */
#define ROLE_A   1
#define ROLE_B   2
#define ROLE_C   3

/* 按键分配 */
#define HAL_BUTTON_SEND_A  HAL_BUTTON_4   /* Node-A 发 */
#define HAL_BUTTON_SEND_C  HAL_BUTTON_5   /* Node-C 发（双向才用） */

/* 通信指示 LED（板子已有） */
#define LED_TXRX  1        /* 用 LED1 闪一下表示“本节点刚通信过” */

static basicRfCfg_t basicRfConfig;         //RF初始化结构体

/* 新增统一别名，与旧代码兼容 */
static uint8 txBuf[APP_PAYLOAD_LENGTH];
static uint8 rxBuf[APP_PAYLOAD_LENGTH];
#define PKT_LEN        APP_PAYLOAD_LENGTH


extern void halboardinit(void);            //硬件初始化函数
extern void ctrPCA9554FLASHLED(uint8 led); //IIC灯控制函数
extern void ctrPCA9554LED(uint8 led,uint8 operation);
extern uint8 halkeycmd(void);              //获取按键值函数



#ifdef SECURITY_CCM                        //安全密钥
static uint8 key[]= {
    0xc0, 0xc1, 0xc2, 0xc3, 0xc4, 0xc5, 0xc6, 0xc7,
    0xc8, 0xc9, 0xca, 0xcb, 0xcc, 0xcd, 0xce, 0xcf,
};
#endif

static void appMainLoop(uint8 role);
static uint8 appSelectRole(void);         //应用功能选择函数


static void appMainLoop(uint8 role)
{
    uint16 myAddr,nextHop,prevHop;

    /* 根据角色配地址与上下跳 */
    switch(role){
        case ROLE_A: myAddr=NODE_A_ADDR; nextHop=NODE_B_ADDR; prevHop=0;       break;
        case ROLE_B: myAddr=NODE_B_ADDR; nextHop=NODE_C_ADDR; prevHop=NODE_A_ADDR; break;
        case ROLE_C: myAddr=NODE_C_ADDR; nextHop=0;           prevHop=NODE_B_ADDR; break;
    }

    basicRfConfig.myAddr = myAddr;
    if(basicRfInit(&basicRfConfig)==FAILED) ctrPCA9554FLASHLED(5);
    basicRfReceiveOn();

    /* 显示节点名 */
    GUI_ClearScreen();
    GUI_PutString5_7(10,22,"Chain Net");
    GUI_PutString5_7(10,35, role==ROLE_A?"NodeA":role==ROLE_B?"NodeB":"NodeC");
    LCM_Refresh();

    /* 主循环 */
    while(1)
    {
        /* 1. 按键发包 ------------------------------------ */
        uint8 key=halkeycmd();
        if(role==ROLE_A && key==HAL_BUTTON_SEND_A)        /* A→B→C */
        {
            txBuf[0]=0x01;
            basicRfSendPacket(nextHop,txBuf,PKT_LEN);
            ctrPCA9554FLASHLED(LED_TXRX);                 /* 本节点闪 */
        }
        if(role==ROLE_C && key==HAL_BUTTON_SEND_C)        /* C→B→A 双向 */
        {
            txBuf[0]=0x02;
            basicRfSendPacket(prevHop,txBuf,PKT_LEN);
            ctrPCA9554FLASHLED(LED_TXRX);
        }

        /* 2. 收包 + 自动转发 ----------------------------- */
        while(basicRfPacketIsReady())
        {
            if(basicRfReceive(rxBuf, PKT_LEN, NULL)>0){
              ctrPCA9554FLASHLED(LED_TXRX);          /* B 收到闪 */
              
              /* 双向转发：用命令码区分方向 */
              if(rxBuf[0]==0x01 && role == ROLE_B)        /* A→C 正向 */
                  basicRfSendPacket(NODE_C_ADDR, rxBuf, PKT_LEN);
              else if(rxBuf[0]==0x02 && role == ROLE_B)   /* C→A 反向 */
                  basicRfSendPacket(NODE_A_ADDR, rxBuf, PKT_LEN);
           }
        }
    }
}

/**************************************************************************************************
 * 函数名称：appSelectRole
 *
 * 功能描述：通过SW2或SW3、SW4选择模块的应用模式。
 *                     
 *
 * 参    数：无
 *
 *
 **************************************************************************************************/
static uint8 appSelectRole(void)
{
    uint8 key;
    GUI_ClearScreen();
    GUI_PutString5_7(10,22,"Select Role:");
    GUI_PutString5_7(10,35,"SW2=NodeA");
    GUI_PutString5_7(10,48,"SW3=NodeB  SW4=NodeC");
    LCM_Refresh();
    do{ key=halkeycmd(); }while(key!=HAL_BUTTON_2 && key!=HAL_BUTTON_3 && key!=HAL_BUTTON_4);
    if(key==HAL_BUTTON_2) return ROLE_A;
    if(key==HAL_BUTTON_3) return ROLE_B;
    return ROLE_C;
}


/**************************************************************************************************
 * 函数名称：main
 *
 * 功能描述：通过不同的按键，设置模块的应用角色（接收模式或发送模式）。通过SW4发送控制命令
 *                     
 *
 * 参    数：无
 *
 * 返 回 值：无
 **************************************************************************************************/
void main(void)
{
    uint8 role;

    halboardinit();
    if(halRfInit()==FAILED)  ctrPCA9554FLASHLED(5);

    basicRfConfig.panId       = PAN_ID;
    basicRfConfig.channel     = RF_CHANNEL;
    basicRfConfig.ackRequest  = TRUE;

    ctrPCA9554FLASHLED(6);              //工作灯
    GUI_PutString5_7(10,22,"3Node Chain");
    GUI_PutString5_7(10,35,"SW1->Start");
    LCM_Refresh();
    while(halkeycmd()!=HAL_BUTTON_1);   //等待开始
    halMcuWaitMs(350);

    role = appSelectRole();             //选A/B/C
    appMainLoop(role);                  //进入主循环
}




