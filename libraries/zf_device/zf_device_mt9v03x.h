/*********************************************************************************************************************
* TC377 Opensourec Library 即（TC377 开源库）是一个基于官方 SDK 接口的第三方开源库
* Copyright (c) 2022 SEEKFREE 逐飞科技
*
* 本文件是 TC377 开源库的一部分
*
* TC377 开源库 是免费软件
* 您可以根据自由软件基金会发布的 GPL（GNU General Public License，即 GNU通用公共许可证）的条款
* 即 GPL 的第3版（即 GPL3.0）或（您选择的）任何后来的版本，重新发布和/或修改它
*
* 本开源库的发布是希望它能发挥作用，但并未对其作任何的保证
* 甚至没有隐含的适销性或适合特定用途的保证
* 更多细节请参见 GPL
*
* 您应该在收到本开源库的同时收到一份 GPL 的副本
* 如果没有，请参阅<https://www.gnu.org/licenses/>
*
* 额外注明：
* 本开源库使用 GPL3.0 开源许可证协议 以上许可申明为译文版本
* 许可申明英文版在 libraries/doc 文件夹下的 GPL3_permission_statement.txt 文件中
* 许可证副本在 libraries 文件夹下 即该文件夹下的 LICENSE 文件
* 欢迎各位使用并传播本程序 但修改内容时必须保留逐飞科技的版权声明（即本声明）
*
* 文件名称          zf_device_mt9v03x
* 公司名称          成都逐飞科技有限公司
* 版本信息          查看 libraries/doc 文件夹内 version 文件 版本说明
* 开发环境          ADS v1.10.2
* 适用平台          TC377TP
* 店铺链接          https://seekfree.taobao.com/
*
* 修改记录
* 日期              作者                备注
* 2022-11-04       pudding            first version
* 2023-04-28       pudding            增加中文注释说明
********************************************************************************************************************/
/*********************************************************************************************************************
* 接线定义：
*                  ------------------------------------
*                  模块管脚             单片机管脚
*                  TXD                查看 zf_device_mt9v03x.h 中 MT9V03X_COF_UART_TX 宏定义
*                  RXD                查看 zf_device_mt9v03x.h 中 MT9V03X_COF_UART_RX 宏定义
*                  PCLK               查看 zf_device_mt9v03x.h 中 MT9V03X_PCLK_PIN 宏定义
*                  VSY                查看 zf_device_mt9v03x.h 中 MT9V03X_VSYNC_PIN 宏定义
*                  D0-D7              查看 zf_device_mt9v03x.h 中 MT9V03X_DATA_PIN 宏定义 从该定义开始的连续八个引脚
*                  VCC                3.3V电源
*                  GND                电源地
*                  其余引脚悬空
*                  ------------------------------------
********************************************************************************************************************/

#ifndef _zf_device_mt9v03x_h_
#define _zf_device_mt9v03x_h_

#include "zf_common_typedef.h"
#include "zf_device_type.h"

//================================================定义 MT9V03X 基本配置================================================
#define MT9V03X_COF_UART        (UART_1)                                        // 配置摄像头所使用到的串口
#define MT9V03X_COF_BAUR        (9600)                                          // 总钻风配置串口波特率
#define MT9V03X_COF_UART_TX     (UART1_RX_P02_3)                                // 总钻风 UART-TX 引脚 要接在单片机 RX 上
#define MT9V03X_COF_UART_RX     (UART1_TX_P02_2)                                // 总钻风 UART-RX 引脚 要接在单片机 TX 上

#define MT9V03X_COF_IIC_DELAY   (800)                                           // 总钻风 IIC 延时
#define MT9V03X_COF_IIC_SCL     (P02_3)                                         // 总钻风 IIC-SCL 引脚
#define MT9V03X_COF_IIC_SDA     (P02_2)                                         // 总钻风 IIC-SDA 引脚

#define MT9V03X_DMA_CH          (IfxDma_ChannelId_5)

#define MT9V03X_PCLK_PIN        (ERU_CH2_REQ14_P02_1)                           // PCLK 触发信号 TIM_ETR 引脚禁止随意修改
#define MT9V03X_PCLK_TRIGGER    (EXTI_TRIGGER_FALLING)                          // TC387QP 300 MHz 继续使用基线下降沿采样

#define MT9V03X_VSYNC_PIN       (ERU_CH3_REQ6_P02_0)                            // 场中断引脚

#define MT9V03X_DATA_PIN        (P00_0)                                         // 数据引脚 这里是 只能是 GPIOx0 或者 GPIOx8 开始 连续八个引脚例如 P00_0-P00_7
#define MT9V03X_DATA_ADD        (get_port_in_addr(MT9V03X_DATA_PIN))

#define MT9V03X_INIT_TIMEOUT    (1000U)                                         // 上电重配置可触发摄像头内部重启，留出 1 s 应答窗口
#define MT9V03X_RUNTIME_TIMEOUT (30U)                                           // 运行时曝光命令不得长时间阻塞采集
//================================================定义 MT9V03X 基本配置================================================


//================================================定义 MT9V03X 参数配置================================================
#define MT9V03X_EXP_TIME_DEF    ( 48  )                                         // CPU1目标优先自动曝光的启动值
#define MT9V03X_AUTO_EXP_DEF    ( 0   )                                         // 关闭硬件AEC，曝光由CPU1按Tag ROI控制

#define MT9V03X_W               (376)                                           // 图像宽度     范围 [1-752]
#define MT9V03X_H               (240)                                           // 图像高度     范围 [1-480]

#define MT9V03X_IMAGE_SIZE      (MT9V03X_W * MT9V03X_H)                         // 90240 bytes，DMA 驱动自动拆成链表段

#define MT9V03X_FPS_DEF         ( 50  )                                         // 376x240；摄像头会按带宽限制实际最大帧率
#define MT9V03X_LR_OFFSET_DEF   ( 0   )                                         // 图像左右偏移量   正值 右偏移   负值 左偏移  列为188 376 752时无法设置偏移
                                                                                //                  摄像头收偏移数据后会自动计算最大偏移，如果超出则设置计算出来的最大偏移
#define MT9V03X_UD_OFFSET_DEF   ( 0   )                                         // 图像上下偏移量   正值 上偏移   负值 下偏移  行为120 240 480时无法设置偏移
                                                                                //                  摄像头收偏移数据后会自动计算最大偏移，如果超出则设置计算出来的最大偏移
#define MT9V03X_GAIN_DEF        ( 32  )                                         // 固定中等增益，范围 [16-64]
#define MT9V03X_PCLK_MODE_DEF   ( 0   )                                         // 像素时钟模式     范围 [0-1]    默认：0 可选参数为：[0：不输出消隐信号,1：输出消隐信号]
                                                                                //                  通常都设置为0，如果使用CH32V307的DVP接口或STM32的DCMI接口采集需要设置为1
                                                                                //                  仅总钻风 MT9V034 V1.5 以及以上版本支持该命令
//================================================定义 MT9V03X 参数配置================================================


//================================================定义 MT9V03X 参数结构体===============================================
typedef enum
{
    MT9V03X_INIT = 0,                                                           // 摄像头初始化命令
    MT9V03X_AUTO_EXP,                                                           // 自动曝光命令
    MT9V03X_EXP_TIME,                                                           // 曝光时间命令
    MT9V03X_FPS,                                                                // 摄像头帧率命令
    MT9V03X_SET_COL,                                                            // 图像列命令
    MT9V03X_SET_ROW,                                                            // 图像行命令
    MT9V03X_LR_OFFSET,                                                          // 图像左右偏移命令
    MT9V03X_UD_OFFSET,                                                          // 图像上下偏移命令
    MT9V03X_GAIN,                                                               // 图像偏移命令
    MT9V03X_PCLK_MODE,                                                          // 像素时钟模式命令(仅总钻风MT9V034 V1.5以及以上版本支持该命令)
    MT9V03X_CONFIG_FINISH,                                                      // 非命令位，主要用来占位计数

    MT9V03X_COLOR_GET_WHO_AM_I = 0xEF,
    MT9V03X_SET_EXP_TIME = 0XF0,                                                // 单独设置曝光时间命令
    MT9V03X_GET_STATUS,                                                         // 获取摄像头配置命令
    MT9V03X_GET_VERSION,                                                        // 固件版本号命令

    MT9V03X_SET_ADDR = 0XFE,                                                    // 寄存器地址命令
    MT9V03X_SET_DATA                                                            // 寄存器数据命令
}m9v03x_cmd_enum;

// 摄像头接口类型枚举
typedef enum
{
    MT9V03X_UART,                                                               // 通过串口配置参数
    MT9V03X_SCCB,                                                               // 通过SCCB配置参数
}m9v03x_type_enum;

typedef struct
{
    uint32 vsync_count;
    uint32 capture_started_count;
    uint32 capture_completed_count;
    uint32 frame_published_count;
    uint32 frame_overwritten_count;
    uint32 frame_acquired_count;
    uint32 frame_released_count;
    uint32 no_buffer_count;
    uint32 dma_request_lost_count;
    uint32 dma_reinit_count;
    uint32 state_error_count;
    uint32 latest_sequence;
}mt9v03x_capture_stats_t;
//================================================定义 MT9V03X 参数结构体===============================================


//================================================声明 MT9V03X 全局变量================================================
extern vuint8    mt9v03x_finish_flag;                                           // 一场图像采集完成标志位
extern uint8    mt9v03x_image[MT9V03X_H][MT9V03X_W];                            // 图像数据存储数组
//================================================声明 MT9V03X 全局变量================================================


//================================================声明 MT9V03X 基础函数================================================
uint16      mt9v03x_get_version         (void);                                 // 获取摄像头固件版本
uint8       mt9v03x_set_exposure_time   (uint16 light);                         // 单独设置摄像头曝光时间
uint8       mt9v03x_set_reg             (uint8 addr, uint16 data);              // 对摄像头内部寄存器进行写操作
uint8       mt9v03x_init                (void);                                 // MT9V03X 摄像头初始化
const uint8 *mt9v03x_acquire_frame      (uint32 *sequence);                    // 原子认领稳定快照，无新帧返回 NULL
void        mt9v03x_release_frame       (void);                                 // 处理完成后释放稳定快照
void        mt9v03x_get_capture_stats   (mt9v03x_capture_stats_t *stats);       // 获取采集、发布、覆盖及错误统计
//================================================声明 MT9V03X 基础函数================================================

#endif
