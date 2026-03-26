/**
 * @file master_process.c
 * @author neozng
 * @brief  module for recv&send vision data
 * @version beta
 * @date 2022-11-03
 * @todo 增加对串口调试助手协议的支持,包括vofa和serial debug
 * @copyright Copyright (c) 2022
 *
 */
#include "master_process.h"
#include "seasky_protocol.h"
#include "daemon.h"
#include "bsp_log.h"
#include "robot_def.h"
#include "crc_ref.h"

static Vision_Recv_s recv_data;
static Vision_Send_s send_data;
static DaemonInstance *vision_daemon_instance;
static USARTInstance *vision_usart_instance;
static uint8_t *vis_recv_buff;

void VisionSetFlag(bool enemy_color,uint8_t bullet_speed,int8_t vx,int8_t vy)
{
    send_data.detect_color = enemy_color;
    send_data.bullet_speed = bullet_speed;
    send_data.aim_x = vx;
    send_data.aim_y = vy;
}



void VisionSetAltitude(float yaw, float pitch, float roll, float pitch_down)
{
    send_data.yaw = yaw;
    send_data.pitch = pitch;
    send_data.roll = roll;
    send_data.pitch_down = pitch_down;
}


/**
 * @brief 离线回调函数,将在daemon.c中被daemon task调用
 * @attention 由于HAL库的设计问题,串口开启DMA接收之后同时发送有概率出现__HAL_LOCK()导致的死锁,使得无法
 *            进入接收中断.通过daemon判断数据更新,重新调用服务启动函数以解决此问题.
 *
 * @param id vision_usart_instance的地址,此处没用.
 */
static void VisionOfflineCallback(void *id)
{
#ifdef VISION_USE_UART
    USARTServiceInit(vision_usart_instance);
#endif // !VISION_USE_UART
    LOGWARNING("[vision] vision offline, restart communication.");
}

#ifdef VISION_USE_UART

#include "bsp_usart.h"


/**
 * @brief 接收解包回调函数,将在bsp_usart.c中被usart rx callback调用
 * @todo  1.提高可读性,将get_protocol_info的第四个参数增加一个float类型buffer
 *        2.添加标志位解码
 */
static void DecodeVision()
{
    uint16_t flag_register;
    DaemonReload(vision_daemon_instance); // 喂狗
    get_protocol_info(vision_usart_instance->recv_buff, &flag_register, (uint8_t *)&recv_data.pitch);
    // TODO: code to resolve flag_register;
    get_recv_data(vis_recv_buff,(uint8_t *)&recv_data.pitch);
}

Vision_Recv_s *VisionInit(UART_HandleTypeDef *_handle)
{
    USART_Init_Config_s conf;
    conf.module_callback = DecodeVision;
    conf.recv_buff_size = sizeof(RX_PACKET); //VISION_RECV_SIZE
    conf.usart_handle = _handle;
    vision_usart_instance = USARTRegister(&conf);

    // 为master process注册daemon,用于判断视觉通信是否离线
    Daemon_Init_Config_s daemon_conf = {
        .callback = VisionOfflineCallback, // 离线时调用的回调函数,会重启串口接收
        .owner_id = vision_usart_instance,
        .reload_count = 10,
    };
    vision_daemon_instance = DaemonRegister(&daemon_conf);

    return &recv_data;
}

/**
 * @brief 发送函数
 *
 * @param send 待发送数据
 *
 */
void VisionSend()
{
    // buff和txlen必须为static,才能保证在函数退出后不被释放,使得DMA正确完成发送
    // 析构后的陷阱需要特别注意!
    static uint16_t flag_register;
    static uint8_t send_buff[VISION_SEND_SIZE];
    static uint16_t tx_len;
    VisionSetAim();
    VisionSet_Speed_Colour(15, 0);
    // TODO: code to set flag_register
    flag_register = 30 << 8 | 0b00000001;
    // 将数据转化为seasky协议的数据包
    get_protocol_send_data(0x02, flag_register, &send_data.roll, 4, send_buff, &tx_len);
    USARTSend(vision_usart_instance, send_buff, tx_len, USART_TRANSFER_DMA); // 和视觉通信使用IT,防止和接收使用的DMA冲突
    // 此处为HAL设计的缺陷,DMASTOP会停止发送和接收,导致再也无法进入接收中断.
    // 也可在发送完成中断中重新启动DMA接收,但较为复杂.因此,此处使用IT发送.
    // 若使用了daemon,则也可以使用DMA发送.
}

#endif // VISION_USE_UART

#ifdef VISION_USE_VCP

#include "bsp_usb.h"
static uint8_t *vis_recv_buff;


static void DecodeVision(uint16_t recv_len)
{
    uint16_t flag_register;
    // TODO: code to resolve flag_register;
    get_yaw_rawdata(vis_recv_buff);
}

/* 视觉通信初始化 */
Vision_Recv_s *VisionInit(UART_HandleTypeDef *_handle)
{
    UNUSED(_handle); // 仅为了消除警告
    USB_Init_Config_s conf = {.rx_cbk = DecodeVision};
    vis_recv_buff = USBInit(conf);

    // 为master process注册daemon,用于判断视觉通信是否离线
    Daemon_Init_Config_s daemon_conf = {
        .callback = VisionOfflineCallback, // 离线时调用的回调函数,会重启串口接收
        .owner_id = NULL,
        .reload_count = 5, // 50ms
    };
    vision_daemon_instance = DaemonRegister(&daemon_conf);

    return &recv_data;
}
static uint8_t send_buff[VISION_SEND_SIZE];
//存储视觉发来的原始数据
static uint8_t tmp_data[VISION_BUFFER_SIZE] = {0};//定义为局部变量串口数据接收有误
void VisionSend()
{
    /* 帧头 */
    tmp_data[0] = 0xFF;

    //视觉瞄准模式，和视觉协调
    // tmp_data[1] = 0x01; 
    //roll,pitch,yaw，接收到的是绝对角度，不是偏差值
    tmp_data[1] = send_data.detect_color;  //位域不能取地址，直接赋值
    memcpy(&tmp_data[2], &send_data.roll, sizeof(send_data.roll));
    memcpy(&tmp_data[6], &send_data.pitch, sizeof(send_data.pitch));
    memcpy(&tmp_data[10], &send_data.yaw, sizeof(send_data.yaw));
    memcpy(&tmp_data[14], &send_data.pitch_down, sizeof(send_data.pitch_down));
    memcpy(&tmp_data[18], &send_data.bullet_speed, sizeof(send_data.bullet_speed));
    // tmp_data[19] = send_data.detect_color;  //位域不能取地址，直接赋值
    // memcpy(&tmp_data[20], &send_data.aim_x, sizeof(send_data.aim_x));
    // memcpy(&tmp_data[21], &send_data.aim_y, sizeof(send_data.aim_y));
    /* crc8 校验*/
    Append_CRC8_Check_Sum(tmp_data, VISION_BUFFER_SIZE);
    
    USBTransmit(tmp_data, sizeof(tmp_data));
}

#endif // VISION_USE_VCP
