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

/*储存视觉发来的数据*/
static Vision_Recv_s recv_data;
/*储存发给视觉的数据*/
static Vision_Send_s send_data;
static DaemonInstance *vision_daemon_instance;
static USARTInstance *vision_usart_instance;

/*储存视觉发来的数据*/
static uint8_t *vis_recv_buff;
//该数组用于存储视觉发来的数据
static uint8_t recive_message[54];

void VisionSetAltitude(float yaw, float pitch, float roll, float pitch_down)
{
    send_data.yaw = yaw;
    send_data.pitch = pitch;
    send_data.roll = roll;
    send_data.pitch_down = pitch_down;
}
void VisionSetGimbalSpeed(float v_pitch,float v_yaw,float v_roll)
{
    send_data.pitch_vel = v_pitch;
    send_data.yaw_vel = v_yaw;
    send_data.roll_vel = v_roll;
}
void VisionSet_Speed_Colour(float speed, uint8_t colour)
{
    send_data.bullet_speed = speed;
    send_data.detect_color = colour;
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
    recv_data.appear = 0;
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
#include "crc_ref.h"
static uint8_t *vis_recv_buff;
static uint8_t send_buff[VISION_SEND_SIZE];
//存储发个视觉的原始数据
static uint8_t tmp_data[65] = {0};//59位数据，尾部两位checksum，一位帧头0xa5,一位帧头0x5a,两位数据总长度
static uint8_t check_sum = 0;//crc校验
static uint16_t rx_size; 
// 视觉回调函数
static void DecodeVision(uint16_t recv_len)
{
    // TODO: code to resolve flag_register;
    rx_size = recv_len;
    VisionRecive(vis_recv_buff);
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
        .reload_count = 50, // 10ms
    };
    vision_daemon_instance = DaemonRegister(&daemon_conf);

    return &recv_data;
}

void VisionSend()
{
    send_data.cmd_ID = 0x02;
    // 单字节字段直接赋值
    tmp_data[0]=0xa5;
    tmp_data[1]=0x5a;
    uint16_t p_length = sizeof(send_data);
    memcpy(&tmp_data[2],&p_length,2);
    tmp_data[4] = send_data.cmd_ID;
    tmp_data[61] = send_data.manual_reset_count;
    tmp_data[62] = send_data.detect_color;

    memcpy(&tmp_data[5], &send_data.time_stamp, sizeof(send_data.time_stamp));
    memcpy(&tmp_data[9], &send_data.yaw, sizeof(send_data.yaw));
    memcpy(&tmp_data[13], &send_data.pitch, sizeof(send_data.pitch));
    memcpy(&tmp_data[17], &send_data.roll, sizeof(send_data.roll));
    memcpy(&tmp_data[21], &send_data.pitch_down, sizeof(send_data.pitch_down));
    memcpy(&tmp_data[25], &send_data.ins_sum, sizeof(send_data.ins_sum));
    memcpy(&tmp_data[29], &send_data.yaw_vel, sizeof(send_data.yaw_vel));
    memcpy(&tmp_data[33], &send_data.pitch_vel, sizeof(send_data.pitch_vel));
    memcpy(&tmp_data[37], &send_data.roll_vel, sizeof(send_data.roll_vel));
    memcpy(&tmp_data[41], &send_data.v_x, sizeof(send_data.v_x));
    memcpy(&tmp_data[45], &send_data.v_y, sizeof(send_data.v_y));
    memcpy(&tmp_data[49], &send_data.v_z, sizeof(send_data.v_z));
    memcpy(&tmp_data[53], &send_data.bullet_speed, sizeof(send_data.bullet_speed));
    memcpy(&tmp_data[57], &send_data.controller_delay, sizeof(send_data.controller_delay));
    Append_CRC16_Check_Sum(tmp_data,sizeof(tmp_data));
    USBTransmit(tmp_data, sizeof(tmp_data));
}
static float vision_yaw,last_vision_yaw,Vision_TotalYaw;
static float vision_yaw_rouad;
static float data_size;
//对视觉发来的数据进行处理
void VisionRecive(uint8_t * rx_buf)
{
        /*武科的电控接收协议*/
    memcpy(recive_message,rx_buf,54);
    if(Verify_CRC16_Check_Sum(rx_buf,54))
    {
        if(rx_buf[0] == 0xA5 && rx_buf[1]== 0x5A)
        {
            // 基础字段（1字节）
            rx_packet.cmd_ID = rx_buf[4];
            rx_packet.appear = rx_buf[9];
            rx_packet.shoot_rate = rx_buf[10];
            rx_packet.detect_color = rx_buf[51];  // 确认缓冲区大小是否足够

            memcpy(&rx_packet.time_stamp, &rx_buf[5], sizeof(rx_packet.time_stamp));
            memcpy(&rx_packet.pitch, &rx_buf[11], sizeof(rx_packet.pitch));
            memcpy(&rx_packet.yaw, &rx_buf[15], sizeof(rx_packet.yaw));
            memcpy(&rx_packet.target_yaw, &rx_buf[19], sizeof(rx_packet.target_yaw));
            memcpy(&rx_packet.target_pitch, &rx_buf[23], sizeof(rx_packet.target_pitch));
            memcpy(&rx_packet.enable_yaw_diff, &rx_buf[27], sizeof(rx_packet.enable_yaw_diff));
            memcpy(&rx_packet.enable_pitch_diff, &rx_buf[31], sizeof(rx_packet.enable_pitch_diff));
            memcpy(&rx_packet.v_yaw, &rx_buf[35], sizeof(rx_packet.v_yaw));
            memcpy(&rx_packet.v_pitch, &rx_buf[39], sizeof(rx_packet.v_pitch));
            memcpy(&rx_packet.a_yaw, &rx_buf[43], sizeof(rx_packet.a_yaw));
            memcpy(&rx_packet.a_pitch, &rx_buf[47], sizeof(rx_packet.a_pitch));
            /*喂狗*/
            DaemonReload(vision_daemon_instance);

            recv_data.enable_pitch_diff = rx_packet.enable_pitch_diff;
            recv_data.enable_yaw_diff = rx_packet.enable_yaw_diff;
            recv_data.pitch = rx_packet.pitch;
            recv_data.target_pitch = rx_packet.target_pitch;
            recv_data.target_yaw = rx_packet.target_yaw;
            recv_data.v_pitch = rx_packet.v_pitch;
            recv_data.v_yaw = rx_packet.v_yaw;
            recv_data.a_yaw = rx_packet.a_yaw;
            recv_data.a_pitch = rx_packet.a_pitch;
            recv_data.yaw = rx_packet.yaw;
            recv_data.appear = rx_packet.appear;
            recv_data.shoot_rate = rx_packet.shoot_rate;
            recv_data.detect_color = rx_packet.detect_color;
        }
    }
}
#endif // VISION_USE_VCP
