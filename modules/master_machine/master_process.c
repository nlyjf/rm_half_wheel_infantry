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
#include "daemon.h"
#include "bsp_log.h"
#include "robot_def.h"
#include "bsp_dwt.h"

#ifdef VISION_USE_UART
#include "seasky_protocol.h"
#endif

/*储存视觉发来的数据*/
static Vision_Recv_s recv_data;
/*储存发给视觉的数据*/
static Vision_Send_s send_data;
static DaemonInstance *vision_daemon_instance;
static USARTInstance *vision_usart_instance;

/*储存视觉发来的数据*/
static uint8_t *vis_recv_buff;

// Vision yaw axis is opposite to the internal gimbal/world yaw axis.
#define VISION_YAW_DIR (1.0f)

static float VisionYawToInternal(float yaw)
{
    return VISION_YAW_DIR * yaw;
}

static float InternalYawToVision(float yaw)
{
    return VISION_YAW_DIR * yaw;
}

void VisionSetAltitude(float yaw, float pitch_base_relative, float roll, float pitch_down)
{
    send_data.yaw = InternalYawToVision(yaw);
    send_data.pitch_base_relative = pitch_base_relative;
    send_data.roll = roll;
    send_data.pitch_down = pitch_down;
}
void VisionSetGimbalSpeed(float v_pitch_base_relative, float v_yaw, float v_roll)
{
    send_data.pitch_base_relative_vel = v_pitch_base_relative;
    send_data.yaw_vel = InternalYawToVision(v_yaw);
    send_data.roll_vel = v_roll;
}
void VisionSet_Speed_Colour(float speed, uint8_t colour)
{
    send_data.bullet_speed = speed;
    send_data.aim_color = colour;
}

void VisionSetMode(Work_Mode_e mode)
{
    send_data.mode = (uint8_t)mode;
}

void VisionSetBodySpeed(float v_x, float v_y, float v_z)
{
    send_data.v_x = v_x;
    send_data.v_y = v_y;
    send_data.v_z = v_z;
}

void VisionSetBulletCount(uint32_t bullet_count)
{
    send_data.bullet_count = bullet_count;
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
    get_protocol_info(vision_usart_instance->recv_buff, &flag_register, (uint8_t *)&recv_data.pitch_base_relative);
    // TODO: code to resolve flag_register;
    get_recv_data(vis_recv_buff, (uint8_t *)&recv_data.pitch_base_relative);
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

static uint16_t rx_size;

// 视觉回调函数
static void DecodeVision(uint16_t recv_len)
{
    rx_size = recv_len;
    if (rx_size != VISION_RECV_SIZE)
    {
        return;
    }
    VisionRecive(vis_recv_buff);
}

static void VisionCopyFloatToBuf(uint8_t *buf, uint16_t offset, float value)
{
    memcpy(&buf[offset], &value, sizeof(value));
}

static void VisionCopyU32ToBuf(uint8_t *buf, uint16_t offset, uint32_t value)
{
    memcpy(&buf[offset], &value, sizeof(value));
}

static float VisionReadFloatFromBuf(const uint8_t *buf, uint16_t offset)
{
    float value;
    memcpy(&value, &buf[offset], sizeof(value));
    return value;
}

static uint32_t VisionReadU32FromBuf(const uint8_t *buf, uint16_t offset)
{
    uint32_t value;
    memcpy(&value, &buf[offset], sizeof(value));
    return value;
}

static void VisionLoadRecvData(const uint8_t *rx_buf)
{
    // Vision RX unit contract:
    // position fields are deg; angular velocity/acceleration fields are rad/s and rad/s^2.
    recv_data.cmd_ID = rx_buf[0];
    recv_data.time_stamp = VisionReadU32FromBuf(rx_buf, 1);
    recv_data.appear = rx_buf[5];
    recv_data.shoot_rate = rx_buf[6];
    recv_data.yaw = VisionYawToInternal(VisionReadFloatFromBuf(rx_buf, 7));
    recv_data.pitch_base_relative = VisionReadFloatFromBuf(rx_buf, 11);
    recv_data.target_yaw = VisionYawToInternal(VisionReadFloatFromBuf(rx_buf, 15));
    recv_data.target_pitch_base_relative = VisionReadFloatFromBuf(rx_buf, 19);
    recv_data.enable_yaw_diff = VisionReadFloatFromBuf(rx_buf, 23);
    recv_data.enable_pitch_diff = VisionReadFloatFromBuf(rx_buf, 27);
    recv_data.v_yaw = VisionYawToInternal(VisionReadFloatFromBuf(rx_buf, 31));
    recv_data.v_pitch_base_relative = VisionReadFloatFromBuf(rx_buf, 35);
    recv_data.a_yaw = VisionYawToInternal(VisionReadFloatFromBuf(rx_buf, 39));
    recv_data.a_pitch_base_relative = VisionReadFloatFromBuf(rx_buf, 43);
    recv_data.detect_color = rx_buf[47];
}

/*
 * VCP 固定长度协议的线序保持不变：
 * - 字节 11-14 仍承载视觉发来的“总体 pitch”
 * - 字节 19-22 / 35-38 / 43-46 仍分别承载目标 pitch、速度前馈、加速度前馈
 * 但这些量的语义统一为“上 pitch 相对云台基座”。
 */

static void VisionPackSendData(uint8_t *tx_buf)
{
    memset(tx_buf, 0, VISION_SEND_SIZE);
    send_data.cmd_ID = VISION_SEND_CMD_ID;
    send_data.time_stamp = (uint32_t)DWT_GetTimeline_ms();

    tx_buf[0] = send_data.cmd_ID;
    VisionCopyU32ToBuf(tx_buf, 1, send_data.time_stamp);
    tx_buf[5] = send_data.mode;
    VisionCopyFloatToBuf(tx_buf, 6, send_data.yaw);
    VisionCopyFloatToBuf(tx_buf, 10, send_data.pitch_base_relative);
    VisionCopyFloatToBuf(tx_buf, 14, send_data.pitch_down);
    VisionCopyFloatToBuf(tx_buf, 18, send_data.roll);
    VisionCopyFloatToBuf(tx_buf, 22, send_data.yaw_vel);
    VisionCopyFloatToBuf(tx_buf, 26, send_data.pitch_base_relative_vel);
    VisionCopyFloatToBuf(tx_buf, 30, send_data.roll_vel);
    VisionCopyFloatToBuf(tx_buf, 34, send_data.v_x);
    VisionCopyFloatToBuf(tx_buf, 38, send_data.v_y);
    VisionCopyFloatToBuf(tx_buf, 42, send_data.v_z);
    VisionCopyFloatToBuf(tx_buf, 46, send_data.bullet_speed);
    VisionCopyU32ToBuf(tx_buf, 50, send_data.bullet_count);
    tx_buf[54] = send_data.aim_color;
    Append_CRC16_Check_Sum(tx_buf, VISION_SEND_SIZE);
}

/*
 * 发给视觉的固定长度 VCP 包也保持原字节布局：
 * - 字节 10-13 的裸 pitch 现在明确表示“上 pitch 相对云台基座”
 * - 字节 26-29 的裸 pitch_vel 明确表示同一语义下的角速度
 * - pitch_down 继续单独表示下关节机构位姿角
 */

/*
 * 注意：这里的注释保留了线协议中的裸字段名，用来说明视觉端字节位定义；
 * 机器人内部结构体/变量命名已经全部收敛到 pitch_base_relative*。
 */

static uint8_t VisionRecvPacketValid(const uint8_t *rx_buf)
{
    if (rx_size != VISION_RECV_SIZE)
    {
        return 0;
    }
    if (rx_buf[0] != VISION_RECV_CMD_ID)
    {
        return 0;
    }
    if (!Verify_CRC16_Check_Sum((uint8_t *)rx_buf, VISION_RECV_SIZE))
    {
        return 0;
    }
    return 1;
}

static uint8_t send_buff[VISION_SEND_SIZE];

/* 视觉通信初始化 */
Vision_Recv_s *VisionInit(UART_HandleTypeDef *_handle)
{
    UNUSED(_handle); // 仅为了消除警告
    USB_Init_Config_s conf = {.rx_cbk = DecodeVision};
    vis_recv_buff = USBInit(conf);
    send_data.mode = VISION_MODE_IDLE;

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
    VisionPackSendData(send_buff);
    USBTransmit(send_buff, VISION_SEND_SIZE);
}

//对视觉发来的数据进行处理
void VisionRecive(uint8_t * rx_buf)
{
    if (!VisionRecvPacketValid(rx_buf))
    {
        return;
    }

    VisionLoadRecvData(rx_buf);
    DaemonReload(vision_daemon_instance);
}
#endif // VISION_USE_VCP
