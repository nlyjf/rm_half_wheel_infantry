/*
 * @Descripttion:
 * @version:
 * @Author: Doubing Lv
 * @Date: 2025-10-27 21:32:47
 * @LastEditTime: 2022-12-05 15:29:49
 */
#include "super_cap.h"
#include "memory.h"
#include "stdlib.h"

static SuperCapInstance *super_cap_instance = NULL; // 可以由app保存此指针

static void SuperCapRxCallback(CANInstance *_instance)
{
    uint8_t *rxbuff;
    RxData *Msg;
    rxbuff = _instance->rx_buff;
    
    Msg = &super_cap_instance->cap_msg_rx;
    memcpy(Msg, rxbuff, sizeof(RxData));
    super_cap_instance->measure.refereePower = (float)(Msg->refereePower-16384)/64;
    super_cap_instance->measure.chassisPower = (float)(Msg->chassisPower-16384)/64;
    super_cap_instance->measure.capEnergy = (float)Msg->capEnergy/2.55;
}

SuperCapInstance *SuperCapInit(SuperCap_Init_Config_s *supercap_config)
{
    super_cap_instance = (SuperCapInstance *)malloc(sizeof(SuperCapInstance));
    memset(super_cap_instance, 0, sizeof(SuperCapInstance));
    supercap_config->can_config.can_module_callback = SuperCapRxCallback;
    super_cap_instance->can_ins = CANRegister(&supercap_config->can_config);
    return super_cap_instance;
}

void SuperCapSend(SuperCapInstance *instance)
{
    SuperCapInstance *cap=(SuperCapInstance *)instance;
    memcpy(cap->can_ins->tx_buff, &cap->cap_msg_tx, sizeof(TxData));
    CANTransmit(instance->can_ins,4);
}

RxData SuperCapGet(SuperCapInstance *instance)
{
    return instance->cap_msg_rx;
}