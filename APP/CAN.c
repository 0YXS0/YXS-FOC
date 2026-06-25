#include "CAN.h"
#include "CANProtocol.h"
#include "lwrb/lwrb.h"
#include "Motor.h"

/*------------------CAN RX环形缓冲区------------------*/
#define CAN_RX_BUF_SIZE  (12 * sizeof(can_receive_message_struct))
static uint8_t can_rx_buf[CAN_RX_BUF_SIZE] __attribute__((aligned(4)));
lwrb_t CANRxRingBuffer;

/*------------------CAN初始化------------------*/

void CanConfig(void)
{
    rcu_periph_clock_enable(RCU_CAN0);
    rcu_periph_clock_enable(RCU_GPIOA);

    gpio_init(GPIOA, GPIO_MODE_IPU, GPIO_OSPEED_50MHZ, GPIO_PIN_11);   // CAN_RX
    gpio_init(GPIOA, GPIO_MODE_AF_PP, GPIO_OSPEED_50MHZ, GPIO_PIN_12); // CAN_TX

    can_deinit(CAN0);
    can_parameter_struct can_parameter;
    can_struct_para_init(CAN_INIT_STRUCT, &can_parameter);
    can_parameter.working_mode = CAN_NORMAL_MODE;
    can_parameter.auto_retrans = DISABLE;
    can_parameter.auto_bus_off_recovery = ENABLE;
    can_parameter.auto_wake_up = ENABLE;
    can_parameter.rec_fifo_overwrite = DISABLE;
    can_parameter.trans_fifo_order = ENABLE;
    can_parameter.time_triggered = DISABLE;
    can_parameter.prescaler = 3U;
    can_parameter.resync_jump_width = CAN_BT_SJW_1TQ;
    can_parameter.time_segment_1 = CAN_BT_BS1_14TQ;
    can_parameter.time_segment_2 = CAN_BT_BS2_5TQ;
    can_init(CAN0, &can_parameter);

    can_interrupt_enable(CAN0, CAN_INT_RFNE0);
    nvic_irq_enable(USBD_LP_CAN0_RX0_IRQn, 1, 1);

    lwrb_init(&CANRxRingBuffer, can_rx_buf, CAN_RX_BUF_SIZE);
}

/*------------------CAN发送------------------*/

int8_t CanSend(uint32_t can_periph, can_trasnmit_message_struct* m)
{
    static uint8_t mailbox_number = CAN_MAILBOX0;
    if(can_transmit_states(can_periph, mailbox_number) != CAN_TRANSMIT_PENDING)
    {
        mailbox_number = can_message_transmit(can_periph, m);
        return 0;
    }
    return -1;
}

/*------------------CAN0中断服务函数------------------*/

void USBD_LP_CAN0_RX0_IRQHandler(void)
{
    can_receive_message_struct msg;
    while(can_interrupt_flag_get(CAN0, CAN_INT_FLAG_RFL0) == SET)
    {
        can_message_receive(CAN0, CAN_FIFO0, &msg);
        if(lwrb_get_free(&CANRxRingBuffer) < sizeof(msg))
            break;
        lwrb_write(&CANRxRingBuffer, &msg, sizeof(msg));
    }
}
