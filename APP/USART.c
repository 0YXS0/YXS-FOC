#include "USART.h"
#include "stdarg.h"
#include "lwrb/lwrb.h"
#include "gd32f30x.h"

#define USART1_RX_SIZE 1024
#define USART1_TX_SIZE 1024
static char USART1RX_Buffer[USART1_RX_SIZE] __attribute__((aligned(4))) = { 0 };   //串口1接收缓存
static char USART1TX_Buffer[USART1_TX_SIZE] __attribute__((aligned(4))) = { 0 };   //串口1发送缓存
lwrb_t Usart1RxRingBuffer; //串口1接收环形缓冲区
lwrb_t Usart1TxRingBuffer; //串口1发送环形缓冲区
static volatile uint32_t CurUsart1TxDataSize = 0;   //当前串口1正在发送的数据大小
static volatile uint32_t rx_last_offset = 0;  // RX DMA 上次处理偏移 (IDLE/半满/全满共用)

/// @brief 尝试从环形缓冲启动一次 TX DMA (DMA空闲且环中有数据时)
static void tx_dma_try_start(struct lwrb* buff)
{
    if(dma_transfer_number_get(DMA0, DMA_CH6) != 0) return;
    uint32_t sz = lwrb_get_linear_block_read_length(buff);
    if(sz == 0) return;
    uint8_t* addr = (uint8_t*)lwrb_get_linear_block_read_address(buff);
    dma_channel_disable(DMA0, DMA_CH6);
    dma_memory_address_config(DMA0, DMA_CH6, (uint32_t)addr);
    dma_transfer_number_config(DMA0, DMA_CH6, sz);
    CurUsart1TxDataSize = sz;
    dma_channel_enable(DMA0, DMA_CH6);
}

/// @brief TX 环形缓冲写事件回调: 数据到达即时启动 DMA
void Usart1TxRbEvtHandle(struct lwrb* buff, lwrb_evt_type_t evt, lwrb_sz_t bp)
{
    (void)bp;
    if(evt == LWRB_EVT_WRITE) tx_dma_try_start(buff);
}

/// @brief 串口DMA配置
static void UsartDmaConfig(void)
{
    dma_parameter_struct dma_init_Usart1_TX;
    dma_parameter_struct dma_init_Usart1_RX;

    /* enable DMA0 clock */
    rcu_periph_clock_enable(RCU_DMA0);      //使能DMA0时钟

    dma_deinit(DMA0, DMA_CH5);  //复位DMA0通道5
    dma_deinit(DMA0, DMA_CH6);  //复位DMA0通道6

    //配置DMA0通道5(Usart1_RX)
    dma_init_Usart1_RX.direction = DMA_PERIPHERAL_TO_MEMORY;    //方向:外设到内存
    dma_init_Usart1_RX.memory_addr = (uint32_t)USART1RX_Buffer; //内存地址
    dma_init_Usart1_RX.memory_inc = DMA_MEMORY_INCREASE_ENABLE; //内存地址自增
    dma_init_Usart1_RX.memory_width = DMA_MEMORY_WIDTH_8BIT;    //内存数据宽度
    dma_init_Usart1_RX.number = (uint32_t)USART1_RX_SIZE;       //数据传输量
    dma_init_Usart1_RX.periph_addr = (uint32_t)(&USART_DATA(USART1));   //外设地址
    dma_init_Usart1_RX.periph_inc = DMA_PERIPH_INCREASE_DISABLE;    //外设地址不自增
    dma_init_Usart1_RX.periph_width = DMA_PERIPHERAL_WIDTH_8BIT;    //外设数据宽度
    dma_init_Usart1_RX.priority = DMA_PRIORITY_LOW; //优先级为低
    dma_init(DMA0, DMA_CH5, &dma_init_Usart1_RX);
    dma_circulation_enable(DMA0, DMA_CH5); //允许循环传输

    //配置DMA0通道6(Usart1_TX)
    dma_init_Usart1_TX.direction = DMA_MEMORY_TO_PERIPHERAL;    //方向:内存到外设
    dma_init_Usart1_TX.memory_addr = (uint32_t)NULL;    //内存地址
    dma_init_Usart1_TX.memory_inc = DMA_MEMORY_INCREASE_ENABLE; //内存地址自增
    dma_init_Usart1_TX.memory_width = DMA_MEMORY_WIDTH_8BIT;    //内存数据宽度
    dma_init_Usart1_TX.number = (uint32_t)0;    //数据传输量
    dma_init_Usart1_TX.periph_addr = (uint32_t)(&USART_DATA(USART1));   //外设地址
    dma_init_Usart1_TX.periph_inc = DMA_PERIPH_INCREASE_DISABLE;    //外设地址不自增
    dma_init_Usart1_TX.periph_width = DMA_PERIPHERAL_WIDTH_8BIT;    //外设数据宽度
    dma_init_Usart1_TX.priority = DMA_PRIORITY_LOW; //优先级为低
    dma_init(DMA0, DMA_CH6, &dma_init_Usart1_TX);
    dma_circulation_disable(DMA0, DMA_CH6); //不允许循环传输
    dma_memory_to_memory_disable(DMA0, DMA_CH5);    //禁止内存到内存传输
    dma_memory_to_memory_disable(DMA0, DMA_CH6);    //禁止内存到内存传输

    dma_interrupt_enable(DMA0, DMA_CH5, DMA_INT_HTF | DMA_INT_FTF); // RX 半满/全满中断
    nvic_irq_enable(DMA0_Channel5_IRQn, 1, 1);
    dma_interrupt_enable(DMA0, DMA_CH6, DMA_INT_HTF | DMA_INT_FTF);
    nvic_irq_enable(DMA0_Channel6_IRQn, 1, 1);

    dma_channel_disable(DMA0, DMA_CH6);
}

/// @brief 串口1配置
void UsartConfig(void)
{
    // GPIO时钟使能
    rcu_periph_clock_enable(RCU_GPIOA);
    // USART时钟使能
    rcu_periph_clock_enable(RCU_USART1);

    // 配置TX为推挽复用模式
    gpio_init(GPIOA, GPIO_MODE_AF_PP, GPIO_OSPEED_50MHZ, GPIO_PIN_2);
    // 配置RX为浮空输入模式
    gpio_init(GPIOA, GPIO_MODE_IN_FLOATING, GPIO_OSPEED_50MHZ, GPIO_PIN_3);

    // 配置串口的工作参数
    usart_deinit(USART1);
    usart_baudrate_set(USART1, 1152000U);    // 波特率
    usart_word_length_set(USART1, USART_WL_8BIT);   // 帧数据字长
    usart_stop_bit_set(USART1, USART_STB_1BIT); // 停止位
    usart_parity_config(USART1, USART_PM_NONE); // 奇偶校验位
    usart_hardware_flow_rts_config(USART1, USART_RTS_DISABLE);  // 硬件流控制RTS
    usart_hardware_flow_cts_config(USART1, USART_CTS_DISABLE);  // 硬件流控制CTS
    usart_receive_config(USART1, USART_RECEIVE_ENABLE); // 使能接收
    usart_transmit_config(USART1, USART_TRANSMIT_ENABLE);   // 使能发送  

    usart_dma_transmit_config(USART1, USART_TRANSMIT_DMA_ENABLE);    // 使能USART1的DMA接收
    usart_dma_receive_config(USART1, USART_RECEIVE_DMA_ENABLE);    // 使能USART1的DMA发送

    nvic_irq_enable(USART1_IRQn, 1, 1); // 使能USART1中断
    usart_interrupt_enable(USART1, USART_INT_IDLE);    // 使能USART1空闲中断

    UsartDmaConfig( ); // 配置串口1 DMA

    usart_enable(USART1);   // 使能串口

    lwrb_init(&Usart1RxRingBuffer, USART1RX_Buffer, USART1_RX_SIZE);
    lwrb_init(&Usart1TxRingBuffer, USART1TX_Buffer, USART1_TX_SIZE);

    // TX环形缓冲写事件回调函数
    lwrb_set_evt_fn(&Usart1TxRingBuffer, Usart1TxRbEvtHandle);

    dma_channel_enable(DMA0, DMA_CH5);  // usart 已使能，RX DMA 此时启动
}

/// @brief 串口1 IDLE中断: 帧间空闲时推进 lwrb
void USART1_IRQHandler(void)
{
    if(usart_interrupt_flag_get(USART1, USART_INT_FLAG_IDLE) == SET)
    {
        usart_data_receive(USART1);
        uint32_t offset = USART1_RX_SIZE - dma_transfer_number_get(DMA0, DMA_CH5);
        uint32_t sz = offset >= rx_last_offset
            ? (offset - rx_last_offset)
            : (USART1_RX_SIZE - rx_last_offset + offset);
        if(sz > 0) lwrb_advance(&Usart1RxRingBuffer, sz);
        rx_last_offset = offset;
    }
}

/// @brief DMA0通道5中断: RX半满/全满时推进 lwrb (高速连续数据不丢帧)
void DMA0_Channel5_IRQHandler(void)
{
    if(dma_interrupt_flag_get(DMA0, DMA_CH5, DMA_INT_FLAG_HTF)
        || dma_interrupt_flag_get(DMA0, DMA_CH5, DMA_INT_FLAG_FTF))
    {
        dma_interrupt_flag_clear(DMA0, DMA_CH5, DMA_INT_FLAG_HTF);
        dma_interrupt_flag_clear(DMA0, DMA_CH5, DMA_INT_FLAG_FTF);
        uint32_t offset = USART1_RX_SIZE - dma_transfer_number_get(DMA0, DMA_CH5);
        uint32_t sz = offset >= rx_last_offset
            ? (offset - rx_last_offset)
            : (USART1_RX_SIZE - rx_last_offset + offset);
        if(sz > 0) lwrb_advance(&Usart1RxRingBuffer, sz);
        rx_last_offset = offset;
    }
}

/// @brief DMA0通道6中断: TX完成时释放读指针并链式启动下一段
void DMA0_Channel6_IRQHandler(void)
{
    if(dma_interrupt_flag_get(DMA0, DMA_CH6, DMA_INT_FLAG_HTF)
        || dma_interrupt_flag_get(DMA0, DMA_CH6, DMA_INT_FLAG_FTF))
    {
        dma_interrupt_flag_clear(DMA0, DMA_CH6, DMA_INT_FLAG_HTF);
        dma_interrupt_flag_clear(DMA0, DMA_CH6, DMA_INT_FLAG_FTF);
        lwrb_skip(&Usart1TxRingBuffer, CurUsart1TxDataSize);
        CurUsart1TxDataSize = 0;
        tx_dma_try_start(&Usart1TxRingBuffer);  // 链式发送环中剩余数据
    }
}

/// @brief 串口发送环形缓冲区数据 (主循环兜底)
void UsartFlushBuffer(void)
{
    tx_dma_try_start(&Usart1TxRingBuffer);
}

typedef union __FloatLongType
{
    float fdata;
    uint8_t data[4];
}FloatLongType;

/// @brief 打印调试信息函数(配合VOFA+使用)
/// @param Num 可变参数个数
/// @param ... 可变参数(float类型)
void JustFloatShow(int Num, ...)
{
    if(lwrb_get_free(&Usart1TxRingBuffer) < (uint32_t)Num * 4 + 4) return;
    va_list args;
    FloatLongType fl;
    va_start(args, Num);
    for(uint8_t i = 0; i < Num; i++)
    {
        fl.fdata = va_arg(args, double);
        lwrb_write(&Usart1TxRingBuffer, &fl.data, sizeof(fl.data));
    }
    va_end(args);
    fl.data[0] = 0x00; fl.data[1] = 0x00;
    fl.data[2] = 0x80; fl.data[3] = 0x7f;
    lwrb_write(&Usart1TxRingBuffer, &fl.data, sizeof(fl.data));
}
