#include "gd32f30x.h"
#include "I2C.h"
#include <stdio.h>
#include "Delay.h"

#define TimeOutWaiting(GetFlagFunc,errNum,flag) \
    do { \
        int32_t timeout = 0x03FF; \
        while ((GetFlagFunc)) \
        { \
            if (timeout-- <= 0) \
            { \
                ret = (errNum); \
                goto flag; \
            } \
        } \
    } while (0)


/// @brief I2C引脚配置函数
static void I2C_GPIO_Config(void)
{
    rcu_periph_clock_enable(RCU_GPIOB);

    gpio_init(GPIOB, GPIO_MODE_AF_OD, GPIO_OSPEED_50MHZ, GPIO_PIN_6); //GPIO_PIN_6
    gpio_init(GPIOB, GPIO_MODE_AF_OD, GPIO_OSPEED_50MHZ, GPIO_PIN_7); //GPIO_PIN_7
}

/// @brief I2C配置函数
void I2C_Config(void)
{
    I2C_GPIO_Config( );
    rcu_periph_clock_enable(RCU_I2C0);  //开启I2C0时钟
    rcu_periph_clock_enable(RCU_AF);    //开启AF时钟

    i2c_deinit(I2C0);
    i2c_clock_config(I2C0, 100000U, I2C_DTCY_16_9);  //设置I2C0时钟频率
    i2c_mode_addr_config(I2C0, I2C_I2CMODE_ENABLE, I2C_ADDFORMAT_7BITS, 0x0A);   //设置I2C0为I2C模式，7位地址
    i2c_enable(I2C0);   //使能I2C0
    i2c_ack_config(I2C0, I2C_ACK_ENABLE);   //使能应答
}

/// @brief I2C写数据
/// @param I2CX I2C设备
/// @param DevAddress 从机地址
/// @param data 要写入的数据
/// @param dataSize 写入的数据长度
/// @return 0:成功；其他:失败
int8_t I2C_Write(uint32_t I2CX, uint8_t DevAddress, uint8_t RegAddress, const uint8_t* data, uint8_t dataSize)
{
    int8_t ret = 0;

    /// @note 等待I2C总线空闲
    TimeOutWaiting(i2c_flag_get(I2CX, I2C_FLAG_I2CBSY), -1, end);

    /// @note 发送起始信号
    i2c_start_on_bus(I2CX);
    TimeOutWaiting(!i2c_flag_get(I2CX, I2C_FLAG_SBSEND), -2, end);

    /// @note 发送从机地址
    i2c_master_addressing(I2CX, DevAddress, I2C_TRANSMITTER);
    TimeOutWaiting(!i2c_flag_get(I2CX, I2C_FLAG_ADDSEND), -3, end);
    i2c_flag_clear(I2CX, I2C_FLAG_ADDSEND);
    TimeOutWaiting(!i2c_flag_get(I2CX, I2C_FLAG_TBE), -4, end);

    /// @note 发送寄存器地址
    i2c_data_transmit(I2CX, RegAddress);
    TimeOutWaiting(!i2c_flag_get(I2CX, I2C_FLAG_TBE), -5, end);

    /// @note 发送数据
    for(uint8_t i = 0;i < dataSize;i++)
    {
        i2c_data_transmit(I2CX, data[i]);
        TimeOutWaiting(!i2c_flag_get(I2CX, I2C_FLAG_TBE), -6, end);
    }

end:
    /// @note 发送停止信号
    i2c_stop_on_bus(I2CX);

    return ret;
}


/// @brief I2C读数据
/// @param I2CX I2C设备
/// @param DevAddress 从机地址
/// @param RegAddress 寄存器地址
/// @param data 读取的数据
/// @param dataSize 读取的数据长度
/// @return 0:成功；其他:失败
int8_t I2C_Read(uint32_t I2CX, uint8_t DevAddress, uint8_t RegAddress, uint8_t* const data, uint8_t dataSize)
{
    int8_t ret = 0;

    /******************************************************/
    /*               发送从机地址和寄存器地址               */
    /******************************************************/
    /// @note 等待I2C总线空闲
    TimeOutWaiting(i2c_flag_get(I2CX, I2C_FLAG_I2CBSY), -1, end);

    /// @note 发送起始信号
    i2c_start_on_bus(I2CX);
    TimeOutWaiting(!i2c_flag_get(I2CX, I2C_FLAG_SBSEND), -2, end);

    /// @note 发送从机地址
    i2c_master_addressing(I2CX, DevAddress, I2C_TRANSMITTER);
    TimeOutWaiting(!i2c_flag_get(I2CX, I2C_FLAG_ADDSEND), -3, end);
    i2c_flag_clear(I2CX, I2C_FLAG_ADDSEND);

    /// @note 发送寄存器地址
    i2c_data_transmit(I2CX, RegAddress);
    TimeOutWaiting(!i2c_flag_get(I2CX, I2C_FLAG_TBE), -5, end);

    /******************************************************/
    /*                发送从机地址并读取数据                */
    /******************************************************/
    /// @note 再次发送起始信号
    i2c_start_on_bus(I2CX);
    TimeOutWaiting(!i2c_flag_get(I2CX, I2C_FLAG_SBSEND), -6, end);

    /// @note 发送从机地址
    i2c_master_addressing(I2CX, DevAddress, I2C_RECEIVER);
    TimeOutWaiting(!i2c_flag_get(I2CX, I2C_FLAG_ADDSEND), -7, end);
    i2c_flag_clear(I2CX, I2C_FLAG_ADDSEND);

    /// @note 读取数据
    for(uint8_t i = 0;i < dataSize;i++)
    {
        if(i >= dataSize - 1)
        {//最后一个数据不应答
            i2c_ack_config(I2CX, I2C_ACK_DISABLE);
        }

        TimeOutWaiting(!i2c_flag_get(I2CX, I2C_FLAG_RBNE), -8, end);
        data[i] = i2c_data_receive(I2CX);
    }
end:
    /// @note 发送停止信号
    i2c_stop_on_bus(I2CX);

    i2c_ack_config(I2CX, I2C_ACK_ENABLE);   // 使能应答

    return ret;
}