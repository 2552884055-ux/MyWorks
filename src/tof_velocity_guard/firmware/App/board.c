#include "board.h"
#include "stm32f10x.h"

#define I2C_SPEED_HZ 400000u
#define I2C_TIMEOUT_MS 3u
#define UART_BAUD 115200u
#define UART_QUEUE_SIZE 256u
#define UART_QUEUE_MASK (UART_QUEUE_SIZE - 1u)
#define I2C_SCL GPIO_Pin_6
#define I2C_SDA GPIO_Pin_7
#define SENSOR_EXTI_LINES (EXTI_Line0 | EXTI_Line1 | EXTI_Line2 | EXTI_Line3)
#define I2C_ERROR_FLAGS (I2C_SR1_BERR | I2C_SR1_ARLO | I2C_SR1_AF | \
                         I2C_SR1_OVR | I2C_SR1_TIMEOUT)

static const uint16_t shutdown_pins[CHANNEL_COUNT] = {
    GPIO_Pin_12, GPIO_Pin_13, GPIO_Pin_14, GPIO_Pin_15
};
static volatile uint32_t milliseconds;
static volatile uint8_t sensor_interrupts;
static uint8_t uart_queue[UART_QUEUE_SIZE];
static volatile uint16_t uart_head;
static volatile uint16_t uart_tail;

static void ConfigurePins(GPIO_TypeDef *port, uint16_t pins,
                          GPIOMode_TypeDef mode)
{
    GPIO_InitTypeDef config;
    config.GPIO_Pin = pins;
    config.GPIO_Speed = GPIO_Speed_10MHz;
    config.GPIO_Mode = mode;
    GPIO_Init(port, &config);
}

static void EnableIrq(uint8_t irq, uint8_t priority)
{
    NVIC_InitTypeDef config;
    config.NVIC_IRQChannel = irq;
    config.NVIC_IRQChannelPreemptionPriority = priority;
    config.NVIC_IRQChannelSubPriority = 0u;
    config.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&config);
}

static void I2cLineDelay(void)
{
    uint32_t start = SysTick->VAL;
    uint32_t period = SysTick->LOAD + 1u;
    uint32_t ticks = (SystemCoreClock / 1000000u) * 5u;
    uint32_t elapsed;
    do {
        uint32_t current = SysTick->VAL;
        elapsed = start >= current ? start - current : start + period - current;
    } while (elapsed < ticks);
}

static void I2cRecover(void)
{
    I2C_InitTypeDef config;
    uint8_t pulses;

    I2C_Cmd(I2C1, DISABLE);
    GPIO_SetBits(GPIOB, I2C_SCL | I2C_SDA);
    ConfigurePins(GPIOB, I2C_SCL | I2C_SDA, GPIO_Mode_Out_OD);
    I2cLineDelay();

    /* Release a target stuck mid-byte, then generate a STOP. The GPIO
       transitions also clear the F103 analog filter lock (ES096 2.8.7). */
    for (pulses = 0u; pulses < 9u &&
         GPIO_ReadInputDataBit(GPIOB, I2C_SDA) == Bit_RESET; ++pulses) {
        GPIO_ResetBits(GPIOB, I2C_SCL);
        I2cLineDelay();
        GPIO_SetBits(GPIOB, I2C_SCL);
        I2cLineDelay();
    }
    GPIO_ResetBits(GPIOB, I2C_SDA);
    I2cLineDelay();
    GPIO_ResetBits(GPIOB, I2C_SCL);
    I2cLineDelay();
    GPIO_SetBits(GPIOB, I2C_SCL);
    I2cLineDelay();
    GPIO_SetBits(GPIOB, I2C_SDA);
    I2cLineDelay();

    ConfigurePins(GPIOB, I2C_SCL | I2C_SDA, GPIO_Mode_AF_OD);
    I2C_SoftwareResetCmd(I2C1, ENABLE);
    I2C_SoftwareResetCmd(I2C1, DISABLE);
    I2C_StructInit(&config);
    config.I2C_ClockSpeed = I2C_SPEED_HZ;
    config.I2C_Ack = I2C_Ack_Enable;
    I2C_Init(I2C1, &config);
    I2C_Cmd(I2C1, ENABLE);
}

static bool I2cBusIdle(void)
{
    uint32_t start = Board_Millis();
    while ((I2C1->CR1 & I2C_CR1_STOP) != 0u ||
           (I2C1->SR2 & I2C_SR2_BUSY) != 0u) {
        if ((uint32_t)(Board_Millis() - start) >= I2C_TIMEOUT_MS) {
            return false;
        }
    }
    return true;
}

static bool I2cWait(uint16_t flags)
{
    uint32_t start = Board_Millis();
    uint16_t sr1;
    do {
        sr1 = I2C1->SR1;
        if ((sr1 & I2C_ERROR_FLAGS) != 0u) {
            return false;
        }
        if ((sr1 & flags) == flags) {
            return true;
        }
    } while ((uint32_t)(Board_Millis() - start) < I2C_TIMEOUT_MS);
    return false;
}

static bool I2cAbort(void)
{
    uint16_t errors = I2C1->SR1 & I2C_ERROR_FLAGS;
    bool was_master = (I2C1->SR2 & I2C_SR2_MSL) != 0u;

    if (was_master) {
        I2C_GenerateSTOP(I2C1, ENABLE);
    }
    I2C1->SR1 &= (uint16_t)~I2C_ERROR_FLAGS;
    /* A clean NACK is expected when a module is absent. */
    if (errors != I2C_SR1_AF || !I2cBusIdle()) {
        I2cRecover();
    } else {
        I2C_NACKPositionConfig(I2C1, I2C_NACKPosition_Current);
        I2C_AcknowledgeConfig(I2C1, ENABLE);
    }
    return false;
}

static bool I2cAddress(uint8_t address7, uint8_t direction)
{
    I2C_GenerateSTART(I2C1, ENABLE);
    if (!I2cWait(I2C_SR1_SB)) {
        return false;
    }
    I2C_Send7bitAddress(I2C1, (uint8_t)(address7 << 1), direction);
    return I2cWait(I2C_SR1_ADDR);
}

static void I2cClearAddress(void)
{
    (void)I2C1->SR1;
    (void)I2C1->SR2;
}

static bool I2cSelectRegister(uint8_t address7, uint8_t reg)
{
    if (!I2cBusIdle() || !I2cAddress(address7, I2C_Direction_Transmitter)) {
        return false;
    }
    I2cClearAddress();
    if (!I2cWait(I2C_SR1_TXE)) {
        return false;
    }
    I2C_SendData(I2C1, reg);
    return true;
}

bool Board_I2cWrite(uint8_t address7, uint8_t reg, const uint8_t *data,
                    uint16_t count)
{
    if (!I2cSelectRegister(address7, reg)) {
        return I2cAbort();
    }
    while (count-- != 0u) {
        if (!I2cWait(I2C_SR1_TXE)) {
            return I2cAbort();
        }
        I2C_SendData(I2C1, *data++);
    }
    if (!I2cWait(I2C_SR1_BTF)) {
        return I2cAbort();
    }
    I2C_GenerateSTOP(I2C1, ENABLE);
    return I2cBusIdle() ? true : I2cAbort();
}

/* STM32F1 has different ACK/STOP sequences for 1, 2 and >=3 bytes.
   IRQs are masked only across the timing-critical register accesses. */
bool Board_I2cRead(uint8_t address7, uint8_t reg, uint8_t *data, uint16_t count)
{
    uint32_t primask;

    if (count == 0u || !I2cSelectRegister(address7, reg) ||
        !I2cWait(I2C_SR1_BTF)) {
        return I2cAbort();
    }
    if (count == 2u) {
        I2C_NACKPositionConfig(I2C1, I2C_NACKPosition_Next);
    }
    if (!I2cAddress(address7, I2C_Direction_Receiver)) {
        return I2cAbort();
    }

    if (count == 1u) {
        I2C_AcknowledgeConfig(I2C1, DISABLE);
        primask = __get_PRIMASK();
        __disable_irq();
        I2cClearAddress();
        I2C_GenerateSTOP(I2C1, ENABLE);
        __set_PRIMASK(primask);
        if (!I2cWait(I2C_SR1_RXNE)) {
            return I2cAbort();
        }
        data[0] = I2C_ReceiveData(I2C1);
    } else if (count == 2u) {
        primask = __get_PRIMASK();
        __disable_irq();
        I2cClearAddress();
        I2C_AcknowledgeConfig(I2C1, DISABLE);
        __set_PRIMASK(primask);
        if (!I2cWait(I2C_SR1_BTF)) {
            return I2cAbort();
        }
        primask = __get_PRIMASK();
        __disable_irq();
        I2C_GenerateSTOP(I2C1, ENABLE);
        data[0] = I2C_ReceiveData(I2C1);
        data[1] = I2C_ReceiveData(I2C1);
        __set_PRIMASK(primask);
    } else {
        I2cClearAddress();
        while (count > 3u) {
            if (!I2cWait(I2C_SR1_BTF)) {
                return I2cAbort();
            }
            *data++ = I2C_ReceiveData(I2C1);
            --count;
        }
        if (!I2cWait(I2C_SR1_BTF)) {
            return I2cAbort();
        }
        I2C_AcknowledgeConfig(I2C1, DISABLE);
        *data++ = I2C_ReceiveData(I2C1);
        if (!I2cWait(I2C_SR1_BTF)) {
            return I2cAbort();
        }
        primask = __get_PRIMASK();
        __disable_irq();
        I2C_GenerateSTOP(I2C1, ENABLE);
        data[0] = I2C_ReceiveData(I2C1);
        data[1] = I2C_ReceiveData(I2C1);
        __set_PRIMASK(primask);
    }
    if (!I2cBusIdle()) {
        return I2cAbort();
    }
    I2C_NACKPositionConfig(I2C1, I2C_NACKPosition_Current);
    I2C_AcknowledgeConfig(I2C1, ENABLE);
    return true;
}

void Board_Init(void)
{
    EXTI_InitTypeDef exti;
    USART_InitTypeDef usart;
    const uint16_t shutdown = GPIO_Pin_12 | GPIO_Pin_13 | GPIO_Pin_14 | GPIO_Pin_15;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_AFIO | RCC_APB2Periph_GPIOA |
                           RCC_APB2Periph_GPIOB | RCC_APB2Periph_USART1, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_I2C1, ENABLE);
    GPIO_ResetBits(GPIOB, shutdown);
    ConfigurePins(GPIOB, shutdown, GPIO_Mode_Out_OD);

    SystemCoreClockUpdate();
    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);
    SysTick_Config(SystemCoreClock / 1000u);

    ConfigurePins(GPIOA, GPIO_Pin_0 | GPIO_Pin_1 | GPIO_Pin_2 | GPIO_Pin_3,
                  GPIO_Mode_IN_FLOATING);
    GPIO_EXTILineConfig(GPIO_PortSourceGPIOA, GPIO_PinSource0);
    GPIO_EXTILineConfig(GPIO_PortSourceGPIOA, GPIO_PinSource1);
    GPIO_EXTILineConfig(GPIO_PortSourceGPIOA, GPIO_PinSource2);
    GPIO_EXTILineConfig(GPIO_PortSourceGPIOA, GPIO_PinSource3);
    exti.EXTI_Line = SENSOR_EXTI_LINES;
    exti.EXTI_Mode = EXTI_Mode_Interrupt;
    exti.EXTI_Trigger = EXTI_Trigger_Falling;
    exti.EXTI_LineCmd = ENABLE;
    EXTI_Init(&exti);
    Board_ArmSensorInterrupts(0u);
    EnableIrq(EXTI0_IRQn, 1u);
    EnableIrq(EXTI1_IRQn, 1u);
    EnableIrq(EXTI2_IRQn, 1u);
    EnableIrq(EXTI3_IRQn, 1u);

    ConfigurePins(GPIOA, GPIO_Pin_9, GPIO_Mode_AF_PP);
    ConfigurePins(GPIOA, GPIO_Pin_10, GPIO_Mode_IPU);
    USART_StructInit(&usart);
    usart.USART_BaudRate = UART_BAUD;
    usart.USART_Mode = USART_Mode_Tx;
    USART_Init(USART1, &usart);
    EnableIrq(USART1_IRQn, 2u);
    USART_Cmd(USART1, ENABLE);

    I2cRecover();
    Board_DelayMs(3u);
}

void Board_SetSensorEnabled(uint8_t channel, bool enabled)
{
    GPIO_WriteBit(GPIOB, shutdown_pins[channel], enabled ? Bit_SET : Bit_RESET);
}

void Board_ArmSensorInterrupts(uint8_t channel_mask)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    EXTI->IMR &= ~SENSOR_EXTI_LINES;
    EXTI_ClearITPendingBit(SENSOR_EXTI_LINES);
    sensor_interrupts = 0u;
    EXTI->IMR |= (uint32_t)channel_mask & SENSOR_EXTI_LINES;
    __set_PRIMASK(primask);
}

uint8_t Board_TakeSensorInterrupts(void)
{
    uint8_t pending;
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    pending = sensor_interrupts;
    sensor_interrupts = 0u;
    __set_PRIMASK(primask);
    return pending;
}

static void SensorIrq(uint32_t line)
{
    if (EXTI_GetITStatus(line) != RESET) {
        EXTI_ClearITPendingBit(line);
        sensor_interrupts |= (uint8_t)line;
    }
}

void EXTI0_IRQHandler(void) { SensorIrq(EXTI_Line0); }
void EXTI1_IRQHandler(void) { SensorIrq(EXTI_Line1); }
void EXTI2_IRQHandler(void) { SensorIrq(EXTI_Line2); }
void EXTI3_IRQHandler(void) { SensorIrq(EXTI_Line3); }

void SysTick_Handler(void)
{
    ++milliseconds;
}

uint32_t Board_Millis(void)
{
    return milliseconds;
}

void Board_DelayMs(uint32_t duration)
{
    uint32_t start = Board_Millis();
    while ((uint32_t)(Board_Millis() - start) < duration) {
        Board_Idle();
    }
}

void Board_Idle(void)
{
    __WFI();
}

bool Board_QueueUart(const uint8_t *data, uint8_t count)
{
    uint16_t head = uart_head;
    uint16_t free_bytes = (uart_tail - head - 1u) & UART_QUEUE_MASK;

    if (count > free_bytes) {
        return false;
    }
    while (count-- != 0u) {
        uart_queue[head] = *data++;
        head = (head + 1u) & UART_QUEUE_MASK;
    }
    __DMB();
    uart_head = head;
    USART_ITConfig(USART1, USART_IT_TXE, ENABLE);
    return true;
}

void USART1_IRQHandler(void)
{
    if (USART_GetITStatus(USART1, USART_IT_TXE) != RESET) {
        if (uart_tail == uart_head) {
            USART_ITConfig(USART1, USART_IT_TXE, DISABLE);
        } else {
            USART_SendData(USART1, uart_queue[uart_tail]);
            uart_tail = (uart_tail + 1u) & UART_QUEUE_MASK;
        }
    }
}
