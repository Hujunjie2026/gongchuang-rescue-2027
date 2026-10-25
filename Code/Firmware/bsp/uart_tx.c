/**
 * @file uart_tx.c
 * @brief 多串口阻塞发送的实现，接口说明见 uart_tx.h。
 *
 * 每个口一把互斥锁（多个任务排队发送）和一个二值信号量（中断通知「这一段发完了」）。
 * 发送方式按 CubeMX 配置自动选择：句柄上挂了发送 DMA（hdmatx 非空）就用 HAL_UART_Transmit_DMA，
 * 否则用 HAL_UART_Transmit_IT（每字节一次中断，适合 HWT101、DTS 的配置指令这种短数据）。
 */
#include "uart_tx.h"

#include "cmsis_os.h"

/** 一个串口的发送状态 */
typedef struct
{
    UART_HandleTypeDef *huart; /**< HAL 句柄（uart_tx_init 填入）；NULL 表示该口未配置或不归本模块管 */
    osMutexId_t lock;          /**< 多个发送者排队 */
    osSemaphoreId_t done;      /**< 发送完成（或出错）时由中断释放 */
    volatile bool failed;      /**< 本次发送是否因出错结束，中断里写、发送任务里读 */
} tx_port_t;

/** 实例表，按 uart_port_t 索引 */
static tx_port_t tx_ports[UART_PORT_COUNT];

static const osMutexAttr_t tx_mutex_attr = {
    .name = "uart_tx",
    .attr_bits = osMutexPrioInherit, // 优先级继承：低优先级任务持锁时不会长时间挡住高优先级任务
};

/**
 * @brief 按 HAL 句柄找到本模块的实例。
 * @param huart HAL 句柄
 * @return 对应实例；不是本模块管理的口（含 USART1）或还没初始化返回 NULL
 */
static tx_port_t *find_port(const UART_HandleTypeDef *huart)
{
    uart_port_t port;
    if (!uart_port_from_handle(huart, &port) || tx_ports[port].huart == NULL)
    {
        return NULL;
    }
    return &tx_ports[port];
}

void uart_tx_init(void)
{
    // 只给真正存在的口创建同步对象；USART1 的发送归日志模块，跳过。信号量初值 0：要等发送完成才有
    for (unsigned i = UART_PORT_1 + 1u; i < UART_PORT_COUNT; i++)
    {
        tx_port_t *p = &tx_ports[i];
        p->huart = uart_port_handle((uart_port_t)i);
        if (p->huart == NULL)
        {
            continue;
        }
        p->lock = osMutexNew(&tx_mutex_attr);
        p->done = osSemaphoreNew(1, 0, NULL);
        if (p->lock == NULL || p->done == NULL)
        {
            Error_Handler();
        }
    }
}

bool uart_tx_send(uart_port_t port, const uint8_t *data, size_t len, uint32_t timeout_ms)
{
    // 编号无效、口不存在（或是 USART1）、还没初始化、长度超出 HAL 的 16 位长度参数：都拒绝
    if ((unsigned)port >= UART_PORT_COUNT || tx_ports[port].lock == NULL || len == 0 ||
        len > UINT16_MAX)
    {
        return false;
    }
    tx_port_t *p = &tx_ports[port];
    uint32_t start = osKernelGetTickCount();
    if (osMutexAcquire(p->lock, timeout_ms) != osOK)
    {
        return false;
    }

    // 清掉上一次可能残留的信号（例如上次超时中止后迟到的完成中断），再启动这一次
    (void)osSemaphoreAcquire(p->done, 0);
    p->failed = false;
    HAL_StatusTypeDef st = (p->huart->hdmatx != NULL)
                               ? HAL_UART_Transmit_DMA(p->huart, data, (uint16_t)len)
                               : HAL_UART_Transmit_IT(p->huart, data, (uint16_t)len);
    bool ok = false;
    if (st == HAL_OK)
    {
        // 剩余等待时间 = 总超时 − 等锁已花掉的时间（tick 无符号相减，跨回绕也对）
        uint32_t spent = osKernelGetTickCount() - start;
        uint32_t left = (spent < timeout_ms) ? timeout_ms - spent : 0u;
        if (osSemaphoreAcquire(p->done, left) == osOK)
        {
            ok = !p->failed;
        }
        else
        {
            // 超时：中止发送，DMA 不再读调用方的缓冲区，函数返回后调用方可以安全地复用它
            (void)HAL_UART_AbortTransmit(p->huart);
        }
    }
    osMutexRelease(p->lock);
    return ok;
}

void uart_tx_on_cplt_from_isr(UART_HandleTypeDef *huart)
{
    tx_port_t *p = find_port(huart);
    if (p != NULL && p->done != NULL)
    {
        // CMSIS-RTOS2 的 osSemaphoreRelease 可以在中断里调用（内部走 FromISR 版本）
        (void)osSemaphoreRelease(p->done);
    }
}

void uart_tx_on_error_from_isr(UART_HandleTypeDef *huart)
{
    tx_port_t *p = find_port(huart);
    if (p == NULL || p->done == NULL)
    {
        return;
    }
    // 发送 DMA 出错时 HAL 会中止发送并把 gState 置回 READY；只有这种情况才以失败结束等待，
    // 纯接收方向的错误（gState 仍是 BUSY_TX 或本来就空闲）不影响发送者
    if ((huart->ErrorCode & HAL_UART_ERROR_DMA) != 0u && huart->gState == HAL_UART_STATE_READY)
    {
        p->failed = true;
        (void)osSemaphoreRelease(p->done);
    }
}
