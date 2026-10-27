/**
 * @file i2c_bus.c
 * @brief I²C 总线封装的实现，接口说明见 i2c_bus.h。
 *
 * 一次收发的流程：拿总线锁 → 清掉上一次可能迟到的完成信号 → HAL_I2C_Master_*_IT 启动 →
 * 等完成信号量（中断回调里给出）→ 看结果 → 放锁。HAL 的完成 / 出错回调全工程只能有一个强定义，都放在本文件。
 */
#include "i2c_bus.h"

#include "cmsis_os.h"
#include "i2c.h"
#include "main.h"
#include "time_us.h"

/** 恢复总线时手动打的 SCL 时钟数：从机最多卡在一个字节的 8 位 + 应答位上，9 个时钟一定能让它放开 SDA
 *  （NXP UM10204 I²C 规范 Rev 7 §3.1.16 Bus clear） */
#define I2C_BUS_CLEAR_CLOCKS 9u
/** 手动时钟的半周期（µs）：5 µs → 100 kHz，标准模式，所有从机都支持 */
#define I2C_BUS_CLEAR_HALF_US 5u

/** stats.last_err 的最高位：表示 HAL 启动收发就失败，低位是 HAL_StatusTypeDef */
#define I2C_BUS_START_FAIL_FLAG 0x80000000u

/** 一条总线的软件状态 */
typedef struct
{
    I2C_HandleTypeDef *hi2c;   /**< CubeMX 生成的句柄 */
    GPIO_TypeDef *port;        /**< SCL / SDA 所在端口（两条总线的 SCL、SDA 都在 GPIOB） */
    uint16_t scl_pin;          /**< SCL 引脚掩码 */
    uint16_t sda_pin;          /**< SDA 引脚掩码 */
    osMutexId_t mutex;         /**< 总线锁：一次收发期间独占 */
    osSemaphoreId_t done;      /**< 完成信号：中断回调给出 */
    volatile uint32_t hal_err; /**< 最近一次出错回调里的 HAL ErrorCode；0 = 正常完成 */
    i2c_bus_stats_t stats;     /**< 累计统计 */
} i2c_bus_ctx_t;

// 引脚见 pinmap.md §2：I²C1 = PB6 / PB7，I²C2 = PB10 / PB11
static i2c_bus_ctx_t buses[I2C_BUS_COUNT] = {
    [I2C_BUS_1] = {.hi2c = &hi2c1, .port = GPIOB, .scl_pin = GPIO_PIN_6, .sda_pin = GPIO_PIN_7},
    [I2C_BUS_2] = {.hi2c = &hi2c2, .port = GPIOB, .scl_pin = GPIO_PIN_10, .sda_pin = GPIO_PIN_11},
};

static const osMutexAttr_t mutex_attr = {
    .name = "i2c",
    .attr_bits = osMutexPrioInherit, // 优先级继承：低优先级任务持锁时不挡住高优先级任务
};

void i2c_bus_init(void)
{
    // 每条总线一把锁 + 一个初值 0 的二值信号量
    for (size_t i = 0; i < I2C_BUS_COUNT; i++)
    {
        buses[i].mutex = osMutexNew(&mutex_attr);
        buses[i].done = osSemaphoreNew(1, 0, NULL);
        if (buses[i].mutex == NULL || buses[i].done == NULL)
        {
            Error_Handler();
        }
    }
}

/**
 * @brief 按 HAL 句柄找到对应的总线上下文。
 * @param h HAL 回调传进来的句柄
 * @return 上下文指针；不是本模块管理的句柄返回 NULL
 *
 * 纯查表，可在中断里调用。
 */
static i2c_bus_ctx_t *ctx_of(const I2C_HandleTypeDef *h)
{
    for (size_t i = 0; i < I2C_BUS_COUNT; i++)
    {
        if (buses[i].hi2c == h)
        {
            return &buses[i];
        }
    }
    return NULL;
}

/**
 * @brief 把卡住的总线救回来：反初始化 → 手动 9 个 SCL 时钟 + STOP → 重新初始化。
 * @param c 总线上下文
 *
 * 调用方已持有总线锁。阻塞约 0.15 ms（9 × 10 µs 时钟 + STOP + HAL 初始化）。只能在任务里调用。
 * 为什么要手动打时钟：主机在传输中途复位或超时放弃时，从机可能正把 SDA 拉低等着发下一位，
 * 主机看到总线忙就再也发不出 START；多给几个时钟让从机把这个字节发完、看到 NACK 后松开 SDA。
 */
static void bus_recover(i2c_bus_ctx_t *c)
{
    GPIO_InitTypeDef g = {0};

    // 1. 关掉外设（HAL_I2C_MspDeInit 会把两个引脚恢复成默认的模拟输入）
    HAL_I2C_DeInit(c->hi2c);

    // 2. SCL 改成开漏输出（外部上拉），SDA 改成开漏输出且先放开（高），这样可以手动产生 STOP
    HAL_GPIO_WritePin(c->port, c->scl_pin | c->sda_pin, GPIO_PIN_SET);
    g.Pin = c->scl_pin | c->sda_pin;
    g.Mode = GPIO_MODE_OUTPUT_OD;
    g.Pull = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(c->port, &g);

    // 3. 打 9 个时钟；SDA 一旦被从机放开（读到高）就可以提前结束
    for (uint32_t i = 0; i < I2C_BUS_CLEAR_CLOCKS; i++)
    {
        if (HAL_GPIO_ReadPin(c->port, c->sda_pin) == GPIO_PIN_SET && i > 0u)
        {
            break;
        }
        HAL_GPIO_WritePin(c->port, c->scl_pin, GPIO_PIN_RESET);
        uint32_t t0 = time_us();
        while ((uint32_t)(time_us() - t0) < I2C_BUS_CLEAR_HALF_US)
        {
        }
        HAL_GPIO_WritePin(c->port, c->scl_pin, GPIO_PIN_SET);
        t0 = time_us();
        while ((uint32_t)(time_us() - t0) < I2C_BUS_CLEAR_HALF_US)
        {
        }
    }

    // 4. 手动 STOP：SCL 高时 SDA 从低到高
    HAL_GPIO_WritePin(c->port, c->sda_pin, GPIO_PIN_RESET);
    uint32_t t0 = time_us();
    while ((uint32_t)(time_us() - t0) < I2C_BUS_CLEAR_HALF_US)
    {
    }
    HAL_GPIO_WritePin(c->port, c->sda_pin, GPIO_PIN_SET);

    // 5. 重新初始化（MspInit 把引脚切回 I²C 复用功能）。失败只记一次错误，下一次收发会再恢复
    c->stats.recovers++;
    if (HAL_I2C_Init(c->hi2c) != HAL_OK)
    {
        c->stats.errors++;
    }
}

/**
 * @brief 读写共用的流程：参数检查 → 拿锁 → 启动 → 等完成 → 归类结果 → 必要时恢复 → 放锁。
 * @param bus        总线
 * @param addr7      7 位地址
 * @param buf        数据缓冲
 * @param len        字节数，1..I2C_BUS_XFER_MAX
 * @param timeout_ms 等待上限（ms）
 * @param is_read    true = 读，false = 写
 * @return 见 i2c_bus_result_t
 *
 * 只能在任务里调用。
 */
static i2c_bus_result_t xfer(i2c_bus_t bus, uint8_t addr7, uint8_t *buf, size_t len,
                             uint32_t timeout_ms, bool is_read)
{
    if (bus >= I2C_BUS_COUNT || buf == NULL || len == 0u || len > I2C_BUS_XFER_MAX ||
        timeout_ms == 0u)
    {
        return I2C_BUS_BAD_ARG;
    }
    i2c_bus_ctx_t *c = &buses[bus];
    osMutexAcquire(c->mutex, osWaitForever);

    // 上一次超时后恢复总线时，迟到的回调可能已经给过信号量；先清掉，免得这次立刻「完成」
    (void)osSemaphoreAcquire(c->done, 0);
    c->hal_err = 0;

    // HAL 地址参数是左移一位后的 8 位形式
    uint16_t addr8 = (uint16_t)(addr7 << 1);
    HAL_StatusTypeDef st = is_read
                               ? HAL_I2C_Master_Receive_IT(c->hi2c, addr8, buf, (uint16_t)len)
                               : HAL_I2C_Master_Transmit_IT(c->hi2c, addr8, buf, (uint16_t)len);

    i2c_bus_result_t r;
    if (st != HAL_OK)
    {
        // 启动就失败：HAL 认为总线忙（BUSY 卡住）或句柄状态不对，按总线错误恢复
        r = I2C_BUS_ERR;
        c->stats.last_err = I2C_BUS_START_FAIL_FLAG | (uint32_t)st;
    }
    else if (osSemaphoreAcquire(c->done, timeout_ms) != osOK)
    {
        r = I2C_BUS_TIMEOUT;
    }
    else if (c->hal_err == 0u)
    {
        r = I2C_BUS_OK;
    }
    else if (c->hal_err == HAL_I2C_ERROR_AF)
    {
        // 只有应答失败（AF）：从机不在线，总线本身是好的
        r = I2C_BUS_NACK;
    }
    else
    {
        r = I2C_BUS_ERR;
    }
    if (r == I2C_BUS_NACK || (r == I2C_BUS_ERR && st == HAL_OK))
    {
        c->stats.last_err = c->hal_err;
    }

    // 按结果计数；总线错误和超时要恢复，NACK 不用
    switch (r)
    {
    case I2C_BUS_OK:
        c->stats.xfers++;
        break;
    case I2C_BUS_NACK:
        c->stats.nacks++;
        break;
    case I2C_BUS_TIMEOUT:
        c->stats.timeouts++;
        bus_recover(c);
        break;
    default:
        c->stats.errors++;
        bus_recover(c);
        break;
    }

    osMutexRelease(c->mutex);
    return r;
}

i2c_bus_result_t i2c_bus_write(i2c_bus_t bus, uint8_t addr7, const uint8_t *buf, size_t len,
                               uint32_t timeout_ms)
{
    // HAL 的发送接口参数不带 const，但发送时只读不写
    return xfer(bus, addr7, (uint8_t *)buf, len, timeout_ms, false);
}

i2c_bus_result_t i2c_bus_read(i2c_bus_t bus, uint8_t addr7, uint8_t *buf, size_t len,
                              uint32_t timeout_ms)
{
    return xfer(bus, addr7, buf, len, timeout_ms, true);
}

/** 探测地址时 HAL_I2C_IsDeviceReady 的超时（ms）：一次地址字节 400 kHz 下约 25 µs，2 ms 足够判定 */
#define I2C_BUS_PROBE_TIMEOUT_MS 2u

bool i2c_bus_probe(i2c_bus_t bus, uint8_t addr7)
{
    if (bus >= I2C_BUS_COUNT)
    {
        return false;
    }
    i2c_bus_ctx_t *c = &buses[bus];
    osMutexAcquire(c->mutex, osWaitForever);
    // 尝试 1 次：只看这个地址此刻有没有应答
    bool ok = HAL_I2C_IsDeviceReady(c->hi2c, (uint16_t)(addr7 << 1), 1u, I2C_BUS_PROBE_TIMEOUT_MS) ==
              HAL_OK;
    osMutexRelease(c->mutex);
    return ok;
}

void i2c_bus_get_stats(i2c_bus_t bus, i2c_bus_stats_t *out)
{
    if (bus < I2C_BUS_COUNT && out != NULL)
    {
        *out = buses[bus].stats;
    }
}

/** 接线诊断时拉低后等多久再读（µs）：上拉 4.7 kΩ × 线上电容 100 pF ≈ 0.5 µs，10 µs 足够稳定 */
#define I2C_BUS_LINE_TEST_US 10u

void i2c_bus_line_test(i2c_bus_t bus, int *scl_low, int *sda_low)
{
    GPIO_InitTypeDef g = {0};
    if (bus >= I2C_BUS_COUNT)
    {
        return;
    }
    i2c_bus_ctx_t *c = &buses[bus];
    osMutexAcquire(c->mutex, osWaitForever);

    // 外设先放开引脚，两根线改成开漏输出、先都放开（高）
    HAL_I2C_DeInit(c->hi2c);
    HAL_GPIO_WritePin(c->port, c->scl_pin | c->sda_pin, GPIO_PIN_SET);
    g.Pin = c->scl_pin | c->sda_pin;
    g.Mode = GPIO_MODE_OUTPUT_OD;
    g.Pull = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(c->port, &g);

    // 只拉低 SCL，读回；再放开
    HAL_GPIO_WritePin(c->port, c->scl_pin, GPIO_PIN_RESET);
    uint32_t t0 = time_us();
    while ((uint32_t)(time_us() - t0) < I2C_BUS_LINE_TEST_US)
    {
    }
    *scl_low = HAL_GPIO_ReadPin(c->port, c->scl_pin) == GPIO_PIN_RESET;
    HAL_GPIO_WritePin(c->port, c->scl_pin, GPIO_PIN_SET);

    // 只拉低 SDA（SCL 高时 SDA 下降 = START，紧接着 bus_recover 会给 STOP），读回；再放开
    HAL_GPIO_WritePin(c->port, c->sda_pin, GPIO_PIN_RESET);
    t0 = time_us();
    while ((uint32_t)(time_us() - t0) < I2C_BUS_LINE_TEST_US)
    {
    }
    *sda_low = HAL_GPIO_ReadPin(c->port, c->sda_pin) == GPIO_PIN_RESET;
    HAL_GPIO_WritePin(c->port, c->sda_pin, GPIO_PIN_SET);

    // 恢复外设（顺带清掉上面制造的 START）
    bus_recover(c);
    osMutexRelease(c->mutex);
}

void i2c_bus_lines(i2c_bus_t bus, int *scl, int *sda)
{
    if (bus >= I2C_BUS_COUNT)
    {
        return;
    }
    const i2c_bus_ctx_t *c = &buses[bus];
    *scl = HAL_GPIO_ReadPin(c->port, c->scl_pin) == GPIO_PIN_SET;
    *sda = HAL_GPIO_ReadPin(c->port, c->sda_pin) == GPIO_PIN_SET;
}

const char *i2c_bus_result_str(i2c_bus_result_t r)
{
    switch (r)
    {
    case I2C_BUS_OK:
        return "ok";
    case I2C_BUS_NACK:
        return "nack";
    case I2C_BUS_ERR:
        return "bus_err";
    case I2C_BUS_TIMEOUT:
        return "timeout";
    default:
        return "bad_arg";
    }
}

/**
 * @brief 中断里统一的「本次收发结束」处理：记下 HAL 错误码，给出完成信号。
 * @param h   HAL 句柄
 * @param err 0 = 正常完成；否则为 HAL ErrorCode
 *
 * 在 I²C 事件 / 错误中断里调用（优先级 5，可以用 FromISR 接口）。
 */
static void finish_from_isr(I2C_HandleTypeDef *h, uint32_t err)
{
    i2c_bus_ctx_t *c = ctx_of(h);
    if (c != NULL && c->done != NULL)
    {
        c->hal_err = err;
        (void)osSemaphoreRelease(c->done);
    }
}

/** @brief HAL 主机发送完成回调（覆盖弱定义）。@param h 句柄。中断里调用。 */
void HAL_I2C_MasterTxCpltCallback(I2C_HandleTypeDef *h)
{
    finish_from_isr(h, 0u);
}

/** @brief HAL 主机接收完成回调（覆盖弱定义）。@param h 句柄。中断里调用。 */
void HAL_I2C_MasterRxCpltCallback(I2C_HandleTypeDef *h)
{
    finish_from_isr(h, 0u);
}

/**
 * @brief HAL 出错回调（覆盖弱定义）：NACK、总线错误、仲裁丢失、溢出都走这里。
 * @param h 句柄。中断里调用。
 *
 * ErrorCode 为 0 时也当出错（不应发生），用 HAL_I2C_ERROR_BERR 兜底，保证任务一定看到失败。
 */
void HAL_I2C_ErrorCallback(I2C_HandleTypeDef *h)
{
    uint32_t err = HAL_I2C_GetError(h);
    finish_from_isr(h, err != 0u ? err : HAL_I2C_ERROR_BERR);
}
