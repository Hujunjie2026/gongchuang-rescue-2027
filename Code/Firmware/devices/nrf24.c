/**
 * @file nrf24.c
 * @brief GT-24（nRF24L01P）驱动的实现，接口说明和资料出处见 nrf24.h。
 *
 * SPI 帧格式（nRF24L01+ 数据手册 Rev 1.0 §8.3.1）：
 *   CSN 拉低 → 先发 1 字节指令（MSB 先），同时 MISO 移出 STATUS → 再收/发数据字节（低字节先）→ CSN 拉高。
 */
#include "nrf24.h"

#include <string.h>

#include "cmsis_os.h"
#include "main.h"
#include "spi1.h"
#include "time_us.h"

/** 指令码（Table 20，p.51） */
#define NRF24_CMD_R_REGISTER 0x00u   /**< 000A AAAA：读寄存器，低 5 位是地址 */
#define NRF24_CMD_W_REGISTER 0x20u   /**< 001A AAAA：写寄存器 */
#define NRF24_CMD_R_RX_PAYLOAD 0x61u /**< 0110 0001：读 RX 负载 */
#define NRF24_CMD_W_TX_PAYLOAD 0xA0u /**< 1010 0000：写 TX 负载 */
#define NRF24_CMD_FLUSH_TX 0xE1u     /**< 1110 0001：清空 TX FIFO */
#define NRF24_CMD_FLUSH_RX 0xE2u     /**< 1110 0010：清空 RX FIFO */
#define NRF24_CMD_R_RX_PL_WID 0x60u  /**< 0110 0000：读队首包的负载长度（动态包长） */
#define NRF24_CMD_NOP 0xFFu          /**< 1111 1111：空操作；读寄存器时也用它填充 MOSI */
/** 寄存器地址只占指令的低 5 位（Table 20 中的 AAAAA） */
#define NRF24_REG_ADDR_MASK 0x1Fu
/** 单个寄存器最长 5 字节（Table 20：R_REGISTER/W_REGISTER 的 "# Data bytes" 为 1 to 5） */
#define NRF24_REG_MAX_LEN 5u

/** CONFIG 各位（Table 28，p.57） */
#define CONFIG_MASK_RX_DR (1u << 6)  /**< 1 = RX_DR 不拉低 IRQ */
#define CONFIG_MASK_TX_DS (1u << 5)  /**< 1 = TX_DS 不拉低 IRQ */
#define CONFIG_MASK_MAX_RT (1u << 4) /**< 1 = MAX_RT 不拉低 IRQ */
#define CONFIG_EN_CRC (1u << 3)      /**< 打开 CRC */
#define CONFIG_CRCO (1u << 2)        /**< 0 = 1 字节 CRC，1 = 2 字节 */
#define CONFIG_PWR_UP (1u << 1)      /**< 1 = 上电 */
#define CONFIG_PRIM_RX (1u << 0)     /**< 1 = 接收方（PRX），0 = 发送方（PTX） */
/** STATUS 各位（Table 28，p.59） */
#define STATUS_RX_DR (1u << 6)  /**< 收到新包；写 1 清除 */
#define STATUS_TX_DS (1u << 5)  /**< 发送完成（开自动应答时 = 收到 ACK）；写 1 清除 */
#define STATUS_MAX_RT (1u << 4) /**< 重发次数用完；写 1 清除，不清除就不能再通信 */
#define STATUS_RESERVED (1u << 7) /**< Table 28：恒为 0，浮空 MISO 的 0xff 不能作为 IRQ 或 ACK。 */
#define STATUS_IRQ_ALL (STATUS_RX_DR | STATUS_TX_DS | STATUS_MAX_RT)
/** FIFO_STATUS bit0 RX_EMPTY：1 = RX FIFO 空（Table 28，p.61） */
#define FIFO_RX_EMPTY (1u << 0)
/** RF_SETUP 各位（Table 28，p.58）：RF_DR_LOW bit5、RF_DR_HIGH bit3、RF_PWR bit2:1 */
#define RF_SETUP_DR_LOW (1u << 5)
#define RF_SETUP_DR_HIGH (1u << 3)
#define RF_SETUP_PWR_SHIFT 1u
/** SETUP_AW = 11：5 字节地址（Table 28，p.58） */
#define SETUP_AW_5BYTES 0x03u
/** SETUP_RETR：ARD 在 bit7:4，ARC 在 bit3:0（Table 28，p.58） */
#define SETUP_RETR_ARD_SHIFT 4u
/** OBSERVE_TX 低 4 位 ARC_CNT：本包重发次数（Table 28，p.59） */
#define OBSERVE_ARC_CNT_MASK 0x0Fu
/** FEATURE bit2 EN_DPL：允许动态包长（Table 28，p.63） */
#define FEATURE_EN_DPL (1u << 2)
/** 通道 0 的位（EN_AA、EN_RXADDR、DYNPD 都是 bit0 对应通道 0） */
#define PIPE0_BIT (1u << 0)

/** 掉电 → 待机的等待（µs）：外接晶振时 Tpd2stby 最大 1.5 ms（Table 16，p.24），取 2 ms 留余量 */
#define NRF24_TPD2STBY_US 2000u
/** 进入 RX 后 RPD 有效前的等待（µs）：Tstby2a 130 + Tdelay_AGC 40 = 170 µs（§6.4，p.25），取 250 µs */
#define NRF24_RPD_SETTLE_US 250u
/** TX 模式 CE 高电平最短 10 µs（Table 16 Thce），取 15 µs */
#define NRF24_THCE_US 15u
/** RX_PW 通道 0 的寄存器值范围 1..32（Table 28，p.61） */
#define NRF24_PAYLOAD_MIN 1u

/** IRQ 唤醒用的线程标志位（只有 attach 的任务会收到） */
#define NRF24_IRQ_FLAG 0x0001u

/** GT-24 的片选：CSN = PG7，低电平选中（main.h 中由 CubeMX 生成的引脚宏） */
static const spi1_dev_t nrf24_dev = {NRF_CSN_GPIO_Port, NRF_CSN_Pin};

/** TX_ADDR 写入—读回测试用的图案：5 个字节互不相同、各位 0/1 都出现过，
 *  能发现 MOSI/MISO 某根线短路、断路或字节顺序错位 */
static const uint8_t tx_addr_pattern[NRF24_ADDR_LEN] = {0xA5, 0x5A, 0xC3, 0x3C, 0x96};

/** 当前配置（nrf24_configure 成功后有效）；只由使用射频的那个任务读写 */
static nrf24_cfg_t cur_cfg;
/** true = 已按 cur_cfg 配置：收发函数才允许工作 */
static volatile bool configured;
/** 射频所有权锁（nrf24_acquire / nrf24_release） */
static osMutexId_t radio_lock;
static const osMutexAttr_t radio_lock_attr = {.name = "nrf24", .attr_bits = osMutexPrioInherit};
/** true = 当前处于 RX 模式（nrf24_tx 发完后据此恢复） */
static bool rx_active;
/** 接收 IRQ 唤醒的任务（射频的持有者）；ISR 读、任务写（指针写入是原子的） */
static volatile osThreadId_t irq_thread;
/** 驱动层计数 */
static nrf24_counters_t cnt;

/**
 * @brief 忙等若干微秒（TIM2 1 MHz 时间戳）。
 * @param us 等待时间，单位 µs，< 2^31
 *
 * 只用于 nRF 的百微秒级时序，不让出 CPU。可重入，可在任务里调用（不在中断里用：会拖长中断）。
 */
static void delay_us(uint32_t us)
{
    uint32_t t0 = time_us();
    // 无符号相减，跨 32 位回绕也正确
    while ((uint32_t)(time_us() - t0) < us)
    {
    }
}

/**
 * @brief 设置 CE 电平。
 * @param high true = 高（进入 TX/RX 模式），false = 低（待机，不发射）
 *
 * 写 BSRR，单次原子操作。只由射频持有者（拉高）或任何任务（拉低，安全方向）调用。
 */
static void ce_set(bool high)
{
    HAL_GPIO_WritePin(NRF_CE_GPIO_Port, NRF_CE_Pin, high ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

/**
 * @brief 发一条「指令 + 数据」的 SPI 帧。
 * @param cmd     指令字节（已含地址）
 * @param tx_data 数据阶段要发的 len 字节；为 NULL 时发 NOP 填充（读操作）
 * @param rx_data 数据阶段收到的 len 字节；为 NULL 时丢弃
 * @param len     数据字节数 0..32
 * @param status  输出（可为 NULL）：发指令字节时芯片同时移出的 STATUS
 * @return SPI 成功返回 true
 *
 * 只能在任务里调用（spi1_xfer 要拿互斥锁），不能在中断里调用；约 0.1 ms（33 字节 @ 5.25 Mbit/s）。
 */
static bool command(uint8_t cmd, const uint8_t *tx_data, uint8_t *rx_data, size_t len,
                    uint8_t *status)
{
    uint8_t tx[1 + NRF24_MAX_PAYLOAD];
    uint8_t rx[1 + NRF24_MAX_PAYLOAD];

    if (len > NRF24_MAX_PAYLOAD)
    {
        return false;
    }
    // 组帧：第 1 字节是指令，后面 len 字节是数据（写）或 NOP 填充（读）
    tx[0] = cmd;
    if (tx_data != NULL)
    {
        memcpy(&tx[1], tx_data, len);
    }
    else
    {
        memset(&tx[1], NRF24_CMD_NOP, len);
    }

    if (!spi1_xfer(&nrf24_dev, tx, rx, 1 + len) || (rx[0] & STATUS_RESERVED) != 0u)
    {
        return false;
    }
    // rx[0] 是 STATUS；rx[1..len] 是数据，低字节先到
    if (status != NULL)
    {
        *status = rx[0];
    }
    if (rx_data != NULL)
    {
        memcpy(rx_data, &rx[1], len);
    }
    return true;
}

/**
 * @brief 写单字节寄存器。
 * @param reg 地址
 * @param v   值
 * @return SPI 成功返回 true
 *
 * 只能在任务里调用（同 command）。
 */
static bool write1(uint8_t reg, uint8_t v)
{
    return nrf24_write_reg(reg, &v, 1);
}

/**
 * @brief 读单字节寄存器，SPI 失败时返回 0。
 * @param reg 地址
 * @param ok  SPI 失败时置 false（成功不改动，方便累计）
 * @return 读到的值
 *
 * 只能在任务里调用（同 command）。
 */
static uint8_t read1(uint8_t reg, bool *ok)
{
    uint8_t v = 0;
    if (!nrf24_read_reg(reg, &v, 1))
    {
        *ok = false;
    }
    return v;
}

/**
 * @brief 按配置算出 CONFIG 的值（PRIM_RX 由参数决定，PWR_UP 恒为 1）。
 * @param prim_rx true = 接收方
 * @return CONFIG 寄存器值
 *
 * 接收时三种中断都不屏蔽：RX_DR 唤醒接收。发送时屏蔽 RX_DR：发送前到达、还没读走的包让 RX_DR 保持 1，
 * IRQ 一直是低电平，TX_DS / MAX_RT 就产生不了下降沿（EXTI 只认下降沿）；回到接收后取消屏蔽，
 * 如果 RX_DR 还是 1，IRQ 立即拉低，接收方照样被唤醒。纯函数（只读 cur_cfg），可重入。
 */
static uint8_t config_value(bool prim_rx)
{
    uint8_t v = CONFIG_EN_CRC | CONFIG_PWR_UP;
    if (!prim_rx)
    {
        v |= CONFIG_MASK_RX_DR;
    }
    // 2 字节 CRC 置 CRCO；1 字节则清零（CRC 总是打开：开自动应答时芯片也会强制打开）
    if (cur_cfg.crc_bytes == 2u)
    {
        v |= CONFIG_CRCO;
    }
    if (prim_rx)
    {
        v |= CONFIG_PRIM_RX;
    }
    return v;
}

void nrf24_init(void)
{
    // CE 低：不进入 TX/RX 模式，不发射（Table 15）
    ce_set(false);
}

void nrf24_create_lock(void)
{
    radio_lock = osMutexNew(&radio_lock_attr);
    if (radio_lock == NULL)
    {
        Error_Handler();
    }
}

bool nrf24_acquire(uint32_t timeout_ms)
{
    if (osMutexAcquire(radio_lock, timeout_ms) != osOK)
    {
        return false;
    }
    // 持有者接收 IRQ 唤醒；先清掉上一位持有者时期残留的标志
    irq_thread = osThreadGetId();
    (void)osThreadFlagsClear(NRF24_IRQ_FLAG);
    return true;
}

void nrf24_release(void)
{
    // 先让芯片回到待机（不发射、不接收），再交出所有权
    ce_set(false);
    rx_active = false;
    irq_thread = NULL;
    (void)osMutexRelease(radio_lock);
}

bool nrf24_read_reg(uint8_t reg, uint8_t *buf, size_t len)
{
    if (len == 0 || len > NRF24_REG_MAX_LEN)
    {
        return false;
    }
    // 指令字节 = R_REGISTER | 地址
    return command((uint8_t)(NRF24_CMD_R_REGISTER | (reg & NRF24_REG_ADDR_MASK)), NULL, buf, len,
                   NULL);
}

bool nrf24_write_reg(uint8_t reg, const uint8_t *buf, size_t len)
{
    if (len == 0 || len > NRF24_REG_MAX_LEN)
    {
        return false;
    }
    // 指令字节 = W_REGISTER | 地址
    return command((uint8_t)(NRF24_CMD_W_REGISTER | (reg & NRF24_REG_ADDR_MASK)), buf, NULL, len,
                   NULL);
}

bool nrf24_selftest(nrf24_selftest_t *r)
{
    static const uint8_t tx_addr_default[NRF24_ADDR_LEN] = {
        NRF24_TX_ADDR_RESET_BYTE, NRF24_TX_ADDR_RESET_BYTE, NRF24_TX_ADDR_RESET_BYTE,
        NRF24_TX_ADDR_RESET_BYTE, NRF24_TX_ADDR_RESET_BYTE};
    bool ok = true;

    memset(r, 0, sizeof *r);
    memcpy(r->tx_addr_pattern, tx_addr_pattern, NRF24_ADDR_LEN);

    // 链路在用（拿不到所有权）：只读检查，不改任何寄存器，也不碰 CE（不打断正在进行的收发）
    if (!nrf24_acquire(0))
    {
        r->in_use = true;
        ok &= nrf24_read_reg(NRF24_REG_CONFIG, &r->config, 1);
        ok &= nrf24_read_reg(NRF24_REG_STATUS, &r->status, 1);
        ok &= nrf24_read_reg(NRF24_REG_TX_ADDR, r->tx_addr_readback, NRF24_ADDR_LEN);
        r->spi_ok = ok;
        r->config_ok = ok && (r->config & CONFIG_PWR_UP) != 0u;
        // STATUS bit7 是保留位，只能为 0（Table 28）；MISO 断开时常读到 0xFF
        r->status_ok = ok && (r->status & 0x80u) == 0u;
        r->tx_addr_ok = ok && memcmp(r->tx_addr_readback, cur_cfg.addr, NRF24_ADDR_LEN) == 0;
        r->restore_ok = true;
        return r->config_ok && r->status_ok && r->tx_addr_ok;
    }

    // 第 0 步：主控软件复位（reboot、烧录后 Go）不会让 GT-24 掉电，它还保留着上次的链路配置
    // （实测 CONFIG = 0x0F）。先把会影响下面比对的状态恢复成复位值：CONFIG 写 0x08（掉电），
    // 写 1 清三个中断标志，清空两个 FIFO（STATUS 的 RX_P_NO = 111、TX_FULL = 0 依赖 FIFO 为空）
    nrf24_init();
    ok &= write1(NRF24_REG_CONFIG, NRF24_CONFIG_RESET);
    ok &= write1(NRF24_REG_STATUS, STATUS_IRQ_ALL);
    ok &= command(NRF24_CMD_FLUSH_TX, NULL, NULL, 0, NULL);
    ok &= command(NRF24_CMD_FLUSH_RX, NULL, NULL, 0, NULL);

    // 第 1 步：读两个看复位值的寄存器。
    // 模块没接或 MISO 断开时通常读到全 0x00 或全 0xFF，和复位值对不上
    ok &= nrf24_read_reg(NRF24_REG_CONFIG, &r->config, 1);
    ok &= nrf24_read_reg(NRF24_REG_STATUS, &r->status, 1);

    // 第 2 步：TX_ADDR 写入测试图案再读回。复位后芯片处于掉电模式（PWR_UP = 0），
    // 允许执行 W_REGISTER（Table 20：只能在掉电或待机模式下执行）
    ok &= nrf24_write_reg(NRF24_REG_TX_ADDR, tx_addr_pattern, NRF24_ADDR_LEN);
    ok &= nrf24_read_reg(NRF24_REG_TX_ADDR, r->tx_addr_readback, NRF24_ADDR_LEN);

    // 第 3 步：无论比对结果如何都恢复默认值 E7 E7 E7 E7 E7，不给后续的无线配置留下测试残留
    ok &= nrf24_write_reg(NRF24_REG_TX_ADDR, tx_addr_default, NRF24_ADDR_LEN);
    ok &= nrf24_read_reg(NRF24_REG_TX_ADDR, r->tx_addr_restored, NRF24_ADDR_LEN);

    // 寄存器已被改回复位值，原来的配置（如果有）不再有效；交还所有权
    configured = false;
    nrf24_release();

    // 第 4 步：逐项判定。SPI 本身失败时各项读数无意义，全部判为失败
    r->spi_ok = ok;
    r->config_ok = ok && r->config == NRF24_CONFIG_RESET;
    r->status_ok = ok && r->status == NRF24_STATUS_RESET;
    r->tx_addr_ok = ok && memcmp(r->tx_addr_readback, tx_addr_pattern, NRF24_ADDR_LEN) == 0;
    r->restore_ok = ok && memcmp(r->tx_addr_restored, tx_addr_default, NRF24_ADDR_LEN) == 0;

    return r->config_ok && r->status_ok && r->tx_addr_ok && r->restore_ok;
}

bool nrf24_configure(const nrf24_cfg_t *cfg)
{
    // 参数检查：越界的配置直接拒绝，不钳位
    if (cfg->channel > NRF24_CH_MAX || cfg->rate > NRF24_RATE_250K ||
        (cfg->crc_bytes != 1u && cfg->crc_bytes != 2u) || cfg->pa_level > 3u ||
        cfg->retries > 15u || cfg->retry_delay > 15u ||
        (cfg->dyn_payload && !cfg->auto_ack) ||
        (!cfg->dyn_payload &&
         (cfg->payload_len < NRF24_PAYLOAD_MIN || cfg->payload_len > NRF24_MAX_PAYLOAD)))
    {
        return false;
    }

    // 第 1 步：CE 低、掉电，在掉电模式下改寄存器（W_REGISTER 只能在掉电或待机时执行，Table 20）
    configured = false;
    rx_active = false;
    ce_set(false);
    cur_cfg = *cfg;
    if (!write1(NRF24_REG_CONFIG, (uint8_t)(config_value(false) & ~CONFIG_PWR_UP)))
        return false; // 未确认掉电命令成功，不继续改地址或 FIFO。

    // 第 2 步：地址宽度 5 字节；收发地址相同（开自动应答时 PTX 在 RX_ADDR_P0 上等 ACK，p.59 TX_ADDR 说明）
    bool ok = write1(NRF24_REG_SETUP_AW, SETUP_AW_5BYTES);
    ok &= nrf24_write_reg(NRF24_REG_TX_ADDR, cfg->addr, NRF24_ADDR_LEN);
    ok &= nrf24_write_reg(NRF24_REG_RX_ADDR_P0, cfg->addr, NRF24_ADDR_LEN);
    // 只开接收通道 0
    ok &= write1(NRF24_REG_EN_RXADDR, PIPE0_BIT);

    // 第 3 步：自动应答与重发。关自动应答时 ARC 也清零，即关闭 Enhanced ShockBurst（§7.9，p.49）
    ok &= write1(NRF24_REG_EN_AA, cfg->auto_ack ? PIPE0_BIT : 0u);
    uint8_t retr = cfg->auto_ack
                       ? (uint8_t)((cfg->retry_delay << SETUP_RETR_ARD_SHIFT) | cfg->retries)
                       : 0u;
    ok &= write1(NRF24_REG_SETUP_RETR, retr);

    // 第 4 步：频道、速率、功率。RF_SETUP：速率两位见 nrf24_rate_t，功率在 bit2:1
    ok &= write1(NRF24_REG_RF_CH, cfg->channel);
    uint8_t rf = (uint8_t)(cfg->pa_level << RF_SETUP_PWR_SHIFT);
    if (cfg->rate == NRF24_RATE_2M)
    {
        rf |= RF_SETUP_DR_HIGH;
    }
    else if (cfg->rate == NRF24_RATE_250K)
    {
        rf |= RF_SETUP_DR_LOW;
    }
    ok &= write1(NRF24_REG_RF_SETUP, rf);

    // 第 5 步：包长。动态：FEATURE.EN_DPL + DYNPD.P0；静态：两者清零、RX_PW_P0 = 包长
    ok &= write1(NRF24_REG_FEATURE, cfg->dyn_payload ? FEATURE_EN_DPL : 0u);
    ok &= write1(NRF24_REG_DYNPD, cfg->dyn_payload ? PIPE0_BIT : 0u);
    ok &= write1(NRF24_REG_RX_PW_P0, cfg->dyn_payload ? NRF24_MAX_PAYLOAD : cfg->payload_len);

    // 第 6 步：清空两个 FIFO、清掉三个中断标志（写 1 清除），不留旧状态
    ok &= command(NRF24_CMD_FLUSH_TX, NULL, NULL, 0, NULL);
    ok &= command(NRF24_CMD_FLUSH_RX, NULL, NULL, 0, NULL);
    ok &= write1(NRF24_REG_STATUS, STATUS_IRQ_ALL);

    // 第 7 步：上电，等晶振起振进入待机（Tpd2stby）
    ok &= write1(NRF24_REG_CONFIG, config_value(false));
    delay_us(NRF24_TPD2STBY_US);

    // 第 8 步：读回关键寄存器，确认真的写进去了（SPI 线接触不良时能发现）
    uint8_t ch_rb = read1(NRF24_REG_RF_CH, &ok);
    uint8_t rf_rb = read1(NRF24_REG_RF_SETUP, &ok);
    uint8_t cfg_rb = read1(NRF24_REG_CONFIG, &ok);
    uint8_t retr_rb = read1(NRF24_REG_SETUP_RETR, &ok);
    uint8_t aa_rb = read1(NRF24_REG_EN_AA, &ok);
    uint8_t pw_rb = read1(NRF24_REG_RX_PW_P0, &ok);
    uint8_t feature_rb = read1(NRF24_REG_FEATURE, &ok);
    uint8_t dynpd_rb = read1(NRF24_REG_DYNPD, &ok);
    // SPI 传输完成不代表器件接受了设置。核对桥依赖的 ACK、重试和实际包长模式。
    ok = ok && ch_rb == cfg->channel && rf_rb == rf && cfg_rb == config_value(false) &&
         retr_rb == retr && aa_rb == (cfg->auto_ack ? PIPE0_BIT : 0u) &&
         pw_rb == (cfg->dyn_payload ? NRF24_MAX_PAYLOAD : cfg->payload_len) &&
         feature_rb == (cfg->dyn_payload ? FEATURE_EN_DPL : 0u) &&
         dynpd_rb == (cfg->dyn_payload ? PIPE0_BIT : 0u);

    configured = ok;
    return ok;
}

/**
 * @brief 只读核对完整 PRX CONFIG。成功返回 true；读失败或值失配时撤 CE 并要求完整重配。
 * 仅射频持有任务调用；一次 SPI 事务，不能在 ISR 内调用。
 */
static bool verify_prx_config(void)
{
    uint8_t actual;
    if (nrf24_read_reg(NRF24_REG_CONFIG, &actual, 1) && actual == config_value(true))
        return true;
    // 可能已复位，仅重写 CONFIG 会掩盖频道、地址和重试寄存器已经丢失的事实。
    nrf24_rx_stop();
    configured = false;
    return false;
}

bool nrf24_rx_start(void)
{
    if (!configured)
    {
        return false;
    }
    // 已经监听时只读核对；Table 20 的配置写入要求待机，不能在 CE 高时重复写 CONFIG。
    if (!rx_active && !write1(NRF24_REG_CONFIG, config_value(true)))
    {
        nrf24_rx_stop(); // PTX/PRX 状态无法确认时保持 CE 低，尤其不能意外启动残留 TX 包。
        return false;
    }
    if (!verify_prx_config())
        return false;
    ce_set(true);
    rx_active = true;
    return true;
}

void nrf24_rx_stop(void)
{
    // CE 低回到待机 I；PRIM_RX 留着，下次 rx_start 会重写
    ce_set(false);
    rx_active = false;
}

bool nrf24_rx_read(uint8_t *buf, uint8_t *len, bool *rpd)
{
    bool ok = true;
    if (!configured)
    {
        return false;
    }
    // FIFO 空就没有包；以 FIFO_STATUS 为准，不依赖 RX_DR（多包时 RX_DR 只置一次）
    uint8_t fifo = read1(NRF24_REG_FIFO_STATUS, &ok);
    if (!ok || (fifo & FIFO_RX_EMPTY) != 0u)
    {
        return false;
    }

    // 包长：动态包长读 R_RX_PL_WID；大于 32 说明包坏了，按手册清空 RX FIFO（§7.3.4 p.30 Note）
    uint8_t n = cur_cfg.payload_len;
    if (cur_cfg.dyn_payload)
    {
        if (!command(NRF24_CMD_R_RX_PL_WID, NULL, &n, 1, NULL))
            return false; // 未读到宽度，保留 FIFO 供下次重试。
        if (n == 0u || n > NRF24_MAX_PAYLOAD)
        {
            if (write1(NRF24_REG_STATUS, STATUS_RX_DR) &&
                command(NRF24_CMD_FLUSH_RX, NULL, NULL, 0, NULL))
            {
                cnt.rx_bad++;
            }
            return false;
        }
    }

    // RPD 在收到有效包时锁存（§6.4），读负载之前先取
    if (rpd != NULL)
    {
        *rpd = (read1(NRF24_REG_RPD, &ok) & 0x01u) != 0u;
    }
    // 先完成可能失败的辅助读取及 RX_DR 清除，再弹出负载。调用者依 FIFO_STATUS 继续排空。
    if (!ok || !write1(NRF24_REG_STATUS, STATUS_RX_DR) ||
        !command(NRF24_CMD_R_RX_PAYLOAD, NULL, buf, n, NULL))
    {
        return false;
    }
    *len = n;
    cnt.rx_pkts++;
    return true;
}

nrf24_tx_result_t nrf24_tx(const uint8_t *buf, uint8_t len, uint32_t timeout_ms)
{
    // 包长检查：静态包长必须正好等于配置值（接收方按 RX_PW 收，长度不同对方收不到）
    if (!configured || buf == NULL || len == 0u || len > NRF24_MAX_PAYLOAD ||
        (!cur_cfg.dyn_payload && len != cur_cfg.payload_len) || timeout_ms == 0u)
    {
        return NRF24_TX_ERR;
    }
    bool was_rx = rx_active;

    // 先撤 CE，再核对切换前的 PRX 寄存器；PTX 写入会抹去芯片的复位值。
    nrf24_rx_stop();
    if (was_rx && !verify_prx_config())
        return NRF24_TX_ERR;

    // 第 1 步：切成 PTX → 清掉 TX FIFO 残留和旧标志 → 写负载。
    if (!write1(NRF24_REG_CONFIG, config_value(false)) ||
        !command(NRF24_CMD_FLUSH_TX, NULL, NULL, 0, NULL) ||
        !write1(NRF24_REG_STATUS, STATUS_TX_DS | STATUS_MAX_RT) ||
        !command(NRF24_CMD_W_TX_PAYLOAD, buf, NULL, len, NULL))
    {
        if (was_rx)
        {
            (void)nrf24_rx_start();
        }
        return NRF24_TX_ERR;
    }

    // 第 2 步：CE 脉冲 ≥ 10 µs 发出这一包（Thce）；之后 CE 低，发完（含重发）回待机 I
    (void)osThreadFlagsClear(NRF24_IRQ_FLAG);
    ce_set(true);
    delay_us(NRF24_THCE_US);
    ce_set(false);

    // 第 3 步：等 TX_DS 或 MAX_RT。IRQ 只是提示，标志以 STATUS 为准；
    // IRQ 线没接好时也能靠超时后的最后一次读 STATUS 得出结论
    nrf24_tx_result_t res = NRF24_TX_TIMEOUT;
    uint32_t t0 = osKernelGetTickCount();
    for (;;)
    {
        uint8_t st = 0;
        if (!command(NRF24_CMD_NOP, NULL, NULL, 0, &st))
        {
            res = NRF24_TX_ERR;
            break;
        }
        // 单包发送前已清两位；同拍读到两个互斥终态不能确认本包成功。
        if ((st & (STATUS_TX_DS | STATUS_MAX_RT)) == (STATUS_TX_DS | STATUS_MAX_RT))
        {
            res = NRF24_TX_ERR;
            break;
        }
        if ((st & STATUS_TX_DS) != 0u)
        {
            res = NRF24_TX_OK;
            break;
        }
        if ((st & STATUS_MAX_RT) != 0u)
        {
            res = NRF24_TX_MAX_RT;
            break;
        }
        uint32_t waited = osKernelGetTickCount() - t0;
        if (waited >= timeout_ms)
        {
            break;
        }
        (void)nrf24_wait_irq(timeout_ms - waited);
    }

    // 第 4 步：统计重发次数，清标志；MAX_RT 时负载还在 TX FIFO，必须清掉（p.59 MAX_RT 说明）
    if (res != NRF24_TX_OK && res != NRF24_TX_MAX_RT)
    {
        // CE 已低，但硬件可能还在自动重试。禁止复用未知终态；下次 configure 先掉电再清 FIFO。
        if (res == NRF24_TX_TIMEOUT)
            cnt.tx_timeout++;
        configured = false;
        return res;
    }
    uint8_t obs;
    if (nrf24_read_reg(NRF24_REG_OBSERVE_TX, &obs, 1))
        cnt.tx_retries += obs & OBSERVE_ARC_CNT_MASK; // 只累计已读到的本包终态统计。
    if (res == NRF24_TX_OK)
    {
        cnt.tx_ok++;
    }
    else
    {
        cnt.tx_max_rt++;
    }
    if (!write1(NRF24_REG_STATUS, STATUS_TX_DS | STATUS_MAX_RT) ||
        (res == NRF24_TX_MAX_RT && !command(NRF24_CMD_FLUSH_TX, NULL, NULL, 0, NULL)))
    {
        configured = false; // 标志或队首残包未清，必须由持有者重新配置才能继续使用。
        return NRF24_TX_ERR;
    }

    // 第 5 步：回到调用前的模式
    if (was_rx && !nrf24_rx_start())
        return NRF24_TX_ERR;
    return res;
}

bool nrf24_rpd_sample(uint8_t ch, bool *hit)
{
    if (ch > NRF24_CH_MAX)
    {
        return false;
    }
    // RF_CH 要被改写，原配置不再有效：收发前必须重新 nrf24_configure()
    configured = false;
    // 设频道（CE 低时才能改）→ PRX → CE 高进入 RX → 等 RPD 稳定 → 读 → CE 低
    ce_set(false);
    rx_active = false;
    if (!write1(NRF24_REG_RF_CH, ch) ||
        !write1(NRF24_REG_CONFIG, (uint8_t)(CONFIG_EN_CRC | CONFIG_PWR_UP | CONFIG_PRIM_RX)))
        return false; // 只在成功选定 PRX 后启动扫描。
    ce_set(true);
    delay_us(NRF24_RPD_SETTLE_US);
    bool ok = true;
    uint8_t v = read1(NRF24_REG_RPD, &ok);
    ce_set(false);
    *hit = (v & 0x01u) != 0u;
    return ok;
}

bool nrf24_wait_irq(uint32_t timeout_ms)
{
    uint32_t r = osThreadFlagsWait(NRF24_IRQ_FLAG, osFlagsWaitAny, timeout_ms);
    // 返回值最高位为 1 表示错误码（osFlagsErrorTimeout 等），否则是等到的标志
    return (r & 0x80000000u) == 0u;
}

void nrf24_irq_from_isr(void)
{
    cnt.irqs++;
    osThreadId_t t = irq_thread;
    if (t != NULL)
    {
        (void)osThreadFlagsSet(t, NRF24_IRQ_FLAG);
    }
}

void nrf24_get_counters(nrf24_counters_t *out)
{
    *out = cnt;
}
