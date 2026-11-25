/**
 * @file nrf24.h
 * @brief GT-24 无线模块（nRF24L01P + PA + LNA）驱动：寄存器读写、上电自检、射频配置、收发、RPD 信道扫描、IRQ。
 *
 * 依据：
 *   - 寄存器与指令：nRF24L01+ Product Specification Rev 1.0（本地 `元器件资料/NRF24L01P+PA+LNA无线模块/
 *     NRF24L01P数据手册.pdf`），§8.3.1 Table 20「Command set」（p.51）、§9.1 Table 28「Register map」
 *     （p.57–63）、§6.1.7 Table 16 模式切换时间（p.24）、§6.3 频道（p.25）、§6.4 RPD（p.25）、§7.3.4 动态包长（p.29–30）。
 *   - 接线：Docs/hardware/pinmap.md §2：SPI1 + CE = PG6、CSN = PG7、IRQ = PG8（EXTI 下降沿，低电平有效）。
 *     **GT-24 引脚编号与板载 J8 插座不同，只能按丝印信号名接线**（AGENTS.md 安全红线）。
 *   - 实测：Docs/tests/measurement-guide.md T9（自检）、T7（链路）。
 *
 * 发射约定：只有 nrf24_tx() 会让芯片进入 TX 模式；nrf24_rx_start() 进入 RX 模式（只收不发，
 * 关闭自动应答时连 ACK 也不发）；其余函数都保持 CE 低（掉电或待机，Table 15，不发射）。
 *
 * 并发约定：寄存器访问经 spi1_xfer() 加锁；射频本身（模式、频道、FIFO、IRQ 唤醒）由「所有权锁」保护：
 * 除只读寄存器访问外，所有函数都只能由持有者调用（nrf24_acquire）。链路运行时 telemetry 任务一直持有，
 * 命令行的实验命令和自检的写入部分先尝试获取，拿不到就不动射频。
 */
#ifndef NRF24_H
#define NRF24_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/** 寄存器地址（Table 28） */
#define NRF24_REG_CONFIG 0x00u      /**< 中断屏蔽、CRC、PWR_UP、PRIM_RX */
#define NRF24_REG_EN_AA 0x01u       /**< 各通道自动应答使能 */
#define NRF24_REG_EN_RXADDR 0x02u   /**< 各接收通道使能 */
#define NRF24_REG_SETUP_AW 0x03u    /**< 地址宽度 */
#define NRF24_REG_SETUP_RETR 0x04u  /**< 自动重发延时 ARD、次数 ARC */
#define NRF24_REG_RF_CH 0x05u       /**< 频道：f = 2400 + RF_CH MHz */
#define NRF24_REG_RF_SETUP 0x06u    /**< 空中速率、发射功率 */
#define NRF24_REG_STATUS 0x07u      /**< RX_DR / TX_DS / MAX_RT 标志、RX_P_NO、TX_FULL */
#define NRF24_REG_OBSERVE_TX 0x08u  /**< PLOS_CNT（丢包计数）、ARC_CNT（本包重发次数） */
#define NRF24_REG_RPD 0x09u         /**< bit0：接收功率 > −64 dBm */
#define NRF24_REG_RX_ADDR_P0 0x0Au  /**< 通道 0 接收地址，5 字节，低字节先传 */
#define NRF24_REG_TX_ADDR 0x10u     /**< 发送地址，5 字节，低字节先传 */
#define NRF24_REG_RX_PW_P0 0x11u    /**< 通道 0 静态包长 1..32 */
#define NRF24_REG_FIFO_STATUS 0x17u /**< 收发 FIFO 空/满 */
#define NRF24_REG_DYNPD 0x1Cu       /**< 各通道动态包长使能 */
#define NRF24_REG_FEATURE 0x1Du     /**< EN_DPL / EN_ACK_PAY / EN_DYN_ACK */

/** CONFIG 复位值 0x08：只有 bit3 EN_CRC = 1，其余位为 0（Table 28，CONFIG 各位的 Reset Value 一列） */
#define NRF24_CONFIG_RESET 0x08u
/** STATUS 复位值 0x0E：RX_P_NO（bit3:1）= 111「RX FIFO 为空」，其余位为 0（Table 28，STATUS 一行） */
#define NRF24_STATUS_RESET 0x0Eu
/** 地址宽度 5 字节：SETUP_AW 复位值 AW = 11（Table 28，地址 0x03） */
#define NRF24_ADDR_LEN 5u
/** TX_ADDR 复位值 0xE7E7E7E7E7 的单个字节（Table 28，地址 0x10） */
#define NRF24_TX_ADDR_RESET_BYTE 0xE7u

/** 上电复位时间 TPOR 最大 100 ms（§5.7 Table 14），上电后至少等这么久才访问 SPI */
#define NRF24_POR_MS 100u

/** 一包最多 32 字节负载（Table 20：W_TX_PAYLOAD / R_RX_PAYLOAD 1–32 字节） */
#define NRF24_MAX_PAYLOAD 32u
/** 最大频道号：RF_CH 7 位，但芯片工作频段是 2.400–2.525 GHz（§6.3，p.25），即 0..125 */
#define NRF24_CH_MAX 125u

/** 空中速率（RF_SETUP 的 RF_DR_LOW、RF_DR_HIGH 两位，Table 28 p.58） */
typedef enum
{
    NRF24_RATE_1M = 0,   /**< [LOW, HIGH] = 00 */
    NRF24_RATE_2M = 1,   /**< 01 */
    NRF24_RATE_250K = 2, /**< 10 */
} nrf24_rate_t;

/** 射频配置（nrf24_configure 的参数）；地址按寄存器写入顺序给出（addr[0] 先传，即最低字节） */
typedef struct
{
    uint8_t channel;           /**< 频道 0..NRF24_CH_MAX，f = 2400 + channel MHz */
    nrf24_rate_t rate;         /**< 空中速率 */
    uint8_t crc_bytes;         /**< CRC 长度：1 或 2（开自动应答时芯片强制打开 CRC，Table 28 EN_CRC） */
    uint8_t pa_level;          /**< 芯片输出功率档 0..3 = −18 / −12 / −6 / 0 dBm（GT-24 外部 PA 再加约 20 dB） */
    uint8_t addr[NRF24_ADDR_LEN]; /**< 收发共用的 5 字节地址（TX_ADDR = RX_ADDR_P0） */
    bool auto_ack;             /**< 通道 0 自动应答（Enhanced ShockBurst） */
    uint8_t retries;           /**< 自动重发次数 ARC 0..15（auto_ack 为 false 时忽略） */
    uint8_t retry_delay;       /**< 自动重发间隔 ARD 0..15，实际 (retry_delay + 1) × 250 µs */
    bool dyn_payload;          /**< 动态包长（Table 28 DYNPD：需要 EN_DPL 和 ENAA_P0，所以要求 auto_ack） */
    uint8_t payload_len;       /**< 静态包长 1..32（dyn_payload 为 true 时忽略） */
} nrf24_cfg_t;

/** nrf24_tx() 的结果 */
typedef enum
{
    NRF24_TX_OK = 0,      /**< 已发出（开自动应答时表示收到了 ACK） */
    NRF24_TX_MAX_RT,      /**< 重发次数用完仍没收到 ACK，包已丢弃 */
    NRF24_TX_TIMEOUT,     /**< 截止时最后一次 STATUS 仍无终态，需要重新配置。 */
    NRF24_TX_ERR,         /**< 参数、总线、状态、清理或恢复接收失败；可能已经发出。 */
} nrf24_tx_result_t;

/** 自检的结果和读到的原始数值，供命令行逐项打印 */
typedef struct
{
    bool spi_ok;                              /**< 所有 SPI 事务都成功 */
    bool in_use;                              /**< 射频已被配置使用：只做只读检查（见 nrf24_selftest） */
    uint8_t config;                           /**< 读到的 CONFIG */
    uint8_t status;                           /**< 读到的 STATUS */
    uint8_t tx_addr_pattern[NRF24_ADDR_LEN];  /**< 写入 TX_ADDR 的测试图案 */
    uint8_t tx_addr_readback[NRF24_ADDR_LEN]; /**< 写入测试图案后读回的 TX_ADDR（in_use 时为当前 TX_ADDR） */
    uint8_t tx_addr_restored[NRF24_ADDR_LEN]; /**< 恢复默认值后读回的 TX_ADDR */
    bool config_ok;                           /**< 未使用：== 复位值；使用中：PWR_UP = 1 */
    bool status_ok;                           /**< 未使用：== 复位值；使用中：保留位 bit7 = 0 */
    bool tx_addr_ok;                          /**< 未使用：读回与测试图案一致；使用中：与配置的地址一致 */
    bool restore_ok;                          /**< 未使用：恢复后为 E7 × 5；使用中：恒为 true */
} nrf24_selftest_t;

/**
 * @brief 把 CE 拉低，保证模块不发射。
 *
 * CubeMX 已把 PG6 初始化为低电平，这里再显式设置一次，不依赖生成代码的配置。
 * 可重复调用；只能在任务里调用。
 */
void nrf24_init(void);

/**
 * @brief 创建射频所有权锁。
 *
 * 在 osKernelInitialize() 之后、任何任务使用射频之前调用一次（app_start() 里）；创建失败进入 Error_Handler()。
 */
void nrf24_create_lock(void);

/**
 * @brief 获取射频所有权；成功后调用者所在的任务接收 IRQ 唤醒（nrf24_wait_irq / nrf24_tx 用）。
 * @param timeout_ms 等待时间（ms）；0 = 只试一次
 * @return 拿到返回 true
 *
 * 不可重入（同一任务不能连续获取两次）。只能在任务里调用。
 */
bool nrf24_acquire(uint32_t timeout_ms);

/**
 * @brief 释放射频所有权：先 CE 低（回到待机，不发射），不再接收 IRQ 唤醒。
 *
 * 只能由持有者调用。
 */
void nrf24_release(void);

/**
 * @brief 读寄存器（R_REGISTER = 0b000A_AAAA，Table 20）。
 * @param reg 寄存器地址 0x00..0x1F（只用低 5 位）
 * @param buf 输出，len 字节，低字节在前（多字节寄存器如 TX_ADDR）
 * @param len 字节数 1..5
 * @return SPI 成功返回 true
 *
 * 只能在任务里调用，不能在中断里调用；内部经 spi1_xfer() 加锁，可被多个任务调用。
 */
bool nrf24_read_reg(uint8_t reg, uint8_t *buf, size_t len);

/**
 * @brief 写寄存器（W_REGISTER = 0b001A_AAAA，Table 20；只能在掉电或待机模式下执行）。
 * @param reg 寄存器地址 0x00..0x1F（只用低 5 位）
 * @param buf 要写的数据，len 字节，低字节在前
 * @param len 字节数 1..5
 * @return SPI 成功返回 true
 *
 * 调用约束同 nrf24_read_reg()。
 */
bool nrf24_write_reg(uint8_t reg, const uint8_t *buf, size_t len);

/**
 * @brief 上电自检。
 * @param r 输出：每一项的读数和是否通过
 * @return 全部通过返回 true
 *
 * 能拿到射频所有权（链路没在用）：先把 CONFIG、中断标志、FIFO 恢复成复位状态（主控软件复位时 GT-24
 * 不掉电，还保留上次的配置），再读 CONFIG、STATUS 比对复位值，TX_ADDR 写入测试图案—读回—恢复默认值；
 * 之后射频回到未配置状态。
 * 拿不到（链路在用）：不写任何寄存器、不打断链路，只读回 CONFIG、STATUS、TX_ADDR 做一致性检查（r->in_use）。
 * 要求上电后至少 NRF24_POR_MS 才能调用。只能在任务里调用，耗时约 1 ms 以内。
 */
bool nrf24_selftest(nrf24_selftest_t *r);

/**
 * @brief 按 cfg 写全部射频寄存器，清空 FIFO 和中断标志，上电进入待机（CE 低，不发射）。
 * @param cfg 配置；取值范围见 nrf24_cfg_t
 * @return 参数合法且 SPI 全部成功、关键寄存器读回一致返回 true
 *
 * 会阻塞约 2 ms（掉电→待机的晶振起振时间 Tpd2stby 最大 1.5 ms，Table 16）。只能在任务里调用。
 */
bool nrf24_configure(const nrf24_cfg_t *cfg);

/**
 * @brief 进入 RX 模式（PRIM_RX = 1、CE = 1），开始收包。
 * @return CONFIG 读回与 PRX 配置一致且 CE 已拉高返回 true；失败时 CE 保持低。
 *
 * 首次进入后 130 µs（Tstby2a，Table 16）开始真正收包。已在 PRX 时只读核对模式；
 * 配置值不符需重新 nrf24_configure()。只能在任务里调用。
 */
bool nrf24_rx_start(void);

/**
 * @brief 离开 RX 模式回到待机（CE = 0）。
 *
 * 只能在任务里调用。
 */
void nrf24_rx_stop(void);

/**
 * @brief 从 RX FIFO 取一包（如果有）。
 * @param buf  输出，至少 NRF24_MAX_PAYLOAD 字节
 * @param len  输出：负载字节数（动态包长时由 R_RX_PL_WID 读出，静态时为配置的包长）
 * @param rpd  输出（可为 NULL）：收到这包时锁存的 RPD（> −64 dBm 为 true，§6.4）
 * @return 取到一包返回 true；FIFO 空、SPI 失败或包长非法（> 32，按手册清空 RX FIFO）返回 false
 *
 * 成功读取宽度和可选 RPD 后先清 RX_DR，再弹出负载。辅助事务失败时可再次查询 FIFO。
 * FIFO 里可能还有包，调用方应循环调用直到返回 false。只能在任务里调用。
 */
bool nrf24_rx_read(uint8_t *buf, uint8_t *len, bool *rpd);

/**
 * @brief 发一包，阻塞等待本包终态；清理成功后恢复调用前的模式（RX 或待机）。
 * @param buf        负载
 * @param len        字节数：静态包长时必须等于配置的 payload_len；动态包长时 1..32
 * @param timeout_ms 等待 TX_DS / MAX_RT 的超时（ms），≥ 1
 * @return 见 nrf24_tx_result_t
 *
 * 发送期间 RX 暂停（单收发器半双工），并屏蔽 RX_DR 对 IRQ 的作用：发送前已到达、还没读走的包让 RX_DR
 * 保持为 1 时 IRQ 一直是低电平，TX_DS 就产生不了下降沿。等待用 IRQ（PG8）唤醒。只能由持有者调用。
 * 从 PRX 发送时先读原 CONFIG；读失败或失配时不装包，须完整重配。未确认终态或清理失败时
 * 同样保持 CE 低并要求重配；接收恢复失败可用 rx_start 检查。
 * 返回 ERR 不代表对端一定未收到。驱动不会为恢复模式而重发业务负载。
 */
nrf24_tx_result_t nrf24_tx(const uint8_t *buf, uint8_t len, uint32_t timeout_ms);

/**
 * @brief 在一个频道上测一次接收功率（RPD），用于信道扫描，只收不发。
 * @param ch  频道 0..NRF24_CH_MAX
 * @param hit 输出：本次是否检测到 > −64 dBm 的信号
 * @return SPI 成功返回 true
 *
 * 需要芯片已上电（nrf24_configure 之后）。设频道 → 进 RX → 等 Tstby2a + Tdelay_AGC = 170 µs
 * （§6.4，留余量取 250 µs）→ 读 RPD → 退出 RX。每次约 0.3 ms。会改写 RF_CH，所以射频回到未配置状态，
 * 收发前要重新 nrf24_configure()。只能由持有者调用。
 */
bool nrf24_rpd_sample(uint8_t ch, bool *hit);

/**
 * @brief 等 IRQ（PG8 下降沿）或超时。
 * @param timeout_ms 超时，单位 ms；0 表示只检查不等待
 * @return 等到 IRQ 返回 true
 *
 * 只能由持有者调用。IRQ 只是提示，实际事件以 STATUS 为准。
 */
bool nrf24_wait_irq(uint32_t timeout_ms);

/**
 * @brief PG8 外部中断入口（bsp/exti_cb.c 调用）：唤醒射频的持有者。
 *
 * 只能在中断里调用。
 */
void nrf24_irq_from_isr(void);

/** 驱动层计数（nrf24_get_counters 返回） */
typedef struct
{
    uint32_t irqs;      /**< PG8 中断次数 */
    uint32_t rx_pkts;   /**< 取到的包数 */
    uint32_t rx_bad;    /**< 包长非法而清空 RX FIFO 的次数 */
    uint32_t tx_ok;     /**< 观察到有效 TX_DS 的包数，即使其后恢复接收失败也计入。 */
    uint32_t tx_max_rt; /**< 重发用完 */
    uint32_t tx_timeout; /**< 发送超时 */
    uint32_t tx_retries; /**< 已取得有效终态且成功读到的 ARC_CNT 之和。 */
} nrf24_counters_t;

/**
 * @brief 取驱动层计数快照。
 * @param out 输出
 *
 * 各字段分别读取（单个 32 位读是原子的），字段之间可能差一两次计数，只用于诊断显示。可在任何任务里调用。
 */
void nrf24_get_counters(nrf24_counters_t *out);

#endif /* NRF24_H */
