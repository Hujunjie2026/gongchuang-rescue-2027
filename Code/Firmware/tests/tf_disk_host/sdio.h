/** @file sdio.h @brief TF DMA 回调、块范围和卡状态的主机测试替身。 */
#include <stdint.h>
typedef enum { HAL_OK, HAL_ERROR } HAL_StatusTypeDef;
typedef enum { HAL_SD_CARD_TRANSFER, HAL_SD_CARD_RECEIVING, HAL_SD_CARD_SENDING,
               HAL_SD_CARD_PROGRAMMING, HAL_SD_CARD_ERROR } HAL_SD_CardStateTypeDef;
enum { HAL_SD_STATE_RESET, HAL_SD_STATE_READY };
enum { CARD_V1_X, CARD_V2_X, HAL_SD_ERROR_UNSUPPORTED_FEATURE, HAL_SD_ERROR_CMD_RSP_TIMEOUT };
enum { HAL_DMA_STATE_READY, HAL_DMA_STATE_BUSY };
typedef struct { unsigned state; } DMA_HandleTypeDef;
enum { SDIO, SDIO_CLOCK_EDGE_RISING, SDIO_CLOCK_BYPASS_DISABLE, SDIO_CLOCK_POWER_SAVE_DISABLE,
       SDIO_BUS_WIDE_1B, SDIO_HARDWARE_FLOW_CONTROL_DISABLE, SDIO_BUS_WIDE_4B };
typedef struct {
    unsigned Instance, State, ErrorCode;
    struct { unsigned ClockEdge, ClockBypass, ClockPowerSave, BusWide, HardwareFlowControl, ClockDiv; } Init;
    struct { uint32_t LogBlockNbr, CardVersion; } SdCard;
    DMA_HandleTypeDef *hdmarx, *hdmatx;
} SD_HandleTypeDef;
typedef struct { unsigned PermWrProtect, TempWrProtect; } HAL_SD_CardCSDTypeDef;
extern SD_HandleTypeDef hsd;
unsigned SDMMC_CmdAppCommand(unsigned instance, unsigned rca);
unsigned HAL_DMA_GetState(DMA_HandleTypeDef *stream);
HAL_StatusTypeDef HAL_DMA_Abort(DMA_HandleTypeDef *stream);
HAL_StatusTypeDef HAL_SD_Init(SD_HandleTypeDef *card);
HAL_StatusTypeDef HAL_SD_DeInit(SD_HandleTypeDef *card);
HAL_StatusTypeDef HAL_SD_Abort(SD_HandleTypeDef *card);
HAL_StatusTypeDef HAL_SD_ConfigWideBusOperation(SD_HandleTypeDef *card, unsigned width);
HAL_StatusTypeDef HAL_SD_GetCardCSD(SD_HandleTypeDef *card, HAL_SD_CardCSDTypeDef *csd);
HAL_SD_CardStateTypeDef HAL_SD_GetCardState(SD_HandleTypeDef *card);
HAL_StatusTypeDef HAL_SD_ReadBlocks_DMA(SD_HandleTypeDef *card, uint8_t *buf, uint32_t first, uint32_t n);
HAL_StatusTypeDef HAL_SD_WriteBlocks_DMA(SD_HandleTypeDef *card, uint8_t *buf, uint32_t first, uint32_t n);
void HAL_SD_RxCpltCallback(SD_HandleTypeDef *card);
void HAL_SD_TxCpltCallback(SD_HandleTypeDef *card);
