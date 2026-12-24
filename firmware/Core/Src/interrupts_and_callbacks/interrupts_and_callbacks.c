#include "canlog.h"
#include "canpoll.h"
#include "buttons.h"
#include "kline.h"

//-------------------------------------------------------------
//
// TIMERS
//
//
//-------------------------------------------------------------

// HAL's period-elapsed callback, shared by every timer that uses one.
// TIM5 wraps past 0xFFFFFFFF every ~4,295 seconds, but that wrap is normally
// counted by CANLog_Tim5ServiceWrap() before HAL sees it (stm32f4xx_it.c).
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim) {

	// timer 5 is for our microseconds timing.
	if (htim->Instance == TIM5) {
		Update_Tim5_CAN_MicroSeconds_Count();
	}
	else if (htim->Instance == TIM6) {
		// TIM6 is the 4 kHz tick for the active poll, scan, filter and K-line.
		Update_Tim6_CAN_FakeData_Tick();

	}
}

//-------------------------------------------------------------
//
// BUTTON EXT INTERRUPTS
//
//
//-------------------------------------------------------------

// Can only be one of these. Eventually move to a triggers and callbacks file.
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
	// Never HAL_Delay(xxx) in here.
	//
	// Flag only. Every timing decision — settle window, release check,
	// release debounce — is made by Buttons_Poll() from the main loop.
	Buttons_IsrNotify(GPIO_Pin);

	/* L-line (PA7, both edges). Only meaningful in K-line mode; the handler
	   itself is a counter and a timestamped record, no timing decisions. */
	if (GPIO_Pin == L_LINE_Pin && KLine_IsActive()) {
		KLine_OnLLineEdge();
	}
}

//-------------------------------------------------------------
//
// CAN BUS INTERFACE INTERRUPTS
//
//
//-------------------------------------------------------------

void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan) {
    CAN_RxHeaderTypeDef rxHeader;
    uint8_t rxData[8];

    if (hcan->Instance == CAN1) {
       Process_RxFifo0MsgPendingCallback(hcan);
    }
    #if defined(CAN2) // Only include if your MCU has a second CAN peripheral
    else if (hcan->Instance == CAN2) {
        if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &rxHeader, rxData) == HAL_OK) {
            // Process CAN2 message here
        }
    }
    #endif
}

/*
 * Bus errors. Reaches us via CAN1_SCE, which is enabled in CANLog_Init()
 * rather than by CubeMX.
 *
 * Only relevant in active mode (DIP_1). In silent mode the peripheral cannot
 * generate an acknowledgement error because it never starts a transmission.
 */
void HAL_CAN_ErrorCallback(CAN_HandleTypeDef *hcan) {
    if (hcan->Instance == CAN1) {
        CANPoll_OnCanError(HAL_CAN_GetError(hcan));
    }
}


//-------------------------------------------------------------
//
// SERIAL (UART / USART) INTERRUPTS
//
//
// COVERS HAL and DMA
//-------------------------------------------------------------

// Global buffers (adjust sizes as needed for your application)
uint8_t uart2_rx_buffer[32];

/*
 * USART1 is the K-LINE (L9637D, PA10 RX / PA9 TX), not a console. The byte
 * lands in kline_rx_byte (owned by kline.c) and everything — packing, timing,
 * the re-arm — happens in KLine_OnRxByte(). Nothing is armed unless K-line
 * mode is active, so in CAN mode these callbacks never fire for USART1.
 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart) {
    if (huart->Instance == USART1) {
        KLine_OnRxByte(kline_rx_byte);
    }
    else if (huart->Instance == USART2) {
        // 1. Process your block of data
        // Process_Uart2_Buffer(uart2_rx_buffer);

        // 2. RESTART: Listen for the next full block of data
        HAL_UART_Receive_DMA(huart, uart2_rx_buffer, sizeof(uart2_rx_buffer));
    }
}

// Fires when non-blocking Tx (Interrupt/DMA) finishes transmitting data
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart) {
    if (huart->Instance == USART1) {
        // No restart needed for TX unless you have a queue system.
        // This just flags that the line is free to transmit again.
    }
}

// Critical for catching framing errors or overflow on noisy lines
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart) {
    if (huart->Instance == USART1) {
        /*
         * HAL has ABORTED reception on any FE/NE/ORE/PE. On the K-line the
         * errors are data — a break is a framing error, so is every bit of a
         * 5-baud init — and kline.c records them with timestamps, then
         * re-arms. Without that re-arm one glitch would end capture silently.
         */
        KLine_OnUartError(huart->ErrorCode, kline_rx_byte);
    }
}

//-------------------------------------------------------------
//
// I2C INTERRUPTS
//
//
//-------------------------------------------------------------

// Fires when an I2C Master read operation completes
void HAL_I2C_MasterRxCpltCallback(I2C_HandleTypeDef *hi2c) {
    if (hi2c->Instance == I2C1) {
        // e.g. Process_I2c1_Sensor_Data();
    }
}

// Fires when an I2C Master write operation completes
void HAL_I2C_MasterTxCpltCallback(I2C_HandleTypeDef *hi2c) {
    if (hi2c->Instance == I2C1) {
        // e.g. Signal_I2c1_Write_Finished();
    }
}


