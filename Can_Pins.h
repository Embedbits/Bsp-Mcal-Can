/**
 * \author Mr.Nobody
 * \file Can_Pins.h
 * \ingroup Can
 * \brief Can module pin enumerations (generated)
 *
 * Generated from the STM32CubeMX database (STM32C092 files, signals FDCAN1_TX /
 * FDCAN1_RX), checked with 0 differences. FDCAN1 exists on the STM32C092 line
 * only, so the other STM32C0 lines keep only the *_UNUSED items (they are
 * needed by the configuration structure).
 * The transceiver standby pin is a plain GPIO output (no FDCAN alternate function
 * exists for it in the CubeMX database) and is therefore configured through
 * gpio_PortId_t / gpio_PinId_t directly in can_Config_t, not through an
 * enumeration of this file.
 *
 */

#ifndef CAN_CAN_PINS_H
#define CAN_CAN_PINS_H
/* ============================== INCLUDES ================================== */
#include "Gpio_Port.h"                      /* GPIO Port module definitions   */
/* ============================== TYPEDEFS ================================== */

/**
 * \brief List of transmit (FDCAN_TX) pins of the CAN (FDCAN) instances
 *        (STM32CubeMX database, the pins exist on the STM32C092 line only)
 */
typedef enum
{
#if defined(FDCAN1)
    CAN_TX_PIN_CAN1_PA12 = CAN_PIN_BIT_MASK_ENCODE( CAN_PERIPH_1  , GPIO_PORT_A  , GPIO_PIN_ID_12 , GPIO_ALT_FUNC_4   ), /**< CAN1 TX pin PA12 */
    CAN_TX_PIN_CAN1_PB1  = CAN_PIN_BIT_MASK_ENCODE( CAN_PERIPH_1  , GPIO_PORT_B  , GPIO_PIN_ID_1  , GPIO_ALT_FUNC_3   ), /**< CAN1 TX pin PB1 */
    CAN_TX_PIN_CAN1_PB6  = CAN_PIN_BIT_MASK_ENCODE( CAN_PERIPH_1  , GPIO_PORT_B  , GPIO_PIN_ID_6  , GPIO_ALT_FUNC_15  ), /**< CAN1 TX pin PB6 */
    CAN_TX_PIN_CAN1_PB9  = CAN_PIN_BIT_MASK_ENCODE( CAN_PERIPH_1  , GPIO_PORT_B  , GPIO_PIN_ID_9  , GPIO_ALT_FUNC_8   ), /**< CAN1 TX pin PB9 */
    CAN_TX_PIN_CAN1_PB13 = CAN_PIN_BIT_MASK_ENCODE( CAN_PERIPH_1  , GPIO_PORT_B  , GPIO_PIN_ID_13 , GPIO_ALT_FUNC_3   ), /**< CAN1 TX pin PB13 */
    CAN_TX_PIN_CAN1_PC3  = CAN_PIN_BIT_MASK_ENCODE( CAN_PERIPH_1  , GPIO_PORT_C  , GPIO_PIN_ID_3  , GPIO_ALT_FUNC_4   ), /**< CAN1 TX pin PC3 */
    CAN_TX_PIN_CAN1_PC5  = CAN_PIN_BIT_MASK_ENCODE( CAN_PERIPH_1  , GPIO_PORT_C  , GPIO_PIN_ID_5  , GPIO_ALT_FUNC_4   ), /**< CAN1 TX pin PC5 */
    CAN_TX_PIN_CAN1_PC14 = CAN_PIN_BIT_MASK_ENCODE( CAN_PERIPH_1  , GPIO_PORT_C  , GPIO_PIN_ID_14 , GPIO_ALT_FUNC_13  ), /**< CAN1 TX pin PC14 */
    CAN_TX_PIN_CAN1_PD1  = CAN_PIN_BIT_MASK_ENCODE( CAN_PERIPH_1  , GPIO_PORT_D  , GPIO_PIN_ID_1  , GPIO_ALT_FUNC_4   ), /**< CAN1 TX pin PD1 */
#endif
    CAN_TX_PIN_UNUSED    = CAN_PIN_BIT_MASK_ENCODE( CAN_PERIPH_CNT, GPIO_PORT_CNT, GPIO_PIN_ID_CNT, GPIO_ALT_FUNC_CNT )  /**< Unused */
}   can_TxPin_t;


/**
 * \brief List of receive (FDCAN_RX) pins of the CAN (FDCAN) instances
 *        (STM32CubeMX database, the pins exist on the STM32C092 line only)
 */
typedef enum
{
#if defined(FDCAN1)
    CAN_RX_PIN_CAN1_PA11 = CAN_PIN_BIT_MASK_ENCODE( CAN_PERIPH_1  , GPIO_PORT_A  , GPIO_PIN_ID_11 , GPIO_ALT_FUNC_4   ), /**< CAN1 RX pin PA11 */
    CAN_RX_PIN_CAN1_PB0  = CAN_PIN_BIT_MASK_ENCODE( CAN_PERIPH_1  , GPIO_PORT_B  , GPIO_PIN_ID_0  , GPIO_ALT_FUNC_3   ), /**< CAN1 RX pin PB0 */
    CAN_RX_PIN_CAN1_PB5  = CAN_PIN_BIT_MASK_ENCODE( CAN_PERIPH_1  , GPIO_PORT_B  , GPIO_PIN_ID_5  , GPIO_ALT_FUNC_4   ), /**< CAN1 RX pin PB5 */
    CAN_RX_PIN_CAN1_PB8  = CAN_PIN_BIT_MASK_ENCODE( CAN_PERIPH_1  , GPIO_PORT_B  , GPIO_PIN_ID_8  , GPIO_ALT_FUNC_8   ), /**< CAN1 RX pin PB8 */
    CAN_RX_PIN_CAN1_PB12 = CAN_PIN_BIT_MASK_ENCODE( CAN_PERIPH_1  , GPIO_PORT_B  , GPIO_PIN_ID_12 , GPIO_ALT_FUNC_4   ), /**< CAN1 RX pin PB12 */
    CAN_RX_PIN_CAN1_PC2  = CAN_PIN_BIT_MASK_ENCODE( CAN_PERIPH_1  , GPIO_PORT_C  , GPIO_PIN_ID_2  , GPIO_ALT_FUNC_4   ), /**< CAN1 RX pin PC2 */
    CAN_RX_PIN_CAN1_PC4  = CAN_PIN_BIT_MASK_ENCODE( CAN_PERIPH_1  , GPIO_PORT_C  , GPIO_PIN_ID_4  , GPIO_ALT_FUNC_4   ), /**< CAN1 RX pin PC4 */
    CAN_RX_PIN_CAN1_PD0  = CAN_PIN_BIT_MASK_ENCODE( CAN_PERIPH_1  , GPIO_PORT_D  , GPIO_PIN_ID_0  , GPIO_ALT_FUNC_4   ), /**< CAN1 RX pin PD0 */
#endif
    CAN_RX_PIN_UNUSED    = CAN_PIN_BIT_MASK_ENCODE( CAN_PERIPH_CNT, GPIO_PORT_CNT, GPIO_PIN_ID_CNT, GPIO_ALT_FUNC_CNT )  /**< Unused */
}   can_RxPin_t;

#endif /* CAN_CAN_PINS_H */
