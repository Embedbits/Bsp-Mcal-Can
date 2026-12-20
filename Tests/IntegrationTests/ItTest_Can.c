/**
 * \author Mr.Nobody
 * \file ItTest_Can.c
 * \ingroup Can
 * \brief Integration tests of the Can module on target.
 *
 * Can module runs on the MCU together with the real FDCAN1 / GPIO / RCC / NVIC hardware. A bare
 * Nucleo board carries no second CAN node and no transceiver wired by default, so these tests
 * verify what a single board without a bus partner can prove without one: the module
 * initializes / deinitializes without a fault with the common Nucleo FDCAN1 pins (TX = PA12,
 * RX = PA11), the bit timing search does not fault for a bit rate the kernel clock can serve,
 * CAN_MODE_LOOPBACK_INTERNAL brings the controller onto the bus without any pin activity (self
 * contained, no transceiver / second node needed) and a frame written in that mode is received
 * back by the same instance, the bus state / error counters are read without a fault, and the
 * bus-off / power-down requests do not fault. Two instances in internal loop-back at the same
 * time prove the separate message RAM slices and the shared FDCAN block. Two real instances
 * exchanging frames over an actual bus, the external loop-back, the CAN FD data phase, and the
 * bus-off-after-a-shorted-bus recovery need two boards or a bus fault injector and are not part
 * of this set.
 *
 * Kernel clock: the PLL1 of the STM32H7 integration test firmware is stopped, so setUp() starts
 * the PLL2 from the HSI (output Q = 40 MHz) and the tests use RCC_PERIPH_FDCAN_PLL2Q. The PLL
 * source is common for all PLLs of STM32H7; PLL1 / PLL3 stay stopped.
 */

/* ============================= INCLUDES =================================== */
#include "unity.h"                          /* Unity testing framework        */
#include "IntegrationTesting.h"             /* Integration testing on target  */
#include "Stm32.h"                          /* Device registers definition    */
#include "Rcc_Port.h"                       /* PLL2 of the FDCAN kernel clock */
#include "Can_Port.h"                       /* Module under test              */
/* ============================= TYPEDEFS =================================== */

/* ======================= FORWARD DECLARATIONS ============================= */

static can_RequestState_t ItCan_InitDefaultPins( can_Config_t * const config );
#if defined(FDCAN2)
static can_RequestState_t ItCan_SendReceiveBack( can_PeriphId_t periphId, can_Identifier_t frameId );
#endif

/* ========================= SYMBOLIC CONSTANTS ============================= */

/** Interrupt priority used by the tests */
#define IT_CAN_IRQ_PRIO                       ( 5u )

/** Bit rate used by the tests (bit/s), wide tolerance since the kernel clock of the target
 *  board is not controlled by this test set */
#define IT_CAN_BITRATE                         ( 500000u )

/** Bit rate tolerance used by the tests (CAN_SAMPLE_POINT_SCALE = 100 %) */
#define IT_CAN_BITRATE_TOLERANCE                ( 50u )

/** Frame test vector: identifier */
#define IT_CAN_FRAME_ID                           ( 0x123u )

/** Frame test vector: data length (byte) */
#define IT_CAN_FRAME_LEN                            ( 8u )

/** Frame test vector: first data byte */
#define IT_CAN_FRAME_DATA0                           ( 0xAAu )

/** Bounded wait loop count for the loop-back reception poll */
#define IT_CAN_RX_POLL_LOOP_MAX                       ( 100000u )

/** PLL2 of the FDCAN kernel clock: HSI (64 MHz) / 8 = 8 MHz reference, x 50 = 400 MHz VCO (also inside
 *  the wide VCO range of STM32H7R / STM32H7S, from 400 MHz), output Q / 10 = 40 MHz (500 kbit/s = 80 tq);
 *  0 = output disabled */
#define IT_CAN_PLL_M_DIV                              ( 8u )
#define IT_CAN_PLL_N_MULT                             ( 50u )
#define IT_CAN_PLL_Q_DIV                              ( 10u )
#define IT_CAN_PLL_OUT_OFF                            ( 0u )

/* ========================== LOCAL VARIABLES =============================== */

/* ============================= TEST SETUP ================================= */

void setUp( void )
{
    rcc_PllConfigStruct_t pllConfig;
    rcc_FreqHz_t          pllClk = 0u;

    pllConfig.PllSource    = RCC_PLL_SRC_HSI;
    pllConfig.MDivider     = IT_CAN_PLL_M_DIV;
    pllConfig.NMultiplier  = IT_CAN_PLL_N_MULT;
    pllConfig.PDivider     = IT_CAN_PLL_OUT_OFF;
    pllConfig.QDivider     = IT_CAN_PLL_Q_DIV;
    pllConfig.RDivider     = IT_CAN_PLL_OUT_OFF;
#if defined(STM32H7RS)
    pllConfig.SDivider     = IT_CAN_PLL_OUT_OFF;
    pllConfig.TDivider     = IT_CAN_PLL_OUT_OFF;
#endif /* STM32H7RS */

    TEST_ASSERT_EQUAL( RCC_REQUEST_OK, Rcc_Set_PllConfig( RCC_PLL_2, &pllConfig ) );
    TEST_ASSERT_EQUAL( RCC_REQUEST_OK, Rcc_Set_PllActive( RCC_PLL_2 ) );
    TEST_ASSERT_EQUAL( RCC_REQUEST_OK, Rcc_Get_PllClk_OutQ( RCC_PLL_2, &pllClk ) );
    TEST_ASSERT_TRUE( 0u < pllClk );
}


void tearDown( void )
{
    /* Peripheral state is cleared by system reset after the test case */
}

/* ========================== LOCAL FUNCTIONS ================================ */

/**
 * \brief Fills a default configuration with the common Nucleo FDCAN1 pin set.
 *
 * \param config [out]: Pointer to the configuration structure filled in place.
 *
 * \return CAN_REQUEST_OK on success, CAN_REQUEST_ERROR otherwise.
 */
static can_RequestState_t ItCan_InitDefaultPins( can_Config_t * const config )
{
    can_RequestState_t retState = Can_Get_DefaultConfig( config );

    if( CAN_REQUEST_OK == retState )
    {
        config->PeriphId                 = CAN_PERIPH_1;
        config->ClkSource                = RCC_PERIPH_FDCAN_PLL2Q;
        config->IrqPriority               = IT_CAN_IRQ_PRIO;
        config->TxPin                     = CAN_TX_PIN_CAN1_PA12;
        config->RxPin                     = CAN_RX_PIN_CAN1_PA11;
        config->BitTiming.BitrateTolerance = IT_CAN_BITRATE_TOLERANCE;
    }
    else
    {
        /* Default configuration itself failed, nothing else to fill */
    }

    return ( retState );
}


#if defined(FDCAN2)
/**
 * \brief Transmits one standard data frame on a started instance in CAN_MODE_LOOPBACK_INTERNAL and
 *        takes it back out of Rx FIFO 0.
 *
 * \param periphId [in] : Started instance.
 * \param frameId  [in] : Identifier of the frame.
 *
 * \return CAN_REQUEST_OK when exactly the transmitted frame was received back, CAN_REQUEST_ERROR otherwise.
 */
static can_RequestState_t ItCan_SendReceiveBack( can_PeriphId_t periphId, can_Identifier_t frameId )
{
    can_RequestState_t retState = CAN_REQUEST_ERROR;
    can_Frame_t        txFrame  = { 0u };
    can_Frame_t        rxFrame  = { 0u };
    can_TxHandle_t     txHandle = CAN_TX_HANDLE_INVALID;
    can_FrameCnt_t     rxCnt    = 0u;

    txFrame.Id        = frameId;
    txFrame.IdType    = CAN_ID_STANDARD;
    txFrame.FrameType = CAN_FRAME_DATA;
    txFrame.Length    = IT_CAN_FRAME_LEN;
    txFrame.Data[ 0 ] = IT_CAN_FRAME_DATA0;

    retState = Can_Set_TxRequest( periphId, &txFrame, &txHandle );

    for( uint32_t idx = 0u;
         ( IT_CAN_RX_POLL_LOOP_MAX > idx   ) &&
         ( CAN_REQUEST_OK          == retState ) &&
         ( 0u                      == rxCnt    )    ;
         idx++ )
    {
        (void)Can_Get_RxCount( periphId, CAN_RX_FIFO_0, &rxCnt );
    }

    if( ( CAN_REQUEST_OK == retState ) &&
        ( 1u             == rxCnt    )    )
    {
        retState = Can_Get_RxFrame( periphId, CAN_RX_FIFO_0, &rxFrame );
    }
    else
    {
        retState = CAN_REQUEST_ERROR;
    }

    if( ( CAN_REQUEST_OK == retState   ) &&
        ( frameId        == rxFrame.Id )    )
    {
        retState = CAN_REQUEST_OK;
    }
    else
    {
        retState = CAN_REQUEST_ERROR;
    }

    return ( retState );
}
#endif

/* =============================== TESTS ==================================== */

/**
 * \brief The module version is reported without a fault.
 *
 * \par Expected results
 * - Version is 1.0.0.
 */
void It_Can_Get_ModuleVersion_Call_ReturnsVersion( void )
{
    can_ModuleVersion_t version = Can_Get_ModuleVersion();

    TEST_ASSERT_EQUAL_UINT8( 1u, version.Major );
    TEST_ASSERT_EQUAL_UINT8( 0u, version.Minor );
    TEST_ASSERT_EQUAL_UINT8( 0u, version.Patch );
}


/**
 * \brief Can_Init() / Can_Deinit() with the common FDCAN1 pins do not fault.
 *
 * \par Expected results
 * - CAN_REQUEST_OK is returned by both calls.
 */
void It_Can_InitDeinit_DefaultPins_NoFault( void )
{
    can_Config_t canConfig;

    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, ItCan_InitDefaultPins( &canConfig ) );
    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Init( &canConfig ) );
    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Deinit( CAN_PERIPH_1 ) );
}


/**
 * \brief Can_Set_Start() / Can_Set_Stop() in CAN_MODE_LOOPBACK_INTERNAL do not fault.
 *
 * \par Expected results
 * - CAN_REQUEST_OK is returned by every call, Can_Get_State() reports the expected state.
 */
void It_Can_StartStop_LoopbackInternal_NoFault( void )
{
    can_Config_t canConfig;
    can_State_t    canState = CAN_STATE_CNT;

    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, ItCan_InitDefaultPins( &canConfig ) );
    canConfig.Mode = CAN_MODE_LOOPBACK_INTERNAL;

    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Init( &canConfig ) );
    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Set_Start( CAN_PERIPH_1 ) );
    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Get_State( CAN_PERIPH_1, &canState ) );
    TEST_ASSERT_EQUAL( CAN_STATE_STARTED, canState );

    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Set_Stop( CAN_PERIPH_1 ) );
    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Deinit( CAN_PERIPH_1 ) );
}


/**
 * \brief A frame written in CAN_MODE_LOOPBACK_INTERNAL is received back by the same instance
 *        (self-contained, no transceiver / second node needed).
 *
 * \par Expected results
 * - Can_Set_TxRequest() returns CAN_REQUEST_OK, Can_Get_RxFrame() reports the same frame on
 *   Rx FIFO 0 (Can_Get_DefaultConfig() leaves ANFS at "accept in FIFO 0").
 */
void It_Can_LoopbackInternal_TxFrame_IsReceivedBack( void )
{
    can_Config_t   canConfig;
    can_Frame_t      txFrame = { 0u };
    can_Frame_t       rxFrame = { 0u };
    can_TxHandle_t      txHandle = CAN_TX_HANDLE_INVALID;
    can_FrameCnt_t       rxCnt    = 0u;

    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, ItCan_InitDefaultPins( &canConfig ) );
    canConfig.Mode = CAN_MODE_LOOPBACK_INTERNAL;

    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Init( &canConfig ) );
    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Set_Start( CAN_PERIPH_1 ) );

    txFrame.Id        = IT_CAN_FRAME_ID;
    txFrame.IdType    = CAN_ID_STANDARD;
    txFrame.FrameType = CAN_FRAME_DATA;
    txFrame.Length    = IT_CAN_FRAME_LEN;
    txFrame.Data[ 0 ] = IT_CAN_FRAME_DATA0;

    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Set_TxRequest( CAN_PERIPH_1, &txFrame, &txHandle ) );

    for( uint32_t idx = 0u;
         ( IT_CAN_RX_POLL_LOOP_MAX > idx ) &&
         ( 0u                      == rxCnt )  ;
         idx++ )
    {
        (void)Can_Get_RxCount( CAN_PERIPH_1, CAN_RX_FIFO_0, &rxCnt );
    }

    TEST_ASSERT_EQUAL_UINT8( 1u, rxCnt );
    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Get_RxFrame( CAN_PERIPH_1, CAN_RX_FIFO_0, &rxFrame ) );
    TEST_ASSERT_EQUAL_UINT32( txFrame.Id, rxFrame.Id );
    TEST_ASSERT_EQUAL_UINT8( txFrame.Length, rxFrame.Length );
    TEST_ASSERT_EQUAL_UINT8( txFrame.Data[ 0 ], rxFrame.Data[ 0 ] );

    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Set_Stop( CAN_PERIPH_1 ) );
    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Deinit( CAN_PERIPH_1 ) );
}


/**
 * \brief Can_Get_BusState() / Can_Get_ErrorCounters() do not fault while STOPPED.
 *
 * \par Expected results
 * - CAN_REQUEST_OK is returned by both calls, the bus state is CAN_BUS_ACTIVE (no traffic yet).
 */
void It_Can_GetBusStateErrorCounters_Stopped_NoFault( void )
{
    can_Config_t          canConfig;
    can_BusState_t          busState       = CAN_BUS_OFF;
    can_ErrorCounters_t       errorCounters = { 0u };

    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, ItCan_InitDefaultPins( &canConfig ) );
    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Init( &canConfig ) );

    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Get_BusState( CAN_PERIPH_1, &busState ) );
    TEST_ASSERT_EQUAL( CAN_BUS_ACTIVE, busState );
    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Get_ErrorCounters( CAN_PERIPH_1, &errorCounters ) );

    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Deinit( CAN_PERIPH_1 ) );
}


/**
 * \brief Can_Set_PowerDown() / Can_Set_PowerUp() do not fault.
 *
 * \par Expected results
 * - CAN_REQUEST_OK is returned by both calls, Can_Get_State() reports the expected state.
 */
void It_Can_PowerDownPowerUp_Initialized_NoFault( void )
{
    can_Config_t canConfig;
    can_State_t    canState = CAN_STATE_CNT;

    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, ItCan_InitDefaultPins( &canConfig ) );
    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Init( &canConfig ) );

    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Set_PowerDown( CAN_PERIPH_1 ) );
    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Get_State( CAN_PERIPH_1, &canState ) );
    TEST_ASSERT_EQUAL( CAN_STATE_SLEEP, canState );

    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Set_PowerUp( CAN_PERIPH_1 ) );
    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Get_State( CAN_PERIPH_1, &canState ) );
    TEST_ASSERT_EQUAL( CAN_STATE_STOPPED, canState );

    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Deinit( CAN_PERIPH_1 ) );
}


/**
 * \brief Two instances in CAN_MODE_LOOPBACK_INTERNAL share the FDCAN block: the Can_Init of the
 *        second instance does not reset the first one, the Can_Deinit of the second instance does
 *        not stop the clock of the first one.
 *
 * \par Expected results
 * - Both instances receive their own frame back while both are started, CAN_PERIPH_1 still
 *   receives its frame back after Can_Deinit( CAN_PERIPH_2 ).
 */
void It_Can_TwoInstances_LoopbackInternal_SharedBlockKept( void )
{
#if defined(FDCAN2)
    can_Config_t canConfig;

    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, ItCan_InitDefaultPins( &canConfig ) );
    canConfig.Mode = CAN_MODE_LOOPBACK_INTERNAL;
    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Init( &canConfig ) );
    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Set_Start( CAN_PERIPH_1 ) );

    canConfig.PeriphId = CAN_PERIPH_2;
    canConfig.TxPin    = CAN_TX_PIN_UNUSED;
    canConfig.RxPin    = CAN_RX_PIN_UNUSED;
    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Init( &canConfig ) );
    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Set_Start( CAN_PERIPH_2 ) );

    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, ItCan_SendReceiveBack( CAN_PERIPH_1, IT_CAN_FRAME_ID ) );
    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, ItCan_SendReceiveBack( CAN_PERIPH_2, IT_CAN_FRAME_ID + 1u ) );

    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Deinit( CAN_PERIPH_2 ) );
    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, ItCan_SendReceiveBack( CAN_PERIPH_1, IT_CAN_FRAME_ID ) );

    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Set_Stop( CAN_PERIPH_1 ) );
    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Deinit( CAN_PERIPH_1 ) );
#else
    TEST_IGNORE_MESSAGE( "Single FDCAN instance on this line" );
#endif
}


/**
 * \brief The clock calibration unit of the classic STM32H7 lines is bypassed with the divider 1
 *        after Can_Init (the module relies on the reset state: the kernel clock is the time quanta
 *        clock source of the bit timing).
 *
 * \par Expected results
 * - FDCAN_CCU CCFG.BCC = 1 and CCFG.CDIV = 0 while CAN_PERIPH_1 is initialized; ignored on
 *   STM32H7R / STM32H7S (no clock calibration unit).
 */
void It_Can_Init_ClockCalibrationUnit_Bypassed( void )
{
#if defined(FDCAN_CCU)
    can_Config_t canConfig;

    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, ItCan_InitDefaultPins( &canConfig ) );
    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Init( &canConfig ) );

    TEST_ASSERT_EQUAL_HEX32( FDCANCCU_CCFG_BCC, FDCAN_CCU->CCFG & FDCANCCU_CCFG_BCC );
    TEST_ASSERT_EQUAL_HEX32( 0u, FDCAN_CCU->CCFG & FDCANCCU_CCFG_CDIV );

    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Deinit( CAN_PERIPH_1 ) );
#else
    TEST_IGNORE_MESSAGE( "No FDCAN clock calibration unit on this line" );
#endif
}
