/**
 * \author Mr.Nobody
 * \file ItTest_Can.c
 * \ingroup Can
 * \brief Integration tests of the Can module on target (STM32C0).
 *
 * FDCAN1 exists on the STM32C092 line only. There the tests run the module on the real FDCAN1 / GPIO
 * / RCC / NVIC hardware without any external wiring: the pins PA12 (TX) / PA11 (RX) are configured, but
 * CAN_MODE_LOOPBACK_INTERNAL keeps the controller off the pins, so no transceiver and no second node
 * are needed. A frame written in that mode is received back by the same instance. Two real nodes
 * exchanging frames over a bus, the CAN FD data phase and the bus-off recovery need a second node or a
 * fault injector and are not part of this set.
 *
 * On the other STM32C0 lines (no FDCAN) the same set is built and every test checks the "not
 * available" behaviour of its main call: CAN_REQUEST_ERROR, no fault.
 *
 * \note Compiled and linked for the target, not run on hardware (no STM32C0 board exists).
 */

/* ============================= INCLUDES =================================== */
#include "unity.h"                          /* Unity testing framework        */
#include "IntegrationTesting.h"             /* Integration testing on target  */
#include "Can_Port.h"                       /* Module under test              */
/* ============================= TYPEDEFS =================================== */

/* ======================= FORWARD DECLARATIONS ============================= */

#if defined(FDCAN1)
static can_RequestState_t ItCan_InitDefaultPins( can_Config_t * const config );
#endif

/* ========================= SYMBOLIC CONSTANTS ============================= */

/** Interrupt priority used by the tests */
#define IT_CAN_IRQ_PRIO                       ( 2u )

/** Bit rate tolerance used by the tests (CAN_SAMPLE_POINT_SCALE = 100 %), wide since the
 *  kernel clock of the target is not controlled by this test set */
#define IT_CAN_BITRATE_TOLERANCE                ( 50u )

/** Frame test vector: identifier of the first frame */
#define IT_CAN_FRAME_ID                           ( 0x123u )

/** Frame test vector: identifier of the second frame */
#define IT_CAN_FRAME_ID_SECOND                      ( 0x321u )

/** Frame test vector: data length (byte) */
#define IT_CAN_FRAME_LEN                            ( 8u )

/** Frame test vector: first data byte */
#define IT_CAN_FRAME_DATA0                           ( 0xAAu )

/** Frame test vector: index of the last data byte */
#define IT_CAN_FRAME_LAST_IDX                         ( 7u )

/** Frame test vector: last data byte */
#define IT_CAN_FRAME_DATA_LAST                        ( 0x55u )

/** Count of frames written in a row by the order test */
#define IT_CAN_FRAME_CNT_TWO                          ( 2u )

/** Bounded wait loop count for the loop-back reception poll */
#define IT_CAN_RX_POLL_LOOP_MAX                       ( 100000u )

/* ========================== LOCAL VARIABLES =============================== */

/* ============================= TEST SETUP ================================= */

void setUp( void )
{
    /* No per-test state */
}


void tearDown( void )
{
    /* Peripheral state is cleared by system reset after the test case */
}

/* ========================== LOCAL FUNCTIONS ================================ */

#if defined(FDCAN1)
/**
 * \brief Fills a default configuration with the FDCAN1 pins PA12 (TX) / PA11 (RX).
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
        config->PeriphId                   = CAN_PERIPH_1;
        config->IrqPriority                 = IT_CAN_IRQ_PRIO;
        config->TxPin                       = CAN_TX_PIN_CAN1_PA12;
        config->RxPin                       = CAN_RX_PIN_CAN1_PA11;
        config->BitTiming.BitrateTolerance  = IT_CAN_BITRATE_TOLERANCE;
    }
    else
    {
        /* Default configuration itself failed, nothing else to fill */
    }

    return ( retState );
}


/**
 * \brief Writes one frame and waits (bounded) until the Rx FIFO 0 holds one frame.
 *
 * \param frameId [in]: Identifier of the frame.
 *
 * \return Count of frames in Rx FIFO 0 after the wait.
 */
static can_FrameCnt_t ItCan_SendAndWait( uint32_t frameId, can_FrameCnt_t wantCnt )
{
    can_Frame_t     txFrame  = { 0u };
    can_TxHandle_t  txHandle = CAN_TX_HANDLE_INVALID;
    can_FrameCnt_t  rxCnt    = 0u;

    txFrame.Id        = frameId;
    txFrame.IdType    = CAN_ID_STANDARD;
    txFrame.FrameType = CAN_FRAME_DATA;
    txFrame.Length    = IT_CAN_FRAME_LEN;
    txFrame.Data[ 0 ] = IT_CAN_FRAME_DATA0;
    txFrame.Data[ IT_CAN_FRAME_LAST_IDX ] = IT_CAN_FRAME_DATA_LAST;

    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Set_TxRequest( CAN_PERIPH_1, &txFrame, &txHandle ) );

    for( uint32_t idx = 0u;
         ( IT_CAN_RX_POLL_LOOP_MAX > idx ) &&
         ( wantCnt                  > rxCnt )  ;
         idx++ )
    {
        (void)Can_Get_RxCount( CAN_PERIPH_1, CAN_RX_FIFO_0, &rxCnt );
    }

    return ( rxCnt );
}
#endif /* FDCAN1 */

/* =============================== TESTS ==================================== */

/**
 * \brief The module version is reported without a fault (also on the lines without FDCAN).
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
 * \brief Can_Init() / Can_Deinit() with the FDCAN1 pins do not fault.
 *
 * \par Expected results
 * - FDCAN line: CAN_REQUEST_OK is returned by both calls.
 * - Line without FDCAN: CAN_REQUEST_ERROR is returned by both calls.
 */
void It_Can_InitDeinit_DefaultPins_NoFault( void )
{
#if defined(FDCAN1)
    can_Config_t canConfig;

    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, ItCan_InitDefaultPins( &canConfig ) );
    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Init( &canConfig ) );
    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Deinit( CAN_PERIPH_1 ) );
#else
    can_Config_t canConfig = { 0u };

    TEST_ASSERT_EQUAL( CAN_REQUEST_ERROR, Can_Init( &canConfig ) );
    TEST_ASSERT_EQUAL( CAN_REQUEST_ERROR, Can_Deinit( CAN_PERIPH_1 ) );
#endif
}


/**
 * \brief Can_Set_Start() / Can_Set_Stop() in CAN_MODE_LOOPBACK_INTERNAL do not fault.
 *
 * \par Expected results
 * - FDCAN line: CAN_REQUEST_OK is returned by every call, Can_Get_State() reports the expected state.
 * - Line without FDCAN: CAN_REQUEST_ERROR is returned by Can_Set_Start().
 */
void It_Can_StartStop_LoopbackInternal_NoFault( void )
{
#if defined(FDCAN1)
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
#else
    TEST_ASSERT_EQUAL( CAN_REQUEST_ERROR, Can_Set_Start( CAN_PERIPH_1 ) );
#endif
}


/**
 * \brief A frame written in CAN_MODE_LOOPBACK_INTERNAL is received back by the same instance
 *        (self-contained, no transceiver / second node needed).
 *
 * \par Expected results
 * - FDCAN line: Can_Set_TxRequest() returns CAN_REQUEST_OK, Can_Get_RxFrame() reports the same
 *   frame on Rx FIFO 0 (Can_Get_DefaultConfig() leaves the non-matching frames "accept in FIFO 0").
 * - Line without FDCAN: Can_Set_TxRequest() returns CAN_REQUEST_ERROR.
 */
void It_Can_LoopbackInternal_TxFrame_IsReceivedBack( void )
{
#if defined(FDCAN1)
    can_Config_t   canConfig;
    can_Frame_t    rxFrame = { 0u };
    can_FrameCnt_t rxCnt   = 0u;

    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, ItCan_InitDefaultPins( &canConfig ) );
    canConfig.Mode = CAN_MODE_LOOPBACK_INTERNAL;

    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Init( &canConfig ) );
    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Set_Start( CAN_PERIPH_1 ) );

    rxCnt = ItCan_SendAndWait( IT_CAN_FRAME_ID, 1u );

    TEST_ASSERT_EQUAL_UINT8( 1u, rxCnt );
    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Get_RxFrame( CAN_PERIPH_1, CAN_RX_FIFO_0, &rxFrame ) );
    TEST_ASSERT_EQUAL_UINT32( IT_CAN_FRAME_ID, rxFrame.Id );
    TEST_ASSERT_EQUAL_UINT8( IT_CAN_FRAME_LEN, rxFrame.Length );
    TEST_ASSERT_EQUAL_UINT8( IT_CAN_FRAME_DATA0, rxFrame.Data[ 0 ] );
    TEST_ASSERT_EQUAL_UINT8( IT_CAN_FRAME_DATA_LAST, rxFrame.Data[ IT_CAN_FRAME_LAST_IDX ] );

    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Set_Stop( CAN_PERIPH_1 ) );
    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Deinit( CAN_PERIPH_1 ) );
#else
    can_Frame_t    txFrame  = { 0u };
    can_TxHandle_t txHandle = CAN_TX_HANDLE_INVALID;

    TEST_ASSERT_EQUAL( CAN_REQUEST_ERROR, Can_Set_TxRequest( CAN_PERIPH_1, &txFrame, &txHandle ) );
#endif
}


/**
 * \brief Device errata bug AB#2605 (ES0625 2.11.2): two frames written one after the other leave the
 *        Tx FIFO in the order they were written (the module never mixes dedicated Tx buffers with the Tx FIFO).
 *
 * \par Expected results
 * - FDCAN line: the two frames are received back in the order of the writes (first identifier first).
 * - Line without FDCAN: Can_Get_RxFrame() returns CAN_REQUEST_ERROR.
 */
void It_Can_LoopbackInternal_TwoFrames_ReceivedInOrder( void )
{
#if defined(FDCAN1)
    can_Config_t   canConfig;
    can_Frame_t    rxFrame = { 0u };
    can_FrameCnt_t rxCnt   = 0u;

    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, ItCan_InitDefaultPins( &canConfig ) );
    canConfig.Mode = CAN_MODE_LOOPBACK_INTERNAL;

    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Init( &canConfig ) );
    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Set_Start( CAN_PERIPH_1 ) );

    rxCnt = ItCan_SendAndWait( IT_CAN_FRAME_ID, 1u );
    TEST_ASSERT_EQUAL_UINT8( 1u, rxCnt );
    rxCnt = ItCan_SendAndWait( IT_CAN_FRAME_ID_SECOND, IT_CAN_FRAME_CNT_TWO );
    TEST_ASSERT_EQUAL_UINT8( IT_CAN_FRAME_CNT_TWO, rxCnt );

    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Get_RxFrame( CAN_PERIPH_1, CAN_RX_FIFO_0, &rxFrame ) );
    TEST_ASSERT_EQUAL_UINT32( IT_CAN_FRAME_ID, rxFrame.Id );
    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Get_RxFrame( CAN_PERIPH_1, CAN_RX_FIFO_0, &rxFrame ) );
    TEST_ASSERT_EQUAL_UINT32( IT_CAN_FRAME_ID_SECOND, rxFrame.Id );

    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Set_Stop( CAN_PERIPH_1 ) );
    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Deinit( CAN_PERIPH_1 ) );
#else
    can_Frame_t rxFrame = { 0u };

    TEST_ASSERT_EQUAL( CAN_REQUEST_ERROR, Can_Get_RxFrame( CAN_PERIPH_1, CAN_RX_FIFO_0, &rxFrame ) );
#endif
}


/**
 * \brief Can_Get_BusState() / Can_Get_ErrorCounters() do not fault while STOPPED.
 *
 * \par Expected results
 * - FDCAN line: CAN_REQUEST_OK is returned by both calls, the bus state is CAN_BUS_ACTIVE (no traffic yet).
 * - Line without FDCAN: CAN_REQUEST_ERROR is returned by both calls.
 */
void It_Can_GetBusStateErrorCounters_Stopped_NoFault( void )
{
    can_BusState_t      busState      = CAN_BUS_OFF;
    can_ErrorCounters_t errorCounters = { 0u };
#if defined(FDCAN1)
    can_Config_t        canConfig;

    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, ItCan_InitDefaultPins( &canConfig ) );
    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Init( &canConfig ) );

    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Get_BusState( CAN_PERIPH_1, &busState ) );
    TEST_ASSERT_EQUAL( CAN_BUS_ACTIVE, busState );
    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Get_ErrorCounters( CAN_PERIPH_1, &errorCounters ) );

    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Deinit( CAN_PERIPH_1 ) );
#else
    TEST_ASSERT_EQUAL( CAN_REQUEST_ERROR, Can_Get_BusState( CAN_PERIPH_1, &busState ) );
    TEST_ASSERT_EQUAL( CAN_REQUEST_ERROR, Can_Get_ErrorCounters( CAN_PERIPH_1, &errorCounters ) );
#endif
}


/**
 * \brief Can_Set_PowerDown() / Can_Set_PowerUp() do not fault.
 *
 * \par Expected results
 * - FDCAN line: CAN_REQUEST_OK is returned by both calls, Can_Get_State() reports the expected state.
 * - Line without FDCAN: CAN_REQUEST_ERROR is returned by both calls.
 */
void It_Can_PowerDownPowerUp_Initialized_NoFault( void )
{
#if defined(FDCAN1)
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
#else
    TEST_ASSERT_EQUAL( CAN_REQUEST_ERROR, Can_Set_PowerDown( CAN_PERIPH_1 ) );
    TEST_ASSERT_EQUAL( CAN_REQUEST_ERROR, Can_Set_PowerUp( CAN_PERIPH_1 ) );
#endif
}
