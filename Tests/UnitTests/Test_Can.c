/**
 * \author Mr.Nobody
 * \file Test_Can.c
 * \ingroup Can
 * \brief Unit tests of the Can module (STM32C0 FDCAN implementation).
 *
 * Can.c / Can_Reg.c are compiled unchanged. FDCAN1 registers and its message RAM slice are
 * emulated by RegMem (plain memory, no write-0-to-clear / self-clearing bit is used by this
 * module, so no HW model callback is needed). RCC / NVIC / GPIO are mocked by CMock. The bit
 * timing search is checked against the exact RM0490 NBTP/DBTP formulas for a known kernel clock
 * (8 MHz nominal 500 kbit/s; 16 MHz CAN FD data phase 2 Mbit/s).
 *
 * FDCAN1 exists on the STM32C092 line only. Every test is defined on every device line (the
 * test runner generator ignores preprocessor conditions), the body of a test that needs the
 * peripheral is ignored on the lines without FDCAN, where the "not available" tests run instead.
 */

/* ============================= INCLUDES =================================== */
#include "unity.h"                          /* Unity testing framework        */
#include "RegMem.h"                         /* Register memory emulation      */
#include "Can_Port.h"                       /* Module under test (public)     */
#include "Can.h"                            /* Private interface (test only)  */
#include "Can_Reg.h"                        /* Register access (test only)    */
#include "MockRcc_Port.h"                   /* RCC module mock                */
#include "MockNvic_Port.h"                  /* NVIC module mock                */
#include "MockGpio_Port.h"                  /* GPIO module mock                */
/* ============================= TYPEDEFS =================================== */

/* ======================= FORWARD DECLARATIONS ============================= */

#if defined(FDCAN1)
static void                UtCan_InitNominal       ( void );
static void                UtCan_InitConfig        ( const can_Config_t * const canConfig );
static uint32_t            UtCan_Get_DataWord      ( uint32_t wordIdx );
static void                UtCan_Set_DataPattern   ( can_Frame_t * const frame );
static gpio_RequestState_t UtCan_GpioInitStub      ( gpio_Config_t *gpioConfig, int cmockNumCalls );
static nvic_RequestState_t UtCan_NvicHandlerStub   ( nvic_PeriphIrqList_t irqId,
                                                     const nvic_IsrCallback_t irqHandler,
                                                     int cmockNumCalls );
static void                UtCan_BusStateCallback  ( can_PeriphId_t periphId, can_BusState_t busState );
static void                UtCan_ErrorCallback     ( can_PeriphId_t periphId, can_LastError_t lastError );
static void                UtCan_RxCallback        ( can_PeriphId_t periphId,
                                                     can_RxFifoId_t fifoId,
                                                     can_FrameCnt_t frameCnt );
static void                UtCan_WakeUpCallback    ( can_PeriphId_t periphId );
#endif

/* ========================== SYMBOLIC CONSTANTS ============================= */

/** Kernel clock of the nominal bit timing test vector */
#define UT_CAN_KERNEL_CLK_8MHZ       ( 8000000u )

/** Kernel clock of the CAN FD data phase bit timing test vector */
#define UT_CAN_KERNEL_CLK_16MHZ      ( 16000000u )

/** Nominal bit rate of the test vector: 500 kbit/s */
#define UT_CAN_BITRATE_500K           ( 500000u )

/** CAN FD data phase bit rate of the test vector: 2 Mbit/s */
#define UT_CAN_DATA_BITRATE_2M        ( 2000000u )

/** Sample point used by the test vectors: 87.5 % */
#define UT_CAN_SAMPLE_POINT_87_5       ( 875u )

/** Tolerance used by the test vectors: 0 (exact match required) */
#define UT_CAN_TOLERANCE_EXACT          ( 0u )

/** Tolerance wide enough to cover UT_CAN_BITRATE_DELTA_HZ at UT_CAN_BITRATE_500K (0.5 %) */
#define UT_CAN_TOLERANCE_WIDE            ( 5u )

/** Expected FDCAN_NBTP.NTSEG1 for UT_CAN_BITRATE_500K / UT_CAN_SAMPLE_POINT_87_5 at 8 MHz
 *  (tBS1 = NTSEG1+1, sample point = (1+tBS1)/16 = 87.5 % -> tBS1 = 13 -> NTSEG1 = 12) */
#define UT_CAN_EXPECTED_NTSEG1             ( 12u )
/** Expected FDCAN_NBTP.NTSEG2 for the same test vector (tBS2 = 16 - 1 - tBS1 = 2 -> NTSEG2 = 1) */
#define UT_CAN_EXPECTED_NTSEG2               ( 1u )
/** Expected FDCAN_NBTP.NBRP for the same test vector (prescaler 1 -> NBRP = 0) */
#define UT_CAN_EXPECTED_NBRP                   ( 0u )

/** Bit rate offset used by the mutation check (Hz), 0.2 % of UT_CAN_BITRATE_500K */
#define UT_CAN_BITRATE_DELTA_HZ           ( 1000u )

/** Alternative bit rate used only to change a value already applied (no exact figure needed) */
#define UT_CAN_ALT_BITRATE                 ( 1000000u )

/** CAN FD data phase sample point used by the test vectors: 80 % */
#define UT_CAN_DATA_SAMPLE_POINT_80          ( 800u )

/** Filter test vector: first ID (SFID1 / Id1) */
#define UT_CAN_FILTER_ID1                     ( 0x100u )

/** Filter test vector: second ID / mask (SFID2 / Id2), all eleven bits of the standard ID */
#define UT_CAN_FILTER_ID_MASK                  ( 0x7FFu )

/** Expected encoding of a classic bit mask filter element: SFT field value */
#define UT_CAN_EXPECTED_SFT_MASK                 ( 2u )
/** Expected encoding of a classic bit mask filter element: SFT field shift */
#define UT_CAN_EXPECTED_SFT_SHIFT                  ( 30u )
/** Expected encoding of a "store in Rx FIFO 0" filter element: SFEC field value */
#define UT_CAN_EXPECTED_FEC_FIFO0                    ( 1u )
/** Expected encoding of a filter element: SFEC field shift */
#define UT_CAN_EXPECTED_FEC_SHIFT                      ( 27u )
/** Expected encoding of a filter element: SFID1 field shift */
#define UT_CAN_EXPECTED_SFID1_SHIFT                      ( 16u )

/** Frame test vector: identifier */
#define UT_CAN_FRAME_ID                                    ( 0x123u )
/** Expected encoding of a standard identifier inside the Tx buffer T0 word: bit shift */
#define UT_CAN_EXPECTED_STD_ID_SHIFT                         ( 18u )

/** Error counter test vector: raw FDCAN_ECR mask used to write both counters at once */
#define UT_CAN_ECR_TEST_MASK                                   ( 0xFFFFu )
/** Error counter test vector: receive error counter (REC) value */
#define UT_CAN_ECR_TEST_REC                                      ( 5u )
/** Error counter test vector: bit shift of the REC field inside FDCAN_ECR */
#define UT_CAN_ECR_REC_SHIFT                                       ( 8u )
/** Error counter test vector: transmit error counter (TEC) value */
#define UT_CAN_ECR_TEST_TEC                                          ( 10u )

/** Preset of an output frame counter, must stay unchanged by a refused request */
#define UT_CAN_UNCHANGED_CNT                                   ( 7u )
/** Preset of an output interrupt priority, must stay unchanged by a refused request */
#define UT_CAN_UNCHANGED_PRIO                                  ( 3u )

/** Message text of a test that needs the FDCAN peripheral */
#define UT_CAN_NO_FDCAN_MSG        "FDCAN1 exists on the STM32C092 line only"

/** Count of captured GPIO configurations (standby, TX and RX pin of Can_Init) */
#define UT_CAN_GPIO_CAPTURE_CNT             ( 3u )

/** Index of the captured GPIO configurations in the order of Can_Init (standby, TX, RX) */
#define UT_CAN_GPIO_IDX_STANDBY             ( 0u )
#define UT_CAN_GPIO_IDX_TX                  ( 1u )
#define UT_CAN_GPIO_IDX_RX                  ( 2u )

/** Alternate function of the FDCAN1 pins PB8 / PB9 and PA11 / PA12 (STM32CubeMX database) */
#define UT_CAN_AF_PB8_PB9                   ( GPIO_ALT_FUNC_8 )
#define UT_CAN_AF_PA11_PA12                 ( GPIO_ALT_FUNC_4 )

/** Message RAM element header (RM0490 FDCAN message RAM): T0 / R0 word bits */
#define UT_CAN_RAM_T0_ESI                   ( 0x80000000u )
#define UT_CAN_RAM_T0_XTD                   ( 0x40000000u )
#define UT_CAN_RAM_T0_RTR                   ( 0x20000000u )
#define UT_CAN_RAM_T0_ID_MASK               ( 0x1FFFFFFFu )

/** Message RAM element header: T1 / R1 word bits and fields */
#define UT_CAN_RAM_T1_MM_SHIFT              ( 24u )
#define UT_CAN_RAM_T1_EFC                   ( 0x00800000u )
#define UT_CAN_RAM_T1_FDF                   ( 0x00200000u )
#define UT_CAN_RAM_T1_BRS                   ( 0x00100000u )
#define UT_CAN_RAM_T1_DLC_SHIFT             ( 16u )

/** Word offset of the data words inside a Tx buffer / Rx FIFO element (after T0 / T1) */
#define UT_CAN_RAM_DATA_WORD_OFFSET         ( 2u )

/** Count of data words of an element (64 data bytes) and of data bytes in one word */
#define UT_CAN_RAM_DATA_WORD_CNT            ( 16u )
#define UT_CAN_RAM_WORD_BYTE_CNT            ( 4u )

/** Bit width of one data byte inside a message RAM word */
#define UT_CAN_BYTE_BITS                    ( 8u )

/** Extended filter element (RM0490): EFEC shift (word 0) and EFT shift (word 1) */
#define UT_CAN_RAM_EF_EFEC_SHIFT            ( 29u )
#define UT_CAN_RAM_EF_EFT_SHIFT             ( 30u )

/** Filter element type values (SFT / EFT): range, dual ID, classic mask, disabled */
#define UT_CAN_FT_RANGE                     ( 0u )
#define UT_CAN_FT_DUAL_ID                   ( 1u )
#define UT_CAN_FT_MASK                      ( 2u )
#define UT_CAN_FT_DISABLED                  ( 3u )

/** Filter element configuration values (SFEC / EFEC): FIFO 1, reject, priority */
#define UT_CAN_FEC_FIFO1                    ( 2u )
#define UT_CAN_FEC_REJECT                   ( 3u )
#define UT_CAN_FEC_PRIORITY                 ( 4u )

/** Global filter values of FDCAN_RXGFC.ANFS / ANFE: FIFO 0, FIFO 1, reject */
#define UT_CAN_ANF_FIFO0                    ( 0u )
#define UT_CAN_ANF_FIFO1                    ( 1u )
#define UT_CAN_ANF_REJECT                   ( 2u )

/** Count of standard / extended filters of the filter encoding test */
#define UT_CAN_STD_FILTER_TEST_CNT          ( 3u )
#define UT_CAN_EXT_FILTER_TEST_CNT          ( 4u )

/** Extended identifier test vectors (29 bit) */
#define UT_CAN_EXT_ID                       ( 0x12345678u )
#define UT_CAN_EXT_ID2                      ( 0x1ABCDEF0u )

/** CAN FD data lengths and their DLC codes: 12 byte -> 9, 13 byte -> 10 (16 byte), 64 byte -> 15 */
#define UT_CAN_FD_LEN_12                    ( 12u )
#define UT_CAN_FD_DLC_12                    ( 9u )
#define UT_CAN_FD_LEN_13                    ( 13u )
#define UT_CAN_FD_DLC_16                    ( 10u )
#define UT_CAN_FD_DLC_64                    ( 15u )

/** Message marker and receive timestamp test vectors */
#define UT_CAN_MARKER                       ( 0xA5u )
#define UT_CAN_RX_TIMESTAMP                 ( 0x1234u )

/** First value of the data byte pattern: byte n = UT_CAN_DATA_BASE + n */
#define UT_CAN_DATA_BASE                    ( 0x10u )

/** Tx handles of the second and third request, handle used by the abort / state tests */
#define UT_CAN_TX_HANDLE_2                  ( 1u )
#define UT_CAN_TX_HANDLE_3                  ( 2u )

/** Free level of the Tx FIFO preset by the free count test */
#define UT_CAN_TX_FREE_LEVEL                ( 2u )

/** Fill levels of the Rx FIFOs preset by the Rx tests */
#define UT_CAN_RX0_FILL_LEVEL               ( 2u )
#define UT_CAN_RX1_FILL_LEVEL               ( 1u )

/** Get index of the Rx FIFO element read by the Rx frame test, acknowledge index preset */
#define UT_CAN_RX_GET_INDEX                 ( 2u )
#define UT_CAN_RXFA_PRESET                  ( 0x7u )

/** Interrupt priority test vector */
#define UT_CAN_IRQ_PRIO                     ( 2u )

/** Count of callback calls expected after two Can_Task calls */
#define UT_CAN_TWO_CALLS                    ( 2u )

/* ============================== MACROS ==================================== */

/** Expected standard filter element: filter type, action, SFID1 = UT_CAN_FILTER_ID1, SFID2 = UT_CAN_FILTER_ID_MASK */
#define UT_CAN_STD_FILTER_WORD( ft, fec )   ( ( (uint32_t)(ft)  << UT_CAN_EXPECTED_SFT_SHIFT   ) | \
                                              ( (uint32_t)(fec) << UT_CAN_EXPECTED_FEC_SHIFT   ) | \
                                              ( UT_CAN_FILTER_ID1 << UT_CAN_EXPECTED_SFID1_SHIFT ) | \
                                              UT_CAN_FILTER_ID_MASK )

/** Word offset of the Tx buffer element of a Tx handle */
#define UT_CAN_TX_ELEMENT( handle )         ( CAN_RAM_WORD_OFFSET_TX_BUFFER + \
                                              ( (uint32_t)(handle) * CAN_RAM_ELEMENT_WORD_CNT_FRAME ) )

/* ========================== LOCAL VARIABLES =============================== */

#if defined(FDCAN1)
/** GPIO configurations captured by UtCan_GpioInitStub, count of Gpio_Init calls and their result */
static gpio_Config_t        utCan_GpioConfig[ UT_CAN_GPIO_CAPTURE_CNT ];
static uint32_t             utCan_GpioInitCnt;
static gpio_RequestState_t  utCan_GpioInitResult;

/** Interrupt handler registered at the Nvic by Can_Init() */
static nvic_IsrCallback_t   utCan_IsrHandler;

/** Callback calls and their last arguments */
static uint32_t             utCan_BusStateCnt;
static can_BusState_t       utCan_BusStateLast;
static uint32_t             utCan_ErrorCnt;
static can_LastError_t      utCan_ErrorLast;
static uint32_t             utCan_RxCnt[ CAN_RX_FIFO_CNT ];
static can_FrameCnt_t       utCan_RxFrameCnt[ CAN_RX_FIFO_CNT ];
static uint32_t             utCan_WakeUpCnt;
#endif /* FDCAN1 */

/* ============================ TEST FIXTURE ================================ */

void setUp( void )
{
    TEST_ASSERT_EQUAL( REGMEM_REQUEST_OK, RegMem_Reset() );

#if defined(FDCAN1)
    utCan_GpioInitCnt    = 0u;
    utCan_GpioInitResult = GPIO_REQUEST_OK;
    utCan_IsrHandler     = CAN_NULL_PTR;
    utCan_BusStateCnt    = 0u;
    utCan_BusStateLast   = CAN_BUS_STATE_CNT;
    utCan_ErrorCnt       = 0u;
    utCan_ErrorLast      = CAN_ERROR_CNT;
    utCan_WakeUpCnt      = 0u;

    for( uint32_t fifoIdx = 0u; (uint32_t)CAN_RX_FIFO_CNT > fifoIdx; fifoIdx++ )
    {
        utCan_RxCnt[ fifoIdx ]      = 0u;
        utCan_RxFrameCnt[ fifoIdx ] = 0u;
    }
#endif /* FDCAN1 */
}


void tearDown( void )
{
    /* No mock expectation left pending by design of every test below */
}

/* ============================ HELPER FUNCTIONS ============================== */

#if defined(FDCAN1)
/** Initializes CAN_PERIPH_1 with the default (500 kbit/s classic) configuration, no pins */
static void UtCan_InitNominal( void )
{
    can_Config_t canConfig;

    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Get_DefaultConfig( &canConfig ) );

    UtCan_InitConfig( &canConfig );
}


/**
 * \brief Initializes CAN_PERIPH_1 with the given configuration: kernel clock 8 MHz, the interrupt
 *        handler registered at the Nvic is captured (UtCan_NvicHandlerStub), pins are captured by
 *        UtCan_GpioInitStub when the test installed it.
 */
static void UtCan_InitConfig( const can_Config_t * const canConfig )
{
    rcc_FreqHz_t clkHz = UT_CAN_KERNEL_CLK_8MHZ;

    Rcc_Set_PeriphActive_ExpectAndReturn( canConfig->ClkSource, RCC_REQUEST_OK );
    Rcc_Set_ResetActive_ExpectAnyArgsAndReturn( RCC_REQUEST_OK );
    Rcc_Set_ResetInactive_ExpectAnyArgsAndReturn( RCC_REQUEST_OK );
    Rcc_Get_PeriphClk_ExpectAndReturn( canConfig->ClkSource, CAN_NULL_PTR, RCC_REQUEST_OK );
    Rcc_Get_PeriphClk_IgnoreArg_periphClk();
    Rcc_Get_PeriphClk_ReturnThruPtr_periphClk( &clkHz );
    Nvic_Set_PeriphIrq_Handler_StubWithCallback( UtCan_NvicHandlerStub );
    Nvic_Set_PeriphIrq_Prio_ExpectAnyArgsAndReturn( NVIC_REQUEST_OK );
    Nvic_Set_PeriphIrq_Active_ExpectAnyArgsAndReturn( NVIC_REQUEST_OK );

    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Init( canConfig ) );
}


/** Returns data word wordIdx of the data byte pattern (byte n = UT_CAN_DATA_BASE + n, little endian) */
static uint32_t UtCan_Get_DataWord( uint32_t wordIdx )
{
    uint32_t dataWord = 0u;

    for( uint32_t byteIdx = 0u; UT_CAN_RAM_WORD_BYTE_CNT > byteIdx; byteIdx++ )
    {
        const uint32_t dataByte = UT_CAN_DATA_BASE + ( wordIdx * UT_CAN_RAM_WORD_BYTE_CNT ) + byteIdx;

        dataWord |= ( dataByte << ( byteIdx * UT_CAN_BYTE_BITS ) );
    }

    return ( dataWord );
}


/** Fills all data bytes of a frame with the data byte pattern (byte n = UT_CAN_DATA_BASE + n) */
static void UtCan_Set_DataPattern( can_Frame_t * const frame )
{
    for( uint32_t byteIdx = 0u; CAN_DATA_LEN_FD_MAX > byteIdx; byteIdx++ )
    {
        frame->Data[ byteIdx ] = (uint8_t)( UT_CAN_DATA_BASE + byteIdx );
    }
}


/** Gpio_Init() stub: captures the pin configuration, returns utCan_GpioInitResult */
static gpio_RequestState_t UtCan_GpioInitStub( gpio_Config_t *gpioConfig, int cmockNumCalls )
{
    (void)cmockNumCalls;

    if( UT_CAN_GPIO_CAPTURE_CNT > utCan_GpioInitCnt )
    {
        utCan_GpioConfig[ utCan_GpioInitCnt ] = *gpioConfig;
    }
    else
    {
        /* More calls than captured configurations - only counted */
    }

    utCan_GpioInitCnt++;

    return ( utCan_GpioInitResult );
}


/** Nvic_Set_PeriphIrq_Handler() stub: captures the interrupt handler of FDCAN1 line 0 */
static nvic_RequestState_t UtCan_NvicHandlerStub( nvic_PeriphIrqList_t irqId,
                                                  const nvic_IsrCallback_t irqHandler,
                                                  int cmockNumCalls )
{
    (void)cmockNumCalls;

    TEST_ASSERT_EQUAL( NVIC_PERIPH_IRQ_FDCAN1_IT0, irqId );
    utCan_IsrHandler = irqHandler;

    return ( NVIC_REQUEST_OK );
}


/** Bus state callback: counts the calls, keeps the last state */
static void UtCan_BusStateCallback( can_PeriphId_t periphId, can_BusState_t busState )
{
    TEST_ASSERT_EQUAL( CAN_PERIPH_1, periphId );
    utCan_BusStateCnt++;
    utCan_BusStateLast = busState;
}


/** Error callback: counts the calls, keeps the last error */
static void UtCan_ErrorCallback( can_PeriphId_t periphId, can_LastError_t lastError )
{
    TEST_ASSERT_EQUAL( CAN_PERIPH_1, periphId );
    utCan_ErrorCnt++;
    utCan_ErrorLast = lastError;
}


/** Receive callback: counts the calls per FIFO, keeps the last frame count */
static void UtCan_RxCallback( can_PeriphId_t periphId, can_RxFifoId_t fifoId, can_FrameCnt_t frameCnt )
{
    TEST_ASSERT_EQUAL( CAN_PERIPH_1, periphId );
    TEST_ASSERT_LESS_THAN( CAN_RX_FIFO_CNT, fifoId );
    utCan_RxCnt[ fifoId ]++;
    utCan_RxFrameCnt[ fifoId ] = frameCnt;
}


/** Wake-up callback: counts the calls */
static void UtCan_WakeUpCallback( can_PeriphId_t periphId )
{
    TEST_ASSERT_EQUAL( CAN_PERIPH_1, periphId );
    utCan_WakeUpCnt++;
}
#endif /* FDCAN1 */

/* ========================== MODULE VERSION ================================ */

/**
 * \brief   Can_Get_ModuleVersion() returns the version of the module.
 *
 * \par Expected results
 * - Version is 1.0.0 (also on the device lines without FDCAN).
 */
void Ut_Can_Get_ModuleVersion_Call_ReturnsVersion( void )
{
    can_ModuleVersion_t version = Can_Get_ModuleVersion();

    TEST_ASSERT_EQUAL_UINT8( 1u, version.Major );
    TEST_ASSERT_EQUAL_UINT8( 0u, version.Minor );
    TEST_ASSERT_EQUAL_UINT8( 0u, version.Patch );
}

/* ========================= DEVICE LINES WITHOUT FDCAN ======================== */

/**
 * \brief   Every request function reports the missing peripheral on a device line without FDCAN.
 *
 * \par Expected results
 * - CAN_REQUEST_ERROR is returned by every public function, the output parameters stay unchanged.
 */
void Ut_Can_NoFdcan_RequestFunctions_ReturnError( void )
{
#if !defined(FDCAN1)
    can_Config_t        canConfig;
    can_State_t         canState     = CAN_STATE_CNT;
    can_BitTiming_t     bitTiming    = { 0u };
    can_Mode_t          mode         = CAN_MODE_CNT;
    can_FunctionState_t funcState    = CAN_FUNCTION_ACTIVE;
    can_Frequency_Hz_t  clkFreqHz    = 1u;
    can_Filter_t        filter       = { 0u };
    can_GlobalFilter_t  globalFilter = { 0u };
    can_Frame_t         frame        = { 0u };
    can_TxHandle_t      txHandle     = CAN_TX_HANDLE_INVALID;
    can_RequestState_t  txState      = CAN_REQUEST_OK;
    can_FrameCnt_t      frameCnt     = UT_CAN_UNCHANGED_CNT;
    can_BusState_t      busState     = CAN_BUS_OFF;
    can_ErrorCounters_t errorCnt     = { 0u };
    can_LastError_t     lastError    = CAN_ERROR_NO_CHANGE;
    nvic_IrqPrio_t      irqPrio      = UT_CAN_UNCHANGED_PRIO;

    TEST_ASSERT_EQUAL( CAN_REQUEST_ERROR, Can_Init( &canConfig ) );
    TEST_ASSERT_EQUAL( CAN_REQUEST_ERROR, Can_Deinit( CAN_PERIPH_1 ) );
    TEST_ASSERT_EQUAL( CAN_REQUEST_ERROR, Can_Get_DefaultConfig( &canConfig ) );
    Can_Task();
    TEST_ASSERT_EQUAL( CAN_REQUEST_ERROR, Can_Set_Start( CAN_PERIPH_1 ) );
    TEST_ASSERT_EQUAL( CAN_REQUEST_ERROR, Can_Set_Stop( CAN_PERIPH_1 ) );
    TEST_ASSERT_EQUAL( CAN_REQUEST_ERROR, Can_Get_State( CAN_PERIPH_1, &canState ) );
    TEST_ASSERT_EQUAL( CAN_STATE_CNT, canState );
    TEST_ASSERT_EQUAL( CAN_REQUEST_ERROR, Can_Set_PowerDown( CAN_PERIPH_1 ) );
    TEST_ASSERT_EQUAL( CAN_REQUEST_ERROR, Can_Set_PowerUp( CAN_PERIPH_1 ) );
    TEST_ASSERT_EQUAL( CAN_REQUEST_ERROR, Can_Set_BitTiming( CAN_PERIPH_1, &bitTiming ) );
    TEST_ASSERT_EQUAL( CAN_REQUEST_ERROR, Can_Get_BitTiming( CAN_PERIPH_1, &bitTiming ) );
    TEST_ASSERT_EQUAL( CAN_REQUEST_ERROR, Can_Set_Mode( CAN_PERIPH_1, CAN_MODE_NORMAL ) );
    TEST_ASSERT_EQUAL( CAN_REQUEST_ERROR, Can_Get_Mode( CAN_PERIPH_1, &mode ) );
    TEST_ASSERT_EQUAL( CAN_MODE_CNT, mode );
    TEST_ASSERT_EQUAL( CAN_REQUEST_ERROR, Can_Set_AutoRetransmission( CAN_PERIPH_1, CAN_FUNCTION_ACTIVE ) );
    TEST_ASSERT_EQUAL( CAN_REQUEST_ERROR, Can_Get_AutoRetransmission( CAN_PERIPH_1, &funcState ) );
    TEST_ASSERT_EQUAL( CAN_FUNCTION_ACTIVE, funcState );
    TEST_ASSERT_EQUAL( CAN_REQUEST_ERROR, Can_Get_ClkFrequency( CAN_PERIPH_1, &clkFreqHz ) );
    TEST_ASSERT_EQUAL_UINT32( 1u, clkFreqHz );
    TEST_ASSERT_EQUAL( CAN_REQUEST_ERROR, Can_Set_Filters( CAN_PERIPH_1, &filter, 1u ) );
    TEST_ASSERT_EQUAL( CAN_REQUEST_ERROR, Can_Set_GlobalFilter( CAN_PERIPH_1, &globalFilter ) );
    TEST_ASSERT_EQUAL( CAN_REQUEST_ERROR, Can_Set_TxRequest( CAN_PERIPH_1, &frame, &txHandle ) );
    TEST_ASSERT_EQUAL_UINT8( CAN_TX_HANDLE_INVALID, txHandle );
    TEST_ASSERT_EQUAL( CAN_REQUEST_ERROR, Can_Set_TxAbort( CAN_PERIPH_1, 0u ) );
    TEST_ASSERT_EQUAL( CAN_REQUEST_ERROR, Can_Get_TxState( CAN_PERIPH_1, 0u, &txState ) );
    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, txState );
    TEST_ASSERT_EQUAL( CAN_REQUEST_ERROR, Can_Get_TxFreeCount( CAN_PERIPH_1, &frameCnt ) );
    TEST_ASSERT_EQUAL( CAN_REQUEST_ERROR, Can_Get_RxCount( CAN_PERIPH_1, CAN_RX_FIFO_0, &frameCnt ) );
    TEST_ASSERT_EQUAL_UINT32( UT_CAN_UNCHANGED_CNT, frameCnt );
    TEST_ASSERT_EQUAL( CAN_REQUEST_ERROR, Can_Get_RxFrame( CAN_PERIPH_1, CAN_RX_FIFO_0, &frame ) );
    TEST_ASSERT_EQUAL( CAN_REQUEST_ERROR, Can_Get_BusState( CAN_PERIPH_1, &busState ) );
    TEST_ASSERT_EQUAL( CAN_BUS_OFF, busState );
    TEST_ASSERT_EQUAL( CAN_REQUEST_ERROR, Can_Get_ErrorCounters( CAN_PERIPH_1, &errorCnt ) );
    TEST_ASSERT_EQUAL( CAN_REQUEST_ERROR, Can_Get_LastError( CAN_PERIPH_1, &lastError ) );
    TEST_ASSERT_EQUAL( CAN_ERROR_NO_CHANGE, lastError );
    TEST_ASSERT_EQUAL( CAN_REQUEST_ERROR, Can_Set_BusOffRecovery( CAN_PERIPH_1, CAN_BUS_OFF_RECOVERY_AUTO ) );
    TEST_ASSERT_EQUAL( CAN_REQUEST_ERROR, Can_Set_BusOffRestart( CAN_PERIPH_1 ) );
    TEST_ASSERT_EQUAL( CAN_REQUEST_ERROR, Can_Set_TransceiverState( CAN_PERIPH_1, CAN_FUNCTION_ACTIVE ) );
    TEST_ASSERT_EQUAL( CAN_REQUEST_ERROR, Can_Set_IrqPriority( CAN_PERIPH_1, 1u ) );
    TEST_ASSERT_EQUAL( CAN_REQUEST_ERROR, Can_Get_IrqPriority( CAN_PERIPH_1, &irqPrio ) );
    TEST_ASSERT_EQUAL_UINT8( UT_CAN_UNCHANGED_PRIO, irqPrio );
    TEST_ASSERT_EQUAL( CAN_REQUEST_ERROR, Can_InitTxGpio( CAN_TX_PIN_UNUSED ) );
    TEST_ASSERT_EQUAL( CAN_REQUEST_ERROR, Can_InitRxGpio( CAN_RX_PIN_UNUSED ) );
    TEST_ASSERT_EQUAL( CAN_REQUEST_ERROR, Can_InitStandbyGpio( GPIO_PORT_CNT, GPIO_PIN_ID_CNT ) );
#else
    TEST_IGNORE_MESSAGE( "FDCAN1 exists: the not available behaviour applies to the lines without FDCAN" );
#endif
}

/* ========================= DEFAULT CONFIGURATION =========================== */

/**
 * \brief   Can_Get_DefaultConfig() rejects a null pointer.
 *
 * \par Expected results
 * - CAN_REQUEST_ERROR is returned.
 */
void Ut_Can_Get_DefaultConfig_NullPtr_ReturnsError( void )
{
#if defined(FDCAN1)
    TEST_ASSERT_EQUAL( CAN_REQUEST_ERROR, Can_Get_DefaultConfig( CAN_NULL_PTR ) );
#else
    TEST_IGNORE_MESSAGE( UT_CAN_NO_FDCAN_MSG );
#endif
}


/**
 * \brief   Can_Get_DefaultConfig() fills a safe configuration (no FD, Tx FIFO, automatic
 *          retransmission, automatic bus-off recovery, every pin / callback unused, kernel
 *          clock = APB clock PCLK).
 *
 * \par Expected results
 * - CAN_REQUEST_OK is returned, the fields match the README default behaviour.
 */
void Ut_Can_Get_DefaultConfig_Call_FillsSafeDefaults( void )
{
#if defined(FDCAN1)
    can_Config_t canConfig;

    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Get_DefaultConfig( &canConfig ) );
    TEST_ASSERT_EQUAL( CAN_PERIPH_1, canConfig.PeriphId );
    TEST_ASSERT_EQUAL( RCC_PERIPH_FDCAN1_PCLK, canConfig.ClkSource );
    TEST_ASSERT_EQUAL( CAN_MODE_NORMAL, canConfig.Mode );
    TEST_ASSERT_EQUAL( CAN_FUNCTION_INACTIVE, canConfig.FdEnable );
    TEST_ASSERT_EQUAL( CAN_FUNCTION_ACTIVE, canConfig.AutoRetransmission );
    TEST_ASSERT_EQUAL( CAN_TX_FIFO, canConfig.TxMode );
    TEST_ASSERT_EQUAL( CAN_BUS_OFF_RECOVERY_AUTO, canConfig.BusOffRecovery );
    TEST_ASSERT_EQUAL( CAN_TX_PIN_UNUSED, canConfig.TxPin );
    TEST_ASSERT_EQUAL( CAN_RX_PIN_UNUSED, canConfig.RxPin );
    TEST_ASSERT_EQUAL( GPIO_PORT_CNT, canConfig.StandbyPort );
    TEST_ASSERT_NULL( canConfig.TxCallback );
    TEST_ASSERT_NULL( canConfig.RxCallback );
#else
    TEST_IGNORE_MESSAGE( UT_CAN_NO_FDCAN_MSG );
#endif
}

/* ================================ INIT ====================================== */

/**
 * \brief   Can_Init() rejects a null configuration pointer.
 *
 * \par Expected results
 * - CAN_REQUEST_ERROR is returned, no register and no other module is touched.
 */
void Ut_Can_Init_NullPtr_ReturnsError( void )
{
#if defined(FDCAN1)
    TEST_ASSERT_EQUAL( CAN_REQUEST_ERROR, Can_Init( CAN_NULL_PTR ) );
#else
    TEST_IGNORE_MESSAGE( UT_CAN_NO_FDCAN_MSG );
#endif
}


/**
 * \brief   Can_Init() rejects an invalid instance identification.
 *
 * \par Expected results
 * - CAN_REQUEST_ERROR is returned, no register and no other module is touched.
 */
void Ut_Can_Init_InvalidInstance_ReturnsError( void )
{
#if defined(FDCAN1)
    can_Config_t canConfig;

    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Get_DefaultConfig( &canConfig ) );
    canConfig.PeriphId = CAN_PERIPH_CNT;

    TEST_ASSERT_EQUAL( CAN_REQUEST_ERROR, Can_Init( &canConfig ) );
#else
    TEST_IGNORE_MESSAGE( UT_CAN_NO_FDCAN_MSG );
#endif
}


/**
 * \brief   Can_Init() leaves the instance CAN_STATE_STOPPED on success.
 *
 * \par Expected results
 * - CAN_REQUEST_OK is returned, Can_Get_State() reports CAN_STATE_STOPPED.
 */
void Ut_Can_Init_ValidConfig_LeavesStateStopped( void )
{
#if defined(FDCAN1)
    can_State_t canState = CAN_STATE_CNT;

    UtCan_InitNominal();

    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Get_State( CAN_PERIPH_1, &canState ) );
    TEST_ASSERT_EQUAL( CAN_STATE_STOPPED, canState );
#else
    TEST_IGNORE_MESSAGE( UT_CAN_NO_FDCAN_MSG );
#endif
}


/**
 * \brief   Can_Init() enables the kernel clock source chosen in the configuration and reads
 *          the frequency of the same source (HSI kernel clock instead of the default PCLK).
 *
 * \par Expected results
 * - CAN_REQUEST_OK is returned, the HSIKER identification reaches Rcc for enable and frequency.
 */
void Ut_Can_Init_HsiKerClockSource_UsesChosenSource( void )
{
#if defined(FDCAN1)
    can_Config_t canConfig;
    rcc_FreqHz_t clkHz = UT_CAN_KERNEL_CLK_16MHZ;

    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Get_DefaultConfig( &canConfig ) );
    canConfig.ClkSource = RCC_PERIPH_FDCAN1_HSIKER;

    Rcc_Set_PeriphActive_ExpectAndReturn( RCC_PERIPH_FDCAN1_HSIKER, RCC_REQUEST_OK );
    Rcc_Set_ResetActive_ExpectAnyArgsAndReturn( RCC_REQUEST_OK );
    Rcc_Set_ResetInactive_ExpectAnyArgsAndReturn( RCC_REQUEST_OK );
    Rcc_Get_PeriphClk_ExpectAndReturn( RCC_PERIPH_FDCAN1_HSIKER, CAN_NULL_PTR, RCC_REQUEST_OK );
    Rcc_Get_PeriphClk_IgnoreArg_periphClk();
    Rcc_Get_PeriphClk_ReturnThruPtr_periphClk( &clkHz );
    Nvic_Set_PeriphIrq_Handler_ExpectAnyArgsAndReturn( NVIC_REQUEST_OK );
    Nvic_Set_PeriphIrq_Prio_ExpectAnyArgsAndReturn( NVIC_REQUEST_OK );
    Nvic_Set_PeriphIrq_Active_ExpectAnyArgsAndReturn( NVIC_REQUEST_OK );

    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Init( &canConfig ) );
#else
    TEST_IGNORE_MESSAGE( UT_CAN_NO_FDCAN_MSG );
#endif
}


/**
 * \brief   Can_Init() deinitializes the instance when Rcc_Set_PeriphActive() fails.
 *
 * \par Expected results
 * - CAN_REQUEST_ERROR is returned, Can_Set_Start() on the instance then also fails
 *   (the instance was left uninitialized).
 */
void Ut_Can_Init_RccFailure_DeinitializesInstance( void )
{
#if defined(FDCAN1)
    can_Config_t canConfig;

    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Get_DefaultConfig( &canConfig ) );

    Rcc_Set_PeriphActive_ExpectAndReturn( RCC_PERIPH_FDCAN1_PCLK, RCC_REQUEST_ERROR );
    Rcc_Set_ResetActive_ExpectAnyArgsAndReturn( RCC_REQUEST_OK );
    Rcc_Set_ResetInactive_ExpectAnyArgsAndReturn( RCC_REQUEST_OK );
    Nvic_Set_PeriphIrq_Inactive_ExpectAnyArgsAndReturn( NVIC_REQUEST_OK );
    Rcc_Set_PeriphInactive_ExpectAnyArgsAndReturn( RCC_REQUEST_OK );

    TEST_ASSERT_EQUAL( CAN_REQUEST_ERROR, Can_Init( &canConfig ) );
    TEST_ASSERT_EQUAL( CAN_REQUEST_ERROR, Can_Set_Start( CAN_PERIPH_1 ) );
#else
    TEST_IGNORE_MESSAGE( UT_CAN_NO_FDCAN_MSG );
#endif
}

/* ============================ DEVICE ERRATA ================================== */

/**
 * \brief   Device errata bug AB#2605 (ES0625 2.11.1): the edge filtering during bus integration
 *          (CCCR.EFBI) can desynchronize the reception of an extended frame, so the module
 *          never enables it.
 *
 * \par Expected results
 * - CCCR.EFBI is cleared after Can_Init().
 */
void Ut_Can_Init_ValidConfig_EdgeFilteringStaysOff( void )
{
#if defined(FDCAN1)
    UtCan_InitNominal();

    TEST_ASSERT_EQUAL_UINT32( 0u, Can_Get_RegVal( CAN_PERIPH_1, CAN_REG_CCCR, FDCAN_CCCR_EFBI ) );
#else
    TEST_IGNORE_MESSAGE( UT_CAN_NO_FDCAN_MSG );
#endif
}


/**
 * \brief   Device errata bug AB#2605 (ES0625 2.11.2): two Tx FIFO messages can be sent inverted
 *          when dedicated Tx buffers and a Tx FIFO are used together. The module uses the Tx
 *          buffer elements as one FIFO (or one queue) only, never as dedicated buffers, and
 *          the C0 FDCAN has no register to configure dedicated buffers (no NDTB field).
 *
 * \par Expected results
 * - The Tx FIFO mode bit TXBC.TFQM is cleared (FIFO) for the default configuration and set
 *   (queue) when the queue is requested; two frames get the handles 0 and 1 in the same FIFO.
 */
void Ut_Can_Set_TxRequest_TwoFrames_UseOneTxFifo( void )
{
#if defined(FDCAN1)
    can_Frame_t    frame     = { 0u };
    can_TxHandle_t txHandle0 = CAN_TX_HANDLE_INVALID;
    can_TxHandle_t txHandle1 = CAN_TX_HANDLE_INVALID;

    UtCan_InitNominal();
    TEST_ASSERT_EQUAL_UINT32( 0u, Can_Get_RegVal( CAN_PERIPH_1, CAN_REG_TXBC, FDCAN_TXBC_TFQM ) );
    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Set_Start( CAN_PERIPH_1 ) );

    frame.Id        = UT_CAN_FRAME_ID;
    frame.IdType    = CAN_ID_STANDARD;
    frame.FrameType = CAN_FRAME_DATA;
    frame.Length    = CAN_DATA_LEN_CLASSIC_MAX;

    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Set_TxRequest( CAN_PERIPH_1, &frame, &txHandle0 ) );
    TEST_ASSERT_EQUAL_UINT8( 0u, txHandle0 );

    /* The hardware advances the put index of the FIFO after an accepted request */
    Can_Set_RegVal( CAN_PERIPH_1, CAN_REG_TXFQS, FDCAN_TXFQS_TFQPI, ( 1u << FDCAN_TXFQS_TFQPI_Pos ) );

    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Set_TxRequest( CAN_PERIPH_1, &frame, &txHandle1 ) );
    TEST_ASSERT_EQUAL_UINT8( 1u, txHandle1 );
#else
    TEST_IGNORE_MESSAGE( UT_CAN_NO_FDCAN_MSG );
#endif
}


/**
 * \brief   Can_Init() with the queue Tx mode sets TXBC.TFQM.
 *
 * \par Expected results
 * - CAN_REQUEST_OK is returned, TXBC.TFQM is set.
 */
void Ut_Can_Init_TxQueueMode_SetsTfqm( void )
{
#if defined(FDCAN1)
    can_Config_t canConfig;
    rcc_FreqHz_t clkHz = UT_CAN_KERNEL_CLK_8MHZ;

    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Get_DefaultConfig( &canConfig ) );
    canConfig.TxMode = CAN_TX_QUEUE;

    Rcc_Set_PeriphActive_ExpectAndReturn( RCC_PERIPH_FDCAN1_PCLK, RCC_REQUEST_OK );
    Rcc_Set_ResetActive_ExpectAnyArgsAndReturn( RCC_REQUEST_OK );
    Rcc_Set_ResetInactive_ExpectAnyArgsAndReturn( RCC_REQUEST_OK );
    Rcc_Get_PeriphClk_ExpectAndReturn( RCC_PERIPH_FDCAN1_PCLK, CAN_NULL_PTR, RCC_REQUEST_OK );
    Rcc_Get_PeriphClk_IgnoreArg_periphClk();
    Rcc_Get_PeriphClk_ReturnThruPtr_periphClk( &clkHz );
    Nvic_Set_PeriphIrq_Handler_ExpectAnyArgsAndReturn( NVIC_REQUEST_OK );
    Nvic_Set_PeriphIrq_Prio_ExpectAnyArgsAndReturn( NVIC_REQUEST_OK );
    Nvic_Set_PeriphIrq_Active_ExpectAnyArgsAndReturn( NVIC_REQUEST_OK );

    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Init( &canConfig ) );
    TEST_ASSERT_EQUAL_UINT32( FDCAN_TXBC_TFQM, Can_Get_RegVal( CAN_PERIPH_1, CAN_REG_TXBC, FDCAN_TXBC_TFQM ) );
#else
    TEST_IGNORE_MESSAGE( UT_CAN_NO_FDCAN_MSG );
#endif
}

/* ============================ STATE GATING ================================== */

/**
 * \brief   Can_Set_Start() rejects an uninitialized instance.
 *
 * \par Expected results
 * - CAN_REQUEST_ERROR is returned.
 */
void Ut_Can_Set_Start_NotInitialized_ReturnsError( void )
{
#if defined(FDCAN1)
    TEST_ASSERT_EQUAL( CAN_REQUEST_ERROR, Can_Set_Start( CAN_PERIPH_1 ) );
#else
    TEST_IGNORE_MESSAGE( UT_CAN_NO_FDCAN_MSG );
#endif
}


/**
 * \brief   Can_Set_Start() clears CCCR.INIT and moves the instance to CAN_STATE_STARTED.
 *
 * \par Expected results
 * - CAN_REQUEST_OK is returned, Can_Get_State() reports CAN_STATE_STARTED.
 */
void Ut_Can_Set_Start_Initialized_MovesToStarted( void )
{
#if defined(FDCAN1)
    can_State_t canState = CAN_STATE_CNT;

    UtCan_InitNominal();

    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Set_Start( CAN_PERIPH_1 ) );
    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Get_State( CAN_PERIPH_1, &canState ) );
    TEST_ASSERT_EQUAL( CAN_STATE_STARTED, canState );
#else
    TEST_IGNORE_MESSAGE( UT_CAN_NO_FDCAN_MSG );
#endif
}


/**
 * \brief   Can_Set_BitTiming() is rejected once the instance left CAN_STATE_STOPPED (README rule 2).
 *
 * \par Expected results
 * - CAN_REQUEST_ERROR is returned, the previously applied bit timing is unchanged.
 */
void Ut_Can_Set_BitTiming_InstanceStarted_ReturnsError( void )
{
#if defined(FDCAN1)
    can_BitTiming_t bitTiming;

    UtCan_InitNominal();
    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Set_Start( CAN_PERIPH_1 ) );

    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Get_BitTiming( CAN_PERIPH_1, &bitTiming ) );
    bitTiming.Bitrate = UT_CAN_ALT_BITRATE;

    TEST_ASSERT_EQUAL( CAN_REQUEST_ERROR, Can_Set_BitTiming( CAN_PERIPH_1, &bitTiming ) );
#else
    TEST_IGNORE_MESSAGE( UT_CAN_NO_FDCAN_MSG );
#endif
}


/**
 * \brief   Can_Set_Mode() is rejected once the instance left CAN_STATE_STOPPED (README rule 2).
 *
 * \par Expected results
 * - CAN_REQUEST_ERROR is returned.
 */
void Ut_Can_Set_Mode_InstanceStarted_ReturnsError( void )
{
#if defined(FDCAN1)
    UtCan_InitNominal();
    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Set_Start( CAN_PERIPH_1 ) );

    TEST_ASSERT_EQUAL( CAN_REQUEST_ERROR, Can_Set_Mode( CAN_PERIPH_1, CAN_MODE_MONITORING ) );
#else
    TEST_IGNORE_MESSAGE( UT_CAN_NO_FDCAN_MSG );
#endif
}

/* ============================== BIT TIMING =================================== */

/**
 * \brief   Can_Set_BitTiming() finds the exact nominal timing for 500 kbit/s at an 8 MHz kernel
 *          clock (NBRP=0, totalTq=16 -> exact 500 kbit/s).
 *
 * \par Expected results
 * - CAN_REQUEST_OK is returned, AchievedBitrate is exactly 500000, no deviation.
 */
void Ut_Can_Set_BitTiming_500kAt8MHz_FindsExactMatch( void )
{
#if defined(FDCAN1)
    can_BitTiming_t bitTiming;
    rcc_FreqHz_t      clkHz = UT_CAN_KERNEL_CLK_8MHZ;

    UtCan_InitNominal();

    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Get_BitTiming( CAN_PERIPH_1, &bitTiming ) );
    bitTiming.Bitrate          = UT_CAN_BITRATE_500K;
    bitTiming.SamplePoint      = UT_CAN_SAMPLE_POINT_87_5;
    bitTiming.BitrateTolerance = UT_CAN_TOLERANCE_EXACT;

    Rcc_Get_PeriphClk_ExpectAndReturn( RCC_PERIPH_FDCAN1_PCLK, CAN_NULL_PTR, RCC_REQUEST_OK );
    Rcc_Get_PeriphClk_IgnoreArg_periphClk();
    Rcc_Get_PeriphClk_ReturnThruPtr_periphClk( &clkHz );

    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Set_BitTiming( CAN_PERIPH_1, &bitTiming ) );
    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Get_BitTiming( CAN_PERIPH_1, &bitTiming ) );
    TEST_ASSERT_EQUAL_UINT32( UT_CAN_BITRATE_500K, bitTiming.AchievedBitrate );

    /* RM0490 28.4: functional bit time = SYNC_SEG(1) + (NTSEG1+1) + (NTSEG2+1) = 16 tq, sample
     * point = (1 + NTSEG1+1) / 16 = 87.5 % -> NTSEG1 = 12, NTSEG2 = 1, NBRP = 0 (prescaler 1). */
    TEST_ASSERT_EQUAL_UINT32( UT_CAN_EXPECTED_NTSEG1,
                               Can_Get_RegVal( CAN_PERIPH_1, CAN_REG_NBTP, FDCAN_NBTP_NTSEG1 ) >>
                                   FDCAN_NBTP_NTSEG1_Pos );
    TEST_ASSERT_EQUAL_UINT32( UT_CAN_EXPECTED_NTSEG2,
                               Can_Get_RegVal( CAN_PERIPH_1, CAN_REG_NBTP, FDCAN_NBTP_NTSEG2 ) >>
                                   FDCAN_NBTP_NTSEG2_Pos );
    TEST_ASSERT_EQUAL_UINT32( UT_CAN_EXPECTED_NBRP,
                               Can_Get_RegVal( CAN_PERIPH_1, CAN_REG_NBTP, FDCAN_NBTP_NBRP ) >>
                                   FDCAN_NBTP_NBRP_Pos );
#else
    TEST_IGNORE_MESSAGE( UT_CAN_NO_FDCAN_MSG );
#endif
}


/**
 * \brief   Can_Set_BitTiming() rejects a bit rate the kernel clock cannot reach within the
 *          tolerance (1 Hz target, 0 tolerance, 8 MHz kernel clock).
 *
 * \par Expected results
 * - CAN_REQUEST_ERROR is returned.
 */
void Ut_Can_Set_BitTiming_UnreachableRate_ReturnsError( void )
{
#if defined(FDCAN1)
    can_BitTiming_t bitTiming;
    rcc_FreqHz_t      clkHz = UT_CAN_KERNEL_CLK_8MHZ;

    UtCan_InitNominal();

    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Get_BitTiming( CAN_PERIPH_1, &bitTiming ) );
    bitTiming.Bitrate          = 1u;
    bitTiming.SamplePoint      = UT_CAN_SAMPLE_POINT_87_5;
    bitTiming.BitrateTolerance = UT_CAN_TOLERANCE_EXACT;

    Rcc_Get_PeriphClk_ExpectAndReturn( RCC_PERIPH_FDCAN1_PCLK, CAN_NULL_PTR, RCC_REQUEST_OK );
    Rcc_Get_PeriphClk_IgnoreArg_periphClk();
    Rcc_Get_PeriphClk_ReturnThruPtr_periphClk( &clkHz );

    TEST_ASSERT_EQUAL( CAN_REQUEST_ERROR, Can_Set_BitTiming( CAN_PERIPH_1, &bitTiming ) );
#else
    TEST_IGNORE_MESSAGE( UT_CAN_NO_FDCAN_MSG );
#endif
}


/**
 * \brief   Can_Set_BitTiming() also searches the CAN FD data phase (2 Mbit/s at 16 MHz) once
 *          FdEnable is active.
 *
 * \par Expected results
 * - CAN_REQUEST_OK is returned, AchievedDataBitrate is exactly 2000000.
 */
void Ut_Can_Set_BitTiming_FdDataPhase_FindsExactMatch( void )
{
#if defined(FDCAN1)
    can_Config_t   canConfig;
    can_BitTiming_t bitTiming;
    rcc_FreqHz_t      clkHz = UT_CAN_KERNEL_CLK_16MHZ;

    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Get_DefaultConfig( &canConfig ) );
    canConfig.FdEnable = CAN_FUNCTION_ACTIVE;

    Rcc_Set_PeriphActive_ExpectAndReturn( RCC_PERIPH_FDCAN1_PCLK, RCC_REQUEST_OK );
    Rcc_Set_ResetActive_ExpectAnyArgsAndReturn( RCC_REQUEST_OK );
    Rcc_Set_ResetInactive_ExpectAnyArgsAndReturn( RCC_REQUEST_OK );
    Rcc_Get_PeriphClk_ExpectAndReturn( RCC_PERIPH_FDCAN1_PCLK, CAN_NULL_PTR, RCC_REQUEST_OK );
    Rcc_Get_PeriphClk_IgnoreArg_periphClk();
    Rcc_Get_PeriphClk_ReturnThruPtr_periphClk( &clkHz );
    Nvic_Set_PeriphIrq_Handler_ExpectAnyArgsAndReturn( NVIC_REQUEST_OK );
    Nvic_Set_PeriphIrq_Prio_ExpectAnyArgsAndReturn( NVIC_REQUEST_OK );
    Nvic_Set_PeriphIrq_Active_ExpectAnyArgsAndReturn( NVIC_REQUEST_OK );

    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Init( &canConfig ) );

    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Get_BitTiming( CAN_PERIPH_1, &bitTiming ) );
    bitTiming.DataBitrate     = UT_CAN_DATA_BITRATE_2M;
    bitTiming.DataSamplePoint = UT_CAN_DATA_SAMPLE_POINT_80;

    Rcc_Get_PeriphClk_ExpectAndReturn( RCC_PERIPH_FDCAN1_PCLK, CAN_NULL_PTR, RCC_REQUEST_OK );
    Rcc_Get_PeriphClk_IgnoreArg_periphClk();
    Rcc_Get_PeriphClk_ReturnThruPtr_periphClk( &clkHz );

    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Set_BitTiming( CAN_PERIPH_1, &bitTiming ) );
    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Get_BitTiming( CAN_PERIPH_1, &bitTiming ) );
    TEST_ASSERT_EQUAL_UINT32( UT_CAN_DATA_BITRATE_2M, bitTiming.AchievedDataBitrate );
#else
    TEST_IGNORE_MESSAGE( UT_CAN_NO_FDCAN_MSG );
#endif
}

/* ================================ FILTERS ===================================== */

/**
 * \brief   Can_Set_Filters() rejects a list with more standard filter elements than the fixed
 *          message RAM capacity (CAN_STD_FILTER_ELEMENT_CNT = 28) - nothing is half-applied.
 *
 * \par Expected results
 * - CAN_REQUEST_ERROR is returned.
 */
void Ut_Can_Set_Filters_TooManyStandard_ReturnsError( void )
{
#if defined(FDCAN1)
    can_Filter_t filters[ CAN_STD_FILTER_ELEMENT_CNT + 1u ];

    UtCan_InitNominal();

    for( uint8_t idx = 0u; ( CAN_STD_FILTER_ELEMENT_CNT + 1u ) > idx; idx++ )
    {
        filters[ idx ].Type   = CAN_FILTER_MASK;
        filters[ idx ].IdType = CAN_ID_STANDARD;
        filters[ idx ].Id1    = UT_CAN_FILTER_ID1;
        filters[ idx ].Id2    = UT_CAN_FILTER_ID_MASK;
        filters[ idx ].Action = CAN_FILTER_TO_RX_FIFO_0;
    }

    TEST_ASSERT_EQUAL( CAN_REQUEST_ERROR,
                       Can_Set_Filters( CAN_PERIPH_1,
                                        filters,
                                        (can_FilterCnt_t)( CAN_STD_FILTER_ELEMENT_CNT + 1u ) ) );
#else
    TEST_IGNORE_MESSAGE( UT_CAN_NO_FDCAN_MSG );
#endif
}


/**
 * \brief   Can_Set_Filters() writes a standard mask filter element to the message RAM
 *          (SFT = classic mask, SFEC = store to FIFO 0, SFID1 / SFID2 as given).
 *
 * \par Expected results
 * - CAN_REQUEST_OK is returned, the FLSSA[0] word of the message RAM matches the expected layout.
 */
void Ut_Can_Set_Filters_OneMaskFilter_WritesMessageRam( void )
{
#if defined(FDCAN1)
    can_Filter_t filters[ 1 ];
    uint32_t       expectedWord = 0u;
    uint32_t        actualWord   = 0u;

    UtCan_InitNominal();

    filters[ 0 ].Type   = CAN_FILTER_MASK;
    filters[ 0 ].IdType = CAN_ID_STANDARD;
    filters[ 0 ].Id1    = UT_CAN_FILTER_ID1;
    filters[ 0 ].Id2    = UT_CAN_FILTER_ID_MASK;
    filters[ 0 ].Action = CAN_FILTER_TO_RX_FIFO_0;

    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Set_Filters( CAN_PERIPH_1, filters, 1u ) );

    expectedWord = ( UT_CAN_EXPECTED_SFT_MASK  << UT_CAN_EXPECTED_SFT_SHIFT   ) |
                   ( UT_CAN_EXPECTED_FEC_FIFO0 << UT_CAN_EXPECTED_FEC_SHIFT   ) |
                   ( UT_CAN_FILTER_ID1         << UT_CAN_EXPECTED_SFID1_SHIFT ) |
                     UT_CAN_FILTER_ID_MASK;
    actualWord   = Can_Ram_Get_Word( CAN_PERIPH_1, CAN_RAM_WORD_OFFSET_STD_FILTER );

    TEST_ASSERT_EQUAL_HEX32( expectedWord, actualWord );
#else
    TEST_IGNORE_MESSAGE( UT_CAN_NO_FDCAN_MSG );
#endif
}

/* ============================== TRANSMISSION =================================== */

/**
 * \brief   Can_Set_TxRequest() rejects a CAN FD frame on an instance not FD-enabled.
 *
 * \par Expected results
 * - CAN_REQUEST_ERROR is returned, no Tx buffer is taken.
 */
void Ut_Can_Set_TxRequest_FdFrameNotFdEnabled_ReturnsError( void )
{
#if defined(FDCAN1)
    can_Frame_t    frame    = { 0u };
    can_TxHandle_t txHandle = CAN_TX_HANDLE_INVALID;

    UtCan_InitNominal();
    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Set_Start( CAN_PERIPH_1 ) );

    frame.Id       = UT_CAN_FRAME_ID;
    frame.IdType   = CAN_ID_STANDARD;
    frame.FrameType = CAN_FRAME_DATA;
    frame.FdFrame   = CAN_FLAG_ACTIVE;
    frame.Length    = CAN_DATA_LEN_CLASSIC_MAX;

    TEST_ASSERT_EQUAL( CAN_REQUEST_ERROR, Can_Set_TxRequest( CAN_PERIPH_1, &frame, &txHandle ) );
#else
    TEST_IGNORE_MESSAGE( UT_CAN_NO_FDCAN_MSG );
#endif
}


/**
 * \brief   Can_Set_TxRequest() rejects a request while the instance is not CAN_STATE_STARTED.
 *
 * \par Expected results
 * - CAN_REQUEST_ERROR is returned.
 */
void Ut_Can_Set_TxRequest_InstanceStopped_ReturnsError( void )
{
#if defined(FDCAN1)
    can_Frame_t    frame    = { 0u };
    can_TxHandle_t txHandle = CAN_TX_HANDLE_INVALID;

    UtCan_InitNominal();

    frame.Id        = UT_CAN_FRAME_ID;
    frame.IdType    = CAN_ID_STANDARD;
    frame.FrameType = CAN_FRAME_DATA;
    frame.Length    = CAN_DATA_LEN_CLASSIC_MAX;

    TEST_ASSERT_EQUAL( CAN_REQUEST_ERROR, Can_Set_TxRequest( CAN_PERIPH_1, &frame, &txHandle ) );
#else
    TEST_IGNORE_MESSAGE( UT_CAN_NO_FDCAN_MSG );
#endif
}


/**
 * \brief   Can_Set_TxRequest() writes a classic data frame to Tx buffer 0 and sets TXBAR[0].
 *
 * \par Expected results
 * - CAN_REQUEST_OK is returned, txHandle is 0, the T0 word of the message RAM matches the frame.
 */
void Ut_Can_Set_TxRequest_ClassicDataFrame_WritesTxBuffer0( void )
{
#if defined(FDCAN1)
    can_Frame_t    frame    = { 0u };
    can_TxHandle_t txHandle = CAN_TX_HANDLE_INVALID;
    uint32_t          t0Word  = 0u;

    UtCan_InitNominal();
    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Set_Start( CAN_PERIPH_1 ) );

    frame.Id        = UT_CAN_FRAME_ID;
    frame.IdType    = CAN_ID_STANDARD;
    frame.FrameType = CAN_FRAME_DATA;
    frame.Length    = CAN_DATA_LEN_CLASSIC_MAX;

    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Set_TxRequest( CAN_PERIPH_1, &frame, &txHandle ) );
    TEST_ASSERT_EQUAL_UINT8( 0u, txHandle );

    t0Word = Can_Ram_Get_Word( CAN_PERIPH_1, CAN_RAM_WORD_OFFSET_TX_BUFFER );
    TEST_ASSERT_EQUAL_HEX32( ( UT_CAN_FRAME_ID << UT_CAN_EXPECTED_STD_ID_SHIFT ), t0Word );
    TEST_ASSERT_EQUAL_UINT32( 1u, Can_Get_RegVal( CAN_PERIPH_1, CAN_REG_TXBAR, 1u ) );
#else
    TEST_IGNORE_MESSAGE( UT_CAN_NO_FDCAN_MSG );
#endif
}

/* =============================== BUS STATE ====================================== */

/**
 * \brief   Can_Get_BusState() derives CAN_BUS_OFF from FDCAN_PSR.BO.
 *
 * \par Expected results
 * - CAN_BUS_OFF is reported.
 */
void Ut_Can_Get_BusState_PsrBoSet_ReturnsBusOff( void )
{
#if defined(FDCAN1)
    can_BusState_t busState = CAN_BUS_ACTIVE;

    UtCan_InitNominal();
    Can_Set_RegBit( CAN_PERIPH_1, CAN_REG_PSR, FDCAN_PSR_BO );

    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Get_BusState( CAN_PERIPH_1, &busState ) );
    TEST_ASSERT_EQUAL( CAN_BUS_OFF, busState );
#else
    TEST_IGNORE_MESSAGE( UT_CAN_NO_FDCAN_MSG );
#endif
}


/**
 * \brief   Can_Get_BusState() reports CAN_BUS_ACTIVE when no PSR flag is set.
 *
 * \par Expected results
 * - CAN_BUS_ACTIVE is reported.
 */
void Ut_Can_Get_BusState_NoPsrFlag_ReturnsActive( void )
{
#if defined(FDCAN1)
    can_BusState_t busState = CAN_BUS_OFF;

    UtCan_InitNominal();

    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Get_BusState( CAN_PERIPH_1, &busState ) );
    TEST_ASSERT_EQUAL( CAN_BUS_ACTIVE, busState );
#else
    TEST_IGNORE_MESSAGE( UT_CAN_NO_FDCAN_MSG );
#endif
}


/**
 * \brief   Can_Get_ErrorCounters() reads the TEC / REC fields of FDCAN_ECR.
 *
 * \par Expected results
 * - TxErrorCnt and RxErrorCnt match the raw register value.
 */
void Ut_Can_Get_ErrorCounters_EcrValue_ReportsCounters( void )
{
#if defined(FDCAN1)
    can_ErrorCounters_t errorCounters = { 0u };

    UtCan_InitNominal();
    Can_Set_RegVal( CAN_PERIPH_1,
                    CAN_REG_ECR,
                    UT_CAN_ECR_TEST_MASK,
                    ( UT_CAN_ECR_TEST_REC << UT_CAN_ECR_REC_SHIFT ) | UT_CAN_ECR_TEST_TEC );

    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Get_ErrorCounters( CAN_PERIPH_1, &errorCounters ) );
    TEST_ASSERT_EQUAL_UINT8( UT_CAN_ECR_TEST_TEC, errorCounters.TxErrorCnt );
    TEST_ASSERT_EQUAL_UINT8( UT_CAN_ECR_TEST_REC, errorCounters.RxErrorCnt );
#else
    TEST_IGNORE_MESSAGE( UT_CAN_NO_FDCAN_MSG );
#endif
}

/* ============================= BUS-OFF RECOVERY ================================== */

/**
 * \brief   Can_Task() clears CCCR.INIT by itself when the bus-off recovery mode is
 *          CAN_BUS_OFF_RECOVERY_AUTO and the bus is off (README rule 5).
 *
 * \par Expected results
 * - CCCR.INIT is cleared after Can_Task().
 */
void Ut_Can_Task_BusOffAutoRecovery_ClearsInit( void )
{
#if defined(FDCAN1)
    UtCan_InitNominal();
    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Set_Start( CAN_PERIPH_1 ) );

    Can_Set_RegBit( CAN_PERIPH_1, CAN_REG_PSR, FDCAN_PSR_BO );
    Can_Set_RegBit( CAN_PERIPH_1, CAN_REG_CCCR, FDCAN_CCCR_INIT );

    Can_Task();

    TEST_ASSERT_EQUAL_UINT32( 0u, Can_Get_RegVal( CAN_PERIPH_1, CAN_REG_CCCR, FDCAN_CCCR_INIT ) );
#else
    TEST_IGNORE_MESSAGE( UT_CAN_NO_FDCAN_MSG );
#endif
}


/**
 * \brief   Can_Task() leaves CCCR.INIT set when the bus-off recovery mode is
 *          CAN_BUS_OFF_RECOVERY_MANUAL (README rule 5: waits for Can_Set_BusOffRestart).
 *
 * \par Expected results
 * - CCCR.INIT stays set after Can_Task(), Can_Set_BusOffRestart() then clears it.
 */
void Ut_Can_Task_BusOffManualRecovery_WaitsForRestart( void )
{
#if defined(FDCAN1)
    UtCan_InitNominal();
    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Set_Start( CAN_PERIPH_1 ) );
    TEST_ASSERT_EQUAL( CAN_REQUEST_OK,
                        Can_Set_BusOffRecovery( CAN_PERIPH_1, CAN_BUS_OFF_RECOVERY_MANUAL ) );

    Can_Set_RegBit( CAN_PERIPH_1, CAN_REG_PSR, FDCAN_PSR_BO );
    Can_Set_RegBit( CAN_PERIPH_1, CAN_REG_CCCR, FDCAN_CCCR_INIT );

    Can_Task();
    TEST_ASSERT_EQUAL_UINT32( FDCAN_CCCR_INIT, Can_Get_RegVal( CAN_PERIPH_1, CAN_REG_CCCR, FDCAN_CCCR_INIT ) );

    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Set_BusOffRestart( CAN_PERIPH_1 ) );
    TEST_ASSERT_EQUAL_UINT32( 0u, Can_Get_RegVal( CAN_PERIPH_1, CAN_REG_CCCR, FDCAN_CCCR_INIT ) );
#else
    TEST_IGNORE_MESSAGE( UT_CAN_NO_FDCAN_MSG );
#endif
}

/* ======================== BIT TIMING TOLERANCE ================================ */

/**
 * \brief   Can_Set_BitTiming() respects the tolerance boundary: a wrong (too large) tolerance value
 *          would make Ut_Can_Set_BitTiming_UnreachableRate_ReturnsError() pass even though the
 *          hardware cannot reach the target - a 0 tolerance is exact-match-only: a target 0.2 %
 *          away from a reachable rate is rejected with the tolerance 0 and accepted as soon as the
 *          tolerance is widened to 0.5 %.
 *
 * \par Expected results
 * - CAN_REQUEST_ERROR with 0 tolerance, CAN_REQUEST_OK once the tolerance covers the deviation.
 */
void Ut_Can_Set_BitTiming_ToleranceBoundary_Respected( void )
{
#if defined(FDCAN1)
    can_BitTiming_t bitTiming;
    rcc_FreqHz_t      clkHz = UT_CAN_KERNEL_CLK_8MHZ;

    UtCan_InitNominal();

    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Get_BitTiming( CAN_PERIPH_1, &bitTiming ) );
    bitTiming.Bitrate          = UT_CAN_BITRATE_500K + UT_CAN_BITRATE_DELTA_HZ; /* 0.2 % away from the match */
    bitTiming.SamplePoint      = UT_CAN_SAMPLE_POINT_87_5;
    bitTiming.BitrateTolerance = UT_CAN_TOLERANCE_EXACT;

    Rcc_Get_PeriphClk_ExpectAndReturn( RCC_PERIPH_FDCAN1_PCLK, CAN_NULL_PTR, RCC_REQUEST_OK );
    Rcc_Get_PeriphClk_IgnoreArg_periphClk();
    Rcc_Get_PeriphClk_ReturnThruPtr_periphClk( &clkHz );
    TEST_ASSERT_EQUAL( CAN_REQUEST_ERROR, Can_Set_BitTiming( CAN_PERIPH_1, &bitTiming ) );

    bitTiming.BitrateTolerance = UT_CAN_TOLERANCE_WIDE; /* 0.5 %, covers the 0.2 % deviation */

    Rcc_Get_PeriphClk_ExpectAndReturn( RCC_PERIPH_FDCAN1_PCLK, CAN_NULL_PTR, RCC_REQUEST_OK );
    Rcc_Get_PeriphClk_IgnoreArg_periphClk();
    Rcc_Get_PeriphClk_ReturnThruPtr_periphClk( &clkHz );
    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Set_BitTiming( CAN_PERIPH_1, &bitTiming ) );
#else
    TEST_IGNORE_MESSAGE( UT_CAN_NO_FDCAN_MSG );
#endif
}

/* ============================ STOP / POWER DOWN ================================ */

/**
 * \brief   Can_Set_Stop() takes a started instance off the bus and rejects an uninitialized instance.
 *
 * \details
 * 1. Can_Set_Stop() before Can_Init().
 * 2. Can_Init(), Can_Set_Start(), Can_Set_Stop().
 *
 * \par Expected results
 * 1. CAN_REQUEST_ERROR.
 * 2. CAN_REQUEST_OK, CCCR.INIT and CCCR.CCE set, Can_Get_State() reports CAN_STATE_STOPPED.
 */
void Ut_Can_Set_Stop_StartedInstance_MovesToStopped( void )
{
#if defined(FDCAN1)
    can_State_t canState = CAN_STATE_CNT;

    TEST_ASSERT_EQUAL( CAN_REQUEST_ERROR, Can_Set_Stop( CAN_PERIPH_1 ) );

    UtCan_InitNominal();
    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Set_Start( CAN_PERIPH_1 ) );

    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Set_Stop( CAN_PERIPH_1 ) );
    TEST_ASSERT_EQUAL_HEX32( FDCAN_CCCR_INIT | FDCAN_CCCR_CCE,
                             Can_Get_RegVal( CAN_PERIPH_1, CAN_REG_CCCR, FDCAN_CCCR_INIT | FDCAN_CCCR_CCE ) );
    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Get_State( CAN_PERIPH_1, &canState ) );
    TEST_ASSERT_EQUAL( CAN_STATE_STOPPED, canState );
#else
    TEST_IGNORE_MESSAGE( UT_CAN_NO_FDCAN_MSG );
#endif
}


/**
 * \brief   Can_Set_PowerDown() / Can_Set_PowerUp() run the clock stop handshake (CSR / CSA).
 *
 * \details Initializes the instance with a wake-up callback, then:
 * 1. CSA is set (hardware acknowledge), Can_Set_PowerDown().
 * 2. CSA is cleared (hardware releases the acknowledge), Can_Set_PowerUp().
 *
 * \par Expected results
 * 1. CAN_REQUEST_OK, CCCR.CSR set, state CAN_STATE_SLEEP.
 * 2. CAN_REQUEST_OK, CCCR.CSR cleared, state CAN_STATE_STOPPED, wake-up callback called once.
 */
void Ut_Can_Set_PowerDown_CsaAcknowledged_SleepThenWakeUp( void )
{
#if defined(FDCAN1)
    can_Config_t canConfig;
    can_State_t  canState = CAN_STATE_CNT;

    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Get_DefaultConfig( &canConfig ) );
    canConfig.WakeUpCallback = UtCan_WakeUpCallback;
    UtCan_InitConfig( &canConfig );

    Can_Set_RegBit( CAN_PERIPH_1, CAN_REG_CCCR, FDCAN_CCCR_CSA );
    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Set_PowerDown( CAN_PERIPH_1 ) );
    TEST_ASSERT_EQUAL_HEX32( FDCAN_CCCR_CSR, Can_Get_RegVal( CAN_PERIPH_1, CAN_REG_CCCR, FDCAN_CCCR_CSR ) );
    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Get_State( CAN_PERIPH_1, &canState ) );
    TEST_ASSERT_EQUAL( CAN_STATE_SLEEP, canState );

    Can_Reset_RegBit( CAN_PERIPH_1, CAN_REG_CCCR, FDCAN_CCCR_CSA );
    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Set_PowerUp( CAN_PERIPH_1 ) );
    TEST_ASSERT_EQUAL_HEX32( 0u, Can_Get_RegVal( CAN_PERIPH_1, CAN_REG_CCCR, FDCAN_CCCR_CSR ) );
    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Get_State( CAN_PERIPH_1, &canState ) );
    TEST_ASSERT_EQUAL( CAN_STATE_STOPPED, canState );
    TEST_ASSERT_EQUAL_UINT32( 1u, utCan_WakeUpCnt );
#else
    TEST_IGNORE_MESSAGE( UT_CAN_NO_FDCAN_MSG );
#endif
}


/**
 * \brief   Can_Set_PowerDown() / Can_Set_PowerUp() report a missing hardware handshake.
 *
 * \details
 * 1. Both functions before Can_Init().
 * 2. Can_Init() (no wake-up callback), Can_Set_PowerDown() while CSA stays cleared.
 * 3. CSA set and kept, Can_Set_PowerUp().
 * 4. CSA cleared, Can_Set_PowerUp().
 *
 * \par Expected results
 * 1. CAN_REQUEST_ERROR.
 * 2. - 3. CAN_REQUEST_ERROR after the timeout, state stays CAN_STATE_STOPPED.
 * 4. CAN_REQUEST_OK, state CAN_STATE_STOPPED (no wake-up callback configured).
 */
void Ut_Can_Set_PowerDown_NoAcknowledge_ReturnsError( void )
{
#if defined(FDCAN1)
    can_State_t canState = CAN_STATE_CNT;

    TEST_ASSERT_EQUAL( CAN_REQUEST_ERROR, Can_Set_PowerDown( CAN_PERIPH_1 ) );
    TEST_ASSERT_EQUAL( CAN_REQUEST_ERROR, Can_Set_PowerUp( CAN_PERIPH_1 ) );

    UtCan_InitNominal();

    TEST_ASSERT_EQUAL( CAN_REQUEST_ERROR, Can_Set_PowerDown( CAN_PERIPH_1 ) );
    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Get_State( CAN_PERIPH_1, &canState ) );
    TEST_ASSERT_EQUAL( CAN_STATE_STOPPED, canState );

    Can_Set_RegBit( CAN_PERIPH_1, CAN_REG_CCCR, FDCAN_CCCR_CSA );
    TEST_ASSERT_EQUAL( CAN_REQUEST_ERROR, Can_Set_PowerUp( CAN_PERIPH_1 ) );
    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Get_State( CAN_PERIPH_1, &canState ) );
    TEST_ASSERT_EQUAL( CAN_STATE_STOPPED, canState );

    Can_Reset_RegBit( CAN_PERIPH_1, CAN_REG_CCCR, FDCAN_CCCR_CSA );
    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Set_PowerUp( CAN_PERIPH_1 ) );
    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Get_State( CAN_PERIPH_1, &canState ) );
    TEST_ASSERT_EQUAL( CAN_STATE_STOPPED, canState );
#else
    TEST_IGNORE_MESSAGE( UT_CAN_NO_FDCAN_MSG );
#endif
}

/* ========================= MODE / RETRANSMISSION / CLOCK ======================= */

/**
 * \brief   Can_Set_Mode() writes the control bits of every operating mode, Can_Get_Mode() reads it back.
 *
 * \details Initializes the instance and sets restricted, monitoring, internal loop-back, external
 *          loop-back and normal mode one after another, then an invalid mode and invalid read-backs.
 *
 * \par Expected results
 * - CCCR.ASM / MON / TEST and TEST.LBCK as required by the mode (RM0490 FDCAN operating modes),
 *   the read-back mode equals the set one.
 * - CAN_MODE_CNT, a null pointer and an invalid instance: CAN_REQUEST_ERROR.
 */
void Ut_Can_Set_Mode_EachMode_SetsControlBits( void )
{
#if defined(FDCAN1)
    static const can_Mode_t modeLut[ CAN_MODE_CNT ] =
    {
        CAN_MODE_RESTRICTED, CAN_MODE_MONITORING, CAN_MODE_LOOPBACK_INTERNAL,
        CAN_MODE_LOOPBACK_EXTERNAL, CAN_MODE_NORMAL
    };
    static const uint32_t cccrLut[ CAN_MODE_CNT ] =
    {
        FDCAN_CCCR_ASM, FDCAN_CCCR_MON, FDCAN_CCCR_TEST | FDCAN_CCCR_MON, FDCAN_CCCR_TEST, 0u
    };
    static const uint32_t lbckLut[ CAN_MODE_CNT ] =
    {
        0u, 0u, FDCAN_TEST_LBCK, FDCAN_TEST_LBCK, 0u
    };
    can_Mode_t mode = CAN_MODE_CNT;

    UtCan_InitNominal();

    for( uint32_t modeIdx = 0u; (uint32_t)CAN_MODE_CNT > modeIdx; modeIdx++ )
    {
        TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Set_Mode( CAN_PERIPH_1, modeLut[ modeIdx ] ) );
        TEST_ASSERT_EQUAL_HEX32( cccrLut[ modeIdx ],
                                 Can_Get_RegVal( CAN_PERIPH_1,
                                                 CAN_REG_CCCR,
                                                 FDCAN_CCCR_ASM | FDCAN_CCCR_MON | FDCAN_CCCR_TEST ) );
        TEST_ASSERT_EQUAL_HEX32( lbckLut[ modeIdx ], Can_Get_RegVal( CAN_PERIPH_1, CAN_REG_TEST, FDCAN_TEST_LBCK ) );
        TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Get_Mode( CAN_PERIPH_1, &mode ) );
        TEST_ASSERT_EQUAL( modeLut[ modeIdx ], mode );
    }

    TEST_ASSERT_EQUAL( CAN_REQUEST_ERROR, Can_Set_Mode( CAN_PERIPH_1, CAN_MODE_CNT ) );
    TEST_ASSERT_EQUAL( CAN_REQUEST_ERROR, Can_Get_Mode( CAN_PERIPH_1, CAN_NULL_PTR ) );
    TEST_ASSERT_EQUAL( CAN_REQUEST_ERROR, Can_Get_Mode( CAN_PERIPH_CNT, &mode ) );
#else
    TEST_IGNORE_MESSAGE( UT_CAN_NO_FDCAN_MSG );
#endif
}


/**
 * \brief   Can_Set_AutoRetransmission() toggles CCCR.DAR, Can_Get_AutoRetransmission() reads it back.
 *
 * \details Initializes the instance (default: retransmission active), disables and enables the
 *          automatic retransmission.
 *
 * \par Expected results
 * - After the initialization CCCR.DAR is cleared.
 * - Inactive: CCCR.DAR set, read back CAN_FUNCTION_INACTIVE; active: CCCR.DAR cleared, read back
 *   CAN_FUNCTION_ACTIVE.
 */
void Ut_Can_Set_AutoRetransmission_InactiveThenActive_TogglesDar( void )
{
#if defined(FDCAN1)
    can_FunctionState_t funcState = CAN_FUNCTION_ACTIVE;

    UtCan_InitNominal();
    TEST_ASSERT_EQUAL_HEX32( 0u, Can_Get_RegVal( CAN_PERIPH_1, CAN_REG_CCCR, FDCAN_CCCR_DAR ) );

    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Set_AutoRetransmission( CAN_PERIPH_1, CAN_FUNCTION_INACTIVE ) );
    TEST_ASSERT_EQUAL_HEX32( FDCAN_CCCR_DAR, Can_Get_RegVal( CAN_PERIPH_1, CAN_REG_CCCR, FDCAN_CCCR_DAR ) );
    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Get_AutoRetransmission( CAN_PERIPH_1, &funcState ) );
    TEST_ASSERT_EQUAL( CAN_FUNCTION_INACTIVE, funcState );

    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Set_AutoRetransmission( CAN_PERIPH_1, CAN_FUNCTION_ACTIVE ) );
    TEST_ASSERT_EQUAL_HEX32( 0u, Can_Get_RegVal( CAN_PERIPH_1, CAN_REG_CCCR, FDCAN_CCCR_DAR ) );
    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Get_AutoRetransmission( CAN_PERIPH_1, &funcState ) );
    TEST_ASSERT_EQUAL( CAN_FUNCTION_ACTIVE, funcState );
#else
    TEST_IGNORE_MESSAGE( UT_CAN_NO_FDCAN_MSG );
#endif
}


/**
 * \brief   Can_Get_ClkFrequency() reports the kernel clock frequency of the configured source.
 *
 * \details
 * 1. Rcc reports 16 MHz for the PCLK kernel clock.
 * 2. Rcc reports an error.
 * 3. Null pointer.
 *
 * \par Expected results
 * 1. CAN_REQUEST_OK, 16 MHz reported.
 * 2. CAN_REQUEST_ERROR, 0 Hz reported.
 * 3. CAN_REQUEST_ERROR.
 */
void Ut_Can_Get_ClkFrequency_RccResult_ReportedOrZero( void )
{
#if defined(FDCAN1)
    rcc_FreqHz_t       clkHz     = UT_CAN_KERNEL_CLK_16MHZ;
    can_Frequency_Hz_t clkFreqHz = 0u;

    UtCan_InitNominal();

    Rcc_Get_PeriphClk_ExpectAndReturn( RCC_PERIPH_FDCAN1_PCLK, CAN_NULL_PTR, RCC_REQUEST_OK );
    Rcc_Get_PeriphClk_IgnoreArg_periphClk();
    Rcc_Get_PeriphClk_ReturnThruPtr_periphClk( &clkHz );
    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Get_ClkFrequency( CAN_PERIPH_1, &clkFreqHz ) );
    TEST_ASSERT_EQUAL_UINT32( UT_CAN_KERNEL_CLK_16MHZ, clkFreqHz );

    Rcc_Get_PeriphClk_ExpectAndReturn( RCC_PERIPH_FDCAN1_PCLK, CAN_NULL_PTR, RCC_REQUEST_ERROR );
    Rcc_Get_PeriphClk_IgnoreArg_periphClk();
    TEST_ASSERT_EQUAL( CAN_REQUEST_ERROR, Can_Get_ClkFrequency( CAN_PERIPH_1, &clkFreqHz ) );
    TEST_ASSERT_EQUAL_UINT32( 0u, clkFreqHz );

    TEST_ASSERT_EQUAL( CAN_REQUEST_ERROR, Can_Get_ClkFrequency( CAN_PERIPH_1, CAN_NULL_PTR ) );
#else
    TEST_IGNORE_MESSAGE( UT_CAN_NO_FDCAN_MSG );
#endif
}

/* ============================== FILTER ENCODING ================================ */

/**
 * \brief   Can_Set_Filters() encodes every filter type and action of standard and extended filters.
 *
 * \details Initializes the instance and applies a mixed list: standard range -> FIFO 1, extended
 *          mask -> FIFO 0, standard dual ID -> reject, extended range -> FIFO 1, standard mask ->
 *          priority, extended dual ID -> reject, extended mask -> priority.
 *
 * \par Expected results
 * - CAN_REQUEST_OK, the standard elements 0 - 2 and the extended elements 0 - 3 are written in the
 *   order of the list with SFT / SFEC (EFT / EFEC) of RM0490, the IDs as given.
 * - The next standard and extended element stays disabled (filter type 11b).
 */
void Ut_Can_Set_Filters_AllTypesAndActions_WritesElements( void )
{
#if defined(FDCAN1)
    const can_Filter_t filters[ UT_CAN_STD_FILTER_TEST_CNT + UT_CAN_EXT_FILTER_TEST_CNT ] =
    {
        { CAN_FILTER_RANGE,   CAN_ID_STANDARD, UT_CAN_FILTER_ID1, UT_CAN_FILTER_ID_MASK, CAN_FILTER_TO_RX_FIFO_1 },
        { CAN_FILTER_MASK,    CAN_ID_EXTENDED, UT_CAN_EXT_ID,     UT_CAN_EXT_ID2,        CAN_FILTER_TO_RX_FIFO_0 },
        { CAN_FILTER_DUAL_ID, CAN_ID_STANDARD, UT_CAN_FILTER_ID1, UT_CAN_FILTER_ID_MASK, CAN_FILTER_REJECT       },
        { CAN_FILTER_RANGE,   CAN_ID_EXTENDED, UT_CAN_EXT_ID,     UT_CAN_EXT_ID2,        CAN_FILTER_TO_RX_FIFO_1 },
        { CAN_FILTER_MASK,    CAN_ID_STANDARD, UT_CAN_FILTER_ID1, UT_CAN_FILTER_ID_MASK, CAN_FILTER_PRIORITY     },
        { CAN_FILTER_DUAL_ID, CAN_ID_EXTENDED, UT_CAN_EXT_ID,     UT_CAN_EXT_ID2,        CAN_FILTER_REJECT       },
        { CAN_FILTER_MASK,    CAN_ID_EXTENDED, UT_CAN_EXT_ID,     UT_CAN_EXT_ID2,        CAN_FILTER_PRIORITY     },
    };
    const uint32_t stdWordLut[ UT_CAN_STD_FILTER_TEST_CNT ] =
    {
        UT_CAN_STD_FILTER_WORD( UT_CAN_FT_RANGE,   UT_CAN_FEC_FIFO1    ),
        UT_CAN_STD_FILTER_WORD( UT_CAN_FT_DUAL_ID, UT_CAN_FEC_REJECT   ),
        UT_CAN_STD_FILTER_WORD( UT_CAN_FT_MASK,    UT_CAN_FEC_PRIORITY ),
    };
    const uint32_t extFecLut[ UT_CAN_EXT_FILTER_TEST_CNT ] =
    {
        UT_CAN_EXPECTED_FEC_FIFO0, UT_CAN_FEC_FIFO1, UT_CAN_FEC_REJECT, UT_CAN_FEC_PRIORITY
    };
    const uint32_t extFtLut[ UT_CAN_EXT_FILTER_TEST_CNT ] =
    {
        UT_CAN_FT_MASK, UT_CAN_FT_RANGE, UT_CAN_FT_DUAL_ID, UT_CAN_FT_MASK
    };

    UtCan_InitNominal();

    TEST_ASSERT_EQUAL( CAN_REQUEST_OK,
                       Can_Set_Filters( CAN_PERIPH_1,
                                        filters,
                                        (can_FilterCnt_t)( UT_CAN_STD_FILTER_TEST_CNT +
                                                           UT_CAN_EXT_FILTER_TEST_CNT ) ) );

    for( uint32_t idx = 0u; UT_CAN_STD_FILTER_TEST_CNT > idx; idx++ )
    {
        TEST_ASSERT_EQUAL_HEX32( stdWordLut[ idx ],
                                 Can_Ram_Get_Word( CAN_PERIPH_1, CAN_RAM_WORD_OFFSET_STD_FILTER + idx ) );
    }

    TEST_ASSERT_EQUAL_HEX32( UT_CAN_FT_DISABLED << UT_CAN_EXPECTED_SFT_SHIFT,
                             Can_Ram_Get_Word( CAN_PERIPH_1,
                                               CAN_RAM_WORD_OFFSET_STD_FILTER + UT_CAN_STD_FILTER_TEST_CNT ) );

    for( uint32_t idx = 0u; UT_CAN_EXT_FILTER_TEST_CNT > idx; idx++ )
    {
        const uint32_t wordOffset = CAN_RAM_WORD_OFFSET_EXT_FILTER + ( idx * CAN_RAM_WORD_CNT );

        TEST_ASSERT_EQUAL_HEX32( ( extFecLut[ idx ] << UT_CAN_RAM_EF_EFEC_SHIFT ) | UT_CAN_EXT_ID,
                                 Can_Ram_Get_Word( CAN_PERIPH_1, wordOffset ) );
        TEST_ASSERT_EQUAL_HEX32( ( extFtLut[ idx ] << UT_CAN_RAM_EF_EFT_SHIFT ) | UT_CAN_EXT_ID2,
                                 Can_Ram_Get_Word( CAN_PERIPH_1, wordOffset + 1u ) );
    }

    TEST_ASSERT_EQUAL_HEX32( UT_CAN_FT_DISABLED << UT_CAN_RAM_EF_EFT_SHIFT,
                             Can_Ram_Get_Word( CAN_PERIPH_1,
                                               CAN_RAM_WORD_OFFSET_EXT_FILTER +
                                               ( UT_CAN_EXT_FILTER_TEST_CNT * CAN_RAM_WORD_CNT ) + 1u ) );
#else
    TEST_IGNORE_MESSAGE( UT_CAN_NO_FDCAN_MSG );
#endif
}


/**
 * \brief   Can_Set_Filters() rejects too many extended filters, a null list, an invalid instance and
 *          a started instance - nothing is applied.
 *
 * \par Expected results
 * - CAN_REQUEST_ERROR in all cases, word 0 of extended element 0 stays 0.
 */
void Ut_Can_Set_Filters_TooManyExtendedOrBadState_ReturnsError( void )
{
#if defined(FDCAN1)
    can_Filter_t filters[ CAN_EXT_FILTER_ELEMENT_CNT + 1u ];

    for( uint32_t idx = 0u; ( CAN_EXT_FILTER_ELEMENT_CNT + 1u ) > idx; idx++ )
    {
        filters[ idx ].Type   = CAN_FILTER_MASK;
        filters[ idx ].IdType = CAN_ID_EXTENDED;
        filters[ idx ].Id1    = UT_CAN_EXT_ID;
        filters[ idx ].Id2    = UT_CAN_EXT_ID2;
        filters[ idx ].Action = CAN_FILTER_TO_RX_FIFO_0;
    }

    UtCan_InitNominal();

    TEST_ASSERT_EQUAL( CAN_REQUEST_ERROR,
                       Can_Set_Filters( CAN_PERIPH_1,
                                        filters,
                                        (can_FilterCnt_t)( CAN_EXT_FILTER_ELEMENT_CNT + 1u ) ) );
    TEST_ASSERT_EQUAL( CAN_REQUEST_ERROR, Can_Set_Filters( CAN_PERIPH_1, CAN_NULL_PTR, 1u ) );
    TEST_ASSERT_EQUAL( CAN_REQUEST_ERROR, Can_Set_Filters( CAN_PERIPH_CNT, filters, 1u ) );

    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Set_Start( CAN_PERIPH_1 ) );
    TEST_ASSERT_EQUAL( CAN_REQUEST_ERROR, Can_Set_Filters( CAN_PERIPH_1, filters, 1u ) );

    TEST_ASSERT_EQUAL_HEX32( 0u, Can_Ram_Get_Word( CAN_PERIPH_1, CAN_RAM_WORD_OFFSET_EXT_FILTER ) );
#else
    TEST_IGNORE_MESSAGE( UT_CAN_NO_FDCAN_MSG );
#endif
}


/**
 * \brief   Can_Set_GlobalFilter() writes the non-matching frame actions and the remote frame
 *          rejection to FDCAN_RXGFC.
 *
 * \details
 * 1. Standard -> FIFO 1, extended -> FIFO 0, both remote frame types rejected.
 * 2. Standard -> FIFO 0, extended -> FIFO 1.
 * 3. Standard and extended rejected, remote frames filtered normally.
 * 4. Null pointer, then a started instance.
 *
 * \par Expected results
 * 1. ANFS = 1, ANFE = 0, RRFS and RRFE set.
 * 2. ANFS = 0, ANFE = 1, RRFS and RRFE set.
 * 3. ANFS = 2, ANFE = 2, RRFS and RRFE cleared.
 * 4. CAN_REQUEST_ERROR, FDCAN_RXGFC unchanged.
 */
void Ut_Can_Set_GlobalFilter_Combinations_WritesRxgfc( void )
{
#if defined(FDCAN1)
    const uint32_t     rxgfcMask    = FDCAN_RXGFC_ANFS | FDCAN_RXGFC_ANFE | FDCAN_RXGFC_RRFS | FDCAN_RXGFC_RRFE;
    can_GlobalFilter_t globalFilter = { CAN_FILTER_TO_RX_FIFO_1,
                                        CAN_FILTER_TO_RX_FIFO_0,
                                        CAN_FLAG_ACTIVE,
                                        CAN_FLAG_ACTIVE };

    UtCan_InitNominal();

    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Set_GlobalFilter( CAN_PERIPH_1, &globalFilter ) );
    TEST_ASSERT_EQUAL_HEX32( ( UT_CAN_ANF_FIFO1 << FDCAN_RXGFC_ANFS_Pos ) |
                             ( UT_CAN_ANF_FIFO0 << FDCAN_RXGFC_ANFE_Pos ) |
                             FDCAN_RXGFC_RRFS | FDCAN_RXGFC_RRFE,
                             Can_Get_RegVal( CAN_PERIPH_1, CAN_REG_RXGFC, rxgfcMask ) );

    globalFilter.NonMatchingStd = CAN_FILTER_TO_RX_FIFO_0;
    globalFilter.NonMatchingExt = CAN_FILTER_TO_RX_FIFO_1;
    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Set_GlobalFilter( CAN_PERIPH_1, &globalFilter ) );
    TEST_ASSERT_EQUAL_HEX32( ( UT_CAN_ANF_FIFO0 << FDCAN_RXGFC_ANFS_Pos ) |
                             ( UT_CAN_ANF_FIFO1 << FDCAN_RXGFC_ANFE_Pos ) |
                             FDCAN_RXGFC_RRFS | FDCAN_RXGFC_RRFE,
                             Can_Get_RegVal( CAN_PERIPH_1, CAN_REG_RXGFC, rxgfcMask ) );

    globalFilter.NonMatchingStd  = CAN_FILTER_REJECT;
    globalFilter.NonMatchingExt  = CAN_FILTER_REJECT;
    globalFilter.RejectRemoteStd = CAN_FLAG_INACTIVE;
    globalFilter.RejectRemoteExt = CAN_FLAG_INACTIVE;
    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Set_GlobalFilter( CAN_PERIPH_1, &globalFilter ) );
    TEST_ASSERT_EQUAL_HEX32( ( UT_CAN_ANF_REJECT << FDCAN_RXGFC_ANFS_Pos ) |
                             ( UT_CAN_ANF_REJECT << FDCAN_RXGFC_ANFE_Pos ),
                             Can_Get_RegVal( CAN_PERIPH_1, CAN_REG_RXGFC, rxgfcMask ) );

    TEST_ASSERT_EQUAL( CAN_REQUEST_ERROR, Can_Set_GlobalFilter( CAN_PERIPH_1, CAN_NULL_PTR ) );
    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Set_Start( CAN_PERIPH_1 ) );
    globalFilter.NonMatchingStd = CAN_FILTER_TO_RX_FIFO_1;
    TEST_ASSERT_EQUAL( CAN_REQUEST_ERROR, Can_Set_GlobalFilter( CAN_PERIPH_1, &globalFilter ) );
    TEST_ASSERT_EQUAL_HEX32( ( UT_CAN_ANF_REJECT << FDCAN_RXGFC_ANFS_Pos ) |
                             ( UT_CAN_ANF_REJECT << FDCAN_RXGFC_ANFE_Pos ),
                             Can_Get_RegVal( CAN_PERIPH_1, CAN_REG_RXGFC, rxgfcMask ) );
#else
    TEST_IGNORE_MESSAGE( UT_CAN_NO_FDCAN_MSG );
#endif
}

/* ============================ TRANSMISSION DETAILS ============================== */

/**
 * \brief   Can_Set_TxRequest() encodes the header, the DLC and the data of CAN FD and classic frames
 *          of an FD-enabled instance into consecutive Tx buffers.
 *
 * \details Initializes an FD-enabled instance, starts it and requests:
 * 1. extended remote CAN FD frame with bit rate switch and ESI, 12 data byte, marker 0xA5,
 * 2. (put index 1) standard CAN FD data frame without bit rate switch, 13 data byte,
 * 3. (put index 2) standard classic data frame, 8 data byte.
 *
 * \par Expected results
 * 1. Handle 0, T0 = ESI | XTD | RTR | ID, T1 = MM | EFC | FDF | BRS | DLC 9, data words of the data
 *    pattern, TXBAR bit 0.
 * 2. Handle 1, T0 = standard ID << 18, T1 = MM | EFC | FDF | DLC 10 (13 byte rounded up to 16).
 * 3. Handle 2, T1 = MM | EFC | DLC 8, TXBAR bits 0 - 2.
 */
void Ut_Can_Set_TxRequest_FdAndClassicFrames_EncodesTxBuffers( void )
{
#if defined(FDCAN1)
    can_Config_t   canConfig;
    can_Frame_t    frame    = { 0u };
    can_TxHandle_t txHandle = CAN_TX_HANDLE_INVALID;

    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Get_DefaultConfig( &canConfig ) );
    canConfig.FdEnable = CAN_FUNCTION_ACTIVE;
    UtCan_InitConfig( &canConfig );
    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Set_Start( CAN_PERIPH_1 ) );

    /* 1. Extended remote CAN FD frame */
    UtCan_Set_DataPattern( &frame );
    frame.Id                  = UT_CAN_EXT_ID;
    frame.IdType              = CAN_ID_EXTENDED;
    frame.FrameType           = CAN_FRAME_REMOTE;
    frame.FdFrame             = CAN_FLAG_ACTIVE;
    frame.BitRateSwitch       = CAN_FLAG_ACTIVE;
    frame.ErrorStateIndicator = CAN_FLAG_ACTIVE;
    frame.Length              = UT_CAN_FD_LEN_12;
    frame.Marker              = UT_CAN_MARKER;

    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Set_TxRequest( CAN_PERIPH_1, &frame, &txHandle ) );
    TEST_ASSERT_EQUAL_UINT8( 0u, txHandle );
    TEST_ASSERT_EQUAL_HEX32( UT_CAN_RAM_T0_ESI | UT_CAN_RAM_T0_XTD | UT_CAN_RAM_T0_RTR | UT_CAN_EXT_ID,
                             Can_Ram_Get_Word( CAN_PERIPH_1, UT_CAN_TX_ELEMENT( 0u ) ) );
    TEST_ASSERT_EQUAL_HEX32( ( UT_CAN_MARKER << UT_CAN_RAM_T1_MM_SHIFT ) | UT_CAN_RAM_T1_EFC |
                             UT_CAN_RAM_T1_FDF | UT_CAN_RAM_T1_BRS | ( UT_CAN_FD_DLC_12 << UT_CAN_RAM_T1_DLC_SHIFT ),
                             Can_Ram_Get_Word( CAN_PERIPH_1, UT_CAN_TX_ELEMENT( 0u ) + 1u ) );

    for( uint32_t wordIdx = 0u; UT_CAN_RAM_DATA_WORD_CNT > wordIdx; wordIdx++ )
    {
        TEST_ASSERT_EQUAL_HEX32( UtCan_Get_DataWord( wordIdx ),
                                 Can_Ram_Get_Word( CAN_PERIPH_1,
                                                   UT_CAN_TX_ELEMENT( 0u ) + UT_CAN_RAM_DATA_WORD_OFFSET + wordIdx ) );
    }

    TEST_ASSERT_EQUAL_HEX32( 1u, Can_Get_RegVal( CAN_PERIPH_1, CAN_REG_TXBAR, FDCAN_TXBAR_AR ) );

    /* 2. Standard CAN FD data frame without bit rate switch - the hardware advanced the put index */
    Can_Set_RegVal( CAN_PERIPH_1,
                    CAN_REG_TXFQS,
                    FDCAN_TXFQS_TFQPI,
                    ( UT_CAN_TX_HANDLE_2 << FDCAN_TXFQS_TFQPI_Pos ) );
    frame.Id                  = UT_CAN_FRAME_ID;
    frame.IdType              = CAN_ID_STANDARD;
    frame.FrameType           = CAN_FRAME_DATA;
    frame.BitRateSwitch       = CAN_FLAG_INACTIVE;
    frame.ErrorStateIndicator = CAN_FLAG_INACTIVE;
    frame.Length              = UT_CAN_FD_LEN_13;

    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Set_TxRequest( CAN_PERIPH_1, &frame, &txHandle ) );
    TEST_ASSERT_EQUAL_UINT8( UT_CAN_TX_HANDLE_2, txHandle );
    TEST_ASSERT_EQUAL_HEX32( UT_CAN_FRAME_ID << UT_CAN_EXPECTED_STD_ID_SHIFT,
                             Can_Ram_Get_Word( CAN_PERIPH_1, UT_CAN_TX_ELEMENT( UT_CAN_TX_HANDLE_2 ) ) );
    TEST_ASSERT_EQUAL_HEX32( ( UT_CAN_MARKER << UT_CAN_RAM_T1_MM_SHIFT ) | UT_CAN_RAM_T1_EFC |
                             UT_CAN_RAM_T1_FDF | ( UT_CAN_FD_DLC_16 << UT_CAN_RAM_T1_DLC_SHIFT ),
                             Can_Ram_Get_Word( CAN_PERIPH_1, UT_CAN_TX_ELEMENT( UT_CAN_TX_HANDLE_2 ) + 1u ) );

    /* 3. Classic data frame inside the FD-enabled instance */
    Can_Set_RegVal( CAN_PERIPH_1,
                    CAN_REG_TXFQS,
                    FDCAN_TXFQS_TFQPI,
                    ( UT_CAN_TX_HANDLE_3 << FDCAN_TXFQS_TFQPI_Pos ) );
    frame.FdFrame = CAN_FLAG_INACTIVE;
    frame.Length  = CAN_DATA_LEN_CLASSIC_MAX;

    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Set_TxRequest( CAN_PERIPH_1, &frame, &txHandle ) );
    TEST_ASSERT_EQUAL_UINT8( UT_CAN_TX_HANDLE_3, txHandle );
    TEST_ASSERT_EQUAL_HEX32( ( UT_CAN_MARKER << UT_CAN_RAM_T1_MM_SHIFT ) | UT_CAN_RAM_T1_EFC |
                             ( CAN_DATA_LEN_CLASSIC_MAX << UT_CAN_RAM_T1_DLC_SHIFT ),
                             Can_Ram_Get_Word( CAN_PERIPH_1, UT_CAN_TX_ELEMENT( UT_CAN_TX_HANDLE_3 ) + 1u ) );
    TEST_ASSERT_EQUAL_HEX32( ( 1u << CAN_TX_BUFFER_ELEMENT_CNT ) - 1u,
                             Can_Get_RegVal( CAN_PERIPH_1, CAN_REG_TXBAR, FDCAN_TXBAR_AR ) );
#else
    TEST_IGNORE_MESSAGE( UT_CAN_NO_FDCAN_MSG );
#endif
}


/**
 * \brief   Can_Set_TxRequest() refuses a frame when the Tx FIFO is full, a classic instance refuses
 *          more than 8 data byte, null pointers are refused.
 *
 * \details Classic instance started:
 * 1. FDCAN_TXFQS.TFQF set, classic frame requested.
 * 2. TFQF cleared, 12 data byte requested without the FD format.
 * 3. Null frame, null handle.
 *
 * \par Expected results
 * 1. CAN_REQUEST_ERROR, handle CAN_TX_HANDLE_INVALID, no TXBAR bit set.
 * 2. - 3. CAN_REQUEST_ERROR, no TXBAR bit set.
 */
void Ut_Can_Set_TxRequest_FifoFullOrTooLong_ReturnsError( void )
{
#if defined(FDCAN1)
    can_Frame_t    frame    = { 0u };
    can_TxHandle_t txHandle = 0u;

    UtCan_InitNominal();
    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Set_Start( CAN_PERIPH_1 ) );

    frame.Id        = UT_CAN_FRAME_ID;
    frame.IdType    = CAN_ID_STANDARD;
    frame.FrameType = CAN_FRAME_DATA;
    frame.Length    = CAN_DATA_LEN_CLASSIC_MAX;

    Can_Set_RegBit( CAN_PERIPH_1, CAN_REG_TXFQS, FDCAN_TXFQS_TFQF );
    TEST_ASSERT_EQUAL( CAN_REQUEST_ERROR, Can_Set_TxRequest( CAN_PERIPH_1, &frame, &txHandle ) );
    TEST_ASSERT_EQUAL_UINT8( CAN_TX_HANDLE_INVALID, txHandle );

    Can_Reset_RegBit( CAN_PERIPH_1, CAN_REG_TXFQS, FDCAN_TXFQS_TFQF );
    frame.Length = UT_CAN_FD_LEN_12;
    TEST_ASSERT_EQUAL( CAN_REQUEST_ERROR, Can_Set_TxRequest( CAN_PERIPH_1, &frame, &txHandle ) );

    frame.Length = CAN_DATA_LEN_CLASSIC_MAX;
    TEST_ASSERT_EQUAL( CAN_REQUEST_ERROR, Can_Set_TxRequest( CAN_PERIPH_1, CAN_NULL_PTR, &txHandle ) );
    TEST_ASSERT_EQUAL( CAN_REQUEST_ERROR, Can_Set_TxRequest( CAN_PERIPH_1, &frame, CAN_NULL_PTR ) );

    TEST_ASSERT_EQUAL_HEX32( 0u, Can_Get_RegVal( CAN_PERIPH_1, CAN_REG_TXBAR, FDCAN_TXBAR_AR ) );
#else
    TEST_IGNORE_MESSAGE( UT_CAN_NO_FDCAN_MSG );
#endif
}


/**
 * \brief   Can_Set_TxAbort() sets the cancellation request bit of the handle, Can_Get_TxState()
 *          reports the transmission occurred bit of the handle.
 *
 * \details
 * 1. Abort of handle 1, of an invalid handle and of an invalid instance.
 * 2. TXBTO bit 1 set: state of handle 1 and of handle 0; invalid handle, null pointer.
 *
 * \par Expected results
 * 1. CAN_REQUEST_OK and TXBCR bit 1 for handle 1, CAN_REQUEST_ERROR and TXBCR unchanged otherwise.
 * 2. Handle 1: transmitted (CAN_REQUEST_OK), handle 0: not transmitted (CAN_REQUEST_ERROR), both
 *    requests CAN_REQUEST_OK; invalid handle and null pointer: CAN_REQUEST_ERROR.
 */
void Ut_Can_Set_TxAbort_Get_TxState_HandleBits( void )
{
#if defined(FDCAN1)
    can_RequestState_t txState = CAN_REQUEST_ERROR;

    UtCan_InitNominal();

    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Set_TxAbort( CAN_PERIPH_1, UT_CAN_TX_HANDLE_2 ) );
    TEST_ASSERT_EQUAL( CAN_REQUEST_ERROR, Can_Set_TxAbort( CAN_PERIPH_1, CAN_TX_BUFFER_ELEMENT_CNT ) );
    TEST_ASSERT_EQUAL( CAN_REQUEST_ERROR, Can_Set_TxAbort( CAN_PERIPH_CNT, 0u ) );
    TEST_ASSERT_EQUAL_HEX32( 1u << UT_CAN_TX_HANDLE_2, Can_Get_RegVal( CAN_PERIPH_1, CAN_REG_TXBCR, FDCAN_TXBCR_CR ) );

    Can_Set_RegBit( CAN_PERIPH_1, CAN_REG_TXBTO, 1u << UT_CAN_TX_HANDLE_2 );

    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Get_TxState( CAN_PERIPH_1, UT_CAN_TX_HANDLE_2, &txState ) );
    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, txState );
    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Get_TxState( CAN_PERIPH_1, 0u, &txState ) );
    TEST_ASSERT_EQUAL( CAN_REQUEST_ERROR, txState );
    TEST_ASSERT_EQUAL( CAN_REQUEST_ERROR, Can_Get_TxState( CAN_PERIPH_1, CAN_TX_BUFFER_ELEMENT_CNT, &txState ) );
    TEST_ASSERT_EQUAL( CAN_REQUEST_ERROR, Can_Get_TxState( CAN_PERIPH_1, 0u, CAN_NULL_PTR ) );
#else
    TEST_IGNORE_MESSAGE( UT_CAN_NO_FDCAN_MSG );
#endif
}

/* ================================ RECEPTION ===================================== */

/**
 * \brief   Can_Get_TxFreeCount() and Can_Get_RxCount() report the FIFO levels of an initialized instance.
 *
 * \details
 * 1. Both functions before Can_Init().
 * 2. Can_Init(), TXFQS.TFFL = 2, RXF0S.F0FL = 2, RXF1S.F1FL = 1.
 * 3. Invalid Rx FIFO, null pointers.
 *
 * \par Expected results
 * 1. CAN_REQUEST_ERROR, output unchanged.
 * 2. Free count 2, Rx FIFO 0 count 2, Rx FIFO 1 count 1.
 * 3. CAN_REQUEST_ERROR.
 */
void Ut_Can_Get_TxFreeCount_RxCount_FifoLevelsReported( void )
{
#if defined(FDCAN1)
    can_FrameCnt_t frameCnt = UT_CAN_UNCHANGED_CNT;

    TEST_ASSERT_EQUAL( CAN_REQUEST_ERROR, Can_Get_TxFreeCount( CAN_PERIPH_1, &frameCnt ) );
    TEST_ASSERT_EQUAL( CAN_REQUEST_ERROR, Can_Get_RxCount( CAN_PERIPH_1, CAN_RX_FIFO_0, &frameCnt ) );
    TEST_ASSERT_EQUAL_UINT8( UT_CAN_UNCHANGED_CNT, frameCnt );

    UtCan_InitNominal();
    Can_Set_RegVal( CAN_PERIPH_1, CAN_REG_TXFQS, FDCAN_TXFQS_TFFL, UT_CAN_TX_FREE_LEVEL );
    Can_Set_RegVal( CAN_PERIPH_1, CAN_REG_RXF0S, FDCAN_RXF0S_F0FL, UT_CAN_RX0_FILL_LEVEL );
    Can_Set_RegVal( CAN_PERIPH_1, CAN_REG_RXF1S, FDCAN_RXF1S_F1FL, UT_CAN_RX1_FILL_LEVEL );

    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Get_TxFreeCount( CAN_PERIPH_1, &frameCnt ) );
    TEST_ASSERT_EQUAL_UINT8( UT_CAN_TX_FREE_LEVEL, frameCnt );
    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Get_RxCount( CAN_PERIPH_1, CAN_RX_FIFO_0, &frameCnt ) );
    TEST_ASSERT_EQUAL_UINT8( UT_CAN_RX0_FILL_LEVEL, frameCnt );
    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Get_RxCount( CAN_PERIPH_1, CAN_RX_FIFO_1, &frameCnt ) );
    TEST_ASSERT_EQUAL_UINT8( UT_CAN_RX1_FILL_LEVEL, frameCnt );

    TEST_ASSERT_EQUAL( CAN_REQUEST_ERROR, Can_Get_RxCount( CAN_PERIPH_1, CAN_RX_FIFO_CNT, &frameCnt ) );
    TEST_ASSERT_EQUAL( CAN_REQUEST_ERROR, Can_Get_RxCount( CAN_PERIPH_1, CAN_RX_FIFO_0, CAN_NULL_PTR ) );
    TEST_ASSERT_EQUAL( CAN_REQUEST_ERROR, Can_Get_TxFreeCount( CAN_PERIPH_1, CAN_NULL_PTR ) );
#else
    TEST_IGNORE_MESSAGE( UT_CAN_NO_FDCAN_MSG );
#endif
}


/**
 * \brief   Can_Get_RxFrame() decodes an extended CAN FD frame of Rx FIFO 1 at the get index and
 *          acknowledges it.
 *
 * \details Rx FIFO 1: fill level 1, get index 2, acknowledge index preset 7. Element 2 holds an
 *          extended data frame with ESI, FDF, BRS, DLC 15, timestamp 0x1234 and the data pattern.
 *
 * \par Expected results
 * - CAN_REQUEST_OK, extended ID, data frame, ESI / FD / BRS flags set, 64 data byte of the data
 *   pattern, timestamp 0x1234, marker 0.
 * - FDCAN_RXF1A acknowledge index = 2.
 */
void Ut_Can_Get_RxFrame_Fifo1ExtendedFdFrame_DecodedAndAcknowledged( void )
{
#if defined(FDCAN1)
    const uint32_t elementOffset = CAN_RAM_WORD_OFFSET_RX_FIFO_1 +
                                   ( UT_CAN_RX_GET_INDEX * CAN_RAM_ELEMENT_WORD_CNT_FRAME );
    can_Frame_t    frame         = { 0u };

    UtCan_InitNominal();
    Can_Set_RegVal( CAN_PERIPH_1,
                    CAN_REG_RXF1S,
                    FDCAN_RXF1S_F1FL | FDCAN_RXF1S_F1GI,
                    UT_CAN_RX1_FILL_LEVEL | ( UT_CAN_RX_GET_INDEX << FDCAN_RXF1S_F1GI_Pos ) );
    Can_Set_RegVal( CAN_PERIPH_1, CAN_REG_RXF1A, FDCAN_RXF1A_F1AI, UT_CAN_RXFA_PRESET );

    Can_Ram_Set_Word( CAN_PERIPH_1, elementOffset, UT_CAN_RAM_T0_XTD | UT_CAN_RAM_T0_ESI | UT_CAN_EXT_ID );
    Can_Ram_Set_Word( CAN_PERIPH_1,
                      elementOffset + 1u,
                      UT_CAN_RAM_T1_FDF | UT_CAN_RAM_T1_BRS | ( UT_CAN_FD_DLC_64 << UT_CAN_RAM_T1_DLC_SHIFT ) |
                      UT_CAN_RX_TIMESTAMP );

    for( uint32_t wordIdx = 0u; UT_CAN_RAM_DATA_WORD_CNT > wordIdx; wordIdx++ )
    {
        Can_Ram_Set_Word( CAN_PERIPH_1,
                          elementOffset + UT_CAN_RAM_DATA_WORD_OFFSET + wordIdx,
                          UtCan_Get_DataWord( wordIdx ) );
    }

    frame.Marker = UT_CAN_MARKER;

    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Get_RxFrame( CAN_PERIPH_1, CAN_RX_FIFO_1, &frame ) );
    TEST_ASSERT_EQUAL( CAN_ID_EXTENDED, frame.IdType );
    TEST_ASSERT_EQUAL_HEX32( UT_CAN_EXT_ID, frame.Id );
    TEST_ASSERT_EQUAL( CAN_FRAME_DATA, frame.FrameType );
    TEST_ASSERT_EQUAL( CAN_FLAG_ACTIVE, frame.ErrorStateIndicator );
    TEST_ASSERT_EQUAL( CAN_FLAG_ACTIVE, frame.FdFrame );
    TEST_ASSERT_EQUAL( CAN_FLAG_ACTIVE, frame.BitRateSwitch );
    TEST_ASSERT_EQUAL_UINT8( CAN_DATA_LEN_FD_MAX, frame.Length );
    TEST_ASSERT_EQUAL_UINT32( UT_CAN_RX_TIMESTAMP, frame.Timestamp );
    TEST_ASSERT_EQUAL_UINT8( 0u, frame.Marker );

    for( uint32_t byteIdx = 0u; CAN_DATA_LEN_FD_MAX > byteIdx; byteIdx++ )
    {
        TEST_ASSERT_EQUAL_UINT8( UT_CAN_DATA_BASE + byteIdx, frame.Data[ byteIdx ] );
    }

    TEST_ASSERT_EQUAL_HEX32( UT_CAN_RX_GET_INDEX, Can_Get_RegVal( CAN_PERIPH_1, CAN_REG_RXF1A, FDCAN_RXF1A_F1AI ) );
#else
    TEST_IGNORE_MESSAGE( UT_CAN_NO_FDCAN_MSG );
#endif
}


/**
 * \brief   Can_Get_RxFrame() decodes a standard classic remote frame of Rx FIFO 0 and refuses an
 *          empty FIFO and invalid parameters.
 *
 * \details
 * 1. Rx FIFO 0: fill level 1, get index 0, acknowledge index preset 7; element 0 holds a standard
 *    remote frame with DLC 8. The output frame has the flags preset to active.
 * 2. Fill level 0.
 * 3. Invalid FIFO, null pointer, invalid instance.
 *
 * \par Expected results
 * 1. CAN_REQUEST_OK, standard ID 0x123, remote frame, ESI / FD / BRS flags inactive, 8 data byte,
 *    FDCAN_RXF0A acknowledge index = 0.
 * 2. - 3. CAN_REQUEST_ERROR.
 */
void Ut_Can_Get_RxFrame_Fifo0StandardRemoteFrame_DecodedOrRefused( void )
{
#if defined(FDCAN1)
    can_Frame_t frame = { 0u };

    UtCan_InitNominal();
    Can_Set_RegVal( CAN_PERIPH_1, CAN_REG_RXF0S, FDCAN_RXF0S_F0FL | FDCAN_RXF0S_F0GI, 1u );
    Can_Set_RegVal( CAN_PERIPH_1, CAN_REG_RXF0A, FDCAN_RXF0A_F0AI, UT_CAN_RXFA_PRESET );
    Can_Ram_Set_Word( CAN_PERIPH_1,
                      CAN_RAM_WORD_OFFSET_RX_FIFO_0,
                      UT_CAN_RAM_T0_RTR | ( UT_CAN_FRAME_ID << UT_CAN_EXPECTED_STD_ID_SHIFT ) );
    Can_Ram_Set_Word( CAN_PERIPH_1,
                      CAN_RAM_WORD_OFFSET_RX_FIFO_0 + 1u,
                      CAN_DATA_LEN_CLASSIC_MAX << UT_CAN_RAM_T1_DLC_SHIFT );

    frame.ErrorStateIndicator = CAN_FLAG_ACTIVE;
    frame.FdFrame             = CAN_FLAG_ACTIVE;
    frame.BitRateSwitch       = CAN_FLAG_ACTIVE;

    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Get_RxFrame( CAN_PERIPH_1, CAN_RX_FIFO_0, &frame ) );
    TEST_ASSERT_EQUAL( CAN_ID_STANDARD, frame.IdType );
    TEST_ASSERT_EQUAL_HEX32( UT_CAN_FRAME_ID, frame.Id );
    TEST_ASSERT_EQUAL( CAN_FRAME_REMOTE, frame.FrameType );
    TEST_ASSERT_EQUAL( CAN_FLAG_INACTIVE, frame.ErrorStateIndicator );
    TEST_ASSERT_EQUAL( CAN_FLAG_INACTIVE, frame.FdFrame );
    TEST_ASSERT_EQUAL( CAN_FLAG_INACTIVE, frame.BitRateSwitch );
    TEST_ASSERT_EQUAL_UINT8( CAN_DATA_LEN_CLASSIC_MAX, frame.Length );
    TEST_ASSERT_EQUAL_HEX32( 0u, Can_Get_RegVal( CAN_PERIPH_1, CAN_REG_RXF0A, FDCAN_RXF0A_F0AI ) );

    Can_Set_RegVal( CAN_PERIPH_1, CAN_REG_RXF0S, FDCAN_RXF0S_F0FL, 0u );
    TEST_ASSERT_EQUAL( CAN_REQUEST_ERROR, Can_Get_RxFrame( CAN_PERIPH_1, CAN_RX_FIFO_0, &frame ) );
    TEST_ASSERT_EQUAL( CAN_REQUEST_ERROR, Can_Get_RxFrame( CAN_PERIPH_1, CAN_RX_FIFO_CNT, &frame ) );
    TEST_ASSERT_EQUAL( CAN_REQUEST_ERROR, Can_Get_RxFrame( CAN_PERIPH_1, CAN_RX_FIFO_0, CAN_NULL_PTR ) );
    TEST_ASSERT_EQUAL( CAN_REQUEST_ERROR, Can_Get_RxFrame( CAN_PERIPH_CNT, CAN_RX_FIFO_0, &frame ) );
#else
    TEST_IGNORE_MESSAGE( UT_CAN_NO_FDCAN_MSG );
#endif
}

/* ============================= BUS STATE / ERRORS =============================== */

/**
 * \brief   Can_Get_BusState(), Can_Get_LastError() and Can_Get_ErrorCounters() decode FDCAN_PSR / ECR.
 *
 * \details
 * 1. PSR.EP set, then only PSR.EW set.
 * 2. PSR.LEC = acknowledge error.
 * 3. ECR.RP set.
 * 4. Null pointers.
 *
 * \par Expected results
 * 1. CAN_BUS_PASSIVE, then CAN_BUS_WARNING.
 * 2. CAN_ERROR_ACK.
 * 3. RxErrorPassive = CAN_FLAG_ACTIVE.
 * 4. CAN_REQUEST_ERROR.
 */
void Ut_Can_Get_BusState_PsrEcrFlags_Decoded( void )
{
#if defined(FDCAN1)
    can_BusState_t      busState      = CAN_BUS_ACTIVE;
    can_LastError_t     lastError     = CAN_ERROR_NONE;
    can_ErrorCounters_t errorCounters = { 0u };

    UtCan_InitNominal();

    Can_Set_RegBit( CAN_PERIPH_1, CAN_REG_PSR, FDCAN_PSR_EP );
    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Get_BusState( CAN_PERIPH_1, &busState ) );
    TEST_ASSERT_EQUAL( CAN_BUS_PASSIVE, busState );

    Can_Set_RegVal( CAN_PERIPH_1, CAN_REG_PSR, FDCAN_PSR_EP | FDCAN_PSR_EW, FDCAN_PSR_EW );
    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Get_BusState( CAN_PERIPH_1, &busState ) );
    TEST_ASSERT_EQUAL( CAN_BUS_WARNING, busState );

    Can_Set_RegVal( CAN_PERIPH_1, CAN_REG_PSR, FDCAN_PSR_LEC, (uint32_t)CAN_ERROR_ACK );
    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Get_LastError( CAN_PERIPH_1, &lastError ) );
    TEST_ASSERT_EQUAL( CAN_ERROR_ACK, lastError );

    Can_Set_RegBit( CAN_PERIPH_1, CAN_REG_ECR, FDCAN_ECR_RP );
    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Get_ErrorCounters( CAN_PERIPH_1, &errorCounters ) );
    TEST_ASSERT_EQUAL( CAN_FLAG_ACTIVE, errorCounters.RxErrorPassive );

    TEST_ASSERT_EQUAL( CAN_REQUEST_ERROR, Can_Get_BusState( CAN_PERIPH_1, CAN_NULL_PTR ) );
    TEST_ASSERT_EQUAL( CAN_REQUEST_ERROR, Can_Get_LastError( CAN_PERIPH_1, CAN_NULL_PTR ) );
    TEST_ASSERT_EQUAL( CAN_REQUEST_ERROR, Can_Get_ErrorCounters( CAN_PERIPH_1, CAN_NULL_PTR ) );
#else
    TEST_IGNORE_MESSAGE( UT_CAN_NO_FDCAN_MSG );
#endif
}


/**
 * \brief   Can_Task() reports bus state changes, new errors and received frames by the callbacks.
 *
 * \details Callbacks for the bus state, the errors and the reception are configured.
 * 1. Can_Task() before Can_Init().
 * 2. Can_Init(), PSR.EW and PSR.LEC = stuff error, Rx FIFO 0 level 2, Rx FIFO 1 level 1, Can_Task().
 * 3. Can_Task() without a change.
 * 4. PSR.LEC = no change, both Rx FIFOs empty, Can_Task().
 *
 * \par Expected results
 * 1. No callback.
 * 2. Bus state callback (CAN_BUS_WARNING), error callback (CAN_ERROR_STUFF), Rx callback per FIFO
 *    with the fill level.
 * 3. Rx callbacks again, no bus state / error callback.
 * 4. No callback (the "no change" code is not reported as an error).
 */
void Ut_Can_Task_StateChanges_CallbacksCalled( void )
{
#if defined(FDCAN1)
    can_Config_t canConfig;

    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Get_DefaultConfig( &canConfig ) );
    canConfig.BusStateCallback = UtCan_BusStateCallback;
    canConfig.ErrorCallback    = UtCan_ErrorCallback;
    canConfig.RxCallback       = UtCan_RxCallback;

    Can_Task();
    TEST_ASSERT_EQUAL_UINT32( 0u, utCan_BusStateCnt );

    UtCan_InitConfig( &canConfig );
    Can_Set_RegVal( CAN_PERIPH_1,
                    CAN_REG_PSR,
                    FDCAN_PSR_EW | FDCAN_PSR_LEC,
                    FDCAN_PSR_EW | (uint32_t)CAN_ERROR_STUFF );
    Can_Set_RegVal( CAN_PERIPH_1, CAN_REG_RXF0S, FDCAN_RXF0S_F0FL, UT_CAN_RX0_FILL_LEVEL );
    Can_Set_RegVal( CAN_PERIPH_1, CAN_REG_RXF1S, FDCAN_RXF1S_F1FL, UT_CAN_RX1_FILL_LEVEL );

    Can_Task();
    TEST_ASSERT_EQUAL_UINT32( 1u, utCan_BusStateCnt );
    TEST_ASSERT_EQUAL( CAN_BUS_WARNING, utCan_BusStateLast );
    TEST_ASSERT_EQUAL_UINT32( 1u, utCan_ErrorCnt );
    TEST_ASSERT_EQUAL( CAN_ERROR_STUFF, utCan_ErrorLast );
    TEST_ASSERT_EQUAL_UINT32( 1u, utCan_RxCnt[ CAN_RX_FIFO_0 ] );
    TEST_ASSERT_EQUAL_UINT8( UT_CAN_RX0_FILL_LEVEL, utCan_RxFrameCnt[ CAN_RX_FIFO_0 ] );
    TEST_ASSERT_EQUAL_UINT32( 1u, utCan_RxCnt[ CAN_RX_FIFO_1 ] );
    TEST_ASSERT_EQUAL_UINT8( UT_CAN_RX1_FILL_LEVEL, utCan_RxFrameCnt[ CAN_RX_FIFO_1 ] );

    Can_Task();
    TEST_ASSERT_EQUAL_UINT32( 1u, utCan_BusStateCnt );
    TEST_ASSERT_EQUAL_UINT32( 1u, utCan_ErrorCnt );
    TEST_ASSERT_EQUAL_UINT32( UT_CAN_TWO_CALLS, utCan_RxCnt[ CAN_RX_FIFO_0 ] );
    TEST_ASSERT_EQUAL_UINT32( UT_CAN_TWO_CALLS, utCan_RxCnt[ CAN_RX_FIFO_1 ] );

    Can_Set_RegVal( CAN_PERIPH_1, CAN_REG_PSR, FDCAN_PSR_LEC, (uint32_t)CAN_ERROR_NO_CHANGE );
    Can_Set_RegVal( CAN_PERIPH_1, CAN_REG_RXF0S, FDCAN_RXF0S_F0FL, 0u );
    Can_Set_RegVal( CAN_PERIPH_1, CAN_REG_RXF1S, FDCAN_RXF1S_F1FL, 0u );

    Can_Task();
    TEST_ASSERT_EQUAL_UINT32( 1u, utCan_BusStateCnt );
    TEST_ASSERT_EQUAL_UINT32( 1u, utCan_ErrorCnt );
    TEST_ASSERT_EQUAL_UINT32( UT_CAN_TWO_CALLS, utCan_RxCnt[ CAN_RX_FIFO_0 ] );
    TEST_ASSERT_EQUAL_UINT32( UT_CAN_TWO_CALLS, utCan_RxCnt[ CAN_RX_FIFO_1 ] );
#else
    TEST_IGNORE_MESSAGE( UT_CAN_NO_FDCAN_MSG );
#endif
}


/**
 * \brief   The interrupt handler registered by Can_Init() services the instance like Can_Task().
 *
 * \details Bus state callback configured, Can_Init() (handler captured from
 *          Nvic_Set_PeriphIrq_Handler()), PSR.EP set, the captured handler is called.
 *
 * \par Expected results
 * - A handler was registered for FDCAN1 interrupt line 0.
 * - Bus state callback called once with CAN_BUS_PASSIVE.
 */
void Ut_Can_IsrHandler_Line0_ServicesInstance( void )
{
#if defined(FDCAN1)
    can_Config_t canConfig;

    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Get_DefaultConfig( &canConfig ) );
    canConfig.BusStateCallback = UtCan_BusStateCallback;
    UtCan_InitConfig( &canConfig );
    TEST_ASSERT_NOT_NULL( utCan_IsrHandler );

    Can_Set_RegBit( CAN_PERIPH_1, CAN_REG_PSR, FDCAN_PSR_EP );
    utCan_IsrHandler();

    TEST_ASSERT_EQUAL_UINT32( 1u, utCan_BusStateCnt );
    TEST_ASSERT_EQUAL( CAN_BUS_PASSIVE, utCan_BusStateLast );
#else
    TEST_IGNORE_MESSAGE( UT_CAN_NO_FDCAN_MSG );
#endif
}

/* ============================== PINS / TRANSCEIVER ============================== */

/**
 * \brief   Can_Init() configures the standby, TX and RX pins of the configuration.
 *
 * \details Configuration with TX PB9, RX PB8 and the standby pin PB5.
 *
 * \par Expected results
 * - Gpio_Init() 3x: PB5 push-pull output without alternate function, PB9 and PB8 alternate
 *   function 8, push-pull, no pull, high speed.
 */
void Ut_Can_Init_PinsConfigured_GpioInitialized( void )
{
#if defined(FDCAN1)
    can_Config_t canConfig;

    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Get_DefaultConfig( &canConfig ) );
    canConfig.TxPin       = CAN_TX_PIN_CAN1_PB9;
    canConfig.RxPin       = CAN_RX_PIN_CAN1_PB8;
    canConfig.StandbyPort = GPIO_PORT_B;
    canConfig.StandbyPin  = GPIO_PIN_ID_5;

    Gpio_Init_StubWithCallback( UtCan_GpioInitStub );
    UtCan_InitConfig( &canConfig );

    TEST_ASSERT_EQUAL_UINT32( UT_CAN_GPIO_CAPTURE_CNT, utCan_GpioInitCnt );

    TEST_ASSERT_EQUAL( GPIO_PORT_B, utCan_GpioConfig[ UT_CAN_GPIO_IDX_STANDBY ].PortId );
    TEST_ASSERT_EQUAL( GPIO_PIN_ID_5, utCan_GpioConfig[ UT_CAN_GPIO_IDX_STANDBY ].PinId );
    TEST_ASSERT_EQUAL( GPIO_PIN_MODE_OUTPUT, utCan_GpioConfig[ UT_CAN_GPIO_IDX_STANDBY ].PinMode );
    TEST_ASSERT_EQUAL( GPIO_PIN_OUTPUT_PUSHPULL, utCan_GpioConfig[ UT_CAN_GPIO_IDX_STANDBY ].PinOutType );
    TEST_ASSERT_EQUAL( GPIO_ALT_FUNC_CNT, utCan_GpioConfig[ UT_CAN_GPIO_IDX_STANDBY ].PinAltFunction );

    TEST_ASSERT_EQUAL( GPIO_PORT_B, utCan_GpioConfig[ UT_CAN_GPIO_IDX_TX ].PortId );
    TEST_ASSERT_EQUAL( GPIO_PIN_ID_9, utCan_GpioConfig[ UT_CAN_GPIO_IDX_TX ].PinId );
    TEST_ASSERT_EQUAL( GPIO_PIN_MODE_ALTERNATE, utCan_GpioConfig[ UT_CAN_GPIO_IDX_TX ].PinMode );
    TEST_ASSERT_EQUAL( UT_CAN_AF_PB8_PB9, utCan_GpioConfig[ UT_CAN_GPIO_IDX_TX ].PinAltFunction );
    TEST_ASSERT_EQUAL( GPIO_PIN_OUTPUT_PUSHPULL, utCan_GpioConfig[ UT_CAN_GPIO_IDX_TX ].PinOutType );
    TEST_ASSERT_EQUAL( GPIO_PIN_PULL_NONE, utCan_GpioConfig[ UT_CAN_GPIO_IDX_TX ].PinPull );
    TEST_ASSERT_EQUAL( GPIO_PIN_SPEED_HIGH, utCan_GpioConfig[ UT_CAN_GPIO_IDX_TX ].PinSpeed );

    TEST_ASSERT_EQUAL( GPIO_PORT_B, utCan_GpioConfig[ UT_CAN_GPIO_IDX_RX ].PortId );
    TEST_ASSERT_EQUAL( GPIO_PIN_ID_8, utCan_GpioConfig[ UT_CAN_GPIO_IDX_RX ].PinId );
    TEST_ASSERT_EQUAL( GPIO_PIN_MODE_ALTERNATE, utCan_GpioConfig[ UT_CAN_GPIO_IDX_RX ].PinMode );
    TEST_ASSERT_EQUAL( UT_CAN_AF_PB8_PB9, utCan_GpioConfig[ UT_CAN_GPIO_IDX_RX ].PinAltFunction );
#else
    TEST_IGNORE_MESSAGE( UT_CAN_NO_FDCAN_MSG );
#endif
}


/**
 * \brief   The pin functions refuse unused pins and invalid standby pins and report Gpio failures.
 *
 * \details
 * 1. Unused TX / RX pin, standby pin with an invalid port and with an invalid pin.
 * 2. RX pin PA11.
 * 3. Gpio_Init() fails: TX pin PA12, standby pin PA0.
 *
 * \par Expected results
 * 1. CAN_REQUEST_ERROR, Gpio_Init() not called.
 * 2. CAN_REQUEST_OK, PA11 alternate function 4.
 * 3. CAN_REQUEST_ERROR for both.
 */
void Ut_Can_InitPinGpio_UnusedOrGpioError_ReturnsError( void )
{
#if defined(FDCAN1)
    Gpio_Init_StubWithCallback( UtCan_GpioInitStub );

    TEST_ASSERT_EQUAL( CAN_REQUEST_ERROR, Can_InitTxGpio( CAN_TX_PIN_UNUSED ) );
    TEST_ASSERT_EQUAL( CAN_REQUEST_ERROR, Can_InitRxGpio( CAN_RX_PIN_UNUSED ) );
    TEST_ASSERT_EQUAL( CAN_REQUEST_ERROR, Can_InitStandbyGpio( GPIO_PORT_CNT, GPIO_PIN_ID_0 ) );
    TEST_ASSERT_EQUAL( CAN_REQUEST_ERROR, Can_InitStandbyGpio( GPIO_PORT_A, GPIO_PIN_ID_CNT ) );
    TEST_ASSERT_EQUAL_UINT32( 0u, utCan_GpioInitCnt );

    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_InitRxGpio( CAN_RX_PIN_CAN1_PA11 ) );
    TEST_ASSERT_EQUAL( GPIO_PORT_A, utCan_GpioConfig[ 0u ].PortId );
    TEST_ASSERT_EQUAL( GPIO_PIN_ID_11, utCan_GpioConfig[ 0u ].PinId );
    TEST_ASSERT_EQUAL( UT_CAN_AF_PA11_PA12, utCan_GpioConfig[ 0u ].PinAltFunction );

    utCan_GpioInitResult = GPIO_REQUEST_ERROR;
    TEST_ASSERT_EQUAL( CAN_REQUEST_ERROR, Can_InitTxGpio( CAN_TX_PIN_CAN1_PA12 ) );
    TEST_ASSERT_EQUAL( CAN_REQUEST_ERROR, Can_InitStandbyGpio( GPIO_PORT_A, GPIO_PIN_ID_0 ) );
    TEST_ASSERT_EQUAL_UINT32( UT_CAN_GPIO_CAPTURE_CNT, utCan_GpioInitCnt );
#else
    TEST_IGNORE_MESSAGE( UT_CAN_NO_FDCAN_MSG );
#endif
}


/**
 * \brief   Can_Set_TransceiverState() drives the configured standby pin.
 *
 * \details Standby pin PA0 configured:
 * 1. Standby requested, normal operation requested.
 * 2. Gpio_Set_PinLevel() fails.
 * 3. Invalid instance.
 *
 * \par Expected results
 * 1. CAN_REQUEST_OK, PA0 high, then low.
 * 2. - 3. CAN_REQUEST_ERROR.
 */
void Ut_Can_Set_TransceiverState_StandbyPin_DrivesLevel( void )
{
#if defined(FDCAN1)
    can_Config_t canConfig;

    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Get_DefaultConfig( &canConfig ) );
    canConfig.StandbyPort = GPIO_PORT_A;
    canConfig.StandbyPin  = GPIO_PIN_ID_0;

    Gpio_Init_StubWithCallback( UtCan_GpioInitStub );
    UtCan_InitConfig( &canConfig );

    Gpio_Set_PinLevel_ExpectAndReturn( GPIO_PORT_A, GPIO_PIN_ID_0, GPIO_PIN_LEVEL_HIGH, GPIO_REQUEST_OK );
    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Set_TransceiverState( CAN_PERIPH_1, CAN_FUNCTION_ACTIVE ) );

    Gpio_Set_PinLevel_ExpectAndReturn( GPIO_PORT_A, GPIO_PIN_ID_0, GPIO_PIN_LEVEL_LOW, GPIO_REQUEST_OK );
    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Set_TransceiverState( CAN_PERIPH_1, CAN_FUNCTION_INACTIVE ) );

    Gpio_Set_PinLevel_ExpectAndReturn( GPIO_PORT_A, GPIO_PIN_ID_0, GPIO_PIN_LEVEL_LOW, GPIO_REQUEST_ERROR );
    TEST_ASSERT_EQUAL( CAN_REQUEST_ERROR, Can_Set_TransceiverState( CAN_PERIPH_1, CAN_FUNCTION_INACTIVE ) );

    TEST_ASSERT_EQUAL( CAN_REQUEST_ERROR, Can_Set_TransceiverState( CAN_PERIPH_CNT, CAN_FUNCTION_ACTIVE ) );
#else
    TEST_IGNORE_MESSAGE( UT_CAN_NO_FDCAN_MSG );
#endif
}


/**
 * \brief   Can_Set_TransceiverState() is refused without a configured standby pin.
 *
 * \par Expected results
 * - CAN_REQUEST_ERROR, Gpio_Set_PinLevel() not called.
 */
void Ut_Can_Set_TransceiverState_NoStandbyPin_ReturnsError( void )
{
#if defined(FDCAN1)
    UtCan_InitNominal();

    TEST_ASSERT_EQUAL( CAN_REQUEST_ERROR, Can_Set_TransceiverState( CAN_PERIPH_1, CAN_FUNCTION_ACTIVE ) );
#else
    TEST_IGNORE_MESSAGE( UT_CAN_NO_FDCAN_MSG );
#endif
}

/* ============================= INTERRUPT PRIORITY =============================== */

/**
 * \brief   Can_Set_IrqPriority() forwards the priority to the Nvic and keeps it for
 *          Can_Get_IrqPriority().
 *
 * \details
 * 1. Priority 2, Nvic OK.
 * 2. Priority 3, Nvic error.
 * 3. Invalid instance, null pointer.
 *
 * \par Expected results
 * 1. CAN_REQUEST_OK, read back 2.
 * 2. CAN_REQUEST_ERROR, read back 3 (the priority is kept).
 * 3. CAN_REQUEST_ERROR.
 */
void Ut_Can_Set_IrqPriority_NvicResult_StoredAndReported( void )
{
#if defined(FDCAN1)
    nvic_IrqPrio_t irqPrio = 0u;

    UtCan_InitNominal();

    Nvic_Set_PeriphIrq_Prio_ExpectAndReturn( NVIC_PERIPH_IRQ_FDCAN1_IT0, UT_CAN_IRQ_PRIO, NVIC_REQUEST_OK );
    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Set_IrqPriority( CAN_PERIPH_1, UT_CAN_IRQ_PRIO ) );
    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Get_IrqPriority( CAN_PERIPH_1, &irqPrio ) );
    TEST_ASSERT_EQUAL_UINT32( UT_CAN_IRQ_PRIO, irqPrio );

    Nvic_Set_PeriphIrq_Prio_ExpectAndReturn( NVIC_PERIPH_IRQ_FDCAN1_IT0, UT_CAN_UNCHANGED_PRIO, NVIC_REQUEST_ERROR );
    TEST_ASSERT_EQUAL( CAN_REQUEST_ERROR, Can_Set_IrqPriority( CAN_PERIPH_1, UT_CAN_UNCHANGED_PRIO ) );
    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Get_IrqPriority( CAN_PERIPH_1, &irqPrio ) );
    TEST_ASSERT_EQUAL_UINT32( UT_CAN_UNCHANGED_PRIO, irqPrio );

    TEST_ASSERT_EQUAL( CAN_REQUEST_ERROR, Can_Set_IrqPriority( CAN_PERIPH_CNT, UT_CAN_IRQ_PRIO ) );
    TEST_ASSERT_EQUAL( CAN_REQUEST_ERROR, Can_Get_IrqPriority( CAN_PERIPH_1, CAN_NULL_PTR ) );
#else
    TEST_IGNORE_MESSAGE( UT_CAN_NO_FDCAN_MSG );
#endif
}

/* ============================ INVALID PARAMETERS ================================ */

/**
 * \brief   The public functions refuse an invalid instance, a null pointer and an invalid item.
 *
 * \details Invalid instance for Can_Deinit(), Can_Set_Start(), Can_Set_AutoRetransmission(),
 *          Can_Set_BusOffRestart(); after Can_Init() null pointers for the getters and
 *          Can_Set_BitTiming(), an invalid bus-off recovery mode.
 *
 * \par Expected results
 * - CAN_REQUEST_ERROR in all cases.
 */
void Ut_Can_InvalidInstanceOrNullPtr_ReturnsError( void )
{
#if defined(FDCAN1)
    TEST_ASSERT_EQUAL( CAN_REQUEST_ERROR, Can_Deinit( CAN_PERIPH_CNT ) );
    TEST_ASSERT_EQUAL( CAN_REQUEST_ERROR, Can_Set_Start( CAN_PERIPH_CNT ) );
    TEST_ASSERT_EQUAL( CAN_REQUEST_ERROR, Can_Set_AutoRetransmission( CAN_PERIPH_CNT, CAN_FUNCTION_ACTIVE ) );
    TEST_ASSERT_EQUAL( CAN_REQUEST_ERROR, Can_Set_BusOffRestart( CAN_PERIPH_CNT ) );

    UtCan_InitNominal();

    TEST_ASSERT_EQUAL( CAN_REQUEST_ERROR, Can_Get_State( CAN_PERIPH_1, CAN_NULL_PTR ) );
    TEST_ASSERT_EQUAL( CAN_REQUEST_ERROR, Can_Set_BitTiming( CAN_PERIPH_1, CAN_NULL_PTR ) );
    TEST_ASSERT_EQUAL( CAN_REQUEST_ERROR, Can_Get_BitTiming( CAN_PERIPH_1, CAN_NULL_PTR ) );
    TEST_ASSERT_EQUAL( CAN_REQUEST_ERROR, Can_Get_AutoRetransmission( CAN_PERIPH_1, CAN_NULL_PTR ) );
    TEST_ASSERT_EQUAL( CAN_REQUEST_ERROR, Can_Set_BusOffRecovery( CAN_PERIPH_1, CAN_BUS_OFF_RECOVERY_CNT ) );
#else
    TEST_IGNORE_MESSAGE( UT_CAN_NO_FDCAN_MSG );
#endif
}


/**
 * \brief   The register and message RAM accessors refuse an invalid instance, register or offset.
 *
 * \details
 * 1. Set / reset / write with an invalid instance or register, read back of FDCAN1.
 * 2. Reads with an invalid instance, register or message RAM offset, write beyond the message RAM
 *    slice.
 * 3. Wait until CCCR.INIT is cleared while it stays set, then after it was cleared.
 *
 * \par Expected results
 * 1. No register of FDCAN1 is changed.
 * 2. Reads return 0.
 * 3. CAN_REQUEST_ERROR after the timeout, then CAN_REQUEST_OK.
 */
void Ut_Can_Reg_InvalidInstanceOrOffset_NoAccess( void )
{
#if defined(FDCAN1)
    const uint32_t ramWordCnt = CAN_MSG_RAM_INSTANCE_BYTE_SIZE / sizeof( uint32_t );

    Can_Set_RegBit( CAN_PERIPH_CNT, CAN_REG_CCCR, FDCAN_CCCR_INIT );
    Can_Reset_RegBit( CAN_PERIPH_CNT, CAN_REG_CCCR, FDCAN_CCCR_INIT );
    Can_Set_RegVal( CAN_PERIPH_1, CAN_REG_CNT, FDCAN_CCCR_INIT, FDCAN_CCCR_INIT );
    Can_Ram_Set_Word( CAN_PERIPH_1, ramWordCnt, UT_CAN_EXT_ID );
    TEST_ASSERT_EQUAL_HEX32( 0u, Can_Get_RegVal( CAN_PERIPH_1, CAN_REG_CCCR, FDCAN_CCCR_INIT ) );

    TEST_ASSERT_EQUAL_HEX32( 0u, Can_Get_RegVal( CAN_PERIPH_CNT, CAN_REG_CCCR, FDCAN_CCCR_INIT ) );
    TEST_ASSERT_EQUAL_HEX32( 0u, Can_Get_RegBit( CAN_PERIPH_1, CAN_REG_CNT, FDCAN_CCCR_INIT ) );
    TEST_ASSERT_EQUAL_HEX32( 0u, Can_Ram_Get_Word( CAN_PERIPH_1, ramWordCnt ) );
    TEST_ASSERT_EQUAL_HEX32( 0u, Can_Ram_Get_Word( CAN_PERIPH_CNT, 0u ) );

    Can_Set_RegBit( CAN_PERIPH_1, CAN_REG_CCCR, FDCAN_CCCR_INIT );
    TEST_ASSERT_EQUAL( CAN_REQUEST_ERROR, Can_Reg_Wait_RegBitClr( CAN_PERIPH_1, CAN_REG_CCCR, FDCAN_CCCR_INIT ) );
    Can_Reset_RegBit( CAN_PERIPH_1, CAN_REG_CCCR, FDCAN_CCCR_INIT );
    TEST_ASSERT_EQUAL( CAN_REQUEST_OK, Can_Reg_Wait_RegBitClr( CAN_PERIPH_1, CAN_REG_CCCR, FDCAN_CCCR_INIT ) );
#else
    TEST_IGNORE_MESSAGE( UT_CAN_NO_FDCAN_MSG );
#endif
}
