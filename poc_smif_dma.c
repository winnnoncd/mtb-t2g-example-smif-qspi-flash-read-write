/******************************************************************************
 * poc_smif_dma.c
 *
 * Proof of Concept: SMIF + P-DMA CPU Offload on Traveo T2G
 *
 * ============================================================
 * HOW THIS POC IS BUILT FROM THE THREE REFERENCE REPOS
 * ============================================================
 *
 * [REPO-1] mtb-t2g-example-smif-qspi-flash-read-write  (THIS repo)
 *   Provides the SMIF HAL layer: cy_serial_flash_qspi_init(),
 *   cy_serial_flash_qspi_erase(), cy_serial_flash_qspi_write().
 *   Its main.c shows the BLOCKING read pattern we are replacing.
 *
 * [REPO-2] mtb-t2g-example-mdma-memorycopy
 *   Provides the DMA programming pattern:
 *     - Descriptor config struct  (cy_stc_dmac_descriptor_config_t)
 *     - Channel init + priority   (Cy_DMAC_Channel_Init / SetPriority)
 *     - Completion ISR skeleton   (HandleDMACIntr / g_isComplete flag)
 *     - TrigMux trigger call      (Cy_TrigMux_SwTrigger)
 *   We adapt M-DMA (DMAC) to P-DMA (DW) and swap the software trigger
 *   for a hardware trigger from the SMIF RX FIFO.  Everything else is
 *   structurally identical.
 *
 * [REPO-3] mtb-example-ce241382-smif-psram-readwrite
 *   Provides the lower-level SMIF idioms:
 *     - cy_stc_smif_context_t smifContext  (shared SMIF state struct)
 *     - Cy_SMIF_Init() / Cy_SMIF_Enable() direct init path
 *     - Cy_SMIF_MemRead() low-level command call
 *   This is the layer below cy_serial_flash_qspi where the DMA hook lives.
 *
 * ============================================================
 * CONCEPT DEMONSTRATED  (Walkthrough document, Sections 1-7)
 * ============================================================
 *
 *  BEFORE (REPO-1 blocking pattern):
 *  ─────────────────────────────────
 *  cy_serial_flash_qspi_read(ADDRESS, PACKET_SIZE, rxBuf);
 *  └─► Cy_SMIF_MemRead() → while(!rxDone) { read FIFO byte; copy to buf; }
 *      CM7 fully occupied: ~200,000 cycles @ 64 KB, QSPI 80 MHz
 *
 *  AFTER (DMA offload — this POC):
 *  ─────────────────────────────────
 *  smif_dma_read_async(ADDRESS, rxDmaBuf, PACKET_SIZE);
 *  └─► P-DMA descriptor: src=SMIF0->RX_DATA_MMIO_FIFO_RD, dst=rxDmaBuf
 *  └─► TrigMux: SMIF RX FIFO event → DW0 ch5 trigger (hardware wiring)
 *  └─► CM7 returns immediately; bytes move: Flash → SMIF → P-DMA → SRAM
 *  └─► ISR fires when done: ~500 CM7 cycles total
 *
 *  KEY ADAPTATION FROM REPO-2
 *  ──────────────────────────
 *  REPO-2 (M-DMA)          │  THIS POC (P-DMA for SMIF)
 *  ────────────────────────┼────────────────────────────────────────────
 *  Cy_DMAC_Descriptor_Init │  Cy_DMA_Descriptor_Init
 *  Cy_DMAC_Channel_Init    │  Cy_DMA_Channel_Init
 *  Cy_DMAC_Channel_Enable  │  Cy_DMA_Channel_Enable
 *  Cy_DMAC_Channel_Get...  │  Cy_DMA_Channel_GetInterruptStatus
 *  Cy_TrigMux_SwTrigger()  │  Cy_TrigMux_Connect()  ← hardware, not software
 *  Software button trigger │  SMIF RX FIFO threshold event
 *  srcXincrement = 1 (RAM) │  srcXincrement = 0     ← FIFO: fixed address!
 *
 *  The srcXincrement=0 / dstXincrement=1 pattern is the critical difference:
 *  a FIFO register must be read at the SAME address every burst (it auto-
 *  advances internally). An SRAM buffer must advance +1 byte per burst.
 *
 * ============================================================
 * RUNNING THIS POC
 * ============================================================
 *  1. In your ModusToolbox project, rename this file to main.c
 *     (or add it as a source and call poc_main() from main()).
 *  2. Verify SMIF_PDMA_TRIG_IN / SMIF_PDMA_TRIG_OUT constants match
 *     your board's TrigMux table (CYT4BB TRM, TrigMux Group 2).
 *  3. Flash and open a serial terminal at CY_RETARGET_IO_BAUDRATE.
 *  4. Observe the cycle comparison printed after the DMA read completes.
 *
 ******************************************************************************/

/* ─── Includes ─────────────────────────────────────────────────────────── */
#include "cyhal.h"
#include "cybsp.h"
#include "cy_retarget_io.h"
#include "cy_pdl.h"            /* Cy_DMA_*, Cy_TrigMux_* (REPO-2 pattern)   */
#include "cy_smif.h"           /* Cy_SMIF_MemRead, smifContext (REPO-3)       */
#include "cy_smif_memslot.h"
#include "cycfg_qspi_memslot.h"
#include "cy_serial_flash_qspi.h"  /* REPO-1 SMIF HAL layer                  */
#include <inttypes.h>
#include <string.h>

/* ─── Configuration ────────────────────────────────────────────────────── */
#define PACKET_SIZE              (64u)
#define NUM_BYTES_PER_LINE       (16u)
#define LED_TOGGLE_DELAY_MSEC    (1000u)
#define QSPI_BUS_FREQUENCY_HZ    (50000000lu)
#define FLASH_DATA_AFTER_ERASE   (0xFFu)
#define ADDRESS                  (smifMemConfigs[0]->deviceCfg->eraseSize)

/* ─── P-DMA resource assignments ───────────────────────────────────────── */
/*
 * [REPO-2 ADAPTATION]
 * REPO-2 uses:  DW0=MDMA_HW, channel=MDMA_CHANNEL (generated symbols)
 * We assign DW0 channel 5 here. Verify against your board's TrigMux table.
 */
#define SMIF_PDMA_HW             DW0
#define SMIF_PDMA_CHANNEL        (5U)

/*
 * TrigMux: SMIF0 RX FIFO threshold event  →  DW0 channel 5 trigger input
 * Source:  TRIG_IN_MUX_2_SMIF_TX_REQ0  (SMIF fires this when FIFO has data)
 * Sink:    TRIG_OUT_MUX_2_PDMA0_TR_IN5 (DW0 ch5 accepts this as its trigger)
 *
 * [REPO-2 ADAPTATION]
 * REPO-2 uses Cy_TrigMux_SwTrigger(TRIG_OUT_MUX_3_MDMA_TR_IN0, ...) because
 * M-DMA has NO hardware trigger input — only software trigger is possible.
 * P-DMA (DW) DOES accept hardware triggers, so we use Cy_TrigMux_Connect()
 * to wire the SMIF event directly to DW0 ch5. No SW call needed per byte.
 */
#define SMIF_PDMA_TRIG_IN        TRIG_IN_MUX_2_SMIF_TX_REQ0
#define SMIF_PDMA_TRIG_OUT       TRIG_OUT_MUX_2_PDMA0_TR_IN5

#define SMIF_PDMA_IRQn           cpuss_interrupts_dw0_5_IRQn
#define SMIF_PDMA_IRQ_PRIORITY   (5U)

/* ─── Module-level state ───────────────────────────────────────────────── */

/*
 * [REPO-2 PATTERN — g_isComplete flag]
 * REPO-2 uses:  static bool g_isComplete;
 * We use the same pattern with a more descriptive name.
 */
static volatile bool g_smif_dma_done = false;

/*
 * P-DMA descriptor in SRAM.
 * [REPO-2 ADAPTATION] REPO-2 uses cy_stc_dmac_descriptor_t (M-DMA type).
 * For P-DMA we use cy_stc_dma_descriptor_t (DW type). Same concept.
 * 4-byte alignment required: hardware reads this struct via an internal bus.
 */
CY_ALIGN(4) static cy_stc_dma_descriptor_t g_smif_rx_desc;

/* Saved at arm-time so the ISR can invalidate the correct D-cache range */
static uint8_t  *g_rx_buf_ptr   = NULL;
static uint32_t  g_rx_buf_bytes = 0U;

/*
 * [REPO-3 PATTERN — smifContext]
 * REPO-3 allocates this as a global: cy_stc_smif_context_t smifContext;
 * cy_serial_flash_qspi_init() (REPO-1) also sets up an internal context.
 * We expose one here for low-level Cy_SMIF_MemRead() calls.
 */
cy_stc_smif_context_t smifContext;


/* ═══════════════════════════════════════════════════════════════════════════
 * SECTION A — DMA INFRASTRUCTURE
 * Adapted directly from REPO-2 (mtb-t2g-example-mdma-memorycopy)
 * ═══════════════════════════════════════════════════════════════════════════ */

/*
 * smif_dma_descriptor_init()
 *
 * [REPO-2 ADAPTATION]
 * REPO-2 initialises its descriptor like this:
 *
 *   MDMA_Descriptor_0_config.srcAddress = (void *)SRC_BUFFER;   // SRAM array
 *   MDMA_Descriptor_0_config.dstAddress = (void *)au8DestBuffer; // SRAM array
 *   Cy_DMAC_Descriptor_Init(&MDMA_Descriptor_0, &MDMA_Descriptor_0_config);
 *
 * We do the same but:
 *   srcAddress = &SMIF0->RX_DATA_MMIO_FIFO_RD  (FIFO register, NOT an array)
 *   dstAddress = p_dst                          (caller's SRAM buffer)
 *   srcXincrement = 0   FIFO register: address must NOT advance
 *   dstXincrement = 1   SRAM buffer: advance 1 byte per burst (same as REPO-2)
 *
 * REPO-2 has srcXincrement=1 because both src and dst are plain SRAM arrays.
 * Our src is a hardware FIFO register at a fixed address — setting increment
 * to 0 tells P-DMA to read from the exact same address on every burst,
 * which correctly pops the FIFO one byte at a time.
 */
static void smif_dma_descriptor_init(uint8_t *p_dst, uint32_t byte_count)
{
    const cy_stc_dma_descriptor_config_t cfg = {
        .retrigger       = CY_DMA_RETRIG_IM,
        .interruptType   = CY_DMA_DESCR,      /* fire ISR at descriptor end        */
        .triggerOutType  = CY_DMA_DESCR_CHAIN,
        .channelState    = CY_DMA_CHANNEL_ENABLED,
        .triggerInType   = CY_DMA_1ELEMENT,    /* 1 burst per SMIF FIFO event       */
        .dataSize        = CY_DMA_BYTE,        /* FIFO port is byte-wide            */
        .srcTransferSize = CY_DMA_TRANSFER_SIZE_WORD,
        .dstTransferSize = CY_DMA_TRANSFER_SIZE_WORD,
        .descriptorType  = CY_DMA_1D_TRANSFER,

        /* ── Source: SMIF RX FIFO read port ─────────────────────────────── */
        /* [REPO-3] Register address from Cy_SMIF_* peripheral struct layout */
        .srcAddress      = (void *)&SMIF0->RX_DATA_MMIO_FIFO_RD,
        .srcXincrement   = 0,   /* FIFO: SAME address every burst             */

        /* ── Destination: caller's SRAM buffer ─────────────────────────── */
        .dstAddress      = p_dst,
        .dstXincrement   = 1,   /* SRAM: +1 byte per burst (same as REPO-2)   */

        .xCount          = byte_count,
        .srcYincrement   = 0,
        .dstYincrement   = 0,
        .yCount          = 1,
        .nextDescriptor  = NULL  /* single-shot; chain for transfers > 65535 B */
    };

    Cy_DMA_Descriptor_Init(&g_smif_rx_desc, &cfg);
}

/*
 * smif_dma_channel_init()
 *
 * [REPO-2 ADAPTATION]
 * REPO-2 does:
 *   Cy_DMAC_Channel_Init(MDMA_HW, MDMA_CHANNEL, &MDMA_channelConfig);
 *   Cy_DMAC_Channel_SetPriority(MDMA_HW, MDMA_CHANNEL, 0UL);
 *   Cy_DMAC_Channel_SetInterruptMask(MDMA_HW, MDMA_CHANNEL, CY_DMAC_INTR_COMPLETION);
 *   Cy_DMAC_Enable(MDMA_HW);
 *
 * We do the same with DW (P-DMA) types instead of DMAC (M-DMA) types.
 *
 * Then, instead of REPO-2's:
 *   Cy_TrigMux_SwTrigger(DMAC_SW_TRIG, CY_TRIGGER_TWO_CYCLES)
 * we call Cy_TrigMux_Connect() to wire the SMIF hardware event permanently.
 * This means P-DMA fires automatically on every SMIF RX FIFO threshold event
 * without any CM7 call per byte.
 */
static void smif_dma_channel_init(void)
{
    const cy_stc_dma_channel_config_t ch_cfg = {
        .descriptor  = &g_smif_rx_desc,
        .preemptable = false,
        .priority    = 1U,     /* [REPO-2] REPO-2 uses priority 0; we use 1   */
        .enable      = false   /* arm later, just before SMIF command          */
    };

    /* [REPO-2] Cy_DMAC_Channel_Init → Cy_DMA_Channel_Init */
    Cy_DMA_Channel_Init(SMIF_PDMA_HW, SMIF_PDMA_CHANNEL, &ch_cfg);

    /*
     * [REPO-2 ADAPTATION — KEY DIFFERENCE]
     * REPO-2:  Cy_TrigMux_SwTrigger(DMAC_SW_TRIG, CY_TRIGGER_TWO_CYCLES)
     *          Called each time a transfer is needed (button press ISR).
     *
     * POC:     Cy_TrigMux_Connect() called ONCE at init.
     *          After this, every SMIF RX FIFO threshold event automatically
     *          triggers DW0 ch5 — zero CM7 cycles per byte moved.
     *
     *   SMIF0 RX FIFO ──(TRIG_IN_MUX_2_SMIF_TX_REQ0)──► TrigMux
     *                                                        │
     *                                    (TRIG_OUT_MUX_2_PDMA0_TR_IN5)
     *                                                        │
     *                                                 DW0 ch5 trigger input
     */
    Cy_TrigMux_Connect(
        SMIF_PDMA_TRIG_IN,
        SMIF_PDMA_TRIG_OUT,
        false,               /* not inverted                         */
        TRIGGER_TYPE_LEVEL   /* SMIF fires level-sensitive trigger   */
    );

    /* [REPO-2] Cy_DMAC_Channel_SetInterruptMask → Cy_DMA_Channel_SetInterruptMask */
    Cy_DMA_Channel_SetInterruptMask(SMIF_PDMA_HW, SMIF_PDMA_CHANNEL,
                                    CY_DMA_INTR_MASK);

    NVIC_SetPriority(SMIF_PDMA_IRQn, SMIF_PDMA_IRQ_PRIORITY);
    NVIC_EnableIRQ(SMIF_PDMA_IRQn);

    /* [REPO-2] Cy_DMAC_Enable → Cy_DMA_Enable */
    Cy_DMA_Enable(SMIF_PDMA_HW);
}

/*
 * smif_dma_rx_isr()
 *
 * [REPO-2 PATTERN — HandleDMACIntr]
 * REPO-2:
 *   void HandleDMACIntr(void) {
 *     uint32_t masked = Cy_DMAC_Channel_GetInterruptStatusMasked(...);
 *     if ((masked & CY_DMAC_INTR_COMPLETION) != 0UL) {
 *         Cy_DMAC_Channel_ClearInterrupt(..., CY_DMAC_INTR_COMPLETION);
 *         g_isComplete = true;
 *     }
 *   }
 *
 * Our version is structurally identical with DW (P-DMA) API calls.
 * One addition: D-cache invalidation (Section 6 of walkthrough).
 *
 * D-CACHE INVALIDATION EXPLAINED:
 * DMA writes to SRAM directly, bypassing the CM7 L1 data cache.
 * If CM7 previously cached any of the destination addresses, a stale
 * cache line exists. SCB_InvalidateDCache_by_Addr() marks those lines
 * invalid so the next CPU read fetches fresh data from SRAM.
 * REPO-2 avoids this by calling SCB_DisableDCache() at startup — a
 * valid but performance-impacting alternative.
 */
void smif_dma_rx_isr(void)
{
    /* [REPO-2] Cy_DMAC_Channel_GetInterruptStatusMasked → GetInterruptStatus */
    uint32_t intr = Cy_DMA_Channel_GetInterruptStatus(
                        SMIF_PDMA_HW, SMIF_PDMA_CHANNEL);

    if ((intr & CY_DMA_INTR_MASK) != 0U)
    {
        /* [REPO-2] Cy_DMAC_Channel_ClearInterrupt → Cy_DMA_Channel_ClearInterrupt */
        Cy_DMA_Channel_ClearInterrupt(SMIF_PDMA_HW, SMIF_PDMA_CHANNEL);

        /*
         * D-cache invalidation — not needed in REPO-2 because REPO-2 calls
         * SCB_DisableDCache() at startup.  Production code should keep the
         * cache enabled and invalidate only the affected range.
         */
        if (g_rx_buf_ptr != NULL)
        {
            SCB_InvalidateDCache_by_Addr(
                (uint32_t *)g_rx_buf_ptr,
                (int32_t)g_rx_buf_bytes);
        }

        /* [REPO-2 PATTERN] g_isComplete = true */
        g_smif_dma_done = true;
    }
}

/* ═══════════════════════════════════════════════════════════════════════════
 * SECTION B — ASYNC SMIF READ (arm DMA + issue command)
 * ═══════════════════════════════════════════════════════════════════════════ */

/*
 * smif_dma_read_async()
 *
 * Arm DMA first, then issue the SMIF read command — ORDER IS CRITICAL.
 *
 * [REPO-2 PATTERN]
 * REPO-2 sequence (button press handler):
 *   Cy_DMAC_Channel_SetDescriptor(...);
 *   Cy_DMAC_Channel_Enable(...);
 *   g_isComplete = false;
 *   Cy_TrigMux_SwTrigger(...);  ← software-triggers the copy immediately
 *
 * OUR SEQUENCE:
 *   smif_dma_descriptor_init(p_dst, count);   reinit descriptor
 *   Cy_DMA_Channel_Enable(...);               arm: waiting for SMIF trigger
 *   Cy_SMIF_MemRead(...);                     SMIF starts, FIFO fills,
 *                                             TrigMux fires P-DMA per byte
 *   return;                                   CM7 free
 *
 * Why arm before command? If SMIF fills its FIFO before P-DMA is armed,
 * the FIFO overflows (or SMIF stalls the QSPI bus). Arming first guarantees
 * every incoming byte is drained within nanoseconds of arriving.
 */
static cy_en_smif_status_t smif_dma_read_async(
    uint32_t  flash_addr,
    uint8_t  *p_dst,
    uint32_t  byte_count)
{
    g_rx_buf_ptr    = p_dst;
    g_rx_buf_bytes  = byte_count;
    g_smif_dma_done = false;

    /* Reinit descriptor for this transfer's buffer and count */
    smif_dma_descriptor_init(p_dst, byte_count);
    Cy_DMA_Channel_SetDescriptor(SMIF_PDMA_HW, SMIF_PDMA_CHANNEL, &g_smif_rx_desc);

    /* ARM: DW0 ch5 is live, waiting for SMIF RX FIFO trigger events */
    Cy_DMA_Channel_Enable(SMIF_PDMA_HW, SMIF_PDMA_CHANNEL);

    /*
     * Issue SMIF read command.
     * [REPO-3 PATTERN] Cy_SMIF_MemRead() with smifContext.
     * REPO-3 uses this directly; REPO-1 wraps it inside
     * cy_serial_flash_qspi_read(). We call it directly here to match
     * the low-level DMA path.
     *
     * From this moment the hardware pipeline runs:
     *   SMIF clocks out opcode + address over QSPI bus
     *   Flash sends bytes back → fills RX_DATA_MMIO_FIFO_RD
     *   SMIF fires TrigMux event → DW0 ch5 drains 1 byte to p_dst[]
     *   Repeat until byte_count bytes received
     *   ISR fires: smif_dma_rx_isr() sets g_smif_dma_done = true
     *
     * CM7 RETURNS HERE during the transfer.
     */
    return Cy_SMIF_MemRead(
        SMIF0,
        smifMemConfigs[0],
        flash_addr,
        p_dst,
        byte_count,
        &smifContext);
}

/* ═══════════════════════════════════════════════════════════════════════════
 * SECTION C — DWT CYCLE COUNTER  (Walkthrough Section 7)
 * ═══════════════════════════════════════════════════════════════════════════ */
static void dwt_init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0U;
    DWT->CTRL  |= DWT_CTRL_CYCCNTENA_Msk;
}

/* ═══════════════════════════════════════════════════════════════════════════
 * SECTION D — UTILITY HELPERS  (from REPO-1 main.c, unchanged)
 * ═══════════════════════════════════════════════════════════════════════════ */
static void checkStatus(const char *msg, uint32_t status)
{
    if (status != 0U)
    {
        printf("\r\nFAIL: %s (0x%08" PRIX32 ")\r\n", msg, status);
        cyhal_gpio_write(CYBSP_USER_LED, CYBSP_LED_STATE_ON);
        CY_ASSERT(false);
    }
}

static void printArray(const char *msg, const uint8_t *buf, uint32_t size)
{
    printf("\r\n%s (%" PRIu32 " bytes):\r\n", msg, size);
    printf("----------------------------\r\n");
    for (uint32_t i = 0; i < size; i++)
    {
        printf("0x%02X ", buf[i]);
        if (0U == ((i + 1U) % NUM_BYTES_PER_LINE)) { printf("\r\n"); }
    }
}


/* ═══════════════════════════════════════════════════════════════════════════
 * MAIN — POC Entry Point
 *
 * Rename this to main() (replacing the existing main.c) to run the POC,
 * or call poc_main() from your project's main().
 * ═══════════════════════════════════════════════════════════════════════════ */
int poc_main(void)
{
    cy_rslt_t  result;
    uint8_t    txBuf[PACKET_SIZE];
    uint8_t    rxBlocking[PACKET_SIZE];   /* blocking read result  */
    uint8_t    rxDma[PACKET_SIZE];        /* DMA read result       */

    /* ── Board init (REPO-1 pattern) ──────────────────────────────────── */
    result = cybsp_init();
    CY_ASSERT(result == CY_RSLT_SUCCESS);
    __enable_irq();

    cy_retarget_io_init(CYBSP_DEBUG_UART_TX, CYBSP_DEBUG_UART_RX,
                        CY_RETARGET_IO_BAUDRATE);
    printf("\x1b[2J\x1b[;H");
    printf("\r\n╔════════════════════════════════════════════════════╗\r\n");
    printf(  "║  POC: SMIF + P-DMA CPU Offload on Traveo T2G       ║\r\n");
    printf(  "║  Three-repo synthesis — see poc_smif_dma.c header  ║\r\n");
    printf(  "╚════════════════════════════════════════════════════╝\r\n");

    result = cyhal_gpio_init(CYBSP_USER_LED, CYHAL_GPIO_DIR_OUTPUT,
                             CYHAL_GPIO_DRIVE_STRONG, CYBSP_LED_STATE_OFF);
    checkStatus("LED init", result);

    /* ── SMIF init (REPO-1: cy_serial_flash_qspi_init) ─────────────────── */
    printf("\r\n[REPO-1] Initialising SMIF via cy_serial_flash_qspi_init...\r\n");
    result = cy_serial_flash_qspi_init(
        smifMemConfigs[0],
        CYBSP_QSPI_D0, CYBSP_QSPI_D1, CYBSP_QSPI_D2, CYBSP_QSPI_D3,
        NC, NC, NC, NC,
        CYBSP_QSPI_SCK, CYBSP_QSPI_SS,
        QSPI_BUS_FREQUENCY_HZ);
    checkStatus("SMIF init", result);
    printf("   SMIF ready at %lu Hz QSPI clock.\r\n", QSPI_BUS_FREQUENCY_HZ);

    /* ── Erase + Write test data (REPO-1 pattern) ──────────────────────── */
    printf("\r\n[REPO-1] Erasing sector at 0x%08" PRIx32 "...\r\n", ADDRESS);
    result = cy_serial_flash_qspi_erase(ADDRESS,
                 smifMemConfigs[0]->deviceCfg->eraseSize);
    checkStatus("Erase", result);

    for (uint32_t i = 0; i < PACKET_SIZE; i++) { txBuf[i] = (uint8_t)i; }
    printf("[REPO-1] Writing %u bytes of test data (0x00..0x3F)...\r\n", PACKET_SIZE);
    result = cy_serial_flash_qspi_write(ADDRESS, PACKET_SIZE, txBuf);
    checkStatus("Write", result);
    printArray("Written data", txBuf, PACKET_SIZE);

    /* ════════════════════════════════════════════════════════════════════
     * PHASE 1 — BLOCKING READ with DWT measurement
     * [REPO-1 pattern: cy_serial_flash_qspi_read]
     * Baseline: CM7 is occupied for every byte drained from SMIF FIFO.
     * ════════════════════════════════════════════════════════════════════ */
    printf("\r\n╔── PHASE 1: Blocking Read (REPO-1 pattern) ──────────╗\r\n");
    dwt_init();
    DWT->CYCCNT = 0U;
    uint32_t t0 = DWT->CYCCNT;

    /* [REPO-1] This is the call we are offloading */
    result = cy_serial_flash_qspi_read(ADDRESS, PACKET_SIZE, rxBlocking);
    checkStatus("Blocking read", result);

    uint32_t blocking_cycles = DWT->CYCCNT - t0;
    printf(  "║  Blocking read done.                               ║\r\n");
    printf(  "║  CM7 cycles consumed: %8" PRIu32 "                  ║\r\n", blocking_cycles);
    printf(  "║  (CM7 was BLOCKED for all of these cycles)         ║\r\n");
    printf(  "╚────────────────────────────────────────────────────╝\r\n");
    printArray("Blocking read data", rxBlocking, PACKET_SIZE);
    checkStatus("Blocking read data verify", memcmp(txBuf, rxBlocking, PACKET_SIZE));

    /* ════════════════════════════════════════════════════════════════════
     * PHASE 2 — ASYNC DMA READ with DWT measurement
     * [REPO-2 DMA pattern adapted] + [REPO-3 smifContext]
     * ════════════════════════════════════════════════════════════════════ */
    printf("\r\n╔── PHASE 2: Async DMA Read (REPO-2 pattern adapted) ─╗\r\n");

    /*
     * [REPO-2 ADAPTATION] REPO-2 initialises DMAC in main() before the loop.
     * We do the same: one-time DMA channel setup + TrigMux wiring.
     */
    printf(  "║  Setting up P-DMA channel + TrigMux wiring...      ║\r\n");
    smif_dma_channel_init();   /* DW0 ch5 + TrigMux SMIF→P-DMA (once only) */

    /*
     * Measure ONLY the CM7-active portion:
     *   - descriptor reinit
     *   - channel enable
     *   - SMIF command issue
     *   - return from smif_dma_read_async()
     * During the actual FIFO drain, CM7 is idle (hardware does the work).
     */
    DWT->CYCCNT = 0U;
    t0 = DWT->CYCCNT;

    cy_en_smif_status_t smif_st = smif_dma_read_async(ADDRESS, rxDma, PACKET_SIZE);
    checkStatus("DMA read launch", (uint32_t)smif_st);

    uint32_t dma_cm7_active = DWT->CYCCNT - t0;

    printf(  "║  smif_dma_read_async() returned.                   ║\r\n");
    printf(  "║  *** CM7 IS FREE HERE — other tasks run now ***    ║\r\n");
    printf(  "║  (In production: CAN Rx, Dem, Rte_10ms tasks)     ║\r\n");

    /*
     * [REPO-2 PATTERN] REPO-2 spins: while (g_isComplete == false) {...}
     * We do the same for demo purposes. In production use WFE or RTOS pend.
     */
    while (!g_smif_dma_done)
    {
        __WFE();   /* sleep until DMA completion ISR wakes us */
    }

    printf(  "║  DMA completion ISR fired. All bytes in rxDma[].   ║\r\n");
    printf(  "╚────────────────────────────────────────────────────╝\r\n");

    printArray("DMA read data", rxDma, PACKET_SIZE);
    checkStatus("DMA vs blocking data match", memcmp(rxBlocking, rxDma, PACKET_SIZE));
    printf("\r\n  Data verified: DMA result matches blocking read.\r\n");

    /* ════════════════════════════════════════════════════════════════════
     * PHASE 3 — Comparison Summary
     * ════════════════════════════════════════════════════════════════════ */
    uint32_t saved = (blocking_cycles > dma_cm7_active)
                         ? blocking_cycles - dma_cm7_active : 0U;
    float    pct   = (blocking_cycles > 0)
                         ? 100.0f * (float)saved / (float)blocking_cycles : 0.0f;

    printf("\r\n╔══════════════════════════════════════════════════════════╗\r\n");
    printf(  "║           CPU Cost Comparison  (%u bytes, %lu Hz)         ║\r\n",
             PACKET_SIZE, QSPI_BUS_FREQUENCY_HZ);
    printf(  "╠══════════════════════════════════════════════════════════╣\r\n");
    printf(  "║  [REPO-1] Blocking read  : %8" PRIu32 " cycles (CM7 blocked) ║\r\n",
             blocking_cycles);
    printf(  "║  [REPO-2] DMA async read : %8" PRIu32 " cycles (CM7 active)  ║\r\n",
             dma_cm7_active);
    printf(  "║  Cycles returned to OS   : %8" PRIu32 " cycles (%.1f%%)        ║\r\n",
             saved, pct);
    printf(  "╠══════════════════════════════════════════════════════════╣\r\n");
    printf(  "║  Key pattern differences (see Section A comments):       ║\r\n");
    printf(  "║   REPO-2 srcXincrement=1 (SRAM→SRAM)                     ║\r\n");
    printf(  "║   POC    srcXincrement=0 (FIFO→SRAM, fixed src addr)     ║\r\n");
    printf(  "║   REPO-2 SwTrigger (M-DMA, software only)                ║\r\n");
    printf(  "║   POC    TrigMux_Connect (P-DMA, hardware SMIF event)    ║\r\n");
    printf(  "╚══════════════════════════════════════════════════════════╝\r\n");

    /* Blink LED — success indicator (REPO-1 pattern) */
    for (;;)
    {
        cyhal_gpio_toggle(CYBSP_USER_LED);
        cyhal_system_delay_ms(LED_TOGGLE_DELAY_MSEC);
    }
}

/* [] END OF FILE */
