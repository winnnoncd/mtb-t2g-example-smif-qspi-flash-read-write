/********************************************************************************************************************
 * \file smif_pdma_offload.c
 *
 * SMIF + P-DMA Async Read — Implementation
 *
 * Step numbers in comments correspond to Walkthrough document Section 3:
 *
 *   Step 3 — P-DMA descriptor configuration    → smif_pdma_descriptor_init()
 *   Step 4 — P-DMA channel + TrigMUX + NVIC    → smif_pdma_channel_init()
 *   Step 4 (ISR) — Completion + cache fix       → smif_pdma_rx_isr()
 *   Step 5 — Arm + issue SMIF command           → smif_pdma_read_async()
 *   Section 6 — Cache coherency                 → handled inside ISR
 *   Section 7 — DWT helpers                     → dwt_init() / dwt_cycles_now()
 ********************************************************************************************************************/

#include "smif_pdma_offload.h"
#include "cy_dma.h"
#include "cy_trigmux.h"
#include "cy_smif.h"
#include "cy_smif_memslot.h"
#include "cy_serial_flash_qspi.h"

/*--------------------------------------------------------------------------------------------------------------------
 * Module-private state
 *-------------------------------------------------------------------------------------------------------------------*/

/*
 * P-DMA hardware descriptor in SRAM.
 * 4-byte alignment is required — the DW hardware reads this struct directly
 * via an internal bus and will fault on unaligned access.
 */
CY_ALIGN(4) static cy_stc_dma_descriptor_t s_rx_desc;

/* Saved at arm-time; used by ISR to invalidate the correct cache range */
static uint8_t  *s_active_buf       = NULL;
static uint32_t  s_active_buf_bytes = 0U;

/* Written by ISR; read by smif_pdma_is_complete() / smif_pdma_wait() */
static volatile bool s_transfer_done = false;

/* Allocated by cy_serial_flash_qspi_init() in main.c */
extern cy_stc_smif_context_t smifContext;

/*====================================================================================================================
 * STEP 3 — Configure P-DMA Descriptor for SMIF RX FIFO Drain
 *
 * A P-DMA "1D descriptor" describes one complete linear transfer.
 * The two most important fields for FIFO-draining are:
 *
 *   srcAddress      = &SMIF0->RX_DATA_MMIO_FIFO_RD
 *                     The SMIF receive FIFO read port.  Reading from this
 *                     address pops one byte out of the FIFO.  The address
 *                     is a FIXED hardware register — it must NOT advance.
 *
 *   srcXincrement   = 0    FIFO register: same address every burst.
 *   dstXincrement   = 1    SRAM buffer  : +1 byte per burst.
 *
 *   triggerInType   = CY_DMA_1ELEMENT
 *                     One DMA burst fires per hardware trigger event.
 *                     SMIF fires one event per byte arriving in its RX FIFO,
 *                     giving exact 1:1 pacing — no FIFO overflow possible.
 *
 *   dataSize        = CY_DMA_BYTE
 *                     RX_DATA_MMIO_FIFO_RD is a byte-wide MMIO port.
 *
 * For transfers > SMIF_PDMA_MAX_BYTES set .nextDescriptor to a second
 * pre-configured descriptor to chain the transfer automatically.
 *==================================================================================================================*/
static void smif_pdma_descriptor_init(uint8_t *p_dst, uint32_t byte_count)
{
    const cy_stc_dma_descriptor_config_t cfg = {
        .retrigger       = CY_DMA_RETRIG_IM,
        .interruptType   = CY_DMA_DESCR,          /* fire IRQ when descriptor ends  */
        .triggerOutType  = CY_DMA_DESCR_CHAIN,
        .channelState    = CY_DMA_CHANNEL_ENABLED,
        .triggerInType   = CY_DMA_1ELEMENT,        /* 1 burst per SMIF FIFO event    */
        .dataSize        = CY_DMA_BYTE,            /* FIFO port is byte-wide         */
        .srcTransferSize = CY_DMA_TRANSFER_SIZE_WORD,
        .dstTransferSize = CY_DMA_TRANSFER_SIZE_WORD,
        .descriptorType  = CY_DMA_1D_TRANSFER,

        /* Source: SMIF RX FIFO read port — CONSTANT hardware register address */
        .srcAddress      = (void *)&SMIF0->RX_DATA_MMIO_FIFO_RD,

        /* Destination: caller-provided SRAM buffer */
        .dstAddress      = p_dst,

        .srcXincrement   = 0,    /* FIFO register: address stays constant  */
        .dstXincrement   = 1,    /* SRAM buffer  : advance 1 byte per burst */
        .xCount          = byte_count,
        .srcYincrement   = 0,
        .dstYincrement   = 0,
        .yCount          = 1,    /* 1D transfer: no outer Y-loop            */
        .nextDescriptor  = NULL  /* single-shot; chain here for >65535 bytes */
    };

    Cy_DMA_Descriptor_Init(&s_rx_desc, &cfg);
}

/*====================================================================================================================
 * STEP 4 — P-DMA Channel Initialization and TrigMUX Wiring
 *
 * Two things happen here:
 *
 * 1. Channel init: associates the descriptor with DW0 ch5, sets priority,
 *    leaves the channel disabled (we enable it just before the SMIF command).
 *
 * 2. TrigMUX connect: wires the SMIF0 RX FIFO threshold signal to DW0 ch5.
 *    After this call, every byte SMIF places in its RX FIFO automatically
 *    asserts the P-DMA channel trigger — no CM7 involvement per byte.
 *
 * Priority note: 1 is appropriate for background NvM/FEE reads.
 * Use 0 only for hard-real-time paths; priority 0 can preempt other DMA
 * traffic (CAN, SPI, audio) which may cause latency in those subsystems.
 *==================================================================================================================*/
static void smif_pdma_channel_init(void)
{
    const cy_stc_dma_channel_config_t ch_cfg = {
        .descriptor  = &s_rx_desc,
        .preemptable = false,
        .priority    = 1U,
        .enable      = false   /* arm later; must not start before SMIF command */
    };

    Cy_DMA_Channel_Init(SMIF_PDMA_HW, SMIF_PDMA_CHANNEL, &ch_cfg);

    /*
     * TrigMUX wiring (AN228104):
     *
     *   SMIF_PDMA_TRIG_IN  — SMIF0 RX FIFO threshold signal (event source)
     *   SMIF_PDMA_TRIG_OUT — DW0 channel 5 trigger input    (event sink)
     *
     * This is purely hardware routing.  Once configured, TrigMUX forwards
     * SMIF events to P-DMA without CM7 intervention for the lifetime of
     * the application.  No reconfiguration needed between reads.
     */
    Cy_TrigMux_Connect(
        SMIF_PDMA_TRIG_IN,
        SMIF_PDMA_TRIG_OUT,
        false,               /* not inverted                      */
        TRIGGER_TYPE_LEVEL   /* SMIF emits level-sensitive trigger */
    );

    /* Enable DW0 ch5 completion interrupt */
    Cy_DMA_Channel_SetInterruptMask(SMIF_PDMA_HW, SMIF_PDMA_CHANNEL,
                                    CY_DMA_INTR_MASK);

    NVIC_SetPriority(SMIF_PDMA_IRQn, SMIF_PDMA_IRQ_PRIORITY);
    NVIC_EnableIRQ(SMIF_PDMA_IRQn);

    /* Enable the DMA block; individual channels are still gated by .enable */
    Cy_DMA_Enable(SMIF_PDMA_HW);
}

/*====================================================================================================================
 * STEP 4 (ISR) — P-DMA Completion Interrupt
 *
 * CM7 entry cost: ~50 cycles.  All byte_count bytes are in SRAM already.
 *
 * ─── Cache Coherency (Walkthrough Section 6 — "The Hidden Trap") ───────────
 *
 * Cortex-M7 has a 16 KB L1 data cache.  DMA wrote directly to SRAM,
 * bypassing the cache controller.  If CM7 previously accessed any address
 * in the destination range, a stale cache line may exist.  Without
 * invalidation the next CPU read returns the OLD cached value, not the
 * fresh data DMA placed in SRAM.
 *
 * SCB_InvalidateDCache_by_Addr() marks the lines as invalid; the next CPU
 * read will fetch directly from SRAM, getting the DMA-written data.
 *
 * Alternative (Section 6 Option B): place the buffer in a non-cacheable
 * SRAM region by declaring it with CY_SECTION(".cy_sharedmem").
 * That eliminates the need for explicit invalidation at the cost of slower
 * CPU reads from the buffer (no cache benefit).
 *==================================================================================================================*/
void smif_pdma_rx_isr(void)
{
    uint32_t intr = Cy_DMA_Channel_GetInterruptStatus(
                        SMIF_PDMA_HW, SMIF_PDMA_CHANNEL);

    if ((intr & CY_DMA_INTR_MASK) != 0U)
    {
        Cy_DMA_Channel_ClearInterrupt(SMIF_PDMA_HW, SMIF_PDMA_CHANNEL);

        /* Invalidate D-cache for the exact range DMA wrote */
        if (s_active_buf != NULL)
        {
            SCB_InvalidateDCache_by_Addr(
                (uint32_t *)s_active_buf,
                (int32_t)s_active_buf_bytes);
        }

        s_transfer_done = true;

        /*
         * AUTOSAR integration hook (Walkthrough Section 4):
         *   Fls_JobEndNotification();          // Option A: Vector Fls DMA path
         *   osSemaphoreRelease(hSmifDone);     // Option B: RTOS-based
         */
    }
}

/*====================================================================================================================
 * Public API
 *==================================================================================================================*/

cy_en_smif_status_t smif_pdma_init(void)
{
    smif_pdma_channel_init();
    return CY_SMIF_SUCCESS;
}

/*====================================================================================================================
 * STEP 5 — Arm P-DMA, Issue SMIF Command, Return Immediately
 *
 * ORDER IS CRITICAL: enable P-DMA BEFORE issuing the SMIF command.
 *
 * Why: as soon as SMIF receives the read opcode from the CM7, it starts
 * clocking data from flash into its RX FIFO.  If P-DMA is not yet armed
 * when the first byte arrives, either:
 *   (a) The FIFO fills up, SMIF stalls the QSPI bus (back-pressure), or
 *   (b) The byte triggers an event that P-DMA is not listening to yet —
 *       resulting in a missed trigger and a stalled transfer.
 *
 * Correct sequence:
 *   1. Init descriptor     (dst pointer, byte count)
 *   2. Enable P-DMA ch5    (now armed, waiting for SMIF trigger)
 *   3. Issue SMIF command  (SMIF starts; FIFO fills; P-DMA drains)
 *   4. Return to caller    (CM7 free while bytes move in hardware)
 *   5. ISR fires           (all bytes in p_dst[], cache invalidated)
 *
 * Note on Cy_SMIF_MemRead():
 *   This high-level MemSlot call selects the correct read opcode from
 *   smifMemConfigs automatically.  In a production DMA driver you would
 *   instead separate the command and receive phases using lower-level PDL:
 *     Cy_SMIF_TransmitCommand()   — send opcode + address (fast, non-blocking)
 *     Cy_SMIF_ReceiveDataDma()    — arm SMIF RX DMA trigger (non-blocking)
 *   This gives truly zero CM7 blocking during the receive phase.
 *   The Cy_SMIF_MemRead() call shown here is used for brevity and because
 *   it handles flash-specific dummy cycles and address width transparently.
 *==================================================================================================================*/
cy_en_smif_status_t smif_pdma_read_async(
    uint32_t  flash_addr,
    uint8_t  *p_dst,
    uint32_t  byte_count)
{
    if (byte_count == 0U || byte_count > SMIF_PDMA_MAX_BYTES || p_dst == NULL)
    {
        return CY_SMIF_BAD_PARAM;
    }

    /* Save for ISR cache invalidation */
    s_active_buf       = p_dst;
    s_active_buf_bytes = byte_count;
    s_transfer_done    = false;

    /* Reinit descriptor with this call's destination buffer and byte count */
    smif_pdma_descriptor_init(p_dst, byte_count);
    Cy_DMA_Channel_SetDescriptor(SMIF_PDMA_HW, SMIF_PDMA_CHANNEL, &s_rx_desc);

    /* ARM: DW0 ch5 is live and waiting for SMIF RX FIFO trigger events */
    Cy_DMA_Channel_Enable(SMIF_PDMA_HW, SMIF_PDMA_CHANNEL);

    /*
     * Issue SMIF read command (command + address phase).
     * From this point SMIF hardware:
     *   → clocks read opcode + flash_addr over the QSPI bus
     *   → receives response bytes from flash into RX_DATA_MMIO_FIFO_RD
     *   → fires TrigMUX threshold events per byte
     *   → P-DMA drains each byte from FIFO to p_dst[]
     *
     * CM7 RETURNS HERE.  The transfer completes in hardware.
     */
    cy_en_smif_status_t status = Cy_SMIF_MemRead(
        SMIF0,
        smifMemConfigs[0],
        flash_addr,
        p_dst,
        byte_count,
        &smifContext);

    return status;
}

bool smif_pdma_is_complete(void)
{
    return s_transfer_done;
}

void smif_pdma_wait(void)
{
    /* Sleep until completion ISR wakes us; CM7 draws minimal power here */
    while (!s_transfer_done)
    {
        __WFE();
    }
}

/*====================================================================================================================
 * DWT Cycle Counter — Walkthrough Section 7
 *
 * The ARM DWT (Data Watchpoint and Trace) unit provides a free-running
 * 32-bit cycle counter clocked at the CM7 core frequency.  Wrap a read
 * operation between dwt_cycles_now() calls to measure CM7 cycles consumed.
 *
 * Typical results at 64 KB, QSPI 80 MHz (from walkthrough Table, Section 7):
 *   Polled SMIF        ~200,000 cycles   (CM7 fully blocked in FIFO loop)
 *   IRQ + CM7 copy      ~50,000 cycles   (CM7 enters ISR per chunk)
 *   P-DMA async            ~500 cycles   (setup + completion ISR only)
 *==================================================================================================================*/
void dwt_init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;  /* enable DWT subsystem */
    DWT->CYCCNT = 0U;
    DWT->CTRL  |= DWT_CTRL_CYCCNTENA_Msk;             /* start counting       */
}

uint32_t dwt_cycles_now(void)
{
    return DWT->CYCCNT;
}
