/* ============================================================
 * hbcLock — PSoC 5LP HBC Signal Capture Firmware
 * Target: CY8C5868LTI-LP039  (CY8CKIT-059, KitProg USB-UART)
 * ============================================================
 *
 * ADC  : SAR_ADC, 8-bit, ~857143 SPS, bipolar (signed int8)
 * UART : 115200 baud, 256-byte TX buffer, TX only
 *
 * UART TX pin -> P12[7] (KitProg UART bridge to laptop USB)
 *
 * Boot sequence:
 *   "RATE=857143\r\n"
 *   "FRAME=10000\r\n"
 *   "READY\r\n"
 *
 * Frame format:
 *   [0xAA][0xBB][0xCC]          3-byte sync header
 *   [FCH][FCL]                  2-byte frame counter, big-endian
 *   [s0][s1]...[s9999]          10000 raw ADC bytes (signed int8)
 *   [0xFF][0xFE]                2-byte end marker
 * ============================================================ */

#include "project.h"
#include <stdio.h>
#include <string.h>

#define BUFFER_SIZE     10000u
#define SAMPLE_RATE     857143u

#define SYNC_1          0xAAu
#define SYNC_2          0xBBu
#define SYNC_3          0xCCu
#define END_1           0xFFu
#define END_2           0xFEu

static uint8  sampleBuf[BUFFER_SIZE];
static uint8  txHeader[5];
static uint8  txFooter[2];
static uint16 frameCount = 0u;

static void collectFrame(void)
{
    uint16 i;
    for (i = 0u; i < BUFFER_SIZE; i++)
    {
        while (!ADC_SAR_IsEndConversion(ADC_SAR_RETURN_STATUS)) {}
        sampleBuf[i] = (uint8)ADC_SAR_GetResult8();
    }
}

static void sendFrame(void)
{
    uint16 offset;
    uint16 remaining;
    uint16 chunkSize;

    frameCount++;

    txHeader[0] = SYNC_1;
    txHeader[1] = SYNC_2;
    txHeader[2] = SYNC_3;
    txHeader[3] = (uint8)((frameCount >> 8u) & 0xFFu);
    txHeader[4] = (uint8)( frameCount        & 0xFFu);

    txFooter[0] = END_1;
    txFooter[1] = END_2;

    UART_1_PutArray(txHeader, 5u);

    offset = 0u;
    while (offset < BUFFER_SIZE)
    {
        remaining = BUFFER_SIZE - offset;
        chunkSize = (remaining > 256u) ? 256u : remaining;
        while (UART_1_GetTxBufferSize() > 0u) {}
        UART_1_PutArray(&sampleBuf[offset], chunkSize);
        offset += chunkSize;
    }

    while (UART_1_GetTxBufferSize() > 0u) {}
    UART_1_PutArray(txFooter, 2u);
    while (UART_1_GetTxBufferSize() > 0u) {}
}

static void sendBootMessages(void)
{
    char msg[32];
    snprintf(msg, sizeof(msg), "RATE=%lu\r\n", (uint32)SAMPLE_RATE);
    UART_1_PutString(msg);
    CyDelay(10u);

    snprintf(msg, sizeof(msg), "FRAME=%u\r\n", (uint16)BUFFER_SIZE);
    UART_1_PutString(msg);
    CyDelay(10u);

    UART_1_PutString("READY\r\n");
    CyDelay(10u);
}

int main(void)
{
    CyGlobalIntEnable;          /* semicolon required */

    UART_1_Start();
    ADC_SAR_Start();
    ADC_SAR_StartConvert();     /* free-running */

    CyDelay(200u);
    sendBootMessages();

    for (;;)
    {
        collectFrame();
        sendFrame();
    }
}