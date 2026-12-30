#ifndef RADIO_LINK_H
#define RADIO_LINK_H

#include <stdint.h>

#define RADIO_FRAME_BYTES     8U
#define RADIO_SEND_MS        40U
#define RADIO_LOST_MS       300U
#define RADIO_DEBOUNCE_MS    30U
#define RADIO_MIN_DOWN_MS    (3U * RADIO_SEND_MS)
#define RADIO_MIN_UP_MS      (2U * RADIO_SEND_MS)
#define RADIO_TX_SAFE_MS     (RADIO_LOST_MS + RADIO_SEND_MS)

typedef enum
{
    RADIO_BUTTON_SAFE = 0,       /* startup: release must be seen first */
    RADIO_BUTTON_RELEASED = 1,
    RADIO_BUTTON_DOWN = 2
} RadioButtonLevel_t;

typedef enum
{
    RADIO_EVENT_NONE = 0,
    RADIO_EVENT_PRESS,
    RADIO_EVENT_SAFE
} RadioEvent_t;

typedef struct
{
    uint32_t changed_ms;
    uint32_t level_started_ms;
    uint8_t raw_down;
    RadioButtonLevel_t level;
} RadioButton_t;

typedef struct
{
    uint32_t last_seq;
    uint32_t last_rx_ms;
    uint8_t linked;
    uint8_t seen_release;
} RadioLink_t;

void RadioButton_Init(RadioButton_t *button, uint8_t raw_down, uint32_t now_ms);
RadioButtonLevel_t RadioButton_Update(RadioButton_t *button, uint8_t raw_down,
                                     uint32_t now_ms);
void Radio_FrameEncode(uint8_t frame[RADIO_FRAME_BYTES], uint32_t seq,
                       RadioButtonLevel_t level);
void RadioLink_Init(RadioLink_t *link);
/* Call before polling RX. On expiration discard queued frames before re-linking. */
uint8_t RadioLink_Expire(RadioLink_t *link, uint32_t now_ms);
RadioEvent_t RadioLink_Receive(RadioLink_t *link, const uint8_t frame[RADIO_FRAME_BYTES],
                              uint32_t now_ms);

#endif
