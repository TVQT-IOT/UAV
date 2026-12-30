#include "radio_link.h"

#define RADIO_TAG_0 0x55U
#define RADIO_TAG_1 0x41U
#define RADIO_VERSION 1U

void RadioButton_Init(RadioButton_t *button, uint8_t raw_down, uint32_t now_ms)
{
    button->changed_ms = now_ms;
    button->level_started_ms = now_ms;
    button->raw_down = raw_down;
    button->level = RADIO_BUTTON_SAFE;
}

RadioButtonLevel_t RadioButton_Update(RadioButton_t *button, uint8_t raw_down,
                                     uint32_t now_ms)
{
    if (raw_down != button->raw_down)
    {
        button->raw_down = raw_down;
        button->changed_ms = now_ms;
    }
    else if ((uint32_t)(now_ms - button->changed_ms) >= RADIO_DEBOUNCE_MS)
    {
        RadioButtonLevel_t next = (raw_down == 0U) ? RADIO_BUTTON_RELEASED : RADIO_BUTTON_DOWN;
        uint32_t age = now_ms - button->level_started_ms;

        /* Repeat a debounced level for several frames, without queuing old clicks. */
        if (((button->level == RADIO_BUTTON_SAFE) && (next == RADIO_BUTTON_RELEASED)) ||
            ((button->level == RADIO_BUTTON_DOWN) && (next == RADIO_BUTTON_RELEASED) &&
             (age >= RADIO_MIN_DOWN_MS)) ||
            ((button->level == RADIO_BUTTON_RELEASED) && (next == RADIO_BUTTON_DOWN) &&
             (age >= RADIO_MIN_UP_MS)))
        {
            button->level = next;
            button->level_started_ms = now_ms;
        }
    }
    return button->level;
}

void Radio_FrameEncode(uint8_t frame[RADIO_FRAME_BYTES], uint32_t seq,
                       RadioButtonLevel_t level)
{
    frame[0] = RADIO_TAG_0;
    frame[1] = RADIO_TAG_1;
    frame[2] = RADIO_VERSION;
    frame[3] = (uint8_t)level;
    frame[4] = (uint8_t)seq;
    frame[5] = (uint8_t)(seq >> 8);
    frame[6] = (uint8_t)(seq >> 16);
    frame[7] = (uint8_t)(seq >> 24);
}

void RadioLink_Init(RadioLink_t *link)
{
    link->last_seq = 0U;
    link->last_rx_ms = 0U;
    link->linked = 0U;
    link->seen_release = 0U;
}

uint8_t RadioLink_Expire(RadioLink_t *link, uint32_t now_ms)
{
    if ((link->linked != 0U) &&
        ((uint32_t)(now_ms - link->last_rx_ms) >= RADIO_LOST_MS))
    {
        RadioLink_Init(link);
        return 1U;
    }
    return 0U;
}

RadioEvent_t RadioLink_Receive(RadioLink_t *link, const uint8_t frame[RADIO_FRAME_BYTES],
                              uint32_t now_ms)
{
    uint32_t seq;
    uint32_t advance;

    if ((frame[0] != RADIO_TAG_0) || (frame[1] != RADIO_TAG_1) ||
        (frame[2] != RADIO_VERSION) || (frame[3] > RADIO_BUTTON_DOWN))
    {
        return RADIO_EVENT_NONE;
    }
    seq = (uint32_t)frame[4] | ((uint32_t)frame[5] << 8) |
          ((uint32_t)frame[6] << 16) | ((uint32_t)frame[7] << 24);
    advance = seq - link->last_seq;
    if ((link->linked != 0U) && ((advance == 0U) || (advance >= 0x80000000UL)))
    {
        return RADIO_EVENT_NONE;     /* duplicates and old frames cannot extend link life */
    }
    link->linked = 1U;
    link->last_seq = seq;
    link->last_rx_ms = now_ms;
    if (frame[3] == RADIO_BUTTON_SAFE)
    {
        link->seen_release = 0U;
        return RADIO_EVENT_SAFE;
    }
    if (frame[3] == RADIO_BUTTON_RELEASED)
    {
        link->seen_release = 1U;
    }
    else if (link->seen_release != 0U)
    {
        link->seen_release = 0U;
        return RADIO_EVENT_PRESS;
    }
    return RADIO_EVENT_NONE;
}
