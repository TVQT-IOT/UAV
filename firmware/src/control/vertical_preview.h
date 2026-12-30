#ifndef VERTICAL_PREVIEW_H
#define VERTICAL_PREVIEW_H

#include <stdint.h>

typedef enum
{
    PREVIEW_IDLE = 0,
    PREVIEW_CLIMB,
    PREVIEW_HOLD,
    PREVIEW_DESCEND,
    PREVIEW_WAIT_GROUND,
    PREVIEW_FAULT
} VerticalPhase_t;

typedef struct
{
    VerticalPhase_t phase;
    float target_m;
} VerticalPreview_t;

/* Reference trajectory for spool-free tests; this does not command throttle. */
void VerticalPreview_Press(VerticalPreview_t *preview, uint8_t can_start);
void VerticalPreview_Land(VerticalPreview_t *preview);
void VerticalPreview_Update(VerticalPreview_t *preview, float dt,
                            uint8_t sensors_ok, uint8_t touchdown_confirmed);

#endif
