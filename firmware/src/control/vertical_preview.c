#include "vertical_preview.h"

#include "flight_Cfg.h"

void VerticalPreview_Land(VerticalPreview_t *preview)
{
    if ((preview->phase == PREVIEW_CLIMB) || (preview->phase == PREVIEW_HOLD))
    {
        preview->phase = PREVIEW_DESCEND;
    }
}

void VerticalPreview_Press(VerticalPreview_t *preview, uint8_t can_start)
{
    if ((preview->phase == PREVIEW_IDLE) && (can_start != 0U))
    {
        preview->target_m = 0.0f;
        preview->phase = PREVIEW_CLIMB;
    }
    else
    {
        VerticalPreview_Land(preview);     /* ignored during descent, wait, or fault */
    }
}

void VerticalPreview_Update(VerticalPreview_t *preview, float dt,
                            uint8_t sensors_ok, uint8_t touchdown_confirmed)
{
    if ((preview->phase == PREVIEW_IDLE) || (preview->phase == PREVIEW_FAULT))
    {
        return;
    }
    if (sensors_ok == 0U)
    {
        preview->phase = PREVIEW_FAULT;
        preview->target_m = 0.0f;
        return;
    }
    if (!(dt >= 0.0f && dt <= 0.05f))
    {
        return;
    }
    if (preview->phase == PREVIEW_CLIMB)
    {
        preview->target_m += FLIGHT_PREVIEW_CLIMB_MPS * dt;
        if (preview->target_m >= FLIGHT_PREVIEW_HEIGHT_M)
        {
            preview->target_m = FLIGHT_PREVIEW_HEIGHT_M;
            preview->phase = PREVIEW_HOLD;
        }
    }
    else if (preview->phase == PREVIEW_DESCEND)
    {
        preview->target_m -= FLIGHT_PREVIEW_DESCEND_MPS * dt;
        if (preview->target_m <= 0.0f)
        {
            preview->target_m = 0.0f;
            preview->phase = PREVIEW_WAIT_GROUND;
        }
    }
    else if ((preview->phase == PREVIEW_WAIT_GROUND) && (touchdown_confirmed != 0U))
    {
        preview->phase = PREVIEW_IDLE;
    }
}
