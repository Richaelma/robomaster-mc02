#ifndef DM_FEEDBACK_H
#define DM_FEEDBACK_H

#include <stddef.h>
#include <stdint.h>

enum { DM_FEEDBACK_LENGTH = 8 };

typedef struct
{
    uint16_t master_id;
    uint8_t node_id;
    float position_limit_rad;
    float velocity_limit_rad_s;
    float torque_limit_nm;
} DmFeedbackConfig;

typedef struct
{
    uint8_t node_id;
    uint8_t status;
    uint16_t position_raw;
    uint16_t velocity_raw;
    uint16_t torque_raw;
    float position_rad;
    float velocity_rad_s;
    float torque_nm;
    uint8_t mos_temperature_c;
    uint8_t winding_temperature_c;
} DmFeedback;

typedef enum
{
    DM_FEEDBACK_REJECTED,
    DM_FEEDBACK_AMBIGUOUS,
    DM_FEEDBACK_CANDIDATE,
} DmFeedbackResult;

/* Caller supplies a classic standard data frame. A candidate is not proof of
 * origin on a shared bus. Only a candidate updates the output sample. */
DmFeedbackResult DmFeedbackDecode(const DmFeedbackConfig *config, uint32_t standard_id,
                                  const uint8_t *data, size_t size, DmFeedback *sample);

#endif
