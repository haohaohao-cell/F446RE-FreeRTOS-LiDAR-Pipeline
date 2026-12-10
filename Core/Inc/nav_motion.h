#ifndef NAV_MOTION_H
#define NAV_MOTION_H

#include <stdint.h>

typedef struct
{
  uint32_t epoch;
  int16_t left_rpm;
  int16_t right_rpm;
} nav_motion_t;

typedef struct
{
  uint32_t epoch;
  nav_motion_t approved;
  uint32_t stamp_ms;
  uint8_t valid;
  uint8_t denied;
} nav_approval_t;

static inline void nav_approval_revoke(volatile nav_approval_t *gate)
{
  gate->epoch++;
  gate->valid = 0U;
  gate->denied = 0U;
}

static inline void nav_approval_publish(volatile nav_approval_t *gate, nav_motion_t motion,
                                        uint32_t stamp_ms, uint8_t allowed)
{
  if (motion.epoch != gate->epoch || gate->denied) { return; }
  gate->valid = allowed;
  gate->denied = !allowed;
  gate->stamp_ms = stamp_ms;
  gate->approved = motion;
}

static inline uint8_t nav_approval_expired(const volatile nav_approval_t *gate, uint32_t now,
                                          uint32_t max_age)
{
  return gate->valid && now - gate->stamp_ms > max_age;
}

/* The output is the checked pair even when a newer candidate is pending. */
static inline nav_motion_t nav_approval_output(const volatile nav_approval_t *gate, uint32_t now,
                                               uint32_t max_age)
{
  return gate->valid && gate->approved.epoch == gate->epoch &&
         !nav_approval_expired(gate, now, max_age)
         ? gate->approved : (nav_motion_t){ .epoch = gate->epoch };
}

#endif
