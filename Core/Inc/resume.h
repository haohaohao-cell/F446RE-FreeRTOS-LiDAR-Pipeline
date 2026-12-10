#ifndef AMR_RESUME_H
#define AMR_RESUME_H
#include "ui_config.h"

typedef struct {
  uint32_t format, scan_ms;
  ui_config_t config;
  maze_cell_t goal;
  pose_t pose;
  ogm_image_t map;
  uint8_t walls[MAZE_WALL_BITMAP_BYTES];
} resume_image_t;
void resume_boot(int watchdog_only);
void resume_cancel(void);
void resume_arm(const ui_config_t *config, maze_cell_t goal);
void resume_save(const pose_t *pose, uint32_t scan_ms);
const resume_image_t *resume_claim(const ui_config_t *current);
const char *resume_refusal(void);
/* Called between search rows; nonzero means timeout or cancellation. */
typedef int (*resume_poll_t)(void);
int resume_locate(const resume_image_t *im, const uint16_t ranges[24], pose_t *out,
                  resume_poll_t cancel);
int resume_confirm(const resume_image_t *im, const uint16_t ranges[24], const pose_t *at);
#endif
