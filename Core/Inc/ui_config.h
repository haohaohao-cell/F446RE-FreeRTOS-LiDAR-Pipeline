/* -----------------------------------------------------------------------------
 * ui_config.h - the map parameters the operator enters on the car.
 *
 * WHY THIS EXISTS
 * ---------------
 * Until now the field was compiled in (maze.h: 3x3 cells of 700 mm, start at the
 * crossing).  The project needs a 5x5 maze with a predefined but different
 * start/exit, so the geometry has to be a RUNTIME parameter: the OLED + the four
 * keys on the display module edit it, and the value survives a power cycle.
 *
 * WHAT MAY BE ENTERED - AND WHAT MAY NOT
 * --------------------------------------
 * Parameters only: grid size, cell size, start cell, heading, exit cell.  NEVER
 * the walls.  The brief (section 7.2) says the map itself is unknown and must be
 * explored, so a hand-drawn wall layout would defeat the requirement; walls can
 * only come from the LiDAR at run time (maze_observe_scan()).
 *
 * TWO LAYERS, ON PURPOSE (same split as oled.c)
 *   ui_config.c        pure: presets, validation, CRC, conversion.  No HAL, so
 *                      tools/host_tests can link it.
 *   ui_config_store.c  the only file that touches flash.
 * -------------------------------------------------------------------------- */

#ifndef UI_CONFIG_H
#define UI_CONFIG_H

#include <stdint.h>

#include "flood_nav.h"

/* Flash persistence.  Set to 0 to fall back to RAM only (the parameter is then
 * lost on every power cycle).  Even when enabled, a broken flash write can only
 * lose the stored copy - the firmware always falls back to a preset. */
#define UI_CONFIG_FLASH        1

/* Cold-boot default when flash holds nothing: the teaching cross, i.e. exactly
 * what the compiled-in default used to be, so today's demos do not change.
 * Flip to UI_PRESET_MAZE5 once the 5x5 maze is the normal case. */
#define UI_CONFIG_DEFAULT_PRESET  UI_PRESET_CROSS3

/* Entered-cell limits.  The grid limit is flood_nav's own capacity; the cell
 * limit is a saner engineering bound than flood_nav's uint16 range. */
#define UI_CONFIG_MAX_CELLS      32U
#define UI_CONFIG_CELL_MIN_MM   300U
#define UI_CONFIG_CELL_MAX_MM  1000U
#define UI_CONFIG_CELL_STEP_MM  100U

typedef enum
{
  UI_PRESET_CROSS3 = 0,   /* 3x3, 700 mm, start (2,3), exit north (2,1)   */
  UI_PRESET_MAZE5  = 1,   /* 5x5, 700 mm, start (1,5), exit (5,1)         */
  UI_PRESET_CUSTOM = 2,   /* anything edited by hand                     */
  UI_PRESET_COUNT  = 3
} ui_preset_t;

typedef enum
{
  UI_CONFIG_OK           =  0,
  UI_CONFIG_ERR_NULL     = -1,
  UI_CONFIG_ERR_GRID     = -2,   /* cols/rows outside 1..32                */
  UI_CONFIG_ERR_CELL     = -3,   /* cell size outside 300..1000 mm         */
  UI_CONFIG_ERR_CELLS    = -4,   /* start/exit outside the grid            */
  UI_CONFIG_ERR_SAME     = -5,   /* start cell == exit cell                */
  UI_CONFIG_ERR_HEADING  = -6,
  UI_CONFIG_ERR_CRC      = -7,
  UI_CONFIG_ERR_FLASH    = -8
} ui_config_result_t;

/* One record = one flash entry.  Exactly 24 bytes = six 32-bit words, so a
 * record can be programmed word by word and every record offset is 4-byte
 * aligned.  `seq` increases per save; the scan picks the highest valid seq.
 *
 * `reserved` is not decoration: it fills what would otherwise be compiler
 * padding, and the CRC is computed over a byte range, so uninitialised padding
 * would make the checksum depend on the stack contents. */
typedef struct
{
  uint32_t magic;       /* UI_CONFIG_MAGIC                                  */
  uint32_t seq;         /* save counter, wraps                              */
  uint16_t cell_mm;
  uint8_t  cols;
  uint8_t  rows;
  uint8_t  start_col;
  uint8_t  start_row;
  uint8_t  goal_col;
  uint8_t  goal_row;
  uint8_t  heading;     /* flood_nav_direction_t                            */
  uint8_t  preset;      /* ui_preset_t                                      */
  uint16_t reserved;    /* 0 - replaces what would be padding               */
  uint32_t crc;         /* over the 20 bytes above                          */
} ui_config_t;

_Static_assert(sizeof(ui_config_t) == 24U, "flash record must be 6 words");
#define UI_CONFIG_MAGIC  0x5A4D5543UL   /* arbitrary tag, greppable in a dump */

/* ---- pure API (host-testable) -------------------------------------------- */
void ui_config_preset(ui_config_t *out, uint8_t preset);
int  ui_config_validate(const ui_config_t *cfg);       /* ui_config_result_t */
void ui_config_to_flood(const ui_config_t *cfg, flood_nav_config_t *out);
uint32_t ui_config_crc(const ui_config_t *cfg);
const char *ui_config_error_text(int code);
const char *ui_config_preset_name(uint8_t preset);
/* Short name for the 21-column display, e.g. "CROSS3". */
const char *ui_config_preset_short(uint8_t preset);

/* The one RAM copy the firmware reads.  ui_config_commit() is what the UI calls
 * after a successful edit; maze_run() only ever reads. */
void ui_config_set_ram(const ui_config_t *cfg);
const ui_config_t *ui_config_get(void);

/* Validate, then replace the RAM copy.  Returns ui_config_result_t.  Never
 * touches flash itself - that is ui_config_store.c. */
int ui_config_commit(const ui_config_t *cfg);

/* ---- store API (ui_config_store.c: the only file that writes flash) ------ */
/* Load the newest valid record.  Returns UI_CONFIG_OK when one exists; a
 * negative code means "nothing usable stored", and the caller applies
 * UI_CONFIG_DEFAULT_PRESET. */
int ui_config_store_load(ui_config_t *out);

/* Append a record to the log (erasing only when the sector is full).  Returns
 * UI_CONFIG_OK or UI_CONFIG_ERR_FLASH / UI_CONFIG_ERR_* from validation. */
int ui_config_store_save(const ui_config_t *cfg);

/* 1 if this boot found a stored record (for the banner). */
uint8_t ui_config_store_present(void);

#endif /* UI_CONFIG_H */
