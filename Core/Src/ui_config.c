/* -----------------------------------------------------------------------------
 * ui_config.c - presets, validation, CRC and conversion for the map parameters.
 *
 * No HAL, no RTOS, no flash: this file is linked into tools/host_tests as-is, so
 * every rule about "which configurations are legal" is tested on the PC rather
 * than discovered on the floor.  The flash side lives in ui_config_store.c.
 * -------------------------------------------------------------------------- */

#include "ui_config.h"
#include "maze.h"

#include <stddef.h>
#include <string.h>

static ui_config_t s_ram;

/* ------------------------------------------------------------------------- */
/* presets                                                                    */
/* ------------------------------------------------------------------------- */
static void ui_config_fill(ui_config_t *out, uint16_t cols, uint16_t rows,
                           uint16_t cell_mm, uint8_t sc, uint8_t sr,
                           uint8_t gc, uint8_t gr, uint8_t heading,
                           uint8_t preset)
{
  memset(out, 0, sizeof(*out));
  out->magic = UI_CONFIG_MAGIC;
  out->seq = 0U;
  out->cols = (uint8_t)cols;
  out->rows = (uint8_t)rows;
  out->cell_mm = cell_mm;
  out->start_col = sc;
  out->start_row = sr;
  out->goal_col = gc;
  out->goal_row = gr;
  out->heading = heading;
  out->preset = preset;
  out->reserved = 0U;
  out->crc = ui_config_crc(out);
}

void ui_config_preset(ui_config_t *out, uint8_t preset)
{
  if (out == NULL)
  {
    return;
  }

  switch (preset)
  {
    case (uint8_t)UI_PRESET_MAZE5:
      /* The benchmark: 5x5 cells of 70 cm.  The brief says the start and exit
       * coordinates are predefined but does not print them, so these are the
       * obvious diagonal pair and are meant to be edited on the car. */
      ui_config_fill(out, 5U, 5U, 700U, 1U, 5U, 5U, 1U,
                     (uint8_t)FLOOD_NAV_NORTH, (uint8_t)UI_PRESET_MAZE5);
      break;

    case (uint8_t)UI_PRESET_CROSS3:
    default:
      /* The teaching field this firmware was built on.  Its numbers come from
       * maze.h, not from a second copy here: change the field there and the
       * preset follows. */
      ui_config_fill(out,
                     (uint16_t)MAZE_DEFAULT_COLS, (uint16_t)MAZE_DEFAULT_ROWS,
                     (uint16_t)MAZE_CELL_MM,
                     (uint8_t)MAZE_START_COL, (uint8_t)MAZE_START_ROW,
                     (uint8_t)MAZE_DEFAULT_GOAL_COL, (uint8_t)MAZE_DEFAULT_GOAL_ROW,
                     (uint8_t)MAZE_INITIAL_HEADING,
                     (uint8_t)UI_PRESET_CROSS3);
      break;
  }
}

/* ------------------------------------------------------------------------- */
/* CRC + validation                                                           */
/* ------------------------------------------------------------------------- */
uint32_t ui_config_crc(const ui_config_t *cfg)
{
  const uint8_t *p = (const uint8_t *)cfg;
  uint32_t crc = 0xFFFFFFFFUL;
  size_t i;
  size_t len = offsetof(ui_config_t, crc);
  size_t bit;

  if (cfg == NULL)
  {
    return 0U;
  }

  for (i = 0U; i < len; i++)
  {
    crc ^= (uint32_t)p[i] << 24;
    for (bit = 0U; bit < 8U; bit++)
    {
      crc = (crc & 0x80000000UL) ? ((crc << 1) ^ 0x04C11DB7UL) : (crc << 1);
    }
  }
  return crc ^ 0xFFFFFFFFUL;
}

int ui_config_validate(const ui_config_t *cfg)
{
  if (cfg == NULL)
  {
    return (int)UI_CONFIG_ERR_NULL;
  }
  if ((cfg->cols == 0U) || (cfg->cols > UI_CONFIG_MAX_CELLS) ||
      (cfg->rows == 0U) || (cfg->rows > UI_CONFIG_MAX_CELLS))
  {
    return (int)UI_CONFIG_ERR_GRID;
  }
  if ((cfg->cell_mm < UI_CONFIG_CELL_MIN_MM) ||
      (cfg->cell_mm > UI_CONFIG_CELL_MAX_MM))
  {
    return (int)UI_CONFIG_ERR_CELL;
  }
  if ((cfg->start_col < 1U) || (cfg->start_col > cfg->cols) ||
      (cfg->start_row < 1U) || (cfg->start_row > cfg->rows) ||
      (cfg->goal_col < 1U) || (cfg->goal_col > cfg->cols) ||
      (cfg->goal_row < 1U) || (cfg->goal_row > cfg->rows))
  {
    return (int)UI_CONFIG_ERR_CELLS;
  }
  if ((cfg->start_col == cfg->goal_col) && (cfg->start_row == cfg->goal_row))
  {
    return (int)UI_CONFIG_ERR_SAME;
  }
  if (cfg->heading > (uint8_t)FLOOD_NAV_WEST)
  {
    return (int)UI_CONFIG_ERR_HEADING;
  }
  if (cfg->crc != ui_config_crc(cfg))
  {
    return (int)UI_CONFIG_ERR_CRC;
  }
  return (int)UI_CONFIG_OK;
}

void ui_config_to_flood(const ui_config_t *cfg, flood_nav_config_t *out)
{
  if ((cfg == NULL) || (out == NULL))
  {
    return;
  }

  memset(out, 0, sizeof(*out));
  out->cols = (uint16_t)cfg->cols;
  out->rows = (uint16_t)cfg->rows;
  out->cell_mm = cfg->cell_mm;
  /* One cell of lookahead: re-plan at every cell centre.  Tying it to the cell
   * size means changing the cell size cannot leave a stale lookahead behind. */
  out->lookahead_mm = cfg->cell_mm;
  out->start.col = (uint16_t)cfg->start_col;
  out->start.row = (uint16_t)cfg->start_row;
  out->goal.col = (uint16_t)cfg->goal_col;
  out->goal.row = (uint16_t)cfg->goal_row;
  out->initial_heading = (flood_nav_direction_t)cfg->heading;
}

/* ------------------------------------------------------------------------- */
/* text                                                                       */
/* ------------------------------------------------------------------------- */
const char *ui_config_error_text(int code)
{
  switch (code)
  {
    case (int)UI_CONFIG_OK:          return "ok";
    case (int)UI_CONFIG_ERR_NULL:    return "no config";
    case (int)UI_CONFIG_ERR_GRID:    return "grid 1..32";
    case (int)UI_CONFIG_ERR_CELL:    return "cell 300..1000mm";
    case (int)UI_CONFIG_ERR_CELLS:   return "cell outside grid";
    case (int)UI_CONFIG_ERR_SAME:    return "start = exit";
    case (int)UI_CONFIG_ERR_HEADING: return "heading N/E/S/W";
    case (int)UI_CONFIG_ERR_CRC:     return "checksum bad";
    case (int)UI_CONFIG_ERR_FLASH:   return "flash write failed";
    default:                         return "error";
  }
}

const char *ui_config_preset_name(uint8_t preset)
{
  switch (preset)
  {
    case (uint8_t)UI_PRESET_CROSS3: return "CROSS3";
    case (uint8_t)UI_PRESET_MAZE5:  return "MAZE5";
    default:                        return "CUSTOM";
  }
}

const char *ui_config_preset_short(uint8_t preset)
{
  return ui_config_preset_name(preset);
}

/* ------------------------------------------------------------------------- */
/* the RAM copy                                                               */
/* ------------------------------------------------------------------------- */
void ui_config_set_ram(const ui_config_t *cfg)
{
  if (cfg == NULL)
  {
    return;
  }
  s_ram = *cfg;
}

const ui_config_t *ui_config_get(void)
{
  return &s_ram;
}

int ui_config_commit(const ui_config_t *cfg)
{
  ui_config_t copy;
  int rc;

  if (cfg == NULL)
  {
    return (int)UI_CONFIG_ERR_NULL;
  }

  copy = *cfg;
  copy.magic = UI_CONFIG_MAGIC;
  copy.crc = ui_config_crc(&copy);

  rc = ui_config_validate(&copy);
  if (rc != (int)UI_CONFIG_OK)
  {
    return rc;
  }

  /* Preset label bookkeeping: if the values no longer match the named preset,
   * say CUSTOM rather than lying about where the numbers came from. */
  {
    ui_config_t ref;

    ui_config_preset(&ref, copy.preset);
    if ((ref.cols != copy.cols) || (ref.rows != copy.rows) ||
        (ref.cell_mm != copy.cell_mm) ||
        (ref.start_col != copy.start_col) || (ref.start_row != copy.start_row) ||
        (ref.goal_col != copy.goal_col) || (ref.goal_row != copy.goal_row) ||
        (ref.heading != copy.heading))
    {
      copy.preset = (uint8_t)UI_PRESET_CUSTOM;
      copy.crc = ui_config_crc(&copy);
    }
  }

  s_ram = copy;
  return (int)UI_CONFIG_OK;
}
