/* -----------------------------------------------------------------------------
 * menu.c - the map-parameter editor.  No HAL, no I2C, no RTOS.  See menu.h.
 *
 * WHY THE RENDERING IS PART OF THIS FILE: a menu whose text is assembled by the
 * display task cannot be tested without a panel.  Here the state machine and
 * the text it produces are the same object, so a host test can press PREV four
 * times and assert the exact string that would have been on the glass.
 * -------------------------------------------------------------------------- */

#include "menu.h"

#include <stdio.h>
#include <string.h>

static const char *const s_item_names[MENU_ITEM_COUNT] =
{
  "PRESET", "COLS", "ROWS", "CELL", "START", "HEADING", "EXIT"
};

static const char *const s_item_hints[MENU_ITEM_COUNT] =
{
  "fills the form", "1..32", "1..32", "300..1000mm",
  "col,row + heading", "N E S W", "exit cell"
};

static const char *const s_heading_names[4] = { "N", "E", "S", "W" };

const char *menu_item_name(uint8_t item)
{
  if (item >= (uint8_t)MENU_ITEM_COUNT)
  {
    return "?";
  }
  return s_item_names[item];
}

/* Keep the working copy self-consistent: clamp the two cells into the grid and
 * refresh the CRC so validate() can be called at any moment. */
static void menu_touch(menu_t *m, uint8_t keep_preset)
{
  ui_config_t *c = &m->cfg;

  if (c->start_col < 1U) { c->start_col = 1U; }
  if (c->start_col > c->cols) { c->start_col = c->cols; }
  if (c->start_row < 1U) { c->start_row = 1U; }
  if (c->start_row > c->rows) { c->start_row = c->rows; }
  if (c->goal_col < 1U) { c->goal_col = 1U; }
  if (c->goal_col > c->cols) { c->goal_col = c->cols; }
  if (c->goal_row < 1U) { c->goal_row = 1U; }
  if (c->goal_row > c->rows) { c->goal_row = c->rows; }

  if (keep_preset == 0U)
  {
    c->preset = (uint8_t)UI_PRESET_CUSTOM;
  }
  c->magic = UI_CONFIG_MAGIC;
  c->crc = ui_config_crc(c);
}


static void menu_step_cell(ui_config_t *c, uint8_t is_goal, int8_t step)
{
  uint16_t cols = c->cols;
  uint16_t rows = c->rows;
  uint16_t total = (uint16_t)(cols * rows);
  uint8_t col = (is_goal != 0U) ? c->goal_col : c->start_col;
  uint8_t row = (is_goal != 0U) ? c->goal_row : c->start_row;
  uint16_t idx;
  uint16_t next;

  if (total == 0U)
  {
    return;
  }

  idx = (uint16_t)(((uint16_t)(row - 1U) * cols) + (uint16_t)(col - 1U));
  /* Wrap, so one key held down walks the whole grid instead of sticking at the
   * edge.  The grid is at most 32x32, so the cast is safe. */
  next = (uint16_t)((idx + total + (uint16_t)step) % total);

  if (is_goal != 0U)
  {
    c->goal_row = (uint8_t)((next / cols) + 1U);
    c->goal_col = (uint8_t)((next % cols) + 1U);
  }
  else
  {
    c->start_row = (uint8_t)((next / cols) + 1U);
    c->start_col = (uint8_t)((next % cols) + 1U);
  }
}

/* Two presets, so both directions toggle.  From CUSTOM the next preset is
 * MAZE5, because that is the field the project runs on. */
static void menu_preset_step(menu_t *m, int8_t step)
{
  uint8_t next;

  (void)step;
  next = (m->cfg.preset == (uint8_t)UI_PRESET_MAZE5)
         ? (uint8_t)UI_PRESET_CROSS3
         : (uint8_t)UI_PRESET_MAZE5;

  ui_config_preset(&m->cfg, next);
  menu_touch(m, 1U);
}

void menu_init(menu_t *m, const ui_config_t *cfg)
{
  if (m == NULL)
  {
    return;
  }

  memset(m, 0, sizeof(*m));
  if (cfg != NULL)
  {
    m->cfg = *cfg;
  }
  else
  {
    ui_config_preset(&m->cfg, (uint8_t)UI_CONFIG_DEFAULT_PRESET);
  }
  m->item = 0U;
  m->top = 0U;
  m->error = 0;
  m->action = (uint8_t)MENU_ACTION_NONE;
  menu_touch(m, 1U);
}

static void menu_change(menu_t *m, int8_t step)
{
  ui_config_t *c = &m->cfg;

  switch ((menu_item_t)m->item)
  {
    case MENU_ITEM_PRESET:
      menu_preset_step(m, step);
      return;   /* the preset carries its own label + touch */

    case MENU_ITEM_COLS:
      c->cols = (uint8_t)((int)c->cols + step);
      if (c->cols < 1U) { c->cols = 1U; }
      if (c->cols > UI_CONFIG_MAX_CELLS) { c->cols = UI_CONFIG_MAX_CELLS; }
      break;

    case MENU_ITEM_ROWS:
      c->rows = (uint8_t)((int)c->rows + step);
      if (c->rows < 1U) { c->rows = 1U; }
      if (c->rows > UI_CONFIG_MAX_CELLS) { c->rows = UI_CONFIG_MAX_CELLS; }
      break;

    case MENU_ITEM_CELL:
      if (step > 0)
      {
        uint16_t next = (uint16_t)(c->cell_mm + UI_CONFIG_CELL_STEP_MM);
        c->cell_mm = (next > UI_CONFIG_CELL_MAX_MM) ? UI_CONFIG_CELL_MAX_MM : next;
      }
      else
      {
        c->cell_mm = (c->cell_mm < (UI_CONFIG_CELL_MIN_MM + UI_CONFIG_CELL_STEP_MM))
                     ? UI_CONFIG_CELL_MIN_MM
                     : (uint16_t)(c->cell_mm - UI_CONFIG_CELL_STEP_MM);
      }
      break;

    case MENU_ITEM_START:
      menu_step_cell(c, 0U, step);
      break;

    case MENU_ITEM_HEADING:
      c->heading = (uint8_t)(((int)c->heading + step + 4) % 4);
      break;

    case MENU_ITEM_GOAL:
      menu_step_cell(c, 1U, step);
      break;

    default:
      return;
  }

  menu_touch(m, 0U);
}

void menu_key(menu_t *m, btn_id_t key, uint8_t ev)
{
  if (m == NULL)
  {
    return;
  }

  /* Long OK is the only long press the editor uses: it leaves without saving.
   * Everything else is acted on at the moment of the press. */
  if (ev == BTN_EV_LONG)
  {
    if (key == BTN_OK)
    {
      m->action = (uint8_t)MENU_ACTION_CANCEL;
    }
    return;
  }

  switch (key)
  {
    case BTN_PREV:
      menu_change(m, -1);
      break;

    case BTN_NEXT:
      menu_change(m, +1);
      break;

    case BTN_SEL:
      m->item = (uint8_t)((m->item + 1U) % (uint8_t)MENU_ITEM_COUNT);
      m->error = 0;
      /* Keep the selection inside the five-row window. */
      if (m->item < m->top)
      {
        m->top = m->item;
      }
      else if (m->item >= (uint8_t)(m->top + MENU_WINDOW))
      {
        m->top = (uint8_t)(m->item - (MENU_WINDOW - 1U));
      }
      break;

    case BTN_OK:
    {
      int rc = ui_config_validate(&m->cfg);

      if (rc != (int)UI_CONFIG_OK)
      {
        m->error = (int8_t)rc;
        break;
      }
      m->error = 0;
      m->action = (uint8_t)MENU_ACTION_SAVE_START;
      break;
    }

    default:
      break;
  }
}

void menu_render(menu_t *m)
{
  uint8_t row;
  uint8_t i;

  if (m == NULL)
  {
    return;
  }

  for (row = 0U; row < MENU_LINES; row++)
  {
    m->line[row][0] = '\0';
  }

  (void)snprintf(m->line[0], MENU_LINE_LEN + 1U, "CFG %s %ux%u",
                 ui_config_preset_short(m->cfg.preset),
                 (unsigned)m->cfg.cols, (unsigned)m->cfg.rows);

  for (i = 0U; i < MENU_WINDOW; i++)
  {
    uint8_t idx = (uint8_t)(m->top + i);
    char value[10];

    row = (uint8_t)(1U + i);
    if (idx >= (uint8_t)MENU_ITEM_COUNT)
    {
      continue;
    }

    switch ((menu_item_t)idx)
    {
      case MENU_ITEM_PRESET:
        (void)snprintf(value, sizeof(value), "%s", ui_config_preset_short(m->cfg.preset));
        break;
      case MENU_ITEM_COLS:
        (void)snprintf(value, sizeof(value), "%u", (unsigned)m->cfg.cols);
        break;
      case MENU_ITEM_ROWS:
        (void)snprintf(value, sizeof(value), "%u", (unsigned)m->cfg.rows);
        break;
      case MENU_ITEM_CELL:
        (void)snprintf(value, sizeof(value), "%umm", (unsigned)m->cfg.cell_mm);
        break;
      case MENU_ITEM_START:
        (void)snprintf(value, sizeof(value), "%u,%u",
                       (unsigned)m->cfg.start_col, (unsigned)m->cfg.start_row);
        break;
      case MENU_ITEM_HEADING:
        (void)snprintf(value, sizeof(value), "%s",
                       s_heading_names[m->cfg.heading & 3U]);
        break;
      case MENU_ITEM_GOAL:
        (void)snprintf(value, sizeof(value), "%u,%u",
                       (unsigned)m->cfg.goal_col, (unsigned)m->cfg.goal_row);
        break;
      default:
        value[0] = '\0';
        break;
    }

    (void)snprintf(m->line[row], MENU_LINE_LEN + 1U, "%c%-6s %s",
                   (idx == m->item) ? '>' : ' ', s_item_names[idx], value);
  }

  /* Row 6: the error wins, because it is the thing the operator must fix. */
  if (m->error != 0)
  {
    (void)snprintf(m->line[6], MENU_LINE_LEN + 1U, "%s",
                   ui_config_error_text((int)m->error));
  }
  else if (m->item < (uint8_t)MENU_ITEM_COUNT)
  {
    (void)snprintf(m->line[6], MENU_LINE_LEN + 1U, "%s", s_item_hints[m->item]);
  }

  (void)snprintf(m->line[7], MENU_LINE_LEN + 1U, "SEL  -/+  OK=GO");
}

uint8_t menu_cursor_row(const menu_t *m)
{
  uint8_t row;

  if (m == NULL)
  {
    return 0xFFU;
  }
  if ((m->item < m->top) || (m->item >= (uint8_t)(m->top + MENU_WINDOW)))
  {
    return 0xFFU;
  }
  row = (uint8_t)(1U + (m->item - m->top));
  return (row < MENU_LINES) ? row : 0xFFU;
}

uint8_t menu_take_action(menu_t *m)
{
  uint8_t action;

  if (m == NULL)
  {
    return (uint8_t)MENU_ACTION_NONE;
  }
  action = m->action;
  m->action = (uint8_t)MENU_ACTION_NONE;
  return action;
}
