/* -----------------------------------------------------------------------------
 * ui_config_store.c - persistence for ui_config_t, log-structured in one flash
 * sector.  The ONLY file that writes flash.
 *
 * WHY A LOG AND NOT "erase then write"
 * ------------------------------------
 * The last 128 KB sector (sector 7 on this 512 KB part, 0x08060000) is spare:
 * the image is ~115 KB, i.e. it ends far below.  STM32F4 flash bits can only go
 * 1 -> 0 without an erase, and erasing a 128 KB sector takes **1-2 s**, during
 * which the CPU cannot execute from flash at all.  Doing that on every "save"
 * would freeze the whole system (and, once the IWDG exists, reset it).
 *
 * So the sector is used as an append-only log of 20-byte records: a save writes
 * the next record (a few microseconds), and the sector is only erased once every
 * ~6500 saves, when it is full.  Boot scans the log for the newest record with a
 * good CRC.  A power cut can therefore lose at most the last save, never the
 * whole configuration and never a half-record (the CRC rejects it).
 *
 * INTERACTION WITH THE RTOS: save from the UI task, with the motors stopped.
 * The erase case stalls every task; the caller reports it on the console.
 * -------------------------------------------------------------------------- */

#include "ui_config.h"

#if UI_CONFIG_FLASH

#include "main.h"
#include "wdg.h"
#include <string.h>

/* Sector 7 of the STM32F446RE: 0x08060000, 128 KB.  Kept out of the linker
 * script's used region on purpose - if the image ever grows past 384 KB this
 * must move or the store must be disabled (UI_CONFIG_FLASH 0). */
#define UI_CONFIG_FLASH_BASE    0x08060000UL
#define UI_CONFIG_FLASH_SIZE    0x20000UL
#define UI_CONFIG_FLASH_SECTOR  FLASH_SECTOR_7

static uint32_t s_next_offset;   /* byte offset of the next free record */
static uint32_t s_last_seq;      /* seq of the newest valid record      */
static uint8_t  s_have_log;

static const ui_config_t *ui_config_at(uint32_t offset)
{
  return (const ui_config_t *)(UI_CONFIG_FLASH_BASE + offset);
}

static uint8_t ui_config_record_ok(const ui_config_t *rec)
{
  if (rec->magic != UI_CONFIG_MAGIC)
  {
    return 0U;
  }
  if (rec->crc != ui_config_crc(rec))
  {
    return 0U;
  }
  /* A record can pass the CRC and still be nonsense (e.g. written by an older
   * build with different rules); validation is the second gate. */
  return (ui_config_validate(rec) == (int)UI_CONFIG_OK) ? 1U : 0U;
}

int ui_config_store_load(ui_config_t *out)
{
  uint32_t offset = 0U;
  uint32_t best_offset = 0U;
  uint32_t best_seq = 0U;
  uint8_t  found = 0U;

  if (out == NULL)
  {
    return (int)UI_CONFIG_ERR_NULL;
  }

  while ((offset + sizeof(ui_config_t)) <= UI_CONFIG_FLASH_SIZE)
  {
    const ui_config_t *rec = ui_config_at(offset);

    if (rec->magic != UI_CONFIG_MAGIC)
    {
      break;   /* end of the log: erased or the next write never happened */
    }
    if (ui_config_record_ok(rec) != 0U)
    {
      if ((found == 0U) || (rec->seq >= best_seq))
      {
        best_seq = rec->seq;
        best_offset = offset;
        found = 1U;
      }
    }
    offset += (uint32_t)sizeof(ui_config_t);
  }

  s_next_offset = offset;
  s_last_seq = found ? best_seq : 0U;
  s_have_log = found;

  if (found == 0U)
  {
    return (int)UI_CONFIG_ERR_CRC;   /* nothing stored yet: caller uses a preset */
  }
  ui_config_load_record(out, ui_config_at(best_offset));
  return (int)UI_CONFIG_OK;
}

static int ui_config_erase(void)
{
  FLASH_EraseInitTypeDef erase;
  uint32_t bad_sector = 0U;
  HAL_StatusTypeDef st;

  erase.TypeErase = FLASH_TYPEERASE_SECTORS;
  erase.Sector = UI_CONFIG_FLASH_SECTOR;
  erase.NbSectors = 1U;
  erase.VoltageRange = FLASH_VOLTAGE_RANGE_3;

  (void)HAL_FLASH_Unlock();
  __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_EOP | FLASH_FLAG_OPERR | FLASH_FLAG_WRPERR |
                         FLASH_FLAG_PGAERR | FLASH_FLAG_PGPERR | FLASH_FLAG_PGSERR);
  /* REFACTOR A4: a sector erase freezes the core for 1-2 s (code runs from
   * the same flash bank); stretch the watchdog across it. */
  wdg_long_stall_begin();
  st = HAL_FLASHEx_Erase(&erase, &bad_sector);
  wdg_long_stall_end();
  (void)HAL_FLASH_Lock();

  if (st != HAL_OK)
  {
    return (int)UI_CONFIG_ERR_FLASH;
  }
  s_next_offset = 0U;
  s_last_seq = 0U;
  return (int)UI_CONFIG_OK;
}

int ui_config_store_save(const ui_config_t *cfg)
{
  ui_config_t copy;
  uint32_t words[sizeof(ui_config_t) / 4U];
  uint32_t addr;
  uint32_t i;
  int rc;

  if (cfg == NULL)
  {
    return (int)UI_CONFIG_ERR_NULL;
  }

  copy = *cfg;
  copy.magic = UI_CONFIG_MAGIC;
  copy.seq = s_last_seq + 1U;
  copy.crc = ui_config_crc(&copy);

  rc = ui_config_validate(&copy);
  if (rc != (int)UI_CONFIG_OK)
  {
    return rc;
  }

  /* Full sector: only now is an erase necessary. */
  if ((s_next_offset + sizeof(ui_config_t)) > UI_CONFIG_FLASH_SIZE)
  {
    rc = ui_config_erase();
    if (rc != (int)UI_CONFIG_OK)
    {
      return rc;
    }
  }

  memcpy(words, &copy, sizeof(copy));
  addr = UI_CONFIG_FLASH_BASE + s_next_offset;

  (void)HAL_FLASH_Unlock();
  __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_EOP | FLASH_FLAG_OPERR | FLASH_FLAG_WRPERR |
                         FLASH_FLAG_PGAERR | FLASH_FLAG_PGPERR | FLASH_FLAG_PGSERR);

  for (i = 0U; i < (sizeof(copy) / 4U); i++)
  {
    if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, addr + (i * 4U), words[i]) != HAL_OK)
    {
      (void)HAL_FLASH_Lock();
      return (int)UI_CONFIG_ERR_FLASH;
    }
  }
  (void)HAL_FLASH_Lock();

  /* Read back: a write that "succeeded" but does not read back is not a stored
   * configuration, and the caller must be told so rather than silently keep a
   * RAM-only copy that disappears at the next power cycle. */
  if (memcmp(ui_config_at(s_next_offset), &copy, sizeof(copy)) != 0)
  {
    return (int)UI_CONFIG_ERR_FLASH;
  }

  s_next_offset += (uint32_t)sizeof(copy);
  s_last_seq = copy.seq;
  s_have_log = 1U;
  return (int)UI_CONFIG_OK;
}

uint8_t ui_config_store_present(void)
{
  return s_have_log;
}

#else  /* UI_CONFIG_FLASH == 0 */

int ui_config_store_load(ui_config_t *out)
{
  (void)out;
  return (int)UI_CONFIG_ERR_CRC;   /* nothing persists */
}

int ui_config_store_save(const ui_config_t *cfg)
{
  (void)cfg;
  return (int)UI_CONFIG_ERR_FLASH;
}

uint8_t ui_config_store_present(void)
{
  return 0U;
}

#endif /* UI_CONFIG_FLASH */
