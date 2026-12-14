/* Chip-independent 24Cxx I2C EEPROM Typed MTD Driver
 *
 * Strictly zero SoC/vendor HAL dependencies:
 *  - I2C transactions & ACK polling via <nuttx/typed/i2c.h>
 *  - Optional WP output line via <nuttx/typed/gpio.h>
 *  - Reuses OS_FAMILY_MTD (<nuttx/typed/backend/mtd.h>) with OS_MTD_CAP_NO_ERASE
 */
#include <nuttx/config.h>
#include <nuttx/spinlock.h>
#include <nuttx/typed/backend/mtd.h>
#include <nuttx/typed/driver.h>
#include <nuttx/typed/i2c.h>
#include <nuttx/typed/mtd.h>
#include <nuttx/typed/platform.h>
#include <nuttx/typed/types.h>
#include <at24cxx/at24cxx.h>

#if !defined(__NuttX__) || defined(CONFIG_OS_GPIO)
#  ifndef AT24CXX_FORCE_NO_GPIO
#    include <nuttx/typed/gpio.h>
#    define AT24CXX_HAVE_GPIO 1
#  else
#    define AT24CXX_HAVE_GPIO 0
#  endif
#else
#  define AT24CXX_HAVE_GPIO 0
#endif

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#define AT24CXX_MIN_TOTAL_BYTES 128u
#define AT24CXX_MAX_TOTAL_BYTES 131072u
#define AT24CXX_MIN_PAGE_BYTES  8u
#define AT24CXX_MAX_PAGE_BYTES  256u
#define AT24CXX_MAX_ADDR_SLOTS  8u
#define AT24CXX_MIN_I2C_ADDR    0x08u
#define AT24CXX_MAX_I2C_ADDR    0x77u
#define AT24CXX_MIN_WRITE_MS    1u
#define AT24CXX_MAX_WRITE_MS    50u

#define AT24CXX_TX_BUF_BYTES    (2u + AT24CXX_MAX_PAGE_BYTES) /* 258 B */
#define AT24CXX_MAX_READ_CHUNK  256u
#define AT24CXX_PROBE_WIRE_MS   50u
#define AT24CXX_CLOSE_MS        200u
#define AT24CXX_MIN_PAGE_TO_MS  60u
#define AT24CXX_BACKOFF_INIT_US 250u
#define AT24CXX_BACKOFF_MAX_US  500u

#define AT24_RES(c) ((os_result){ (uint16_t)(c), OS_DOMAIN_STORAGE, 0u, 0u })

typedef struct at24cxx_dev_state
{
  os_mtd_backend                       backend;
  const os_device_desc                *dev;
  const struct at24cxx_driver_config  *cfg;
  os_mtd_port                         *mtd_port;
  spinlock_t                           lock;
  os_mtd_info                          info;
  os_i2c                               i2c[AT24CXX_MAX_ADDR_SLOTS];
#if AT24CXX_HAVE_GPIO
  os_gpio                              wp_gpio;
#endif
  uint32_t                             block_bytes;
  uint8_t                              tx_buf[AT24CXX_TX_BUF_BYTES];
  uint8_t                              addr_count;
  uint8_t                              pending_block;
  bool                                 abort_requested;
  bool                                 in_io;
  bool                                 write_pending;
} at24cxx_dev_state;

_Static_assert(sizeof(at24cxx_dev_state) <= sizeof(at24cxx_priv_storage),
               "at24cxx_priv_storage too small for at24cxx_dev_state");
_Static_assert(_Alignof(at24cxx_dev_state) <= _Alignof(at24cxx_priv_storage),
               "at24cxx_priv_storage alignment insufficient");

static bool at24cxx_is_pow2(uint32_t value)
{
  return value != 0u && (value & (value - 1u)) == 0u;
}

static bool at24cxx_is_aborted(at24cxx_dev_state *st)
{
  irqstate_t flags;
  bool aborted;

  if (st->mtd_port != NULL && os_mtd_backend_is_closing(st->mtd_port))
    {
      return true;
    }

  flags = spin_lock_irqsave(&st->lock);
  aborted = st->abort_requested;
  spin_unlock_irqrestore(&st->lock, flags);
  return aborted;
}

static void at24cxx_io_enter(at24cxx_dev_state *st)
{
  irqstate_t flags = spin_lock_irqsave(&st->lock);
  st->in_io = true;
  st->abort_requested = false;
  spin_unlock_irqrestore(&st->lock, flags);
}

static void at24cxx_io_exit(at24cxx_dev_state *st)
{
  irqstate_t flags = spin_lock_irqsave(&st->lock);
  st->in_io = false;
  st->abort_requested = false;
  spin_unlock_irqrestore(&st->lock, flags);
}

static void at24cxx_encode_word_addr(uint8_t *dst,
                                     uint32_t word_off,
                                     uint8_t addr_bytes)
{
  if (addr_bytes == 2u)
    {
      dst[0] = (uint8_t)((word_off >> 8) & 0xFFu);
      dst[1] = (uint8_t)(word_off & 0xFFu);
    }
  else
    {
      dst[0] = (uint8_t)(word_off & 0xFFu);
    }
}

static os_result at24cxx_wait_write_ready(at24cxx_dev_state *st,
                                          os_i2c i2c,
                                          os_deadline caller_deadline)
{
  uint32_t page_timeout_ms = (uint32_t)st->cfg->write_cycle_ms * 4u + 40u;
  uint64_t page_limit_ns;
  uint32_t backoff_us = AT24CXX_BACKOFF_INIT_US;

  if (page_timeout_ms < AT24CXX_MIN_PAGE_TO_MS)
    {
      page_timeout_ms = AT24CXX_MIN_PAGE_TO_MS;
    }

  page_limit_ns = os_typed_deadline_after_ms(page_timeout_ms).monotonic_ns;

  for (;;)
    {
      os_deadline wire_dl;
      os_deadline probe_dl;
      os_result res;
      uint64_t now_ns;
      uint32_t wait_us;

      if (at24cxx_is_aborted(st))
        {
          return AT24_RES(OS_CANCELLED);
        }

      if (os_typed_deadline_expired(caller_deadline))
        {
          return AT24_RES(OS_TIMEOUT);
        }

      wire_dl  = os_typed_deadline_after_ms(AT24CXX_PROBE_WIRE_MS);
      probe_dl = (caller_deadline.monotonic_ns < wire_dl.monotonic_ns)
                   ? caller_deadline
                   : wire_dl;

      res = os_i2c_probe(i2c, probe_dl);
      if (res.code == OS_OK)
        {
          st->write_pending = false;
          st->pending_block = 0u;
          return OS_RESULT_OK;
        }

      if (res.code == OS_TIMEOUT)
        {
          if (os_typed_deadline_expired(caller_deadline))
            {
              return AT24_RES(OS_TIMEOUT);
            }
          return AT24_RES(OS_IO_ERROR);
        }

      if (!(res.code == OS_IO_ERROR &&
            os_i2c_result_detail(res) == OS_I2C_ERR_NACK_ADDR))
        {
          return res;
        }

      /* Sample clock once after completing a real NACK probe */
      now_ns = os_typed_now_ns();
      if (at24cxx_is_aborted(st))
        {
          return AT24_RES(OS_CANCELLED);
        }

      if (caller_deadline.monotonic_ns != UINT64_MAX &&
          now_ns >= caller_deadline.monotonic_ns)
        {
          return AT24_RES(OS_TIMEOUT);
        }

      if (now_ns >= page_limit_ns)
        {
          return AT24_RES(OS_IO_ERROR);
        }

      wait_us = backoff_us;
      if (caller_deadline.monotonic_ns != UINT64_MAX)
        {
          uint64_t rem_ns = caller_deadline.monotonic_ns - now_ns;
          if (rem_ns < (uint64_t)wait_us * UINT64_C(1000))
            {
              wait_us = (uint32_t)((rem_ns + UINT64_C(999)) / UINT64_C(1000));
            }
        }

      if (wait_us > 0u)
        {
          os_typed_sleep_us(wait_us);
        }

      if (backoff_us < AT24CXX_BACKOFF_MAX_US)
        {
          backoff_us = AT24CXX_BACKOFF_MAX_US;
        }
    }
}

static os_result at24cxx_drain_pending_write(at24cxx_dev_state *st,
                                             os_deadline deadline)
{
  if (!st->write_pending)
    {
      return OS_RESULT_OK;
    }

  if (st->pending_block >= st->addr_count ||
      st->i2c[st->pending_block].v == 0u)
    {
      return AT24_RES(OS_INVALID_ARGUMENT);
    }

  return at24cxx_wait_write_ready(st, st->i2c[st->pending_block], deadline);
}

static os_result at24cxx_mtd_open(os_mtd_backend *hw)
{
  at24cxx_dev_state *st = OS_CONTAINER_OF(hw, at24cxx_dev_state, backend);
  const struct at24cxx_driver_config *cfg = st->cfg;
  os_i2c handles[AT24CXX_MAX_ADDR_SLOTS];
#if AT24CXX_HAVE_GPIO
  os_gpio wp_handle = OS_GPIO_INVALID;
#endif
  uint8_t opened = 0u;
  uint8_t i;
  irqstate_t flags;
  os_result res = OS_RESULT_OK;

  if (st->addr_count < 1u || st->addr_count > AT24CXX_MAX_ADDR_SLOTS)
    {
      return AT24_RES(OS_INVALID_ARGUMENT);
    }

  memset(handles, 0, sizeof(handles));

  for (i = 0u; i < st->addr_count; i++)
    {
      os_i2c_slave_config slave_cfg;
      slave_cfg.addr = (uint16_t)(cfg->i2c_addr + i);
      res = os_i2c_open_device(st->dev->parent, &slave_cfg, &handles[i]);
      if (res.code != OS_OK)
        {
          goto fail;
        }
      opened = (uint8_t)(i + 1u);
    }

#if AT24CXX_HAVE_GPIO
  if (cfg->wp_gpio_dev != NULL)
    {
      res = os_gpio_open_device(cfg->wp_gpio_dev, &wp_handle);
      if (res.code != OS_OK)
        {
          goto fail;
        }

      res = os_gpio_write(wp_handle, OS_GPIO_ACTIVE);
      if (res.code != OS_OK)
        {
          goto fail;
        }
    }
#endif

  /* Commit opened handles; preserve st->write_pending across open()/close() */
  flags = spin_lock_irqsave(&st->lock);
  for (i = 0u; i < st->addr_count; i++)
    {
      st->i2c[i] = handles[i];
    }
#if AT24CXX_HAVE_GPIO
  st->wp_gpio = wp_handle;
#endif
  st->in_io = false;
  st->abort_requested = false;
  spin_unlock_irqrestore(&st->lock, flags);
  return OS_RESULT_OK;

fail:
#if AT24CXX_HAVE_GPIO
  if (wp_handle.v != 0u)
    {
      (void)os_gpio_write(wp_handle, OS_GPIO_ACTIVE);
      (void)os_gpio_close(wp_handle, OS_DEADLINE_MS(AT24CXX_CLOSE_MS));
    }
#endif
  for (i = 0u; i < opened; i++)
    {
      if (handles[i].v != 0u)
        {
          (void)os_i2c_close(handles[i], OS_DEADLINE_MS(AT24CXX_CLOSE_MS));
        }
    }
  return res;
}

static void at24cxx_mtd_close(os_mtd_backend *hw)
{
  at24cxx_dev_state *st = OS_CONTAINER_OF(hw, at24cxx_dev_state, backend);
  os_i2c handles[AT24CXX_MAX_ADDR_SLOTS];
#if AT24CXX_HAVE_GPIO
  os_gpio wp_handle;
#endif
  uint8_t count;
  uint8_t i;
  irqstate_t flags;

  memset(handles, 0, sizeof(handles));

  /* Snapshot and clear handles under lock; preserve st->write_pending so a
   * rapid close() -> open() -> read() within t_WR still drains hardware busy.
   */
  flags = spin_lock_irqsave(&st->lock);
  count = st->addr_count;
  if (count > AT24CXX_MAX_ADDR_SLOTS)
    {
      count = AT24CXX_MAX_ADDR_SLOTS;
    }
  for (i = 0u; i < count; i++)
    {
      handles[i] = st->i2c[i];
      st->i2c[i] = OS_I2C_INVALID;
    }
#if AT24CXX_HAVE_GPIO
  wp_handle = st->wp_gpio;
  st->wp_gpio = OS_GPIO_INVALID;
#endif
  st->in_io = false;
  st->abort_requested = false;
  spin_unlock_irqrestore(&st->lock, flags);

#if AT24CXX_HAVE_GPIO
  if (wp_handle.v != 0u)
    {
      (void)os_gpio_write(wp_handle, OS_GPIO_ACTIVE);
      (void)os_gpio_close(wp_handle, OS_DEADLINE_MS(AT24CXX_CLOSE_MS));
    }
#endif

  for (i = 0u; i < count; i++)
    {
      if (handles[i].v != 0u)
        {
          (void)os_i2c_close(handles[i], OS_DEADLINE_MS(AT24CXX_CLOSE_MS));
        }
    }
}

static void at24cxx_mtd_abort(os_mtd_backend *hw)
{
  at24cxx_dev_state *st = OS_CONTAINER_OF(hw, at24cxx_dev_state, backend);
  os_i2c handles[AT24CXX_MAX_ADDR_SLOTS];
  uint8_t count;
  uint8_t i;
  irqstate_t flags;

  flags = spin_lock_irqsave(&st->lock);
  if (st->in_io)
    {
      st->abort_requested = true;
    }
  count = st->addr_count;
  if (count > AT24CXX_MAX_ADDR_SLOTS)
    {
      count = AT24CXX_MAX_ADDR_SLOTS;
    }
  for (i = 0u; i < count; i++)
    {
      handles[i] = st->i2c[i];
    }
  spin_unlock_irqrestore(&st->lock, flags);

  for (i = 0u; i < count; i++)
    {
      if (handles[i].v != 0u)
        {
          (void)os_i2c_abort(handles[i]);
        }
    }
}

static os_result at24cxx_mtd_get_info(os_mtd_backend *hw, os_mtd_info *out)
{
  at24cxx_dev_state *st = OS_CONTAINER_OF(hw, at24cxx_dev_state, backend);

  if (out == NULL)
    {
      return AT24_RES(OS_INVALID_ARGUMENT);
    }

  *out = st->info;
  return OS_RESULT_OK;
}

static os_result at24cxx_mtd_read(os_mtd_backend *hw,
                                  uint64_t offset,
                                  uint8_t *buf,
                                  uint32_t len,
                                  os_deadline deadline)
{
  at24cxx_dev_state *st = OS_CONTAINER_OF(hw, at24cxx_dev_state, backend);
  const struct at24cxx_driver_config *cfg = st->cfg;
  const uint32_t addr_len = (uint32_t)cfg->addr_bytes;
  uint8_t addr_buf[2];
  uint32_t done = 0u;
  os_result res = OS_RESULT_OK;

  at24cxx_io_enter(st);

  if (buf == NULL ||
      len == 0u ||
      offset > st->info.total_bytes ||
      (uint64_t)len > (st->info.total_bytes - offset))
    {
      res = AT24_RES(OS_INVALID_ARGUMENT);
      goto out;
    }

  if (st->addr_count < 1u ||
      st->addr_count > AT24CXX_MAX_ADDR_SLOTS ||
      st->block_bytes == 0u)
    {
      res = AT24_RES(OS_INVALID_ARGUMENT);
      goto out;
    }

  if (at24cxx_is_aborted(st))
    {
      res = AT24_RES(OS_CANCELLED);
      goto out;
    }

  res = at24cxx_drain_pending_write(st, deadline);
  if (res.code != OS_OK)
    {
      goto out;
    }

  while (done < len)
    {
      uint32_t cur_addr;
      uint32_t block_idx;
      uint32_t word_off;
      uint32_t block_rem;
      uint32_t rem;
      uint32_t chunk;

      if (at24cxx_is_aborted(st))
        {
          res = AT24_RES(OS_CANCELLED);
          goto out;
        }

      if (os_typed_deadline_expired(deadline))
        {
          res = AT24_RES(OS_TIMEOUT);
          goto out;
        }

      cur_addr  = (uint32_t)(offset + (uint64_t)done);
      block_idx = cur_addr / st->block_bytes;
      word_off  = cur_addr % st->block_bytes;
      block_rem = st->block_bytes - word_off;
      rem       = len - done;
      chunk     = (rem < block_rem) ? rem : block_rem;
      if (chunk > AT24CXX_MAX_READ_CHUNK)
        {
          chunk = AT24CXX_MAX_READ_CHUNK;
        }

      if (block_idx >= st->addr_count || st->i2c[block_idx].v == 0u)
        {
          res = AT24_RES(OS_INVALID_ARGUMENT);
          goto out;
        }

      at24cxx_encode_word_addr(addr_buf, word_off, cfg->addr_bytes);
      res = os_i2c_write_read(st->i2c[block_idx],
                              addr_buf,
                              addr_len,
                              buf + done,
                              chunk,
                              deadline);
      if (res.code != OS_OK)
        {
          goto out;
        }

      done += chunk;
    }

out:
  at24cxx_io_exit(st);
  return res;
}

static os_result at24cxx_write_pages(at24cxx_dev_state *st,
                                     uint64_t offset,
                                     const uint8_t *src,
                                     uint64_t len,
                                     os_deadline deadline)
{
  const struct at24cxx_driver_config *cfg = st->cfg;
  const uint32_t page_size = (uint32_t)cfg->page_size;
  const uint32_t addr_len  = (uint32_t)cfg->addr_bytes;
  uint64_t written = 0u;
#if AT24CXX_HAVE_GPIO
  bool wp_unlocked = false;
#endif
  os_result res = OS_RESULT_OK;

  at24cxx_io_enter(st);

  if (len == 0u ||
      offset > st->info.total_bytes ||
      len > (st->info.total_bytes - offset))
    {
      res = AT24_RES(OS_INVALID_ARGUMENT);
      goto out;
    }

  if (st->addr_count < 1u ||
      st->addr_count > AT24CXX_MAX_ADDR_SLOTS ||
      page_size < AT24CXX_MIN_PAGE_BYTES ||
      page_size > AT24CXX_MAX_PAGE_BYTES ||
      st->block_bytes == 0u)
    {
      res = AT24_RES(OS_INVALID_ARGUMENT);
      goto out;
    }

  if (at24cxx_is_aborted(st))
    {
      res = AT24_RES(OS_CANCELLED);
      goto out;
    }

  /* Drain any unsettled prior t_WR while WP remains ACTIVE */
  res = at24cxx_drain_pending_write(st, deadline);
  if (res.code != OS_OK)
    {
      goto out;
    }

  if (at24cxx_is_aborted(st))
    {
      res = AT24_RES(OS_CANCELLED);
      goto out;
    }

  if (os_typed_deadline_expired(deadline))
    {
      res = AT24_RES(OS_TIMEOUT);
      goto out;
    }

#if AT24CXX_HAVE_GPIO
  if (st->wp_gpio.v != 0u)
    {
      res = os_gpio_write(st->wp_gpio, OS_GPIO_INACTIVE);
      if (res.code != OS_OK)
        {
          goto out;
        }
      wp_unlocked = true;
    }
#endif

  while (written < len)
    {
      uint32_t cur_addr;
      uint32_t block_idx;
      uint32_t word_off;
      uint32_t page_off;
      uint32_t page_rem;
      uint64_t rem;
      uint32_t chunk;

      if (at24cxx_is_aborted(st))
        {
          res = AT24_RES(OS_CANCELLED);
          goto out;
        }

      if (os_typed_deadline_expired(deadline))
        {
          res = AT24_RES(OS_TIMEOUT);
          goto out;
        }

      cur_addr  = (uint32_t)(offset + written);
      block_idx = cur_addr / st->block_bytes;
      word_off  = cur_addr % st->block_bytes;
      page_off  = cur_addr & (page_size - 1u);
      page_rem  = page_size - page_off;
      rem       = len - written;
      chunk     = (rem < (uint64_t)page_rem) ? (uint32_t)rem : page_rem;

      if (block_idx >= st->addr_count ||
          chunk == 0u ||
          chunk > AT24CXX_MAX_PAGE_BYTES ||
          st->i2c[block_idx].v == 0u)
        {
          res = AT24_RES(OS_INVALID_ARGUMENT);
          goto out;
        }

      at24cxx_encode_word_addr(st->tx_buf, word_off, cfg->addr_bytes);
      if (src != NULL)
        {
          memcpy(&st->tx_buf[addr_len], src + written, chunk);
        }
      else
        {
          memset(&st->tx_buf[addr_len], 0xFF, chunk);
        }

      res = os_i2c_write(st->i2c[block_idx],
                         st->tx_buf,
                         addr_len + chunk,
                         deadline);
      if (res.code == OS_OK ||
          res.code == OS_TIMEOUT ||
          res.code == OS_CANCELLED)
        {
          st->write_pending = true;
          st->pending_block = (uint8_t)block_idx;
        }

      if (res.code != OS_OK)
        {
          goto out;
        }

      res = at24cxx_wait_write_ready(st, st->i2c[block_idx], deadline);
      if (res.code != OS_OK)
        {
          goto out;
        }

      written += chunk;
    }

out:
#if AT24CXX_HAVE_GPIO
  if (wp_unlocked && st->wp_gpio.v != 0u)
    {
      os_result wp_res = os_gpio_write(st->wp_gpio, OS_GPIO_ACTIVE);
      if (res.code == OS_OK && wp_res.code != OS_OK)
        {
          res = wp_res;
        }
    }
#endif
  at24cxx_io_exit(st);
  return res;
}

static os_result at24cxx_mtd_write(os_mtd_backend *hw,
                                   uint64_t offset,
                                   const uint8_t *buf,
                                   uint32_t len,
                                   os_deadline deadline)
{
  at24cxx_dev_state *st = OS_CONTAINER_OF(hw, at24cxx_dev_state, backend);

  if (buf == NULL || len == 0u)
    {
      return AT24_RES(OS_INVALID_ARGUMENT);
    }

  return at24cxx_write_pages(st, offset, buf, (uint64_t)len, deadline);
}

static os_result at24cxx_mtd_erase(os_mtd_backend *hw,
                                   uint64_t offset,
                                   uint64_t len,
                                   os_deadline deadline)
{
  at24cxx_dev_state *st = OS_CONTAINER_OF(hw, at24cxx_dev_state, backend);

  if (st->info.erase_size == 0u ||
      (offset % (uint64_t)st->info.erase_size) != 0u ||
      (len % (uint64_t)st->info.erase_size) != 0u)
    {
      return AT24_RES(OS_ALIGNMENT_ERROR);
    }

  return at24cxx_write_pages(st, offset, NULL, len, deadline);
}

static const os_mtd_backend_ops g_at24cxx_mtd_ops =
{
  .open      = at24cxx_mtd_open,
  .close     = at24cxx_mtd_close,
  .abort     = at24cxx_mtd_abort,
  .get_info  = at24cxx_mtd_get_info,
  .read      = at24cxx_mtd_read,
  .write     = at24cxx_mtd_write,
  .erase     = at24cxx_mtd_erase,
  .xip_enter = NULL,
  .xip_exit  = NULL
};

static os_result at24cxx_probe(const os_device_desc *dev,
                               const struct at24cxx_driver_config *cfg)
{
  at24cxx_dev_state *st;
  uint32_t block_bytes;
  uint32_t addr_count;

  if (dev == NULL || cfg == NULL || dev->parent == NULL)
    {
      return AT24_RES(OS_INVALID_ARGUMENT);
    }

  if (dev->family != OS_FAMILY_MTD)
    {
      return AT24_RES(OS_TYPE_MISMATCH);
    }

  if (dev->drv_priv == 0u)
    {
      return AT24_RES(OS_UNAVAILABLE);
    }

  if (dev->parent->family != OS_FAMILY_I2C)
    {
      return AT24_RES(OS_TYPE_MISMATCH);
    }

  if (dev->parent->state != OS_DEVICE_STATE_READY)
    {
      return AT24_RES(OS_DEPENDENCY_FAILED);
    }

  if (cfg->addr_bytes != 1u && cfg->addr_bytes != 2u)
    {
      return AT24_RES(OS_INVALID_ARGUMENT);
    }

  if (cfg->total_bytes < AT24CXX_MIN_TOTAL_BYTES ||
      cfg->total_bytes > AT24CXX_MAX_TOTAL_BYTES ||
      !at24cxx_is_pow2(cfg->total_bytes))
    {
      return AT24_RES(OS_INVALID_ARGUMENT);
    }

  if (cfg->page_size < AT24CXX_MIN_PAGE_BYTES ||
      cfg->page_size > AT24CXX_MAX_PAGE_BYTES ||
      !at24cxx_is_pow2(cfg->page_size))
    {
      return AT24_RES(OS_INVALID_ARGUMENT);
    }

  block_bytes = (cfg->addr_bytes == 1u) ? 256u : 65536u;
  if ((uint32_t)cfg->page_size > cfg->total_bytes ||
      (uint32_t)cfg->page_size > block_bytes)
    {
      return AT24_RES(OS_INVALID_ARGUMENT);
    }

  addr_count = (cfg->total_bytes <= block_bytes)
                 ? 1u
                 : (cfg->total_bytes / block_bytes);
  if (addr_count < 1u ||
      addr_count > AT24CXX_MAX_ADDR_SLOTS ||
      !at24cxx_is_pow2(addr_count))
    {
      return AT24_RES(OS_INVALID_ARGUMENT);
    }

  if (((uint32_t)cfg->i2c_addr & (addr_count - 1u)) != 0u ||
      cfg->i2c_addr < AT24CXX_MIN_I2C_ADDR ||
      (uint32_t)cfg->i2c_addr + addr_count - 1u > AT24CXX_MAX_I2C_ADDR)
    {
      return AT24_RES(OS_INVALID_ARGUMENT);
    }

  if (cfg->write_cycle_ms < AT24CXX_MIN_WRITE_MS ||
      cfg->write_cycle_ms > AT24CXX_MAX_WRITE_MS)
    {
      return AT24_RES(OS_INVALID_ARGUMENT);
    }

  /* Validate optional WP GPIO and enforce safe ACTIVE (write-protected) state */
  if (cfg->wp_gpio_dev != NULL)
    {
#if AT24CXX_HAVE_GPIO
      os_gpio tmp_wp = OS_GPIO_INVALID;
      os_gpio_info wp_info;
      os_result wp_res;

      if (cfg->wp_gpio_dev->family != OS_FAMILY_GPIO)
        {
          return AT24_RES(OS_TYPE_MISMATCH);
        }

      if (cfg->wp_gpio_dev->state != OS_DEVICE_STATE_READY)
        {
          return AT24_RES(OS_DEPENDENCY_FAILED);
        }

      OS_TRY(os_gpio_open_device(cfg->wp_gpio_dev, &tmp_wp));
      memset(&wp_info, 0, sizeof(wp_info));
      wp_res = os_gpio_get_info(tmp_wp, &wp_info);
      if (wp_res.code == OS_OK && wp_info.direction != OS_GPIO_DIR_OUTPUT)
        {
          wp_res = AT24_RES(OS_INVALID_ARGUMENT);
        }

      if (wp_res.code == OS_OK)
        {
          wp_res = os_gpio_write(tmp_wp, OS_GPIO_ACTIVE);
        }

      (void)os_gpio_close(tmp_wp, OS_DEADLINE_MS(AT24CXX_CLOSE_MS));
      if (wp_res.code != OS_OK)
        {
          return wp_res;
        }
#else
      return AT24_RES(OS_UNSUPPORTED);
#endif
    }

  /* Presence probe on base_addr with hot-reset NACK_ADDR retry (up to 2 retries) */
  {
    os_i2c_slave_config slave_cfg;
    os_i2c tmp_i2c = OS_I2C_INVALID;
    os_result probe_res = AT24_RES(OS_NOT_FOUND);
    uint32_t attempt;

    slave_cfg.addr = cfg->i2c_addr;
    OS_TRY(os_i2c_open_device(dev->parent, &slave_cfg, &tmp_i2c));

    for (attempt = 0u; attempt < 3u; attempt++)
      {
        probe_res = os_i2c_probe(tmp_i2c, OS_DEADLINE_MS(AT24CXX_PROBE_WIRE_MS));
        if (probe_res.code == OS_OK)
          {
            break;
          }

        if (!(probe_res.code == OS_IO_ERROR &&
              os_i2c_result_detail(probe_res) == OS_I2C_ERR_NACK_ADDR))
          {
            break;
          }

        if (attempt < 2u)
          {
            os_typed_sleep_us((uint32_t)cfg->write_cycle_ms * 1000u);
          }
      }

    (void)os_i2c_close(tmp_i2c, OS_DEADLINE_MS(AT24CXX_CLOSE_MS));

    if (probe_res.code != OS_OK)
      {
        if (probe_res.code == OS_IO_ERROR &&
            os_i2c_result_detail(probe_res) == OS_I2C_ERR_NACK_ADDR)
          {
            return AT24_RES(OS_NOT_FOUND);
          }
        return probe_res;
      }
  }

  st = (at24cxx_dev_state *)(uintptr_t)dev->drv_priv;
  memset(st, 0, sizeof(*st));
  spin_lock_init(&st->lock);

  st->backend.ops     = &g_at24cxx_mtd_ops;
  st->dev             = dev;
  st->cfg             = cfg;
  st->block_bytes     = block_bytes;
  st->addr_count      = (uint8_t)addr_count;
  st->info.total_bytes = cfg->total_bytes;
  st->info.erase_size  = cfg->page_size;
  st->info.page_size   = cfg->page_size;
  st->info.jedec_id    = 0u;
  st->info.xip_base    = 0u;
  st->info.caps        = OS_MTD_CAP_NO_ERASE;

  if (os_mtd_register_device(dev, &st->backend).code != OS_OK)
    {
      return AT24_RES(OS_NO_MEMORY);
    }

  st->mtd_port = __atomic_load_n(&st->backend.owner, __ATOMIC_ACQUIRE);

  return OS_RESULT_OK;
}

OS_DRIVER_WITH_PRIV(at24cxx_driver,
                    struct at24cxx_driver_config,
                    at24cxx_priv_storage,
                    at24cxx_probe);
