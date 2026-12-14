/* Chip-independent Winbond W25Qxx SPI NOR Flash Typed MTD Driver */
#include <nuttx/config.h>
#include <nuttx/spinlock.h>
#include <nuttx/typed/backend/mtd.h>
#include <nuttx/typed/driver.h>
#include <nuttx/typed/platform.h>
#include <nuttx/typed/spi.h>
#include <nuttx/typed/types.h>
#include <w25qxx/w25qxx.h>

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#define W25QXX_SECTOR_BYTES    4096u
#define W25QXX_PAGE_BYTES      256u
#define W25QXX_ADDR_4B_LIMIT   UINT64_C(0x1000000)

#define W25QXX_CMD_WRITE_EN    0x06u
#define W25QXX_CMD_READ_SR1    0x05u
#define W25QXX_CMD_JEDEC_ID    0x9Fu
#define W25QXX_CMD_READ_3B     0x03u
#define W25QXX_CMD_READ_4B     0x13u
#define W25QXX_CMD_PAGE_PRG_3B 0x02u
#define W25QXX_CMD_PAGE_PRG_4B 0x12u
#define W25QXX_CMD_SEC_ERS_3B  0x20u
#define W25QXX_CMD_SEC_ERS_4B  0x21u

#define W25QXX_SR1_BUSY        0x01u

#define W25_RES(c) ((os_result){ (c), OS_DOMAIN_STORAGE, 0u, 0u })

typedef struct w25qxx_dev_state
{
  os_mtd_backend                       backend;
  const os_device_desc                *dev;
  const struct w25qxx_driver_config   *cfg;
  os_mtd_port                         *mtd_port;
  spinlock_t                           lock;
  os_spi_slave_config                  slave_cfg;
  os_spi                               spi;
  os_mtd_info                          info;
  bool                                 use_4byte_addr;
  bool                                 session_open;
  bool                                 abort_requested;
  bool                                 in_io;
  bool                                 busy_pending;
  bool                                 probed;
} w25qxx_dev_state;

_Static_assert(sizeof(w25qxx_dev_state) <= sizeof(w25qxx_priv_storage),
               "w25qxx_priv_storage too small");
_Static_assert(_Alignof(w25qxx_dev_state) <= _Alignof(w25qxx_priv_storage),
               "w25qxx_priv_storage alignment insufficient");

static uint32_t encode_cmd_addr(uint8_t *hdr,
                                uint8_t cmd_3b,
                                uint8_t cmd_4b,
                                uint64_t addr,
                                bool use_4byte)
{
  if (use_4byte)
    {
      hdr[0] = cmd_4b;
      hdr[1] = (uint8_t)((addr >> 24) & 0xFFu);
      hdr[2] = (uint8_t)((addr >> 16) & 0xFFu);
      hdr[3] = (uint8_t)((addr >> 8) & 0xFFu);
      hdr[4] = (uint8_t)(addr & 0xFFu);
      return 5u;
    }

  hdr[0] = cmd_3b;
  hdr[1] = (uint8_t)((addr >> 16) & 0xFFu);
  hdr[2] = (uint8_t)((addr >> 8) & 0xFFu);
  hdr[3] = (uint8_t)(addr & 0xFFu);
  return 4u;
}

static os_result w25qxx_read_jedec(os_spi spi,
                                   os_deadline deadline,
                                   uint8_t out_id[3])
{
  uint8_t cmd = W25QXX_CMD_JEDEC_ID;
  os_spi_transfer_desc segs[2];

  memset(out_id, 0, 3u);
  segs[0].tx_buf = &cmd;
  segs[0].rx_buf = NULL;
  segs[0].len = 1u;
  segs[0].keep_cs_active = true;

  segs[1].tx_buf = NULL;
  segs[1].rx_buf = out_id;
  segs[1].len = 3u;
  segs[1].keep_cs_active = false;

  return os_spi_transfer_seq(spi, segs, 2u, deadline);
}

static os_result w25qxx_write_enable(os_spi spi, os_deadline deadline)
{
  uint8_t cmd = W25QXX_CMD_WRITE_EN;
  return os_spi_send(spi, &cmd, 1u, deadline);
}

static bool w25qxx_is_aborted(w25qxx_dev_state *st)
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

static void w25qxx_io_enter(w25qxx_dev_state *st)
{
  irqstate_t flags = spin_lock_irqsave(&st->lock);
  st->in_io = true;
  st->abort_requested = false;
  spin_unlock_irqrestore(&st->lock, flags);
}

static void w25qxx_io_exit(w25qxx_dev_state *st)
{
  irqstate_t flags = spin_lock_irqsave(&st->lock);
  st->in_io = false;
  st->abort_requested = false;
  spin_unlock_irqrestore(&st->lock, flags);
}

static os_result w25qxx_wait_ready(w25qxx_dev_state *st,
                                   os_spi spi,
                                   os_deadline deadline)
{
  uint8_t cmd = W25QXX_CMD_READ_SR1;
  uint8_t sr1 = W25QXX_SR1_BUSY;
  uint32_t polls = 0u;
  uint32_t backoff_us = 50u;
  os_spi_transfer_desc segs[2];

  segs[0].tx_buf = &cmd;
  segs[0].rx_buf = NULL;
  segs[0].len = 1u;
  segs[0].keep_cs_active = true;

  segs[1].tx_buf = NULL;
  segs[1].rx_buf = &sr1;
  segs[1].len = 1u;
  segs[1].keep_cs_active = false;

  for (;;)
    {
      os_result res;
      uint64_t now_ns = 0u;

      if (st != NULL && w25qxx_is_aborted(st))
        {
          return W25_RES(OS_CANCELLED);
        }

      res = os_spi_transfer_seq(spi, segs, 2u, deadline);
      if (res.code != OS_OK)
        {
          return res;
        }

      if ((sr1 & W25QXX_SR1_BUSY) == 0u)
        {
          if (st != NULL)
            {
              st->busy_pending = false;
            }
          return OS_RESULT_OK;
        }

      if (st != NULL && w25qxx_is_aborted(st))
        {
          return W25_RES(OS_CANCELLED);
        }

      if (deadline.monotonic_ns != UINT64_MAX)
        {
          if (deadline.monotonic_ns == 0u)
            {
              return W25_RES(OS_TIMEOUT);
            }

          now_ns = os_typed_now_ns();
          if (now_ns >= deadline.monotonic_ns)
            {
              return W25_RES(OS_TIMEOUT);
            }
        }

      if (polls < 2u)
        {
          polls++;
          continue;
        }

      {
        uint32_t wait_us = backoff_us;
        if (deadline.monotonic_ns != UINT64_MAX)
          {
            uint64_t rem_us = (deadline.monotonic_ns - now_ns) / UINT64_C(1000);
            if (rem_us == 0u)
              {
                wait_us = 1u;
              }
            else if (rem_us < (uint64_t)wait_us)
              {
                wait_us = (uint32_t)rem_us;
              }
          }

        os_typed_sleep_us(wait_us);
        if (backoff_us < 1000u)
          {
            backoff_us *= 2u;
            if (backoff_us > 1000u)
              {
                backoff_us = 1000u;
              }
          }
      }
    }
}

static os_result w25qxx_drain_busy(w25qxx_dev_state *st, os_deadline deadline)
{
  if (!st->busy_pending)
    {
      return OS_RESULT_OK;
    }

  return w25qxx_wait_ready(st, st->spi, deadline);
}

static os_result w25qxx_mtd_open(os_mtd_backend *hw)
{
  w25qxx_dev_state *st = OS_CONTAINER_OF(hw, w25qxx_dev_state, backend);
  os_spi spi_handle = OS_SPI_INVALID;
  irqstate_t flags;
  os_result res;

  if (st->dev == NULL || st->dev->parent == NULL)
    {
      return W25_RES(OS_UNAVAILABLE);
    }

  flags = spin_lock_irqsave(&st->lock);
  if (st->session_open && st->spi.v != 0u)
    {
      st->abort_requested = false;
      spin_unlock_irqrestore(&st->lock, flags);
      return OS_RESULT_OK;
    }
  spin_unlock_irqrestore(&st->lock, flags);

  res = os_spi_open_device(st->dev->parent, &st->slave_cfg, &spi_handle);
  if (res.code != OS_OK)
    {
      return res;
    }

  /* Commit handle under lock; preserve st->busy_pending across close()/open() */
  flags = spin_lock_irqsave(&st->lock);
  st->spi = spi_handle;
  st->abort_requested = false;
  st->in_io = false;
  st->session_open = true;
  spin_unlock_irqrestore(&st->lock, flags);
  return OS_RESULT_OK;
}

static void w25qxx_mtd_abort(os_mtd_backend *hw)
{
  w25qxx_dev_state *st = OS_CONTAINER_OF(hw, w25qxx_dev_state, backend);
  os_spi spi_handle = OS_SPI_INVALID;
  irqstate_t flags;

  flags = spin_lock_irqsave(&st->lock);
  if (st->in_io)
    {
      st->abort_requested = true;
    }
  if (st->session_open)
    {
      spi_handle = st->spi;
    }
  spin_unlock_irqrestore(&st->lock, flags);

  if (spi_handle.v != 0u)
    {
      (void)os_spi_abort(spi_handle);
    }
}

static void w25qxx_mtd_close(os_mtd_backend *hw)
{
  w25qxx_dev_state *st = OS_CONTAINER_OF(hw, w25qxx_dev_state, backend);
  os_spi spi_handle = OS_SPI_INVALID;
  irqstate_t flags;

  /* Snapshot and clear handle under lock; preserve st->busy_pending */
  flags = spin_lock_irqsave(&st->lock);
  if (st->session_open)
    {
      spi_handle = st->spi;
    }
  st->spi = OS_SPI_INVALID;
  st->session_open = false;
  st->in_io = false;
  st->abort_requested = false;
  spin_unlock_irqrestore(&st->lock, flags);

  if (spi_handle.v != 0u)
    {
      (void)os_spi_close(spi_handle, OS_DEADLINE_MS(200));
    }
}

static os_result w25qxx_mtd_get_info(os_mtd_backend *hw, os_mtd_info *out)
{
  w25qxx_dev_state *st = OS_CONTAINER_OF(hw, w25qxx_dev_state, backend);

  if (out == NULL)
    {
      return W25_RES(OS_INVALID_ARGUMENT);
    }

  *out = st->info;
  return OS_RESULT_OK;
}

static os_result w25qxx_mtd_read(os_mtd_backend *hw,
                                 uint64_t offset,
                                 uint8_t *buf,
                                 uint32_t len,
                                 os_deadline deadline)
{
  w25qxx_dev_state *st = OS_CONTAINER_OF(hw, w25qxx_dev_state, backend);
  uint8_t hdr[5];
  uint32_t hdr_len;
  os_spi_transfer_desc segs[2];
  os_result res = OS_RESULT_OK;

  if (!st->session_open || st->spi.v == 0u)
    {
      return W25_RES(OS_UNAVAILABLE);
    }

  w25qxx_io_enter(st);

  if (w25qxx_is_aborted(st))
    {
      res = W25_RES(OS_CANCELLED);
      goto out;
    }

  res = w25qxx_drain_busy(st, deadline);
  if (res.code != OS_OK)
    {
      goto out;
    }

  if (w25qxx_is_aborted(st))
    {
      res = W25_RES(OS_CANCELLED);
      goto out;
    }

  hdr_len = encode_cmd_addr(hdr,
                            W25QXX_CMD_READ_3B,
                            W25QXX_CMD_READ_4B,
                            offset,
                            st->use_4byte_addr);

  segs[0].tx_buf = hdr;
  segs[0].rx_buf = NULL;
  segs[0].len = hdr_len;
  segs[0].keep_cs_active = true;

  segs[1].tx_buf = NULL;
  segs[1].rx_buf = buf;
  segs[1].len = len;
  segs[1].keep_cs_active = false;

  res = os_spi_transfer_seq(st->spi, segs, 2u, deadline);

out:
  w25qxx_io_exit(st);
  return res;
}

static os_result w25qxx_mtd_write(os_mtd_backend *hw,
                                  uint64_t offset,
                                  const uint8_t *buf,
                                  uint32_t len,
                                  os_deadline deadline)
{
  w25qxx_dev_state *st = OS_CONTAINER_OF(hw, w25qxx_dev_state, backend);
  uint32_t written = 0u;
  os_result res = OS_RESULT_OK;

  if (!st->session_open || st->spi.v == 0u)
    {
      return W25_RES(OS_UNAVAILABLE);
    }

  w25qxx_io_enter(st);

  res = w25qxx_drain_busy(st, deadline);
  if (res.code != OS_OK)
    {
      goto out;
    }

  while (written < len)
    {
      uint64_t cur_addr = offset + written;
      uint32_t page_rem = W25QXX_PAGE_BYTES -
                          (uint32_t)(cur_addr & (W25QXX_PAGE_BYTES - 1u));
      uint32_t chunk = (len - written) < page_rem ? (len - written) : page_rem;
      uint8_t hdr[5];
      uint32_t hdr_len;
      os_spi_transfer_desc segs[2];

      if (w25qxx_is_aborted(st))
        {
          res = W25_RES(OS_CANCELLED);
          goto out;
        }

      res = w25qxx_write_enable(st->spi, deadline);
      if (res.code != OS_OK)
        {
          goto out;
        }

      hdr_len = encode_cmd_addr(hdr,
                                W25QXX_CMD_PAGE_PRG_3B,
                                W25QXX_CMD_PAGE_PRG_4B,
                                cur_addr,
                                st->use_4byte_addr);

      segs[0].tx_buf = hdr;
      segs[0].rx_buf = NULL;
      segs[0].len = hdr_len;
      segs[0].keep_cs_active = true;

      segs[1].tx_buf = buf + written;
      segs[1].rx_buf = NULL;
      segs[1].len = chunk;
      segs[1].keep_cs_active = false;

      res = os_spi_transfer_seq(st->spi, segs, 2u, deadline);
      st->busy_pending = true;
      if (res.code != OS_OK)
        {
          goto out;
        }

      res = w25qxx_wait_ready(st, st->spi, deadline);
      if (res.code != OS_OK)
        {
          goto out;
        }

      written += chunk;
    }

out:
  w25qxx_io_exit(st);
  return res;
}

static os_result w25qxx_mtd_erase(os_mtd_backend *hw,
                                  uint64_t offset,
                                  uint64_t len,
                                  os_deadline deadline)
{
  w25qxx_dev_state *st = OS_CONTAINER_OF(hw, w25qxx_dev_state, backend);
  uint64_t erased = 0u;
  os_result res = OS_RESULT_OK;

  if (!st->session_open || st->spi.v == 0u)
    {
      return W25_RES(OS_UNAVAILABLE);
    }

  w25qxx_io_enter(st);

  res = w25qxx_drain_busy(st, deadline);
  if (res.code != OS_OK)
    {
      goto out;
    }

  while (erased < len)
    {
      uint64_t cur_addr = offset + erased;
      uint8_t hdr[5];
      uint32_t hdr_len;

      if (w25qxx_is_aborted(st))
        {
          res = W25_RES(OS_CANCELLED);
          goto out;
        }

      res = w25qxx_write_enable(st->spi, deadline);
      if (res.code != OS_OK)
        {
          goto out;
        }

      hdr_len = encode_cmd_addr(hdr,
                                W25QXX_CMD_SEC_ERS_3B,
                                W25QXX_CMD_SEC_ERS_4B,
                                cur_addr,
                                st->use_4byte_addr);

      res = os_spi_send(st->spi, hdr, hdr_len, deadline);
      st->busy_pending = true;
      if (res.code != OS_OK)
        {
          goto out;
        }

      res = w25qxx_wait_ready(st, st->spi, deadline);
      if (res.code != OS_OK)
        {
          goto out;
        }

      erased += W25QXX_SECTOR_BYTES;
    }

out:
  w25qxx_io_exit(st);
  return res;
}

static const os_mtd_backend_ops g_w25qxx_mtd_ops =
{
  .open     = w25qxx_mtd_open,
  .close    = w25qxx_mtd_close,
  .abort    = w25qxx_mtd_abort,
  .get_info = w25qxx_mtd_get_info,
  .read     = w25qxx_mtd_read,
  .write    = w25qxx_mtd_write,
  .erase    = w25qxx_mtd_erase
};

static os_result w25qxx_probe(const os_device_desc *dev,
                              const struct w25qxx_driver_config *cfg)
{
  w25qxx_dev_state *st;
  os_spi probe_spi = { 0u };
  uint8_t id_bytes[3];
  uint64_t total_bytes;
  os_result res;

  if (dev == NULL || cfg == NULL || dev->parent == NULL)
    {
      return W25_RES(OS_INVALID_ARGUMENT);
    }

  if (dev->drv_priv == 0u)
    {
      return W25_RES(OS_UNAVAILABLE);
    }

  if (dev->parent->state != OS_DEVICE_STATE_READY)
    {
      return W25_RES(OS_DEPENDENCY_FAILED);
    }

  st = (w25qxx_dev_state *)dev->drv_priv;

  memset(st, 0, sizeof(*st));
  spin_lock_init(&st->lock);
  st->backend.ops = &g_w25qxx_mtd_ops;
  st->dev = dev;
  st->cfg = cfg;

  st->slave_cfg.cs_id = cfg->cs_id;
  st->slave_cfg.max_hz = cfg->max_hz;
  st->slave_cfg.mode = (os_spi_mode)(cfg->spi_mode & 0x03u);
  st->slave_cfg.bits_per_word = 8u;
  st->slave_cfg.lsb_first = false;

  res = os_spi_open_device(dev->parent, &st->slave_cfg, &probe_spi);
  if (res.code != OS_OK)
    {
      return res;
    }

  res = w25qxx_read_jedec(probe_spi, OS_DEADLINE_MS(200), id_bytes);
  (void)os_spi_close(probe_spi, OS_DEADLINE_MS(200));
  if (res.code != OS_OK)
    {
      return res;
    }

  if (id_bytes[0] == 0x00u || id_bytes[0] == 0xFFu)
    {
      return W25_RES(OS_NOT_FOUND);
    }

  if (cfg->capacity_bytes != 0u)
    {
      total_bytes = cfg->capacity_bytes;
    }
  else if (id_bytes[2] >= 0x10u && id_bytes[2] <= 0x19u)
    {
      total_bytes = UINT64_C(1) << id_bytes[2];
    }
  else if (id_bytes[2] >= 0x20u && id_bytes[2] <= 0x22u)
    {
      total_bytes = UINT64_C(1) << (26u + (id_bytes[2] - 0x20u));
    }
  else
    {
      return W25_RES(OS_UNSUPPORTED);
    }

  st->info.total_bytes = total_bytes;
  st->info.erase_size = W25QXX_SECTOR_BYTES;
  st->info.page_size = W25QXX_PAGE_BYTES;
  st->info.jedec_id = ((uint32_t)id_bytes[0] << 16) |
                      ((uint32_t)id_bytes[1] << 8) |
                      (uint32_t)id_bytes[2];
  st->use_4byte_addr = total_bytes > W25QXX_ADDR_4B_LIMIT;

  if (os_mtd_register_device(dev, &st->backend).code != OS_OK)
    {
      memset(st, 0, sizeof(*st));
      return W25_RES(OS_CONFIG_CONFLICT);
    }

  st->mtd_port = __atomic_load_n(&st->backend.owner, __ATOMIC_ACQUIRE);

  st->probed = true;
  return OS_RESULT_OK;
}

OS_DRIVER_WITH_PRIV(w25qxx_driver,
                    struct w25qxx_driver_config,
                    w25qxx_priv_storage,
                    w25qxx_probe);
