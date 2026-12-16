/* Standalone Host Clang ASan unit tests for chip-independent 24Cxx EEPROM driver.
 *
 * Links real modules/Memory/devices/at24cxx/native/at24cxx.c against the
 * real OS_FAMILY_MTD kernel runtime (nuttx/drivers/typed/mtd/mtd.c) with
 * deterministic virtual clock, 24Cxx silicon simulator, and mocked I2C/GPIO.
 */
#define OS_TYPED_ALLOW_STORAGE_HEADERS 1
#include <at24cxx/at24cxx.h>
#include <nuttx/typed/backend/mtd.h>
#include <nuttx/typed/backend/mtd_storage.h>
#include <nuttx/typed/gpio.h>
#include <nuttx/typed/i2c.h>
#include <nuttx/typed/mtd.h>
#include <nuttx/typed/platform.h>
#include <nuttx/typed/types.h>

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define TEST_CHECK(cond) \
  do \
    { \
      if (!(cond)) \
        { \
          fprintf(stderr, "FAIL: %s (%s:%d)\n", #cond, __FILE__, __LINE__); \
          return 1; \
        } \
    } \
  while (0)

/* =========================================================================
 * Minimal Platform Stubs (mtd.c references resolve_alias / resolve_path)
 * =========================================================================
 */

os_result os_platform_resolve_alias(const char *alias_name,
                                    bool optional,
                                    os_family_kind expected_family,
                                    const os_device_desc **out_dev)
{
  (void)alias_name;
  (void)optional;
  (void)expected_family;
  if (out_dev != NULL)
    {
      *out_dev = NULL;
    }
  return (os_result){ OS_NOT_FOUND, OS_DOMAIN_PLATFORM, 0u, 0u };
}

os_result os_platform_resolve_path(const char *path,
                                   os_family_kind expected_family,
                                   const os_device_desc **out_dev)
{
  (void)path;
  (void)expected_family;
  if (out_dev != NULL)
    {
      *out_dev = NULL;
    }
  return (os_result){ OS_NOT_FOUND, OS_DOMAIN_PLATFORM, 0u, 0u };
}

uint32_t os_dma_cache_line_bytes(void)
{
  return 32u;
}

/* =========================================================================
 * Deterministic Virtual Clock (supports 100 Hz tick quantization simulation)
 * =========================================================================
 */

static uint64_t g_vnow_ns = UINT64_C(1000000000);
static uint64_t g_sleep_quantum_ns = 0u;
static uint32_t g_sleep_calls = 0u;

uint64_t os_typed_now_ns(void)
{
  return g_vnow_ns;
}

void os_typed_sleep_us(uint32_t us)
{
  uint64_t delta_ns = (uint64_t)us * UINT64_C(1000);
  g_sleep_calls++;
  if (g_sleep_quantum_ns != 0u)
    {
      uint64_t ticks = (delta_ns + g_sleep_quantum_ns - 1u) / g_sleep_quantum_ns;
      if (ticks == 0u)
        {
          ticks = 1u;
        }
      delta_ns = ticks * g_sleep_quantum_ns;
    }
  g_vnow_ns += delta_ns;
}

static void vclock_reset(uint64_t quantum_ns)
{
  g_vnow_ns = UINT64_C(1000000000);
  g_sleep_quantum_ns = quantum_ns;
  g_sleep_calls = 0u;
}

/* =========================================================================
 * Mock GPIO Subsystem (WP pin tracking & error injection)
 * =========================================================================
 */

typedef struct mock_gpio_pin
{
  const os_device_desc *desc;
  os_gpio_direction     direction;
  os_gpio_level         level;
  uint32_t              open_count;
  uint32_t              total_opens;
  uint32_t              total_closes;
  uint32_t              active_writes;
  uint32_t              inactive_writes;
  os_result             next_inactive_rc;
  os_result             next_active_rc;
  bool                  fail_next_inactive;
  bool                  fail_next_active;
} mock_gpio_pin;

static mock_gpio_pin g_wp_pin;
static os_device_desc g_wp_desc;

static void mock_gpio_reset(os_gpio_direction dir)
{
  memset(&g_wp_pin, 0, sizeof(g_wp_pin));
  memset(&g_wp_desc, 0, sizeof(g_wp_desc));
  g_wp_desc.name = "eeprom_wp";
  g_wp_desc.family = OS_FAMILY_GPIO;
  g_wp_desc.state = OS_DEVICE_STATE_READY;
  g_wp_pin.desc = &g_wp_desc;
  g_wp_pin.direction = dir;
  g_wp_pin.level = OS_GPIO_INACTIVE;
}

os_result os_gpio_open_device(const struct os_device_desc *dev, os_gpio *out)
{
  if (dev == NULL || out == NULL || dev != g_wp_pin.desc)
    {
      return (os_result){ OS_NOT_FOUND, OS_DOMAIN_GPIO, 0u, 0u };
    }
  g_wp_pin.open_count++;
  g_wp_pin.total_opens++;
  out->v = 0x00010001u;
  return OS_RESULT_OK;
}

os_result os_gpio_close(os_gpio gpio, os_deadline deadline)
{
  (void)deadline;
  if (gpio.v != 0x00010001u || g_wp_pin.open_count == 0u)
    {
      return (os_result){ OS_NOT_FOUND, OS_DOMAIN_GPIO, 0u, 0u };
    }
  g_wp_pin.open_count--;
  g_wp_pin.total_closes++;
  return OS_RESULT_OK;
}

os_result os_gpio_get_info(os_gpio gpio, os_gpio_info *out)
{
  if (gpio.v != 0x00010001u || out == NULL)
    {
      return (os_result){ OS_INVALID_ARGUMENT, OS_DOMAIN_GPIO, 0u, 0u };
    }
  memset(out, 0, sizeof(*out));
  out->direction = g_wp_pin.direction;
  out->drive = OS_GPIO_DRIVE_PUSH_PULL;
  out->pull = OS_GPIO_PULL_NONE;
  out->caps = (g_wp_pin.direction == OS_GPIO_DIR_OUTPUT)
                ? OS_GPIO_CAP_OUTPUT
                : OS_GPIO_CAP_INPUT;
  return OS_RESULT_OK;
}

os_result os_gpio_write(os_gpio gpio, os_gpio_level level)
{
  if (gpio.v != 0x00010001u)
    {
      return (os_result){ OS_NOT_FOUND, OS_DOMAIN_GPIO, 0u, 0u };
    }
  if (level == OS_GPIO_INACTIVE)
    {
      if (g_wp_pin.fail_next_inactive)
        {
          g_wp_pin.fail_next_inactive = false;
          return g_wp_pin.next_inactive_rc;
        }
      g_wp_pin.inactive_writes++;
      g_wp_pin.level = OS_GPIO_INACTIVE;
      return OS_RESULT_OK;
    }

  if (g_wp_pin.fail_next_active)
    {
      g_wp_pin.fail_next_active = false;
      return g_wp_pin.next_active_rc;
    }
  g_wp_pin.active_writes++;
  g_wp_pin.level = OS_GPIO_ACTIVE;
  return OS_RESULT_OK;
}

/* =========================================================================
 * Mock I2C + Realistic 24Cxx EEPROM Silicon Simulator (supports 2 devices)
 * =========================================================================
 */

#define MAX_MOCK_EEPROMS     2u
#define MAX_MOCK_I2C_HANDLES 32u

typedef struct mock_eeprom_chip
{
  const os_device_desc *bus_desc;
  uint16_t              base_addr;
  uint32_t              addr_count;
  uint32_t              total_bytes;
  uint32_t              page_size;
  uint32_t              block_bytes;
  uint8_t               addr_bytes;
  bool                  wp_connected;
  uint8_t              *mem;

  /* Dynamic behavior & instrumentation */
  uint32_t              busy_nacks_left;
  uint32_t              nacks_per_write;
  bool                  permanent_nack;
  os_result             inject_probe_err;
  bool                  has_inject_probe_err;
  bool                  wrap_violation;
  bool                  wp_violation_on_write;
  bool                  wp_inactive_during_drain;
  bool                  record_wp_on_probe;
  uint32_t              probe_calls;
  uint32_t              write_calls;
  uint32_t              read_calls;
  uint32_t              max_read_chunk;
  uint64_t              last_probe_time_ns;
  uint64_t              last_probe_dl_delta_ns;

  /* Abort hook for simulating close() timeout rollback mid-I/O */
  os_mtd_backend       *abort_on_next_read_hw;
  os_mtd_backend       *abort_on_next_probe_hw;
} mock_eeprom_chip;

typedef struct mock_i2c_handle_slot
{
  bool                  in_use;
  const os_device_desc *bus_desc;
  uint16_t              addr;
} mock_i2c_handle_slot;

static mock_eeprom_chip     g_chips[MAX_MOCK_EEPROMS];
static mock_i2c_handle_slot g_i2c_slots[MAX_MOCK_I2C_HANDLES];
static uint32_t             g_i2c_open_count = 0u;
static uint32_t             g_i2c_total_opens = 0u;
static uint32_t             g_i2c_total_closes = 0u;
static uint32_t             g_i2c_abort_calls = 0u;

static void mock_i2c_reset(void)
{
  uint32_t i;
  for (i = 0u; i < MAX_MOCK_EEPROMS; i++)
    {
      free(g_chips[i].mem);
      memset(&g_chips[i], 0, sizeof(g_chips[i]));
    }
  memset(g_i2c_slots, 0, sizeof(g_i2c_slots));
  g_i2c_open_count = 0u;
  g_i2c_total_opens = 0u;
  g_i2c_total_closes = 0u;
  g_i2c_abort_calls = 0u;
}

static void mock_chip_init(uint32_t idx,
                           const os_device_desc *bus_desc,
                           uint16_t base_addr,
                           uint32_t total_bytes,
                           uint32_t page_size,
                           uint8_t addr_bytes,
                           bool wp_connected)
{
  mock_eeprom_chip *c = &g_chips[idx];
  free(c->mem);
  memset(c, 0, sizeof(*c));
  c->bus_desc = bus_desc;
  c->base_addr = base_addr;
  c->total_bytes = total_bytes;
  c->page_size = page_size;
  c->addr_bytes = addr_bytes;
  c->block_bytes = (addr_bytes == 1u) ? 256u : 65536u;
  c->addr_count = (total_bytes <= c->block_bytes)
                    ? 1u
                    : (total_bytes / c->block_bytes);
  c->wp_connected = wp_connected;
  c->mem = (uint8_t *)malloc(total_bytes);
  memset(c->mem, 0xFF, total_bytes);
}

static mock_eeprom_chip *find_chip(const os_device_desc *bus_desc,
                                   uint16_t addr,
                                   uint32_t *out_block_idx)
{
  uint32_t i;
  for (i = 0u; i < MAX_MOCK_EEPROMS; i++)
    {
      mock_eeprom_chip *c = &g_chips[i];
      if (c->mem != NULL &&
          c->bus_desc == bus_desc &&
          addr >= c->base_addr &&
          addr < (uint16_t)(c->base_addr + c->addr_count))
        {
          if (out_block_idx != NULL)
            {
              *out_block_idx = (uint32_t)(addr - c->base_addr);
            }
          return c;
        }
    }
  return NULL;
}

static mock_i2c_handle_slot *lookup_i2c_slot(os_i2c handle)
{
  uint32_t idx;
  if (handle.v == 0u)
    {
      return NULL;
    }
  idx = handle.v - 1u;
  if (idx >= MAX_MOCK_I2C_HANDLES || !g_i2c_slots[idx].in_use)
    {
      return NULL;
    }
  return &g_i2c_slots[idx];
}

os_result os_i2c_open_device(const struct os_device_desc *bus_dev,
                             const os_i2c_slave_config *slave,
                             os_i2c *out)
{
  uint32_t i;
  if (bus_dev == NULL || slave == NULL || out == NULL)
    {
      return (os_result){ OS_INVALID_ARGUMENT, OS_DOMAIN_I2C, 0u, 0u };
    }
  for (i = 0u; i < MAX_MOCK_I2C_HANDLES; i++)
    {
      if (!g_i2c_slots[i].in_use)
        {
          g_i2c_slots[i].in_use = true;
          g_i2c_slots[i].bus_desc = bus_dev;
          g_i2c_slots[i].addr = slave->addr;
          g_i2c_open_count++;
          g_i2c_total_opens++;
          out->v = i + 1u;
          return OS_RESULT_OK;
        }
    }
  return (os_result){ OS_NO_MEMORY, OS_DOMAIN_I2C, 0u, 0u };
}

os_result os_i2c_close(os_i2c i2c, os_deadline deadline)
{
  mock_i2c_handle_slot *slot = lookup_i2c_slot(i2c);
  (void)deadline;
  if (slot == NULL)
    {
      return (os_result){ OS_NOT_FOUND, OS_DOMAIN_I2C, 0u, 0u };
    }
  slot->in_use = false;
  g_i2c_open_count--;
  g_i2c_total_closes++;
  return OS_RESULT_OK;
}

os_result os_i2c_abort(os_i2c i2c)
{
  mock_i2c_handle_slot *slot = lookup_i2c_slot(i2c);
  if (slot == NULL)
    {
      return (os_result){ OS_NOT_FOUND, OS_DOMAIN_I2C, 0u, 0u };
    }
  g_i2c_abort_calls++;
  return OS_RESULT_OK;
}

os_result os_i2c_probe(os_i2c i2c, os_deadline deadline)
{
  mock_i2c_handle_slot *slot = lookup_i2c_slot(i2c);
  mock_eeprom_chip *c;
  uint32_t block_idx = 0u;

  if (slot == NULL)
    {
      return (os_result){ OS_NOT_FOUND, OS_DOMAIN_I2C, 0u, 0u };
    }

  c = find_chip(slot->bus_desc, slot->addr, &block_idx);
  if (c == NULL)
    {
      return (os_result){ OS_IO_ERROR, OS_DOMAIN_I2C, 0u, OS_I2C_ERR_NACK_ADDR };
    }

  c->probe_calls++;
  c->last_probe_time_ns = g_vnow_ns;
  if (deadline.monotonic_ns == UINT64_MAX)
    {
      c->last_probe_dl_delta_ns = UINT64_MAX;
    }
  else if (deadline.monotonic_ns >= g_vnow_ns)
    {
      c->last_probe_dl_delta_ns = deadline.monotonic_ns - g_vnow_ns;
    }
  else
    {
      c->last_probe_dl_delta_ns = 0u;
    }

  if (c->record_wp_on_probe && c->wp_connected && g_wp_pin.level != OS_GPIO_ACTIVE)
    {
      c->wp_inactive_during_drain = true;
    }

  if (c->abort_on_next_probe_hw != NULL)
    {
      os_mtd_backend *hw = c->abort_on_next_probe_hw;
      c->abort_on_next_probe_hw = NULL;
      hw->ops->abort(hw);
      return (os_result){ OS_CANCELLED, OS_DOMAIN_I2C, 0u, 0u };
    }

  if (os_typed_deadline_expired(deadline))
    {
      return (os_result){ OS_TIMEOUT, OS_DOMAIN_I2C, 0u, 0u };
    }

  if (c->has_inject_probe_err)
    {
      c->has_inject_probe_err = false;
      return c->inject_probe_err;
    }

  if (c->permanent_nack)
    {
      return (os_result){ OS_IO_ERROR, OS_DOMAIN_I2C, 0u, OS_I2C_ERR_NACK_ADDR };
    }

  if (c->busy_nacks_left > 0u)
    {
      c->busy_nacks_left--;
      return (os_result){ OS_IO_ERROR, OS_DOMAIN_I2C, 0u, OS_I2C_ERR_NACK_ADDR };
    }

  return OS_RESULT_OK;
}

os_result os_i2c_write(os_i2c i2c,
                       const uint8_t *tx_buf,
                       uint32_t len,
                       os_deadline deadline)
{
  mock_i2c_handle_slot *slot = lookup_i2c_slot(i2c);
  mock_eeprom_chip *c;
  uint32_t block_idx = 0u;
  uint32_t word_off;
  uint32_t payload_len;
  uint32_t base_off;
  uint32_t page_start;
  uint32_t page_off;
  uint32_t i;

  if (slot == NULL || tx_buf == NULL)
    {
      return (os_result){ OS_INVALID_ARGUMENT, OS_DOMAIN_I2C, 0u, 0u };
    }

  if (os_typed_deadline_expired(deadline))
    {
      return (os_result){ OS_TIMEOUT, OS_DOMAIN_I2C, 0u, 0u };
    }

  c = find_chip(slot->bus_desc, slot->addr, &block_idx);
  if (c == NULL)
    {
      return (os_result){ OS_IO_ERROR, OS_DOMAIN_I2C, 0u, OS_I2C_ERR_NACK_ADDR };
    }

  if (c->permanent_nack || c->busy_nacks_left > 0u)
    {
      return (os_result){ OS_IO_ERROR, OS_DOMAIN_I2C, 0u, OS_I2C_ERR_NACK_ADDR };
    }

  if (len <= c->addr_bytes)
    {
      return (os_result){ OS_INVALID_ARGUMENT, OS_DOMAIN_I2C, 0u, 0u };
    }

  c->write_calls++;
  if (c->wp_connected && g_wp_pin.level == OS_GPIO_ACTIVE)
    {
      /* Real EEPROM ignores writes when WP is ACTIVE */
      c->wp_violation_on_write = true;
      return OS_RESULT_OK;
    }

  if (c->addr_bytes == 2u)
    {
      word_off = ((uint32_t)tx_buf[0] << 8) | (uint32_t)tx_buf[1];
    }
  else
    {
      word_off = (uint32_t)tx_buf[0];
    }

  payload_len = len - c->addr_bytes;
  base_off = block_idx * c->block_bytes + word_off;
  page_start = base_off & ~(c->page_size - 1u);
  page_off = base_off & (c->page_size - 1u);

  if (page_off + payload_len > c->page_size)
    {
      c->wrap_violation = true;
    }

  /* Simulate true silicon page-register wraparound */
  for (i = 0u; i < payload_len; i++)
    {
      uint32_t dest = page_start + ((page_off + i) & (c->page_size - 1u));
      if (dest < c->total_bytes)
        {
          c->mem[dest] = tx_buf[c->addr_bytes + i];
        }
    }

  c->busy_nacks_left = c->nacks_per_write;
  return OS_RESULT_OK;
}

os_result os_i2c_write_read(os_i2c i2c,
                            const uint8_t *tx_buf,
                            uint32_t tx_len,
                            uint8_t *rx_buf,
                            uint32_t rx_len,
                            os_deadline deadline)
{
  mock_i2c_handle_slot *slot = lookup_i2c_slot(i2c);
  mock_eeprom_chip *c;
  uint32_t block_idx = 0u;
  uint32_t word_off;
  uint32_t base_off;

  if (slot == NULL || tx_buf == NULL || rx_buf == NULL)
    {
      return (os_result){ OS_INVALID_ARGUMENT, OS_DOMAIN_I2C, 0u, 0u };
    }

  c = find_chip(slot->bus_desc, slot->addr, &block_idx);
  if (c == NULL)
    {
      return (os_result){ OS_IO_ERROR, OS_DOMAIN_I2C, 0u, OS_I2C_ERR_NACK_ADDR };
    }

  if (c->abort_on_next_read_hw != NULL)
    {
      os_mtd_backend *hw = c->abort_on_next_read_hw;
      c->abort_on_next_read_hw = NULL;
      hw->ops->abort(hw);
      return (os_result){ OS_CANCELLED, OS_DOMAIN_I2C, 0u, 0u };
    }

  if (os_typed_deadline_expired(deadline))
    {
      return (os_result){ OS_TIMEOUT, OS_DOMAIN_I2C, 0u, 0u };
    }

  if (c->permanent_nack || c->busy_nacks_left > 0u)
    {
      return (os_result){ OS_IO_ERROR, OS_DOMAIN_I2C, 0u, OS_I2C_ERR_NACK_ADDR };
    }

  if (tx_len != c->addr_bytes)
    {
      return (os_result){ OS_INVALID_ARGUMENT, OS_DOMAIN_I2C, 0u, 0u };
    }

  if (c->addr_bytes == 2u)
    {
      word_off = ((uint32_t)tx_buf[0] << 8) | (uint32_t)tx_buf[1];
    }
  else
    {
      word_off = (uint32_t)tx_buf[0];
    }

  base_off = block_idx * c->block_bytes + word_off;
  if (base_off + rx_len > c->total_bytes)
    {
      return (os_result){ OS_INVALID_ARGUMENT, OS_DOMAIN_I2C, 0u, 0u };
    }

  c->read_calls++;
  if (rx_len > c->max_read_chunk)
    {
      c->max_read_chunk = rx_len;
    }

  memcpy(rx_buf, &c->mem[base_off], rx_len);
  return OS_RESULT_OK;
}

/* =========================================================================
 * Helper: Device Descriptor + MTD Pool Fixture
 * =========================================================================
 */

typedef struct eeprom_fixture
{
  os_device_desc               bus_desc;
  os_device_desc               dev_desc;
  os_mtd_dev                   mtd_storage;
  os_mtd_family_config_t       fam_cfg;
  struct at24cxx_driver_config drv_cfg;
  uint8_t                     *priv_raw;
} eeprom_fixture;

static uint8_t *alloc_driver_priv(const os_driver *drv, uint8_t **out_raw)
{
  size_t size  = drv->priv_size;
  size_t align = drv->priv_align;
  uint8_t *raw;
  uintptr_t aligned;

  if (size == 0u || align == 0u || (align & (align - 1u)) != 0u)
    {
      abort();
    }

  if (align <= _Alignof(max_align_t))
    {
      raw = (uint8_t *)calloc(1u, size);
      if (raw == NULL || ((uintptr_t)raw & (align - 1u)) != 0u)
        {
          abort();
        }
      *out_raw = raw;
      return raw;
    }

  raw = (uint8_t *)calloc(1u, size + align - 1u);
  if (raw == NULL)
    {
      abort();
    }
  aligned = ((uintptr_t)raw + (align - 1u)) & ~(uintptr_t)(align - 1u);
  *out_raw = raw;
  return (uint8_t *)aligned;
}

static void fixture_deinit(eeprom_fixture *fx)
{
  if (fx != NULL)
    {
      free(fx->priv_raw);
      fx->priv_raw = NULL;
      fx->dev_desc.drv_priv = 0u;
    }
}

static void fixture_init(eeprom_fixture *fx,
                         const char *bus_name,
                         const char *dev_name,
                         uint16_t i2c_addr,
                         uint32_t total_bytes,
                         uint16_t page_size,
                         uint8_t addr_bytes,
                         uint8_t write_cycle_ms,
                         const os_device_desc *wp_dev)
{
  uint8_t *old_raw = fx->priv_raw;
  uint8_t *priv_aligned;

  free(old_raw);
  memset(fx, 0, sizeof(*fx));
  priv_aligned = alloc_driver_priv(&at24cxx_driver, &fx->priv_raw);
  fx->bus_desc.name = bus_name;
  fx->bus_desc.family = OS_FAMILY_I2C;
  fx->bus_desc.state = OS_DEVICE_STATE_READY;

  fx->drv_cfg.wp_gpio_dev = wp_dev;
  fx->drv_cfg.total_bytes = total_bytes;
  fx->drv_cfg.i2c_addr = i2c_addr;
  fx->drv_cfg.page_size = page_size;
  fx->drv_cfg.addr_bytes = addr_bytes;
  fx->drv_cfg.write_cycle_ms = write_cycle_ms;

  fx->dev_desc.name = dev_name;
  fx->dev_desc.compatible = "atmel,24cxx";
  fx->dev_desc.family = OS_FAMILY_MTD;
  fx->dev_desc.init_level = OS_INIT_LEVEL_EXTERNAL;
  fx->dev_desc.state = OS_DEVICE_STATE_UNPROBED;
  fx->dev_desc.parent = &fx->bus_desc;
  fx->dev_desc.driver = &at24cxx_driver;
  fx->dev_desc.hw_config = (uint8_t *)&fx->drv_cfg;
  fx->dev_desc.family_config = (uint8_t *)&fx->fam_cfg;
  fx->dev_desc.runtime = (uint8_t *)&fx->mtd_storage;
  fx->dev_desc.drv_priv = (uintptr_t)priv_aligned;
}

static os_result fixture_probe(eeprom_fixture *fx)
{
  os_result res = at24cxx_driver.probe(&fx->dev_desc,
                                       (const uint8_t *)&fx->drv_cfg);
  if (res.code == OS_OK)
    {
      fx->dev_desc.state = OS_DEVICE_STATE_READY;
    }
  else
    {
      fx->dev_desc.state = OS_DEVICE_STATE_FAILED;
    }
  return res;
}

/* =========================================================================
 * Test 1: BL24C16F (1-byte multi-address 0x50..0x57, 2048 B, 16 B page)
 * =========================================================================
 */

static int test_bl24c16f_multi_addr_and_page_split(void)
{
  static eeprom_fixture fx;
  os_mtd mtd = OS_MTD_INVALID;
  os_mtd_info info;
  os_mtd_xip_view xip;
  uint8_t tx[32];
  uint8_t rx[32];
  uint32_t i;

  os_mtd_family_reset();
  mock_i2c_reset();
  vclock_reset(0u);

  fixture_init(&fx, "i2c4", "eeprom0", 0x50u, 2048u, 16u, 1u, 5u, NULL);
  mock_chip_init(0u, &fx.bus_desc, 0x50u, 2048u, 16u, 1u, false);
  g_chips[0].nacks_per_write = 2u;

  TEST_CHECK(fixture_probe(&fx).code == OS_OK);
  TEST_CHECK(g_i2c_open_count == 0u);

  TEST_CHECK(os_mtd_open_device(&fx.dev_desc, &mtd).code == OS_OK);
  TEST_CHECK(g_i2c_open_count == 8u); /* 8 pre-opened sessions 0x50..0x57 */

  TEST_CHECK(os_mtd_get_info(mtd, &info).code == OS_OK);
  TEST_CHECK(info.total_bytes == 2048u);
  TEST_CHECK(info.erase_size == 16u);
  TEST_CHECK(info.page_size == 16u);
  TEST_CHECK(info.jedec_id == 0u);
  TEST_CHECK(info.xip_base == 0u);
  TEST_CHECK(info.caps == OS_MTD_CAP_NO_ERASE);
  TEST_CHECK(os_mtd_xip_enter(mtd, &xip, OS_DEADLINE_MS(100)).code == OS_UNSUPPORTED);

  /* Cross-page write: off=13, len=25 -> pages [13..15], [16..31], [32..37] */
  for (i = 0u; i < 25u; i++)
    {
      tx[i] = (uint8_t)(0x30u + i);
    }
  TEST_CHECK(os_mtd_write(mtd, 13u, tx, 25u, OS_DEADLINE_MS(500)).code == OS_OK);
  TEST_CHECK(!g_chips[0].wrap_violation);
  memset(rx, 0, sizeof(rx));
  TEST_CHECK(os_mtd_read(mtd, 13u, rx, 25u, OS_DEADLINE_MS(500)).code == OS_OK);
  TEST_CHECK(memcmp(tx, rx, 25u) == 0);
  /* Verify neighboring bytes untouched (still 0xFF) */
  TEST_CHECK(g_chips[0].mem[12] == 0xFFu && g_chips[0].mem[38] == 0xFFu);

  /* Cross 256 B block boundary: off=250, len=20 (0x50 -> 0x51) */
  for (i = 0u; i < 20u; i++)
    {
      tx[i] = (uint8_t)(0xA0u + i);
    }
  TEST_CHECK(os_mtd_write(mtd, 250u, tx, 20u, OS_DEADLINE_MS(500)).code == OS_OK);
  TEST_CHECK(!g_chips[0].wrap_violation);
  memset(rx, 0, sizeof(rx));
  TEST_CHECK(os_mtd_read(mtd, 250u, rx, 20u, OS_DEADLINE_MS(500)).code == OS_OK);
  TEST_CHECK(memcmp(tx, rx, 20u) == 0);

  /* End-of-device boundary: off=2030, len=18 -> hits final byte 2047 */
  for (i = 0u; i < 18u; i++)
    {
      tx[i] = (uint8_t)(0xC0u + i);
    }
  TEST_CHECK(os_mtd_write(mtd, 2030u, tx, 18u, OS_DEADLINE_MS(500)).code == OS_OK);
  TEST_CHECK(!g_chips[0].wrap_violation);
  memset(rx, 0, sizeof(rx));
  TEST_CHECK(os_mtd_read(mtd, 2030u, rx, 18u, OS_DEADLINE_MS(500)).code == OS_OK);
  TEST_CHECK(memcmp(tx, rx, 18u) == 0);

  /* Zero hot-path heap/open churn: opens remained exactly 1 (probe) + 8 (open) */
  TEST_CHECK(g_i2c_total_opens == 9u);

  TEST_CHECK(os_mtd_close(mtd, OS_DEADLINE_MS(200)).code == OS_OK);
  TEST_CHECK(g_i2c_open_count == 0u);
  os_mtd_family_reset();
  mock_i2c_reset();
  fixture_deinit(&fx);
  return 0;
}

/* =========================================================================
 * Test 2: AT24C256 (2-byte BE addr, 32768 B, 64 B page, >256 B chunked read)
 * =========================================================================
 */

static int test_at24c256_2byte_and_chunked_read(void)
{
  static eeprom_fixture fx;
  os_mtd mtd = OS_MTD_INVALID;
  uint8_t tx[600];
  uint8_t rx[600];
  uint32_t i;

  os_mtd_family_reset();
  mock_i2c_reset();
  vclock_reset(0u);

  fixture_init(&fx, "i2c1", "eeprom256", 0x52u, 32768u, 64u, 2u, 5u, NULL);
  mock_chip_init(0u, &fx.bus_desc, 0x52u, 32768u, 64u, 2u, false);

  TEST_CHECK(fixture_probe(&fx).code == OS_OK);
  TEST_CHECK(os_mtd_open_device(&fx.dev_desc, &mtd).code == OS_OK);
  TEST_CHECK(g_i2c_open_count == 1u);

  /* High-address full page write at 0x7FC0 */
  for (i = 0u; i < 64u; i++)
    {
      tx[i] = (uint8_t)(i ^ 0x5Au);
    }
  TEST_CHECK(os_mtd_write(mtd, 0x7FC0u, tx, 64u, OS_DEADLINE_MS(500)).code == OS_OK);
  TEST_CHECK(!g_chips[0].wrap_violation);
  memset(rx, 0, sizeof(rx));
  TEST_CHECK(os_mtd_read(mtd, 0x7FC0u, rx, 64u, OS_DEADLINE_MS(500)).code == OS_OK);
  TEST_CHECK(memcmp(tx, rx, 64u) == 0);

  /* Cross-page write at 0x1035, len=150 */
  for (i = 0u; i < 150u; i++)
    {
      tx[i] = (uint8_t)(0x11u + i);
    }
  TEST_CHECK(os_mtd_write(mtd, 0x1035u, tx, 150u, OS_DEADLINE_MS(500)).code == OS_OK);
  TEST_CHECK(!g_chips[0].wrap_violation);
  memset(rx, 0, sizeof(rx));
  TEST_CHECK(os_mtd_read(mtd, 0x1035u, rx, 150u, OS_DEADLINE_MS(500)).code == OS_OK);
  TEST_CHECK(memcmp(tx, rx, 150u) == 0);

  /* >256 B chunked read: 600 bytes must split into chunks <= 256 B */
  for (i = 0u; i < 600u; i++)
    {
      tx[i] = (uint8_t)((i * 7u + 3u) & 0xFFu);
    }
  TEST_CHECK(os_mtd_write(mtd, 0x2000u, tx, 600u, OS_DEADLINE_MS(1000)).code == OS_OK);
  g_chips[0].read_calls = 0u;
  g_chips[0].max_read_chunk = 0u;
  memset(rx, 0, sizeof(rx));
  TEST_CHECK(os_mtd_read(mtd, 0x2000u, rx, 600u, OS_DEADLINE_MS(1000)).code == OS_OK);
  TEST_CHECK(memcmp(tx, rx, 600u) == 0);
  TEST_CHECK(g_chips[0].max_read_chunk == 256u);
  TEST_CHECK(g_chips[0].read_calls == 3u); /* 256 + 256 + 88 */

  TEST_CHECK(os_mtd_close(mtd, OS_DEADLINE_MS(200)).code == OS_OK);
  TEST_CHECK(g_i2c_open_count == 0u);
  os_mtd_family_reset();
  mock_i2c_reset();
  fixture_deinit(&fx);
  return 0;
}

/* =========================================================================
 * Test 3: AT24C1024 (2-byte BE + 64 KB block switch 0x50..0x51 + 256 B page)
 * =========================================================================
 */

static int test_at24c1024_full_page_and_64kb_switch(void)
{
  static eeprom_fixture fx;
  os_mtd mtd = OS_MTD_INVALID;
  uint8_t tx[256];
  uint8_t rx[256];
  uint32_t i;

  os_mtd_family_reset();
  mock_i2c_reset();
  vclock_reset(0u);

  fixture_init(&fx, "i2c1", "eeprom1m", 0x50u, 131072u, 256u, 2u, 5u, NULL);
  mock_chip_init(0u, &fx.bus_desc, 0x50u, 131072u, 256u, 2u, false);

  TEST_CHECK(fixture_probe(&fx).code == OS_OK);
  TEST_CHECK(os_mtd_open_device(&fx.dev_desc, &mtd).code == OS_OK);
  TEST_CHECK(g_i2c_open_count == 2u); /* 0x50 and 0x51 */

  /* Full 256 B single-page write exercises full tx_buf[2 + 256] upper bound */
  for (i = 0u; i < 256u; i++)
    {
      tx[i] = (uint8_t)(i ^ 0xA5u);
    }
  g_chips[0].write_calls = 0u;
  TEST_CHECK(os_mtd_write(mtd, 0x00100u, tx, 256u, OS_DEADLINE_MS(500)).code == OS_OK);
  TEST_CHECK(g_chips[0].write_calls == 1u);
  TEST_CHECK(!g_chips[0].wrap_violation);
  memset(rx, 0, sizeof(rx));
  TEST_CHECK(os_mtd_read(mtd, 0x00100u, rx, 256u, OS_DEADLINE_MS(500)).code == OS_OK);
  TEST_CHECK(memcmp(tx, rx, 256u) == 0);

  /* Cross 64 KB block boundary 0xFFFF -> 0x10000: off=0xFF80, len=256 */
  for (i = 0u; i < 256u; i++)
    {
      tx[i] = (uint8_t)(0xFFu - i);
    }
  g_chips[0].write_calls = 0u;
  TEST_CHECK(os_mtd_write(mtd, 0xFF80u, tx, 256u, OS_DEADLINE_MS(500)).code == OS_OK);
  TEST_CHECK(g_chips[0].write_calls == 2u); /* 128 B on 0x50 + 128 B on 0x51 */
  TEST_CHECK(!g_chips[0].wrap_violation);
  memset(rx, 0, sizeof(rx));
  TEST_CHECK(os_mtd_read(mtd, 0xFF80u, rx, 256u, OS_DEADLINE_MS(500)).code == OS_OK);
  TEST_CHECK(memcmp(tx, rx, 256u) == 0);

  TEST_CHECK(os_mtd_close(mtd, OS_DEADLINE_MS(200)).code == OS_OK);
  TEST_CHECK(g_i2c_open_count == 0u);
  os_mtd_family_reset();
  mock_i2c_reset();
  fixture_deinit(&fx);
  return 0;
}

/* =========================================================================
 * Test 4: No-erase direct overwrite & os_mtd_erase + alignment rejection
 * =========================================================================
 */

static int test_overwrite_and_erase(void)
{
  static eeprom_fixture fx;
  os_mtd mtd = OS_MTD_INVALID;
  uint8_t zeros[32];
  uint8_t pat[32];
  uint8_t rx[32];
  uint32_t i;

  os_mtd_family_reset();
  mock_i2c_reset();
  vclock_reset(0u);

  fixture_init(&fx, "i2c4", "eeprom0", 0x50u, 2048u, 16u, 1u, 5u, NULL);
  mock_chip_init(0u, &fx.bus_desc, 0x50u, 2048u, 16u, 1u, false);

  TEST_CHECK(fixture_probe(&fx).code == OS_OK);
  TEST_CHECK(os_mtd_open_device(&fx.dev_desc, &mtd).code == OS_OK);

  memset(zeros, 0x00, sizeof(zeros));
  TEST_CHECK(os_mtd_write(mtd, 0x100u, zeros, 32u, OS_DEADLINE_MS(500)).code == OS_OK);

  /* Overwrite directly without prior erase (0 -> 1 bit flips) */
  for (i = 0u; i < 32u; i++)
    {
      pat[i] = (i & 1u) ? 0xFFu : 0xA5u;
    }
  TEST_CHECK(os_mtd_write(mtd, 0x100u, pat, 32u, OS_DEADLINE_MS(500)).code == OS_OK);
  memset(rx, 0, sizeof(rx));
  TEST_CHECK(os_mtd_read(mtd, 0x100u, rx, 32u, OS_DEADLINE_MS(500)).code == OS_OK);
  TEST_CHECK(memcmp(pat, rx, 32u) == 0);

  /* Unaligned erase rejected with OS_ALIGNMENT_ERROR */
  TEST_CHECK(os_mtd_erase(mtd, 0x101u, 16u, OS_DEADLINE_MS(500)).code == OS_ALIGNMENT_ERROR);
  TEST_CHECK(os_mtd_erase(mtd, 0x100u, 8u, OS_DEADLINE_MS(500)).code == OS_ALIGNMENT_ERROR);

  /* Aligned erase restores all 0xFF */
  TEST_CHECK(os_mtd_erase(mtd, 0x100u, 32u, OS_DEADLINE_MS(500)).code == OS_OK);
  memset(rx, 0, sizeof(rx));
  TEST_CHECK(os_mtd_read(mtd, 0x100u, rx, 32u, OS_DEADLINE_MS(500)).code == OS_OK);
  for (i = 0u; i < 32u; i++)
    {
      TEST_CHECK(rx[i] == 0xFFu);
    }

  TEST_CHECK(os_mtd_close(mtd, OS_DEADLINE_MS(200)).code == OS_OK);
  os_mtd_family_reset();
  mock_i2c_reset();
  fixture_deinit(&fx);
  return 0;
}

/* =========================================================================
 * Test 5: Decoupled ACK Polling & 100 Hz tick quantization immunity
 * =========================================================================
 */

static int test_ack_polling_quantized_clock(void)
{
  static eeprom_fixture fx;
  os_mtd mtd = OS_MTD_INVALID;
  uint8_t byte = 0x5Au;
  os_result res;
  uint64_t t0;

  os_mtd_family_reset();
  mock_i2c_reset();
  /* Simulate 100 Hz NuttX periodic tick: every sleep rounds up to 10 ms */
  vclock_reset(UINT64_C(10000000));

  fixture_init(&fx, "i2c4", "eeprom0", 0x50u, 2048u, 16u, 1u, 5u, NULL);
  mock_chip_init(0u, &fx.bus_desc, 0x50u, 2048u, 16u, 1u, false);

  TEST_CHECK(fixture_probe(&fx).code == OS_OK);
  TEST_CHECK(os_mtd_open_device(&fx.dev_desc, &mtd).code == OS_OK);

  /* Case A: 2 NACKs then ACK under 10 ms quantized sleep -> succeeds within 60 ms budget */
  g_chips[0].nacks_per_write = 2u;
  g_chips[0].probe_calls = 0u;
  g_chips[0].last_probe_dl_delta_ns = 0u;
  res = os_mtd_write(mtd, 0u, &byte, 1u, OS_DEADLINE_MS(200));
  TEST_CHECK(res.code == OS_OK);
  TEST_CHECK(g_chips[0].probe_calls == 3u);
  /* Fresh wire deadline ~50 ms passed to os_i2c_probe(), NOT shrunk to remaining page budget */
  TEST_CHECK(g_chips[0].last_probe_dl_delta_ns == UINT64_C(50000000));

  /* Case B: Permanent NACK with OS_DEADLINE_INFINITE -> real probe at/after 60 ms then OS_IO_ERROR */
  g_chips[0].nacks_per_write = 0u;
  g_chips[0].permanent_nack = false;
  /* Make write succeed, then flip permanent_nack via nacks_per_write = 1000 */
  g_chips[0].nacks_per_write = 1000u;
  g_chips[0].probe_calls = 0u;
  t0 = os_typed_now_ns();
  res = os_mtd_write(mtd, 1u, &byte, 1u, OS_DEADLINE_INFINITE);
  TEST_CHECK(res.code == OS_IO_ERROR);
  TEST_CHECK(g_chips[0].last_probe_time_ns >= t0 + UINT64_C(60000000));
  TEST_CHECK(g_chips[0].probe_calls >= 7u);

  /* Drain pending write after clearing NACKs */
  g_chips[0].busy_nacks_left = 0u;
  g_chips[0].nacks_per_write = 0u;
  TEST_CHECK(os_mtd_read(mtd, 1u, &byte, 1u, OS_DEADLINE_MS(200)).code == OS_OK);

  /* Case C: Tight caller_deadline (5 ms under 10 ms tick) -> OS_TIMEOUT */
  g_chips[0].nacks_per_write = 10u;
  g_chips[0].probe_calls = 0u;
  res = os_mtd_write(mtd, 2u, &byte, 1u, OS_DEADLINE_MS(5));
  TEST_CHECK(res.code == OS_TIMEOUT);

  /* Clear busy & drain */
  g_chips[0].busy_nacks_left = 0u;
  g_chips[0].nacks_per_write = 0u;
  TEST_CHECK(os_mtd_read(mtd, 2u, &byte, 1u, OS_DEADLINE_MS(200)).code == OS_OK);

  /* Case D: Non-NACK error (OS_I2C_ERR_BUS_STUCK) propagates immediately with 0 retries */
  g_chips[0].has_inject_probe_err = true;
  g_chips[0].inject_probe_err =
    (os_result){ OS_IO_ERROR, OS_DOMAIN_I2C, 0u, OS_I2C_ERR_BUS_STUCK };
  g_chips[0].probe_calls = 0u;
  res = os_mtd_write(mtd, 3u, &byte, 1u, OS_DEADLINE_MS(200));
  TEST_CHECK(res.code == OS_IO_ERROR &&
             os_i2c_result_detail(res) == OS_I2C_ERR_BUS_STUCK);
  TEST_CHECK(g_chips[0].probe_calls == 1u);

  TEST_CHECK(os_mtd_close(mtd, OS_DEADLINE_MS(200)).code == OS_OK);
  os_mtd_family_reset();
  mock_i2c_reset();
  fixture_deinit(&fx);
  return 0;
}

/* =========================================================================
 * Test 6: Hot-reset probe() retry, non-NACK passthrough & offline detection
 * =========================================================================
 */

static int test_probe_hot_reset_and_errors(void)
{
  static eeprom_fixture fx;
  os_result res;

  /* 6a: 1st NACK (hot reset during t_WR), 2nd ACK -> OS_OK */
  os_mtd_family_reset();
  mock_i2c_reset();
  vclock_reset(0u);
  fixture_init(&fx, "i2c4", "eeprom0", 0x50u, 2048u, 16u, 1u, 5u, NULL);
  mock_chip_init(0u, &fx.bus_desc, 0x50u, 2048u, 16u, 1u, false);
  g_chips[0].busy_nacks_left = 1u;

  res = fixture_probe(&fx);
  TEST_CHECK(res.code == OS_OK);
  TEST_CHECK(g_chips[0].probe_calls == 2u);
  TEST_CHECK(g_i2c_open_count == 0u);

  /* 6b: Non-NACK error propagates immediately without retry */
  os_mtd_family_reset();
  mock_i2c_reset();
  vclock_reset(0u);
  fixture_init(&fx, "i2c4", "eeprom0", 0x50u, 2048u, 16u, 1u, 5u, NULL);
  mock_chip_init(0u, &fx.bus_desc, 0x50u, 2048u, 16u, 1u, false);
  g_chips[0].has_inject_probe_err = true;
  g_chips[0].inject_probe_err =
    (os_result){ OS_IO_ERROR, OS_DOMAIN_I2C, 0u, OS_I2C_ERR_BUS_STUCK };

  res = fixture_probe(&fx);
  TEST_CHECK(res.code == OS_IO_ERROR &&
             os_i2c_result_detail(res) == OS_I2C_ERR_BUS_STUCK);
  TEST_CHECK(g_chips[0].probe_calls == 1u);
  TEST_CHECK(g_i2c_open_count == 0u);

  /* 6c: All 3 NACKs -> OS_NOT_FOUND with 0 leaked handles */
  os_mtd_family_reset();
  mock_i2c_reset();
  vclock_reset(0u);
  fixture_init(&fx, "i2c4", "eeprom0", 0x50u, 2048u, 16u, 1u, 5u, NULL);
  mock_chip_init(0u, &fx.bus_desc, 0x50u, 2048u, 16u, 1u, false);
  g_chips[0].permanent_nack = true;

  res = fixture_probe(&fx);
  TEST_CHECK(res.code == OS_NOT_FOUND);
  TEST_CHECK(g_chips[0].probe_calls == 3u);
  TEST_CHECK(g_i2c_open_count == 0u);

  os_mtd_family_reset();
  mock_i2c_reset();
  fixture_deinit(&fx);
  return 0;
}

/* =========================================================================
 * Test 7: Optional WP GPIO protection & restore error propagation
 * =========================================================================
 */

static int test_wp_gpio_protection_and_errors(void)
{
  static eeprom_fixture fx;
  os_mtd mtd = OS_MTD_INVALID;
  uint8_t tx[8] = { 1u, 2u, 3u, 4u, 5u, 6u, 7u, 8u };
  uint8_t rx[8];
  os_result res;

  /* 7a: Input GPIO rejected at probe() */
  os_mtd_family_reset();
  mock_i2c_reset();
  mock_gpio_reset(OS_GPIO_DIR_INPUT);
  vclock_reset(0u);
  fixture_init(&fx, "i2c4", "eeprom0", 0x50u, 2048u, 16u, 1u, 5u, &g_wp_desc);
  mock_chip_init(0u, &fx.bus_desc, 0x50u, 2048u, 16u, 1u, true);

  TEST_CHECK(fixture_probe(&fx).code == OS_INVALID_ARGUMENT);
  TEST_CHECK(g_wp_pin.open_count == 0u);

  /* 7b: Output GPIO enforces ACTIVE on probe/open/idle, INACTIVE on write, ACTIVE on exit */
  os_mtd_family_reset();
  mock_i2c_reset();
  mock_gpio_reset(OS_GPIO_DIR_OUTPUT);
  vclock_reset(0u);
  fixture_init(&fx, "i2c4", "eeprom0", 0x50u, 2048u, 16u, 1u, 5u, &g_wp_desc);
  mock_chip_init(0u, &fx.bus_desc, 0x50u, 2048u, 16u, 1u, true);

  TEST_CHECK(fixture_probe(&fx).code == OS_OK);
  TEST_CHECK(g_wp_pin.level == OS_GPIO_ACTIVE);
  TEST_CHECK(g_wp_pin.open_count == 0u);

  TEST_CHECK(os_mtd_open_device(&fx.dev_desc, &mtd).code == OS_OK);
  TEST_CHECK(g_wp_pin.open_count == 1u);
  TEST_CHECK(g_wp_pin.level == OS_GPIO_ACTIVE);

  TEST_CHECK(os_mtd_write(mtd, 0x20u, tx, sizeof(tx), OS_DEADLINE_MS(200)).code == OS_OK);
  TEST_CHECK(!g_chips[0].wp_violation_on_write);
  TEST_CHECK(g_wp_pin.level == OS_GPIO_ACTIVE);
  TEST_CHECK(g_wp_pin.inactive_writes == 1u);
  memset(rx, 0, sizeof(rx));
  TEST_CHECK(os_mtd_read(mtd, 0x20u, rx, sizeof(rx), OS_DEADLINE_MS(200)).code == OS_OK);
  TEST_CHECK(memcmp(tx, rx, sizeof(tx)) == 0);

  /* 7c: Failure to deassert WP aborts immediately with 0 I2C writes */
  g_chips[0].write_calls = 0u;
  g_wp_pin.fail_next_inactive = true;
  g_wp_pin.next_inactive_rc = (os_result){ OS_IO_ERROR, OS_DOMAIN_GPIO, 0u, 1u };
  res = os_mtd_write(mtd, 0x30u, tx, sizeof(tx), OS_DEADLINE_MS(200));
  TEST_CHECK(res.code == OS_IO_ERROR && res.domain == OS_DOMAIN_GPIO);
  TEST_CHECK(g_chips[0].write_calls == 0u);
  TEST_CHECK(g_wp_pin.level == OS_GPIO_ACTIVE);

  /* 7d: Write succeeds, but restoring WP ACTIVE fails -> error MUST propagate! */
  g_wp_pin.fail_next_active = true;
  g_wp_pin.next_active_rc = (os_result){ OS_IO_ERROR, OS_DOMAIN_GPIO, 0u, 2u };
  res = os_mtd_write(mtd, 0x30u, tx, sizeof(tx), OS_DEADLINE_MS(200));
  TEST_CHECK(res.code == OS_IO_ERROR && res.domain == OS_DOMAIN_GPIO && res.detail == 2u);

  /* 7e: Write error (bus stuck during ACK poll) STILL restores WP ACTIVE */
  g_chips[0].has_inject_probe_err = true;
  g_chips[0].inject_probe_err =
    (os_result){ OS_IO_ERROR, OS_DOMAIN_I2C, 0u, OS_I2C_ERR_BUS_STUCK };
  res = os_mtd_write(mtd, 0x40u, tx, sizeof(tx), OS_DEADLINE_MS(200));
  TEST_CHECK(res.code == OS_IO_ERROR &&
             os_i2c_result_detail(res) == OS_I2C_ERR_BUS_STUCK);
  TEST_CHECK(g_wp_pin.level == OS_GPIO_ACTIVE);

  TEST_CHECK(os_mtd_close(mtd, OS_DEADLINE_MS(200)).code == OS_OK);
  TEST_CHECK(g_wp_pin.open_count == 0u);
  TEST_CHECK(g_wp_pin.level == OS_GPIO_ACTIVE);
  os_mtd_family_reset();
  mock_i2c_reset();
  fixture_deinit(&fx);
  return 0;
}

/* =========================================================================
 * Test 8: close() rollback recovery + write_pending drain across close/open
 *         + WP-protected drain + dual-instance isolation
 * =========================================================================
 */

static int test_rollback_write_pending_and_dual_instance(void)
{
  static eeprom_fixture fx0;
  static eeprom_fixture fx1;
  os_mtd mtd0 = OS_MTD_INVALID;
  os_mtd mtd1 = OS_MTD_INVALID;
  uint8_t tx0[16];
  uint8_t tx1[16];
  uint8_t rx[16];
  uint32_t i;
  os_result res;

  os_mtd_family_reset();
  mock_i2c_reset();
  mock_gpio_reset(OS_GPIO_DIR_OUTPUT);
  vclock_reset(UINT64_C(1000000)); /* 1 ms quantum */

  fixture_init(&fx0, "i2c4", "eeprom0", 0x50u, 2048u, 16u, 1u, 5u, &g_wp_desc);
  mock_chip_init(0u, &fx0.bus_desc, 0x50u, 2048u, 16u, 1u, true);

  fixture_init(&fx1, "i2c2", "eeprom1", 0x52u, 32768u, 64u, 2u, 5u, NULL);
  mock_chip_init(1u, &fx1.bus_desc, 0x52u, 32768u, 64u, 2u, false);

  TEST_CHECK(fixture_probe(&fx0).code == OS_OK);
  TEST_CHECK(fixture_probe(&fx1).code == OS_OK);

  TEST_CHECK(os_mtd_open_device(&fx0.dev_desc, &mtd0).code == OS_OK);
  TEST_CHECK(os_mtd_open_device(&fx1.dev_desc, &mtd1).code == OS_OK);

  /* 8a: Abort mid-read (simulating close() timeout rollback) MUST NOT poison next I/O */
  for (i = 0u; i < 16u; i++)
    {
      tx0[i] = (uint8_t)(0x40u + i);
      tx1[i] = (uint8_t)(0x80u + i);
    }
  TEST_CHECK(os_mtd_write(mtd0, 0x10u, tx0, 16u, OS_DEADLINE_MS(200)).code == OS_OK);
  TEST_CHECK(os_mtd_write(mtd1, 0x10u, tx1, 16u, OS_DEADLINE_MS(200)).code == OS_OK);

  g_chips[0].abort_on_next_read_hw = fx0.mtd_storage.port.hw;
  res = os_mtd_read(mtd0, 0x10u, rx, 16u, OS_DEADLINE_MS(200));
  TEST_CHECK(res.code == OS_CANCELLED);
  TEST_CHECK(g_i2c_abort_calls >= 8u);

  /* Immediately following read & write succeed cleanly (no abort_requested poison) */
  memset(rx, 0, sizeof(rx));
  TEST_CHECK(os_mtd_read(mtd0, 0x10u, rx, 16u, OS_DEADLINE_MS(200)).code == OS_OK);
  TEST_CHECK(memcmp(tx0, rx, 16u) == 0);

  /* 8b: Unsettled t_WR (timeout during ACK poll) auto-drains on subsequent read() */
  g_chips[0].nacks_per_write = 3u;
  res = os_mtd_write(mtd0, 0x20u, tx0, 16u, OS_DEADLINE_MS(1));
  TEST_CHECK(res.code == OS_TIMEOUT);
  TEST_CHECK(g_chips[0].busy_nacks_left > 0u);
  TEST_CHECK(g_wp_pin.level == OS_GPIO_ACTIVE);

  g_chips[0].nacks_per_write = 0u;
  memset(rx, 0, sizeof(rx));
  TEST_CHECK(os_mtd_read(mtd0, 0x20u, rx, 16u, OS_DEADLINE_MS(200)).code == OS_OK);
  TEST_CHECK(g_chips[0].busy_nacks_left == 0u);
  TEST_CHECK(memcmp(tx0, rx, 16u) == 0);

  /* 8c: CRITICAL Round 2 check — rapid close() -> open() -> read() preserves write_pending! */
  g_chips[0].nacks_per_write = 3u;
  res = os_mtd_write(mtd0, 0x30u, tx0, 16u, OS_DEADLINE_MS(1));
  TEST_CHECK(res.code == OS_TIMEOUT);
  TEST_CHECK(g_chips[0].busy_nacks_left > 0u);

  TEST_CHECK(os_mtd_close(mtd0, OS_DEADLINE_MS(200)).code == OS_OK);
  TEST_CHECK(os_mtd_open_device(&fx0.dev_desc, &mtd0).code == OS_OK);
  g_chips[0].nacks_per_write = 0u;
  memset(rx, 0, sizeof(rx));
  /* Without preserving write_pending across close/open, this read would hit NACK! */
  TEST_CHECK(os_mtd_read(mtd0, 0x30u, rx, 16u, OS_DEADLINE_MS(200)).code == OS_OK);
  TEST_CHECK(g_chips[0].busy_nacks_left == 0u);
  TEST_CHECK(memcmp(tx0, rx, 16u) == 0);

  /* 8d: Unsettled t_WR followed by write() drains WHILE WP remains ACTIVE */
  g_chips[0].nacks_per_write = 3u;
  res = os_mtd_write(mtd0, 0x40u, tx0, 16u, OS_DEADLINE_MS(1));
  TEST_CHECK(res.code == OS_TIMEOUT);
  TEST_CHECK(g_chips[0].busy_nacks_left > 0u);

  g_chips[0].nacks_per_write = 0u;
  g_chips[0].record_wp_on_probe = true;
  g_chips[0].wp_inactive_during_drain = false;
  /* Note: during drain probes, WP must be ACTIVE; after drain, WP goes INACTIVE
   * for the new write and its own post-write probe. So check ONLY while busy_nacks_left > 0
   * by testing a drain-only read or inspecting before write completes.
   * Let's verify using abort_on_next_probe_hw so drain stops before WP unlocks!
   */
  g_chips[0].record_wp_on_probe = true;
  g_chips[0].abort_on_next_probe_hw = fx0.mtd_storage.port.hw;
  g_wp_pin.inactive_writes = 0u;
  res = os_mtd_write(mtd0, 0x50u, tx0, 16u, OS_DEADLINE_MS(200));
  TEST_CHECK(res.code == OS_CANCELLED);
  TEST_CHECK(!g_chips[0].wp_inactive_during_drain);
  TEST_CHECK(g_wp_pin.inactive_writes == 0u); /* WP was NEVER unlocked while draining! */
  TEST_CHECK(g_wp_pin.level == OS_GPIO_ACTIVE);
  g_chips[0].record_wp_on_probe = false;

  /* Now allow drain + write to complete cleanly */
  TEST_CHECK(os_mtd_write(mtd0, 0x50u, tx0, 16u, OS_DEADLINE_MS(200)).code == OS_OK);
  TEST_CHECK(g_wp_pin.level == OS_GPIO_ACTIVE);

  /* 8e: Dual-instance isolation: close eeprom0, verify eeprom1 completely unaffected */
  TEST_CHECK(os_mtd_close(mtd0, OS_DEADLINE_MS(200)).code == OS_OK);
  memset(rx, 0, sizeof(rx));
  TEST_CHECK(os_mtd_read(mtd1, 0x10u, rx, 16u, OS_DEADLINE_MS(200)).code == OS_OK);
  TEST_CHECK(memcmp(tx1, rx, 16u) == 0);
  TEST_CHECK(os_mtd_close(mtd1, OS_DEADLINE_MS(200)).code == OS_OK);
  TEST_CHECK(g_i2c_open_count == 0u);
  TEST_CHECK(g_wp_pin.open_count == 0u);

  os_mtd_family_reset();
  mock_i2c_reset();
  fixture_deinit(&fx1);
  fixture_deinit(&fx0);
  return 0;
}

/* =========================================================================
 * Test 9: Untrusted DTB Negative Matrix
 * =========================================================================
 */

static int test_untrusted_dtb_negative_matrix(void)
{
  static eeprom_fixture fx;

  os_mtd_family_reset();
  mock_i2c_reset();
  vclock_reset(0u);

  /* Null args */
  TEST_CHECK(at24cxx_driver.probe(NULL, NULL).code == OS_INVALID_ARGUMENT);

  /* Wrong dev->family -> OS_TYPE_MISMATCH */
  fixture_init(&fx, "i2c4", "bad_fam", 0x50u, 2048u, 16u, 1u, 5u, NULL);
  fx.dev_desc.family = OS_FAMILY_I2C;
  TEST_CHECK(fixture_probe(&fx).code == OS_TYPE_MISMATCH);

  /* Missing drv_priv -> OS_UNAVAILABLE */
  fixture_init(&fx, "i2c4", "no_priv", 0x50u, 2048u, 16u, 1u, 5u, NULL);
  fx.dev_desc.drv_priv = 0u;
  TEST_CHECK(fixture_probe(&fx).code == OS_UNAVAILABLE);

  /* Wrong parent family -> OS_TYPE_MISMATCH */
  fixture_init(&fx, "spi1", "bad_parent", 0x50u, 2048u, 16u, 1u, 5u, NULL);
  fx.bus_desc.family = OS_FAMILY_SPI;
  TEST_CHECK(fixture_probe(&fx).code == OS_TYPE_MISMATCH);

  /* Parent not READY -> OS_DEPENDENCY_FAILED */
  fixture_init(&fx, "i2c4", "unready_parent", 0x50u, 2048u, 16u, 1u, 5u, NULL);
  fx.bus_desc.state = OS_DEVICE_STATE_FAILED;
  TEST_CHECK(fixture_probe(&fx).code == OS_DEPENDENCY_FAILED);

  /* Bad addr_bytes (0, 3) */
  fixture_init(&fx, "i2c4", "bad_ab", 0x50u, 2048u, 16u, 0u, 5u, NULL);
  TEST_CHECK(fixture_probe(&fx).code == OS_INVALID_ARGUMENT);
  fixture_init(&fx, "i2c4", "bad_ab3", 0x50u, 2048u, 16u, 3u, 5u, NULL);
  TEST_CHECK(fixture_probe(&fx).code == OS_INVALID_ARGUMENT);

  /* Bad total_bytes (64, non-pow2 300, >131072) */
  fixture_init(&fx, "i2c4", "bad_tb1", 0x50u, 64u, 8u, 1u, 5u, NULL);
  TEST_CHECK(fixture_probe(&fx).code == OS_INVALID_ARGUMENT);
  fixture_init(&fx, "i2c4", "bad_tb2", 0x50u, 300u, 16u, 1u, 5u, NULL);
  TEST_CHECK(fixture_probe(&fx).code == OS_INVALID_ARGUMENT);
  fixture_init(&fx, "i2c4", "bad_tb3", 0x50u, 262144u, 256u, 2u, 5u, NULL);
  TEST_CHECK(fixture_probe(&fx).code == OS_INVALID_ARGUMENT);

  /* Bad page_size (4, non-pow2 12, >256, >total_bytes) */
  fixture_init(&fx, "i2c4", "bad_pg1", 0x50u, 2048u, 4u, 1u, 5u, NULL);
  TEST_CHECK(fixture_probe(&fx).code == OS_INVALID_ARGUMENT);
  fixture_init(&fx, "i2c4", "bad_pg2", 0x50u, 2048u, 12u, 1u, 5u, NULL);
  TEST_CHECK(fixture_probe(&fx).code == OS_INVALID_ARGUMENT);
  fixture_init(&fx, "i2c4", "bad_pg3", 0x50u, 32768u, 512u, 2u, 5u, NULL);
  TEST_CHECK(fixture_probe(&fx).code == OS_INVALID_ARGUMENT);
  fixture_init(&fx, "i2c4", "bad_pg4", 0x50u, 128u, 256u, 1u, 5u, NULL);
  TEST_CHECK(fixture_probe(&fx).code == OS_INVALID_ARGUMENT);

  /* Bad addr_count (AddrBytes=1, TotalBytes=4096 -> 16 > 8) */
  fixture_init(&fx, "i2c4", "bad_ac", 0x50u, 4096u, 16u, 1u, 5u, NULL);
  TEST_CHECK(fixture_probe(&fx).code == OS_INVALID_ARGUMENT);

  /* Misaligned base address (BL24C16F at 0x51) */
  fixture_init(&fx, "i2c4", "bad_align", 0x51u, 2048u, 16u, 1u, 5u, NULL);
  TEST_CHECK(fixture_probe(&fx).code == OS_INVALID_ARGUMENT);

  /* Reserved 7-bit address (0x07, 0x78) */
  fixture_init(&fx, "i2c4", "bad_res1", 0x07u, 256u, 8u, 1u, 5u, NULL);
  TEST_CHECK(fixture_probe(&fx).code == OS_INVALID_ARGUMENT);
  fixture_init(&fx, "i2c4", "bad_res2", 0x78u, 256u, 8u, 1u, 5u, NULL);
  TEST_CHECK(fixture_probe(&fx).code == OS_INVALID_ARGUMENT);

  /* Bad write_cycle_ms (0, 51) */
  fixture_init(&fx, "i2c4", "bad_twr0", 0x50u, 2048u, 16u, 1u, 0u, NULL);
  TEST_CHECK(fixture_probe(&fx).code == OS_INVALID_ARGUMENT);
  fixture_init(&fx, "i2c4", "bad_twr51", 0x50u, 2048u, 16u, 1u, 51u, NULL);
  TEST_CHECK(fixture_probe(&fx).code == OS_INVALID_ARGUMENT);

  TEST_CHECK(g_i2c_open_count == 0u);
  os_mtd_family_reset();
  mock_i2c_reset();
  fixture_deinit(&fx);
  return 0;
}

int main(void)
{
  if (test_bl24c16f_multi_addr_and_page_split() != 0)
    {
      return 1;
    }
  if (test_at24c256_2byte_and_chunked_read() != 0)
    {
      return 1;
    }
  if (test_at24c1024_full_page_and_64kb_switch() != 0)
    {
      return 1;
    }
  if (test_overwrite_and_erase() != 0)
    {
      return 1;
    }
  if (test_ack_polling_quantized_clock() != 0)
    {
      return 1;
    }
  if (test_probe_hot_reset_and_errors() != 0)
    {
      return 1;
    }
  if (test_wp_gpio_protection_and_errors() != 0)
    {
      return 1;
    }
  if (test_rollback_write_pending_and_dual_instance() != 0)
    {
      return 1;
    }
  if (test_untrusted_dtb_negative_matrix() != 0)
    {
      return 1;
    }

  printf("test_at24cxx: ALL 9 SUITES PASSED\n");
  return 0;
}
