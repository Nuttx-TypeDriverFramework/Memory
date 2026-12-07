#ifndef __MODULES_MEMORY_AT24CXX_INCLUDE_AT24CXX_H
#define __MODULES_MEMORY_AT24CXX_INCLUDE_AT24CXX_H

#include <nuttx/typed/driver.h>
#include <nuttx/typed/platform.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Parent I2C bus is obtained directly from dev->parent (zero redundant field).
 * wp_gpio_dev decodes via OS_DTB_FIELD_REF_NODE (NULL when WP is tied to GND).
 * block_bytes and addr_count are derived mathematically from (total_bytes, addr_bytes).
 */
struct at24cxx_driver_config
{
  const os_device_desc *wp_gpio_dev;    /* Optional write-protect output GPIO (NULL = unwired) */
  uint32_t              total_bytes;    /* Capacity in bytes: power of 2 in [128, 131072] */
  uint16_t              i2c_addr;       /* 7-bit I2C base address (0x08..0x77, block-aligned) */
  uint16_t              page_size;      /* Hardware write page size: power of 2 in [8, 256] */
  uint8_t               addr_bytes;     /* Word address width on wire: 1 or 2 */
  uint8_t               write_cycle_ms; /* Datasheet max t_WR in ms (default 5, range 1..50) */
};

typedef struct at24cxx_priv_storage
{
  _Alignas(8) uint8_t opaque[sizeof(uintptr_t) == 4u ? 416u : 480u];
} at24cxx_priv_storage;

_Static_assert(sizeof(at24cxx_priv_storage) ==
                 (sizeof(uintptr_t) == 4u ? 416u : 480u),
               "at24cxx_priv_storage size mismatch");
_Static_assert(_Alignof(at24cxx_priv_storage) >= 8u,
               "at24cxx_priv_storage must be at least 8-byte aligned");

OS_DRIVER_DECLARE(at24cxx_driver, struct at24cxx_driver_config);

#ifdef __cplusplus
}
#endif

#endif /* __MODULES_MEMORY_AT24CXX_INCLUDE_AT24CXX_H */
