#ifndef __MODULES_MEMORY_W25QXX_INCLUDE_W25QXX_H
#define __MODULES_MEMORY_W25QXX_INCLUDE_W25QXX_H

#include <nuttx/typed/driver.h>
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

struct w25qxx_driver_config
{
  uint32_t cs_id;
  uint32_t max_hz;
  uint8_t spi_mode;
  bool cs_active_low;
  uint32_t capacity_bytes;
};

typedef struct w25qxx_priv_storage
{
  _Alignas(8) uint8_t opaque[sizeof(uintptr_t) == 4u ? 88u : 128u];
} w25qxx_priv_storage;

OS_DRIVER_DECLARE(w25qxx_driver, struct w25qxx_driver_config);

#ifdef __cplusplus
}
#endif

#endif /* __MODULES_MEMORY_W25QXX_INCLUDE_W25QXX_H */
