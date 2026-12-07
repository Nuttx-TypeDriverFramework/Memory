# Memory — External Memory & Storage Devices

Chip-independent out-of-tree module package (`id: "Memory"`) providing external non-volatile memory and storage drivers (I2C EEPROM, SPI/QSPI/OSPI NOR Flash, and future SPI NAND / FRAM / SDRAM / PSRAM presets) for the NuttX Typed Driver Framework.

## Modules

| Module ID | Kind | CMake Target | Path | Description |
| --- | --- | --- | --- | --- |
| `Memory.at24cxx` | `driver` | `Memory::at24cxx` | `devices/at24cxx/` | Industry-standard 24Cxx I2C EEPROM driver (`AT24C01`..`AT24C1024`, `BL24C16F`; compatible `atmel,24cxx`, `CONFIG_AT24CXX`, `OS_FAMILY_MTD` + `OS_MTD_CAP_NO_ERASE`) |
| `Memory.w25qxx` | `driver` | `Memory::w25qxx` | `devices/w25qxx/` | Winbond W25Qxx SPI NOR Flash driver (`winbond,w25qxx`, `CONFIG_W25QXX`, `OS_FAMILY_MTD`) & chip-independent QSPI/OSPI `QuadNorSpec` presets (`W25Q256JV`, `W25Q512JV`) |

## Usage in a Board Package

Declare dependencies in `module.json`:

```json
{
  "id": "Vendor.my-board",
  "kind": "board",
  "depends": [
    "Memory.w25qxx",
    "Memory.at24cxx"
  ]
}
```

Use in `devicetree/board.cs`:

```csharp
using Memory.Devices.At24cxx;
using Memory.Devices.W25qxx;

new I2c("i2c0", board.I2C0)
{
    Scl = board.SclPin,
    Sda = board.SdaPin,
    SpeedHz = 400_000,
    Devices =
    [
        new At24cxx("eeprom0") { Spec = At24cxxSpec.BL24C16F },
    ],
};
```
