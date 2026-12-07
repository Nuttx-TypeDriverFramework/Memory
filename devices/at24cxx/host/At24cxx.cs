using System.Numerics;
using System.Runtime.CompilerServices;
using CSConfig.Hardware;
using CSConfig.NuttX.Families;

namespace Memory.Devices.At24cxx;

public sealed record At24cxxSpec(
    string Name,
    uint TotalBytes,
    ushort PageSize,
    byte AddrBytes,
    uint MaxHz = 400_000u,
    byte WriteCycleMs = 5)
{
    public uint BlockBytes => AddrBytes == 1 ? 256u : AddrBytes == 2 ? 65536u : 0u;
    public uint AddrCount => BlockBytes == 0u ? 0u : Math.Max(1u, TotalBytes / BlockBytes);

    public static At24cxxSpec AT24C01   { get; } = new("AT24C01",     128,   8, AddrBytes: 1, MaxHz:   400_000, WriteCycleMs: 5);
    public static At24cxxSpec AT24C02   { get; } = new("AT24C02",     256,   8, AddrBytes: 1, MaxHz:   400_000, WriteCycleMs: 5);
    public static At24cxxSpec AT24C04   { get; } = new("AT24C04",     512,  16, AddrBytes: 1, MaxHz:   400_000, WriteCycleMs: 5);
    public static At24cxxSpec AT24C08   { get; } = new("AT24C08",    1024,  16, AddrBytes: 1, MaxHz:   400_000, WriteCycleMs: 5);
    public static At24cxxSpec AT24C16   { get; } = new("AT24C16",    2048,  16, AddrBytes: 1, MaxHz:   400_000, WriteCycleMs: 5);
    public static At24cxxSpec BL24C16F  { get; } = new("BL24C16F",   2048,  16, AddrBytes: 1, MaxHz: 1_000_000, WriteCycleMs: 5);
    public static At24cxxSpec AT24C32   { get; } = new("AT24C32",    4096,  32, AddrBytes: 2, MaxHz:   400_000, WriteCycleMs: 5);
    public static At24cxxSpec AT24C64   { get; } = new("AT24C64",    8192,  32, AddrBytes: 2, MaxHz:   400_000, WriteCycleMs: 5);
    public static At24cxxSpec AT24C128  { get; } = new("AT24C128",  16384,  64, AddrBytes: 2, MaxHz:   400_000, WriteCycleMs: 5);
    public static At24cxxSpec AT24C256  { get; } = new("AT24C256",  32768,  64, AddrBytes: 2, MaxHz:   400_000, WriteCycleMs: 5);
    public static At24cxxSpec AT24C512  { get; } = new("AT24C512",  65536, 128, AddrBytes: 2, MaxHz:   400_000, WriteCycleMs: 5);
    public static At24cxxSpec AT24C1024 { get; } = new("AT24C1024", 131072, 256, AddrBytes: 2, MaxHz:   400_000, WriteCycleMs: 5);
}

public sealed record At24cxx : DeviceNode, II2cDeviceNode, IBindableDeviceNode, IExtraConfigNode
{
    public const ushort DefaultI2cAddress = 0x50;
    private const string At24cxxHeader = "<at24cxx/at24cxx.h>";

    /* CRITICAL for Gate 1 derived boards: wp_gpio_dev MUST use CRefNode(null!) in DriverConfigSchema
     * so the firmware DTB schema always emits OS_DTB_FIELD_REF_NODE even when the main board leaves WpPin null.
     */
    private static readonly CStruct DriverConfigSchema = new(
        new CType("at24cxx_driver_config_t", At24cxxHeader),
        [
            new CField("wp_gpio_dev", new CRefNode(null!)),
            new CField("total_bytes", new CInt(2048u, CIntKind.U32)),
            new CField("i2c_addr", new CInt(DefaultI2cAddress, CIntKind.U16)),
            new CField("page_size", new CInt(16u, CIntKind.U16)),
            new CField("addr_bytes", new CInt(1u, CIntKind.U8)),
            new CField("write_cycle_ms", new CInt(5u, CIntKind.U8))
        ]);

    public static DriverRef DriverRef { get; } = new(
        Symbol: "at24cxx_driver",
        Compatible: "atmel,24cxx",
        Header: At24cxxHeader,
        ConfigSymbol: "AT24CXX",
        Family: MtdFamily.Ref,
        ConfigSchema: DriverConfigSchema,
        PrivStateType: new CType("at24cxx_priv_storage", At24cxxHeader));

    public At24cxx(
        string name,
        [CallerFilePath] string callerFile = "",
        [CallerMemberName] string callerMember = "")
        : base(name, callerFile, callerMember)
    {
    }

    public required At24cxxSpec Spec { get; init; }
    public ushort Address { get; init; } = DefaultI2cAddress;
    public IGpioNode? WpPin { get; init; }
    public II2cBus? Parent { get; init; }
    protected override IDeviceNode? ParentNode => Parent;

    public override FamilyRef Family => MtdFamily.Ref;
    public override DriverRef Driver => DriverRef;
    public override InitLevel Level => InitLevel.External;
    public override IEnumerable<ResourceUse> Resources => [];

    public uint RequiredI2cSessions =>
        Spec is not null && Spec.AddrCount is >= 1u and <= 8u && BitOperations.IsPow2(Spec.AddrCount)
            ? Spec.AddrCount
            : 1u;

    IEnumerable<IDeviceNode> IBindableDeviceNode.DeclaredReferences =>
        WpPin is not null ? [WpPin] : [];

    public IReadOnlyList<string> ExtraConfigSymbols =>
        WpPin is not null ? ["OS_I2C", "OS_GPIO"] : ["OS_I2C"];

    public override CValue FamilyConfig => new CStruct(
        MtdFamily.Ref.FamilyConfigType,
        [
            new CField("flags", new CInt(0, CIntKind.U32))
        ]);

    /* Null-safe so BoardProfiles validation pipeline never throws NRE when Spec is null. */
    public override CValue HwConfig => new CStruct(
        Driver.ConfigType,
        [
            new CField("wp_gpio_dev", WpPin is not null ? new CRefNode(WpPin) : CNull.Value),
            new CField("total_bytes", new CInt(Spec?.TotalBytes ?? 0u, CIntKind.U32)),
            new CField("i2c_addr", new CInt(Address, CIntKind.U16)),
            new CField("page_size", new CInt(Spec?.PageSize ?? 0u, CIntKind.U16)),
            new CField("addr_bytes", new CInt(Spec?.AddrBytes ?? 0u, CIntKind.U8)),
            new CField("write_cycle_ms", new CInt(Spec?.WriteCycleMs ?? 0u, CIntKind.U8))
        ]);

    public IDeviceNode Bind(NodeBindContext ctx)
    {
        ArgumentNullException.ThrowIfNull(ctx);

        var remappedWp = ctx.ResolveOrNull(WpPin);
        var effectiveParent = ctx.AssignedParent ?? (IDeviceNode?)Parent;

        if (effectiveParent is null)
        {
            if (!ctx.IsRemapOnly)
            {
                ctx.Error(Source, "OSCFG_TOPOLOGY",
                    $"AT24Cxx EEPROM device '{Name}' requires a parent I2C bus.");
            }

            return this with { WpPin = remappedWp };
        }

        if (effectiveParent is not II2cBus i2cParent)
        {
            if (!ctx.IsRemapOnly)
            {
                ctx.Error(Source, "OSCFG_TOPOLOGY",
                    $"AT24Cxx EEPROM device '{Name}' requires a parent I2C bus, got '{effectiveParent.GetType().Name}'.");
            }

            return this with { WpPin = remappedWp };
        }

        var resolvedParent = ctx.Resolve(i2cParent);
        return this with
        {
            Parent = resolvedParent,
            WpPin = remappedWp
        };
    }

    public override int GetHashCode() => RuntimeHelpers.GetHashCode(this);

    public override void Validate(ValidationContext ctx)
    {
        ArgumentNullException.ThrowIfNull(ctx);

        if (WpPin is { } wp)
        {
            if (wp.Direction != GpioDirection.Output)
            {
                ctx.Error(Source, "OSCFG_CONFIG_MISSING",
                    $"AT24Cxx EEPROM device '{Name}' WpPin '{wp.Name}' must be configured as an Output GPIO line.");
            }

            if (wp.InitialLevel != GpioLevel.Active)
            {
                ctx.Warning(Source, "OSCFG_CONFIG_MISSING",
                    $"AT24Cxx EEPROM device '{Name}' WpPin '{wp.Name}' has InitialLevel={wp.InitialLevel}; " +
                    "recommend GpioMode.Output(initialActive: true) to keep EEPROM write-protected during the boot window before probe().");
            }

            ctx.Claim(new ResourceKey("gpio-consumer", wp.Name), Source, Name, "OSCFG_RESOURCE_CONFLICT");
        }

        if (Parent is null)
        {
            ctx.Error(Source, "OSCFG_TOPOLOGY",
                $"AT24Cxx EEPROM device '{Name}' requires a parent I2C bus.");
        }

        if (Spec is null)
        {
            ctx.Error(Source, "OSCFG_CONFIG_MISSING",
                $"AT24Cxx EEPROM device '{Name}' requires a non-null Spec.");

            if (Parent is null && !I2cFamily.IsValid7BitAddress(Address))
            {
                ctx.Error(Source, "OSCFG_VALUE_RANGE",
                    $"AT24Cxx EEPROM device '{Name}' I2C base address 0x{Address:X2} is outside valid 7-bit range 0x{I2cFamily.Min7BitAddress:X2}..0x{I2cFamily.Max7BitAddress:X2}.");
            }

            return;
        }

        bool addrBytesValid = Spec.AddrBytes is 1 or 2;
        if (!addrBytesValid)
        {
            ctx.Error(Source, "OSCFG_VALUE_RANGE",
                $"AT24Cxx EEPROM device '{Name}' Spec.AddrBytes ({Spec.AddrBytes}) must be 1 or 2.");
        }

        bool totalBytesValid = Spec.TotalBytes is >= 128u and <= 131072u && BitOperations.IsPow2(Spec.TotalBytes);
        if (!totalBytesValid)
        {
            ctx.Error(Source, "OSCFG_VALUE_RANGE",
                $"AT24Cxx EEPROM device '{Name}' Spec.TotalBytes ({Spec.TotalBytes}) must be a power of 2 in 128..131072.");
        }

        uint blockBytes = Spec.BlockBytes;
        bool pageSizeValid = Spec.PageSize is >= 8 and <= 256 && BitOperations.IsPow2(Spec.PageSize);
        if (!pageSizeValid)
        {
            ctx.Error(Source, "OSCFG_VALUE_RANGE",
                $"AT24Cxx EEPROM device '{Name}' Spec.PageSize ({Spec.PageSize}) must be a power of 2 in 8..256.");
        }
        else if (totalBytesValid && Spec.PageSize > Spec.TotalBytes)
        {
            ctx.Error(Source, "OSCFG_VALUE_RANGE",
                $"AT24Cxx EEPROM device '{Name}' Spec.PageSize ({Spec.PageSize}) cannot exceed Spec.TotalBytes ({Spec.TotalBytes}).");
        }
        else if (addrBytesValid && Spec.PageSize > blockBytes)
        {
            ctx.Error(Source, "OSCFG_VALUE_RANGE",
                $"AT24Cxx EEPROM device '{Name}' Spec.PageSize ({Spec.PageSize}) cannot exceed block span ({blockBytes} bytes).");
        }

        uint addrCount = Spec.AddrCount;
        bool addrCountValid = addrBytesValid &&
                              totalBytesValid &&
                              addrCount is >= 1u and <= 8u &&
                              BitOperations.IsPow2(addrCount);
        if (addrBytesValid && totalBytesValid && !addrCountValid)
        {
            ctx.Error(Source, "OSCFG_VALUE_RANGE",
                $"AT24Cxx EEPROM device '{Name}' derived I2C address count ({addrCount}) from TotalBytes={Spec.TotalBytes} and AddrBytes={Spec.AddrBytes} must be a power of 2 in 1..8.");
        }

        if (Spec.WriteCycleMs is < 1 or > 50)
        {
            ctx.Error(Source, "OSCFG_VALUE_RANGE",
                $"AT24Cxx EEPROM device '{Name}' Spec.WriteCycleMs ({Spec.WriteCycleMs}) must be within 1..50 ms.");
        }

        bool baseAddrAligned = false;
        if (addrCountValid)
        {
            baseAddrAligned = (Address & (addrCount - 1u)) == 0u;
            if (!baseAddrAligned)
            {
                ctx.Error(Source, "OSCFG_VALUE_RANGE",
                    $"AT24Cxx EEPROM device '{Name}' base address 0x{Address:X2} must be aligned to {addrCount} (mask 0x{addrCount - 1u:X2}) for {Spec.Name}.");
            }
        }

        if (Parent is null)
        {
            if (addrCountValid && baseAddrAligned)
            {
                uint lastAddr = Address + addrCount - 1u;
                if (!I2cFamily.IsValid7BitAddress(Address) ||
                    lastAddr > I2cFamily.Max7BitAddress)
                {
                    ctx.Error(Source, "OSCFG_VALUE_RANGE",
                        $"AT24Cxx EEPROM device '{Name}' I2C address range 0x{Address:X2}..0x{lastAddr:X2} is outside valid 7-bit range 0x{I2cFamily.Min7BitAddress:X2}..0x{I2cFamily.Max7BitAddress:X2}.");
                }
            }
            else if (!I2cFamily.IsValid7BitAddress(Address))
            {
                ctx.Error(Source, "OSCFG_VALUE_RANGE",
                    $"AT24Cxx EEPROM device '{Name}' I2C base address 0x{Address:X2} is outside valid 7-bit range 0x{I2cFamily.Min7BitAddress:X2}..0x{I2cFamily.Max7BitAddress:X2}.");
            }
        }
        else if (addrCountValid && baseAddrAligned)
        {
            Parent.ValidateSlaveRange(Address, addrCount, Spec.MaxHz, Source, ctx);
        }
        else if (!I2cFamily.IsValid7BitAddress(Address))
        {
            ctx.Error(Source, "OSCFG_VALUE_RANGE",
                $"AT24Cxx EEPROM device '{Name}' I2C base address 0x{Address:X2} is outside valid 7-bit range 0x{I2cFamily.Min7BitAddress:X2}..0x{I2cFamily.Max7BitAddress:X2}.");
        }
    }

    public static DriverSupport Support(
        uint maxDevices = 1,
        bool withGpio = false,
        [CallerFilePath] string file = "",
        [CallerMemberName] string member = "") =>
        MtdFamily.Support(
            DriverRef,
            maxDevices,
            withGpio ? ["OS_I2C", "OS_GPIO"] : ["OS_I2C"],
            file: file,
            member: member);
}
