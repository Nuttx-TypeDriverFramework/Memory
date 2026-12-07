using System.Runtime.CompilerServices;
using CSConfig.Hardware;
using CSConfig.NuttX.Families;

namespace Memory.Devices.W25qxx;

public sealed record W25qxx : DeviceNode, ISpiDeviceNode, IBindableDeviceNode
{
    private const string W25qxxHeader = "<w25qxx/w25qxx.h>";

    private static readonly CStruct DriverConfigSchema = new(
        new CType("w25qxx_driver_config_t", W25qxxHeader),
        [
            new CField("cs_id", new CInt(0, CIntKind.U32)),
            new CField("max_hz", new CInt(20_000_000, CIntKind.U32)),
            new CField("spi_mode", new CInt(0, CIntKind.U8)),
            new CField("cs_active_low", new CBool(true)),
            new CField("capacity_bytes", new CInt(0, CIntKind.U32))
        ]);

    public static DriverRef DriverRef { get; } = new(
        Symbol: "w25qxx_driver",
        Compatible: "winbond,w25qxx",
        Header: W25qxxHeader,
        ConfigSymbol: "W25QXX",
        Family: MtdFamily.Ref,
        ConfigSchema: DriverConfigSchema,
        PrivStateType: new CType("w25qxx_priv_storage", W25qxxHeader));

    /// <summary>
    /// Chip-independent JEDEC / 4-byte Quad-SPI NOR flash geometry and command specification
    /// for Winbond W25Q512JV. Contains zero SoC dependencies.
    /// </summary>
    public static QuadNorSpec W25Q512JV { get; } = new(
        Name: "W25Q512JV",
        ExpectedJedecId: 0x00EF4020u,
        TotalBytes: 64u * 1024u * 1024u,
        EraseSize: 4096u,
        BlockEraseSize: 65536u,
        PageSize: 256u,
        QuadReadCmd: 0x6C,
        QuadReadDummy: 8,
        QuadProgCmd: 0x34,
        SectorEraseCmd: 0x21,
        BlockEraseCmd: 0xDC,
        VolatileQeWrite: true,
        MaxHz: 104_000_000u);

    /// <summary>
    /// Chip-independent JEDEC / 4-byte Quad-SPI NOR flash geometry and command specification
    /// for Winbond W25Q256JV-IQ (256 Mbit = 32 MiB, JEDEC 0xEF4019). Zero SoC dependencies.
    /// </summary>
    public static QuadNorSpec W25Q256JV { get; } = new(
        Name: "W25Q256JV",
        ExpectedJedecId: 0x00EF4019u,
        TotalBytes: 32u * 1024u * 1024u,
        EraseSize: 4096u,
        BlockEraseSize: 65536u,
        PageSize: 256u,
        QuadReadCmd: 0x6C,
        QuadReadDummy: 8,
        QuadProgCmd: 0x34,
        SectorEraseCmd: 0x21,
        BlockEraseCmd: 0xDC,
        VolatileQeWrite: true,
        MaxHz: 104_000_000u);

    public W25qxx(
        string name,
        [CallerFilePath] string callerFile = "",
        [CallerMemberName] string callerMember = "")
        : base(name, callerFile, callerMember)
    {
    }

    public required PinSignal Cs { get; init; }
    public ISpiBus? Parent { get; init; }
    protected override IDeviceNode? ParentNode => Parent;

    public uint MaxHz { get; init; } = 20_000_000;
    public SpiMode Mode { get; init; } = SpiMode.Mode0;
    public uint CapacityBytes { get; init; } = 0;

    public bool CsActiveLow => Cs.IsActiveLow;

    public override FamilyRef Family => MtdFamily.Ref;
    public override DriverRef Driver => DriverRef;
    public override InitLevel Level => InitLevel.External;

    public IDeviceNode Bind(NodeBindContext ctx)
    {
        var effectiveParent = ctx.AssignedParent ?? (IDeviceNode?)Parent;
        if (effectiveParent is null)
        {
            if (!ctx.IsRemapOnly)
                ctx.Error(Source, "OSCFG_TOPOLOGY", $"W25Qxx device '{Name}' requires a parent SPI bus.");
            return this with { };
        }

        if (effectiveParent is not ISpiBus spiParent)
        {
            if (!ctx.IsRemapOnly)
                ctx.Error(Source, "OSCFG_TOPOLOGY",
                    $"W25Qxx device '{Name}' requires a parent SPI bus, got '{effectiveParent.GetType().Name}'.");
            return this with { };
        }

        var resolved = ctx.Resolve(spiParent);
        return this with { Parent = resolved };
    }

    public override int GetHashCode() => RuntimeHelpers.GetHashCode(this);

    public override IEnumerable<ResourceUse> Resources
    {
        get
        {
            if (Parent is null || Cs.Pin is null)
                yield break;

            yield return Parent.BuildCsPinResource(Cs.Pin, Cs.IsActiveLow, Source);
        }
    }

    public override CValue FamilyConfig => new CStruct(
        MtdFamily.Ref.FamilyConfigType,
        [
            new CField("flags", new CInt(0, CIntKind.U32))
        ]);

    public override CValue HwConfig => new CStruct(
        Driver.ConfigType,
        [
            new CField("cs_id", new CInt(Parent is not null && Cs.Pin is not null ? Parent.GetCsPinHandle(Cs.Pin, Cs.IsActiveLow, Source) : 0u, CIntKind.U32)),
            new CField("max_hz", new CInt(MaxHz, CIntKind.U32)),
            new CField("spi_mode", new CInt((byte)Mode, CIntKind.U8)),
            new CField("cs_active_low", new CBool(Cs.IsActiveLow)),
            new CField("capacity_bytes", new CInt(CapacityBytes, CIntKind.U32))
        ]);

    public override void Validate(ValidationContext ctx)
    {
        ArgumentNullException.ThrowIfNull(ctx);

        if (Parent is null)
        {
            ctx.Error(Source, "OSCFG_TOPOLOGY",
                $"W25Qxx device '{Name}' requires a parent SPI bus.");
        }

        if (Cs.Pin is null)
        {
            ctx.Error(Source, "OSCFG_PIN_CONFLICT",
                $"W25Qxx device '{Name}' requires a valid non-null CS pin signal.");
        }
        else if (Parent is not null)
        {
            Parent.ValidateCsPin(Cs.Pin, Source, ctx);
        }

        if (MaxHz == 0u)
        {
            ctx.Error(Source, "OSCFG_CLOCK_CONFLICT",
                $"W25Qxx device '{Name}' MaxHz must be greater than 0.");
        }

        if (Mode is not (SpiMode.Mode0 or SpiMode.Mode3))
        {
            ctx.Error(Source, "OSCFG_CONFIG_MISSING",
                $"W25Qxx device '{Name}' only supports SPI Mode 0 or Mode 3, got {Mode}.");
        }

        if (CapacityBytes != 0u && (CapacityBytes < 4096u || (CapacityBytes & 4095u) != 0u))
        {
            ctx.Error(Source, "OSCFG_CONFIG_MISSING",
                $"W25Qxx device '{Name}' explicit capacityBytes ({CapacityBytes}) must be a multiple of 4096.");
        }
    }

    public static DriverSupport Support(
        uint maxDevices = 1,
        [CallerFilePath] string file = "",
        [CallerMemberName] string member = "") =>
        MtdFamily.Support(DriverRef, maxDevices, file: file, member: member);
}
