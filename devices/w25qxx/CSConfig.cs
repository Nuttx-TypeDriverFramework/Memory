using CSConfig.Runtime;

namespace Memory.Devices.W25qxx.ConfigDescriptions;

internal sealed class W25qxxMenu : Menu
{
    public Config<bool> W25qxx { get; private set; } = null!;
    public Config<bool> W25qxxDebug { get; private set; } = null!;

    internal W25qxxMenu()
    {
        if (Symbols.TypedDriverFramework.Value)
        {
            W25qxx = this.Config<bool>("W25QXX")
                .Default(false);

            if (W25qxx.Value)
            {
                W25qxxDebug = this.Config<bool>("W25QXX_DEBUG")
                    .Prompt("Winbond W25Qxx NOR flash diagnostic logging")
                    .Default(false)
                    .Help("Optional software tuning flag visible only when W25QXX is included by board.cs.");
            }
        }
    }
}
