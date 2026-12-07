using CSConfig.Runtime;

namespace Memory.Devices.At24cxx.ConfigDescriptions;

internal sealed class At24cxxMenu : Menu
{
    public Config<bool> At24cxx { get; private set; } = null!;

    internal At24cxxMenu()
    {
        if (Symbols.TypedDriverFramework.Value)
        {
            At24cxx = this.Config<bool>("AT24CXX")
                .Default(false);
        }
    }
}
