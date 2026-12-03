using Grasshopper.Kernel.Types;
using TubeCam.Core.Toolpaths;

namespace TubeCam.Gh;

/// <summary>A <see cref="Tool"/> in Grasshopper.</summary>
public sealed class ToolGoo : GH_Goo<Tool>
{
    public ToolGoo()
    {
    }

    public ToolGoo(Tool tool)
        : base(tool)
    {
    }

    public override bool IsValid => Value is not null;

    public override string TypeName => "Tool";

    public override string TypeDescription => "A flat end mill";

    public override IGH_Goo Duplicate() => new ToolGoo(Value);

    public override string ToString() => Value is null
        ? "Null Tool"
        : $"Flat end mill D{Value.Diameter:0.###}, flutes {Value.FluteLength:0.###}, stick-out {Value.StickOut:0.###}";
}
