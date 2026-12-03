using Grasshopper.Kernel;
using Grasshopper.Kernel.Parameters;

namespace TubeCam.Gh;

/// <summary>
/// Base of the Operation components: the required inputs are always shown; optional inputs are hidden and added
/// one by one through the zoomable "+" in the order of <see cref="OptionalInputs"/>, and removed from the end
/// through "−". An optional input that is absent or empty takes its default.
/// </summary>
public abstract class OperationComponent : TubeCamComponent, IGH_VariableParameterComponent
{
    protected OperationComponent(string name, string nickname, string description, string subCategory)
        : base(name, nickname, description, subCategory)
    {
    }

    /// <summary>An input added through "+"; <see cref="Create"/> returns a fresh parameter of the right type.</summary>
    protected sealed record OptionalInput(
        string Name, string Nickname, string Description, Func<IGH_Param> Create, GH_ParamAccess Access = GH_ParamAccess.item)
    {
        public static OptionalInput Number(string name, string nickname, string description) =>
            new(name, nickname, description, () => new Param_Number());
    }

    /// <summary>
    /// The optional inputs in the order "+" adds them. Only append to this list: a saved definition restores its
    /// optional inputs by position, so inserting or reordering would give old definitions the wrong types.
    /// </summary>
    protected abstract IReadOnlyList<OptionalInput> OptionalInputs { get; }

    private int RequiredCount => Params.Input.Count(p => OptionalInputs.All(o => o.Name != p.Name));

    /// <summary>The value of the optional input <paramref name="name"/>, or <paramref name="fallback"/> when it is absent or empty.</summary>
    protected T Optional<T>(IGH_DataAccess da, string name, T fallback)
    {
        var index = Params.IndexOfInputParam(name);
        if (index < 0) return fallback;
        var value = fallback;
        return da.GetData(index, ref value) ? value : fallback;
    }

    /// <summary>The values of the list input <paramref name="name"/>; empty when it is absent or empty.</summary>
    protected List<T> OptionalList<T>(IGH_DataAccess da, string name)
    {
        var values = new List<T>();
        var index = Params.IndexOfInputParam(name);
        if (index >= 0) da.GetDataList(index, values);
        return values;
    }

    public bool CanInsertParameter(GH_ParameterSide side, int index) =>
        side == GH_ParameterSide.Input
        && index == Params.Input.Count
        && index - RequiredCount < OptionalInputs.Count;

    public bool CanRemoveParameter(GH_ParameterSide side, int index) =>
        side == GH_ParameterSide.Input && index == Params.Input.Count - 1 && index >= RequiredCount;

    public IGH_Param CreateParameter(GH_ParameterSide side, int index)
    {
        var input = OptionalInputs[index - RequiredCount];
        var param = input.Create();
        param.Name = input.Name;
        param.NickName = input.Nickname;
        param.Description = input.Description;
        param.Access = input.Access;
        param.Optional = true;
        return param;
    }

    public bool DestroyParameter(GH_ParameterSide side, int index) => true;

    public void VariableParameterMaintenance()
    {
        foreach (var param in Params.Input.Where(p => OptionalInputs.Any(o => o.Name == p.Name))) param.Optional = true;
    }
}
