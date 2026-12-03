using TubeCam.Core.Cuts;
using TubeCam.Core.Diagnostics;
using TubeCam.Core.Toolpaths;

namespace TubeCam.Core.Strategies;

/// <summary>
/// The shape every strategy shares: a strategy object holds its own parameters and plans one Toolpath for a Cut
/// with the settings common to all Operations.
/// </summary>
public interface IStrategy
{
    Result<Toolpath> Plan(Cut cut, OperationSettings settings);
}
