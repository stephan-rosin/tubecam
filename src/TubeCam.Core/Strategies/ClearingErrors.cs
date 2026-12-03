using TubeCam.Core.Diagnostics;
using TubeCam.Core.Geometry;
using TubeCam.Core.Toolpaths;

namespace TubeCam.Core.Strategies;

/// <summary>Messages of the Clearing strategy.</summary>
public static class ClearingErrors
{
    public static Diagnostic LayerStepLongerThanFlute(double maxLayerStep, double fluteLength) =>
        Diagnostic.Error(
            $"Max Layer Step {ToolpathErrors.Format(maxLayerStep)} mm is longer than the flute length " +
            $"{ToolpathErrors.Format(fluteLength)} mm of the Tool.");

    public static Diagnostic AxisNotIntoTube(Point cutCentre) =>
        Diagnostic.Error("The Tool Axis does not point into the Tube at the Cut centre.", cutCentre);

    public static Diagnostic NotReachable(Point cutCentre) =>
        Diagnostic.Error(
            "Cut not reachable from this Tool Axis: in no Layer does the whole tool reach the Cut's material while " +
            "keeping the Wall Allowance from the Part. Tilt the Tool Axis or use a smaller Tool.",
            cutCentre);

    public static Diagnostic StepoverWiderThanTool(double stepover, double diameter) =>
        Diagnostic.Error(
            $"Stepover {ToolpathErrors.Format(stepover)} mm is wider than the tool diameter " +
            $"{ToolpathErrors.Format(diameter)} mm; material would stay between the rings.");

    /// <summary>Layers counted from 1, the shallowest first.</summary>
    public static Diagnostic NoEntry(int layer, Point location) =>
        Diagnostic.Warning(
            $"No entry fits on Layer {layer}: neither from air, nor by a helix, nor by a zigzag Ramp. Clearing stops " +
            $"above Layer {layer}; the material from there on stays for a later operation.",
            location);

    public static Diagnostic Negative(string input, double value) =>
        Diagnostic.Error($"{input} must not be negative, but is {ToolpathErrors.Format(value)}.");
}
