using TubeCam.Core.Diagnostics;

namespace TubeCam.Core.Linking;

/// <summary>Messages of Join Toolpaths. Toolpaths are counted from 0, in machining order.</summary>
public static class JoinErrors
{
    public static Diagnostic NoToolpaths =>
        Diagnostic.Error("Join Toolpaths needs at least one Toolpath.");

    public static Diagnostic Empty(int toolpath) =>
        Diagnostic.Error($"Toolpath {toolpath} has no Toolpath Planes.");

    public static Diagnostic NoCuts(int toolpath) =>
        Diagnostic.Error($"Toolpath {toolpath} machines no Cut, so its Tube and Part are unknown.");

    public static Diagnostic DifferentTube(int toolpath) =>
        Diagnostic.Error($"Toolpath {toolpath} machines another Tube than Toolpath 0; one program machines one Tube.");

    public static Diagnostic DifferentTool(int toolpath) =>
        Diagnostic.Error(
            $"Toolpath {toolpath} uses another Tool than Toolpath 0. A tool change cannot be hidden in one program: " +
            "join only Toolpaths with the same Tool and output each Tool on its own.");

    public static Diagnostic DifferentSpindleSpeed(int toolpath, double spindleSpeed, double firstSpindleSpeed) =>
        Diagnostic.Error(
            $"Toolpath {toolpath} runs the spindle at {Format(spindleSpeed)} rpm, Toolpath 0 at " +
            $"{Format(firstSpindleSpeed)} rpm. Join only Toolpaths with the same Spindle Speed.");

    /// <summary>The warning for Gouges a joined Toolpath brings along from its own Operation.</summary>
    public static Diagnostic ToolpathHasGouges(int toolpath, int count) =>
        Diagnostic.Warning(
            $"Toolpath {toolpath} has {(count == 1 ? "1 Gouge" : $"{count} Gouges")} of its own (see its Operation); " +
            "Robot Output refuses the joined Toolpath.");

    private static string Format(double value) => value.ToString("0.###", System.Globalization.CultureInfo.InvariantCulture);
}
