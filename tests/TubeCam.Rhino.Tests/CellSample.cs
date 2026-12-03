using GH_IO.Serialization;
using Rhino.Geometry;

namespace TubeCam.Rhino.Tests;

/// <summary>
/// The owner's sample geometry internalised in <c>samples/cell.gh</c>: the Brep held by the parameter in the group
/// of the given name (<c>Tube</c>, <c>Cut Body</c>, <c>Part</c>), read with GH_IO without loading Grasshopper.
/// </summary>
public static class CellSample
{
    public static Brep Brep(string group)
    {
        var path = Path.GetFullPath(Path.Combine(TestContext.CurrentContext.TestDirectory, "../../../../../samples/cell.gh"));
        var archive = new GH_Archive();
        if (!archive.ReadFromFile(path)) throw new IOException($"Cannot read {path}.");
        var objects = archive.GetRootNode.FindChunk("Definition").FindChunk("DefinitionObjects").Chunks
            .Cast<GH_Chunk>()
            .Select(o => o.FindChunk("Container"))
            .ToList();
        // Groups list their members' instance ids; parameters keep internalised data under PersistentData.
        var members = objects
            .Where(c => c.ItemExists("ID_Count") && c.GetString("NickName") == group)
            .SelectMany(g => Enumerable.Range(0, g.GetInt32("ID_Count")).Select(i => g.GetGuid("ID", i)))
            .ToHashSet();
        var item = objects
            .Where(c => c.ItemExists("InstanceGuid") && members.Contains(c.GetGuid("InstanceGuid")))
            .Select(c => c.FindChunk("PersistentData")?.FindChunk("Branch", 0)?.FindChunk("Item", 0))
            .Single(i => i is not null)!;
        return Grasshopper.Kernel.GH_Convert.ByteArrayToCommonObject<Brep>(item.GetByteArray("ON_Data"))
            ?? throw new InvalidDataException($"The group {group} holds no Brep.");
    }
}
