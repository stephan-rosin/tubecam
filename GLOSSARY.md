# Tube Milling CAM

A Grasshopper plugin that generates 5-axis milling toolpaths for cutting openings into straight thick-walled tubes with a KUKA robot. It ends at toolpath planes; robot programming is done downstream.

## Language

### Geometry

**Tube**:
The straight, thick-walled workpiece with a constant circular or elliptical cross-section along its axis.
_Avoid_: Pipe, stock, raw part, workpiece (when the tube is meant)

**Cut**:
An opening through the **Tube** wall, such as a window, slot or saddle notch, defined by one **Cut Body**.
_Avoid_: Hole (reserved for round drilled or helically milled openings), cutout, breakthrough

**Cut Body**:
The closed solid describing the material a **Cut** removes from the **Tube**.
_Avoid_: Removal volume, feature, negative

**Part**:
The material that must remain: the **Tube** minus all **Cut Bodies**. The tool must never enter it.
_Avoid_: Finished part, check geometry

**Wall Face**:
A face of a **Cut Body** that runs through the **Tube** wall and that the tool flank follows.
_Avoid_: Drive surface, side face

### Output

**Toolpath**:
The ordered sequence of **Toolpath Planes** that machines one or more **Cuts**.
_Avoid_: Path, trajectory, program

**Toolpath Plane**:
A single tool pose along a **Toolpath**, the plugin's final output, handed to the downstream robot plugin.
_Avoid_: Frame, target, pose

**Stock Simulation**:
A visual estimate of the **Tube** material remaining after a **Toolpath** has run.
_Avoid_: Machine simulation, verification
