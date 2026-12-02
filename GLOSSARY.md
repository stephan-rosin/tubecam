# Tube Milling CAM

A Grasshopper plugin that generates 5-axis milling toolpaths for cutting openings into straight thick-walled tubes with a KUKA robot. It ends at toolpath planes; robot programming is done downstream.

## Language

### Geometry

**Tube**:
The straight, thick-walled workpiece with a constant circular or elliptical cross-section along its axis, bounded by an outer and an inner contour and two end faces perpendicular to the axis.
_Avoid_: Pipe, stock, raw part, workpiece (when the tube is meant)

**Wall Normal**:
The outward normal of the **Tube**'s outer contour at a point, perpendicular to the axis. On an elliptical **Tube** it differs from the direction away from the axis.
_Avoid_: Radial, radius direction

**Wall Thickness**:
The distance from a point on the outer contour, along the inward **Wall Normal**, to the inner contour. On an elliptical **Tube** it may vary around the circumference.
_Avoid_: Wall, gauge

**Tube Frame**:
A plane on the **Tube** axis at the centre of its start end face, X along the axis into the **Tube**, Y along the major semi-axis. It helps place the **Tube** relative to the Base measured on the robot.
_Avoid_: Tube origin, workpiece frame, Base

**Cut**:
A single connected opening through the **Tube** wall, such as a window, slot or saddle notch, defined by one **Cut Body**.
_Avoid_: Hole (reserved for round drilled or helically milled openings), cutout, breakthrough

**Cut Body**:
The closed solid describing the material a **Cut** removes from the **Tube**.
_Avoid_: Removal volume, feature, negative

**Part**:
The material that must remain: the **Tube** minus all **Cut Bodies**. The tool must never enter it.
_Avoid_: Finished part, check geometry

**Wall Face**:
A face of a **Cut Body** that lies in the **Tube** wall and bounds the opening of a **Cut**; the tool flank follows it. Several **Wall Faces** may lie side by side around the opening or stacked through the wall.
_Avoid_: Drive surface, side face

**Outer Rim**:
The curve where the **Wall Faces** of a **Cut** meet the **Tube**'s outer surface: the edge of the opening on the outside of the **Part**.
_Avoid_: Outer contour (that is the **Tube** cross-section), cut edge, cut line

**Inner Rim**:
The curve where the **Wall Faces** of a **Cut** meet the **Tube**'s inner surface: the edge of the opening in the bore of the **Part**.
_Avoid_: Inner contour (that is the **Tube** cross-section), cut edge, cut line

**Ruling**:
A straight line across a **Wall Face**, from its boundary nearer the outer surface to its boundary nearer the inner surface, along which the tool flank lies. On a **Wall Face** spanning the whole wall it runs from the **Outer Rim** to the **Inner Rim**.
_Avoid_: Generator, sync line, isoline

**Corner**:
An edge between two **Wall Faces** lying side by side around the opening, running from the outer towards the inner surface.
_Avoid_: Kink (reserved for **Wall Kink**), vertex

**Wall Kink**:
An edge between two **Wall Faces** stacked through the wall, running around the opening.
_Avoid_: Step, ledge edge, shoulder

**Outer Clear**:
Said of a **Wall Face** whose **Rulings**, extended beyond its boundary nearer the outer surface, leave the **Tube** without entering the **Part**. Only such faces can be machined by **Swarf Contour**.
_Avoid_: Accessible, visible, open

**Undercut Wall Face**:
A **Wall Face** that is not **Outer Clear**, typically the underside of a lip of **Part** overhanging the opening. In the MVP it is remodelled to be **Outer Clear** instead of machined.
_Avoid_: Overhang face, back face, negative draft

### Machining

**Operation**:
One application of a strategy, such as **Swarf Contour** or **Clearing**, to a **Cut** with its own **Tool** and settings, producing one **Toolpath**. The user puts the **Operations** in machining order.
_Avoid_: Job, step, feature, process

**Tool**:
The flat end mill an **Operation** uses, described by its diameter, flute length and **Stick-out**.
_Avoid_: Cutter, mill (when the definition is meant)

**Swarf Contour**:
A strategy that machines a chain of **Wall Faces** with the tool flank lying along each **Ruling**, cutting a slot of tool width around the opening in several **Passes** at increasing depth.
_Avoid_: Flank milling (as a strategy name), side milling, contouring

**Clearing**:
A strategy that roughs out the material of a **Cut** to chips in **Layers** with a fixed tool axis, leaving **Wall Allowance** on the **Wall Faces** for a **Swarf Contour**.
_Avoid_: Pocketing, adaptive clearing, roughing (roughing is any **Pass** that leaves **Wall Allowance**)

**Layer**:
One slice of a **Clearing** at a single depth along its fixed tool axis, in which the tool clears the allowed region in rings. The **Layers** are equal shares of the total depth and never deeper apart than the maximum the user sets.
_Avoid_: Level, step-down, Pass (a **Pass** follows **Wall Faces**)

**Stepover**:
The distance between neighbouring rings within a **Layer**.
_Avoid_: Step-over width, radial step, cut width

**Shadow Rule**:
The rule that limits a **Clearing** to tool positions where the whole tool, from its tip to beyond the **Tube**, keeps the **Wall Allowance** from the **Part**. Material behind an overhang lies in the shadow and needs another tool axis.
_Avoid_: Visibility check, undercut check

**Slug**:
The piece of **Tube** material inside a **Cut** that a **Swarf Contour** frees in one piece instead of milling it to chips.
_Avoid_: Core, scrap, offcut

**Tab**:
A thin bridge of material left at the inner boundary of a **Wall Face** that holds the **Slug** in place until it is broken out by hand.
_Avoid_: Bridge, holding tag, micro-joint

**Wall Allowance**:
The material thickness left on the **Wall Faces** by roughing **Passes**, removed by the **Finishing Pass**.
_Avoid_: Stock to leave, offset, oversize

**Finishing Pass**:
The last **Pass** of a **Swarf Contour**, cutting the full depth of the **Wall Faces** in one run without **Wall Allowance**.
_Avoid_: Spring pass, final cut

**Pass**:
One run of the tool along the selected **Wall Faces** at a single depth.
_Avoid_: Loop, lap, cycle

**Depth Step**:
The distance along the **Ruling** between two consecutive **Passes**. It is an equal share of the local **Ruling** length, so it varies around the opening and never exceeds the maximum the user sets.
_Avoid_: Step-down, axial step, cut depth

**Overrun**:
The distance the tool tip travels past the inner boundary of a **Wall Face**, along its extended **Ruling**, on the last **Pass**, so no burr or skin remains at the **Inner Rim**.
_Avoid_: Breakthrough depth, overcut, overtravel

**Stick-out**:
The free length of the tool from its tip to the holder.
_Avoid_: Tool length, overhang, gauge length

**Gouge**:
A place where the tool enters the **Part** deeper than the **Gouge Tolerance**.
_Avoid_: Collision (reserved for holder and spindle), overcut, violation

**Gouge Tolerance**:
The penetration of the tool into the **Part** that is still accepted as touching, not as a **Gouge**.
_Avoid_: Collision tolerance, safety distance, clearance

### Linking

**Retract Surface**:
The surface around the **Tube** at the **Retract Distance** from its outer surface, extended beyond both end faces, on which the tool travels between **Toolpaths**.
_Avoid_: Clearance plane, safe zone, retract plane

**Retract Distance**:
The distance of the **Retract Surface** from the **Tube**'s outer surface, measured along the **Wall Normal**.
_Avoid_: Clearance height, retract height

**Safety Distance**:
The distance before the material, measured along the tool axis, where the tool switches from rapid to plunge feed on an **Approach** and back on a **Retract**.
_Avoid_: Feed height, approach distance

**Approach**:
The straight move along the tool axis from the **Retract Surface** into the material.
_Avoid_: Entry, plunge (when the whole move is meant)

**Retract**:
The straight move along the tool axis from the material back to the **Retract Surface**.
_Avoid_: Lift, exit

**Link**:
A move on the **Retract Surface** around the **Tube** that joins the end of one **Toolpath** to the start of the next.
_Avoid_: Transition, jump, connection move

**Ramp**:
A descent of the tool along its path to the depth of the next **Pass**, at a set angle, without leaving the slot.
_Avoid_: Plunge (when a ramp is meant), helix

**Lead In**:
The start of a **Finishing Pass**, where the tool, moving forward, blends from the **Wall Allowance** onto the **Wall Face**.
_Avoid_: Entry arc, approach

**Lead Out**:
The end of a **Finishing Pass**, where the tool, moving forward, blends off the **Wall Face** by the **Wall Allowance**.
_Avoid_: Exit arc, departure

### Output

**Toolpath**:
The ordered sequence of **Toolpath Planes** that machines one or more **Cuts**.
_Avoid_: Path, trajectory, program

**Toolpath Plane**:
A single tool pose along a **Toolpath**, the plugin's final output, handed to the downstream robot plugin. Its origin is the centre of the tool tip, its Z axis is the tool axis pointing into the material, and its X axis sets the **Roll**.
_Avoid_: Frame, target, pose

**Roll**:
The rotation of the tool about its own axis. It does not change the cut, only the robot's wrist pose.
_Avoid_: Spin, twist, A6 angle

**Robot Position**:
The point where the robot stands, relative to the **Tube**. The **Roll** turns each **Toolpath Plane** to face it.
_Avoid_: Robot base, Base (the Base is the calibrated frame in the robot plugin)

**Roll Offset**:
A fixed angle added to the **Roll** of every **Toolpath Plane** in a **Toolpath**, set by the user to suit the spindle mounting and the robot's reach.
_Avoid_: Rotation, twist angle

**Stock Simulation**:
A visual estimate of the **Tube** material remaining after a **Toolpath** has run.
_Avoid_: Machine simulation, verification
