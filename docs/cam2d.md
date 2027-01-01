# 2D CNC jobs

Contour, pocket, drill, engrave, chamfer, V-carve and thread toolpaths from an SVG or DXF drawing, with a safety check of every
cutting move against the drawing. **2D jobs are not confirmed on a real machine.**

## Drawings

- **SVG**, in mm (other units are converted; px at 96 dpi).
- **DXF**, ASCII only: LINE, ARC, CIRCLE, LWPOLYLINE, POLYLINE, SPLINE and ELLIPSE. Lines and arcs that meet end to end are chained
  into closed loops. The drawing's units are honoured (mm when unset). Text, blocks and 3D entities are not read and are listed:
  explode blocks and turn text into outlines first.
- Each element is one **shape**. Selected shapes combine with the even-odd rule: a shape inside another selected shape is a hole in
  it. Select only the outline to ignore the inner loops.
- A closed path is an area. An open path can only be engraved. A closed path that is round counts as a circle and can be drilled.
- Curves are flattened to within 0.01 mm.
- The drawing is centred on the stock, or placed with its own origin on the stock's front-left corner.

Pick shapes from the list in a toolpath's editor, or click them in the 3D view.

## Toolpaths

Each steps down by *stepdown* to *depth*. Contour and pocket enter on a ramp (3 degrees by default), so they do not plunge into
material. A depth below the bottom of the stock is refused. **A cut right through without tabs frees the part**: use tabs or hold it.

| Toolpath | What it does |
|---|---|
| **Contour, outside or inside** | Runs the tool beside the shape, climb or conventional, with optional tabs |
| **Contour on the line, Engrave** | Follows the drawn lines. With a V-bit the width follows the depth |
| **Pocket** | Rings from the inside out; inner shapes are left standing. Small cusps can remain in corners with a wide stepover |
| **Chamfer** | A V or chamfer bit along an edge; depth follows from the chamfer width |
| **V-carve** | A V-bit carves the shape so that the cone just touches its edges, with an optional depth limit. Rows are a raster, so the bottoms of sharp grooves can be slightly shallow |
| **Drill** | Circles only, with optional pecking. A point angle of 118 degrees is assumed when the bit has none |
| **Thread** | Right-hand internal threads into circles with a thread mill; see [app.md](app.md#2d-cnc) |

A toolpath that cannot be done is refused and the shapes are listed: the tool does not fit, drilling something that is not a circle,
an inside or outside contour on an open path, a missing shape, or no suitable shape.

## The check for 2D jobs

There is no model, so each toolpath gives an **allowed area and depth**, and every cutting move must stay inside them (to 0.02 mm).
Everything else is checked as for other jobs: shank, collar and holder against the stock, rapids, stock bottom, the machine's
keep-outs and reach. See [guard.md](guard.md).
