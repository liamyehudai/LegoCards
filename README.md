# LegoCards

**[Open the simulator (GitHub Pages)](https://liamyehudai.github.io/LegoCards/)** · **[Source on GitHub](https://github.com/liamyehudai/LegoCards)**

A small toolkit for designing **slotted cross-lap cards** that interlock into a
stack, plus the laser-cut files needed to make them. You choose a grid of cards,
a slot pitch and a material thickness; the simulator checks that the cards can
actually be assembled, and the Glowforge folders hold ready-to-cut SVG sheets.

## Screenshots

A four-card-high "log-cabin" tower built in the simulator (the *Load example…* menu):

![Log-cabin tower in the 3D view](docs/images/simulator-3d-view.png)

## Features

### 3D building and joint checking

Cards are placed in a 3D view. Drag to orbit, right-drag to pan, and scroll to zoom.
The status bar at the bottom left shows the card count, how many joints are seated,
and whether any cards collide.

![A selected card with move, rotate and drop controls](docs/images/simulator-selected-card.png)

- **Select** a card by clicking it. The panel shows its colour, orientation (standing or
  flat, landscape or portrait, which face is up) and position in slot units.
- **Move** it one step on X, Y or Z, or **rotate** it 90° about an axis. You can also
  use the arrows and arcs drawn on the card in the viewport.
- **Drop** seats the card straight into its slots. **Duplicate** and **Delete** do what they say.
- **Add** a card above the selected one, turned 90° so that **Drop** seats it directly.
- **Undo** and **Redo** cover every change. **Settle all (gravity)** drops every card into place.
- **Grid step** (Auto, 1, ½ or ¼ slot) sets how far a move goes. *Auto* picks the coarsest
  step that every seated joint lands on.

### Material and card settings

- **Sheet thickness** (2 to 6 mm, or ¼″), with a direct number entry. The thickness drives every slot.
- **Slot clearance** (press, tight, snug, easy, loose) sets how loose or tight the joints are.
- **Slot pitch** sets the spacing between slots, in mm or inches.
- **Slots every half step** adds slots between the existing ones, so cards can cross at
  half-slot positions. Needed for some layouts, such as the *Dense crate* example.
- **Trim edges by half the sheet**, **round the corners** and **re-seat cards** adjust the outline and joints.

### Card symbols

Choose whether each card has a symbol cut out, and pick from twelve kinds: club, diamond,
heart, spade, money, pig, asterisk, G, a, infinity, eye and weave. *Random* gives each card
one at random, *Even mix* spreads them evenly, and *Shuffle* reassigns them. You can also set
the symbol size, and whether symbols are upright for a portrait card. Symbols keep at least
3 mm of acrylic to the slots, and are cut as a separate blue step.

![Card symbol options](docs/images/panel-card-symbols.png)

### Design check

Shows the finished card's size, slot dimensions, corner and edge measurements, and the
joint engagement. It flags problems (such as thin webs between slots), and **Run joint
tests on this design** runs the same checks as `cardtests.js` from the browser.

![Design check panel](docs/images/panel-design-check.png)

### Collision detection

When two cards would overlap, the status bar shows the collisions in red and the panel
lists the issue. The *Dense crate* example needs half-step slots, and without them the
simulator reports 16 collisions:

![Dense crate example showing collisions](docs/images/simulator-dense-crate.png)

### Laser cutting

Choose a machine (for example a Glowforge with a 19.5 × 11 in print area) and a sheet size.
The simulator lays out the cards to fill the sheet, with a set gap between cards and
kerf compensation for the laser beam width. It shows a preview of the layout, and you can
export it as an SVG for the cutter.

Card backs can use your own art. Load an SVG, and the simulator scales it to the card.
Blue lines in the art are cut out, black lines are scored, and red lines are ignored.

![Laser cutting setup and sheet preview](docs/images/panel-laser-cutting.png)

### 3D-printed base

Generates a plate with grooves on every grid line so the cards stand upright in it. You
set the grid size, the floor thickness, the groove clearance and the groove depth. Then
download the base as an `.stl` file for printing.

![3D-printed base panel](docs/images/panel-3d-printed-base.png)

## What's in the repo

| Path | What it is |
| --- | --- |
| `simulator/index.html` | Browser app ("Slot Card Builder"). Open it in a browser to build a card layout in 3D, tweak parameters and check joints. |
| `simulator/cardcore.js` | Geometry, collision and joint logic. No dependencies. Loads in the browser and as a Node module. |
| `simulator/cardtests.js` | Build checks for a design: joint seating, collisions, and a thickness sweep. |
| `slot-card-build.json` | Saved layout, earlier version. |
| `slot-card-build-2.json` | Saved layout, current version (3 × 2 grid, 26 cards, 32.15 mm pitch, 3.15 mm sheet, half-step slots, symbols on). |
| `symbols/` | SVG artwork for the card icons: `club`, `diamond`, `heart`, `spade`, `money`, `pig`. The other icon kinds in the JSON (`asterisk`, `G`, `a`, `infinity`, `eye`, `weave`) have no file here yet. |
| `glowforge-cut-files/one-slot-per-cell/` | Glowforge-ready SVGs, one slot per grid cell, at several pitches. |
| `glowforge-cut-files/half-step-slots/` | Same sizes, with slots every half pitch, which allows cards to be offset. |
| `docs/images/` | Screenshots used in this README. |
| `card-back-glowforge*.svg`, `UnknownSize.svg` | Card-back and sheet artwork. `UnknownSize.svg` has no size in its filename, so read its `<desc>` (pitch, sheet, card size) before cutting. |

Each glowforge filename encodes its settings, for example
`3x2_pitch25.85mm_22-cards_2.93x1.91in.svg` means a 3 × 2 grid, 25.85 mm pitch,
22 cards, and a 2.93 × 1.91 in sheet.

## Getting started

### Run the simulator

No build step or install is needed. Open the file directly:

```sh
open simulator/index.html
```

### Run the tests

The tests use only Node (no packages):

```sh
node simulator/cardtests.js
```

This runs the full suite: the recommended design, the proportions of the original
SVG, an SVG reproduction, and a thickness sweep from 1 mm to 6 mm. A thickness
sweep row is marked `good` when the design fits cleanly, and `builds, thin
corners, shallow slots` when it still assembles but with weaker geometry.

## Design parameters

The layout JSON uses the format `slot-card-build`, version 1:

| Parameter | Meaning |
| --- | --- |
| `pitch` | Slot-to-slot spacing in mm. |
| `thickness` | Material thickness in mm (the sheet, not the card). |
| `clearance` | Extra gap added to each slot so the fit is not too tight. |
| `depthFrac` | Slot depth as a fraction of the pitch. `0.25` is one quarter. |
| `cols`, `rows` | Grid size of each card. |
| `edgeInset` | How far the card edge sits inside the grid line, in units of `t/2`. |
| `halfSlots` | `1` puts slots every half pitch; `0` puts one per cell. |
| `symbols` | Which icons to print on the cards, how to place them, and their size. |
| `roundCorners`, `cornerRadius` | Corner rounding, in mm. |

Each entry in `cards` has an `id`, a centre `c` in slot units, a rotation matrix
`R` (a 3 × 3 signed permutation, row-major), and a `color`.

The code works in slot units, where 1 unit is one pitch. Every rotation is a multiple of
90°, so each card is a union of axis-aligned boxes, which makes the collision tests exact.

## Making a new cut file

1. Adjust the parameters in the simulator, or copy `slot-card-build-2.json` and edit it.
2. Run `node simulator/cardtests.js` and check that the design shows `good` or an
   acceptable warning at your material thickness.
3. Pick the matching SVG from `glowforge-cut-files/` or regenerate one, then load it in
   Glowforge. Check the sheet size against the material.

## Requirements

- A modern browser for the simulator.
- Node.js for the tests (any recent LTS release; not pinned).
- A Glowforge laser cutter (or any SVG-capable cutter) for the cut files.

## Notes

- `.DS_Store` and editor folders are ignored by git (see `.gitignore`).
- `simulator/index.html` loads `cardcore.js` directly, so geometry changes made in
  `cardcore.js` apply to the browser app and the tests alike.
