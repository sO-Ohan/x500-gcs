---
name: X500 GCS
description: Strip-board ground station for one Pixhawk 6C quad - frosted pastel strips on a mid-tone dusk ground.
colors:
  ground-slate: "#5a6d85"
  ground-deep: "#3d4e64"
  ink: "#1f2b3a"
  ink-soft: "#455568"
  ink-muted: "#4d5e72"
  strip-frost: "#eef3f7"
  strip-solid: "#e6ecf2"
  accent-dusk-blue: "#3f6f9a"
  danger-clay: "#98494a"
  ok-sage: "#4f9a71"
  ok-tint: "#d3e8da"
  ok-ink: "#1d5a39"
  warn-sand: "#c79a3a"
  warn-tint: "#f1e3bd"
  warn-ink: "#6b4a0a"
  bad-rose: "#c25b5b"
  bad-tint: "#f2d2d2"
  bad-ink: "#86302f"
  info-sky: "#5a93bf"
  info-tint: "#d4e5f2"
  info-ink: "#1d5683"
typography:
  title:
    fontFamily: "Atkinson Hyperlegible Next, ui-sans-serif, system-ui, sans-serif"
    fontSize: "1.375rem"
    fontWeight: 650
    lineHeight: 1.2
  body:
    fontFamily: "Atkinson Hyperlegible Next, ui-sans-serif, system-ui, sans-serif"
    fontSize: "0.9375rem"
    fontWeight: 400
    lineHeight: 1.45
  label:
    fontFamily: "Atkinson Hyperlegible Next, ui-sans-serif, system-ui, sans-serif"
    fontSize: "0.8125rem"
    fontWeight: 550
    lineHeight: 1.4
  readout:
    fontFamily: "Atkinson Hyperlegible Next, ui-sans-serif, system-ui, sans-serif"
    fontSize: "1.875rem"
    fontWeight: 650
    lineHeight: 1.1
rounded:
  sm: "8px"
  md: "12px"
  lg: "16px"
spacing:
  xs: "4px"
  sm: "8px"
  md: "14px"
  lg: "18px"
components:
  button-primary:
    backgroundColor: "{colors.accent-dusk-blue}"
    textColor: "#ffffff"
    rounded: "10px"
    padding: "8px 14px"
  button-secondary:
    backgroundColor: "{colors.strip-solid}"
    textColor: "{colors.ink}"
    rounded: "10px"
    padding: "8px 14px"
  strip:
    backgroundColor: "{colors.strip-frost}"
    textColor: "{colors.ink}"
    rounded: "10px"
    padding: "9px 12px"
  strip-ok:
    backgroundColor: "{colors.ok-tint}"
    textColor: "{colors.ok-ink}"
  strip-warn:
    backgroundColor: "{colors.warn-tint}"
    textColor: "{colors.warn-ink}"
  strip-bad:
    backgroundColor: "{colors.bad-tint}"
    textColor: "{colors.bad-ink}"
  mode-button:
    backgroundColor: "{colors.strip-frost}"
    textColor: "{colors.ink}"
    rounded: "9px"
    padding: "5px 11px"
  mode-button-current:
    backgroundColor: "{colors.accent-dusk-blue}"
    textColor: "#ffffff"
---

# Design System: X500 GCS

## Overview

**Creative North Star: "The Strip Board"**

An air-traffic strip board for one aircraft. Every fact the pilot needs is a horizontal strip with fixed fields, racked in labelled bays under a hairline rail, so state is read by position rather than hunted. The ground is a mid-tone dusk slate, neither black nor white, so the screen is calm for hours at a desk and still legible in daylight. Strips are frosted pastel; state is carried by a tint and a word, never by colour alone.

The 3D airframe is the one illustration and the only place the system uses real blur: panels float over live content (the 3D view, the satellite map) as frosted glass. Everywhere else strips are plain tinted surfaces.

**Key Characteristics:**
- Mid-tone dusk ground with pastel state tints (sage, sand, rose, sky); ink-slate text.
- Readiness-critical values (pack voltage, GPS fix) are large strips; secondary readings are grouped in one dense fixed-field block.
- Glass only over live content; opaque tints elsewhere.
- One legible sans (Atkinson Hyperlegible Next, self-hosted), tabular numerals.
- Drawn icons in one 1.7 stroke weight; no emoji or glyph stand-ins.

## Colors

A restrained dusk palette: two slate grounds, one ink, one accent, four state families each with a tint, an ink and a solid mark.

### Primary
- **Dusk Blue** (#3f6f9a): primary actions, the current flight mode, links of intent. White text on it is 5.3:1.

### Secondary
- **Sage** (#4f9a71 mark, #d3e8da tint, #1d5a39 ink): healthy, ready, connected.
- **Sand** (#c79a3a mark, #f1e3bd tint, #6b4a0a ink): attention, not yet blocking.
- **Rose** (#c25b5b mark, #f2d2d2 tint, #86302f ink): blocking or dangerous (armed, failsafe, refusing).
- **Sky** (#5a93bf mark, #d4e5f2 tint, #1d5683 ink): neutral information, the current mode chip.

### Neutral
- **Dusk Slate** (#5a6d85 to #3d4e64): the page ground, a soft gradient.
- **Strip Frost** (#eef3f7 at 84 %): the strip and panel surface; **Strip Solid** (#e6ecf2) for modals and menus.
- **Ink** (#1f2b3a), **Ink Soft** (#455568), **Ink Muted** (#4d5e72): text tiers, all at least 4.5:1 on strips.

### Named Rules
**The Word-Plus-Tint Rule.** State is always a tint plus a word or icon (Ready, 3D fix, no pack). A colour alone never carries a safety state.
**The Rose-Is-Rare Rule.** Rose means blocking or dangerous. It is never decoration.

## Typography

**Display / Body / Label Font:** Atkinson Hyperlegible Next (self-hosted via @fontsource, with ui-sans-serif and system-ui fallbacks)

**Character:** chosen for outdoor legibility and distinct letterforms (I, l, 1, 0, O); one family, hierarchy by weight and size.

### Hierarchy
- **Readout** (650, 1.875rem, 1.1): the one big number per strip (pack voltage, GPS fix at 1.375rem).
- **Title** (650, 1.375rem, 1.2): guide headings.
- **Body** (400, 0.9375rem, 1.45): guide text, capped near 65 to 75 characters.
- **Label** (550, 0.8125rem): buttons, chips, strip keys.
Numerals are tabular everywhere (`font-variant-numeric: tabular-nums`).

## Layout

Operate surface on a fixed shell: 76 px icon rail, 64 px link bar, content on the dusk ground. Fly is a two-column board (3D stage left, 372 px bay stack right); Setup is steps, stage, guide; Map is map plus a side stack of bays. Spacing rhythm 4 / 8 / 14 / 18 px. Under 1180 px the rail becomes a bottom bar, the link bar wraps to a status row, and the stage and bays stack.

## Elevation & Depth

Hybrid. Strips are nearly flat (`0 1px 2px rgba(20,30,44,.12)`); floating panels over live content use frosted glass (`backdrop-filter: blur(16px) saturate(1.15)`, 62 % frost, 1px white-55 % edge, `0 1px 2px rgba(20,30,44,.10), 0 8px 24px rgba(20,30,44,.14)`).

### Named Rules
**The Glass-Over-Content Rule.** Blur appears only when real content (3D scene, imagery) sits behind it.

## Shapes

Soft rounded rectangles: 8 px controls, 10 to 12 px strips, 16 px floating panels and the stage. Status marks are 9 px rounded squares. No colored side borders; hairline rails are 1 px white at 30 %.

## Components

### Buttons
- **Shape:** 10 px radius, 8 x 14 px padding, 550 weight.
- **Primary:** Dusk Blue with white text; **Danger** is Clay (#98494a); **OK** is deep sage (#37704f).
- **Hover / Focus:** hover lifts to a brighter surface; focus is a white ring with a 4 px Dusk Blue halo; press moves 1 px down. 150 ms exponential ease-out.

### Strips
- A strip is label left, value right, optional sub line and meter. The state tint fills the whole strip. A dense strip groups secondary readings in a two-column grid of label and value.

### Mode rack
- Every flight mode is a 9 px-radius button in four groups. The current mode is Dusk Blue with a soft halo; unavailable modes are disabled with the reason as a title; risky modes have a dashed edge and ask for confirmation.

### Link button
- The top-left, always-visible answer to "is the Pixhawk connected": a lamp tile (rose, sand, sage) plus title and subline; it opens the port popover.

### Inputs
- 9 px radius, pale field (#f6f8fb), 1px hairline; checkboxes and selects are drawn from the palette, not browser defaults.

## Do's and Don'ts

### Do:
- **Do** show one big value per strip and group the rest in a dense block.
- **Do** pair every state tint with a word or icon.
- **Do** demonstrate physical procedures on the 3D model before asking the pilot to repeat them.
- **Do** keep glass for panels over the 3D view and the map.

### Don't:
- **Don't** return to near-black grounds with neon accents.
- **Don't** use blur where nothing is behind it.
- **Don't** put a colored stripe on a card edge, or add an eyebrow label above a heading.
- **Don't** animate layout properties; meters use transform.
