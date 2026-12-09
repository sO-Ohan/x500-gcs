# Product

<!-- impeccable:product-schema 1 -->

## Platform

web

## Users
One pilot/builder (the owner of this X500) who knows the drone well. Uses the ground station at a desk for setup, calibration and bench tests, and outdoors on a laptop for field flying and mapping, about equally. Not a multi-user or customer product at this point.

## Product Purpose
A cross-platform ground station dedicated to one airframe: Holybro X500 V1, Pixhawk 6C (ArduCopter 4.7), T-Motor V3115 KV400, 10.5" 3-blade props, AT75A ESCs, 6S 6200 mAh, Holybro M9N GPS, MTF-01P optical flow/rangefinder, SiK 433 telemetry. It replaces QGroundControl and Mission Planner (messy; Mission Planner does not run on Linux) with guided setup, live telemetry, calibration, parameters, map and geofence. Success: the owner can connect, understand the drone's state at a glance, calibrate it correctly by following the 3D model, and fly without fighting the software.

## Positioning
It is built around this one airframe: the real CAD frame with the real motors/ESCs/GPS/flow sensor placed on it, a researched parameter profile, and calibration guides that show the exact motion on that 3D model. A generic GCS cannot know the airframe.

## Operating Context
Backend (FastAPI + pymavlink) on the laptop talks MAVLink over USB to the Pixhawk 6C and serves the browser UI at http://127.0.0.1:8765. Props are sometimes ON and the battery sometimes OUT; motor-spinning actions are gated behind explicit props-off confirmations. Works on Linux, macOS and Windows. Field use needs a screen readable in daylight; desk use should not tire the eyes.

## Capabilities and Constraints
Telemetry dashboard, 10-step guided setup (motors, accelerometer, compass, level, battery, sensors, radio, ESC, pre-flight), parameter editor with ArduPilot metadata, drone profile with diff/apply and backups, map with local waypoint plan, flight-mode control, geofence (circle/altitude params, polygon upload), airspace awareness. Constraints: vanilla JS + Vite frontend, three.js 3D view, no external services required for core function; map imagery and airspace data are optional online layers. Safety gates on motor tests, ESC calibration, arming. Airspace/no-fly data shown is advisory, not legal authority.

## Brand Commitments
Name: X500 GCS. No logo or brand assets. The 3D drone model is liked and must stay.

## Evidence on Hand
Real CAD (Holybro X500 V1 snapshot), live board data, researched profile in profile/x500_v3115_6s.json and docs/RESEARCH.md. No external airspace dataset is bundled yet.

## Product Principles
1. State first: connection, arming, battery, GPS and readiness must be answerable in one glance.
2. Show the motion, not the paragraph: every physical procedure is demonstrated on the 3D model.
3. Safe by construction: nothing spins or arms without a deliberate, typed confirmation.
4. Calm to look at for hours, readable in daylight.
5. Honest about uncertainty: advisory data is labeled as advisory.

## Accessibility & Inclusion
Readable in both dim rooms and sunlight; never rely on color alone for safety state; keyboard-operable controls.
