class_name VehicleAssistState
extends RefCounted

## What the driving assists ask of one axle in one step. The vehicle works it out once, for
## the front and for the rear. Every value runs from 0 to 1.

## The driver asks to slide.
var drift_intent := 0.0
## How far the traction brake lets go for a slide.
var traction_brake_release := 0.0
## Strength of traction control and traction brake.
var traction := 0.0
## Strength of the anti-lock brakes.
var anti_lock := 0.0
## How far the brakes give way to cornering. Rear only.
var cornering_brakes := 0.0
## Share of the drive torque a drift allows.
var drift_drive := 1.0
## How much side grip a spinning wheel keeps. Rear only.
var drift_grip := 0.0
