#pragma once

// The `gesture_taught` perception module (B9.4): recognises the owner's taught poses and
// issues Intents of kind Taught. Internal header, so that the unit tests can drive the module
// directly. The public entry point is make_gesture_taught_module() in perception.hpp.
//
// Empty until B9.4.

#include "tiercel/perception.hpp"
#include "tiercel/taught_gestures.hpp"
