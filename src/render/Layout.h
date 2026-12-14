#pragma once
#include "raylib.h"
#include <algorithm>

namespace pf {

// Screen layout (option 1): the map fills the left side, a fixed-width control panel sits on the right.
// The window can be resized (or made fullscreen with F11), so the map area is read from the window
// each frame. Every size the window, renderer and UI need lives here.
constexpr int kStartW = 1280;               // the window's size when the app opens
constexpr int kStartH = 720;
constexpr int kMinW = 960;                  // smallest the window can be dragged to
constexpr int kMinH = 600;
constexpr int kPanelW = 320;
constexpr int kStartMapW = kStartW - kPanelW;   // the map area at the start size

// The map area is x = 0 .. mapWidth(), full height. Never 0, so fitting the map never divides by 0.
inline int mapWidth() { return std::max(1, GetScreenWidth() - kPanelW); }
inline int mapHeight() { return std::max(1, GetScreenHeight()); }

}
