#pragma once

namespace pf {

// Screen layout (option 1): the map fills the left side, a fixed control panel sits on the right.
// Every size the window, renderer and UI need lives here, so the layout changes in one place.
constexpr int kWindowW = 1280;
constexpr int kWindowH = 720;
constexpr int kPanelW = 320;
constexpr int kMapW = kWindowW - kPanelW;   // the map area is x = 0 .. kMapW, full height

}
