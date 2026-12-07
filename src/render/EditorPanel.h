#pragma once
#include "editor/TerrainBrush.h"

namespace pf {
class EditorPanel {
public:
    void drawBrushControls(TerrainBrush& brush);
private:
    int terrainIndex_ = 3;
    int radius_ = 0;
};
}
