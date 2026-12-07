#pragma once

class Modifier;

namespace ct {
void RegisterGuideLayer(Modifier* modifier);
void UnregisterGuideLayer(Modifier* modifier);
void InvalidateGuideDisplay();
void RegisterGuideDisplay();
void UnregisterGuideDisplay();
}
