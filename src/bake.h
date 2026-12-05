#pragma once

#include <max.h>

namespace ct {
HWND AddBakeRollout(Interface* host, HINSTANCE module);
int BakeSelection(bool activeRange, int firstFrame, int lastFrame, int stepFrames, bool linear,
                  const wchar_t* groupName, bool showProgress = true);
}
