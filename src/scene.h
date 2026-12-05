#pragma once
#include <max.h>
#include <optional>
#include <string>

namespace ct {
int SetUpVehicle(int type);
int CopyVehicles(int count, int direction, double spacingMetres = 0);
int PickSurface(INode* surface);
INode* CurrentSurface();
int Trace(int first, int last, int samples = 1, std::optional<unsigned> seed = {}, bool showProgress = true);
int ResetTrace();
const wchar_t* Status();
void SetStatus(std::wstring text);
}
