#pragma once

#include <max.h>

namespace ct {
void RegisterGuideLayer(Modifier* modifier);
void UnregisterGuideLayer(Modifier* modifier);
ShapeObject* GuideSource(INode* node,TimeValue t,Matrix3& tm);
void BuildGuideShape(Modifier* mod,ModContext& context,TimeValue t,ObjectState* os);
void InvalidateCrossings();
void JunctionEdited();
void JunctionPanelOpened(Modifier* mod);
void RegisterGuideDisplay();
void UnregisterGuideDisplay();
}
