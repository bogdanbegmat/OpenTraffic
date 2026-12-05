#include "fleet_interactions.hpp"

namespace ct {
namespace {

constexpr size_t noOwner=std::numeric_limits<size_t>::max();
constexpr int layerCount=int(signalOffsets.size());
static_assert(layerCount==std::tuple_size_v<ct_lane_driver::ForecastPath>);

std::uint64_t CellKey(std::int64_t x,std::int64_t y) {
    return (std::uint64_t(std::uint32_t(x)) << 32) | std::uint32_t(y);
}

} // namespace

FleetInteractions::FleetInteractions(double metresPerUnit)
    : cellSize_(float(8./metresPerUnit)), kmhPerUnitPerSecond_(float(metresPerUnit/1000.)*3600.f),
      cellsPerUnit_(metresPerUnit/8.) {}

std::int64_t FleetInteractions::Cell(float coordinate) const {
    const double cell=std::floor(double(coordinate)*cellsPerUnit_);
    return std::int64_t(std::clamp(cell,double(std::numeric_limits<std::int32_t>::min()),
                                      double(std::numeric_limits<std::int32_t>::max())));
}

void FleetInteractions::Add(const Matrix3& pose,float halfWidth,float halfLength,float limit,
                            size_t owner,int depth,Effect effect) {
    Matrix3 inverse=pose;
    inverse.SetRow(2,Point3(0.f,0.f,1.f));
    inverse.Invert();
    Index(pose,{inverse,pose.GetRow(1),halfWidth,halfLength,limit,owner,depth,effect});
}

void FleetInteractions::Index(const Matrix3& transform,Record record) {
    const float halfWidth=record.halfWidth,halfLength=record.halfLength;
    const std::array corners{
        Point3(-halfWidth,-halfLength,0.f)*transform, Point3(halfWidth,-halfLength,0.f)*transform,
        Point3(-halfWidth,halfLength,0.f)*transform, Point3(halfWidth,halfLength,0.f)*transform};
    float minX=corners[0].x,maxX=minX,minY=corners[0].y,maxY=minY;
    for (const auto& corner:corners) {
        if (!std::isfinite(corner.x) || !std::isfinite(corner.y)) return;
        minX=std::min(minX,corner.x);
        maxX=std::max(maxX,corner.x);
        minY=std::min(minY,corner.y);
        maxY=std::max(maxY,corner.y);
    }
    const size_t index=records_.size();
    records_.push_back(record);

    // Expand by a small coordinate-dependent rounding margin before selecting cells.
    const float pad=4.f*std::numeric_limits<float>::epsilon()*
        std::max({cellSize_,std::abs(minX),std::abs(maxX),std::abs(minY),std::abs(maxY)});
    const auto left=Cell(minX-pad),right=Cell(maxX+pad);
    const auto bottom=Cell(minY-pad),top=Cell(maxY+pad);
    if (right-left>=16 || top-bottom>=16) {
        wideRecords_[record.depth].push_back(index);
        return;
    }
    for (auto y=bottom;y<=top;++y) for (auto x=left;x<=right;++x)
        cells_[CellKey(x,y)][record.depth].push_back(index);
}

void FleetInteractions::Rebuild(std::span<const FleetActor> actors,const DriveSignalLayers* signals,
                                std::span<const FleetControl> controls) {
    records_.clear();
    cells_.clear();
    for (auto& layer:wideRecords_) layer.clear();
    records_.reserve((actors.size()+controls.size())*layerCount);
    for (size_t owner=0;owner<actors.size();++owner) {
        const auto& actor=actors[owner];
        if (!actor.active) continue;
        for (int depth=0;depth<layerCount;++depth) {
            const float expansion=depth>0 ? (float(depth+3)*std::abs(actor.speed))*.01f : 0.f;
            Add(actor.path[depth],actor.halfWidth,actor.halfLength+expansion,0.f,owner,depth,Effect::Collision);
        }
    }
    for (const auto& control:controls) for (int depth=0;depth<layerCount;++depth) {
        const float allowance=float(depth)*10.f;
        const float speedKmh=control.speedKmhByLayer ? (*control.speedKmhByLayer)[depth] : control.speedKmh;
        float limit=speedKmh/kmhPerUnitPerSecond_+allowance/kmhPerUnitPerSecond_;
        auto effect=Effect::SpeedCap;
        if (control.kind==FleetControlKind::Obstacle) effect=Effect::Collision;
        if (control.kind==FleetControlKind::StopLine) {
            limit=(5.f+allowance)/kmhPerUnitPerSecond_;
            effect=Effect::StopLine;
        }
        Add(control.poses[depth],control.halfWidth,control.halfLength,limit,noOwner,depth,effect);
    }
    if (signals) for (int depth=0;depth<layerCount;++depth) for (const auto& signal:(*signals)[depth])
        Index(signal.transform,{signal.inverse,signal.forward,signal.halfWidth,signal.halfLength,
                               signal.speedLimit,noOwner,depth,Effect::Signal});
}

ct_lane_driver::Sample FleetInteractions::Query(size_t ownIndex,const Point3& front,const Point3& forward,
                                               const ct_lane_driver::Probe& probe,float height) const {
    ct_lane_driver::Sample sample;
    if (records_.empty() || probe.depth<0 || probe.depth>=layerCount ||
        !std::isfinite(probe.point.x) || !std::isfinite(probe.point.y)) return sample;
    const int first=std::max(0,probe.depth-2);
    auto apply=[&](size_t index) {
        const auto& record=records_[index];
        if (record.owner!=noOwner && record.owner==ownIndex) return;
        const bool collision=record.effect==Effect::Collision;
        if (collision ? sample.coverage<0 : sample.speedLimit<=record.speedLimit) return;
        const auto local=probe.point*record.inverse;
        if (!(std::abs(local.x)<=record.halfWidth && std::abs(local.y)<=record.halfLength &&
              std::abs(local.z)<=height)) return;
        if (collision) {
            sample.score=sample.coverage=-100.;
        } else if (record.effect==Effect::SpeedCap || ((forward % record.forward)>.3f &&
                   (front*record.inverse).y < (record.effect==Effect::Signal ? record.halfLength : -record.halfLength))) {
            sample.speedLimit=record.speedLimit;
        }
    };
    const auto cell=cells_.find(CellKey(Cell(probe.point.x),Cell(probe.point.y)));
    for (int depth=first;depth<=probe.depth;++depth) {
        if (cell!=cells_.end()) for (auto index:cell->second[depth]) apply(index);
        for (auto index:wideRecords_[depth]) apply(index);
    }
    return sample;
}

} // namespace ct
