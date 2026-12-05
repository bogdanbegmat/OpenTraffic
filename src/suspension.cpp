
#include "suspension.hpp"

#include <max.h>
#include <cmath>

namespace {

Point3 scenePoint(CtPoint point, double unitsPerMetre)
{
    return {float(point.x * unitsPerMetre), float(point.y * unitsPerMetre), float(point.z * unitsPerMetre)};
}

CtPoint metres(Point3 point, double unitsPerMetre)
{
    return {point.x / unitsPerMetre, point.y / unitsPerMetre, point.z / unitsPerMetre};
}

Matrix3 sceneFrame(const CtSuspensionFrame& pose, double unitsPerMetre)
{
    return {scenePoint(pose.right, 1.), scenePoint(pose.forward, 1.), scenePoint(pose.up, 1.),
            scenePoint(pose.position, unitsPerMetre)};
}

void sampleContact(CtSuspensionState& state, const CtSuspensionGeometry& geometry,
                   const Matrix3& chassis, double unitsPerMetre, const CtWheelContact& contact)
{
    if (!contact) return;

    const float height = float(geometry.height * unitsPerMetre);
    const auto segment = metres((-chassis.GetRow(2) * height) * 2.f, unitsPerMetre);
    state.contacts = 0;
    for (std::size_t k = 0; k < geometry.wheelCount; ++k) {
        const auto& wheel = geometry.wheels[k];
        const auto center = scenePoint(wheel.center, unitsPerMetre);
        const float radius = float(wheel.radius * unitsPerMetre);
        const float halfWidth = float(wheel.halfWidth * unitsPerMetre);
        float nearest = 1.f;
        for (int longitudinal = -2; longitudinal <= 2; ++longitudinal) {
            const float arc = .3f * longitudinal;
            const float y = arc * radius;
            const float z = -std::sqrt(1.f - arc * arc) * radius + height;
            for (int lateral = -1; lateral <= 1; ++lateral) {
                const float x = (.7f * lateral) * halfWidth;
                const Point3 probe = (center + Point3(x, y, z)) * chassis;
                const float hit = contact(metres(probe, unitsPerMetre), segment);
                if (hit >= 0.f && hit < nearest) nearest = hit;
            }
        }
        if (nearest < 1.f) ++state.contacts;
        state.extension[k] = (height - (nearest * height) * 2.f) / unitsPerMetre;
    }
}

} // namespace

void ct_sample_wheel_contact(CtSuspensionState& state, const CtSuspensionGeometry& geometry,
                             double unitsPerMetre, const CtWheelContact& contact)
{
    sampleContact(state, geometry, sceneFrame(state.chassis, unitsPerMetre), unitsPerMetre, contact);
}

void ct_advance_suspension(CtSuspensionState& state, const CtSuspensionGeometry& geometry,
                           const CtSuspensionFrame& base, double previousSpeed,
                           double speed, double turn, double dt, double unitsPerMetre,
                           const CtWheelContact& contact)
{
    // Round at the same steps as the scene-space mechanics. Small differences
    // here can change which samples the animation curve reducer keeps.
    const auto driving = sceneFrame(base, unitsPerMetre);
    auto chassis = sceneFrame(state.chassis, unitsPerMetre);
    const auto up = chassis.GetRow(2);
    auto offset = chassis.GetTrans() - driving.GetTrans();
    offset -= up * (offset % up);
    chassis.SetTrans(chassis.GetTrans() - offset);

    const auto right = driving.GetRow(0);
    auto forward = chassis.GetRow(1);
    forward -= right * (forward % right);
    forward -= up * (forward % up);
    forward = forward.Normalize();
    chassis.SetRow(1, forward);
    chassis.SetRow(0, forward ^ up);

    const float step = float(dt);
    const float height = float(geometry.height * unitsPerMetre);
    const float oldSpeed = float(previousSpeed * unitsPerMetre);
    const float newSpeed = float(speed * unitsPerMetre);
    const float rigidity = float(geometry.rigidity);
    const float inverseCount = 1.f / float(geometry.wheelCount);
    const float pitchLoad = ((newSpeed - oldSpeed) / step) * height * .5f;
    const float rollLoad = ((oldSpeed * float(turn)) / step) * height * .5f;
    Point3 force(pitchLoad, rollLoad, 0.f);
    for (std::size_t k = 0; k < geometry.wheelCount; ++k) {
        const auto center = scenePoint(geometry.wheels[k].center, unitsPerMetre);
        const float compression = float(state.extension[k] * unitsPerMetre);
        const Point3 lever(center.y, -center.x, 1.f);
        force -= ((lever * -compression) * rigidity) * inverseCount;
    }

    const float halfLength = float(geometry.halfLength * unitsPerMetre);
    const float halfWidth = float(geometry.halfWidth * unitsPerMetre);
    const Point3 inertia(1.f / (halfLength * halfLength), 1.f / (halfWidth * halfWidth), 1.f);
    const auto acceleration = force * inertia;
    const float damping = std::sqrt(rigidity);
    Point3 rate(float(state.pitchRate), float(state.rollRate), float(state.heaveSpeed * unitsPerMetre));
    for (int i = 0; i < 10; ++i) {
        rate += (acceleration * step) * .13f;
        rate -= ((rate * step) * damping) * .06f;
    }
    state.pitchRate = rate.x;
    state.rollRate = rate.y;
    state.heaveSpeed = rate.z / unitsPerMetre;

    Matrix3 movement;
    movement.RotateX(rate.x * step);
    movement.RotateY(rate.y * step);
    movement.SetTrans(movement.GetTrans() + (movement.GetRow(2) * rate.z) * step);
    chassis = movement * chassis;
    state.chassis = {metres(chassis.GetTrans(), unitsPerMetre), metres(chassis.GetRow(0), 1.),
                     metres(chassis.GetRow(1), 1.), metres(chassis.GetRow(2), 1.)};

    sampleContact(state, geometry, chassis, unitsPerMetre, contact);
}
