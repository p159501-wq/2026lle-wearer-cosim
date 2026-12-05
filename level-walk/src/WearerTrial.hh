#pragma once

#include <ignition/gazebo/EntityComponentManager.hh>

namespace lle_walk {
// Absolute simulation time through which this model's current trial is recorded.
void setRecordUntil(ignition::gazebo::EntityComponentManager &ecm,
                    ignition::gazebo::Entity model, double endSimTime);
}
