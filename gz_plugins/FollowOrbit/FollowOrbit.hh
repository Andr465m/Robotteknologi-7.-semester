// Gazebo GUI plugin: the camera follows a model, and the mouse orbits
// around it (left drag = rotate, scroll wheel = zoom).
//
// Gazebo's own follow mode locks the camera at a fixed offset, so mouse
// orbiting is not possible there. This plugin places the camera every frame
// on a sphere around the model instead:
//   camera = model position + distance * (direction from azimuth/elevation)
// and points it at the model.
#pragma once

#include <mutex>
#include <string>

#include <gz/gui/Plugin.hh>
#include <gz/math/Vector2.hh>
#include <gz/rendering/Camera.hh>

namespace follow_orbit
{
class FollowOrbit : public gz::gui::Plugin
{
  Q_OBJECT

  public: void LoadConfig(const tinyxml2::XMLElement *_pluginElem) override;

  protected: bool eventFilter(QObject *_obj, QEvent *_event) override;

  private: void OnRender();

  private: gz::rendering::CameraPtr camera;
  private: std::string target{"rc_cessna_stereo_0"};

  private: std::mutex mutex;            // mouse events vs. render thread
  private: double azimuth{3.14159};     // [rad] around the world z axis
  private: double elevation{0.35};      // [rad] above the horizon
  private: double distance{4.0};        // [m]
  private: gz::math::Vector2i lastMouse;
};
}
