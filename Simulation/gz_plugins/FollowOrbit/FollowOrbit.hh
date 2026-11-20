// Gazebo GUI plugin: the camera follows a model; left drag orbits, the scroll wheel zooms.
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
