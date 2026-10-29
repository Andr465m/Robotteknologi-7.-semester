#include "FollowOrbit.hh"

#include <algorithm>
#include <cmath>

#include <gz/common/MouseEvent.hh>
#include <gz/gui/Application.hh>
#include <gz/gui/GuiEvents.hh>
#include <gz/gui/MainWindow.hh>
#include <gz/math/Matrix4.hh>
#include <gz/plugin/Register.hh>
#include <gz/rendering/RenderingIface.hh>
#include <gz/rendering/Scene.hh>
#include <gz/rendering/Utils.hh>
#include <gz/rendering/Visual.hh>

namespace follow_orbit
{

void FollowOrbit::LoadConfig(const tinyxml2::XMLElement *_pluginElem)
{
  if (this->title.empty())
    this->title = "Follow orbit";

  // Optional <target>model name</target> in the plugin config
  if (_pluginElem)
  {
    if (auto elem = _pluginElem->FirstChildElement("target"))
      this->target = elem->GetText();
  }

  // Receive render and mouse events from the 3D scene
  gz::gui::App()->findChild<gz::gui::MainWindow *>()->installEventFilter(this);
}

bool FollowOrbit::eventFilter(QObject *_obj, QEvent *_event)
{
  using namespace gz::gui::events;

  // Per GUI frame: PreRender -> camera renders -> Render (the scene manager
  // moves the visuals to their new poses here). Placing the camera in
  // PreRender uses exactly the plane pose that the next image shows; doing it
  // in Render raced with the scene manager and made the plane jitter.
  if (_event->type() == PreRender::kType)
  {
    this->OnRender();
  }
  else if (_event->type() == MousePressOnScene::kType)
  {
    std::lock_guard<std::mutex> lock(this->mutex);
    this->lastMouse = static_cast<MousePressOnScene *>(_event)->Mouse().Pos();
  }
  else if (_event->type() == DragOnScene::kType)
  {
    // Left drag: rotate around the model (while moving, the held button is in
    // Buttons(); Button() only names the button of a press/release)
    auto mouse = static_cast<DragOnScene *>(_event)->Mouse();
    if ((mouse.Buttons() & gz::common::MouseEvent::LEFT) ||
        mouse.Button() == gz::common::MouseEvent::LEFT)
    {
      std::lock_guard<std::mutex> lock(this->mutex);
      auto delta = mouse.Pos() - this->lastMouse;
      this->lastMouse = mouse.Pos();
      this->azimuth -= 0.01 * delta.X();
      this->elevation = std::clamp(this->elevation + 0.01 * delta.Y(), -1.5, 1.5);
    }
  }
  else if (_event->type() == ScrollOnScene::kType)
  {
    // Scroll wheel: zoom in / out
    auto mouse = static_cast<ScrollOnScene *>(_event)->Mouse();
    std::lock_guard<std::mutex> lock(this->mutex);
    this->distance = std::clamp(
        this->distance * std::pow(1.15, mouse.Scroll().Y()), 1.0, 500.0);
  }

  return QObject::eventFilter(_obj, _event);
}

void FollowOrbit::OnRender()
{
  // Find the GUI's camera once
  if (!this->camera)
  {
    auto scene = gz::rendering::sceneFromFirstRenderEngine();
    if (!scene)
      return;
    for (unsigned int i = 0; i < scene->SensorCount(); ++i)
    {
      auto cam = std::dynamic_pointer_cast<gz::rendering::Camera>(
          scene->SensorByIndex(i));
      if (cam)
      {
        this->camera = cam;
        break;
      }
    }
    if (!this->camera)
      return;
  }

  // The model may not be spawned yet
  auto visual = this->camera->Scene()->VisualByName(this->target);
  if (!visual)
    return;

  gz::math::Vector3d center = visual->WorldPosition();
  gz::math::Vector3d offset;
  {
    std::lock_guard<std::mutex> lock(this->mutex);
    offset.Set(this->distance * std::cos(this->elevation) * std::cos(this->azimuth),
               this->distance * std::cos(this->elevation) * std::sin(this->azimuth),
               this->distance * std::sin(this->elevation));
  }

  // Camera on the sphere around the model, looking at it (camera x axis = view)
  auto eye = center + offset;
  this->camera->SetWorldPose(gz::math::Matrix4d::LookAt(eye, center).Pose());
}

}  // namespace follow_orbit

GZ_ADD_PLUGIN(follow_orbit::FollowOrbit, gz::gui::Plugin)
